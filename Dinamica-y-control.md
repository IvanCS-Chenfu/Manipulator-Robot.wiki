# ⚙️ Dinámica y control

> Esta hoja pasa del movimiento geométrico a las fuerzas y pares que lo producen, y explica cómo seguir una referencia de movimiento.

⬅️ [Hoja anterior: Cinemática y restricciones](Cinematica-y-restricciones) · ➡️ [Hoja siguiente: Interacción y validación](Interaccion-y-validacion)

## 📑 Índice de esta hoja

- [6. Modelo dinámico del manipulador](#a6)

  - [6.1. Ecuación dinámica y significado de sus términos](#s6-1)

  - [6.2. Matriz de masa y algoritmos de dinámica](#s6-2)

- [7. Compensación por gravedad](#a7)

  - [7.1. Pares para sostener una postura](#s7-1)

- [8. Control de seguimiento de trayectorias](#a8)

  - [8.1. Generación y seguimiento articular por torque](#s8-1)

  - [8.2. Seguimiento articular y cartesiano](#s8-2)

## <a id="a6"></a>6. Modelo dinámico del manipulador

**Pregunta que responde:** ¿qué pares hacen falta para producir un movimiento dado, y qué aceleración resulta de los pares aplicados? La respuesta depende de la configuración, velocidad, gravedad, inercias y fuerzas externas.

### 🧠 Mapa del apartado

```mermaid
flowchart LR
    A["6.1 Ecuación y términos físicos"] --> B["6.2 Matriz de masa y algoritmos"]
    click A "#s6-1" "Ir a la ecuación"
    click B "#s6-2" "Ir a los algoritmos"
```

### 📚 Fuentes del apartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, cap. 8: Dynamics of Open Chains](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Formulación de Lagrange, matriz de masa, Newton–Euler y dinámica de cadenas abiertas |
| [Roy Featherstone, Spatial Vector and Rigid-Body Dynamics Functions](https://royfeatherstone.org/spatial/v1/documentation.html) | Entradas y salidas de RNEA, CRBA y ABA en árboles cinemáticos |

### <a id="s6-1"></a>6.1. Ecuación dinámica y significado de sus términos

La cinemática describe relaciones entre postura y movimiento. La dinámica incorpora masas, inercias y gravedad. Para un manipulador rígido, fijo a una base y con $n$ variables articulares, la forma que usaremos en este apartado es

$$
M(q)\ddot q + c(q,\dot q) + g(q) = \tau.
$$

Aquí $\tau$ es el vector de pares y fuerzas generalizados en las articulaciones; $M(q)$ es la matriz de masa; $c(q,\dot q)$ es el vector de términos de velocidad, que agrupa efectos centrífugos y de Coriolis; y $g(q)$ es el vector gravitatorio. En la convención elegida, $g(q)$ es el par que compensa la gravedad cuando $\dot q=0$ y $\ddot q=0$.

El apartado compara modelos de cuerpo rígido con gravedad fija y añade el amortiguamiento viscoso articular como esfuerzo disipativo:

$$
M(q)\ddot q+c(q,\dot q)+g(q)+\tau_d(\dot q)=\tau,\qquad
\tau_d(\dot q)=B\dot q.
$$

$B$ es la matriz diagonal de coeficientes de amortiguamiento de las articulaciones: $B=\operatorname{diag}(b_1,\ldots,b_n)$. El vector $\tau_d=B\dot q$ da el esfuerzo que se debe vencer al moverse; con esta convención aparece sumando en el esfuerzo requerido y se opone a la velocidad. Los coeficientes pueden ser distintos por joint y sus unidades dependen del tipo: N·m·s/rad para una articulación rotativa y N·s/m para una prismática. $B$ es positiva semidefinida en este modelo y la potencia disipada cumple $\dot q^TB\dot q\geq0$.

En reposo, $\dot q=0$ y el amortiguamiento viscoso vale cero; por eso no cambia el esfuerzo gravitatorio $g(q)$. Durante el movimiento reduce la velocidad. Si un joint no declara coeficiente, el lector del Trabajo Final usa cero. La especificación de SDFormat define este parámetro como amortiguamiento viscoso dependiente de la velocidad y establece cero como valor por defecto. Los CSV de este apartado muestran el modelo rígido $M,c,g$; el Trabajo Final leerá $B$ del URDF y devolverá también $\tau_d$ y el par total.

#### Qué representa cada término

- $M(q)\ddot q$: parte del par asociada a la aceleración articular; depende de la postura y de la distribución de masa.
- $c(q,\dot q)$: contribución que aparece por las velocidades y el acoplamiento entre enlaces.
- $g(q)$: esfuerzo requerido para compensar el peso en esa postura.
- $B\dot q$: esfuerzo disipativo del amortiguamiento articular; es nulo en reposo.
- $\tau$: esfuerzo generalizado que corresponde a ese estado y movimiento en el modelo.

La ecuación se puede evaluar en ambos sentidos. En dinámica inversa se conocen $q$, $\dot q$ y $\ddot q$ y se calcula $\tau$. En dinámica directa se conocen $q$, $\dot q$ y $\tau$ y se despeja $\ddot q$.

#### Formulación de Euler–Lagrange

La formulación de Euler–Lagrange parte de la energía cinética $T(q,\dot q)$ y la energía potencial $U(q)$. Su Lagrangiano es $L=T-U$ y las ecuaciones articulares son

$$
\frac{d}{dt}\left(\frac{\partial L}{\partial \dot q}\right)-\frac{\partial L}{\partial q}=\tau.
$$

Al desarrollar estas derivadas se agrupan los términos que multiplican a $\ddot q$ en $M(q)$, los términos que dependen de la velocidad en $c(q,\dot q)$ y los derivados de la energía potencial en $g(q)$. Este camino muestra de dónde surge la estructura de la ecuación, aunque las expresiones simbólicas se hacen extensas al aumentar el número de articulaciones.

#### Formulación de Newton–Euler

Newton–Euler aplica los balances de fuerza y momento a cada cuerpo rígido. En una cadena, la recursión propaga velocidades y aceleraciones desde la base hacia el efector; después propaga las fuerzas y momentos desde los cuerpos terminales hacia la base, proyectando cada resultante sobre su articulación para obtener $\tau$. Con las mismas inercias, gravedad, configuración y velocidades, debe describir la misma dinámica que Euler–Lagrange.

#### Qué datos necesita el modelo

La cinemática necesita la estructura y geometría articular. La dinámica requiere además masa, centro de masa y tensor de inercia de los cuerpos, así como el vector de gravedad y las variables de estado pertinentes. Estos parámetros pueden ser medidos, estimados o simplificados; una simulación con inercias aproximadas sirve para probar consistencia del algoritmo, no para certificar el comportamiento de un robot real.

Los ejemplos usarán los parámetros inerciales de los modelos actuales de simulación. Las inercias del SCARA se aproximaron a partir de geometría simplificada; ese caso se etiqueta como estimación y no se presenta como verdad física. Para que la comparación entre métodos sea interpretable, ambos recibirán exactamente los mismos parámetros, $q$, $\dot q$, $\ddot q$ y vector de gravedad.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Calcular dinámica solo con geometría cinemática | Comprueba masas, centros de masa, inercias y gravedad antes de ejecutar el cálculo. |
| Confundir amortiguamiento viscoso con un par fijo | Calcula $B\dot q$: depende de la velocidad y se anula en reposo. |
| Usar un coeficiente de amortiguamiento sin sus unidades | Distingue N·m·s/rad en una junta rotativa de N·s/m en una prismática. |
| Confundir un par de gravedad con un par de movimiento | A velocidad/aceleración cero puede existir esfuerzo de sostén distinto de cero. |
| Comparar una matriz $C$ sin fijar cómo se construyó | Compara el vector $c$ o declara la definición de $C$ y úsala en ambos métodos. |
| Afirmar fidelidad física porque Gazebo acepta el modelo | Separa validación matemática, estabilidad numérica y validez de parámetros reales. |
| Comparar métodos con entradas o inercias distintas | Fija los estados, unidades, marcos, gravedad y parámetros antes de evaluar discrepancias. |

#### 💡 Resumen

El modelo dinámico relaciona pares, movimiento y gravedad. Sus resultados solo son tan fiables como los parámetros inerciales y las convenciones que recibió.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [Compensación por gravedad](#a7) | Usa el término $g(q)$ para sostener una postura. |
| [Contacto y wrench externo](Interaccion-y-validacion#s9-1) | Amplía más adelante la ecuación con fuerzas y pares del entorno. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, 8.1: formulación de Lagrange](https://modernrobotics.northwestern.edu/nu-gm-book-resource/chapter-8-1-lagrangian-formulation-of-dynamics-part-1-of-2/) | Derivación energética, estructura de la ecuación y diferencia entre dinámica directa e inversa. |
| [Modern Robotics, 8.5: dinámica directa de cadenas abiertas](https://modernrobotics.northwestern.edu/nu-gm-book-resource/8-5-forward-dynamics-of-open-chains/) | Uso de la dinámica inversa para construir $M$, aislar términos y resolver aceleraciones. |
| [Especificación de joints de SDFormat](https://sdformat.org/spec/1.7/joint/) | Define el amortiguamiento viscoso articular dependiente de la velocidad y su valor por defecto. |

#### Diagrama de los dos recorridos

El esquema separa el recorrido energético de Euler–Lagrange y las dos pasadas recursivas de Newton–Euler. Ambos parten del mismo modelo de cuerpos rígidos y llegan a la ecuación articular. En este apartado solo se calculan y comparan magnitudes.

![Comparación de los cálculos de dinámica mediante Euler–Lagrange y Newton–Euler](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/diagrama-metodos-dinamica.svg)

### <a id="s6-2"></a>6.2. Cálculo simbólico de la dinámica y comparación de métodos

Se calculan con dos formulaciones las matrices y vectores del mismo modelo rígido:

$$
M(q)\ddot q+c(q,\dot q)+g(q)=\tau.
$$

El resultado rígido de la wiki permanece **simbólico**: cada elemento se expresa en función de las coordenadas articulares y sus velocidades/aceleraciones. Las tablas insertan un SVG por celda, como en MCD y Jacobiano. La matriz $M$ es simétrica, así que las dos celdas que representan $M_{ij}=M_{ji}$ comparten el mismo SVG. Las expresiones extensas se pueden desplegar desde la celda para mantener legibles las tablas. Para mantener manejables las expresiones más extensas del Gen3, algunos SVG definen subexpresiones auxiliares en el propio recurso; cada definición incluye sus senos y cosenos explícitos y no depende de valores articulares. Los CSV contienen las mismas expresiones rígidas como fórmulas de hoja de cálculo y una tabla editable de entradas; al cambiar $q$, $\dot q$, $\ddot q$ o gravedad, se recalculan las salidas y las diferencias entre formulaciones. El modelo completo añade por separado el término viscoso $B\dot q$, cuyos coeficientes el Trabajo Final obtiene del URDF. Las cifras iniciales del CSV son una configuración de evaluación, no matrices numéricas de la explicación teórica.

Se usan el SCARA RRP, UR5e y Kinova Gen3 del proyecto, con sus parámetros rígidos actuales. En SCARA las masas e inercias simplificadas son **estimaciones geométricas**. La gravedad es una entrada editable del CSV y se expresa en el marco base del modelo. Se explica el amortiguamiento viscoso articular, pero los CSV mantienen la comparación de dinámica rígida; el vector $B\dot q$ se calcula en el servicio del Trabajo Final a partir de los coeficientes del URDF. No se incluyen wrench externo, Pinocchio ni control. En SCARA, $q_3$ es prismática y se expresa en metros; $q_1,q_2$ son ángulos en radianes.

#### Método de Euler–Lagrange

Se parte de las transformaciones y los Jacobianos de cada cuerpo. Para el cuerpo $k$, de masa $m_k$, tensor de inercia en el marco global $I_k^W$, Jacobiano lineal $J_{v,k}$ y angular $J_{\omega,k}$:

$$
T=\frac12\sum_k\left(m_k\dot q^T J_{v,k}^T J_{v,k}\dot q+\dot q^T J_{\omega,k}^T I_k^W J_{\omega,k}\dot q\right)=\frac12\dot q^T M(q)\dot q,
$$
$$
M(q)=\sum_k\left(m_kJ_{v,k}^TJ_{v,k}+J_{\omega,k}^TI_k^WJ_{\omega,k}\right),\qquad U(q)=-\sum_k m_k\mathbf g^T p_{C_k}(q),
$$
$$
g(q)=\frac{\partial U}{\partial q},\qquad
c_r(q,\dot q)=\sum_{i=1}^{n}\sum_{j=1}^{n}\frac12\left(\frac{\partial M_{ri}}{\partial q_j}+\frac{\partial M_{rj}}{\partial q_i}-\frac{\partial M_{ij}}{\partial q_r}\right)\dot q_i\dot q_j,
$$
$$
\tau_{rb}=M(q)\ddot q+c(q,\dot q)+g(q),\qquad
\tau=\tau_{rb}+B\dot q.
$$

Primero se suma la contribución traslacional y rotacional de cada cuerpo para obtener $M$; después $U$ y su gradiente proporcionan $g$; las derivadas de $M$ forman el vector de Christoffel $c$; al combinarlos con $\ddot q$ se obtiene el esfuerzo rígido $\tau_{rb}$. El esfuerzo total añade el amortiguamiento viscoso $B\dot q$, con $B$ leído del URDF en el Trabajo Final. No se presenta una matriz $C$ porque no es única: se comparará el vector $c=C\dot q$.

##### SCARA RRP — desarrollo y resultado simbólico

Se construyen los Jacobianos de los cuerpos del SCARA respecto a $(q_1,q_2,q_3)$. Se suman las energías de los eslabones, carro y herramienta para obtener $M$; el desplazamiento del carro entra en las posiciones de sus centros de masa y la derivada de $U$ respecto a $q_3$ proporciona el término gravitatorio prismático. Las derivadas de las entradas de $M$ respecto a los ángulos generan $c$. Las inercias usadas son aproximaciones, por lo que la fórmula es exacta respecto al modelo, no una identificación del brazo real.

**SCARA RRP — M(q), 3×3**

| Fila | $q_1$ | $q_2$ | $q_3$ |
|---|---|---|---|
| 1 | ![SCARA RRP, elemento M 1,1](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/M_1_1.svg) | ![SCARA RRP, elemento M 1,2](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/M_1_2.svg) | ![SCARA RRP, elemento M 1,3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/M_1_3.svg) |
| 2 | ![SCARA RRP, elemento M 2,1](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/M_1_2.svg) | ![SCARA RRP, elemento M 2,2](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/M_2_2.svg) | ![SCARA RRP, elemento M 2,3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/M_2_3.svg) |
| 3 | ![SCARA RRP, elemento M 3,1](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/M_1_3.svg) | ![SCARA RRP, elemento M 3,2](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/M_2_3.svg) | ![SCARA RRP, elemento M 3,3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/M_3_3.svg) |

**SCARA RRP — vector c**

| Componente | Expresión desarrollada |
|---|---|
| $c_1$ | ![SCARA RRP, componente c 1](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/c_1.svg) |
| $c_2$ | ![SCARA RRP, componente c 2](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/c_2.svg) |
| $c_3$ | ![SCARA RRP, componente c 3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/c_3.svg) |

**SCARA RRP — vector g**

| Componente | Expresión desarrollada |
|---|---|
| $g_1$ | ![SCARA RRP, componente g 1](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/g_1.svg) |
| $g_2$ | ![SCARA RRP, componente g 2](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/g_2.svg) |
| $g_3$ | ![SCARA RRP, componente g 3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/g_3.svg) |

**SCARA RRP — vector tau**

| Componente | Expresión desarrollada |
|---|---|
| $tau_1$ | ![SCARA RRP, componente tau 1](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/tau_1.svg) |
| $tau_2$ | ![SCARA RRP, componente tau 2](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/tau_2.svg) |
| $tau_3$ | ![SCARA RRP, componente tau 3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/tau_3.svg) |

##### UR5e — desarrollo y resultado simbólico

Para los seis joints rotativos se calculan los Jacobianos de cada cuerpo móvil hasta la herramienta. Se suman $m_kJ_{v,k}^TJ_{v,k}$ y $J_{\omega,k}^TI_k^WJ_{\omega,k}$ en sus entradas para formar la matriz $6\times6$. Las alturas de los centros de masa determinan $U(q)$ y $g(q)$; las derivadas de las entradas de $M$ producen las seis componentes de $c$. La ecuación dinámica combina estas expresiones con las seis aceleraciones.

**UR5e — M(q), 6×6**

| Fila | $q_1$ | $q_2$ | $q_3$ | $q_4$ | $q_5$ | $q_6$ |
|---|---|---|---|---|---|---|
| 1 | <details><summary>UR5e, elemento M 1,1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_1_1.svg" alt="UR5e, elemento M 1,1"></details> | <details><summary>UR5e, elemento M 1,2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_1_2.svg" alt="UR5e, elemento M 1,2"></details> | <details><summary>UR5e, elemento M 1,3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_1_3.svg" alt="UR5e, elemento M 1,3"></details> | <details><summary>UR5e, elemento M 1,4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_1_4.svg" alt="UR5e, elemento M 1,4"></details> | <details><summary>UR5e, elemento M 1,5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_1_5.svg" alt="UR5e, elemento M 1,5"></details> | <details><summary>UR5e, elemento M 1,6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_1_6.svg" alt="UR5e, elemento M 1,6"></details> |
| 2 | <details><summary>UR5e, elemento M 2,1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_1_2.svg" alt="UR5e, elemento M 2,1"></details> | <details><summary>UR5e, elemento M 2,2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_2_2.svg" alt="UR5e, elemento M 2,2"></details> | <details><summary>UR5e, elemento M 2,3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_2_3.svg" alt="UR5e, elemento M 2,3"></details> | <details><summary>UR5e, elemento M 2,4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_2_4.svg" alt="UR5e, elemento M 2,4"></details> | <details><summary>UR5e, elemento M 2,5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_2_5.svg" alt="UR5e, elemento M 2,5"></details> | <details><summary>UR5e, elemento M 2,6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_2_6.svg" alt="UR5e, elemento M 2,6"></details> |
| 3 | <details><summary>UR5e, elemento M 3,1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_1_3.svg" alt="UR5e, elemento M 3,1"></details> | <details><summary>UR5e, elemento M 3,2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_2_3.svg" alt="UR5e, elemento M 3,2"></details> | <details><summary>UR5e, elemento M 3,3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_3_3.svg" alt="UR5e, elemento M 3,3"></details> | <details><summary>UR5e, elemento M 3,4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_3_4.svg" alt="UR5e, elemento M 3,4"></details> | <details><summary>UR5e, elemento M 3,5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_3_5.svg" alt="UR5e, elemento M 3,5"></details> | <details><summary>UR5e, elemento M 3,6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_3_6.svg" alt="UR5e, elemento M 3,6"></details> |
| 4 | <details><summary>UR5e, elemento M 4,1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_1_4.svg" alt="UR5e, elemento M 4,1"></details> | <details><summary>UR5e, elemento M 4,2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_2_4.svg" alt="UR5e, elemento M 4,2"></details> | <details><summary>UR5e, elemento M 4,3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_3_4.svg" alt="UR5e, elemento M 4,3"></details> | <details><summary>UR5e, elemento M 4,4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_4_4.svg" alt="UR5e, elemento M 4,4"></details> | <details><summary>UR5e, elemento M 4,5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_4_5.svg" alt="UR5e, elemento M 4,5"></details> | <details><summary>UR5e, elemento M 4,6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_4_6.svg" alt="UR5e, elemento M 4,6"></details> |
| 5 | <details><summary>UR5e, elemento M 5,1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_1_5.svg" alt="UR5e, elemento M 5,1"></details> | <details><summary>UR5e, elemento M 5,2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_2_5.svg" alt="UR5e, elemento M 5,2"></details> | <details><summary>UR5e, elemento M 5,3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_3_5.svg" alt="UR5e, elemento M 5,3"></details> | <details><summary>UR5e, elemento M 5,4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_4_5.svg" alt="UR5e, elemento M 5,4"></details> | <details><summary>UR5e, elemento M 5,5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_5_5.svg" alt="UR5e, elemento M 5,5"></details> | <details><summary>UR5e, elemento M 5,6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_5_6.svg" alt="UR5e, elemento M 5,6"></details> |
| 6 | <details><summary>UR5e, elemento M 6,1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_1_6.svg" alt="UR5e, elemento M 6,1"></details> | <details><summary>UR5e, elemento M 6,2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_2_6.svg" alt="UR5e, elemento M 6,2"></details> | <details><summary>UR5e, elemento M 6,3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_3_6.svg" alt="UR5e, elemento M 6,3"></details> | <details><summary>UR5e, elemento M 6,4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_4_6.svg" alt="UR5e, elemento M 6,4"></details> | <details><summary>UR5e, elemento M 6,5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_5_6.svg" alt="UR5e, elemento M 6,5"></details> | <details><summary>UR5e, elemento M 6,6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_6_6.svg" alt="UR5e, elemento M 6,6"></details> |

**UR5e — vector c**

| Componente | Expresión desarrollada |
|---|---|
| $c_1$ | <details><summary>UR5e, componente c 1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/c_1.svg" alt="UR5e, componente c 1"></details> |
| $c_2$ | <details><summary>UR5e, componente c 2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/c_2.svg" alt="UR5e, componente c 2"></details> |
| $c_3$ | <details><summary>UR5e, componente c 3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/c_3.svg" alt="UR5e, componente c 3"></details> |
| $c_4$ | <details><summary>UR5e, componente c 4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/c_4.svg" alt="UR5e, componente c 4"></details> |
| $c_5$ | <details><summary>UR5e, componente c 5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/c_5.svg" alt="UR5e, componente c 5"></details> |
| $c_6$ | <details><summary>UR5e, componente c 6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/c_6.svg" alt="UR5e, componente c 6"></details> |

**UR5e — vector g**

| Componente | Expresión desarrollada |
|---|---|
| $g_1$ | ![UR5e, componente g 1](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/g_1.svg) |
| $g_2$ | ![UR5e, componente g 2](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/g_2.svg) |
| $g_3$ | ![UR5e, componente g 3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/g_3.svg) |
| $g_4$ | ![UR5e, componente g 4](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/g_4.svg) |
| $g_5$ | ![UR5e, componente g 5](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/g_5.svg) |
| $g_6$ | ![UR5e, componente g 6](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/g_6.svg) |

**UR5e — vector tau**

| Componente | Expresión desarrollada |
|---|---|
| $tau_1$ | <details><summary>UR5e, componente tau 1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/tau_1.svg" alt="UR5e, componente tau 1"></details> |
| $tau_2$ | <details><summary>UR5e, componente tau 2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/tau_2.svg" alt="UR5e, componente tau 2"></details> |
| $tau_3$ | <details><summary>UR5e, componente tau 3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/tau_3.svg" alt="UR5e, componente tau 3"></details> |
| $tau_4$ | <details><summary>UR5e, componente tau 4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/tau_4.svg" alt="UR5e, componente tau 4"></details> |
| $tau_5$ | <details><summary>UR5e, componente tau 5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/tau_5.svg" alt="UR5e, componente tau 5"></details> |
| $tau_6$ | <details><summary>UR5e, componente tau 6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/tau_6.svg" alt="UR5e, componente tau 6"></details> |

##### Kinova Gen3 — desarrollo y resultado simbólico

Se repite la suma energética para los siete joints y los cuerpos móviles de la cadena Gen3. Cada Jacobiano tiene siete columnas y genera $M\in\mathbb R^{7\times7}$; el gradiente de la energía potencial tiene siete componentes, y cada sumatorio de Christoffel recorre las siete coordenadas. Los SVG muestran la dependencia trigonométrica explícita y conservan la factorización con auxiliares definidos en el propio recurso cuando la forma expandida sería demasiado extensa; no se sustituye una configuración numérica.

**Kinova Gen3 — M(q), 7×7**

| Fila | $q_1$ | $q_2$ | $q_3$ | $q_4$ | $q_5$ | $q_6$ | $q_7$ |
|---|---|---|---|---|---|---|---|
| 1 | <details><summary>Kinova Gen3, elemento M 1,1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_1_1.svg" alt="Kinova Gen3, elemento M 1,1"></details> | <details><summary>Kinova Gen3, elemento M 1,2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_1_2.svg" alt="Kinova Gen3, elemento M 1,2"></details> | <details><summary>Kinova Gen3, elemento M 1,3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_1_3.svg" alt="Kinova Gen3, elemento M 1,3"></details> | <details><summary>Kinova Gen3, elemento M 1,4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_1_4.svg" alt="Kinova Gen3, elemento M 1,4"></details> | <details><summary>Kinova Gen3, elemento M 1,5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_1_5.svg" alt="Kinova Gen3, elemento M 1,5"></details> | <details><summary>Kinova Gen3, elemento M 1,6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_1_6.svg" alt="Kinova Gen3, elemento M 1,6"></details> | <details><summary>Kinova Gen3, elemento M 1,7</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_1_7.svg" alt="Kinova Gen3, elemento M 1,7"></details> |
| 2 | <details><summary>Kinova Gen3, elemento M 2,1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_1_2.svg" alt="Kinova Gen3, elemento M 2,1"></details> | <details><summary>Kinova Gen3, elemento M 2,2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_2_2.svg" alt="Kinova Gen3, elemento M 2,2"></details> | <details><summary>Kinova Gen3, elemento M 2,3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_2_3.svg" alt="Kinova Gen3, elemento M 2,3"></details> | <details><summary>Kinova Gen3, elemento M 2,4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_2_4.svg" alt="Kinova Gen3, elemento M 2,4"></details> | <details><summary>Kinova Gen3, elemento M 2,5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_2_5.svg" alt="Kinova Gen3, elemento M 2,5"></details> | <details><summary>Kinova Gen3, elemento M 2,6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_2_6.svg" alt="Kinova Gen3, elemento M 2,6"></details> | <details><summary>Kinova Gen3, elemento M 2,7</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_2_7.svg" alt="Kinova Gen3, elemento M 2,7"></details> |
| 3 | <details><summary>Kinova Gen3, elemento M 3,1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_1_3.svg" alt="Kinova Gen3, elemento M 3,1"></details> | <details><summary>Kinova Gen3, elemento M 3,2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_2_3.svg" alt="Kinova Gen3, elemento M 3,2"></details> | <details><summary>Kinova Gen3, elemento M 3,3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_3_3.svg" alt="Kinova Gen3, elemento M 3,3"></details> | <details><summary>Kinova Gen3, elemento M 3,4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_3_4.svg" alt="Kinova Gen3, elemento M 3,4"></details> | <details><summary>Kinova Gen3, elemento M 3,5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_3_5.svg" alt="Kinova Gen3, elemento M 3,5"></details> | <details><summary>Kinova Gen3, elemento M 3,6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_3_6.svg" alt="Kinova Gen3, elemento M 3,6"></details> | <details><summary>Kinova Gen3, elemento M 3,7</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_3_7.svg" alt="Kinova Gen3, elemento M 3,7"></details> |
| 4 | <details><summary>Kinova Gen3, elemento M 4,1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_1_4.svg" alt="Kinova Gen3, elemento M 4,1"></details> | <details><summary>Kinova Gen3, elemento M 4,2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_2_4.svg" alt="Kinova Gen3, elemento M 4,2"></details> | <details><summary>Kinova Gen3, elemento M 4,3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_3_4.svg" alt="Kinova Gen3, elemento M 4,3"></details> | <details><summary>Kinova Gen3, elemento M 4,4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_4_4.svg" alt="Kinova Gen3, elemento M 4,4"></details> | <details><summary>Kinova Gen3, elemento M 4,5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_4_5.svg" alt="Kinova Gen3, elemento M 4,5"></details> | <details><summary>Kinova Gen3, elemento M 4,6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_4_6.svg" alt="Kinova Gen3, elemento M 4,6"></details> | <details><summary>Kinova Gen3, elemento M 4,7</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_4_7.svg" alt="Kinova Gen3, elemento M 4,7"></details> |
| 5 | <details><summary>Kinova Gen3, elemento M 5,1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_1_5.svg" alt="Kinova Gen3, elemento M 5,1"></details> | <details><summary>Kinova Gen3, elemento M 5,2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_2_5.svg" alt="Kinova Gen3, elemento M 5,2"></details> | <details><summary>Kinova Gen3, elemento M 5,3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_3_5.svg" alt="Kinova Gen3, elemento M 5,3"></details> | <details><summary>Kinova Gen3, elemento M 5,4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_4_5.svg" alt="Kinova Gen3, elemento M 5,4"></details> | <details><summary>Kinova Gen3, elemento M 5,5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_5_5.svg" alt="Kinova Gen3, elemento M 5,5"></details> | <details><summary>Kinova Gen3, elemento M 5,6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_5_6.svg" alt="Kinova Gen3, elemento M 5,6"></details> | <details><summary>Kinova Gen3, elemento M 5,7</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_5_7.svg" alt="Kinova Gen3, elemento M 5,7"></details> |
| 6 | <details><summary>Kinova Gen3, elemento M 6,1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_1_6.svg" alt="Kinova Gen3, elemento M 6,1"></details> | <details><summary>Kinova Gen3, elemento M 6,2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_2_6.svg" alt="Kinova Gen3, elemento M 6,2"></details> | <details><summary>Kinova Gen3, elemento M 6,3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_3_6.svg" alt="Kinova Gen3, elemento M 6,3"></details> | <details><summary>Kinova Gen3, elemento M 6,4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_4_6.svg" alt="Kinova Gen3, elemento M 6,4"></details> | <details><summary>Kinova Gen3, elemento M 6,5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_5_6.svg" alt="Kinova Gen3, elemento M 6,5"></details> | <details><summary>Kinova Gen3, elemento M 6,6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_6_6.svg" alt="Kinova Gen3, elemento M 6,6"></details> | <details><summary>Kinova Gen3, elemento M 6,7</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_6_7.svg" alt="Kinova Gen3, elemento M 6,7"></details> |
| 7 | <details><summary>Kinova Gen3, elemento M 7,1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_1_7.svg" alt="Kinova Gen3, elemento M 7,1"></details> | <details><summary>Kinova Gen3, elemento M 7,2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_2_7.svg" alt="Kinova Gen3, elemento M 7,2"></details> | <details><summary>Kinova Gen3, elemento M 7,3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_3_7.svg" alt="Kinova Gen3, elemento M 7,3"></details> | <details><summary>Kinova Gen3, elemento M 7,4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_4_7.svg" alt="Kinova Gen3, elemento M 7,4"></details> | <details><summary>Kinova Gen3, elemento M 7,5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_5_7.svg" alt="Kinova Gen3, elemento M 7,5"></details> | <details><summary>Kinova Gen3, elemento M 7,6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_6_7.svg" alt="Kinova Gen3, elemento M 7,6"></details> | <details><summary>Kinova Gen3, elemento M 7,7</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_7_7.svg" alt="Kinova Gen3, elemento M 7,7"></details> |

**Kinova Gen3 — vector c**

| Componente | Expresión desarrollada |
|---|---|
| $c_1$ | <details><summary>Kinova Gen3, componente c 1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/c_1.svg" alt="Kinova Gen3, componente c 1"></details> |
| $c_2$ | <details><summary>Kinova Gen3, componente c 2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/c_2.svg" alt="Kinova Gen3, componente c 2"></details> |
| $c_3$ | <details><summary>Kinova Gen3, componente c 3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/c_3.svg" alt="Kinova Gen3, componente c 3"></details> |
| $c_4$ | <details><summary>Kinova Gen3, componente c 4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/c_4.svg" alt="Kinova Gen3, componente c 4"></details> |
| $c_5$ | <details><summary>Kinova Gen3, componente c 5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/c_5.svg" alt="Kinova Gen3, componente c 5"></details> |
| $c_6$ | <details><summary>Kinova Gen3, componente c 6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/c_6.svg" alt="Kinova Gen3, componente c 6"></details> |
| $c_7$ | <details><summary>Kinova Gen3, componente c 7</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/c_7.svg" alt="Kinova Gen3, componente c 7"></details> |

**Kinova Gen3 — vector g**

| Componente | Expresión desarrollada |
|---|---|
| $g_1$ | <details><summary>Kinova Gen3, componente g 1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/g_1.svg" alt="Kinova Gen3, componente g 1"></details> |
| $g_2$ | <details><summary>Kinova Gen3, componente g 2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/g_2.svg" alt="Kinova Gen3, componente g 2"></details> |
| $g_3$ | <details><summary>Kinova Gen3, componente g 3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/g_3.svg" alt="Kinova Gen3, componente g 3"></details> |
| $g_4$ | <details><summary>Kinova Gen3, componente g 4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/g_4.svg" alt="Kinova Gen3, componente g 4"></details> |
| $g_5$ | <details><summary>Kinova Gen3, componente g 5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/g_5.svg" alt="Kinova Gen3, componente g 5"></details> |
| $g_6$ | <details><summary>Kinova Gen3, componente g 6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/g_6.svg" alt="Kinova Gen3, componente g 6"></details> |
| $g_7$ | <details><summary>Kinova Gen3, componente g 7</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/g_7.svg" alt="Kinova Gen3, componente g 7"></details> |

**Kinova Gen3 — vector tau**

| Componente | Expresión desarrollada |
|---|---|
| $tau_1$ | <details><summary>Kinova Gen3, componente tau 1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/tau_1.svg" alt="Kinova Gen3, componente tau 1"></details> |
| $tau_2$ | <details><summary>Kinova Gen3, componente tau 2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/tau_2.svg" alt="Kinova Gen3, componente tau 2"></details> |
| $tau_3$ | <details><summary>Kinova Gen3, componente tau 3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/tau_3.svg" alt="Kinova Gen3, componente tau 3"></details> |
| $tau_4$ | <details><summary>Kinova Gen3, componente tau 4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/tau_4.svg" alt="Kinova Gen3, componente tau 4"></details> |
| $tau_5$ | <details><summary>Kinova Gen3, componente tau 5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/tau_5.svg" alt="Kinova Gen3, componente tau 5"></details> |
| $tau_6$ | <details><summary>Kinova Gen3, componente tau 6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/tau_6.svg" alt="Kinova Gen3, componente tau 6"></details> |
| $tau_7$ | <details><summary>Kinova Gen3, componente tau 7</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/tau_7.svg" alt="Kinova Gen3, componente tau 7"></details> |

#### Método de Newton–Euler

Newton–Euler calcula la dinámica mediante balances recursivos de fuerza y momento. En la pasada hacia delante se propagan velocidad y aceleración desde la base. Para una articulación rotativa, con eje local $z_i$ y velocidad articular $\dot q_i$:

$$
\omega_i=R_i^T\omega_{i-1}+z_i\dot q_i,\qquad
\alpha_i=R_i^T\alpha_{i-1}+z_i\ddot q_i+\omega_i\times(z_i\dot q_i),
$$
$$
a_i=R_i^T\left(a_{i-1}+\alpha_{i-1}\times r_i+\omega_{i-1}\times(\omega_{i-1}\times r_i)\right).
$$

Para una articulación prismática, la velocidad angular no recibe término articular; se añade el movimiento del deslizador en las ecuaciones lineales:

$$
\omega_i=R_i^T\omega_{i-1},\qquad \alpha_i=R_i^T\alpha_{i-1},
$$
$$
v_i=R_i^T(v_{i-1}+\omega_{i-1}\times r_i)+z_i\dot q_i,
$$
$$
a_i=R_i^T(a_{i-1}+\alpha_{i-1}\times r_i+\omega_{i-1}\times(\omega_{i-1}\times r_i))+2\omega_i\times z_i\dot q_i+z_i\ddot q_i.
$$

La aceleración inicial de la base incorpora $-\mathbf g$. En la pasada hacia atrás, cada cuerpo aporta $F_i=m_i a_{C_i}$ y $N_i=I_i^W\alpha_i+\omega_i\times(I_i^W\omega_i)$; ambos se transportan al padre y se suman con los de otros cuerpos. Se proyecta el resultado en el joint: $\tau_i=z_i^TN_i$ si es rotativo y $\tau_i=z_i^TF_i$ si es prismático.

Esta recursión RNEA obtiene directamente $\tau$. Para separar las magnitudes de la ecuación se repite RNEA: con reposo se obtiene $g$; restar ese resultado a una llamada con la velocidad de interés y aceleración nula separa $c$; las llamadas con gravedad y velocidad anuladas y aceleración unitaria $e_j$ forman las columnas de $M$. Estas operaciones son independientes de la formulación energética, aunque sus expresiones finales deben coincidir.

$$
\tau=\mathrm{RNEA}(q,\dot q,\ddot q,\mathbf g),\qquad
g=\mathrm{RNEA}(q,0,0,\mathbf g),
$$
$$
c=\mathrm{RNEA}(q,\dot q,0,\mathbf g)-g,\qquad
M_{:,j}=\mathrm{RNEA}(q,0,e_j,0).
$$

##### SCARA RRP — desarrollo y resultado simbólico

La pasada directa recorre las dos juntas rotativas y la prismática; en la tercera se propagan velocidad y aceleración lineales del deslizador. En la pasada inversa se suman los wrenches de los eslabones y del carro: los dos primeros joints reciben proyecciones de momento y el tercero una proyección de fuerza. Las llamadas RNEA de reposo y aceleración unitaria aíslan $g,c$ y las tres columnas de $M$.

**SCARA RRP — M(q), 3×3**

| Fila | $q_1$ | $q_2$ | $q_3$ |
|---|---|---|---|
| 1 | ![SCARA RRP, elemento M 1,1](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/M_1_1.svg) | ![SCARA RRP, elemento M 1,2](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/M_1_2.svg) | ![SCARA RRP, elemento M 1,3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/M_1_3.svg) |
| 2 | ![SCARA RRP, elemento M 2,1](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/M_1_2.svg) | ![SCARA RRP, elemento M 2,2](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/M_2_2.svg) | ![SCARA RRP, elemento M 2,3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/M_2_3.svg) |
| 3 | ![SCARA RRP, elemento M 3,1](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/M_1_3.svg) | ![SCARA RRP, elemento M 3,2](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/M_2_3.svg) | ![SCARA RRP, elemento M 3,3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/M_3_3.svg) |

**SCARA RRP — vector c**

| Componente | Expresión desarrollada |
|---|---|
| $c_1$ | ![SCARA RRP, componente c 1](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/c_1.svg) |
| $c_2$ | ![SCARA RRP, componente c 2](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/c_2.svg) |
| $c_3$ | ![SCARA RRP, componente c 3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/c_3.svg) |

**SCARA RRP — vector g**

| Componente | Expresión desarrollada |
|---|---|
| $g_1$ | ![SCARA RRP, componente g 1](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/g_1.svg) |
| $g_2$ | ![SCARA RRP, componente g 2](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/g_2.svg) |
| $g_3$ | ![SCARA RRP, componente g 3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/g_3.svg) |

**SCARA RRP — vector tau**

| Componente | Expresión desarrollada |
|---|---|
| $tau_1$ | ![SCARA RRP, componente tau 1](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/tau_1.svg) |
| $tau_2$ | ![SCARA RRP, componente tau 2](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/tau_2.svg) |
| $tau_3$ | ![SCARA RRP, componente tau 3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/scara_rrp/tau_3.svg) |

##### UR5e — desarrollo y resultado simbólico

La pasada directa propaga estados desde la base hasta el conjunto de herramienta. La pasada inversa agrega fuerzas y momentos desde los cuerpos terminales hacia la base, proyectándolos en los seis ejes. Una llamada con el estado completo entrega $\tau$; seis llamadas con aceleración unitaria construyen $M$; las llamadas de reposo y velocidad permiten separar $g$ y $c$.

**UR5e — M(q), 6×6**

| Fila | $q_1$ | $q_2$ | $q_3$ | $q_4$ | $q_5$ | $q_6$ |
|---|---|---|---|---|---|---|
| 1 | <details><summary>UR5e, elemento M 1,1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_1_1.svg" alt="UR5e, elemento M 1,1"></details> | <details><summary>UR5e, elemento M 1,2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_1_2.svg" alt="UR5e, elemento M 1,2"></details> | <details><summary>UR5e, elemento M 1,3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_1_3.svg" alt="UR5e, elemento M 1,3"></details> | <details><summary>UR5e, elemento M 1,4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_1_4.svg" alt="UR5e, elemento M 1,4"></details> | <details><summary>UR5e, elemento M 1,5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_1_5.svg" alt="UR5e, elemento M 1,5"></details> | <details><summary>UR5e, elemento M 1,6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_1_6.svg" alt="UR5e, elemento M 1,6"></details> |
| 2 | <details><summary>UR5e, elemento M 2,1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_1_2.svg" alt="UR5e, elemento M 2,1"></details> | <details><summary>UR5e, elemento M 2,2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_2_2.svg" alt="UR5e, elemento M 2,2"></details> | <details><summary>UR5e, elemento M 2,3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_2_3.svg" alt="UR5e, elemento M 2,3"></details> | <details><summary>UR5e, elemento M 2,4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_2_4.svg" alt="UR5e, elemento M 2,4"></details> | <details><summary>UR5e, elemento M 2,5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_2_5.svg" alt="UR5e, elemento M 2,5"></details> | <details><summary>UR5e, elemento M 2,6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_2_6.svg" alt="UR5e, elemento M 2,6"></details> |
| 3 | <details><summary>UR5e, elemento M 3,1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_1_3.svg" alt="UR5e, elemento M 3,1"></details> | <details><summary>UR5e, elemento M 3,2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_2_3.svg" alt="UR5e, elemento M 3,2"></details> | <details><summary>UR5e, elemento M 3,3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_3_3.svg" alt="UR5e, elemento M 3,3"></details> | <details><summary>UR5e, elemento M 3,4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_3_4.svg" alt="UR5e, elemento M 3,4"></details> | <details><summary>UR5e, elemento M 3,5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_3_5.svg" alt="UR5e, elemento M 3,5"></details> | <details><summary>UR5e, elemento M 3,6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_3_6.svg" alt="UR5e, elemento M 3,6"></details> |
| 4 | <details><summary>UR5e, elemento M 4,1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_1_4.svg" alt="UR5e, elemento M 4,1"></details> | <details><summary>UR5e, elemento M 4,2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_2_4.svg" alt="UR5e, elemento M 4,2"></details> | <details><summary>UR5e, elemento M 4,3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_3_4.svg" alt="UR5e, elemento M 4,3"></details> | <details><summary>UR5e, elemento M 4,4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_4_4.svg" alt="UR5e, elemento M 4,4"></details> | <details><summary>UR5e, elemento M 4,5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_4_5.svg" alt="UR5e, elemento M 4,5"></details> | <details><summary>UR5e, elemento M 4,6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_4_6.svg" alt="UR5e, elemento M 4,6"></details> |
| 5 | <details><summary>UR5e, elemento M 5,1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_1_5.svg" alt="UR5e, elemento M 5,1"></details> | <details><summary>UR5e, elemento M 5,2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_2_5.svg" alt="UR5e, elemento M 5,2"></details> | <details><summary>UR5e, elemento M 5,3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_3_5.svg" alt="UR5e, elemento M 5,3"></details> | <details><summary>UR5e, elemento M 5,4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_4_5.svg" alt="UR5e, elemento M 5,4"></details> | <details><summary>UR5e, elemento M 5,5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_5_5.svg" alt="UR5e, elemento M 5,5"></details> | <details><summary>UR5e, elemento M 5,6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_5_6.svg" alt="UR5e, elemento M 5,6"></details> |
| 6 | <details><summary>UR5e, elemento M 6,1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_1_6.svg" alt="UR5e, elemento M 6,1"></details> | <details><summary>UR5e, elemento M 6,2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_2_6.svg" alt="UR5e, elemento M 6,2"></details> | <details><summary>UR5e, elemento M 6,3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_3_6.svg" alt="UR5e, elemento M 6,3"></details> | <details><summary>UR5e, elemento M 6,4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_4_6.svg" alt="UR5e, elemento M 6,4"></details> | <details><summary>UR5e, elemento M 6,5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_5_6.svg" alt="UR5e, elemento M 6,5"></details> | <details><summary>UR5e, elemento M 6,6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/M_6_6.svg" alt="UR5e, elemento M 6,6"></details> |

**UR5e — vector c**

| Componente | Expresión desarrollada |
|---|---|
| $c_1$ | <details><summary>UR5e, componente c 1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/c_1.svg" alt="UR5e, componente c 1"></details> |
| $c_2$ | <details><summary>UR5e, componente c 2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/c_2.svg" alt="UR5e, componente c 2"></details> |
| $c_3$ | <details><summary>UR5e, componente c 3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/c_3.svg" alt="UR5e, componente c 3"></details> |
| $c_4$ | <details><summary>UR5e, componente c 4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/c_4.svg" alt="UR5e, componente c 4"></details> |
| $c_5$ | <details><summary>UR5e, componente c 5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/c_5.svg" alt="UR5e, componente c 5"></details> |
| $c_6$ | <details><summary>UR5e, componente c 6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/c_6.svg" alt="UR5e, componente c 6"></details> |

**UR5e — vector g**

| Componente | Expresión desarrollada |
|---|---|
| $g_1$ | ![UR5e, componente g 1](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/g_1.svg) |
| $g_2$ | ![UR5e, componente g 2](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/g_2.svg) |
| $g_3$ | ![UR5e, componente g 3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/g_3.svg) |
| $g_4$ | ![UR5e, componente g 4](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/g_4.svg) |
| $g_5$ | ![UR5e, componente g 5](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/g_5.svg) |
| $g_6$ | ![UR5e, componente g 6](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/g_6.svg) |

**UR5e — vector tau**

| Componente | Expresión desarrollada |
|---|---|
| $tau_1$ | <details><summary>UR5e, componente tau 1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/tau_1.svg" alt="UR5e, componente tau 1"></details> |
| $tau_2$ | <details><summary>UR5e, componente tau 2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/tau_2.svg" alt="UR5e, componente tau 2"></details> |
| $tau_3$ | <details><summary>UR5e, componente tau 3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/tau_3.svg" alt="UR5e, componente tau 3"></details> |
| $tau_4$ | <details><summary>UR5e, componente tau 4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/tau_4.svg" alt="UR5e, componente tau 4"></details> |
| $tau_5$ | <details><summary>UR5e, componente tau 5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/tau_5.svg" alt="UR5e, componente tau 5"></details> |
| $tau_6$ | <details><summary>UR5e, componente tau 6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/ur5e/tau_6.svg" alt="UR5e, componente tau 6"></details> |

##### Kinova Gen3 — desarrollo y resultado simbólico

La recursión atraviesa los siete joints y agrega hacia atrás los wrenches de todos los cuerpos móviles. Siete llamadas de aceleración unitaria ensamblan $M\in\mathbb R^{7\times7}$; las evaluaciones de reposo y velocidad separan $g$ y $c$, mientras la llamada completa calcula $\tau$. El resultado usa los mismos marcos, inercias y gravedad que Euler–Lagrange.

**Kinova Gen3 — M(q), 7×7**

| Fila | $q_1$ | $q_2$ | $q_3$ | $q_4$ | $q_5$ | $q_6$ | $q_7$ |
|---|---|---|---|---|---|---|---|
| 1 | <details><summary>Kinova Gen3, elemento M 1,1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_1_1.svg" alt="Kinova Gen3, elemento M 1,1"></details> | <details><summary>Kinova Gen3, elemento M 1,2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_1_2.svg" alt="Kinova Gen3, elemento M 1,2"></details> | <details><summary>Kinova Gen3, elemento M 1,3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_1_3.svg" alt="Kinova Gen3, elemento M 1,3"></details> | <details><summary>Kinova Gen3, elemento M 1,4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_1_4.svg" alt="Kinova Gen3, elemento M 1,4"></details> | <details><summary>Kinova Gen3, elemento M 1,5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_1_5.svg" alt="Kinova Gen3, elemento M 1,5"></details> | <details><summary>Kinova Gen3, elemento M 1,6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_1_6.svg" alt="Kinova Gen3, elemento M 1,6"></details> | <details><summary>Kinova Gen3, elemento M 1,7</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_1_7.svg" alt="Kinova Gen3, elemento M 1,7"></details> |
| 2 | <details><summary>Kinova Gen3, elemento M 2,1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_1_2.svg" alt="Kinova Gen3, elemento M 2,1"></details> | <details><summary>Kinova Gen3, elemento M 2,2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_2_2.svg" alt="Kinova Gen3, elemento M 2,2"></details> | <details><summary>Kinova Gen3, elemento M 2,3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_2_3.svg" alt="Kinova Gen3, elemento M 2,3"></details> | <details><summary>Kinova Gen3, elemento M 2,4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_2_4.svg" alt="Kinova Gen3, elemento M 2,4"></details> | <details><summary>Kinova Gen3, elemento M 2,5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_2_5.svg" alt="Kinova Gen3, elemento M 2,5"></details> | <details><summary>Kinova Gen3, elemento M 2,6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_2_6.svg" alt="Kinova Gen3, elemento M 2,6"></details> | <details><summary>Kinova Gen3, elemento M 2,7</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_2_7.svg" alt="Kinova Gen3, elemento M 2,7"></details> |
| 3 | <details><summary>Kinova Gen3, elemento M 3,1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_1_3.svg" alt="Kinova Gen3, elemento M 3,1"></details> | <details><summary>Kinova Gen3, elemento M 3,2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_2_3.svg" alt="Kinova Gen3, elemento M 3,2"></details> | <details><summary>Kinova Gen3, elemento M 3,3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_3_3.svg" alt="Kinova Gen3, elemento M 3,3"></details> | <details><summary>Kinova Gen3, elemento M 3,4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_3_4.svg" alt="Kinova Gen3, elemento M 3,4"></details> | <details><summary>Kinova Gen3, elemento M 3,5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_3_5.svg" alt="Kinova Gen3, elemento M 3,5"></details> | <details><summary>Kinova Gen3, elemento M 3,6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_3_6.svg" alt="Kinova Gen3, elemento M 3,6"></details> | <details><summary>Kinova Gen3, elemento M 3,7</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_3_7.svg" alt="Kinova Gen3, elemento M 3,7"></details> |
| 4 | <details><summary>Kinova Gen3, elemento M 4,1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_1_4.svg" alt="Kinova Gen3, elemento M 4,1"></details> | <details><summary>Kinova Gen3, elemento M 4,2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_2_4.svg" alt="Kinova Gen3, elemento M 4,2"></details> | <details><summary>Kinova Gen3, elemento M 4,3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_3_4.svg" alt="Kinova Gen3, elemento M 4,3"></details> | <details><summary>Kinova Gen3, elemento M 4,4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_4_4.svg" alt="Kinova Gen3, elemento M 4,4"></details> | <details><summary>Kinova Gen3, elemento M 4,5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_4_5.svg" alt="Kinova Gen3, elemento M 4,5"></details> | <details><summary>Kinova Gen3, elemento M 4,6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_4_6.svg" alt="Kinova Gen3, elemento M 4,6"></details> | <details><summary>Kinova Gen3, elemento M 4,7</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_4_7.svg" alt="Kinova Gen3, elemento M 4,7"></details> |
| 5 | <details><summary>Kinova Gen3, elemento M 5,1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_1_5.svg" alt="Kinova Gen3, elemento M 5,1"></details> | <details><summary>Kinova Gen3, elemento M 5,2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_2_5.svg" alt="Kinova Gen3, elemento M 5,2"></details> | <details><summary>Kinova Gen3, elemento M 5,3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_3_5.svg" alt="Kinova Gen3, elemento M 5,3"></details> | <details><summary>Kinova Gen3, elemento M 5,4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_4_5.svg" alt="Kinova Gen3, elemento M 5,4"></details> | <details><summary>Kinova Gen3, elemento M 5,5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_5_5.svg" alt="Kinova Gen3, elemento M 5,5"></details> | <details><summary>Kinova Gen3, elemento M 5,6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_5_6.svg" alt="Kinova Gen3, elemento M 5,6"></details> | <details><summary>Kinova Gen3, elemento M 5,7</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_5_7.svg" alt="Kinova Gen3, elemento M 5,7"></details> |
| 6 | <details><summary>Kinova Gen3, elemento M 6,1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_1_6.svg" alt="Kinova Gen3, elemento M 6,1"></details> | <details><summary>Kinova Gen3, elemento M 6,2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_2_6.svg" alt="Kinova Gen3, elemento M 6,2"></details> | <details><summary>Kinova Gen3, elemento M 6,3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_3_6.svg" alt="Kinova Gen3, elemento M 6,3"></details> | <details><summary>Kinova Gen3, elemento M 6,4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_4_6.svg" alt="Kinova Gen3, elemento M 6,4"></details> | <details><summary>Kinova Gen3, elemento M 6,5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_5_6.svg" alt="Kinova Gen3, elemento M 6,5"></details> | <details><summary>Kinova Gen3, elemento M 6,6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_6_6.svg" alt="Kinova Gen3, elemento M 6,6"></details> | <details><summary>Kinova Gen3, elemento M 6,7</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_6_7.svg" alt="Kinova Gen3, elemento M 6,7"></details> |
| 7 | <details><summary>Kinova Gen3, elemento M 7,1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_1_7.svg" alt="Kinova Gen3, elemento M 7,1"></details> | <details><summary>Kinova Gen3, elemento M 7,2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_2_7.svg" alt="Kinova Gen3, elemento M 7,2"></details> | <details><summary>Kinova Gen3, elemento M 7,3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_3_7.svg" alt="Kinova Gen3, elemento M 7,3"></details> | <details><summary>Kinova Gen3, elemento M 7,4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_4_7.svg" alt="Kinova Gen3, elemento M 7,4"></details> | <details><summary>Kinova Gen3, elemento M 7,5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_5_7.svg" alt="Kinova Gen3, elemento M 7,5"></details> | <details><summary>Kinova Gen3, elemento M 7,6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_6_7.svg" alt="Kinova Gen3, elemento M 7,6"></details> | <details><summary>Kinova Gen3, elemento M 7,7</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/M_7_7.svg" alt="Kinova Gen3, elemento M 7,7"></details> |

**Kinova Gen3 — vector c**

| Componente | Expresión desarrollada |
|---|---|
| $c_1$ | <details><summary>Kinova Gen3, componente c 1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/c_1.svg" alt="Kinova Gen3, componente c 1"></details> |
| $c_2$ | <details><summary>Kinova Gen3, componente c 2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/c_2.svg" alt="Kinova Gen3, componente c 2"></details> |
| $c_3$ | <details><summary>Kinova Gen3, componente c 3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/c_3.svg" alt="Kinova Gen3, componente c 3"></details> |
| $c_4$ | <details><summary>Kinova Gen3, componente c 4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/c_4.svg" alt="Kinova Gen3, componente c 4"></details> |
| $c_5$ | <details><summary>Kinova Gen3, componente c 5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/c_5.svg" alt="Kinova Gen3, componente c 5"></details> |
| $c_6$ | <details><summary>Kinova Gen3, componente c 6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/c_6.svg" alt="Kinova Gen3, componente c 6"></details> |
| $c_7$ | <details><summary>Kinova Gen3, componente c 7</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/c_7.svg" alt="Kinova Gen3, componente c 7"></details> |

**Kinova Gen3 — vector g**

| Componente | Expresión desarrollada |
|---|---|
| $g_1$ | <details><summary>Kinova Gen3, componente g 1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/g_1.svg" alt="Kinova Gen3, componente g 1"></details> |
| $g_2$ | <details><summary>Kinova Gen3, componente g 2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/g_2.svg" alt="Kinova Gen3, componente g 2"></details> |
| $g_3$ | <details><summary>Kinova Gen3, componente g 3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/g_3.svg" alt="Kinova Gen3, componente g 3"></details> |
| $g_4$ | <details><summary>Kinova Gen3, componente g 4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/g_4.svg" alt="Kinova Gen3, componente g 4"></details> |
| $g_5$ | <details><summary>Kinova Gen3, componente g 5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/g_5.svg" alt="Kinova Gen3, componente g 5"></details> |
| $g_6$ | <details><summary>Kinova Gen3, componente g 6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/g_6.svg" alt="Kinova Gen3, componente g 6"></details> |
| $g_7$ | <details><summary>Kinova Gen3, componente g 7</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/g_7.svg" alt="Kinova Gen3, componente g 7"></details> |

**Kinova Gen3 — vector tau**

| Componente | Expresión desarrollada |
|---|---|
| $tau_1$ | <details><summary>Kinova Gen3, componente tau 1</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/tau_1.svg" alt="Kinova Gen3, componente tau 1"></details> |
| $tau_2$ | <details><summary>Kinova Gen3, componente tau 2</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/tau_2.svg" alt="Kinova Gen3, componente tau 2"></details> |
| $tau_3$ | <details><summary>Kinova Gen3, componente tau 3</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/tau_3.svg" alt="Kinova Gen3, componente tau 3"></details> |
| $tau_4$ | <details><summary>Kinova Gen3, componente tau 4</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/tau_4.svg" alt="Kinova Gen3, componente tau 4"></details> |
| $tau_5$ | <details><summary>Kinova Gen3, componente tau 5</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/tau_5.svg" alt="Kinova Gen3, componente tau 5"></details> |
| $tau_6$ | <details><summary>Kinova Gen3, componente tau 6</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/tau_6.svg" alt="Kinova Gen3, componente tau 6"></details> |
| $tau_7$ | <details><summary>Kinova Gen3, componente tau 7</summary><img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/simbolico/kinova_gen3/tau_7.svg" alt="Kinova Gen3, componente tau 7"></details> |

#### RNEA, CRBA y ABA

Son algoritmos recursivos relacionados que calculan magnitudes distintas, no métodos de control:

| Algoritmo | Entradas | Resultado | Ejemplo de uso en estos robots |
|---|---|---|---|
| RNEA | $q,\dot q,\ddot q$ y gravedad | $\tau$ por pasadas directa e inversa | Es la llamada de dinámica inversa descrita para cada robot; el CSV permite evaluar las entradas editables. |
| CRBA | $q$ y parámetros inerciales | $M(q)$ mediante la inercia compuesta | Su matriz coincide con la calculada desde Euler–Lagrange y con la extracción de RNEA por aceleraciones unitarias. |
| ABA | $q,\dot q,\tau$ y gravedad | $\ddot q$ mediante dinámica directa recursiva | Resuelve el balance $M\ddot q+c+g=\tau$ sin construir explícitamente la inversa de $M$. El ejemplo numérico siguiente muestra su pasada escalar en una articulación. |

**Ejemplo numérico común: péndulo rígido de una articulación**

Para aislar las operaciones de cada algoritmo se usa un ejemplo didáctico de un solo eslabón, independiente de SCARA, UR5e y Gen3. El ángulo $q$ se mide desde la vertical hacia abajo. Se toman $m=2\,\mathrm{kg}$, distancia del centro de masa al eje $r=0.30\,\mathrm{m}$, inercia en el centro de masa $I_C=0.05\,\mathrm{kg\,m^2}$ y gravedad $g=9.81\,\mathrm{m/s^2}$. La postura es $q=30^\circ$, la velocidad $\dot q=0.80\,\mathrm{rad/s}$ y, para el cálculo inverso, la aceleración $\ddot q=1.20\,\mathrm{rad/s^2}$. En este caso de una sola articulación la inercia no cambia con $q$ y el término de velocidad es cero.

| Algoritmo | Cálculo paso a paso | Resultado escalar |
|---|---|---|
| CRBA | Aplicar ejes paralelos para trasladar la inercia al eje articular: $I_O=I_C+mr^2=0.05+2(0.30)^2$. | $I_O=0.23\,\mathrm{kg\,m^2}$, inercia generalizada de la articulación. |
| RNEA | Pasada directa: $\omega=\dot q=0.80\,\mathrm{rad/s}$ y $\alpha=\ddot q=1.20\,\mathrm{rad/s^2}$. Pasada inversa: sumar el momento inercial y el gravitatorio, $\tau=I_O\alpha+mgr\sin q=0.23(1.20)+2(9.81)(0.30)\sin(30^\circ)$. | $\tau=0.276+2.943=3.219\,\mathrm{N\,m}$. |
| ABA | Con el par anterior, separar el sesgo gravitatorio y propagar la aceleración: $\ddot q=(\tau-mgr\sin q)/I_O=(3.219-2.943)/0.23$. | $\ddot q=1.20\,\mathrm{rad/s^2}$, recuperando la aceleración usada por RNEA. |

La tabla contiene solo escalares de este ejemplo reducido, no matrices ni vectores numéricos de los tres brazos. Para SCARA RRP, UR5e y Kinova Gen3, las salidas rígidas siguen expresadas simbólicamente en las tablas SVG; los CSV son los recursos para evaluarlas con sus entradas editables. En una cadena de varias articulaciones, CRBA propaga inercias compuestas y ABA reduce recursivamente inercias y fuerzas articuladas; el cálculo de una articulación sirve para ver la aritmética elemental, no para sustituir esas recursiones. El amortiguamiento se añade por separado como $B\dot q$: el [Trabajo Final](Interaccion-y-validacion#tf-dinamica) lo lee del URDF, construye $B$ en el orden de la cadena y calcula el vector para las velocidades recibidas.

Este apartado compara las salidas de Euler–Lagrange y Newton–Euler. RNEA, CRBA y ABA se caracterizan por sus entradas, pasos y magnitudes de salida; no se usa Pinocchio ni se implementa un controlador.

#### Comparación entre Euler–Lagrange y Newton–Euler

Los métodos describen la misma dinámica mediante operaciones distintas: derivadas de energías frente a balances locales recursivos. Las matrices $M$ son simétricas, y cada entrada y componente de $M,c,g,\tau$ tiene la misma forma al desarrollar seno y coseno. Los CSV mantienen bloques de salida separados para cada método y calculan las diferencias elemento a elemento. Con las entradas iniciales, estas diferencias son residuos de evaluación; si se modifica la tabla, se vuelven a calcular.

La comparación de formulaciones rígidas se hace sobre $M$, $c$, $g$ y $\tau$, no solo sobre pares finales. En $M$ se revisan simetría y discrepancias entrada a entrada; para los vectores, se resta cada componente. Una diferencia puede revelar marcos, signo gravitatorio, unidad, parámetros inerciales o error de evaluación inconsistentes. La igualdad matemática no convierte las inercias estimadas del SCARA en medidas físicas. El amortiguamiento no forma parte de la derivación rígida comparada por Euler–Lagrange y Newton–Euler en los CSV; el servicio genérico obtiene sus coeficientes del URDF.

#### CSV simbólicos y evaluación editable

- **SCARA RRP:** [dinamica_scara_rrp.csv](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Figuras/6-Dinamica/dinamica_scara_rrp.csv)
- **UR5e:** [dinamica_ur5e.csv](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Figuras/6-Dinamica/dinamica_ur5e.csv)
- **Kinova Gen3:** [dinamica_kinova_gen3.csv](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Figuras/6-Dinamica/dinamica_kinova_gen3.csv)
- [Instrucciones para usar las hojas de cálculo](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Figuras/6-Dinamica/README.md)

Cada CSV incluye la tabla editable de $q$, $\dot q$, $\ddot q$ y gravedad; bloques de $M,c,g,\tau$ calculados por cada método; y las diferencias entre salidas. Las fórmulas auxiliares son referencias de evaluación para que la hoja de cálculo gestione expresiones largas; la derivación y expansión trigonométrica se encuentran en la wiki y en los SVG.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Comparar métodos con marcos o inercias distintos | Comprueba cuerpos, centros de masa, tensores, gravedad y estado articular. |
| Omitir términos centrífugos/Coriolis | Verifica que $c$ procede de las derivadas de $M$ o de la resta de llamadas RNEA. |
| Comparar una matriz $C$ arbitraria en vez del vector $c$ | Compara $c$; distintas convenciones de $C$ pueden producir el mismo $C\dot q$. |
| Tratar como exactas las inercias estimadas del SCARA | Identifica el resultado como ilustrativo y distingue consistencia algebraica de precisión experimental. |
| Leer el CSV sin evaluar sus fórmulas | Ábrelo en una hoja de cálculo y cambia una entrada para comprobar su propagación. |

#### 💡 Resumen

Euler–Lagrange obtiene $M,c,g$ a partir de energías y derivadas; Newton–Euler usa llamadas recursivas y calcula directamente los pares. Para los tres robots se muestran expresiones simbólicas con $\sin(q_i)$ y $\cos(q_i)$; los CSV mantienen bloques de salida separados y recalculan sus diferencias al cambiar las entradas.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [Compensación por gravedad](#s7-1) | Consumirá el vector simbólico $g(q)$ calculado aquí. |
| [Control de trayectorias](#a8) | Usará posteriormente la ecuación dinámica; el control no se desarrolla en este apartado. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, 8.1: formulación de Lagrange](https://modernrobotics.northwestern.edu/nu-gm-book-resource/chapter-8-1-lagrangian-formulation-of-dynamics-part-1-of-2/) | Derivación energética, matriz de masa y ecuaciones de movimiento. |
| [Modern Robotics, capítulo 8: dinámica de cadenas abiertas](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Dinámica inversa, Newton–Euler y dinámica directa. |
| [Roy Featherstone, documentación de Spatial Vector Dynamics](https://royfeatherstone.org/spatial/v1/documentation.html) | Entradas y salidas de RNEA, CRBA y ABA. |

## <a id="a7"></a>7. Compensación por gravedad

**Pregunta que responde:** ¿cómo cambian los esfuerzos gravitatorios que necesita un manipulador al cambiar de postura, y cómo se pueden aplicar para sostenerlo frente a su propio peso?

### 🧠 Mapa del apartado

```mermaid
flowchart LR
    A["Ecuación dinámica"] --> B["g(q): esfuerzo gravitatorio"]
    B --> C["Aplicar en cada joint"]
    C --> D["Cambiar postura con fuerza externa"]
    D --> B
    E["Modelo y simulación"] --> F["Error y deriva residual"]
    F -."limita la interpretación".-> B
    click A "#a6" "Ir al modelo dinámico"
    click B "#s7-1" "Ir al cálculo de g(q)"
    click C "#s7-1" "Ir a la aplicación en Gazebo"
    click D "#s7-1" "Ir a la demostración con MouseDrag"
    click F "#s7-1" "Ir a límites y discrepancias"
```

### <a id="s7-1"></a>7.1. Pares para sostener una postura

La ecuación dinámica del [modelo del apartado 6](#a6) separa el esfuerzo gravitatorio $g(q)$ de los términos de inercia y velocidad. En reposo, sin aceleración y sin fuerzas externas, el esfuerzo articular que compensa el peso es

$$
\tau_{cmd}(q)=g(q)=\mathrm{RNEA}(q,0,0,g).
$$

Esta convención sigue la ecuación completa $\tau=M(q)\ddot q+c(q,\dot q)+g(q)+B\dot q$ del apartado 6. En reposo, $\dot q=0$, por lo que el término de amortiguamiento también es cero y el comando requerido se reduce a $g(q)$. El signo del esfuerzo depende de cómo se defina la dinámica inversa y de cómo la interfaz represente el eje positivo de cada joint; se comprueba que el comando tienda a sostener el brazo y no a acelerar su caída.

#### El vector cambia con la configuración

Cada componente de $g(q)$ es el esfuerzo que aporta la gravedad alrededor de una articulación para la postura actual. Al mover un enlace cambian los brazos de palanca de sus masas; por ello el nodo vuelve a evaluar el vector con cada mensaje de estado articular. En un manipulador con juntas rotativas los componentes se expresan en N·m; una junta prismática requiere fuerza en N.

Una fuerza externa aplicada con `MouseDrag` puede cambiar la postura: el brazo se desplaza y el nodo calcula nuevos esfuerzos para la nueva configuración. $g(q)$ solo compensa el peso propio. No cancela la fuerza externa ni devuelve el brazo a su postura anterior; tampoco sigue una trayectoria. Al soltar el link, el amortiguamiento viscoso disipa la velocidad y el brazo queda prácticamente en reposo cerca de la postura alcanzada. Así se observa el comportamiento buscado: el cálculo se adapta a la postura alcanzada, sin imponer un objetivo de posición.

#### Demostración en Gazebo

El recurso práctico del [workspace del Trabajo Final en Gazebo](https://github.com/IvanCS-Chenfu/Manipulator-Robot/tree/main/repo/Ejercicios/13-Trabajo_Final/Gazebo) conecta tres componentes: el lector dinámico del URDF calcula $g(q)$; el puente comunica el vector con Gazebo; y el plugin aplica cada componente al joint correspondiente. El mismo URDF contiene los coeficientes de amortiguamiento que Gazebo aplica pasivamente. La escena de gravedad limita la simulación a factor de tiempo real 1.0, con pasos de 1 ms, para mantener el reloj de física acompasado con el lazo ROS; Gazebo define el factor como la razón entre tiempo simulado y tiempo real. La escena comienza desde una postura configurada para cada robot y omite la mesa para que el contacto no se confunda con la compensación. La GUI usa el plugin `MouseDrag` para ejercer fuerzas sobre un link.

Con compensación habilitada, se arrastra suavemente el brazo a varias posturas y se observan simultáneamente $q$ y $g(q)$. Los componentes cambian con la postura. Para la comparación sin compensación se desactiva el parámetro `enabled` y se observa la mayor caída bajo las mismas condiciones iniciales; una comparación repetible requiere reiniciar entre ejecuciones con la misma configuración inicial. El CSV registra tiempo, $q$, $\dot q$, $g(q)$, $B\dot q$, estado habilitado y comando enviado; un script genera las curvas por articulación.

La prueba gráfica con el UR5e y amortiguamiento en el URDF muestra que el brazo aguanta bien en la mayoría de las posturas observadas, aunque la compensación no es perfecta. Al moverlo, $q$ cambia y el nodo vuelve a calcular $g(q)$; el amortiguamiento pasivo reduce la velocidad al soltarlo. Esta comprobación es cualitativa: el apartado demuestra el sostén aproximado y la dependencia con la postura, pero no certifica por sí solo la exactitud completa del modelo dinámico.

La comprobación numérica independiente confirma que, en las configuraciones iniciales de SCARA RRP, UR5e y Gen3, el vector obtenido con RNEA coincide con la derivada numérica de la energía potencial del URDF (error máximo inferior a $10^{-8}$ en las unidades de esfuerzo correspondientes). Los coeficientes de damping se eligieron para la demostración y no representan una identificación de los robots reales. El YAML configura para SCARA una conversión de signo en la junta prismática, y el launch precarga el esfuerzo de la postura inicial antes del primer paso físico. La calidad del modelo se volverá a evaluar con más información en el [seguimiento de trayectorias](#a8); si allí aparecen errores sistemáticos atribuibles a la dinámica, se retomará este apartado y el modelo del apartado 6.

#### Alcance: compensación frente a control

La compensación es un término *feedforward* que usa el modelo para contrarrestar el peso previsto. No corrige por sí sola errores de masa o centro de masa, amortiguamiento mal identificado, retardos, saturaciones ni perturbaciones externas. El damping simulado solo disipa velocidad; no estima ni cancela una fuerza externa persistente. Un controlador de posición o impedancia puede añadir realimentación, pero queda fuera de esta demostración y se trata en los [apartados de control](Interaccion-y-validacion#a10). El par requerido cuando existe una fuerza externa depende también de su esfuerzo generalizado; el vector $g(q)$ no lo cancela.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Usar un orden articular distinto al del vector | Comprueba que la lista ordenada de joints del YAML coincide con la cadena del URDF y el plugin de Gazebo. |
| Interpretar el cambio de postura como retorno a una referencia | La fuerza externa mueve el brazo; $g(q)$ se recalcula en la nueva postura y no ordena volver. |
| Esperar que $g(q)$ anule una fuerza externa | La compensación solo modela la gravedad propia; la fuerza aplicada puede seguir desplazando el robot. |
| Confundir amortiguamiento con retorno a la postura inicial | El damping reduce la velocidad; el brazo queda en la postura alcanzada, sin seguir una referencia. |
| Confundir persistencia del movimiento con caída por gravedad | Comprueba si el brazo permanece quieto antes de aplicar la fuerza y compara la aceleración con compensación activada/desactivada. |
| Comparar ejecuciones con posturas iniciales distintas | Reinicia la escena con el mismo YAML y cambia solo `enabled`. |

#### 💡 Resumen

El vector $g(q)$ calcula los esfuerzos para compensar la gravedad en la configuración actual. En la prueba gráfica del UR5e, el brazo sostuvo la mayoría de las posturas observadas, con desviaciones residuales; el amortiguamiento articular redujo la velocidad al soltarlo. El cálculo cambia con la postura y no ordena regresar. El control de trayectorias servirá para evaluar después la calidad global del modelo dinámico.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [Modelo dinámico](#a6) | Define $g(q)$ como término de la dinámica inversa. |
| [Interacción y control de impedancia](Interaccion-y-validacion#a10) | La realimentación puede tratar errores y perturbaciones que la compensación no rechaza. |
| [Controladores](https://github.com/IvanCS-Chenfu/Controladores/wiki) | Contiene fundamentos generales de realimentación. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, cap. 8](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Ecuación dinámica de cadenas abiertas y término gravitatorio. |
| [Modern Robotics, control con par/fuerza, parte 3](https://modernrobotics.northwestern.edu/nu-gm-book-resource/11-4-motion-control-with-torque-or-force-inputs-part-3-of-3/) | La compensación gravitatoria aparece como término del modelo dentro de un controlador de movimiento. |
| [Pinocchio: Main features](https://gepettoweb.laas.fr/doc/stack-of-tasks/pinocchio/devel/doxygen-html/md_doc_a_features_intro.html) | RNEA calcula esfuerzos dinámicos y efectos gravitatorios con entradas apropiadas. |
| [Gazebo Sim: Joint API](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1Joint.html) | La interfaz de joint permite aplicar el esfuerzo calculado durante la simulación. |
| [Especificación de joints de SDFormat](https://sdformat.org/spec/1.7/joint/) | El damping articular representa amortiguamiento viscoso dependiente de la velocidad en la simulación. |
| [Gazebo Harmonic: mundos SDF](https://gazebosim.org/docs/harmonic/sdf_worlds/) | Define el paso de física y el factor de tiempo real usados para acompasar la simulación. |

#### 🔧 Recursos prácticos

- **Paquete ROS 2 implementado localmente:** `manipulator_gravity` calcula $g(q)$ desde el modelo URDF para SCARA RRP, UR5e o Kinova Gen3 usando el estado publicado por Gazebo. `manipulator_gz_gravity` puentea y aplica el vector a los joints en su orden configurado; si no llegan comandos recientes, el plugin deja de mantener el último esfuerzo. El parámetro `enabled` permite activarlo/desactivarlo. El damping está definido en los URDF de simulación y Gazebo lo aplica de forma pasiva; el controlador solo envía $g(q)$. La escena inicia cada brazo en una configuración configurada, sin mesa, para aislar la compensación.
- **Validación dinámica:** $g(q)$ se contrastó con la derivada numérica de la energía potencial en los tres modelos. El usuario comprobó gráficamente el UR5e: sostiene la mayoría de las posturas probadas, aunque con desviaciones; el resultado es una validación cualitativa, no una certificación de la exactitud dinámica completa.
- **Interacción con Gazebo:** con el UR5e, el arrastre con `MouseDrag` cambia la postura y el vector $g(q)$; el amortiguamiento reduce la velocidad al soltarlo. El controlador aplica solo compensación gravitatoria, sin una referencia de posición.
- **Registro y gráfica implementados:** el CSV registra $q$, $\dot q$, $g(q)$, $B\dot q$ y el esfuerzo de gravedad enviado por articulación; `plot_gravity_log` dibuja configuración y esfuerzos frente al tiempo.
- **Vídeo pendiente:** mostrar primero el brazo en reposo con compensación, aplicar una fuerza breve con `MouseDrag` y soltarlo. Observar cómo $q$ y $g(q)$ cambian durante el desplazamiento y cómo $B\dot q$ disipa velocidad, sin retornar a la postura original. Comparar con `enabled` desactivado desde la misma postura inicial.

## <a id="a8"></a>8. Control de seguimiento de trayectorias

**Pregunta que responde:** ¿cómo hacer que el brazo siga una referencia variable en el tiempo? La generación de la trayectoria es un problema distinto: aquí se estudia el seguimiento de una referencia ya definida.

### 🧠 Mapa del apartado

```mermaid
flowchart LR
    A["8.1 Referencia y error"] --> B["8.2 Espacio articular o cartesiano"]
    click A "#s8-1" "Ir a seguimiento y error"
    click B "#s8-2" "Ir a control articular/cartesiano"
```

### 📚 Fuentes del apartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, cap. 9: Trajectory Generation](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Diferencia entre trayectoria temporal y movimiento de referencia |
| [Modern Robotics, cap. 11: Robot Control](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Control de movimiento con entradas de velocidad, par o fuerza |

### <a id="s8-1"></a>8.1. Generación y seguimiento articular por torque

En este subapartado se ejecuta una trayectoria en espacio articular para SCARA RRP, UR5e o Kinova Gen3. La GUI ofrece un control deslizante por joint para elegir el destino y un control común para la duración. Cada movimiento empieza desde las posiciones y velocidades medidas en `/joint_states` y termina en el destino con velocidad final cero. Los joints rotativos se muestran en grados; el joint prismático del SCARA se muestra en metros. Internamente las referencias usan radianes y metros.

#### Trayectoria cúbica

Para cada joint, el generador ajusta un polinomio de tercer grado

$$
q_d(t)=a_0+a_1t+a_2t^2+a_3t^3,\qquad 0\leq t\leq t_f,
$$

que satisface $q_d(0)=q_0$, $\dot q_d(0)=\dot q_0$, $q_d(t_f)=q_f$ y $\dot q_d(t_f)=0$. Los valores iniciales proceden del estado medido al recibir el objetivo. La posición es cúbica, la velocidad cuadrática y la aceleración lineal en el tiempo. El paquete reutiliza la clase `GenTrayPol3` de `lib_tray` y publica cada muestra de $q_d$, $\dot q_d$ y $\ddot q_d$.

#### Seguimiento por torque

El controlador obtiene la posición $q$ y velocidad $\dot q$ actuales de `/joint_states`. Para joints continuos, el error de posición se reduce al ángulo equivalente de menor magnitud. La aceleración de comando combina la aceleración de referencia y una realimentación PD:

$$
e=q_d-q,\qquad \dot e=\dot q_d-\dot q,\qquad
\ddot q_{cmd}=\ddot q_d+K_p e+K_d\dot e.
$$

El modelo dinámico calcula el esfuerzo requerido para producir esa aceleración:

$$
\tau_{modelo}=M(q)\ddot q_{cmd}+c(q,\dot q)+g(q)+B\dot q.
$$

En la implementación se utiliza `RigidBodyDynamics.inverse_dynamics` del Trabajo Final, que ejecuta RNEA sobre el URDF e incluye el amortiguamiento viscoso declarado. Devuelve exactamente el mismo esfuerzo que `RigidBodyDynamics.compute(...).torque`, pero evita construir CRBA, la matriz de masa y los términos que el lazo no necesita. El temporizador del controlador trabaja a 200 Hz nominales, con periodo configurable. El esfuerzo se adapta a la convención de Gazebo configurada por joint y se limita al máximo que declara el URDF. Una pérdida de actualización de `/joint_states` detiene el envío de esfuerzos. **Detener y sostener** cancela la trayectoria y usa la postura medida como destino de sostén; al finalizar normalmente, el controlador sostiene el destino pedido.

#### GUI, ejecución y registro

El paquete `manipulator_joint_trajectory` lanza escena, bridges, generador, controlador y GUI. Se selecciona un brazo con el argumento `robot` (`scara_rrp`, `ur5e` o `kinova_gen3`). Desde `repo/Ejercicios/8-Trayectorias/Gazebo`, tras cargar ROS 2, Gazebo y el workspace del Trabajo Final:

```bash
colcon build --merge-install
source install/setup.bash
ros2 launch manipulator_joint_trajectory trajectory.launch.py robot:=ur5e
```

Los argumentos `headless:=true` y `gui:=false` permiten ocultar Gazebo o la interfaz de control, respectivamente. Al ejecutar se registra en `/tmp/manipulator_robot/` un CSV con tiempos, referencia, medición, error, aceleración ordenada, esfuerzo del modelo, esfuerzo aplicado y saturación. El registro conserva dos segundos de sostén tras finalizar o detener el movimiento. Para generar dos gráficas desde ese archivo:

```bash
ros2 run manipulator_joint_trajectory plot_log /tmp/manipulator_robot/joint_trajectory_ur5e_<fecha>.csv
```

La primera gráfica compara referencia y posición medida; la segunda muestra error y esfuerzo aplicado. Conviene observar el error durante todo el movimiento y comprobar que el actuador no esté saturado, no solo comparar la postura final.

#### Resultados de seguimiento en Gazebo

Las figuras muestran pruebas de 2 s con destinos articulares moderados, registradas con los modelos y parámetros de este repositorio. La referencia se traza en azul y la medida en naranja. Las diferencias transitorias muestran el error de seguimiento; en el SCARA, invertir el signo enviado para el joint prismático hacía que se alejara del objetivo. Con el signo positivo la medida se aproxima al destino. Esta convención de puente no cambia el signo de $g(q)$ calculado por el modelo.

| Robot | Posición deseada y medida | Error y esfuerzo aplicado |
|---|---|---|
| SCARA RRP | ![Seguimiento de posición del SCARA RRP](images/scara_rrp_seguimiento_posicion.png) | ![Error y esfuerzo del SCARA RRP](images/scara_rrp_seguimiento_error_esfuerzo.png) |
| UR5e | ![Seguimiento de posición del UR5e](images/ur5e_seguimiento_posicion.png) | ![Error y esfuerzo del UR5e](images/ur5e_seguimiento_error_esfuerzo.png) |
| Kinova Gen3 | ![Seguimiento de posición de Kinova Gen3](images/kinova_gen3_seguimiento_posicion.png) | ![Error y esfuerzo de Kinova Gen3](images/kinova_gen3_seguimiento_error_esfuerzo.png) |

Las figuras se regeneraron tras reiniciar el equipo, sin otras simulaciones activas y con Gazebo headless. Cada prueba duró 2 s, empezó desde las posiciones medidas y usó colas de estado/referencia de una muestra; se aplicaron pasos de $+0.05/-0.05$ rad a los joints rotativos y $+0.01$ m al prismático SCARA. Ningún ensayo saturó el esfuerzo. Los errores pico fueron $1.68\times10^{-4}$ rad y $0.032$ mm en SCARA, $0.0101$ rad en la muñeca 3 del UR5e y $0.0106$ rad en el joint 7 de Gen3. Los residuos máximos al final fueron $3.0\times10^{-8}$ rad en SCARA, $0.00251$ rad en UR5e y $0.00219$ rad en Gen3. Los picos bajaron notablemente frente a los ensayos previos con carga/jitter altos; el residuo terminal del UR5e no mejoró en la misma proporción. Como también se cambió de GUI a headless, no se puede atribuir toda la diferencia únicamente al reinicio. Estos ensayos muestran mejor seguimiento bajo baja carga, pero no certifican el modelo ni un ajuste final del controlador.

La temporización respalda que la ejecución anterior contribuía al desfase. Tras el reinicio, el periodo nominal de 5 ms tuvo percentil 95 de 5.22 ms en SCARA, 5.06 ms en UR5e y 5.10 ms en Gen3. La edad p95 de `/joint_states` fue de 1.36, 1.16 y 1.21 ms; la de la referencia, 2.53, 3.73 y 1.15 ms. RNEA consumió menos de 0.92 ms de CPU en p95 en los tres brazos. En los ensayos anteriores el periodo p95 llegó a 17.7 ms y las edades de estado/referencia rondaron 18–20 ms. La comparación sugiere que la carga y el jitter explicaban buena parte del error transitorio; no separa por completo el efecto de reiniciar el sistema del modo headless. La consistencia numérica interna de la dinámica sí se verificó por separado, pero todavía no se ha demostrado que todos los parámetros dinámicos del URDF coincidan con los usados por Gazebo. Por tanto, las figuras diagnostican el seguimiento, pero no certifican el modelo ni un ajuste final del controlador.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Confundir grados de la GUI con radianes del modelo | Mantén explícita la conversión en la interfaz; ROS y la dinámica reciben radianes. |
| Construir la curva desde una postura nominal y no desde la medida | Captura $q_0$ y $\dot q_0$ de `/joint_states` al recibir cada objetivo. |
| Dejar la referencia activa al terminar | Publica el punto final, detén el generador y cambia el controlador a sostén del destino. |
| Enviar el esfuerzo correcto con la convención de signo equivocada | Comprueba el sentido del movimiento y valida por joint el signo específico del bridge de Gazebo. |
| Evaluar solo el error final | Revisa la curva completa, el CSV, los esfuerzos y la columna de saturación. |

#### 💡 Resumen

La GUI produce un destino y una duración. `GenTrayPol3` genera la referencia cúbica desde la medida actual; el controlador usa $q$, $\dot q$ y sus errores para ordenar aceleración y calcular el esfuerzo mediante dinámica inversa. La comparación entre referencia y estado real permite evaluar el seguimiento durante el movimiento.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [6. Modelo dinámico del manipulador](#a6) | Calcula los esfuerzos inversos que requiere la aceleración ordenada. |
| [7. Compensación por gravedad](#a7) | El término $g(q)$ forma parte del esfuerzo aplicado en cada muestra. |
| [Límites de movimiento](Cinematica-y-restricciones#s5-4) | Restringen los destinos disponibles y los esfuerzos se limitan según el URDF. |
| [8.2. Seguimiento articular y cartesiano](#s8-2) | Extenderá la referencia de destino a poses cartesianas usando el MCI. |

#### 📚 Bibliografía y fuentes

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, cap. 9: Trajectory Generation](https://modernrobotics.northwestern.edu/chapters/chapter9/) | Generación de trayectorias polinómicas y condiciones temporales. |
| [Modern Robotics, 11.4: Motion Control with Torque or Force Inputs](https://modernrobotics.northwestern.edu/nu-gm-book-resource/11-4-motion-control-with-torque-or-force-inputs-part-1-of-3/) | Control proporcional/derivativo y seguimiento con entrada de torque o fuerza. |
| Implementación `GenTrayPol3` de `lib_tray` reutilizada en el paquete | Cálculo de coeficientes cúbicos y evaluación de posición, velocidad y aceleración. |

#### 🔧 Recurso pendiente

- **TODO — Vídeos:** grabar tres vídeos, uno del SCARA RRP, otro del UR5e y otro de Kinova Gen3, mostrando cada brazo mientras ejecuta una trayectoria. Acompañar cada movimiento con sus gráficas CSV de referencia y medida para relacionar lo observado con el error de seguimiento. El usuario realizará las grabaciones.

### <a id="s8-2"></a>8.2. Seguimiento articular y cartesiano

Este subapartado ejecuta una ruta del efector en coordenadas respecto de `base_link`. La GUI permite introducir $x,y,z$ en metros, roll/pitch/yaw en grados, duración y **N**, el número entero de puntos que se usan para la interpolación. N incluye tanto la pose inicial medida como la meta; el valor inicial es 101 y se admiten entre 2 y 1001.

#### De la pose cartesiana a la referencia articular

Al recibir una meta, el planificador calcula la pose inicial con el MCD aplicado al último `/joint_states` completo. La posición se interpola en línea recta y la orientación sigue el arco geodésico más corto en $SO(3)$. Una ley temporal quíntica lleva el progreso de cero a uno con velocidad y aceleración nulas en ambos extremos.

El planificador evalúa esa pose en N instantes equiespaciados y resuelve el MCI DLS en cada uno. La configuración de un punto sirve como semilla del siguiente para conservar la rama articular. Antes de iniciar el movimiento, genera una interpolación quíntica de Hermite entre las soluciones articulares y la comprueba a la frecuencia del controlador. Así N controla el muestreo de la trayectoria cartesiana y del MCI, mientras las referencias articulares siguen actualizándose a 200 Hz.

La planificación se rechaza antes de mover el brazo si el MCI no alcanza alguna muestra dentro de tolerancia, una articulación cruza sus límites, aparece un salto superior al permitido, el Jacobiano queda demasiado próximo a singularidad o el MCD de la interpolación articular se separa demasiado del camino cartesiano. El estado de la GUI informa la causa; si el error se debe a la aproximación entre muestras, se puede aumentar N. Una pose completa de seis componentes también puede ser incompatible con el SCARA, cuyas articulaciones no permiten alcanzar cualquier orientación.

#### Seguimiento por torque y ejecución

Una vez validada toda la ruta, se publican en el tópico de referencia la posición, velocidad y aceleración articulares deseadas. El paquete reutiliza el controlador computed-torque de 8.1, que lee la medida articular, calcula los errores PD y obtiene esfuerzos mediante la dinámica inversa RNEA. Por tanto, el MCI genera la referencia; la dinámica y el lazo articular existentes producen los torques.

El paquete independiente `manipulator_cartesian_trajectory` lanza escena, bridges, planificador, controlador y GUI. Su uso es:

```bash
cd /ruta/a/8-Trayectorias/Gazebo
colcon build --merge-install
source install/setup.bash
ros2 launch manipulator_cartesian_trajectory cartesian.launch.py robot:=ur5e
```

La GUI presenta los campos de pose, duración y N, además de **Calcular y ejecutar** y **Detener y sostener**. Espera a que el brazo esté en reposo antes de aceptar una nueva meta. Los tópicos ROS se aíslan por robot bajo `/manipulator/cartesian_trajectory/<robot>/`, de modo que no se mezclan las medidas ni los vectores de esfuerzo con una instancia de 8.1 que siga abierta.

#### Comprobación interactiva del lanzamiento

Se abrió Gazebo junto con el GUI cartesiano seleccionando el UR5e (6DoF) con el comando anterior. El puente recibió el modelo UR5e y el planificador se inició con `tool0` como eslabón final. El usuario probó la interfaz y confirmó que funciona correctamente. Esta comprobación valida el arranque interactivo del paquete; los resultados cuantitativos de los tres robots que siguen proceden de las ejecuciones headless descritas abajo.

Cada ejecución escribe un registro cartesiano con las poses pedidas y medidas, errores, desviación del camino interpolado y valor singular mínimo. El controlador guarda en otro CSV las referencias articulares, medidas, errores, esfuerzos y saturación. El comando siguiente consume ambos registros y genera cuatro figuras:

```bash
ros2 run manipulator_cartesian_trajectory plot_cartesian_log \
  /tmp/manipulator_robot/cartesian_trajectory_ur5e_<fecha>.csv \
  /tmp/manipulator_robot/cartesian_joint_control_ur5e_<fecha>.csv \
  --robot ur5e --output-prefix /ruta/a/repo/Figuras/8-Trayectorias/cartesiano/ur5e
```

#### Resultados de seguimiento en Gazebo

Se validó cada brazo en una ejecución headless de 2 s con N=31. Las metas se obtuvieron aplicando pequeños cambios articulares conocidos a la postura inicial y calculando después su pose con el MCD, por lo que las tres metas de prueba eran alcanzables. Ninguna ejecución saturó esfuerzos. Las gráficas permiten distinguir tres cosas: la pose deseada frente a la medida por Gazebo, el error de seguimiento frente al error geométrico de interpolación, y las referencias articulares y esfuerzos que generó el controlador.

##### SCARA RRP

El error pico fue 0.084 mm en posición y $2.59\times10^{-4}$ rad en orientación; el error articular pico fue $3.02\times10^{-5}$ rad. No hubo saturación.

| Pose deseada, medida y MCD de referencia | Error cartesiano e interpolación |
|---|---|
| ![Pose cartesiana deseada y medida del SCARA RRP](images/scara_rrp_cartesiana.png) | ![Errores cartesianos del SCARA RRP](images/scara_rrp_errores_cartesianos.png) |

| Seguimiento articular | Esfuerzo aplicado |
|---|---|
| ![Seguimiento articular del SCARA RRP](images/scara_rrp_articular.png) | ![Esfuerzos del SCARA RRP](images/scara_rrp_esfuerzos.png) |

##### UR5e

El error pico fue 0.084 mm en posición y 0.00522 rad en orientación. El error articular pico fue 0.00543 rad y el error articular terminal máximo, 0.00123 rad. No hubo saturación.

| Pose deseada, medida y MCD de referencia | Error cartesiano e interpolación |
|---|---|
| ![Pose cartesiana deseada y medida del UR5e](images/ur5e_cartesiana.png) | ![Errores cartesianos del UR5e](images/ur5e_errores_cartesianos.png) |

| Seguimiento articular | Esfuerzo aplicado |
|---|---|
| ![Seguimiento articular del UR5e](images/ur5e_articular.png) | ![Esfuerzos del UR5e](images/ur5e_esfuerzos.png) |

##### Kinova Gen3

El error pico fue 0.123 mm en posición y 0.00450 rad en orientación. El error articular pico fue 0.00476 rad y el error articular terminal máximo, 0.00095 rad. No hubo saturación.

| Pose deseada, medida y MCD de referencia | Error cartesiano e interpolación |
|---|---|
| ![Pose cartesiana deseada y medida de Kinova Gen3](images/kinova_gen3_cartesiana.png) | ![Errores cartesianos de Kinova Gen3](images/kinova_gen3_errores_cartesianos.png) |

| Seguimiento articular | Esfuerzo aplicado |
|---|---|
| ![Seguimiento articular de Kinova Gen3](images/kinova_gen3_articular.png) | ![Esfuerzos de Kinova Gen3](images/kinova_gen3_esfuerzos.png) |

En los tres robots, el MCD de la referencia articular queda cerca de la ruta cartesiana: la desviación pico fue 0.084 mm y $2.44\times10^{-4}$ rad en SCARA, 0.067 mm y $1.75\times10^{-4}$ rad en UR5e, y 0.052 mm y $9.6\times10^{-5}$ rad en Gen3. La diferencia entre esas curvas y la medida muestra el error dinámico del seguimiento; fue mayor en orientación en UR5e y Gen3 que en SCARA, aunque sus errores articulares finales quedaron por debajo de 0.0013 rad. Los esfuerzos aplicados permanecieron dentro de los límites URDF.

Son recorridos cortos y de amplitud pequeña, adecuados para verificar la cadena GUI→interpolación→MCI→referencia→control por torque. No prueban rutas extensas, metas cercanas a singularidades ni equivalencia física entre los parámetros dinámicos del URDF y Gazebo. No apareció una desviación sistemática que justifique cambiar por ahora los apartados 6 o 7; esa conclusión se limita a estas pruebas.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Elegir una N demasiado baja | El MCI o la comprobación del camino pueden rechazar la ruta por salto articular o desviación; aumenta N y vuelve a calcular. |
| Introducir una pose cartesiana imposible | La GUI informa el error del MCI y no inicia el movimiento; comprueba el alcance, la orientación y los límites del brazo. |
| Ignorar la proximidad a una singularidad | Revisa el valor singular mínimo del plan; el planificador rechaza rutas bajo el umbral configurado. |
| Interpretar una ruta interpolada como una línea seguida exactamente por el brazo | Compara la pose cartesiana pedida con el MCD de la referencia articular y con la pose medida en Gazebo. |

#### 💡 Resumen

El seguimiento cartesiano interpola la pose del efector, resuelve el MCI en N muestras y entrega una referencia articular suave al mismo controlador por torque de 8.1. Las gráficas separan el error de interpolación del error real de seguimiento y muestran también estados articulares y esfuerzos.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [Jacobianos](Cinematica-y-restricciones#a4) | Conectan velocidades articulares y cartesianas. |
| [Singularidades](Cinematica-y-restricciones#s5-2) | Condicionan seguimiento en espacio cartesiano. |
| [8.1. Seguimiento articular por torque](#s8-1) | Proporciona el controlador computed-torque reutilizado por este paquete. |
| [Control de fuerza](Interaccion-y-validacion#a11) | Añade regulación de interacción cuando el efector está en contacto. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, cap. 9: Trajectory Generation](https://modernrobotics.northwestern.edu/chapters/chapter9/) | Parametrización temporal de una trayectoria y perfiles de movimiento. |
| [Modern Robotics, cap. 5](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Cinemática directa, inversa y relación de velocidad mediante el Jacobiano. |
| [Modern Robotics, 11.4: Motion Control with Torque or Force Inputs](https://modernrobotics.northwestern.edu/nu-gm-book-resource/11-4-motion-control-with-torque-or-force-inputs-part-1-of-3/) | Control computed-torque con realimentación articular, reutilizado desde 8.1. |

#### 🔧 Recursos pendientes

- **TODO — Vídeo del SCARA RRP:** grabar una trayectoria cartesiana alcanzable con Gazebo y la GUI visibles; mostrar la traslación del joint prismático y las gráficas sincronizadas de pose deseada, medida, error, referencia articular y esfuerzo. El vídeo debe ayudar a relacionar el movimiento del SCARA con sus tres grados de libertad y sus restricciones de orientación. El usuario realizará la grabación.
- **TODO — Vídeo del UR5e:** grabar una trayectoria cartesiana alcanzable con la GUI y Gazebo visibles; mostrar el recorrido del efector y las gráficas de pose deseada/medida, error, referencia articular y esfuerzo para sus seis grados de libertad. El usuario realizará la grabación.
- **TODO — Vídeo de Kinova Gen3:** grabar una trayectoria cartesiana alcanzable con la GUI y Gazebo visibles; mostrar el movimiento y las gráficas de pose deseada/medida, error, referencia articular y esfuerzo, relacionando la solución articular continua con sus siete joints. El usuario realizará la grabación.

---

## 🧭 Navegación

- ⬅️ [Cinemática y restricciones](Cinematica-y-restricciones)
- ➡️ [Interacción y validación](Interaccion-y-validacion)
- 🏠 [Inicio de esta wiki](Home)
