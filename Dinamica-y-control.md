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

  - [8.1. Referencia, estado y error](#s8-1)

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

El apartado compara modelos de cuerpo rígido con gravedad fija. Los cálculos principales no incluyen fricción ni fuerzas externas; ambas pueden aparecer en modelos más completos, pero no se incorporan a los CSV de esta unidad. El término $c$ se comparará como vector. Aunque a veces se escribe $c=C(q,\dot q)\dot q$, la matriz $C$ no es única si no se fija una convención, así que comparar sus entradas sin definirla no sería una comparación justa.

#### Qué representa cada término

- $M(q)\ddot q$: parte del par asociada a la aceleración articular; depende de la postura y de la distribución de masa.
- $c(q,\dot q)$: contribución que aparece por las velocidades y el acoplamiento entre enlaces.
- $g(q)$: esfuerzo requerido para compensar el peso en esa postura.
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

#### Diagrama de los dos recorridos

El esquema separa el recorrido energético de Euler–Lagrange y las dos pasadas recursivas de Newton–Euler. Ambos parten del mismo modelo de cuerpos rígidos y llegan a la ecuación articular. En este apartado solo se calculan y comparan magnitudes.

![Comparación de los cálculos de dinámica mediante Euler–Lagrange y Newton–Euler](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/6-Dinamica/diagrama-metodos-dinamica.svg)

### <a id="s6-2"></a>6.2. Cálculo simbólico de la dinámica y comparación de métodos

Se calculan con dos formulaciones las matrices y vectores del mismo modelo rígido:

$$
M(q)\ddot q+c(q,\dot q)+g(q)=\tau.
$$

El resultado de la wiki permanece **simbólico**: cada elemento se expresa en función de las coordenadas articulares y sus velocidades/aceleraciones. Las tablas insertan un SVG por celda, como en MCD y Jacobiano. La matriz $M$ es simétrica, así que las dos celdas que representan $M_{ij}=M_{ji}$ comparten el mismo SVG. Las expresiones extensas se pueden desplegar desde la celda para mantener legibles las tablas. Para mantener manejables las expresiones más extensas del Gen3, algunos SVG definen subexpresiones auxiliares en el propio recurso; cada definición incluye sus senos y cosenos explícitos y no depende de valores articulares. Los CSV contienen las mismas expresiones como fórmulas de hoja de cálculo y una tabla editable de entradas; al cambiar $q$, $\dot q$, $\ddot q$ o gravedad, se recalculan las salidas y las diferencias entre formulaciones. Las cifras iniciales del CSV son una configuración de evaluación, no matrices numéricas de la explicación teórica.

Se usan el SCARA RRP, UR5e y Kinova Gen3 del proyecto, con sus parámetros rígidos actuales. En SCARA las masas e inercias simplificadas son **estimaciones geométricas**. La gravedad es una entrada editable del CSV y se expresa en el marco base del modelo. No se incluyen fricción, fuerzas externas, Pinocchio ni control. En SCARA, $q_3$ es prismática y se expresa en metros; $q_1,q_2$ son ángulos en radianes.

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
\tau=M(q)\ddot q+c(q,\dot q)+g(q).
$$

Primero se suma la contribución traslacional y rotacional de cada cuerpo para obtener $M$; después $U$ y su gradiente proporcionan $g$; las derivadas de $M$ forman el vector de Christoffel $c$; finalmente se combinan con $\ddot q$ para obtener $\tau$. No se presenta una matriz $C$ porque no es única: se comparará el vector $c=C\dot q$.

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

La tabla contiene solo escalares de este ejemplo reducido, no matrices ni vectores numéricos de los tres brazos. Para SCARA RRP, UR5e y Kinova Gen3, las salidas siguen expresadas simbólicamente en las tablas SVG; los CSV son los recursos para evaluarlas con sus entradas editables. En una cadena de varias articulaciones, CRBA propaga inercias compuestas y ABA reduce recursivamente inercias y fuerzas articuladas; el cálculo de una articulación sirve para ver la aritmética elemental, no para sustituir esas recursiones.

Este apartado compara las salidas de Euler–Lagrange y Newton–Euler. RNEA, CRBA y ABA se caracterizan por sus entradas, pasos y magnitudes de salida; no se usa Pinocchio ni se implementa un controlador.

#### Comparación entre Euler–Lagrange y Newton–Euler

Los métodos describen la misma dinámica mediante operaciones distintas: derivadas de energías frente a balances locales recursivos. Las matrices $M$ son simétricas, y cada entrada y componente de $M,c,g,\tau$ tiene la misma forma al desarrollar seno y coseno. Los CSV mantienen bloques de salida separados para cada método y calculan las diferencias elemento a elemento. Con las entradas iniciales, estas diferencias son residuos de evaluación; si se modifica la tabla, se vuelven a calcular.

La comparación se hace sobre $M$, $c$, $g$ y $\tau$, no solo sobre pares finales. En $M$ se revisan simetría y discrepancias entrada a entrada; para los vectores, se resta cada componente. Una diferencia puede revelar marcos, signo gravitatorio, unidad, parámetros inerciales o error de evaluación inconsistentes. La igualdad matemática no convierte las inercias estimadas del SCARA en medidas físicas.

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

**Pregunta que responde:** ¿qué par debe aplicarse para evitar que el peso del brazo cambie una postura cuando el robot está quieto?

### 🧠 Mapa del apartado

```mermaid
flowchart LR
    A["7.1 Pares gravitatorios"] --> B["Aplicación y límites"]
    click A "#s7-1" "Ir a pares de gravedad"
    click B "#s7-1" "Ir a aplicación y límites"
```

### <a id="s7-1"></a>7.1. Pares para sostener una postura

Bajo la convención de la ecuación dinámica anterior, si el robot está en reposo y no hay aceleración ni fuerza externa, el par requerido para equilibrar la gravedad es

$$
\tau_g = g(q).
$$

El signo depende de cómo se defina $g(q)$ y del sentido del par del actuador. Una comprobación física simple es verificar que el comando de compensación se opone al par gravitatorio que cae sobre el brazo.

#### Dependencia de postura y modelo

La contribución de gravedad cambia con la configuración: al mover un enlace, cambia el brazo de palanca de su peso respecto a cada articulación. Un brazo puede requerir poco par en una postura y mucho en otra.

La compensación no es un controlador completo de trayectoria. Puede reducir el error de sostén, pero no corrige por sí sola fricción, retardo, errores de masa, saturación o fuerzas externas. Una estructura habitual añade realimentación de posición/velocidad al término de gravedad, con fundamentos de control enlazados a [Controladores](https://github.com/IvanCS-Chenfu/Controladores/wiki).

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Aplicar el signo de $g(q)$ sin comprobar convención | Prueba a velocidad cero y observa si el esfuerzo calculado se opone al peso. |
| Llamar “control por gravedad” a una compensación completa | Distingue el término feedforward de realimentación y estabilidad. |
| Esperar compensación exacta con inertias incorrectas | Mide el error de sostén y documenta incertidumbre de masa/centro de masa. |
| Usar compensación con interfaz que no admite pares | Comprueba qué variable de mando puede recibir la plataforma, sin asumirla. |

#### 💡 Resumen

La compensación calcula el término de gravedad para una postura. Reduce el esfuerzo de sostén en el modelo, pero depende de parámetros físicos y no reemplaza a un controlador realimentado.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [Modelo dinámico](#a6) | Define el término $g(q)$ y sus supuestos. |
| [Control de impedancia](Interaccion-y-validacion#a10) | La compensación puede facilitar una respuesta de interacción deseada. |
| [Controladores](https://github.com/IvanCS-Chenfu/Controladores/wiki) | Contiene fundamentos generales de realimentación. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, cap. 8](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Gravedad dentro de la ecuación dinámica de cadenas abiertas. |
| [Pinocchio: Main features](https://gepettoweb.laas.fr/doc/stack-of-tasks/pinocchio/devel/doxygen-html/md_doc_a_features_intro.html) | RNEA puede calcular efectos gravitatorios con entradas apropiadas. |

#### 🔧 Recursos prácticos pendientes

- **TODO — Código, paquete de compensación:** calcular $g(q)$, aplicar compensación en el backend de simulación disponible y registrar la postura.
- **TODO — Gráfica:** representar pares gravitatorios de cada articulación a lo largo de varias posturas.
- **TODO — Vídeo:** comparar sostén con y sin compensación, mostrando tanto movimiento como el vector de pares calculado.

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

### <a id="s8-1"></a>8.1. Referencia, estado y error

Una trayectoria contiene valores deseados que cambian con el tiempo; en seguimiento articular puede expresarse como $(q_d(t),\dot q_d(t),\ddot q_d(t))$. El robot tiene estados medidos o estimados $(q(t),\dot q(t))$. Un error de posición articular sencillo es $e=q_d-q$, aunque el tratamiento de una articulación continua debe considerar el camino angular más corto según la tarea.

En control cartesiano, la referencia describe pose y a menudo velocidad del efector. Su error requiere comparar poses en un marco común; restar componentes de orientación como números ordinarios puede fallar cuando cambia la parametrización.

#### Generar no es seguir

La generación decide qué referencia temporal se desea recorrer, con condiciones iniciales/finales y restricciones. El controlador compara referencia y estado y produce comandos. Esta wiki no duplica las curvas polinómicas ni otros métodos generales: enlaza a [Métodos Matemáticos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki), donde la generación de trayectorias está prevista.

#### Muestreo, retardo y métricas

La referencia se evalúa y el controlador actualiza a una frecuencia finita. Retardos, periodos variables, saturaciones y ruido pueden aumentar el error. Para comparar controladores, se registran los mismos datos y se usan métricas como error máximo, error cuadrático medio, suavidad de comando y violaciones de límites.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Llamar trayectoria a una lista de puntos sin tiempo | Aclara si hay parametrización temporal y qué derivadas están disponibles. |
| Comparar poses en marcos diferentes | Lleva referencia y medición a un marco común. |
| Evaluar solo la posición final | Registra error durante todo el movimiento y comandos aplicados. |
| Ignorar retardo y frecuencia de actualización | Mide timestamps y compara el periodo real con el esperado. |

#### 💡 Resumen

El seguimiento usa una referencia temporal y un estado real para calcular un error y emitir órdenes. Generación de referencia y control de seguimiento son etapas distintas.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [Generación de trayectorias](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki) | Aporta la referencia que el controlador consumirá. |
| [Límites de movimiento](Cinematica-y-restricciones#s5-4) | Restringen la referencia y el comando. |
| [Impedancia](Interaccion-y-validacion#a10) | Define una dinámica objetivo durante interacción, además del seguimiento de pose. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, caps. 9 y 11](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Referencias temporales y control de movimiento. |

#### 🔧 Recursos prácticos pendientes

- **TODO — Código:** consumir una referencia generada en otra herramienta y registrar estados, errores, saturación y tiempos sin implementar el generador aquí.
- **TODO — Gráfica:** mostrar referencia y estado medido junto al error articular durante todo el movimiento.
- **TODO — Vídeo:** ejecutar una trayectoria lenta en los tres brazos y comparar desviación observable y gráfica.

### <a id="s8-2"></a>8.2. Seguimiento articular y cartesiano

En **seguimiento articular**, las referencias se definen por joint y el controlador trabaja directamente sobre $q$. En **seguimiento cartesiano**, la tarea se describe para el efector; se requiere transformar el error de tarea en movimiento articular mediante el MCI, el Jacobiano o un método de control operacional.

#### Seguimiento articular

Una ley proporcional-derivativa idealizada puede escribirse como

$$
\tau = K_p(q_d-q) + K_d(\dot q_d-\dot q) + g(q),
$$

si la interfaz permite mandar pares y si la convención de signos corresponde. Es un ejemplo conceptual; el desempeño depende de dinámica, ganancias, saturación, muestreo y actuadores. Los fundamentos generales de estabilidad y selección de ganancias se enlazan a [Controladores](https://github.com/IvanCS-Chenfu/Controladores/wiki).

#### Seguimiento cartesiano

El controlador cartesiano intenta regular posición/orientación del efector. Puede usar el Jacobiano para traducir velocidad de tarea en velocidad articular o el modelo dinámico para producir pares. La elección debe atender singularidades, redundancia, límites y colisiones. No basta con que la pose deseada sea alcanzable: el brazo también debe seguir una referencia temporal viable.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Suponer que un lazo articular produce una línea recta de herramienta | Calcula el MCD a lo largo de la referencia articular. |
| Suponer que seguir pose cartesiana evita límites | Verifica soluciones articulares y velocidad en cada instante. |
| Ignorar singularidad al convertir velocidad cartesiana | Monitoriza rango/condicionamiento y limita o modifica la tarea. |
| Comparar dos controladores con ganancias y condiciones distintas | Mantén iguales referencia, condiciones y métricas al comparar el backend del modelo. |

#### 💡 Resumen

El seguimiento articular regula variables de las juntas; el cartesiano regula el efector y requiere cinemática inversa/diferencial. Ambos deben evaluarse con límites, dinámica y error temporal.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [Jacobianos](Cinematica-y-restricciones#a4) | Conectan velocidades articulares y cartesianas. |
| [Singularidades](Cinematica-y-restricciones#s5-2) | Condicionan seguimiento en espacio cartesiano. |
| [Control de fuerza](Interaccion-y-validacion#a11) | Añade regulación de interacción cuando el efector está en contacto. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, cap. 11](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Movimiento controlado con entradas articulares y espacio operacional. |
| [Modern Robotics, cap. 5](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Relación de velocidad mediante Jacobiano. |

#### 🔧 Recursos prácticos pendientes

- **TODO — Código, paquete de control de trayectorias:** implementar un caso articular y otro cartesiano con métricas comunes; mostrar límites y estado del controlador.
- **TODO — Gráfica:** comparar errores, comandos y proximidad a límites/singularidades para ambas representaciones.
- **TODO — Vídeo:** mostrar el mismo objetivo en RViz2/Gazebo con referencias articulares y cartesianas.

---

## 🧭 Navegación

- ⬅️ [Cinemática y restricciones](Cinematica-y-restricciones)
- ➡️ [Interacción y validación](Interaccion-y-validacion)
- 🏠 [Inicio de esta wiki](Home)
