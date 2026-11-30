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

#### 🔧 Recursos prácticos pendientes

- **TODO — Diagrama:** contrastar el recorrido desde energía de Euler–Lagrange con la propagación de movimientos y fuerzas de Newton–Euler.

### <a id="s6-2"></a>6.2. Cálculo de la dinámica y comparación de métodos

Se comparan dos rutas para la **dinámica inversa**: Euler–Lagrange, que construye los términos a partir de las energías, y Newton–Euler, que obtiene los pares mediante recurrencias de fuerzas y momentos. En los tres robots se usan la misma postura, velocidad, aceleración, gravedad y parámetros inerciales del modelo de simulación. Así, una diferencia residual corresponde a la implementación numérica y no a entradas distintas.

La salida se organiza como

$$
M(q),\qquad c(q,\dot q),\qquad g(q),\qquad \tau=M\ddot q+c+g.
$$

Se muestra el **vector** $c$, no una matriz de Coriolis $C$, porque hay más de una matriz $C$ válida que satisface $C\dot q=c$. Para obtener $c$ en Euler–Lagrange se deriva numéricamente $M(q)$ mediante diferencias centrales; el paso es $10^{-5}$ rad para articulaciones rotativas y $10^{-6}$ m para la prismática. Las matrices se redondean a siete decimales; los CSV conservan más cifras.

#### Entradas comunes de los ejemplos

| Robot | $q$ | $\dot q$ | $\ddot q$ | Unidades articulares |
|---|---|---|---|---|
| SCARA RRP | $[0.35,-0.65,0.12]$ | $[0.25,-0.18,0.035]$ | $[-0.40,0.30,-0.05]$ | rad, rad, m; velocidades rad/s y m/s; aceleraciones rad/s² y m/s² |
| UR5e | $[0.25,-1.15,1.00,-0.45,0.85,-0.20]$ | $[0.15,-0.10,0.12,-0.08,0.06,-0.04]$ | $[-0.25,0.18,-0.12,0.10,-0.06,0.04]$ | rad, rad/s y rad/s² |
| Kinova Gen3 | $[0.20,-0.50,0.60,0.70,-0.40,0.50,0.30]$ | $[0.10,-0.12,0.09,-0.08,0.06,-0.04,0.03]$ | $[-0.15,0.12,-0.10,0.08,-0.06,0.04,-0.03]$ | rad, rad/s y rad/s² |

En todos los ejemplos $\mathbf g=[0,0,-9.81]\,\mathrm{m/s^2}$. Los tensores de inercia se transforman desde el marco del centro de masa al marco global antes de agregarlos. En el SCARA, masas e inercias son estimaciones geométricas simplificadas; sus resultados son ilustrativos. UR5e y Gen3 usan los parámetros presentes en sus modelos de simulación, incluido el empujador de 0.08 kg.

### Euler–Lagrange: desarrollo y resultados por robot

Se calcula la energía cinética de cada cuerpo a partir de su Jacobiano lineal $J_{v,i}$ y angular $J_{\omega,i}$:

$$
T=\frac12\sum_i\left(m_i\dot q^T J_{v,i}^T J_{v,i}\dot q+\dot q^T J_{\omega,i}^T I_i^{world}J_{\omega,i}\dot q\right)=\frac12\dot q^T M(q)\dot q.
$$

Por tanto,

$$M(q)=\sum_i\left(m_iJ_{v,i}^TJ_{v,i}+J_{\omega,i}^TI_i^{world}J_{\omega,i}\right),\quad
 g(q)=\frac{\partial U}{\partial q},\quad
 c_k=\sum_{i,j}\frac12\left(\frac{\partial M_{ki}}{\partial q_j}+\frac{\partial M_{kj}}{\partial q_i}-\frac{\partial M_{ij}}{\partial q_k}\right)\dot q_i\dot q_j.
$$

Este es el orden de cálculo para cada ejemplo: (1) transformar los marcos y centros de masa, (2) ensamblar $M$ sumando las contribuciones de todos los eslabones, (3) obtener $g$ de la energía potencial, (4) derivar $M$ para construir $c$, y (5) calcular $\tau=M\ddot q+c+g$.

#### SCARA RRP

La tercera articulación es prismática. El deslizador de 0.5552 kg aporta $0.5552\,\mathrm{kg}$ a $M_{33}$; al estar alineado con la gravedad, $g_3=-0.5552(9.81)=-5.446512\,\mathrm N$. Las contribuciones rotacionales de los dos primeros ejes se agregan en las entradas $M_{11}$, $M_{12}$ y $M_{22}$. Al completar la suma de cuerpos y evaluar el estado de la tabla:

```text
M [kg·m², con M33 en kg] =
[[0.6827388, 0.2383402, 0.0000000],
 [0.2383402, 0.1165294, 0.0000000],
 [0.0000000, 0.0000000, 0.5552000]]
c [N·m, N·m, N] = [-0.0053338, -0.0057876, 0.0000000]
g [N·m, N·m, N] = [0.0000000, 0.0000000, -5.4465120]
M·ddq = [-0.2015935, -0.0603772, -0.0277600]
tau_EL = [-0.2069273, -0.0661648, -5.4742720]
```

#### UR5e

Se evalúan los seis ejes rotativos y los cuerpos móviles hasta `tool_pusher_link`. En la postura escogida, el primer eje es vertical y su componente gravitatoria es cero. El producto $M\ddot q$ más los términos de velocidad da:

```text
M [kg·m²] =
[[ 2.0414346,-0.3947218,-0.0104603, 0.0193474,-0.0430459, 0.0001511],
 [-0.3947218, 3.4529208, 1.2653329, 0.0504828,-0.0021364, 0.0002357],
 [-0.0104603, 1.2653329, 0.8507919, 0.0747628,-0.0122732, 0.0002357],
 [ 0.0193474, 0.0504828, 0.0747628, 0.0233194,-0.0044887, 0.0002357],
 [-0.0430459,-0.0021364,-0.0122732,-0.0044887, 0.0072418, 0.0000009],
 [ 0.0001511, 0.0002357, 0.0002357, 0.0002357, 0.0000009, 0.0003576]]
c [N·m] = [-0.0388573,-0.0274248,0.0055248,0.0026475,0.0000243,0.0000042]
g [N·m] = [0,-37.0455610,-20.0317292,-1.4952860,0.2527614,0]
M·ddq [N·m] = [-0.5756298,0.5735522,0.1365020,-0.0021108,0.0109665,0.0000142]
tau_EL [N·m] = [-0.6144871,-36.4994336,-19.8897024,-1.4947493,0.2637522,0.0000184]
```

#### Kinova Gen3

Se repite la suma para los siete ejes y los cuerpos móviles hasta el empujador. Los pequeños términos de gravedad en los ejes 1 y 7 no se fuerzan a cero: reflejan la orientación y los parámetros del modelo numérico.

```text
M [kg·m²] =
[[ 0.1695038,-0.2190814,-0.0135945,-0.1327737,-0.0017455,-0.0139358, 0.0002628],
 [-0.2190814, 1.2670901,-0.1900181, 0.3726400,-0.0065988, 0.0537555, 0.0001086],
 [-0.0135945,-0.1900181, 0.1217087,-0.0027646, 0.0148928,-0.0105033, 0.0001224],
 [-0.1327737, 0.3726400,-0.0027646, 0.2418837, 0.0065094, 0.0364435,-0.0000826],
 [-0.0017455,-0.0065988, 0.0148928, 0.0065094, 0.0041289,-0.0005311, 0.0002963],
 [-0.0139358, 0.0537555,-0.0105033, 0.0364435,-0.0005311, 0.0131908,-0.0000030],
 [ 0.0002628, 0.0001086, 0.0001224,-0.0000826, 0.0002963,-0.0000030, 0.0003400]]
c [N·m] = [0.0117924,-0.0037734,-0.0094056,-0.0036170,-0.0011052,0.0014304,0.0000036]
g [N·m] = [0.0000538,6.7978212,-1.3368855,-2.1640107,-0.1565885,-0.5258855,0.0003591]
M·ddq [N·m] = [-0.0614384,0.2362689,-0.0344725,0.0853297,-0.0017764,0.0130664,-0.0000733]
tau_EL [N·m] = [-0.0495922,7.0303167,-1.3807636,-2.0822981,-0.1594701,-0.5113887,0.0002894]
```

### Newton–Euler: desarrollo y resultados por robot

La recursión hacia delante calcula velocidad y aceleración de cada cuerpo desde la base, inicializando la aceleración de la base como $-\mathbf g$. Para un cuerpo con centro de masa a desplazamiento $r_i$, se calculan $a_{C_i}$, $F_i=m_i a_{C_i}$ y $N_i=I_i^{world}\alpha_i+\omega_i\times(I_i^{world}\omega_i)+r_i\times F_i$. La recursión hacia atrás suma las fuerzas y momentos de los cuerpos hijos. En cada articulación rotativa se proyecta el momento sobre su eje; en una prismática se proyecta la fuerza. El ejemplo entrega directamente $\tau_{NE}$, sin construir $M$ durante esta pasada. Si también se quieren las matrices y vectores con Newton–Euler, se repite RNEA: con $\dot q=0$, $\ddot q=0$ se obtiene $g$; al restar ese resultado de RNEA con la velocidad del ejemplo y $\ddot q=0$ se obtiene $c$; y con gravedad y velocidad nulas, las $n$ llamadas usando $\ddot q=e_i$ forman las columnas de $M$. Al final se verifica $M\ddot q+c+g=\tau_{NE}$.

#### SCARA RRP

En la pasada hacia delante, el tercer eje traslada el deslizador a $q_3=0.12$ m y su velocidad/aceleración son $0.035$ m/s y $-0.05$ m/s². En la pasada inversa, la fuerza axial incluye el peso $0.5552(9.81)$ N y la aceleración lineal. La proyección de las resultantes de los dos primeros eslabones y del deslizador sobre los ejes rotativos produce:

```text
M_NE se obtiene por tres llamadas con aceleración unitaria; coincide con la M 3×3 mostrada en Euler–Lagrange.
c_NE = [-0.0053338,-0.0057876,0.0000000]
g_NE = [0.0000000,0.0000000,-5.4465120]
tau_NE = [-0.2069273 N·m, -0.0661648 N·m, -5.4742720 N]
```

#### UR5e

La primera pasada recorre `shoulder_pan_joint` hasta `wrist_3_joint`, propagando las seis velocidades y aceleraciones angulares. La pasada inversa suma las resultantes de los eslabones y del empujador. Las proyecciones articulares finales son:

```text
M_NE se obtiene con seis llamadas de aceleración unitaria y coincide entrada a entrada con la M 6×6 mostrada en Euler–Lagrange.
c_NE [N·m] = [-0.0388573,-0.0274248,0.0055248,0.0026475,0.0000243,0.0000042]
g_NE [N·m] = [0,-37.0455610,-20.0317292,-1.4952860,0.2527614,0]
tau_NE [N·m] = [-0.6144871,-36.4994336,-19.8897024,-1.4947493,0.2637522,0.0000184]
```

#### Kinova Gen3

Se propagan los estados desde `joint_1` hasta `joint_7`; luego se agregan hacia atrás los wrenches de los cuerpos y del empujador. Las siete proyecciones son:

```text
M_NE se obtiene con siete llamadas de aceleración unitaria y coincide entrada a entrada con la M 7×7 mostrada en Euler–Lagrange.
c_NE [N·m] = [0.0117924,-0.0037734,-0.0094056,-0.0036170,-0.0011052,0.0014304,0.0000036]
g_NE [N·m] = [0.0000538,6.7978212,-1.3368855,-2.1640107,-0.1565885,-0.5258855,0.0003591]
tau_NE [N·m] = [-0.0495922,7.0303167,-1.3807636,-2.0822981,-0.1594701,-0.5113887,0.0002894]
```

### Comparación de los dos métodos

| Robot | $\max|\tau_{EL}-\tau_{NE}|$ | Simetría de $M$ | Menor autovalor de $M$ | Lectura |
|---|---:|---:|---:|---|
| SCARA RRP | $3.9\times10^{-13}$ | exacta al redondeo | 0.0295607 | Coincidencia numérica; inercias estimadas. |
| UR5e | $1.8\times10^{-12}$ | error $1.1\times10^{-16}$ | 0.0003539 | Coincidencia numérica del modelo cargado. |
| Kinova Gen3 | $5.3\times10^{-13}$ | error $6.9\times10^{-18}$ | 0.0002921 | Coincidencia numérica del modelo cargado. |

La simetría y positividad observadas son comprobaciones necesarias para $M$, no validan por sí solas la exactitud física de masas o inercias. Las diferencias entre métodos están por debajo de $2\times10^{-12}$ en estos estados. En Euler–Lagrange, $c$ usa derivación numérica; repetir el cálculo con otro paso sirve para estudiar el error de truncamiento y redondeo.

### RNEA, CRBA y ABA: ejemplos numéricos

Estos nombres identifican algoritmos que calculan magnitudes concretas:

| Algoritmo | Qué calcula | Ejemplo con el UR5e de arriba |
|---|---|---|
| RNEA | Dinámica inversa: a partir de $q,\dot q,\ddot q$ calcula $\tau$. | Devuelve $[-0.6144871,-36.4994336,-19.8897024,-1.4947493,0.2637522,0.0000184]$ N·m. La primera pasada obtiene movimientos y la segunda agrega wrenches. |
| CRBA | Matriz de masa $M(q)$ mediante la inercia compuesta de los cuerpos. | Devuelve la matriz $6\times6$ mostrada en el ejemplo UR5e. Es simétrica y su menor autovalor es $0.0003539$. |
| ABA | Dinámica directa: dada $q,\dot q,\tau$, resuelve $\ddot q$. | Si se aplican $q,\dot q$ de la tabla y $\tau=[-0.6144871,-36.4994336,-19.8897024,-1.4947493,0.2637522,0.0000184]$ N·m, se recupera $\ddot q\approx[-0.25,0.18,-0.12,0.10,-0.06,0.04]$ rad/s². |

La última comprobación despeja $\ddot q=M^{-1}(\tau-c-g)$ con la matriz de masa ya mostrada; ilustra la salida y el balance que debe cumplir ABA, aunque no sustituye una implementación recursiva de ABA. RNEA y CRBA se explican con sus entradas, pasos y salida; los CSV de este apartado documentan el estado numérico común. No se afirma que un método esté implementado dentro del otro.

#### Recursos del apartado

- **CSV SCARA RRP:** [dinamica_scara_rrp.csv](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Figuras/6-Dinamica/dinamica_scara_rrp.csv)
- **CSV UR5e:** [dinamica_ur5e.csv](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Figuras/6-Dinamica/dinamica_ur5e.csv)
- **CSV Kinova Gen3:** [dinamica_kinova_gen3.csv](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Figuras/6-Dinamica/dinamica_kinova_gen3.csv)
- **Script para recalcular los CSV:** [calcular_dinamica.py](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Figuras/6-Dinamica/calcular_dinamica.py)
- [Instrucciones de uso](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Figuras/6-Dinamica/README.md)

Cada archivo recoge las entradas editables, la matriz y los vectores para el estado mostrado. Para recalcular tras cambiar q, dq, ddq o la gravedad, ejecuta `python3 calcular_dinamica.py` desde esa carpeta; el script vuelve a escribir las salidas en los tres CSV. En los CSV, las unidades de cada coordenada siguen el tipo de su articulación. El cálculo usa los modelos URDF/Xacro del repositorio y no requiere Pinocchio.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Aplicar el tensor de inercia en su marco original | Rota el tensor al marco de cálculo y usa el centro de masa correcto. |
| Incluir un cuerpo fijo a la base como si perteneciera a la cadena móvil | Comprueba qué articulaciones pueden producir velocidad en ese cuerpo. |
| Comparar pares con estados diferentes | Reutiliza el mismo $q$, $\dot q$, $\ddot q$, gravedad y parámetros para ambas rutas. |
| Esperar que ABA devuelva $M$ | ABA devuelve aceleraciones; CRBA calcula la matriz de masa. |
| Llamar a $c$ “la matriz de Coriolis” | Aquí $c$ es el vector centrífugo/Coriolis; $C$ depende de la convención elegida. |
| Tratar un resultado de simulación como identificación del robot real | Distingue coherencia matemática del modelo y calidad experimental de sus parámetros. |

#### 💡 Resumen

Euler–Lagrange construye $M,c,g$ desde energías y derivadas; Newton–Euler propaga movimientos y wrenches para producir los pares. En los tres estados escogidos, ambas rutas coinciden en $\tau$ dentro de la precisión numérica. RNEA calcula pares, CRBA calcula $M$ y ABA calcula aceleraciones.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [Compensación por gravedad](#s7-1) | Utilizará $g(q)$ calculado aquí. |
| [Control de trayectorias](#a8) | Usará posteriormente la relación dinámica entre movimiento y pares. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, 8.1: formulación de Lagrange](https://modernrobotics.northwestern.edu/nu-gm-book-resource/chapter-8-1-lagrangian-formulation-of-dynamics-part-1-of-2/) | Derivación energética y ecuaciones de movimiento. |
| [Modern Robotics, 8.5: dinámica directa de cadenas abiertas](https://modernrobotics.northwestern.edu/nu-gm-book-resource/8-5-forward-dynamics-of-open-chains/) | Relación entre dinámica inversa, matriz de masa y aceleración. |
| [Roy Featherstone, documentación de Spatial Vector Dynamics](https://royfeatherstone.org/spatial/v1/documentation.html) | Definición operativa de RNEA, CRBA y ABA. |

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
