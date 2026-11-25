# 🦾 Robots manipuladores — Fundamentos y MCD

> Hoja principal del tema. Presenta la estructura de un manipulador y el primer cálculo que relaciona su postura con la pose de su herramienta.

## 📌 Ficha rápida

| Campo | Información |
|---|---|
| Nivel | Desde cero; progresa hacia modelado matemático y computacional de manipuladores seriales |
| Requisitos | Ninguno. Los enlaces a métodos matemáticos y herramientas externas se ofrecen donde hacen falta |
| Resultado | Identificar la cadena del robot, sus variables y calcular la pose del efector final a partir de una configuración |
| Modelos de referencia | SCARA RRP, UR5e y Kinova Gen3; el método teórico no depende de sus nombres |

## 🧭 Antes de leer

Un robot manipulador es una cadena de cuerpos conectados por articulaciones que permiten mover una herramienta o efector final. En esta wiki se empieza por una descripción geométrica: dónde están sus partes y qué variables determinan su postura. Más adelante se añadirán fuerzas y control.

No necesitas saber programación, ROS 2, Gazebo ni álgebra matricial para seguir el razonamiento inicial. Cuando un cálculo utilice transformadas homogéneas, enlazará a [Métodos Matemáticos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki); aquí nos centraremos en qué transformaciones necesita un manipulador y cómo se componen.

## 📑 Índice maestro del tema

- [1. Qué es un robot manipulador y cómo se representa](#a1)

  - [1.1. Enlaces, articulaciones y grados de libertad](#s1-1)

  - [1.2. Configuración, estado y límites](#s1-2)

- [2. Modelo Cinemático Directo MCD](#a2)

  - [2.1. De la configuración a la pose del efector final](#s2-1)

  - [2.2. Comprobación del MCD](#s2-2)

- [3. Modelo Cinemático Inverso MCI](Cinematica-y-restricciones#a3)

  - [3.1. Alcanzabilidad y soluciones](Cinematica-y-restricciones#s3-1)

  - [3.2. Solución numérica genérica](Cinematica-y-restricciones#s3-2)

- [4. Jacobianos](Cinematica-y-restricciones#a4)

  - [4.1. Jacobiano geométrico y velocidad del efector](Cinematica-y-restricciones#s4-1)

  - [4.2. Validación numérica del Jacobiano](Cinematica-y-restricciones#s4-2)

- [5. Espacio de trabajo, singularidades, redundancia y restricciones](Cinematica-y-restricciones#a5)

  - [5.1. Espacio de trabajo y alcanzabilidad](Cinematica-y-restricciones#s5-1)

  - [5.2. Singularidades y manipulabilidad](Cinematica-y-restricciones#s5-2)

  - [5.3. Redundancia y manipuladores de 7DoF](Cinematica-y-restricciones#s5-3)

  - [5.4. Límites articulares y restricciones de movimiento](Cinematica-y-restricciones#s5-4)

  - [5.5. Colisiones del manipulador y del entorno](Cinematica-y-restricciones#s5-5)

- [6. Modelo dinámico del manipulador](Dinamica-y-control#a6)

  - [6.1. Ecuación dinámica y significado de sus términos](Dinamica-y-control#s6-1)

  - [6.2. Matriz de masa y algoritmos de dinámica](Dinamica-y-control#s6-2)

- [7. Compensación por gravedad](Dinamica-y-control#a7)

  - [7.1. Pares para sostener una postura](Dinamica-y-control#s7-1)

- [8. Control de seguimiento de trayectorias](Dinamica-y-control#a8)

  - [8.1. Referencia, estado y error](Dinamica-y-control#s8-1)

  - [8.2. Seguimiento articular y cartesiano](Dinamica-y-control#s8-2)

- [9. Contacto y agarre](Interaccion-y-validacion#a9)

  - [9.1. Contacto, fuerzas y marcos de interacción](Interaccion-y-validacion#s9-1)

  - [9.2. Efector final y agarre básico](Interaccion-y-validacion#s9-2)

- [10. Control de impedancia](Interaccion-y-validacion#a10)

  - [10.1. Relación dinámica entre movimiento y fuerza](Interaccion-y-validacion#s10-1)

- [11. Control de fuerza](Interaccion-y-validacion#a11)

  - [11.1. Regulación de fuerza durante el contacto](Interaccion-y-validacion#s11-1)

- [12. Contraste de cálculos con Pinocchio](Interaccion-y-validacion#a12)

  - [12.1. Comparación de magnitudes cinemáticas y dinámicas](Interaccion-y-validacion#s12-1)

  - [12.2. Comparación de controladores con distinto cálculo de modelo](Interaccion-y-validacion#s12-2)

- [13. Trabajo Final — Modelo y control genéricos a partir de URDF](Interaccion-y-validacion#trabajo-final)

## 🧠 Mapa del tema

```mermaid
flowchart LR
    A["1. Estructura y configuración"] --> B["2. MCD"]
    B --> C["3. MCI"]
    B --> D["4. Jacobianos"]
    C --> E["5. Alcanzabilidad y restricciones"]
    D --> E
    B --> F["6. Dinámica"]
    F --> G["7. Gravedad"]
    F --> H["8. Seguimiento"]
    C --> H
    D --> H
    E --> H
    H --> I["9. Contacto y agarre"]
    I --> J["10. Impedancia"]
    I --> K["11. Fuerza"]
    B --> L["12. Pinocchio"]
    D --> L
    F --> L
    G --> M["13. Trabajo Final"]
    H --> M
    J --> M
    K --> M
    L --> M
    click A "#a1" "Estructura"
    click B "#a2" "MCD"
    click C "Cinematica-y-restricciones#a3" "MCI"
    click D "Cinematica-y-restricciones#a4" "Jacobianos"
    click E "Cinematica-y-restricciones#a5" "Restricciones"
    click F "Dinamica-y-control#a6" "Dinámica"
    click G "Dinamica-y-control#a7" "Compensación por gravedad"
    click H "Dinamica-y-control#a8" "Seguimiento"
    click I "Interaccion-y-validacion#a9" "Contacto"
    click J "Interaccion-y-validacion#a10" "Impedancia"
    click K "Interaccion-y-validacion#a11" "Control de fuerza"
    click L "Interaccion-y-validacion#a12" "Pinocchio"
    click M "Interaccion-y-validacion#trabajo-final" "Trabajo Final"
```

## <a id="a1"></a>1. Qué es un robot manipulador y cómo se representa

**Pregunta que responde:** ¿qué partes forman el brazo y qué datos describen su postura? Un manipulador no es solo una geometría que se dibuja: es una cadena de cuerpos y articulaciones cuyas variables determinan una pose.

### 🧠 Mapa del apartado

```mermaid
flowchart LR
    A["1.1 Enlaces y articulaciones"] --> B["1.2 Configuración, estado y límites"]
    click A "#s1-1" "Ir a enlaces y articulaciones"
    click B "#s1-2" "Ir a configuración y límites"
```

### 📚 Fuentes del apartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, cap. 2: Configuration Space](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Grados de libertad, configuración, restricciones y espacios de tarea/alcance |
| [urdfdom: URDF parser](https://github.com/ros/urdfdom) | Tipos de articulación y estructura general que puede contener una descripción URDF |

### <a id="s1-1"></a>1.1. Enlaces, articulaciones y grados de libertad

Un **enlace** es un cuerpo que modelamos como rígido; una **articulación** conecta dos enlaces y permite ciertos movimientos relativos. En un brazo serial, los enlaces y articulaciones forman una cadena desde la base hasta la herramienta.

#### Articulaciones y movimiento permitido

Las articulaciones más comunes en brazos seriales son:

- **Revoluta:** permite rotación alrededor de un eje. Su variable suele expresarse en radianes.
- **Prismática:** permite traslación a lo largo de un eje. Su variable suele expresarse en metros.
- **Fija:** conecta dos partes sin movimiento relativo y no añade un grado de libertad.

URDF puede describir también articulaciones continuas, planas y flotantes. Un algoritmo puede aceptar solo un subconjunto; el lector del Trabajo Final deberá declarar ese contrato y avisar cuando encuentre un tipo no implementado. [La lista de tipos admitidos por `urdfdom`](https://github.com/ros/urdfdom) describe la representación, no garantiza que todos los algoritmos de esta wiki deban admitirlos.

#### Grados de libertad y configuración

Un grado de libertad es una variable independiente necesaria para identificar la postura del sistema. Para un brazo simple con $n$ articulaciones móviles de un solo eje, podemos escribir la configuración como

$$
q = (q_1, q_2, \ldots, q_n)^T.
$$

El número de variables articulares no indica por sí solo qué tareas puede realizar el brazo. La dirección de cada eje, la geometría y las restricciones también importan. Un brazo de siete articulaciones no tiene automáticamente siete grados de libertad cartesianos independientes en todas sus posturas.

El **efector final** es la herramienta o punto de referencia que realiza la tarea. Puede ser una brida, una pinza, un empujador u otra herramienta. Cambiar el efector cambia la pose que queremos controlar, aunque no cambie la cadena principal del brazo.

#### Tres estructuras de referencia

El SCARA RRP combina dos articulaciones rotacionales y una prismática; el UR5e tiene seis articulaciones rotacionales; y el Kinova Gen3 tiene siete. Se usarán para comprobar que los conceptos generales no dependen de una única geometría. En cada ejercicio deberán indicarse los ejes y marcos del modelo concreto.

> [!NOTE]
> El modelo de enlace rígido es una idealización. No representa automáticamente holgura, elasticidad, flexión, backlash ni dinámica de motores.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Contar enlaces como grados de libertad | Cuenta variables independientes de articulaciones móviles; los enlaces fijos no añaden movimiento. |
| Suponer que seis articulaciones garantizan cualquier pose | Comprueba geometría, límites y rango del Jacobiano en la configuración. |
| Llamar efector final a una articulación | El efector es el marco de la herramienta; puede estar unido después de la última articulación mediante un enlace fijo. |
| Dar por hecho que todo URDF contiene inercias válidas | La descripción puede carecer de datos dinámicos o contener valores estimados; verifica cada campo según el cálculo que se vaya a hacer. |

#### 💡 Resumen

Un manipulador se modela como enlaces unidos por articulaciones. La configuración reúne las variables de movimiento, y el efector final define el punto cuya pose suele interesar en una tarea.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [MCI y soluciones](Cinematica-y-restricciones#s3-1) | Relaciona una pose del efector con configuraciones articulares posibles. |
| [Espacio de trabajo](Cinematica-y-restricciones#s5-1) | Determina qué regiones puede alcanzar la estructura del brazo. |
| [URDF en ROS 2](https://github.com/IvanCS-Chenfu/ROS2/wiki) | La representación práctica del robot y sus archivos se explicará en la wiki ROS 2. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, cap. 2](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Configuración, grados de libertad, tarea y espacio de trabajo. |
| [`urdfdom`](https://github.com/ros/urdfdom) | Tipos de articulación representables en URDF. |

#### 🔧 Recursos prácticos pendientes

- **TODO — Código, paquete de fundamentos:** leer un modelo y enumerar enlaces, articulaciones, tipo, eje y grados de libertad; debe evidenciar qué cambia al escoger SCARA, UR5e o Gen3.
- **TODO — Diagrama:** ilustrar la cadena base–enlaces–articulaciones–efector y distinguir joints móviles de enlaces fijos.
- **TODO — Vídeo:** mostrar los tres brazos en una postura de referencia e identificar visualmente sus articulaciones y herramientas.

### <a id="s1-2"></a>1.2. Configuración, estado y límites

La **configuración** $q$ describe la postura. Para hablar del movimiento también necesitamos su velocidad $\dot q$ y aceleración $\ddot q$. Para razonar sobre fuerzas articulares se usa $\tau$, el vector de pares o fuerzas aplicados a las articulaciones. Estas magnitudes no son intercambiables: una postura no determina por sí sola la velocidad ni el esfuerzo.

#### Estados y unidades

Para una articulación revoluta, posición, velocidad y aceleración se expresan habitualmente en rad, rad/s y rad/s². Para una prismática, se usan m, m/s y m/s². Un controlador o algoritmo que combine articulaciones debe respetar sus unidades y tipos.

Las articulaciones pueden tener límites de posición, velocidad, aceleración o esfuerzo. Algunos límites pueden estar ausentes del archivo o definidos en otras configuraciones. Una ausencia no significa que el límite físico sea infinito; significa que el algoritmo no dispone de ese dato y debe decidir si puede continuar o informar que la tarea requiere información adicional.

#### Configuración admisible

El conjunto de configuraciones admisibles depende de los intervalos permitidos y de las restricciones. Para articulaciones con límites, una configuración válida satisface, por ejemplo,

$$
q_{i,\min} \le q_i \le q_{i,\max}.
$$

Una articulación continua se modela con una coordenada angular que puede envolver varias vueltas; no debe tratarse como si tuviese un intervalo finito ordinario, salvo que la aplicación imponga uno.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Comparar radianes con grados | Declara unidades de entrada y salida; convierte solo en el límite de visualización si hace falta. |
| Interpretar un valor inicial como límite | Distingue estado inicial de límites mecánicos. |
| Continuar si falta un límite requerido por el método | Devuelve un diagnóstico que identifique articulación, campo y cálculo que lo necesita. |
| Tratar la velocidad articular como velocidad del efector | La relación depende del Jacobiano y de la postura actual. |

#### 💡 Resumen

La postura, velocidad, aceleración y esfuerzo son datos distintos. Los límites determinan qué estados y órdenes son admisibles; la lógica debe detectar límites ausentes en vez de inventarlos.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [MCI y límites](Cinematica-y-restricciones#s5-4) | Una solución geométrica debe filtrarse por las restricciones articulares. |
| [Ecuación dinámica](Dinamica-y-control#s6-1) | Relaciona movimiento, gravedad, fuerzas externas y comandos articulares. |
| [Control de trayectorias](Dinamica-y-control#a8) | Evalúa si el movimiento de referencia respeta límites. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, caps. 2 y 11](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Configuraciones, restricciones y variables de control. |
| [`urdfdom`](https://github.com/ros/urdfdom) | Representación de joints y límites en versiones compatibles de URDF. |

#### 🔧 Recursos prácticos pendientes

- **TODO — Código:** leer límites articulares disponibles y validar configuraciones, con error legible cuando un dato requerido no exista.
- **TODO — Imagen:** comparar una configuración admisible con otra que excede un límite, marcando la articulación y unidad afectadas.
- **TODO — Vídeo:** variar una articulación desde su rango permitido y mostrar cómo el diagnóstico identifica un comando rechazado.

## <a id="a2"></a>2. Modelo Cinemático Directo MCD

**Pregunta que responde:** dada una configuración articular, ¿cuál es la posición y orientación de la herramienta respecto a un marco de referencia? El MCD usa geometría y articulaciones; todavía no calcula fuerzas ni pares.

### 🧠 Mapa del apartado

```mermaid
flowchart LR
    A["2.1 Cadena de transformaciones"] --> B["2.2 Comprobación independiente"]
    click A "#s2-1" "Ir al cálculo del MCD"
    click B "#s2-2" "Ir a la validación del MCD"
```

### 📚 Fuentes del apartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, cap. 4: Forward Kinematics](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Composición de la cadena y formulación de cinemática directa |
| [Modern Robotics, cap. 3](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Transformaciones homogéneas como representación de poses y cambios de marco |

### <a id="s2-1"></a>2.1. De la configuración a la pose del efector final

La pose de un cuerpo rígido combina posición y orientación. Al asignar un marco a la base y otro a la herramienta, la cinemática directa calcula la transformación que expresa la pose del segundo respecto al primero.

#### Cadena cinemática

Para una cadena de $n$ articulaciones, el cálculo compone las transformaciones locales de los enlaces. Con una convención de marcos declarada,

$$
{}^0T_E(q) = {}^0T_1(q_1)\,{}^1T_2(q_2)\cdots{}^{n-1}T_E(q_n).
$$

La matriz contiene una rotación $R\in SO(3)$ y una traslación $p\in\mathbb{R}^3$:

$$
T = \begin{bmatrix}R & p\\0 & 1\end{bmatrix}.
$$

La multiplicación matricial no conmuta en general: cambiar el orden cambia el resultado. La teoría general de composición, inversión y cambio de marcos corresponde a [Métodos Matemáticos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki).

#### Movimiento de una articulación

Una descripción URDF da para cada joint un origen relativo, tipo y eje. El origen sitúa el marco de articulación respecto a su padre; el eje se expresa en el marco de la articulación. Conceptualmente, para una revoluta la variable introduce una rotación alrededor del eje, y para una prismática introduce una traslación a lo largo del eje. Los detalles de interpretación deben ser consistentes con el parser y la convención de marcos elegidos.

El MCD debe recorrer el árbol desde la base hasta el efector, aplicar cada pose fija y movimiento articular en el orden correcto, e incorporar los enlaces fijos de la herramienta. Esa estrategia permite usar un mismo algoritmo en brazos con distinta cantidad y tipo de articulaciones, siempre que el lector admita sus características.

#### Ejemplo plano de dos articulaciones

Para dos articulaciones revolutas coplanares con longitudes $l_1,l_2$ y ángulos $q_1,q_2$, la posición del extremo es

$$
x = l_1\cos q_1 + l_2\cos$q_1+q_2$,\qquad
y = l_1\sin q_1 + l_2\sin$q_1+q_2$.
$$

El ángulo del segundo enlace respecto a la base es $q_1+q_2$. El ejemplo muestra por qué el ángulo de la segunda articulación no describe por sí solo la orientación absoluta del efector.

#### Marcos y resultado

Una salida de MCD carece de significado completo si no indica los marcos de referencia, las unidades y qué punto del robot representa. La pose del flange puede diferir de la pose de una pinza o punta de herramienta si existe un desplazamiento fijo entre ambos.

> [!IMPORTANT]
> No se desarrolla aquí DH como método universal. Denavit–Hartenberg es una parametrización útil para ciertas cadenas; el cálculo general desde un árbol URDF debe respetar los orígenes y ejes descritos por el modelo. La página heredada `legacy/wiki/Transformaciones.md` y los ejemplos DH del legado se revisarán antes de reutilizar cualquier ecuación o imagen.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Multiplicar las transformaciones en orden arbitrario | Traza la dirección de cada marco y verifica la composición con un caso sencillo. |
| Mezclar grados y radianes | Declara unidades en la interfaz y usa una sola convención dentro del cálculo. |
| Confundir pose del flange con pose de herramienta | Incluye y nombra la transformación fija entre flange y efector. |
| Comparar poses expresadas en marcos distintos | Convierte ambas a un marco común antes de calcular el error. |

#### 💡 Resumen

El MCD recorre la cadena desde la base hasta la herramienta y compone transformaciones fijas y articulares. El resultado es una pose en un marco declarado; la exactitud depende de la geometría, los ejes, el orden y las convenciones del modelo.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [Transformadas en Métodos Matemáticos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki) | Desarrolla la matemática general que el MCD aplica a cada enlace. |
| [MCI](Cinematica-y-restricciones#a3) | Busca configuraciones que produzcan una pose objetivo. |
| [Jacobianos](Cinematica-y-restricciones#a4) | Deriva la relación local entre variables articulares y pose/velocidad. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, caps. 3–4](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Poses rígidas, transformaciones y cinemática directa de cadenas abiertas. |
| [ROS-Industrial: URDF introduction](https://ros-industrial.github.io/ros2_i_training/_source/urdf/introduction.html) | Campos de enlaces y articulaciones que intervienen en la descripción del robot. |

#### 🔧 Recursos prácticos pendientes

- **TODO — Código, paquete MCD:** calcular desde el modelo las poses de todos los enlaces y del efector final para una configuración; mostrar matriz, posición, orientación, marco y unidades.
- **TODO — Diagrama:** visualizar una cadena de marcos de base a herramienta e indicar qué transformación aporta cada articulación.
- **TODO — Vídeo:** comparar la pose calculada con la postura visible en Gazebo/RViz2 para el SCARA, UR5e y Gen3.

### <a id="s2-2"></a>2.2. Comprobación del MCD

Una salida plausible no demuestra que el MCD sea correcto. El resultado debe comprobarse con configuraciones de referencia y con un cálculo independiente de la misma pose.

#### Comprobaciones de consistencia

- **Postura neutra:** verifica que la pose coincide con la geometría y el marco de base declarados.
- **Una articulación a la vez:** mueve un solo joint y comprueba que cambia el enlace esperado alrededor del eje declarado.
- **Puntos de referencia:** para un brazo simple, usa posturas cuyos resultados se puedan calcular a mano.
- **Propiedades de rotación:** $R^TR\approx I$ y $\det R\approx 1$, dentro de tolerancia numérica.
- **Consistencia con la visualización:** compara los marcos de enlaces y herramienta, sin confundir una vista gráfica con una medición física.

La comparación con Pinocchio se tratará en la [hoja de interacción y validación](Interaccion-y-validacion#a12). Antes de comparar, ambos cálculos deben recibir el mismo modelo expandido, configuración, gravedad, orden de joints, marco y punto del efector.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Considerar que una imagen parecida valida el cálculo | Compara coordenadas y orientación numéricas en varias posturas. |
| Usar una tolerancia demasiado estricta o demasiado laxa | Fija tolerancia según magnitud, precisión numérica y error esperado del modelo. |
| Validar solo la postura cero | Añade configuraciones que exciten cada eje y combinaciones de joints. |
| Atribuir toda discrepancia al algoritmo | Revisa también modelo, marcos, orden, convención, unidades y punto de herramienta. |

#### 💡 Resumen

La verificación debe cubrir varias configuraciones y usar una referencia independiente. Una discrepancia exige revisar tanto el algoritmo como los datos y convenciones que recibió.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [Validación del Jacobiano](Cinematica-y-restricciones#s4-2) | Usa cambios del MCD para comprobar derivadas locales. |
| [Comparación de magnitudes con Pinocchio](Interaccion-y-validacion#s12-1) | Contrasta las mismas transformaciones bajo una convención común. |
| [Trabajo Final](Interaccion-y-validacion#trabajo-final) | Define pruebas repetibles desde URDF para los tres robots. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, cap. 4](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Cálculo de la pose a partir de una configuración y cadena cinemática. |
| [Pinocchio: kinematic algorithms](https://gepettoweb.laas.fr/doc/stack-of-tasks/pinocchio/master/doxygen-html/md_doc_a-features_f-kinematic.html) | Cálculo independiente de poses de joints y Jacobianos. |

#### 🔧 Recursos prácticos pendientes

- **TODO — Código:** crear pruebas de referencia del MCD que detecten eje invertido, orden articular incorrecto y transformación de herramienta omitida.
- **TODO — Imagen:** mostrar marcos calculados y visibles en una postura conocida, con las diferencias anotadas.
- **TODO — Vídeo:** grabar una postura deliberadamente mal configurada en el modelo y mostrar cómo una prueba numérica detecta la discrepancia.

---

## ➡️ Continuar

- [Cinemática y restricciones](Cinematica-y-restricciones) — MCI, Jacobianos, singularidades, redundancia y colisiones.
- [Volver al inicio de esta wiki](Home)
