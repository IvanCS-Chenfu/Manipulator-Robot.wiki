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

  - [4.1. Tres formas de construir el Jacobiano](Cinematica-y-restricciones#s4-1)

  - [4.2. Diferencias finitas y validación del Jacobiano](Cinematica-y-restricciones#s4-2)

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

### <a id="s1-1"></a>1.1. Enlaces, articulaciones y grados de libertad

Un **enlace** es un cuerpo que modelamos como rígido; una **articulación** conecta dos enlaces y permite ciertos movimientos relativos. En un brazo serial, los enlaces y articulaciones forman una cadena desde la base hasta la herramienta.

#### Articulaciones y movimiento permitido

Las articulaciones más comunes en brazos seriales son:

- **Revoluta:** permite rotación alrededor de un eje. Su variable suele expresarse en radianes.
- **Prismática:** permite traslación a lo largo de un eje. Su variable suele expresarse en metros.
- **Fija:** conecta dos partes sin movimiento relativo y no añade un grado de libertad.

Además de las articulaciones revolutas y prismáticas, algunos mecanismos usan articulaciones continuas o movimientos acoplados. Para contar grados de libertad, identifica cuántas variables independientes determinan realmente la configuración; una articulación fija o una variable dependiente no añade un grado de libertad independiente.

#### Grados de libertad y configuración

Un grado de libertad es una variable independiente necesaria para identificar la postura del sistema. Para un brazo simple con $n$ articulaciones móviles de un solo eje, podemos escribir la configuración como

$$
q = (q_1, q_2, \ldots, q_n)^T.
$$

El número de variables articulares no indica por sí solo qué tareas puede realizar el brazo. La dirección de cada eje, la geometría y las restricciones también importan. Un brazo de siete articulaciones no tiene automáticamente siete grados de libertad cartesianos independientes en todas sus posturas.

El **efector final** es la herramienta o punto de referencia que realiza la tarea. Puede ser una brida, una pinza, un empujador u otra herramienta. Cambiar el efector cambia la pose que queremos controlar, aunque no cambie la cadena principal del brazo.

#### Tres estructuras de referencia

Los tres brazos de referencia permiten comparar estructuras distintas: el SCARA RRP tiene 3 DoF (dos articulaciones rotacionales y una prismática), el UR5e tiene 6 DoF y el Kinova Gen3 tiene 7 DoF. Las capturas se tomaron en Gazebo con la simulación pausada para conservar la postura inicial. Los diagramas de [2.1, MCD](#s2-1) muestran sus ejes articulares y los marcos DH clásica y modificada; en [3.1, MCI](Cinematica-y-restricciones#s3-1) se verá cómo participa cada grado de libertad al buscar configuraciones que alcancen una pose.

![SCARA RRP de 3 DoF en Gazebo, sobre la mesa y con la simulación pausada](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/1-Introduccion/scara-3dof-gazebo.png)

*Figura 1.1.a. SCARA RRP: dos articulaciones revolutas y una prismática (3 DoF). La simulación está pausada para mantener la postura inicial.*

![UR5e de 6 DoF en Gazebo, sobre la mesa y con la simulación pausada](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/1-Introduccion/ur5e-6dof-gazebo.png)

*Figura 1.1.b. UR5e: seis articulaciones revolutas (6 DoF). La simulación está pausada para mantener la postura inicial.*

![Kinova Gen3 de 7 DoF en Gazebo, sobre la mesa y con la simulación pausada](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/1-Introduccion/kinova-gen3-7dof-gazebo.png)

*Figura 1.1.c. Kinova Gen3: siete articulaciones revolutas (7 DoF). La simulación está pausada para mantener la postura inicial.*

> [!NOTE]
> El modelo de enlace rígido es una idealización. No representa automáticamente holgura, elasticidad, flexión, backlash ni dinámica de motores.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Contar enlaces como grados de libertad | Cuenta variables independientes de articulaciones móviles; los enlaces fijos no añaden movimiento. |
| Suponer que seis articulaciones garantizan cualquier pose | Comprueba geometría, límites y rango del Jacobiano en la configuración. |
| Llamar efector final a una articulación | El efector es el marco de la herramienta; puede estar unido después de la última articulación mediante un enlace fijo. |
| Contar cada unión visible como una variable independiente | Identifica qué movimientos son libres y cuáles están fijos o acoplados en el mecanismo. |

#### 💡 Resumen

Un manipulador se modela como enlaces unidos por articulaciones. La configuración reúne las variables de movimiento, y el efector final define el punto cuya pose suele interesar en una tarea.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [2.1. De la configuración a la pose del efector final](#s2-1) | Desarrolla cómo la cadena de articulaciones transforma la configuración en la pose de la herramienta. |
| [3.1. Alcanzabilidad y soluciones](Cinematica-y-restricciones#s3-1) | Relaciona las articulaciones con las soluciones que alcanzan una pose objetivo. |
| [5.1. Espacio de trabajo y alcanzabilidad](Cinematica-y-restricciones#s5-1) | Describe qué regiones puede alcanzar la estructura del brazo. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, cap. 2](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Configuración, grados de libertad, tarea y espacio de trabajo. |

### <a id="s1-2"></a>1.2. Configuración, estado y límites

La **configuración** $q$ reúne las variables articulares que determinan la postura del brazo. En el SCARA RRP, por ejemplo, $q=(\theta_1,\theta_2,d_3)^T$: dos coordenadas angulares y una distancia. El [MCD, subapartado 2.1](#s2-1), usa esa configuración para calcular la pose del efector final. Cuando el brazo se mueve, estas variables cambian con el tiempo: $q(t)$ describe la configuración, $\dot q(t)$ sus velocidades articulares y $\ddot q(t)$ sus aceleraciones.

El **estado** reúne las variables necesarias para describir el sistema en un modelo de movimiento. Según el modelo, puede bastar la configuración o pueden incluirse también las velocidades. La aceleración y el par o fuerza articular $\tau$ tienen papeles distintos: $\ddot q$ describe cómo cambia la velocidad, mientras que $\tau$ representa un esfuerzo aplicado. Su papel en el movimiento se desarrolla en la [ecuación dinámica, subapartado 6.1](Dinamica-y-control#s6-1). **TODO:** al desarrollar 6.1, comprobar que el enlace amplía correctamente la relación entre movimiento y esfuerzo articular. No conviene llamar “estado” a todas estas magnitudes por igual.

#### Estados y unidades

Las unidades dependen del tipo de articulación. Para una articulación revoluta, posición, velocidad y aceleración se expresan en rad, rad/s y rad/s²; para una prismática, en m, m/s y m/s². Por eso, el vector $q$ puede combinar coordenadas con unidades distintas: cada componente debe interpretarse junto con su articulación y su unidad.

Las articulaciones pueden tener límites de posición, velocidad, aceleración o esfuerzo. El límite de posición acota $q$; los de velocidad y aceleración acotan $\dot q$ y $\ddot q$; el de esfuerzo acota el par o la fuerza articular $\tau$. Aquí basta con reconocer qué magnitudes limitan y que una postura admisible debe respetar los límites aplicables. El [MCI, subapartado 3.1](Cinematica-y-restricciones#s3-1), permite ver por qué una solución geométrica también debe ser compatible con la configuración articular. **TODO:** al desarrollar 3.1, comprobar que el enlace explica cómo los límites pueden descartar soluciones. El análisis detallado de límites y otras restricciones se desarrolla en [5.4, límites articulares y restricciones](Cinematica-y-restricciones#s5-4). **TODO:** al desarrollar 5.4, comprobar que el enlace cubre las magnitudes y configuraciones admisibles mencionadas aquí. Si falta un dato necesario, no se debe asumir que el límite físico es infinito: hay que declarar la hipótesis o pedir la información que falta.

#### Configuración admisible

El conjunto de configuraciones admisibles depende de los límites y de las demás restricciones del brazo y de su tarea. Para una articulación con límites de posición, una configuración válida satisface, por ejemplo,

$$
q_{i,\min} \le q_i \le q_{i,\max}.
$$

Las articulaciones continuas y otras restricciones requieren un tratamiento específico, que se desarrolla en [5.4, límites articulares y restricciones](Cinematica-y-restricciones#s5-4). **TODO:** comprobar al desarrollar 5.4 que allí se explica el tratamiento de articulaciones continuas. En un modelo cinemático, una articulación continua no debe tratarse como si tuviese un intervalo finito ordinario, salvo que la aplicación imponga uno. El cumplimiento de límites durante el seguimiento de un movimiento se aplicará en [8.2, seguimiento articular y cartesiano](Dinamica-y-control#s8-2). **TODO:** al desarrollar 8.2, comprobar que el enlace lleva al apartado donde se relacionan las referencias de movimiento con los límites articulares.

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
| [1.1. Enlaces, articulaciones y grados de libertad](#s1-1) | Identifica las articulaciones cuyas variables forman la configuración $q$. |
| [2.1. De la configuración a la pose del efector final](#s2-1) | Usa $q$ para calcular la pose del efector final. |
| [3.1. Alcanzabilidad y soluciones](Cinematica-y-restricciones#s3-1) | Relaciona la configuración con las soluciones que alcanzan una pose objetivo y con sus límites. |
| [5.4. Límites articulares y restricciones de movimiento](Cinematica-y-restricciones#s5-4) | Detalla las restricciones que determinan las configuraciones admisibles. |
| [6.1. Ecuación dinámica y significado de sus términos](Dinamica-y-control#s6-1) | Explica cómo se relacionan movimiento, dinámica y esfuerzo articular. |
| [8.2. Seguimiento articular y cartesiano](Dinamica-y-control#s8-2) | Aplica las restricciones articulares al seguimiento de un movimiento. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, cap. 2](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Configuración del robot y coordenadas articulares. |
| [Modern Robotics, 10.1: Overview of Motion Planning](https://modernrobotics.northwestern.edu/nu-gm-book-resource/10-1-overview-of-motion-planning/) | El estado depende de las variables que requiere el modelo y de la entrada de control considerada. |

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

El **Modelo Cinemático Directo (MCD)** responde a esta pregunta: dada una configuración articular, ¿qué pose tiene el efector final respecto a la base? Para responderla hay que describir la geometría de los eslabones, identificar los ejes articulares y componer las transformaciones en un orden coherente. Aquí estudiaremos dos convenciones de Denavit–Hartenberg (DH): la **clásica o estándar**, llamada **DH1** en esta wiki, y la **modificada**, llamada **DH2**. Los nombres DH1 y DH2 son etiquetas locales; en las fuentes se encontrarán como *standard/classic DH* y *modified DH*.

#### Convenciones y orden de trabajo

En cada brazo seguiremos el mismo recorrido: croquis de eslabones y joints, tabla DH de la convención, lectura de sus valores, diagrama de los marcos asignados y composición final del MCD. Todas las longitudes se expresan en metros y los ángulos en radianes. La primera columna identifica la transformación desde el marco anterior hasta el siguiente. Las hojas CSV enlazadas bajo las matrices permiten cambiar las variables articulares y recalcular sus entradas; las fórmulas usan `SIN` y `COS` para importarse en Hojas de cálculo de Google.

#### DH1: convención clásica

En DH clásica, el eje $z_{i-1}$ coincide con el eje del joint $i$. El parámetro $d_i$ desplaza sobre ese eje y $\theta_i$ gira alrededor de él. La normal común entre $z_{i-1}$ y $z_i$ define $x_i$: $a_i$ es la distancia sobre esa normal y $\alpha_i$ el giro entre los ejes $z$ alrededor de $x_i$.

![Diagrama de parámetros DH clásicos: definición gráfica de aᵢ, dᵢ, αᵢ y θᵢ](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/parametros_dh1.png)

| Parámetro | Qué representa en la figura |
|---|---|
| $a_i$ | Distancia entre $z_{i-1}$ y $z_i$ medida sobre la normal común $x_i$. |
| $d_i$ | Desplazamiento desde el marco previo a la normal común, medido a lo largo de $z_{i-1}$. |
| $\alpha_i$ | Giro de $z_{i-1}$ a $z_i$ alrededor de $x_i$. |
| $\theta_i$ | Giro de $x_{i-1}$ a $x_i$ alrededor de $z_{i-1}$. |

Figura: [“Classic-DHparameters.png”](https://commons.wikimedia.org/wiki/File:Classic-DHparameters.png), de Ollydbg, licencia [CC BY-SA 3.0](https://creativecommons.org/licenses/by-sa/3.0/). Se muestra sin modificaciones.

La matriz de la fila $i$ y el MCD de una cadena de $n$ joints son

$$
A_i^{DH1}=R_z(\theta_i)T_z(d_i)T_x(a_i)R_x(\alpha_i),\qquad
{}^0T_E=A_1^{DH1}A_2^{DH1}\cdots A_n^{DH1}{}^nT_E.
$$

##### SCARA RRP

![Croquis isométrico del SCARA RRP: eslabones, joints y distancias](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/scara-cinematica.svg)

| ${}^{i-1}T_i$ | $a_i$ | $d_i$ | $\alpha_i$ | $\theta_i$ |
|---|---:|---:|---:|---:|
| ${}^0T_1$ | $0.250$ | $0$ | $0$ | $q_1$ |
| ${}^1T_2$ | $0.250$ | $0$ | $0$ | $q_2$ |
| ${}^2T_3$ | $0$ | $-s_3$ | $0$ | $0$ |

Los dos valores $a_1=a_2=0.250$ m son las longitudes de los brazos horizontales del modelo didáctico. Los tres ejes $z$ son paralelos, por eso $\alpha_i=0$; el eje $x$ de cada fila sigue el eslabón. No hay desplazamientos fijos $d_1$ ni $d_2$. Definimos $s_3$ positivo hacia abajo, de modo que $d_3=-s_3$ sobre $z_2$ positivo. $q_1$ y $q_2$ son los giros de los joints R; el joint P no gira, así que $\theta_3=0$.

![Marcos DH1 del SCARA RRP](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/scara_dh1_marcos.png)

El MCD hasta el carro del joint prismático se muestra en una tabla SVG con desplazamiento horizontal para conservar el tamaño de lectura. La matriz final es la misma para DH1 y DH2.

|  Fila  | &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; Columna 1  | &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; Columna 2  | &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; Columna 3  | &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; Columna 4  |
|---:|---|---|---|---|
| 1 | ![Entrada 1,1](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/scara_Figura/scara-t11.svg) | ![Entrada 1,2](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/scara_Figura/scara-t12.svg) | ![Entrada 1,3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/scara_Figura/scara-t13.svg) | ![Entrada 1,4](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/scara_Figura/scara-t14.svg) |
| 2 | ![Entrada 2,1](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/scara_Figura/scara-t21.svg) | ![Entrada 2,2](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/scara_Figura/scara-t22.svg) | ![Entrada 2,3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/scara_Figura/scara-t23.svg) | ![Entrada 2,4](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/scara_Figura/scara-t24.svg) |
| 3 | ![Entrada 3,1](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/scara_Figura/scara-t31.svg) | ![Entrada 3,2](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/scara_Figura/scara-t32.svg) | ![Entrada 3,3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/scara_Figura/scara-t33.svg) | ![Entrada 3,4](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/scara_Figura/scara-t34.svg) |
| 4 | ![Entrada 4,1](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/scara_Figura/scara-t41.svg) | ![Entrada 4,2](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/scara_Figura/scara-t42.svg) | ![Entrada 4,3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/scara_Figura/scara-t43.svg) | ![Entrada 4,4](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/scara_Figura/scara-t44.svg) |

Descarga la [hoja de cálculo CSV del MCD del SCARA RRP](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/scara_Figura/mcd_scara.csv). Edita $q_1$, $q_2$ (rad) y $s_3$ (m) para recalcular la matriz.

##### UR5e

![Croquis isométrico del UR5e: eslabones, joints y distancias](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/ur5e-cinematica.svg)

| ${}^{i-1}T_i$ | $a_i$ | $d_i$ | $\alpha_i$ | $\theta_i$ |
|---|---:|---:|---:|---:|
| ${}^0T_1$ | $0$ | $0.1625$ | $\pi/2$ | $q_1$ |
| ${}^1T_2$ | $-0.4250$ | $0$ | $0$ | $q_2$ |
| ${}^2T_3$ | $-0.3922$ | $0$ | $0$ | $q_3$ |
| ${}^3T_4$ | $0$ | $0.1333$ | $\pi/2$ | $q_4$ |
| ${}^4T_5$ | $0$ | $0.0997$ | $-\pi/2$ | $q_5$ |
| ${}^5T_6$ | $0$ | $0.0996$ | $0$ | $q_6$ |

Los tramos principales miden $|a_2|=0.4250$ m y $|a_3|=0.3922$ m. Sus signos negativos aparecen porque los ejes $x_2$ y $x_3$ elegidos apuntan en sentido contrario a esos tramos. $d_1=0.1625$ m es la altura del eje del hombro; $d_4$, $d_5$ y $d_6$ representan los desplazamientos del conjunto de muñeca y flange sobre sus respectivos ejes $z$. $\alpha_1=\pi/2$ y $\alpha_4=\pi/2$ describen cambios de dirección entre ejes; $\alpha_5=-\pi/2$ describe el giro de sentido contrario. Las demás parejas de ejes son paralelas, por lo que su torsión es cero. Los seis joints son revolutos y $\theta_i=q_i$.

![Marcos DH1 del UR5e](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/ur5e_dh1_marcos.png)

El MCD hasta el flange es

$$
{}^0T_E^{DH1}(q)=A_1^{DH1}(q_1)A_2^{DH1}(q_2)A_3^{DH1}(q_3)A_4^{DH1}(q_4)A_5^{DH1}(q_5)A_6^{DH1}(q_6).
$$

Cada $A_i^{DH1}$ se obtiene sustituyendo en la matriz clásica general los cinco valores de la fila correspondiente; la tabla y el orden del producto fijan por completo la pose.

Se definen $c_i=\cos(q_i)$ y $s_i=\sin(q_i)$. La matriz completa queda:

###### Matriz completa del UR5e (común a DH1 y DH2)

La matriz final se presenta en una tabla SVG con desplazamiento horizontal para conservar el tamaño de lectura. Es la misma al multiplicar las tablas DH1 y DH2; las transformaciones intermedias sí son distintas.

|  Fila  | &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; Columna 1  | &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; Columna 2  | &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; Columna 3  | &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; Columna 4  |
|---:|---|---|---|---|
| 1 | ![Entrada 1,1](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/ur5e_Figura/ur5e-t11.svg) | ![Entrada 1,2](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/ur5e_Figura/ur5e-t12.svg) | ![Entrada 1,3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/ur5e_Figura/ur5e-t13.svg) | ![Entrada 1,4](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/ur5e_Figura/ur5e-t14.svg) |
| 2 | ![Entrada 2,1](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/ur5e_Figura/ur5e-t21.svg) | ![Entrada 2,2](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/ur5e_Figura/ur5e-t22.svg) | ![Entrada 2,3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/ur5e_Figura/ur5e-t23.svg) | ![Entrada 2,4](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/ur5e_Figura/ur5e-t24.svg) |
| 3 | ![Entrada 3,1](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/ur5e_Figura/ur5e-t31.svg) | ![Entrada 3,2](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/ur5e_Figura/ur5e-t32.svg) | ![Entrada 3,3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/ur5e_Figura/ur5e-t33.svg) | ![Entrada 3,4](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/ur5e_Figura/ur5e-t34.svg) |
| 4 | ![Entrada 4,1](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/ur5e_Figura/ur5e-t41.svg) | ![Entrada 4,2](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/ur5e_Figura/ur5e-t42.svg) | ![Entrada 4,3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/ur5e_Figura/ur5e-t43.svg) | ![Entrada 4,4](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/ur5e_Figura/ur5e-t44.svg) |

Descarga la [hoja de cálculo CSV del MCD del UR5e](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/ur5e_Figura/mcd_ur5e.csv). Edita las variables articulares para recalcular la matriz homogénea.

##### Kinova Gen3 de 7 DoF

![Croquis isométrico del Kinova Gen3: eslabones, joints y distancias](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/gen3-cinematica.svg)

La base de la tabla de Kinova está girada $\pi$ alrededor de $x$ respecto al marco DH inicial: ${}^BT_0=R_x(\pi)$. Esa transformación fija no es un joint y por eso se separa de las siete filas.

| ${}^{i-1}T_i$ | $a_i$ | $d_i$ | $\alpha_i$ | $\theta_i$ |
|---|---:|---:|---:|---:|
| ${}^0T_1$ | $0$ | $-0.2848$ | $\pi/2$ | $q_1$ |
| ${}^1T_2$ | $0$ | $-0.0118$ | $\pi/2$ | $q_2+\pi$ |
| ${}^2T_3$ | $0$ | $-0.4208$ | $\pi/2$ | $q_3+\pi$ |
| ${}^3T_4$ | $0$ | $-0.0128$ | $\pi/2$ | $q_4+\pi$ |
| ${}^4T_5$ | $0$ | $-0.3143$ | $\pi/2$ | $q_5+\pi$ |
| ${}^5T_6$ | $0$ | $0$ | $\pi/2$ | $q_6+\pi$ |
| ${}^6T_7$ | $0$ | $-0.1674$ | $\pi$ | $q_7+\pi$ |

Todos los $a_i$ son cero en esta asignación porque los ejes consecutivos se cortan y no hay longitud de normal común. Los valores absolutos de $d_i$ codifican las longitudes y pequeños offsets del brazo: $0.2848=0.1564+0.1284$, $0.0118=0.0054+0.0064$, $0.4208=0.2104+0.2104$, $0.0128=0.0064+0.0064$, $0.3143=0.2084+0.1059$ y $0.1674=0.1059+0.0615$ m. Son negativos porque los ejes $z$ elegidos apuntan en sentido contrario a esos desplazamientos. Las torsiones $\alpha_1$ a $\alpha_6$ valen $\pi/2$ porque los ejes consecutivos son ortogonales; $\alpha_7=\pi$ orienta el marco de interfaz. Los offsets $+\pi$ en $\theta_2$ a $\theta_7$ forman parte de la referencia articular definida por el fabricante.

![Marcos DH1 del Kinova Gen3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/gen3_dh1_marcos.png)

El MCD desde la base del robot hasta su interfaz es

$$
{}^BT_E^{DH1}(q)=R_x(\pi)A_1^{DH1}(q_1)A_2^{DH1}(q_2)\cdots A_7^{DH1}(q_7).
$$


Se definen $c_i=\cos(q_i)$ y $s_i=\sin(q_i)$. La matriz completa queda:

###### Matriz completa del Kinova Gen3 (común a DH1 y DH2)

La matriz final se presenta en una tabla SVG con desplazamiento horizontal para conservar el tamaño de lectura. Es la misma al multiplicar las tablas DH1 y DH2; las transformaciones intermedias sí son distintas.

|  Fila  | &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; Columna 1  | &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; Columna 2  | &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; Columna 3  | &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; Columna 4  |
|---:|---|---|---|---|
| 1 | ![Entrada 1,1](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/gen3_Figura/gen3-t11.svg) | ![Entrada 1,2](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/gen3_Figura/gen3-t12.svg) | ![Entrada 1,3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/gen3_Figura/gen3-t13.svg) | ![Entrada 1,4](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/gen3_Figura/gen3-t14.svg) |
| 2 | ![Entrada 2,1](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/gen3_Figura/gen3-t21.svg) | ![Entrada 2,2](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/gen3_Figura/gen3-t22.svg) | ![Entrada 2,3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/gen3_Figura/gen3-t23.svg) | ![Entrada 2,4](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/gen3_Figura/gen3-t24.svg) |
| 3 | ![Entrada 3,1](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/gen3_Figura/gen3-t31.svg) | ![Entrada 3,2](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/gen3_Figura/gen3-t32.svg) | ![Entrada 3,3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/gen3_Figura/gen3-t33.svg) | ![Entrada 3,4](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/gen3_Figura/gen3-t34.svg) |
| 4 | ![Entrada 4,1](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/gen3_Figura/gen3-t41.svg) | ![Entrada 4,2](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/gen3_Figura/gen3-t42.svg) | ![Entrada 4,3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/gen3_Figura/gen3-t43.svg) | ![Entrada 4,4](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/gen3_Figura/gen3-t44.svg) |

Descarga la [hoja de cálculo CSV del MCD del Kinova Gen3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/gen3_Figura/mcd_gen3.csv). Edita las variables articulares para recalcular la matriz homogénea.

En DH2, el marco $i$ se asocia al eje del joint $i$. Los parámetros $a_{i-1}$ y $\alpha_{i-1}$ describen la normal común y el giro entre $z_{i-1}$ y $z_i$; $d_i$ y $\theta_i$ se miden sobre o alrededor de $z_i$. Por eso el índice de $a$ y $\alpha$ se desplaza respecto a la tabla clásica.

![Diagrama de parámetros DH modificados: definición gráfica de aᵢ₋₁, dᵢ, αᵢ₋₁ y θᵢ](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/parametros_dh2.png)

| Parámetro | Qué representa en la figura |
|---|---|
| $a_{i-1}$ | Distancia entre $z_{i-1}$ y $z_i$ medida sobre $x_{i-1}$. |
| $d_i$ | Desplazamiento a lo largo del eje del joint $z_i$. |
| $\alpha_{i-1}$ | Giro de $z_{i-1}$ a $z_i$ alrededor de $x_{i-1}$. |
| $\theta_i$ | Giro del joint $i$ alrededor de $z_i$. |

Figura: [“DHParameter.png”](https://commons.wikimedia.org/wiki/File:DHParameter.png), de Ollydbg, licencia [GNU FDL 1.2 o posterior](https://www.gnu.org/licenses/old-licenses/fdl-1.2.html). Se muestra sin modificaciones.

La transformación modificada y la composición de una cadena son

$$
A_i^{DH2}=R_x(\alpha_{i-1})T_x(a_{i-1})R_z(\theta_i)T_z(d_i),\qquad
{}^0T_E=A_1^{DH2}A_2^{DH2}\cdots A_n^{DH2}{}^nT_E.
$$

Para comparar ambos métodos usamos la misma geometría y los mismos ceros articulares. Solo cambia la asignación de los marcos y, por tanto, la tabla; la pose final debe coincidir.

##### SCARA RRP

![Croquis isométrico del SCARA RRP: eslabones, joints y distancias](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/scara-cinematica.svg)

| ${}^{i-1}T_i$ | $a_{i-1}$ | $d_i$ | $\alpha_{i-1}$ | $\theta_i$ |
|---|---:|---:|---:|---:|
| ${}^0T_1$ | $0$ | $0$ | $0$ | $q_1$ |
| ${}^1T_2$ | $0.250$ | $0$ | $0$ | $q_2$ |
| ${}^2T_3$ | $0.250$ | $-s_3$ | $0$ | $0$ |

$a_0=0$ porque no hay distancia lateral entre base y el primer eje. $a_1$ y $a_2$ son los dos tramos de $250$ mm. Como los ejes $z$ son paralelos, las torsiones son cero. $d_3=-s_3$ conserva el sentido positivo del recorrido hacia abajo; los otros desplazamientos son nulos. Solo los dos primeros joints giran, así que $\theta_1=q_1$, $\theta_2=q_2$ y $\theta_3=0$.

![Marcos DH2 del SCARA RRP](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/scara_dh2_marcos.png)

El resultado final coincide entrada a entrada con la tabla completa del SCARA RRP presentada en DH1. El [CSV del MCD](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/scara_Figura/mcd_scara.csv) evalúa esa matriz común a ambas convenciones.

##### UR5e

![Croquis isométrico del UR5e: eslabones, joints y distancias](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/ur5e-cinematica.svg)

| ${}^{i-1}T_i$ | $a_{i-1}$ | $d_i$ | $\alpha_{i-1}$ | $\theta_i$ |
|---|---:|---:|---:|---:|
| ${}^0T_1$ | $0$ | $0.1625$ | $0$ | $q_1$ |
| ${}^1T_2$ | $0$ | $0$ | $\pi/2$ | $q_2$ |
| ${}^2T_3$ | $-0.4250$ | $0$ | $0$ | $q_3$ |
| ${}^3T_4$ | $-0.3922$ | $0.1333$ | $0$ | $q_4$ |
| ${}^4T_5$ | $0$ | $0.0997$ | $\pi/2$ | $q_5$ |
| ${}^5T_6$ | $0$ | $0.0996$ | $-\pi/2$ | $q_6$ |

$\alpha_0=0$ porque el marco base se alinea con el eje del joint 1. $a_0$ y $a_1$ son cero para las dos primeras separaciones; $a_2=-0.4250$ m y $a_3=-0.3922$ m recorren los eslabones del hombro y el codo, con signo fijado por $x$. Los desplazamientos sobre $z_i$ mantienen los valores de altura y muñeca de la geometría UR5e. Las torsiones no nulas ($\alpha_1$, $\alpha_4$, $\alpha_5$) describen las direcciones de los ejes de hombro y muñeca. Todos los $\theta_i$ son las variables revolutas $q_i$.

![Marcos DH2 del UR5e](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/ur5e_dh2_marcos.png)

El MCD hasta el flange es

$$
{}^0T_E^{DH2}(q)=A_1^{DH2}(q_1)A_2^{DH2}(q_2)A_3^{DH2}(q_3)A_4^{DH2}(q_4)A_5^{DH2}(q_5)A_6^{DH2}(q_6).
$$

La transformación final de DH2 es exactamente la [matriz completa del UR5e, común a DH1 y DH2](#matriz-completa-del-ur5e-comun-a-dh1-y-dh2). Ambos productos dan cada una de sus 16 componentes; cambian las transformaciones y marcos intermedios, no la pose final.

##### Kinova Gen3 de 7 DoF

![Croquis isométrico del Kinova Gen3: eslabones, joints y distancias](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/gen3-cinematica.svg)

Se conserva ${}^BT_0=R_x(\pi)$ como transformación fija de base. La tabla modificada se deriva de la cadena clásica anterior: $a_{i-1}$ y $\alpha_{i-1}$ pasan a describir el tramo entre ejes, y los ceros articulares se mantienen.

| ${}^{i-1}T_i$ | $a_{i-1}$ | $d_i$ | $\alpha_{i-1}$ | $\theta_i$ |
|---|---:|---:|---:|---:|
| ${}^0T_1$ | $0$ | $-0.2848$ | $0$ | $q_1$ |
| ${}^1T_2$ | $0$ | $-0.0118$ | $\pi/2$ | $q_2+\pi$ |
| ${}^2T_3$ | $0$ | $-0.4208$ | $\pi/2$ | $q_3+\pi$ |
| ${}^3T_4$ | $0$ | $-0.0128$ | $\pi/2$ | $q_4+\pi$ |
| ${}^4T_5$ | $0$ | $-0.3143$ | $\pi/2$ | $q_5+\pi$ |
| ${}^5T_6$ | $0$ | $0$ | $\pi/2$ | $q_6+\pi$ |
| ${}^6T_7$ | $0$ | $-0.1674$ | $\pi/2$ | $q_7+\pi$ |

Todos los $a_{i-1}$ son cero porque los ejes consecutivos de esta asignación se cortan. Los $d_i$ conservan los desplazamientos nominales medidos sobre el eje del joint y su signo sigue la orientación del marco; sus magnitudes corresponden a las sumas geométricas indicadas en la tabla clásica. $\alpha_0=0$ al alinear el primer marco con la base; $\alpha_1$ a $\alpha_6$ valen $\pi/2$ por la ortogonalidad de los ejes sucesivos. Los offsets articulares de $+\pi$ se mantienen. Al final se aplica ${}^7T_E=R_x(\pi)$ para orientar el marco de la interfaz del fabricante; esta torsión terminal se separa de los siete joints.

![Marcos DH2 del Kinova Gen3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/gen3_dh2_marcos.png)

El MCD desde la base del robot hasta la interfaz es

$$
{}^BT_E^{DH2}(q)=R_x(\pi)A_1^{DH2}(q_1)A_2^{DH2}(q_2)\cdots A_7^{DH2}(q_7)R_x(\pi).
$$

La transformación final DH2 coincide, entrada a entrada, con la [matriz completa del Kinova Gen3, común a DH1 y DH2](#matriz-completa-del-kinova-gen3-comun-a-dh1-y-dh2). La matriz fija final orienta el marco de interfaz respecto al último marco DH2 y no añade desplazamiento.

#### Métodos que también se utilizan

DH1 y DH2 son las dos convenciones que aplicamos aquí. También se puede modelar cada joint con su propia transformación homogénea o usar el producto de exponenciales (*Product of Exponentials*, PoE). Esos métodos se nombran para reconocerlos, pero no se desarrollan en este subapartado.

> [!NOTE]
> Los parámetros de fabricante son nominales. Una unidad física calibrada puede diferir ligeramente. El SCARA es un modelo didáctico de esta wiki.

#### Ejemplo integrado

El programa Python de [`repo/Ejercicios/Python`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/tree/main/Ejercicios/Python) genera los seis diagramas de marcos a partir de las tablas explícitas, sin leer URDF. En cada robot, DH1 y DH2 producen la misma pose del efector para una misma configuración.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Mezclar una fila clásica con una tabla modificada | Comprueba los subíndices y aplica una sola fórmula de transformación a todas las filas. |
| Interpretar $a_i$ como longitud exterior de la carcasa | Mide entre ejes sobre la normal común; el signo depende del sentido de $x_i$. |
| Cambiar el signo de $d_i$ o perder un offset angular | Declara los sentidos de los ejes y conserva los ceros articulares definidos por el modelo. |
| Comparar matrices intermedias de DH1 y DH2 | Compara la pose final en el mismo marco; las asignaciones intermedias difieren. |
| Omitir la transformación fija de base o herramienta | Incluye y nombra los marcos de base, flange e interfaz que queden fuera de la tabla. |

#### 💡 Resumen

Para cada robot, el MCD sale de elegir una convención, llenar su tabla de acuerdo con los ejes, sustituir los parámetros en la matriz de esa convención y multiplicar las transformaciones en orden desde la base. DH1 y DH2 pueden dar matrices intermedias distintas y aun así producir la misma pose final.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [Transformadas en Métodos Matemáticos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki) | Desarrolla las transformaciones homogéneas que aparecen en cada fila DH. |
| [MCI](Cinematica-y-restricciones#a3) | Usa el MCD para evaluar configuraciones candidatas a una pose objetivo. |
| [Jacobianos](Cinematica-y-restricciones#a4) | Relaciona cambios articulares con el movimiento local del efector. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Universal Robots, parámetros DH](https://www.universal-robots.com/articles/ur/application-installation/dh-parameters-for-calculations-of-kinematics-and-dynamics/) | Parámetros clásicos nominales del UR5e usados en las tablas. |
| [Kinova Gen3 User Guide, tabla 94 y figuras 87/88](https://www.kinovarobotics.com/uploads/User-Guide-Gen3-R07.pdf) | Tabla DH clásica, parámetros nominales, offsets articulares y marcos del Gen3. |
| [Robotics Toolbox for Python: modelos DH](https://petercorke.github.io/robotics-toolbox-python/arm_dh.html) | Orden de composición de DH clásica y modificada y representación de variables articulares. |
| [Craig, Introduction to Robotics: Mechanics and Control](https://books.google.com/books/about/Introduction_to_Robotics.html?id=MqMeAQAAIAAJ) | Convención DH modificada y ubicación proximal de los marcos. |
| [Modern Robotics, caps. 3–4](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Pose, transformaciones homogéneas y composición de la cadena cinemática. |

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
| [Trabajo Final](Interaccion-y-validacion#trabajo-final) | Define pruebas repetibles con los tres modelos de referencia. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, cap. 4](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Cálculo de la pose a partir de una configuración y cadena cinemática. |
| [Pinocchio: kinematic algorithms](https://gepettoweb.laas.fr/doc/stack-of-tasks/pinocchio/master/doxygen-html/md_doc_a-features_f-kinematic.html) | Cálculo independiente de poses de joints y Jacobianos. |

#### 🔧 Recursos prácticos pendientes

- **TODO — Código:** crear pruebas de referencia del MCD que detecten eje invertido, orden articular incorrecto y transformación de herramienta omitida.

#### Tabla visual de comprobación DH1

Cada columna muestra el mismo brazo en una configuración distinta. Los marcos DH1 siguen los cambios de articulación: primero se altera $J_2$ y después se conserva ese cambio mientras se modifica también $J_3$. El SCARA usa un desplazamiento prismático de $0.050\,\mathrm{m}$ en $J_3$; UR5e y Gen3 giran $J_3$ otros $45^\circ$. El color identifica los ejes $x$ (rojo), $y$ (verde) y $z$ (azul).

| Brazo | Referencia ($q=0$) | $J_2=+45^\circ$ | Cambio acumulado en $J_2$ y $J_3$ |
|---|---|---|---|
| SCARA RRP | <img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/scara_dh1_marcos.png" alt="Marcos DH1 del SCARA en la configuración de referencia" width="300"> | <img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/comprobacion/scara_dh1_j2.png" alt="Marcos DH1 del SCARA con J2 girado 45 grados" width="300"> | <img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/comprobacion/scara_dh1_j2_j3.png" alt="Marcos DH1 del SCARA con J2 girado 45 grados y J3 desplazado 0.050 metros" width="300"> |
| UR5e | <img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/ur5e_dh1_marcos.png" alt="Marcos DH1 del UR5e en la configuración de referencia" width="300"> | <img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/comprobacion/ur5e_dh1_j2.png" alt="Marcos DH1 del UR5e con J2 girado 45 grados" width="300"> | <img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/comprobacion/ur5e_dh1_j2_j3.png" alt="Marcos DH1 del UR5e con J2 y J3 girados 45 grados" width="300"> |
| Kinova Gen3, 7 DoF | <img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/gen3_dh1_marcos.png" alt="Marcos DH1 del Gen3 en la configuración de referencia" width="300"> | <img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/comprobacion/gen3_dh1_j2.png" alt="Marcos DH1 del Gen3 con J2 girado 45 grados" width="300"> | <img src="https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/comprobacion/gen3_dh1_j2_j3.png" alt="Marcos DH1 del Gen3 con J2 y J3 girados 45 grados" width="300"> |

Las imágenes son diagramas 3D generados por [`mcd_frames.py`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/Python/mcd_frames.py). En cada caso se conserva la geometría DH1 y se actualizan la posición y orientación de los marcos con la configuración indicada. Sirven para comprobar visualmente que los marcos siguen la articulación que se ha movido; la prueba numérica independiente queda pendiente.


---

## ➡️ Continuar

- [Cinemática y restricciones](Cinematica-y-restricciones) — MCI, Jacobianos, singularidades, redundancia y colisiones.
- [Volver al inicio de esta wiki](Home)
