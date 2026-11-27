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

#### De la geometría a los ejes articulares

Empezamos con un croquis de cada brazo y sus distancias cinemáticas. Las cotas describen la distancia entre ejes y los desplazamientos entre marcos, no el tamaño exterior de las carcasas.

| Robot | Cadena cinemática isométrica |
|---|---|
| SCARA RRP | ![Vista isométrica del SCARA RRP con los eslabones como líneas finas, cilindros de joint y longitudes de los dos tramos](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/scara-cinematica.svg) |
| UR5e | ![Vista isométrica del UR5e con eslabones lineales, seis cilindros revolutos y distancias nominales entre ejes](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/ur5e-cinematica.svg) |
| Kinova Gen3 | ![Vista isométrica del Kinova Gen3 con eslabones lineales, siete cilindros revolutos y distancias entre ejes](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/gen3-cinematica.svg) |

Cada vista reúne eslabones, joints y distancias en un solo croquis isométrico. Las líneas finas conectan los ejes articulares; los cilindros marcan los joints revolutos y las flechas rojas indican el giro. En el SCARA, el tercer joint es prismático y se representa con una flecha de desplazamiento. Las claves L1, L2, etc. conectan cada tramo con su distancia nominal en la leyenda. Las dimensiones del UR5e y del Gen3 proceden de sus fabricantes; el SCARA RRP es el modelo didáctico de esta wiki.

#### DH1: convención clásica

La convención clásica coloca el eje $z_{i-1}$ sobre el eje del joint $i$. El eje $x_i$ se elige sobre la normal común entre $z_{i-1}$ y $z_i$; si los ejes se cortan, existen varias elecciones posibles para esa normal. Los cuatro parámetros describen los movimientos entre marcos consecutivos:

![Diagrama de los parámetros DH clásicos: θᵢ y dᵢ se refieren al eje zᵢ₋₁; aᵢ y αᵢ describen la normal común y el giro entre zᵢ₋₁ y zᵢ.](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/parametros_dh1.png)

| Parámetro | Significado en DH clásica |
|---|---|
| $\theta_i$ | Giro alrededor de $z_{i-1}$, desde $x_{i-1}$ hasta $x_i$. |
| $d_i$ | Desplazamiento a lo largo de $z_{i-1}$. |
| $a_i$ | Distancia entre $z_{i-1}$ y $z_i$, medida sobre $x_i$. |
| $\alpha_i$ | Giro de $z_{i-1}$ a $z_i$ alrededor de $x_i$. |

Figura: [“Classic-DHparameters.png”](https://commons.wikimedia.org/wiki/File:Classic-DHparameters.png), de Ollydbg, con licencia [CC BY-SA 3.0](https://creativecommons.org/licenses/by-sa/3.0/). Se muestra sin modificaciones.

En la figura clásica, $a_i$ es la longitud de la normal común entre los dos ejes $z$; $\alpha_i$ es su giro relativo alrededor de esa normal. $d_i$ y $\theta_i$ se miden respecto al eje $z_{i-1}$: uno es un desplazamiento y el otro un giro. El signo depende de los sentidos positivos elegidos para los marcos.

La transformación de DH clásica se compone en este orden:

$$
{}^{i-1}T_i = R_z(\theta_i)\,T_z(d_i)\,T_x(a_i)\,R_x(\alpha_i).
$$

Para un joint revoluto, $\theta_i$ contiene la variable articular y $d_i$ es constante. Para uno prismático, la variable aparece en $d_i$ y $\theta_i$ es constante.

#### DH2: convención modificada

La convención modificada asociada a Craig coloca $z_i$ sobre el eje del joint $i$ y mide la geometría entre los marcos con otra indexación. Una escritura habitual de sus parámetros es $(a_{i-1},\alpha_{i-1},d_i,\theta_i)$:

![Diagrama de parámetros DH modificados: aᵢ₋₁ y αᵢ₋₁ se miden respecto de xᵢ₋₁; dᵢ y θᵢ describen desplazamiento y giro alrededor de zᵢ.](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/parametros_dh2.png)

| Parámetro | Significado en DH modificada |
|---|---|
| $\theta_i$ | Giro del joint $i$ alrededor de $z_i$. |
| $d_i$ | Desplazamiento del joint $i$ a lo largo de $z_i$. |
| $a_{i-1}$ | Distancia entre $z_{i-1}$ y $z_i$ medida sobre $x_{i-1}$. |
| $\alpha_{i-1}$ | Giro entre los ejes $z_{i-1}$ y $z_i$ alrededor de $x_{i-1}$. |

Figura: [“DHParameter.png”](https://commons.wikimedia.org/wiki/File:DHParameter.png), de Ollydbg, bajo licencia [GNU FDL 1.2 o posterior](https://www.gnu.org/licenses/old-licenses/fdl-1.2.html). Se muestra sin modificaciones.

En la figura modificada, $a_{i-1}$ es la distancia entre los ejes articulares medida sobre $x_{i-1}$, y $\alpha_{i-1}$ es el giro que alinea esos ejes alrededor de $x_{i-1}$. Los otros dos parámetros describen el movimiento del joint $i$: $d_i$ desplaza a lo largo de $z_i$ y $\theta_i$ gira alrededor de ese eje. Para un joint prismático la variable articular pasa a ser $d_i$.

Con esta notación, la transformación habitual es

$$
{}^{i-1}T_i = R_x(\alpha_{i-1})\,T_x(a_{i-1})\,R_z(\theta_i)\,T_z(d_i).
$$

En ambos métodos, una articulación revoluta hace variable el ángulo y una prismática hace variable el desplazamiento. Lo que cambia es dónde se asignan los marcos, qué índices reciben los parámetros geométricos y el orden de composición.

Una vez definida cada transformación local $A_i(q_i)$, el MCD de una cadena serial se obtiene componiéndolas desde la base hasta la herramienta:

$$
{}^0T_E(q) = A_1(q_1)A_2(q_2)\cdots A_n(q_n)\,{}^nT_E.
$$

La transformación fija ${}^nT_E$ recoge cualquier separación entre el último marco DH y la herramienta. La matriz resultante permite leer la posición y orientación del efector respecto a la base. La teoría general de composición y cambios de marco se amplía en [Métodos Matemáticos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki).

#### Comparación de marcos en los tres brazos

El código Python de [`repo/Ejercicios/Python`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/tree/main/Ejercicios/Python) genera los marcos tridimensionales para cada robot y convención. Las figuras de DH1 y DH2 parten de los mismos ejes articulares nominales en $q=0$; solo cambia la asignación de marcos.

| Robot | DH1 · clásica | DH2 · modificada |
|---|---|---|
| SCARA RRP | ![Marcos DH1 del SCARA RRP](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/scara_dh1_marcos.png) | ![Marcos DH2 del SCARA RRP](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/scara_dh2_marcos.png) |
| UR5e | ![Marcos DH1 del UR5e](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/ur5e_dh1_marcos.png) | ![Marcos DH2 del UR5e](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/ur5e_dh2_marcos.png) |
| Kinova Gen3 | ![Marcos DH1 del Kinova Gen3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/gen3_dh1_marcos.png) | ![Marcos DH2 del Kinova Gen3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/2-MCD/gen3_dh2_marcos.png) |

Una tabla DH solo tiene sentido junto con la convención, la numeración de joints y los marcos de base y herramienta usados. No se deben mezclar filas DH1 y DH2 ni cambiar la convención de una tabla sin reasignar los marcos y recalcular sus parámetros. Distintas asignaciones válidas pueden dar tablas diferentes para el mismo brazo.

DH es una forma compacta de parametrizar cadenas articuladas, no la única forma de calcular el MCD. También se puede componer directamente una transformación por joint o describir la cadena mediante el producto de exponenciales (*Product of Exponentials*, PoE). Aquí nos centraremos en las dos variantes DH acordadas; los otros enfoques quedan nombrados para reconocerlos.

> [!NOTE]
> Los valores de fabricante son nominales. Un brazo físico calibrado puede diferir ligeramente de la tabla nominal. Estas figuras explican la asignación de marcos y no validan la calibración de una unidad concreta.

#### Ejemplo integrado

Al ejecutar el programa con `--robot ur5e --metodo dh1` se genera el diagrama de los marcos de la convención clásica; con `--robot gen3 --metodo dh2` se genera el de la convención modificada. El comando predeterminado crea los seis diagramas DH en PNG, listos para integrarse en la wiki. Las cotas y los cilindros de geometría/joints se muestran en croquis SVG separados; el programa no lee URDF.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Tratar DH clásica y DH modificada como una misma tabla | Comprueba la convención, el orden de transformación y los subíndices antes de calcular. |
| Confundir la longitud física de una carcasa con $a_i$ | $a_i$ mide entre ejes articulares sobre la normal común; no tiene por qué coincidir con la longitud exterior visible. |
| Omitir el signo de un eje o el cero articular | Declara sentido positivo, offset y configuración de referencia; en el SCARA, el recorrido prismático positivo baja y se representa con $q_3=-\text{recorrido}$. |
| Pensar que la tabla DH es única para cada robot | Indica la asignación de marcos y la transformación fija de base y herramienta; varias asignaciones pueden ser válidas. |
| Suponer que parámetros nominales garantizan la pose exacta de cualquier unidad | Distingue valores de catálogo de los parámetros calibrados del robot físico. |

#### 💡 Resumen

El MCD compone transformaciones desde la base hasta la herramienta. DH clásica (DH1) y DH modificada (DH2) describen esa cadena mediante cuatro parámetros por articulación, pero asignan los marcos y ordenan las transformaciones de forma diferente. El tipo de joint determina si la variable aparece como giro o desplazamiento.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [Transformadas en Métodos Matemáticos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki) | Explica la composición de transformaciones homogéneas y los cambios de marco usados en ambos métodos. |
| [MCI](Cinematica-y-restricciones#a3) | Usa el MCD para evaluar configuraciones candidatas a una pose objetivo. |
| [Jacobianos](Cinematica-y-restricciones#a4) | Relaciona cambios articulares locales con la velocidad del efector. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Robotics Toolbox for Python: modelos DH](https://petercorke.github.io/robotics-toolbox-python/arm_dh.html) | Orden de las transformaciones clásica y modificada; el tipo de joint determina si la variable es $\theta$ o $d$. |
| [UPC, Robot modelling](https://sir.upc.edu/projects/kinematics_dynamics_control_theory/foundations/robotmodelling/robotmodelling.html) | Eje $z_i$ en DH modificada y matriz homogénea asociada a sus parámetros. |
| [Universal Robots, parámetros DH](https://www.universal-robots.com/articles/ur/application-installation/dh-parameters-for-calculations-of-kinematics-and-dynamics/) | Parámetros cinemáticos nominales usados para el croquis del UR5e. |
| [Kinova Gen3 User Guide, tabla 94 y figuras 84/88](https://www.kinovarobotics.com/uploads/User-Guide-Gen3-R07.pdf) | Tabla clásica nominal, marcos y dimensiones del modelo Gen3 de siete grados de libertad. |
| [Modern Robotics, caps. 3–4](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Pose rígida, transformaciones homogéneas y cálculo de cinemática directa. |

#### 🔧 Recurso audiovisual pendiente

- **TODO — Vídeo:** grabar una comparación de un mismo brazo y postura con DH1 y DH2, señalando qué marcos cambian y cómo ambas asignaciones representan la misma cadena física.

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

#### 🔧 Recursos prácticos pendientes

- **TODO — Código, paquete MCD:** calcular desde el modelo las poses de todos los enlaces y del efector final para una configuración; mostrar matriz, posición, orientación, marco y unidades.
- **TODO — Diagrama del MCD:** representar los marcos de base, herramienta y cada joint para SCARA, UR5e y Gen3, e indicar qué movimiento aporta cada uno; permitirá contar visualmente sus 3, 6 y 7 DoF.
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
| [Trabajo Final](Interaccion-y-validacion#trabajo-final) | Define pruebas repetibles con los tres modelos de referencia. |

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
