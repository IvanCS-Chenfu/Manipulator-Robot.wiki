# 🤝 Interacción, validación y Trabajo Final

> La última hoja conecta el modelo del manipulador con el contacto, estudia control de interacción y define cómo contrastar los cálculos propios con Pinocchio.

⬅️ [Hoja anterior: Dinámica y control](Dinamica-y-control)

## 📑 Índice de esta hoja

- [9. Contacto y agarre](#a9)

  - [9.1. Contacto, fuerzas y marcos de interacción](#s9-1)

  - [9.2. Efector final y agarre básico](#s9-2)

- [10. Control de impedancia](#a10)

  - [10.1. Relación dinámica entre movimiento y fuerza](#s10-1)

- [11. Control de fuerza](#a11)

  - [11.1. Regulación de fuerza durante el contacto](#s11-1)

- [12. Contraste de cálculos con Pinocchio](#a12)

  - [12.1. Comparación de magnitudes cinemáticas y dinámicas](#s12-1)

  - [12.2. Comparación de controladores con distinto cálculo de modelo](#s12-2)

- [13. Trabajo Final — Modelo y control genéricos a partir de URDF](#trabajo-final)

  - [Cálculo dinámico a partir del URDF](#tf-dinamica)

  - [Compensación por gravedad en Gazebo](#tf-compensacion-gravedad)

  - [Control cartesiano de trayectorias desde URDF](#tf-control-cartesiano-trayectorias)

  - [Control cartesiano de impedancia desde URDF](#tf-control-cartesiano-impedancia)

  - [Control de fuerza desde URDF](#tf-control-fuerza-urdf)

## <a id="a9"></a>9. Contacto y agarre

**Pregunta que responde:** ¿qué cambia cuando el manipulador toca un objeto y cómo se describe una sujeción? El contacto introduce fuerzas y restricciones que no aparecen en el movimiento libre.

### 🧠 Mapa del apartado

```mermaid
flowchart LR
    A["9.1 Cinemática y fuerzas de contacto"] --> B["9.2 Efector y agarre"]
    click A "#s9-1" "Ir a contacto y wrench"
    click B "#s9-2" "Ir a agarre"
```

### 📚 Fuentes del apartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, cap. 12: Grasping and Manipulation](https://www.cambridge.org/core/books/modern-robotics/grasping-and-manipulation/EBABA95B02B225F50DDBFF2BD14A8F97) | Cinemática de contacto, fuerzas de contacto, fricción y problemas básicos de agarre |
| [Modern Robotics, cap. 5](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Relación entre wrench cartesiano y fuerzas articulares mediante el Jacobiano |

### <a id="s9-1"></a>9.1. Contacto, fuerzas y marcos de interacción

En movimiento libre, el brazo cambia de pose sin que el efector esté obligado por una superficie u objeto. En contacto, la geometría restringe el movimiento y las fuerzas de interacción afectan al robot y al objeto. Un mismo contacto puede permitir deslizar, rodar, permanecer adherido o separarse; el modelo que se use debe indicar qué comportamiento considera.

#### Wrench y marco

Un **wrench** reúne fuerza y momento en un punto y marco declarados. Para una fuerza $f$ aplicada en el punto $p$, el momento respecto al origen de otro marco incluye el brazo de palanca $p\times f$. Por eso los componentes de wrench cambian si se cambia el punto de referencia o se rota el marco.

Con un Jacobiano compatible, el principio de potencia virtual relaciona wrench y pares:

$$
\tau_{ext}=J(q)^T W_{ext}.
$$

El signo depende de si $W_{ext}$ representa la fuerza del entorno sobre el robot o del robot sobre el entorno. En esta wiki, en la ecuación dinámica se define como la acción externa sobre el robot. Si una interfaz usa el sentido contrario, debe convertirse explícitamente.

#### Restricciones y fricción

Una superficie impide penetración en su dirección normal en el modelo ideal. En la dirección tangencial puede haber adherencia o deslizamiento, sujeto a una hipótesis de fricción. La fuerza normal de contacto no puede elegirse arbitrariamente si el contacto no está activo; el modelo de contacto decide cuándo aparecen fuerzas y con qué límites.

Una simulación puede aproximar fricción y rigidez de contacto. Sus parámetros y su paso temporal influyen en los resultados; una fuerza simulada no es una medición física ni prueba por sí sola la estabilidad del controlador.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Comparar wrenches en marcos distintos | Transforma fuerza y momento, incluyendo el cambio de punto de referencia. |
| Aplicar $J^T W$ con orden de componentes diferente | Declara el orden de twist/wrench y conserva la dualidad de potencia. |
| Interpretar fuerza normal negativa como contacto válido | Revisa la convención de normal y el modelo de unilateralidad del contacto. |
| Confundir fuerza de contacto simulada con lectura de sensor | Identifica si el valor procede del modelo físico, de un sensor o de una estimación. |

#### 💡 Resumen

El contacto añade fuerzas y restricciones. Para relacionar una interacción con articulaciones hay que usar un wrench y Jacobiano expresados en convenciones compatibles.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [Jacobiano y estática](Cinematica-y-restricciones#a4) | Traduce wrench de herramienta a esfuerzo articular. |
| [Modelo dinámico](Dinamica-y-control#a6) | Incorpora wrench externo y dinámica del brazo. |
| [Control de fuerza](#a11) | Regula la interacción durante el contacto. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, caps. 5 y 12](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Wrenches, estática de cadenas, contacto y fuerzas de fricción. |

#### 🔧 Recursos prácticos pendientes

- **TODO — Código, paquete de interacción:** transformar un wrench entre dos marcos y comparar su efecto articular calculado con $J^TW$.
- **TODO — Diagrama:** dibujar fuerza normal, tangencial, momento y marco del punto de contacto.
- **TODO — Vídeo:** hacer contacto con una superficie en simulación y mostrar la fuerza, el marco y el signo adoptado.

### <a id="s9-2"></a>9.2. Efector final y agarre básico

El **efector final** es la herramienta fijada al brazo. Puede ser una pinza, ventosa, herramienta rígida o punto de empuje. El agarre aparece cuando uno o varios contactos limitan el movimiento relativo entre herramienta y objeto lo suficiente para la tarea.

#### Fuerzas y estabilidad cualitativa

Una pinza debe aplicar fuerzas compatibles con la geometría y la fricción de los contactos. Si las fuerzas disponibles no pueden equilibrar una perturbación, el objeto puede deslizarse o escapar. El concepto de **force closure** formaliza una condición de agarre capaz de oponerse a wrenches de perturbación dentro del modelo de contacto adoptado.

Esta wiki introducirá contacto, fricción y agarre con ejemplos elementales. No cubrirá síntesis avanzada de agarres, percepción de objetos ni planificación de manipulación. La demostración debe declarar el objeto, herramienta, contactos y supuestos; no asumir que un objeto queda agarrado solo porque las geometrías se solapan visualmente.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Confundir contacto con agarre estable | Comprueba si los contactos pueden equilibrar perturbaciones bajo el modelo asumido. |
| Ignorar fricción y dirección de las normales | Indica orientación de superficies y límite de fricción utilizado. |
| Suponer que todos los brazos tienen la misma pinza | Identifica efector real y cadena fija que lo conecta al flange. |
| Declarar éxito por ver el objeto junto a la herramienta | Verifica que el objeto se mueve con el brazo y no se desliza o atraviesa la geometría. |

#### 💡 Resumen

El efector aplica fuerzas a través de contactos. Un agarre estable depende de la disposición de contactos y de las fuerzas que el modelo permite transmitir.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [Colisiones y contacto](Cinematica-y-restricciones#s5-5) | Distingue una colisión prohibida de un contacto previsto. |
| [Control de impedancia](#a10) | Ajusta el comportamiento del brazo al interactuar con un objeto. |
| [Control de fuerza](#a11) | Regula una fuerza aplicada en el contacto. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, cap. 12](https://www.cambridge.org/core/books/modern-robotics/grasping-and-manipulation/EBABA95B02B225F50DDBFF2BD14A8F97) | Modelos de contacto, fricción, agarre y force closure. |

#### 🔧 Recursos prácticos pendientes

- **TODO — Código:** preparar un experimento de empuje o agarre elemental con el efector disponible y un criterio observable de éxito/fallo.
- **TODO — Diagrama:** representar contactos y wrenches que actúan sobre el objeto, indicando las hipótesis de fricción.
- **TODO — Vídeo:** mostrar aproximación, contacto y traslado breve de un objeto, junto a una señal que confirme si se mantiene el agarre.

## <a id="a10"></a>10. Control de impedancia

**Pregunta que responde:** ¿cómo especificar cuánto se desvía el efector cuando recibe una fuerza externa, y cómo controlar que esa respuesta sea estable y predecible?

### 🧠 Mapa del apartado

```mermaid
flowchart LR
    A["9. Contacto y agarre"] --> B["10.1 Respuesta dinámica deseada"] --> C["11.1 Regulación de fuerza"]
    click A "#a9" "Ir a contacto y agarre"
    click B "#s10-1" "Ir a la relación dinámica"
    click C "#s11-1" "Ir a regulación de fuerza"
```

### 📚 Fuentes del apartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Hogan, “Impedance Control: An Approach to Manipulation: Part I—Theory”](https://doi.org/10.1115/1.3140702) | La interacción se diseña especificando una relación dinámica entre las variables de movimiento y esfuerzo en el punto de interacción. |
| [Lynch y Park, *Modern Robotics*, cap. 11](https://modernrobotics.northwestern.edu/chapters/chapter11/) | Diferencia entre objetivos de control de movimiento, fuerza e impedancia y respuesta transitoria de segundo orden. |

### <a id="s10-1"></a>10.1. Relación dinámica entre movimiento y fuerza

Cuando el efector se mueve en el aire, un controlador de posición intenta llevarlo a una referencia. Al tocar o recibir un empuje, esa estrategia puede seguir tratando de eliminar cualquier desviación. El control de impedancia plantea otra pregunta: **¿qué movimiento debe resultar de la fuerza que recibe el efector?** En vez de imponer una posición o una fuerza aisladas, se busca que el robot presente una relación dinámica elegida entre movimiento y esfuerzo.

Para fijar la convención, consideremos primero una coordenada cartesiana y una pose deseada constante. Sea $x$ la posición actual del efector, $x_d$ la deseada y $e=x-x_d$ su desviación. Sea $F_{ext}$ la fuerza que el entorno aplica sobre el robot, positiva en la dirección de esa fuerza. Un modelo objetivo de masa, amortiguador y resorte virtual es

$$
M_d\ddot e + D_d\dot e + K_d e = F_{ext}.
$$

En más dimensiones, las magnitudes son vectores y $M_d$, $D_d$ y $K_d$ son matrices deseadas. En esta ecuación, no representan necesariamente la masa, el amortiguamiento ni la rigidez física del brazo: describen la respuesta que el controlador intenta obtener en el espacio de tarea. Si la fuerza externa se mantiene y el sistema alcanza un equilibrio sin velocidad ni aceleración, el modelo escalar da $e=F_{ext}/K_d$. Por ejemplo, con $F_{ext}=10\,\mathrm{N}$ y $K_d=500\,\mathrm{N/m}$, el equilibrio ideal queda a $e=0.02\,\mathrm{m}$, es decir, 20 mm de la referencia. La rigidez determina así cuánto cede el efector ante esa carga; la masa y el amortiguamiento determinan el transitorio.

Para una pose completa se agrupan tres componentes de traslación y tres de orientación en un vector local de error y un *wrench* (fuerza y momento). El error de orientación debe calcularse con una convención angular declarada; no se deben restar sin más ángulos de Euler cerca de discontinuidades. El modelo lineal es una aproximación local, alrededor de la pose de trabajo. Las componentes traslacionales y rotacionales tienen unidades distintas, por lo que las matrices y sus parámetros deben identificarse por eje y expresarse en un marco de tarea indicado.

#### Rigidez y cumplimiento

| Parámetro deseado | Función en el modelo | Unidades por eje traslacional | Unidades por eje rotacional |
|---|---|---|---|
| $M_d$ | Determina la aceleración ante la fuerza o el momento resultante. | kg | kg·m² |
| $D_d$ | Disipa movimiento y condiciona el sobreimpulso y el asentamiento. | N·s/m | N·m·s/rad |
| $K_d$ | Relaciona una desviación sostenida con la fuerza o el momento restaurador. | N/m | N·m/rad |

Una rigidez grande reduce la desviación ante una carga dada, aunque puede exigir esfuerzos mayores. Una rigidez pequeña permite más cumplimiento y más desplazamiento. Un amortiguamiento insuficiente puede dejar oscilaciones; aumentarlo puede reducirlas, pero el resultado también depende de la masa aparente, del retardo, del muestreo y de los límites de esfuerzo. Por ello no basta con llamar “alta” o “baja” a una ganancia: hay que indicar el eje, el marco, las unidades y el resto de parámetros usados.

La implementación práctica captura la pose medida al iniciar y regula posición y orientación del efector en las direcciones alcanzables. Para ello define un wrench virtual

$$
F_v=-K(x-x_d)-D\dot{x},\qquad
M_v=-K_R e_R-D_R\omega
$$

y proyecta el *wrench* a esfuerzos articulares con el Jacobiano geométrico completo: $\tau_{cmd}=g(q)+J(q)^T\begin{bmatrix}F_v\\M_v\end{bmatrix}$. El error angular $e_R$ se calcula con el vector logarítmico de $R R_d^T$ en `base_link`, y $\omega$ es la velocidad angular en el mismo marco. La GUI permite aplicar pulsos conocidos de fuerza o par y recapturar la pose objetivo. La dinámica de masa propia del robot sigue presente, pero la GUI no configura una matriz de masa virtual independiente. Los esfuerzos se limitan según el URDF. El SCARA solo puede recuperar orientaciones compatibles con sus tres articulaciones.

#### Impedancia articular y cartesiana

En el espacio articular se formula la respuesta usando desviaciones de las coordenadas $q$ y esfuerzos articulares. En el espacio cartesiano se formula respecto al movimiento y el *wrench* del efector. La relación cinemática de velocidades y esfuerzos usa un Jacobiano y convenciones compatibles: una fuerza cartesiana no se puede aplicar como si fuera un vector de pares. La transposición del Jacobiano proyecta el *wrench* a esfuerzos articulares, con el signo fijado según se describa la acción del entorno sobre el robot o la del robot sobre el entorno.

La impedancia articular puede ser útil si el objetivo se expresa directamente como configuración del brazo; la cartesiana sirve para definir cómo debe ceder el efector. Ninguna permite controlar movimiento en direcciones que la cadena no puede realizar. Esto es relevante al comparar SCARA RRP, UR5e y Kinova Gen3: la prueba debe elegir perturbaciones realizables en cada configuración y declarar las direcciones restringidas. La demostración prevista usará impedancia cartesiana y aplicará el control por torque, apoyándose en la dinámica del apartado 6 y la compensación por gravedad del 7.

#### Diferencia frente al control de posición, fuerza y admitancia

El seguimiento de posición del apartado 8 intenta reducir el error de una referencia; ante una perturbación, su prioridad sigue siendo recuperar esa referencia. El control de impedancia define el comportamiento dinámico deseado durante la desviación. El control de fuerza, que se desarrolla en el apartado 11, busca regular una fuerza objetivo. La admitancia es otra arquitectura de interacción: mide una fuerza y la usa para generar o modificar una referencia de movimiento. La terminología concreta depende de qué variable mide y cuál regula el sistema; por eso una implementación debe describir sus señales y no solo etiquetarse como “complaciente”.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Llamar impedancia a cualquier controlador PD | Comprueba si se especifica una relación dinámica entre la desviación y la fuerza, y si la arquitectura puede producirla. |
| Interpretar rigidez baja como fuerza controlada | Una menor rigidez permite más desviación; no garantiza una fuerza constante. |
| Cambiar rigidez sin revisar amortiguamiento ni límites | Registra el transitorio y los esfuerzos; la saturación puede impedir la respuesta objetivo. |
| Comparar parámetros definidos en marcos distintos | Expresa desviación, fuerza y matrices en el mismo marco y con el mismo orden de componentes. |
| Probar una dirección inalcanzable en uno de los brazos | Selecciona una perturbación compatible con la cadena y registra qué direcciones quedan restringidas. |
| Tratar la fuerza del plugin como una medición de contacto | Distingue la perturbación conocida que se aplica de una lectura de sensor o de una fuerza estimada. |

#### 💡 Resumen

El control de impedancia busca una relación dinámica elegida entre el movimiento del efector y el *wrench* externo. Rigidez, amortiguamiento e inercia virtual condicionan cuánto cede y cómo responde en el tiempo. La ley debe expresarse en un marco y unos ejes realizables, y su implementación depende del modelo dinámico, del Jacobiano, de la interfaz de esfuerzos y de sus límites.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [Jacobiano](Cinematica-y-restricciones#a4) | Relaciona velocidad cartesiana con velocidad articular y permite proyectar el *wrench* a esfuerzos articulares. |
| [Modelo dinámico](Dinamica-y-control#a6) | Aporta la dinámica del manipulador usada por un controlador por torque. |
| [Compensación por gravedad](Dinamica-y-control#a7) | Ayuda a separar esfuerzo de sostén del comportamiento de interacción deseado. |
| [Seguimiento de trayectorias](Dinamica-y-control#a8) | Sirve de contraste: allí se intenta seguir la referencia de posición; aquí se define la respuesta ante una fuerza externa. |
| [Contacto y agarre](#a9) | Introduce la interacción física y los marcos necesarios para describir la fuerza externa. |
| [Control de fuerza](#a11) | Persigue regular una fuerza objetivo; la impedancia especifica una respuesta dinámica ante el movimiento y el esfuerzo. |
| [Controladores](https://github.com/IvanCS-Chenfu/Controladores/wiki) | Aporta fundamentos generales de realimentación y control. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Hogan, “Impedance Control: An Approach to Manipulation: Part I—Theory”](https://doi.org/10.1115/1.3140702) | Fundamento de diseñar una relación dinámica entre variables de movimiento y esfuerzo durante la interacción. |
| [Lynch y Park, *Modern Robotics*, capítulo 11](https://modernrobotics.northwestern.edu/chapters/chapter11/) | Diferencia entre objetivos de control de movimiento, fuerza e impedancia y propiedades de la respuesta transitoria. |

#### 🔧 Recurso práctico implementado localmente

- **Código creado:** `repo/Ejercicios/10-Control-de-Impedancia/Gazebo`. `manipulator_impedance` captura pose y velocidad del efector desde el URDF, aplica impedancia lineal y angular, compensa la gravedad y proyecta el *wrench* con el Jacobiano geométrico completo. La GUI selecciona impedancia baja/alta y envía pulsos configurables de fuerza o par; el puente `manipulator_gz_wrench_bridge` transforma el *wrench* de `base_link` a `world` y lo aplica con `ApplyLinkWrench`. Un watchdog retira la perturbación si deja de recibir refrescos.
- **Cobertura implementada:** SCARA RRP, UR5e y Kinova Gen3. El CSV registra fuerza/par externos, pose, error lineal y angular, velocidades, *wrench* virtual, esfuerzos aplicados y saturación. El esfuerzo articular y el *wrench* virtual se limitan.
- **Validación headless en Gazebo Harmonic:** se aplicaron pulsos de +5 N en Y y +0,3 N·m en Z, de 0,8 s, con impedancia baja/alta. Los parámetros angulares fueron $K_R=2/8$ N·m/rad y $D_R=0,25/0,5$ N·m·s/rad (baja/alta); se limitó el momento virtual a 2 N·m. La tabla muestra el pico del error angular durante el par y los errores residuales promediados entre 1,4 y 1,9 s después de soltarlo.

| Robot | Pico angular baja/alta | Error angular residual baja/alta | Error XYZ residual baja/alta | Saturación articular |
|---|---:|---:|---:|---:|
| SCARA RRP | 3,01° / 0,89° | 0,15° / <0,01° | 0,88 / 0,02 mm | No |
| UR5e | 7,68° / 2,14° | 0,16° / <0,01° | 0,27 / <0,01 mm | No |
| Kinova Gen3 | 6,69° / 2,07° | 0,65° / 0,01° | 1,11 / 0,01 mm | No |

El *wrench* de prueba es una perturbación conocida, no una lectura de sensor. `Ctrl` + clic derecho usa el plugin `MouseDrag` y no ofrece magnitud calibrada. El Gen3 puede alcanzar la pose con otra configuración articular; esta prueba evalúa la pose del efector, no el retorno exacto de cada joint.
- **Generador de gráficas creado:** `plot_impedance_log` acepta varios CSV para superponer fuerza/par externos, error lineal/angular y esfuerzos. Se comprobó la generación de las gráficas de respuesta y esfuerzo con registros de Gazebo.
- **TODO — Vídeos, uno por robot:** grabar una prueba en Gazebo para SCARA RRP, UR5e y Kinova Gen3; mostrar la perturbación, el movimiento del efector y la gráfica sincronizada de fuerza aplicada, desviación y esfuerzo, contrastando las dos configuraciones de impedancia. El usuario realizará las grabaciones.

## <a id="a11"></a>11. Control de fuerza

**Pregunta que responde:** ¿cómo regular una fuerza de contacto deseada y coordinarla con el movimiento que debe conservarse?

### 🧠 Mapa del apartado

```mermaid
flowchart LR
    A["11.1 Regulación de fuerza"] --> F["Selección de movimiento/fuerza"] --> B["Etapa 1: punto de contacto"] --> C["Etapa 2: línea sobre la mesa"]
    D["Bucle abierto: Jᵀ"] --> B
    D --> C
    E["Bucle cerrado: error + PI"] --> B
    E --> C
    click A "#s11-1" "Ir a regulación de fuerza"
    click F "#s11-1-seleccion" "Ir a la selección de ejes"
    click B "#s11-1-etapa-1" "Ir a la fuerza en un punto"
    click C "#s11-1-etapa-2" "Ir a la línea con fuerza normal"
    click D "#s11-1-abierto" "Ir al bucle abierto"
    click E "#s11-1-cerrado" "Ir al bucle cerrado"
```

### 📚 Fuentes del apartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Raibert y Craig, “Hybrid Position/Force Control of Manipulators”](https://doi.org/10.1115/1.3139652) | Coordinación de restricciones de posición y fuerza en coordenadas de tarea |
| [Khatib, “A Unified Approach for Motion and Force Control…”](https://doi.org/10.1109/JRA.1987.1087068) | Formulación operacional para tareas de movimiento y fuerzas activas |
| [Modern Robotics, § 11.6: Hybrid Motion-Force Control](https://modernrobotics.northwestern.edu/nu-gm-book-resource/11-6-hybrid-motion-force-control/) | Asignación de movimiento y fuerza a direcciones de tarea compatibles y proyección del wrench con el Jacobiano traspuesto. |
| [Gazebo Harmonic: sistema ForceTorque](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1ForceTorque.html) | Sensor fuerza/par simulado en una unión, actualización y publicación de wrench |

### <a id="s11-1"></a>11.1. Regulación de fuerza durante el contacto

Un controlador de fuerza compara una consigna $F_d$ con una fuerza de contacto medida o estimada $F_m$. El error $e_F=F_d-F_m$ solo tiene sentido después de declarar el eje, el punto de aplicación, el marco y el signo. En esta práctica el efector presiona una mesa horizontal en el marco `world`: la normal saliente de la mesa es $+Z$ y la fuerza compresiva que ejerce el robot es hacia $-Z$.

#### <a id="s11-1-seleccion"></a>Seleccionar movimiento o fuerza en cada eje

Una tarea cartesiana espacial tiene seis coordenadas de movimiento, por ejemplo $[x,y,z,\phi,\theta,\psi]$, y seis componentes de wrench asociado, $[F_x,F_y,F_z,M_x,M_y,M_z]$. Puede hablarse informalmente de doce candidatos a consigna: seis de movimiento y seis de fuerza/momento. No son doce grados de libertad físicos independientes; son dos tipos de objetivo para los mismos seis ejes de tarea. En un control híbrido estricto se elige un tipo por eje: si se prescribe el movimiento en un eje, no se prescribe además una fuerza independiente en ese mismo eje; si se regula la fuerza, se deja libre la posición de ese eje para que el contacto y el controlador determinen el desplazamiento necesario.

Para representar una selección sencilla en un marco de tarea alineado con la mesa, se pueden usar matrices diagonales complementarias $S_F$ y $S_M$:

$$
S_F+S_M=I,\qquad S_FS_M=0.
$$

$S_F$ conserva los componentes asignados a fuerza y $S_M$ conserva los asignados a movimiento. En esta tarea, con el orden de coordenadas $[x,y,z,\phi,\theta,\psi]$, se elige fuerza normal en Z y movimiento en X, Y y orientación:

$$
S_F=\operatorname{diag}(0,0,1,0,0,0),\qquad
S_M=\operatorname{diag}(1,1,0,1,1,1).
$$

El wrench seleccionado es $w_F=S_Fw_d$, y, con el Jacobiano geométrico completo, su contribución a los esfuerzos articulares es $\tau_F=J(q)^Tw_F$. En esta demostración solo se activa una fuerza lineal en Z, por lo que se usa el Jacobiano lineal del punto de contacto, $J_p^T(-F_dn)$, además de la compensación de gravedad. Así quedan cinco ejes de movimiento y uno de fuerza. Las consignas de fuerza tangencial y de momento no se regulan aquí. Que no se regule la fuerza en X o Y no significa que la fuerza física medida allí sea necesariamente cero: pueden aparecer reacciones del contacto, pero no se fija una consigna de fuerza para corregirlas.

| Fase de la tarea | Ejes de movimiento | Ejes de fuerza | Qué hace el controlador |
|---|---|---|---|
| Aproximación manual, antes del contacto | El usuario mueve la herramienta desde el panel usando los ejes de movimiento que admita el brazo. | Ninguno; todavía no hay consigna de fuerza de contacto. | Sigue los incrementos de movimiento y puede usar la medida simulada para detectar el contacto. |
| Contacto en un punto | X e Y mantienen el punto; la orientación se conserva. | Z regula la fuerza normal. | Suprime la consigna de posición en Z y ajusta el esfuerzo para sostener la fuerza elegida. |
| Trayectoria sobre la mesa | X e Y siguen la línea; la orientación se conserva. | Z regula la misma fuerza normal. | Combina el seguimiento tangencial de la trayectoria con la regulación normal de fuerza. |

Antes de tocar la mesa, los canales de tarea se usan para mover la herramienta; la regulación de fuerza comienza al detectar contacto. Después se cambia la selección: Z pasa de movimiento a fuerza, mientras X/Y y la orientación siguen asignados al movimiento. Esta selección concreta supone que los ejes elegidos son compatibles con la cinemática y con el contacto; un brazo como SCARA no puede realizar cualquier consigna de orientación. En una geometría de contacto general, los ejes deben expresarse en el marco de tarea adecuado y las selecciones pueden requerir proyecciones en subespacios, no solo matrices diagonales.

#### <a id="s11-1-estatica"></a>Proyectar la fuerza mediante el Jacobiano traspuesto

El Jacobiano geométrico del punto de contacto relaciona las velocidades articulares y la velocidad lineal de ese punto. Por dualidad de potencia, un wrench compatible con ese Jacobiano se transforma a esfuerzo articular mediante su traspuesta:

$$
\tau_F=J_p(q)^T w.
$$

Para un punto desplazado $r$ desde el origen del efector, el Jacobiano lineal debe trasladarse: $J_p=J_v-[r]_\times J_\omega$. Omitir ese cambio puede aplicar una fuerza con el brazo de palanca equivocado. En esta práctica la tarea solo solicita fuerza lineal; el controlador añade la compensación de gravedad $g(q)$ y limita cada esfuerzo según el modelo articular.

La ecuación no mide la fuerza resultante. En bucle abierto, el cálculo presupone que el modelo, la gravedad, el contacto y el actuador convierten el wrench solicitado en la interacción prevista. Un sensor sirve para observar si esa predicción se cumple; para corregirla, la señal medida debe entrar en el mando.

#### <a id="s11-1-abierto"></a>Bucle abierto en el canal de fuerza

La modalidad abierta aplica una consigna normal constante y la compensación gravitatoria:

$$
\tau_{abierto}=g(q)+J_p(q)^T(-F_d n),
$$

donde $n=+Z$ es la normal saliente de la mesa. El sensor simulado mide la reacción, se transforma al marco de tarea y se usa para calcular y registrar $e_F$, pero ese error no modifica $F_d$. Así se compara el efecto de la proyección por $J^T$ con la fuerza realmente producida por el contacto.

#### <a id="s11-1-cerrado"></a>Bucle cerrado en el canal de fuerza

La modalidad cerrada corrige la magnitud normal con un PI limitado:

$$
F_c=\operatorname{sat}_{[0,F_{max}]}\left(F_d+K_p e_F+K_i\int e_F\,dt\right),
\qquad
\tau_{cerrado}=g(q)+J_p(q)^T(-F_c n).
$$

La integración incluye anti-windup para no seguir acumulando error cuando el comando llega a sus límites. Una lectura inválida o caducada retira el wrench de tarea y conserva el sostén gravitatorio. Una fuerza medida positiva en esta wiki representa compresión; la señal cruda del sensor de Gazebo expresa la fuerza en el marco de su enlace y requiere transformarse y tararse sin contacto antes de compararla con $F_d$.

#### <a id="s11-1-etapa-1"></a>Etapa 1: hacer contacto en un punto y mantener la fuerza

El usuario mueve la herramienta desde el panel hasta tocar la mesa, usando movimiento cartesiano manual y orientando el eje Z de la herramienta hacia la superficie cuando sea necesario. Al detectar contacto, se fija la selección híbrida para el punto: se mantiene X/Y y la orientación, y se activa la fuerza normal en Z. La consigna de fuerza no se aplica antes del contacto. El controlador cambia de movimiento a fuerza en ese eje y comienza a regular la reacción de la mesa con la estrategia abierta o cerrada elegida.

#### <a id="s11-1-etapa-2"></a>Etapa 2: recorrer una línea en la mesa

Tras estabilizar la fuerza en el punto, el usuario especifica un extremo $(X_2,Y_2)$ y una duración. El controlador interpola una línea recta en el plano XY, mantiene la orientación, sigue la posición tangencial con una ley PD y conserva la selección de fuerza normal en Z. El límite de velocidad de línea evita que la referencia pida un desplazamiento abrupto. La tarea combina movimiento en XY y fuerza en Z; la descripción de “abierto” o “cerrado” se refiere únicamente al canal de fuerza, porque el seguimiento tangencial sí realimenta posición en ambos modos.

El control de impedancia busca una relación dinámica entre movimiento y wrench externo; el control de fuerza busca regular una magnitud de contacto. Una respuesta complaciente no garantiza por sí sola mantener $F_d$.

#### Sensor, límites y validez de la demostración

El sensor se instala como una unión instrumentada en serie con la herramienta dentro de Gazebo; no se supone que el robot físico tenga un sensor en su efector. En la modalidad abierta solo se usa como referencia de evaluación; en la cerrada cierra el lazo de fuerza. La tasa de muestreo, el retardo, la tara, la dirección del sensor y el contacto rígido influyen en las muestras. La simulación no demuestra estabilidad ni exactitud en hardware.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Intentar regular una fuerza antes de que exista contacto | Diseña una fase de aproximación y una lógica de detección. |
| Confundir fuerza de consigna, medida y estimada | Nombra cada señal y su fuente. |
| Controlar fuerza en el marco incorrecto | Alinea el eje de control con la normal/contacto y transforma datos. |
| Suponer que $J^T$ mide la fuerza | $J^T$ transforma un wrench solicitado en esfuerzos; el error requiere una medición o estimación identificada. |
| Tratar los seis movimientos y las seis componentes de fuerza como doce DoF independientes | Son dos tipos de consigna para los mismos seis ejes de tarea; en la selección híbrida, cada eje se asigna a movimiento o a fuerza. |
| Suponer que en un eje de movimiento la fuerza física es cero | En ese eje no se regula una consigna de fuerza; el entorno aún puede producir y medir una reacción. |
| Llamar abierto al controlador tangencial | En este experimento solo el eje de fuerza está en bucle abierto; XY sigue realimentando la posición. |
| Tarear el sensor mientras el efector toca la mesa | Captura el nivel sin contacto para separar peso propio y reacción de contacto. |
| Ignorar límites de esfuerzo | Satura con criterio, registra saturaciones y detén ante fuerza excesiva. |
| Afirmar que el controlador funciona sin medir su error | Registra referencia, medición, error y comportamiento temporal. |

#### 💡 Resumen

La tarea ofrece seis ejes cartesianos y selecciona, para cada eje, movimiento o fuerza: antes del contacto se mueve la herramienta; después, el ejemplo regula fuerza en Z y movimiento en X/Y con orientación mantenida. El bucle abierto usa el modelo para proyectar $w_d$ con $J^T$ y no corrige discrepancias; el cerrado calcula $e_F$ desde el sensor y corrige la fuerza normal. Una curva de fuerza sin marco, signo, selección, fase y estado del contacto no basta para valorar el controlador.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [Contacto y wrench](#s9-1) | Define fuerzas, marco y transmisión al brazo. |
| [Impedancia](#a10) | Contrasta regulación de fuerza con diseño de respuesta dinámica. |
| [Dinámica](Dinamica-y-control#a6) | Relaciona el wrench externo con los pares necesarios. |
| [Compensación por gravedad](Dinamica-y-control#a7) | Se añade a $J_p^Tw$ para sostener el peso del robot y de la herramienta. |
| [Seguimiento de trayectorias](Dinamica-y-control#a8) | Aporta el contraste del seguimiento cartesiano de posición tangencial. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Raibert y Craig, 1981](https://doi.org/10.1115/1.3139652) | Control híbrido de posición y fuerza en manipuladores. |
| [Khatib, 1987](https://doi.org/10.1109/JRA.1987.1087068) | Control de movimiento y fuerzas en espacio operacional. |
| [Modern Robotics, cap. 11](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Métodos de control de fuerza y movimiento. |
| [Gazebo Harmonic: sistema ForceTorque](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1ForceTorque.html) | Lectura fuerza/par simulada, marco de medición y actualización del sensor de unión. |

#### 🔧 Recurso práctico implementado localmente

- **Paquete ROS 2:** `repo/Ejercicios/11-Control-de-Fuerza/Gazebo`. `manipulator_force_control` lanza la mesa y el brazo seleccionado, expone una GUI Tkinter con las dos etapas y ambas estrategias, sigue posición tangencial mediante PD y aplica la componente normal con $J_p^T$ y compensación de gravedad. El bucle cerrado usa PI con saturación y anti-windup. `manipulator_gz_force_torque_bridge` lleva a ROS 2 el sensor ForceTorque simulado en una unión en serie con la herramienta. La fuerza positiva mostrada corresponde a compresión hacia abajo; se tasea la lectura sin contacto antes de aproximar.
- **Registro y plotter:** cada CSV registra fuerza deseada/medida/error, fase, contacto, referencia y posición XYZ, esfuerzos y saturación. `plot_force_log` genera fuerza, error y seguimiento XY, acepta más de un CSV para compararlos, filtra fases y permite reducir muestras. Se guardaron muestras de 20 Hz para las ejecuciones representativas en `repo/Figuras/11-Control-de-Fuerza/datos/`.
- **Validación headless en Gazebo Harmonic:** se probaron punto y línea de 5 cm en 10 s con los dos modos en SCARA RRP, UR5e y Kinova Gen3; no hubo saturaciones de esfuerzo. En modo cerrado, UR5e a $F_d=2$ N promedió 2,0004 N en el punto y 2,0003 N en la línea, con error XY medio/máximo de 2,52/3,07 mm. SCARA RRP, a 1,5 N, promedió 1,500 N en la línea (cuantización del sensor), con error XY de 2,63/2,97 mm. Kinova Gen3, a 1,5 N, promedió 1,4972 N en el punto y 1,4995 N en la línea, con error XY de 2,73/3,19 mm; su transitorio en línea llegó a 0,018–3,089 N. En modo abierto, SCARA midió 1,4866 N para 1,5 N de referencia y error XY de 2,61/2,94 mm. UR5e, a 2 N, promedió 1,9872 N en el punto y 1,9458 N en la línea; la línea tuvo desviación típica de 0,1867 N y osciló entre 0,021 y 3,892 N, con error XY medio/máximo de 2,37/3,78 mm. Gen3, a 1,5 N, en la repetición que cerró limpiamente promedió 1,4656 N en el punto y 1,4569 N en la línea; la desviación típica fue 0,1978 N, con rango de 0,024–2,938 N y error XY de 1,90/2,11 mm. Una primera ejecución abierta de Gen3 tuvo una media de línea de 1,5356 N y desviación de 0,3112 N, con excursiones similares hasta 2,995 N: la variación entre ejecuciones muestra sensibilidad al transitorio de contacto. Estas oscilaciones son una limitación visible del cálculo abierto por modelo en esta simulación; el sensor mide el error, pero no corrige el mando.
- **Gráficas de la línea:** los CSV asociados están muestreados a 20 Hz y contienen las fases de contacto y trayectoria; las cifras de validación se calcularon sobre el CSV completo de 200 Hz.

**SCARA RRP — bucle abierto y cerrado**

![Fuerza y posición durante la línea para SCARA RRP, comparando los dos modos](images/11-control-de-fuerza/scara-comparacion.png)

**UR5e — comparación de bucle abierto y cerrado**

![Fuerza, error y posición durante la línea para UR5e, comparando los dos modos](images/11-control-de-fuerza/ur5e-comparacion.png)

**Kinova Gen3 — comparación de bucle abierto y cerrado**

![Fuerza, error y posición durante la línea para Kinova Gen3, comparando los dos modos](images/11-control-de-fuerza/gen3-comparacion.png)

**Fuerza deseada y medida durante la línea**

Las siguientes figuras aíslan la fuerza normal durante los 10 s de trayectoria. Se muestra una referencia deseada y las lecturas del sensor en ambos modos; cada eje vertical se ajusta al rango de datos de su robot.

![Fuerza deseada y medida durante la trayectoria en SCARA RRP](images/11-control-de-fuerza/fuerza-trayectoria-scara_rrp.png)

![Fuerza deseada y medida durante la trayectoria en UR5e](images/11-control-de-fuerza/fuerza-trayectoria-ur5e.png)

![Fuerza deseada y medida durante la trayectoria en Kinova Gen3](images/11-control-de-fuerza/fuerza-trayectoria-kinova_gen3.png)
- **Vídeos pendientes:** grabar una demostración por brazo, con las etapas de punto y línea en ambas estrategias, mostrando la fuerza deseada/medida, error y posición. El usuario realizará las grabaciones.

## <a id="a12"></a>12. Contraste de cálculos con Pinocchio

**Pregunta que responde:** ¿coinciden los algoritmos propios con una biblioteca independiente cuando reciben exactamente el mismo modelo y estado? Pinocchio se usa como referencia de cálculo, no como controlador.

### 🧠 Mapa del apartado

```mermaid
flowchart LR
    A["12.1 Comparar magnitudes del modelo"] --> B["12.2 Comparar la misma ley de control"]
    click A "#s12-1" "Ir a comparación numérica"
    click B "#s12-2" "Ir a comparación de control"
```

### 📚 Fuentes del apartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Pinocchio: Main features](https://gepettoweb.laas.fr/doc/stack-of-tasks/pinocchio/devel/doxygen-html/md_doc_a_features_intro.html) | Algoritmos de cinemática directa, Jacobianos y dinámica |
| [Pinocchio: kinematic algorithms](https://gepettoweb.laas.fr/doc/stack-of-tasks/pinocchio/master/doxygen-html/md_doc_a-features_f-kinematic.html) | Cálculo de poses y Jacobianos en marcos especificados |

### <a id="s12-1"></a>12.1. Comparación de magnitudes cinemáticas y dinámicas

Pinocchio representa modelos articulados y ofrece algoritmos de cinemática y dinámica, incluidos cinemática directa, Jacobianos, RNEA, CRBA y ABA. El objetivo aquí es comparar valores concretos calculados por el núcleo propio y por Pinocchio, después de preparar entradas equivalentes.

La referencia práctica es Pinocchio 4.1.0. El comparador usa sus bindings de Python y carga el mismo URDF expandido que `manipulator_core`; no convierte Pinocchio en una dependencia del cálculo propio. La versión y su instalación se fijan en el workspace del apartado 12.

#### Preparar una comparación justa

Antes de medir error, ambos lados deben coincidir en:

1. Mismo modelo geométrico y los mismos parámetros inerciales.
2. Lista, orden, tipo y valores de las articulaciones.
3. Marco de referencia y punto del efector.
4. Vector de gravedad, unidades y convención de signo; el wrench externo se fija en cero en este experimento.
5. Orden de componentes del twist/wrench y tipo de Jacobiano (cuerpo o espacio).
6. Versión del software y tolerancias numéricas.

El comparador obtiene MCD y Jacobiano en el punto `tip_link` respecto a `base_link`. Pinocchio y el núcleo propio pueden expresar las componentes en marcos distintos; el programa rota la traslación y la orientación de gravedad a `base_link`, reordena las columnas por nombre de articulación y compara el Jacobiano geométrico con filas `[v_x,v_y,v_z,ω_x,ω_y,ω_z]`. La ilustración muestra cómo una comparación sin esa conversión produciría una discrepancia aunque el estado y la pose coincidieran.

![Conversión del Jacobiano de root a base_link antes de restar](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/12-Pinocchio/marcos_jacobiano.svg)

Para la dinámica, CRBA produce $M(q)$; la diferencia entre los efectos no lineales y la gravedad produce el vector $c(q,\dot q)$; gravedad y esfuerzo inverso se calculan con las mismas entradas y sin wrench externo. El amortiguamiento viscoso se lee del URDF y el mismo vector $B\dot q$ se suma a ambos esfuerzos. Pinocchio representa las articulaciones continuas con coordenadas internas que pueden ocupar más posiciones que velocidades; el comparador construye la configuración mediante integración en el espacio tangente y conserva el orden escalar del proyecto.

Se compararán transformaciones, Jacobianos, matriz de masa y términos dinámicos que ambas implementaciones calculen con semántica coincidente. Para la dinámica inversa es más directo comparar el par resultante. No se interpretará una diferencia aislada sin revisar primero los puntos anteriores.

#### Métricas y diagnóstico

Para una magnitud matricial (A), pueden registrarse error máximo absoluto y una norma relativa con denominador protegido cuando la referencia sea próxima a cero. Cada fila de resultados debe incluir robot, configuración, magnitud, marco, unidades, tolerancia y estado. Una salida que “se parece” visualmente no sustituye comparación numérica.

La coincidencia no demuestra que los parámetros representen al robot físico real: demuestra consistencia entre algoritmos bajo los mismos datos de entrada.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Comparar columnas articulares en orden diferente | Normaliza nombres y orden antes de evaluar normas. |
| Comparar Jacobiano de cuerpo con uno espacial | Convierte marcos o compara el mismo tipo. |
| Comparar gravedad opuesta | Comprueba vector de gravedad y signo de wrench. |
| Calcular error relativo dividiendo entre cero | Usa tolerancia de referencia y reporta también error absoluto. |
| Tomar Pinocchio como verdad física | Es una referencia de software; los parámetros de entrada también pueden estar equivocados. |
| Restar Jacobianos expresados en marcos distintos | Convierte ambos a la misma base y verifica el punto de aplicación y el orden de filas. |
| Suponer que `nq` y `nv` siempre coinciden | Usa los índices de configuración y velocidad de cada joint; una articulación continua puede tener representación interna distinta. |

#### 💡 Resumen

La comparación necesita entradas, convenciones y versiones controladas. Pinocchio proporciona una referencia independiente, pero el acuerdo valida consistencia del cálculo, no la calidad física del modelo.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [MCD](Robots-manipuladores#a2) | Primera magnitud que se valida entre implementaciones. |
| [Jacobianos](Cinematica-y-restricciones#a4) | Requieren igual marco, orden y representación. |
| [Modelo dinámico](Dinamica-y-control#a6) | Usa inercias, gravedad y wrenches compatibles. |
| [Trabajo Final](#trabajo-final) | Integra comparaciones reproducibles para los tres modelos. |
| [12.2. Comparación de control](#s12-2) | Usa el backend Pinocchio después de validar sus magnitudes frente al núcleo propio. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Pinocchio: Main features](https://gepettoweb.laas.fr/doc/stack-of-tasks/pinocchio/devel/doxygen-html/md_doc_a_features_intro.html) | Capacidades cinemáticas y dinámicas usadas como referencia. |
| [Pinocchio 4.1.0](https://github.com/stack-of-tasks/pinocchio/releases/tag/v4.1.0) | Versión contrastada por el recurso práctico. |
| [Pinocchio: instalación oficial](https://stack-of-tasks.github.io/pinocchio/download.html) | Distribución ROS y bindings de Python; este workspace utiliza el wheel `pin` fijado en sus requisitos. |
| [Modern Robotics, caps. 4–8](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Definición matemática de las magnitudes comparadas. |

#### 🔧 Recurso práctico

#### 🧪 Ejemplo integrado: comparar los tres URDF

El paquete [`manipulator_pinocchio_comparison`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/tree/main/Ejercicios/12-Pinocchio/Gazebo/src/manipulator_pinocchio_comparison) expande cada URDF con el flujo del MCD, calcula las magnitudes con `manipulator_core` y Pinocchio, y escribe los estados y errores en CSV. `config/comparison.yaml` fija la gravedad, rangos de muestreo, semilla y tolerancias. El primer estado por robot es neutral; los otros 19 se generan de forma determinista dentro de los límites del URDF.

Desde la raíz `repo/Ejercicios/12-Pinocchio/Gazebo`, tras instalar la dependencia, cargar ROS 2 y los workspaces del Trabajo Final y del apartado 12:

```bash
source setup_pinocchio_env.sh
ros2 run manipulator_pinocchio_comparison compare_models \
  --robot all --samples 20 --seed 20261202 \
  --output ../../../Figuras/12-Pinocchio/comparacion_modelos.csv
```

Las tolerancias se definen antes de ejecutar: $10^{-10}$ m para posición, $10^{-8}$ rad para orientación y $10^{-8}$ absolutos más $10^{-8}$ relativos para las magnitudes matriciales y dinámicas. El CSV almacena cada estado, error absoluto máximo, error relativo L2, umbrales y resultado.

La comparación de 20 estados por robot produjo 480 métricas y ninguna superó su tolerancia:

| Robot | Posición (m) | Orientación (rad) | Jacobiano | $M$ | $c$ | $g$ | $\tau$ con amortiguamiento |
|---|---:|---:|---:|---:|---:|---:|---:|
| SCARA RRP | $5.55\times10^{-17}$ | 0 | 0 | $2.22\times10^{-16}$ | $2.78\times10^{-17}$ | 0 | $1.11\times10^{-16}$ |
| UR5e | $5.55\times10^{-17}$ | $7.25\times10^{-16}$ | $2.22\times10^{-16}$ | $1.78\times10^{-15}$ | $1.42\times10^{-14}$ | $1.42\times10^{-14}$ | $1.42\times10^{-14}$ |
| Kinova Gen3 | $8.88\times10^{-16}$ | $1.09\times10^{-15}$ | $1.44\times10^{-15}$ | $1.78\times10^{-15}$ | $1.24\times10^{-14}$ | $4.26\times10^{-14}$ | $4.97\times10^{-14}$ |

Para SCARA, las unidades de las componentes dependen del joint: N·m para las revolutas y N para la prismática. El [CSV completo](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/12-Pinocchio/comparacion_modelos.csv) permite repetir el análisis por estado. Son diferencias numéricas de dos algoritmos sobre los mismos parámetros; no son errores respecto a una medición física.

### <a id="s12-2"></a>12.2. Comparación de controladores con distinto cálculo de modelo

Pinocchio no es una ley de control. Para evaluar su efecto en un controlador, se conserva la misma ley, consignas, ganancias, estados iniciales, simulación, límites y métricas, y solo se cambia el backend que calcula las magnitudes del modelo.

#### Variables de comparación

Las métricas pueden incluir error de seguimiento, sobreimpulso, esfuerzo máximo, tiempo de cálculo y violaciones de límites. El experimento debe repetir condiciones y declarar qué variables se mantienen fijas. Si una implementación usa otra frecuencia, filtro o inicialización, ya no se está aislando el efecto del backend.

Una comparación puede mostrar diferencias debidas a precisión, coste computacional, parametrización o manejo de datos. No prueba que un controlador sea superior en cualquier robot o tarea; la conclusión se limita a los modelos, configuraciones y escenario probados.

#### Controlador y protocolo ejecutado

La comparación reutiliza el controlador computed-torque articular del [apartado 8.1](Dinamica-y-control#a8), con

$$
\ddot q_{cmd}=\ddot q_d+K_p(q_d-q)+K_d(\dot q_d-\dot q),\qquad
\tau=\operatorname{RNEA}(q,\dot q,\ddot q_{cmd},g)+B\dot q.
$$

El argumento `backend:=own` selecciona `RigidBodyDynamics.inverse_dynamics`; `backend:=pinocchio` selecciona [`PinocchioRigidBodyDynamics`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/13-Trabajo_Final/Gazebo/src/manipulator_core/manipulator_core/pinocchio_dynamics.py). Ambos reciben el mismo URDF expandido, gravedad expresada en `base_link`, orden articular y término de amortiguamiento viscoso. El backend se registra en el CSV desde [`controller_node.py`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/8-Trayectorias/Gazebo/src/manipulator_joint_trajectory/manipulator_joint_trajectory/controller_node.py). Las ganancias, la saturación por límites del URDF y la trayectoria no cambian.

Se reinició Gazebo entre variantes y se envió por ROS la misma meta a cada robot: duración de 3 s, seguida de 2 s de sostén. UR5e recibió `[0.3, -1.2, 1.0, -1.2, -1.4, 0.2]` rad; SCARA RRP `[0.8, -0.7]` rad y `0.18` m; Gen3 `[1.4, -0.2, 2.8, -1.8, 0.2, -0.8, 1.4]` rad. Cada proceso usó la postura inicial configurada en `trajectory.yaml`, ganancias `Kp=25`, `Kd=10` por joint y período nominal de 5 ms. Los registros tienen diferencias pequeñas en el número de muestras debido al arranque y temporización de cada proceso.

#### Resultado de Gazebo

En estas ejecuciones, ninguno de los tres robots saturó el esfuerzo. La tabla resume el tiempo de cálculo de dinámica durante el seguimiento; los percentiles se calculan sobre una sola ejecución secuencial por backend y robot.

| Robot | Muestras own / Pinocchio | Mediana own / Pinocchio (ms) | P95 own / Pinocchio (ms) | Saturaciones own / Pinocchio |
|---|---:|---:|---:|---:|
| SCARA RRP | 596 / 599 | 0,607 / 0,269 | 1,433 / 0,745 | 0 / 0 |
| UR5e | 571 / 599 | 1,279 / 0,291 | 3,628 / 0,763 | 0 / 0 |
| Kinova Gen3 | 587 / 594 | 1,349 / 0,314 | 2,651 / 1,004 | 0 / 0 |

Para el UR5e, cuyos joints usan la misma unidad, también se resumen el seguimiento y el esfuerzo. El RMSE se calcula sobre todos los componentes articulares y muestras de la fase de seguimiento; la RMS del torque sobre las componentes aplicadas.

| Métrica UR5e | Modelo propio | Pinocchio |
|---|---:|---:|
| RMSE articular (rad) | 0,01548 | 0,01201 |
| Máximo error articular absoluto (rad) | 0,05554 | 0,04418 |
| Norma del error al final de 2 s de sostén (rad) | 0,01282 | 0,00187 |
| RMS del torque aplicado (N·m) | 14,423 | 14,330 |
| Máximo torque aplicado (N·m) | 35,524 | 35,587 |
| Mediana / P95 de tiempo de pared de RNEA (ms) | 1,279 / 3,606 | 0,291 / 0,761 |
| Mediana / P95 de tiempo de CPU de RNEA (ms) | 1,346 / 1,860 | 0,297 / 0,449 |

![UR5e: error de seguimiento, esfuerzo aplicado y tiempo de RNEA con ambos backends](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/12-Pinocchio/control/ur5e_comparacion.png)

Los datos de seguimiento y sostén se conservan en [los CSV de SCARA RRP, UR5e y Kinova Gen3](https://github.com/IvanCS-Chenfu/Manipulator-Robot/tree/main/Figuras/12-Pinocchio/control). Para generar la figura y su resumen desde dos CSV:

```bash
ros2 run manipulator_pinocchio_comparison compare_control_logs \
  ../../../Figuras/12-Pinocchio/control/ur5e_own.csv \
  ../../../Figuras/12-Pinocchio/control/ur5e_pinocchio.csv \
  --output-prefix ../../../Figuras/12-Pinocchio/control/ur5e_comparacion
```

Los tiempos medidos favorecen a Pinocchio en este equipo y en estas ejecuciones; no son una garantía de rendimiento en otra instalación. El backend del controlador y el modelo propio se compararon además en los mismos 20 estados de cada robot: la diferencia máxima absoluta de esfuerzo fue $1.11\times10^{-16}$ N·m/N para SCARA, $7.11\times10^{-15}$ N·m para UR5e y $4.62\times10^{-14}$ N·m para Gen3. Por ello, las diferencias pequeñas de seguimiento entre dos lanzamientos independientes no se atribuyen aquí a una mejora general de control: también dependen del muestreo y la evolución separada de Gazebo. Para convertir el tiempo en una conclusión de rendimiento se necesitan repeticiones alternando el orden de los backends y controlar la carga del equipo.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Comparar una ley propia con otro controlador basado en Pinocchio | Implementa exactamente la misma ley y cambia solo las funciones del modelo. |
| Ajustar ganancias de una variante y no de la otra | Congela los parámetros antes de ejecutar la comparación. |
| Elegir una única trayectoria favorable | Define tareas representativas y reporta su alcance. |
| Confundir estabilidad de la simulación con validez para hardware | Limita las conclusiones a la simulación y su modelo. |

#### 💡 Resumen

Una comparación de control justa conserva la ley y las condiciones y sustituye solo el cálculo del modelo. Los resultados describen el experimento, no una clasificación universal de bibliotecas.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [Control de trayectorias](Dinamica-y-control#a8) | Proporciona una tarea repetible para comparar variantes. |
| [Impedancia y fuerza](#a10) | Pueden compararse si las señales y condiciones de contacto están disponibles. |
| [Trabajo Final](#trabajo-final) | Reúne los backends y fija protocolo de validación. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Pinocchio: Main features](https://gepettoweb.laas.fr/doc/stack-of-tasks/pinocchio/devel/doxygen-html/md_doc_a_features_intro.html) | Funciones de cinemática y dinámica disponibles para el backend de referencia. |
| [Modern Robotics, cap. 11](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Métodos de control de movimiento y fuerza del manipulador. |

#### 🔧 Recursos prácticos y pendiente

- **Código y gráficas realizados:** selector del backend en el controlador articular del apartado 8.1; registros CSV y figura comparativa del UR5e; ejecución validada en SCARA RRP, UR5e y Kinova Gen3.
- **TODO — Vídeo:** grabar en Gazebo una de las ejecuciones, identificar el backend seleccionado y acompañar el movimiento con el error de seguimiento y el tiempo de cálculo. Se integrará en el vídeo global del Trabajo Final.

## <a id="trabajo-final"></a>13. Trabajo Final — Modelo y control genéricos a partir de URDF

> Construir un sistema didáctico que lea un modelo URDF, calcule propiedades cinemáticas y dinámicas mediante algoritmos propios y permita comprobarlas y usarlas en control.

### 📌 Ficha rápida

| Campo | Información |
|---|---|
| Requisitos | Apartados 1–12; referencias de programación, ROS 2, Gazebo y métodos matemáticos cuando hagan falta |
| Entregable | Workspace con un núcleo común de modelo, paquetes por apartado, nodos de cálculo, pruebas y comparación con Pinocchio |
| Modelos de validación | SCARA RRP, UR5e y Kinova Gen3 |
| Criterio de generalidad | Algoritmos parametrizados por modelo, sin ramas especiales basadas en el nombre de esos tres robots |

### 🧭 Antes de empezar

El proyecto no presupone que un URDF contenga todos los datos. El lector deberá validar el modelo y explicar qué cálculo se puede realizar con la información disponible. El parser no utilizará Pinocchio para construir los resultados propios; Pinocchio tendrá un rol separado como referencia de contraste.

Un archivo Xacro requiere expansión a URDF antes de que un lector de URDF estándar procese el modelo. La expansión y los comandos se explicarán o enlazarán en las wikis de ROS 2/programación, no aquí.

### Objetivo

Construir una capa común que lea la estructura articulada, normalice datos y ofrezca una representación independiente del robot. Sobre esa capa se organizarán nodos de MCD, MCI, Jacobianos, análisis de restricciones, dinámica y control. Cada apartado tendrá su propio paquete práctico, pero reutilizará el mismo lector/modelo para evitar divergencias.

### Conceptos integrados

- Estructura del manipulador, tipos de articulación y configuración.
- MCD, MCI y Jacobianos.
- Alcanzabilidad, singularidades, redundancia, límites y colisiones.
- Parámetros inerciales, ecuación dinámica y gravedad.
- Seguimiento de trayectorias y control de interacción cuando el modelo y la simulación lo permitan.
- Diagnósticos de datos faltantes, características no admitidas y discrepancias numéricas.
- Contraste del modelo propio con Pinocchio y posterior comparación de una misma ley de control.

### Contrato de datos por cálculo

| Cálculo | Datos mínimos que debe validar | Si falta información |
|---|---|---|
| Estructura y MCD | Árbol padre-hijo, tipo de articulación, origen, eje y cadena hasta el efector | Informar enlace/articulación y campo ausente o tipo no admitido |
| MCI | MCD, Jacobiano o solver definido, objetivo, límites si se exige solución admisible | Informar no convergencia, objetivo no alcanzado o límites desconocidos |
| Jacobiano | Tipos de articulación, ejes, orígenes, configuración y marco de salida | Indicar configuración/marco/campo que impide construir la columna |
| Dinámica | Masas, centros de masa, tensores de inercia, cadena y gravedad; velocidades/aceleraciones según algoritmo | No fabricar inercias; señalar enlaces y datos ausentes y permitir cálculos cinemáticos independientes |
| Colisión | Geometrías de colisión y pares de cuerpos a comprobar | Informar enlaces sin geometría o configuración de colisión incompleta |
| Control | Estado/medición, referencia, tipo de comando admitido, límites y periodo de ejecución | No iniciar o detener de forma diagnóstica si falta una señal o interfaz necesaria |

El alcance general se limitará a URDF válido con características compatibles con el lector y los algoritmos. El sistema debe reportar tipos de articulación, extensiones o semánticas que todavía no soporte; no afirmará que maneja todo URDF mientras no se haya validado esa compatibilidad.

### Desarrollo previsto

1. Leer y validar el URDF, construir el árbol y documentar articulaciones/efector.
2. Calcular MCD y comparar con posturas de referencia.
3. Resolver MCI con un método numérico genérico, indicando tolerancias, límites y estado.
4. Calcular y validar Jacobianos y magnitudes de singularidad.
5. Calcular términos dinámicos y gravedad solo cuando los parámetros estén disponibles y pasen las comprobaciones definidas.
6. Ejecutar referencias y controladores bajo condiciones controladas.
7. Repetir el mismo flujo para SCARA RRP, UR5e y Gen3.
8. Comparar magnitudes con Pinocchio; después, ejecutar la misma ley de control con ambos backends y conservar las mismas condiciones.

### Validación y resultados esperados

Cada comparación debe guardar modelo/versión, configuración, unidades, marcos, datos de gravedad, tolerancia, resultado y estado del algoritmo. Las pruebas comprobarán casos simples, propiedades numéricas y resultados frente a la referencia independiente. Para control se fijarán consignas, ganancias, simulación, límites y métricas antes de comparar.

El éxito no significa que cualquier URDF imaginable o cualquier simulador esté validado. Significa que la compatibilidad implementada está delimitada, los tres modelos previstos pasan las pruebas acordadas, los fallos de información se diagnostican y las diferencias restantes se explican.

### Flujo implementado: del URDF a los marcos en RViz2

El primer bloque práctico del Trabajo Final calcula el MCD de un URDF y muestra sus marcos articulares mientras se mueve el modelo en Gazebo. El programa propio calcula esos marcos a partir de la geometría del URDF y de las posiciones articulares observadas; no toma las transformaciones TF del modelo.

#### 1. Seleccionar y preparar el URDF

En `config/mcd.yaml` se elige `scara_rrp`, `ur5e` o `kinova_gen3`, junto con el `base_link` y el `tip_link` que delimitan la cadena. El SCARA ya está descrito en URDF; los modelos UR5e y Gen3 se expanden desde Xacro. Las referencias `package://` se resuelven para que Gazebo encuentre las mallas y convierta el modelo a SDF. La expansión prepara el modelo de simulación; el nodo MCD recibe la descripción URDF y trabaja sobre sus datos cinemáticos.

#### 2. Extraer los datos cinemáticos necesarios

El lector recorre los `<link>` y `<joint>` de la descripción. De cada joint toma el nombre, el tipo, los links padre e hijo, el origen (`xyz` y `rpy`) y el eje de movimiento (`axis`). También lee los límites articulares si están declarados. El origen coloca el marco del joint respecto a su link padre; el eje de URDF se expresa en el marco del joint. El lector compone esas transformaciones para expresar los orígenes y ejes en la base seleccionada.

Para el MCD se necesitan la topología, el tipo de articulación, sus orígenes y ejes. Las mallas visuales, las geometrías de colisión y las inercias no determinan esta cadena cinemática. Los límites se conservan en la representación del joint, pero esta demostración no limita el arrastre en Gazebo ni recorta las posiciones recibidas. Se admiten joints `fixed`, `revolute`, `continuous` y `prismatic`; los tipos no compatibles se informan como error.

#### 3. Seleccionar y validar la cadena

Partiendo del `tip_link`, el lector sigue la relación padre-hijo hacia atrás hasta el `base_link`, invierte la secuencia y obtiene el tramo serial que se va a calcular. Comprueba que ambos links existan, que cada link hijo tenga un único joint padre y que no haya ciclos ni huecos en el recorrido. Los joints fijos contribuyen a la transformación geométrica, pero no son variables articulares.

#### 4. Construir el grafo articular

Cada joint móvil se convierte en un vértice con su nombre, tipo, posición y eje expresados en la base. Hay una arista dirigida entre cada par de joints móviles consecutivos. Para formarla, el algoritmo calcula la normal común entre sus ejes y obtiene los parámetros geométricos de la asignación DH: separación entre ejes `a`, desplazamiento sobre el eje anterior `d`, torsión entre ejes `alpha` y desfase angular `theta0`. También guarda las transformaciones fijas entre la base, el primer marco DH y el efector.

La cadena queda como un grafo dirigido con los joints móviles como vértices y las relaciones DH consecutivas como aristas. Así se separa la lectura genérica de la estructura URDF de la elección posterior de DH1 o DH2.

#### 5. Crear las matrices DH y calcular el MCD

El parámetro `dh_convention` selecciona qué matriz se asigna a cada fila. Para DH1 se usa la convención clásica:

$$
A_i^{DH1}=R_z(\theta_i)T_z(d_i)T_x(a_i)R_x(\alpha_i).
$$

Para DH2 se usa la convención modificada de Craig:

$$
A_i^{DH2}=R_x(\alpha_{i-1})T_x(a_{i-1})R_z(\theta_i)T_z(d_i).
$$

En un joint revoluto, su posición `q_i` se suma a `theta0`; en uno prismático, se suma a `d`. La fila final y los desplazamientos fijos de base y efector se conservan por separado cuando hace falta. El MCD multiplica las matrices en el orden de la cadena y guarda tanto los marcos intermedios como la pose resultante del efector. Se puede cambiar entre `dh1` y `dh2` al ejecutar el nodo; los marcos intermedios cambian con la asignación, aunque ambas convenciones representan la misma pose física final.

#### 6. Obtener las posiciones mientras se mueve el robot

Gazebo carga el modelo articulado en `empty` con la mesa. El plugin `MouseDrag` permite aplicar fuerzas o torques a un link con el ratón; al moverse el brazo, cambian las posiciones de sus joints. No se usa `ros2_control` para ordenar el movimiento.

El sistema nativo `JointStatePublisher` de Gazebo publica el estado de los joints en Gazebo Transport. El nodo `gazebo_joint_state_bridge` convierte sus nombres y posiciones a `sensor_msgs/JointState` y los publica en `/joint_states`. El nodo MCD empareja cada posición por el nombre del joint y espera si falta alguno de los joints de la cadena seleccionada.

#### 7. Publicar y visualizar los marcos calculados

Con las posiciones actuales, el nodo evalúa de nuevo el producto de matrices DH y publica los ejes `x`, `y` y `z` de cada marco como un `MarkerArray` en `/mcd/frames`. RViz2 muestra esos marcadores con el marco fijo `mcd_world`. Un transformado identidad entre `world` y `mcd_world` sirve únicamente como marco de referencia de visualización; no aporta la pose de los joints. Por tanto, los marcos móviles que se ven en RViz2 son el resultado del MCD aplicado al URDF y a `/joint_states`.

#### 8. Calcular el Jacobiano geométrico en línea

El launch expande la descripción seleccionada y entrega el mismo URDF, `base_link` y `tip_link` a los nodos MCD y Jacobiano. Ambos leen `/joint_states`, pero realizan cálculos independientes: el MCD evalúa la cadena DH para publicar los marcos; el nodo `manipulator_jacobian` aplica el método geométrico directamente a la cadena URDF. No lee la matriz del MCD ni calcula o deriva una matriz simbólica durante la ejecución.

Al iniciar, `manipulator_jacobian` construye una vez el grafo de la cadena seleccionada. Cada vez que llega un estado, empareja posiciones por nombre de joint y espera si falta alguna articulación móvil. Con el estado completo recorre la cadena desde `base_link`, aplica en orden los orígenes fijos y los movimientos articulares, y obtiene para cada joint móvil su origen y su eje expresados en la base. Al terminar el recorrido obtiene la posición actual del origen de `tip_link`. Los joints fijos contribuyen a las transformaciones, pero no producen columnas.

Para cada articulación revoluta, la columna combina la velocidad lineal del efector y la velocidad angular producidas por una velocidad articular unitaria:

$$
J_i=\begin{bmatrix}z_i\times(p_E-o_i)\\z_i\end{bmatrix}.
$$

Para una prismática, la columna es $J_i=[z_i^T,0,0,0]^T$. La posición $p_E$, el origen $o_i$ y el eje $z_i$ se expresan en el marco de `base_link` y corresponden al estado articular actual. La matriz tiene seis filas en el orden $[v_x,v_y,v_z,\omega_x,\omega_y,\omega_z]$ y una columna por joint móvil en el orden de la cadena. El punto de referencia es el origen del `tip_link` seleccionado, incluidos los joints fijos que llegan hasta él.

Este recorrido calcula las transformaciones numéricamente en la configuración recibida y aplica la regla geométrica, que da la derivada instantánea de la pose respecto a las coordenadas articulares. Así, la matriz publicada es numérica y se actualiza con los estados del robot. La expresión geométrica no depende de que el MCD use DH1 o DH2; ambos resultados representan el mismo Jacobiano cuando coinciden marco, efector, punto de referencia y orden articular.

Gazebo publica el estado del modelo en Gazebo Transport. El puente `manipulator_gz_joint_state_bridge` lo convierte a `sensor_msgs/JointState` y lo publica en `/joint_states`; este único flujo alimenta por separado el MCD y el Jacobiano. El launch inicia esos nodos junto con Gazebo. Cada matriz se publica como `std_msgs/Float64MultiArray` en `/manipulator/jacobian`. El mensaje identifica las dimensiones $6\times n$, las componentes del twist, el marco base y los nombres de las articulaciones que corresponden a sus columnas. Se puede inspeccionar mientras se mueve el brazo:

```bash
ros2 topic echo /manipulator/jacobian
```

La función geométrica se contrastó con diferencias centradas de la cinemática directa calculada directamente desde el mismo URDF, usando $h=10^{-6}$ en las unidades propias de cada joint. La comparación usa posición y rotación relativa, y calcula el error absoluto máximo de la matriz:

Además de esa comparación numérica, se verificó el launch en modo servidor sin interfaz gráfica para los tres modelos. En cada caso el puente recibió estados del topic del modelo y el nodo publicó una matriz con una columna por articulación móvil:

| Robot | Configuración articular usada | Tamaño de $J$ | Error absoluto máximo |
|---|---|---:|---:|
| SCARA RRP | $[0.2,-0.4,0.06]^T$ (rad, rad, m) | $6\times3$ | $2.61\times10^{-11}$ |
| UR5e | $[0.25,-1.15,1.00,-0.45,0.85,-0.20]^T$ rad | $6\times6$ | $1.17\times10^{-10}$ |
| Kinova Gen3 | $[0.20,-0.50,0.60,0.70,-0.40,0.50,0.30]^T$ rad | $6\times7$ | $1.04\times10^{-10}$ |

El SCARA valida además la columna prismática; UR5e y Gen3 ejercitan cadenas completamente revolutas. Para contrastar con las matrices simbólicas del apartado [4.1](Cinematica-y-restricciones#s4-1), se deben igualar base, efector, orden articular y punto de referencia. En particular, la tabla DH1 del UR5e usa un marco base rotado $\pi$ alrededor de $z$ respecto al `base_link` del URDF; sus componentes deben rotarse antes de comparar.

#### Comprobación con Gazebo en ejecución

Además de la validación anterior, se lanzó Gazebo por separado para cada brazo, en modo headless. Se comparó el Jacobiano publicado en `/manipulator/jacobian` con una referencia independiente: diferencias centradas de la cinemática directa calculada desde el URDF, evaluadas en los estados recibidos por `/joint_states`.

El error informado es la mayor diferencia absoluta entre dos entradas correspondientes de ambas matrices, $\max_{i,j}|J_{i,j}-J_{FD,i,j}|$. No es un error de posición del robot ni un porcentaje: mide la discrepancia numérica entre el Jacobiano geométrico publicado y la aproximación por diferencias finitas. Esta última introduce pequeñas diferencias de redondeo y aproximación. Se usó $10^{-3}$ como umbral numérico de aceptación; los tres resultados quedan por debajo.

| Robot | Estado articular observado | Tamaño de $J$ | Error absoluto máximo | Resultado |
|---|---|---:|---:|---|
| SCARA RRP | $[0,0,0.245]^T$ (rad, rad, m) | $6\times3$ | $1.0\times10^{-12}$ | Correcto |
| UR5e | Configuración inicial, próxima a $[0,0,0,0,0,0]^T$ rad | $6\times6$ | $6.851\times10^{-5}$ | Correcto |
| Kinova Gen3 | Configuración inicial, próxima a $[0,0,0,0,0,0,0]^T$ rad | $6\times7$ | $1.442\times10^{-4}$ | Correcto |

En los tres brazos se recibió el estado del modelo y se publicó una matriz con la dimensión esperada. La prueba confirma la coincidencia numérica en esas configuraciones iniciales; por sí sola no sustituye una batería de pruebas sobre todo el espacio articular.

El número de columnas se obtiene de los joints móviles de la cadena, no del nombre del robot. Por eso los modelos seleccionados producen matrices de $6\times3$ para SCARA RRP, $6\times6$ para UR5e y $6\times7$ para Kinova Gen3.

#### 9. Resolver la MCI iterativa desde el URDF

El Trabajo Final reutiliza el método DLS iterativo explicado en [3.2](Cinematica-y-restricciones#s3-2), pero construye la cinemática y el Jacobiano directamente desde la cadena URDF seleccionada. No usa una tabla DH particular de SCARA, UR5e o Gen3 ni carga una matriz MCI ya calculada. La pose objetivo se configura como $[x,y,z,\mathrm{roll},\mathrm{pitch},\mathrm{yaw}]$ respecto a `base_link`; sus unidades son metros y radianes. La semilla de la iteración es la postura actual recibida desde `/joint_states`.

Para cada iteración, el MCD directo del URDF produce $T(q)$ y el nodo forma el error de pose en el marco base:

$$
e(q)=\begin{bmatrix}p_d-p(q)\\ \mathrm{Log}\left(R_dR(q)^T\right)^\vee\end{bmatrix},\qquad
W=\mathrm{diag}(1,1,1,s_R,s_R,s_R).
$$

La primera parte está en metros y la segunda es el vector eje-ángulo de la rotación relativa, en radianes. Como ambos bloques tienen unidades distintas, $s_R$ —`orientation_scale` en metros por radián— determina su peso relativo. Se usa el Jacobiano geométrico $J(q)$ calculado desde URDF, se resuelve el sistema amortiguado y se actualiza la postura:

$$
\Delta q=J_W^T\left(J_WJ_W^T+\lambda^2I\right)^{-1}e_W,\qquad
J_W=WJ(q),\quad e_W=We(q),\quad q_{k+1}=q_k+\Delta q.
$$

La amortiguación $\lambda$ reduce pasos inestables cerca de singularidades. El nodo limita la magnitud de cada paso, prueba pasos progresivamente menores cuando el error no mejora y recorta las candidatas a los límites de posición declarados en el URDF. Guarda la postura con menor error ponderado encontrada; así, si no converge, no descarta la mejor aproximación alcanzada.

La alcanzabilidad se decide con dos criterios separados: error de posición bajo su tolerancia y error angular bajo la suya. Si ambos se cumplen, informa `ALCANZADA`; de lo contrario, envía a Gazebo la mejor configuración y reporta `NO ALCANZADA` junto a los errores residuales. En SCARA se mantienen los seis componentes del objetivo: como su estructura no proporciona orientación arbitraria, roll y pitch incompatibles permanecen como error y pueden hacer que la pose completa se declare inalcanzable. El residuo no demuestra por sí solo una imposibilidad geométrica: también puede deberse a límites, singularidades o a un mínimo local. La pose final se vuelve a calcular con el estado articular publicado por Gazebo para comprobar lo que realmente se aplicó.

El nodo y sus parámetros son generales: el número y tipo de juntas se obtienen de la cadena entre `base_link` y el `tip_link` configurado. El Gen3 redundante parte de la postura actual, que ayuda a seleccionar una solución cercana; en esta versión no se añade un objetivo secundario en el espacio nulo.

#### Ejecución del MCI desde URDF

En [`ik.yaml`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/13-Trabajo_Final/Gazebo/src/manipulator_ik/config/ik.yaml) se elige el robot, el `tip_link`, la pose y las tolerancias. El lanzamiento [`ik.launch.py`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/13-Trabajo_Final/Gazebo/src/manipulator_ik/launch/ik.launch.py) inicia Gazebo, el puente de estados, los nodos de MCD y Jacobiano y el nodo de MCI. El plugin aplica el resultado mediante un salto articular instantáneo; el seguimiento temporal de una trayectoria queda para control.

Los componentes centrales son [`inverse_kinematics.py`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/13-Trabajo_Final/Gazebo/src/manipulator_core/manipulator_core/inverse_kinematics.py), que calcula la solución DLS, y [`ik_node.py`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/13-Trabajo_Final/Gazebo/src/manipulator_ik/manipulator_ik/ik_node.py), que toma el objetivo y la semilla de ROS, envía la solución a Gazebo e informa el error de la pose medida.

Si vence el plazo de verificación, pero ya se recibió la configuración completa de los joints, el nodo calcula el residuo usando el último `/joint_states` disponible y lo comunica como `NO ALCANZADA`. Si ni siquiera se recibió la cadena articular completa, informa el timeout de recepción; no inventa una pose medida.

#### Resultados de comprobación en Gazebo

Se realizaron dos pruebas por robot: una pose completa dentro de su espacio de trabajo y otra que el modelo no pudo alcanzar. En todos los casos se partió de la configuración inicial publicada por Gazebo, se resolvió la MCI desde el URDF y se aplicó de una vez la solución —o la mejor aproximación— mediante el plugin. Después se leyó de nuevo `/joint_states` y se evaluó la pose con la FK del mismo URDF.

La posición objetivo se expresa en metros y el RPY en radianes, ambos en `base_link`. Una solución solo se marca `ALCANZADA` si cumple simultáneamente $10^{-4}\,\mathrm{m}$ de tolerancia de posición y $10^{-3}\,\mathrm{rad}$ de orientación. En los casos fallidos se deja la configuración de menor error ponderado que encontró DLS. El residuo medido es el error entre el objetivo y la pose reconstruida desde el estado articular recibido de Gazebo.

##### SCARA RRP

**Caso alcanzable.** Objetivo $[x,y,z,\mathrm{roll},\mathrm{pitch},\mathrm{yaw}] = [0.451351,\,0.091493,\,-0.120000,\,0,\,0,\,-0.200000]$. El solver obtuvo aproximadamente $q=[0.599996,\,-0.799996,\,0.1199999]$ rad, rad y m. Gazebo confirmó `ALCANZADA` con error medido $9.748\times10^{-6}\,\mathrm{m}$ y $2.662\times10^{-7}\,\mathrm{rad}$.

![SCARA RRP: objetivo alcanzable resuelto y verificado en Gazebo](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/13-Trabajo_Final/MCI/scara-alcanzable.png)

**Caso inalcanzable.** Para que la dirección de la mejor aproximación se aprecie en la imagen, se pidió el punto $[x,y,z]=[10,\,10,\,-5]\,\mathrm{m}$, fuera del espacio de trabajo del SCARA. La orientación deseada se alineó con la dirección horizontal del punto: RPY $[0,\,0,\,\pi/4]$ rad. El solver conservó aproximadamente $q=[0.785397,\,0.000001,\,0.245]$: la primera junta apunta a $45^\circ$, la segunda queda casi extendida y la prismática alcanza su límite superior de $0.245\,\mathrm{m}$. La captura muestra ahora el giro de la cadena. Gazebo confirmó `NO ALCANZADA`, con residuo de posición $14.4471\,\mathrm{m}$ y orientación $5.16191\times10^{-8}\,\mathrm{rad}$. La pose se puede repetir con [`scara_inalcanzable.yaml`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/13-Trabajo_Final/Gazebo/src/manipulator_ik/config/scara_inalcanzable.yaml).

![SCARA RRP: mejor aproximación ante un objetivo inalcanzable](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/13-Trabajo_Final/MCI/scara-inalcanzable.png)

El nodo informó exactamente:

```text
NO ALCANZADA en Gazebo: no se llegó dentro de las tolerancias. Error residual medido=14.4471 m, 5.16191e-08 rad. El residuo puede deberse a límites, geometría, singularidad o convergencia local; el cálculo no prueba por sí solo cuál es la causa.
```

##### UR5e

**Caso alcanzable.** Objetivo $[0.615346,\,0.373323,\,0.578643,\,1.055402,\,0.658338,\,2.467309]$. La solución fue aproximadamente $q=[0.2499995,\,-1.1000043,\,0.9000104,\,-0.4500137,\,0.7000003,\,-0.1999936]$ rad. Gazebo confirmó `ALCANZADA` con error medido $1.249\times10^{-5}\,\mathrm{m}$ y $1.290\times10^{-5}\,\mathrm{rad}$.

![UR5e: objetivo alcanzable resuelto y verificado en Gazebo](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/13-Trabajo_Final/MCI/ur5e-alcanzable.png)

**Caso inalcanzable.** Objetivo $[0,\,1.50,\,0.60,\,0,\,0,\,1.570796]$. La mejor aproximación obtenida fue $q=[1.400593,\,-0.258838,\,0.007966,\,-1.030320,\,1.630693,\,-1.215818]$ rad. Gazebo midió un residuo de $0.600671\,\mathrm{m}$ y $0.343692\,\mathrm{rad}$.

![UR5e: mejor aproximación ante un objetivo inalcanzable](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/13-Trabajo_Final/MCI/ur5e-inalcanzable.png)

El nodo informó exactamente:

```text
NO ALCANZADA en Gazebo: no se llegó dentro de las tolerancias. Error residual medido=0.600671 m, 0.343692 rad. El residuo puede deberse a límites, geometría, singularidad o convergencia local; el cálculo no prueba por sí solo cuál es la causa.
```

##### Kinova Gen3

**Caso alcanzable.** Objetivo $[-0.120092,\,-0.176196,\,1.066756,\,0.222814,\,0.697866,\,-0.426098]$. La solución fue aproximadamente $q=[0.018826,\,-0.559172,\,0.403284,\,0.696014,\,0.204758,\,0.497652,\,0.000226]$ rad. Gazebo confirmó `ALCANZADA` con error medido $1.327\times10^{-5}\,\mathrm{m}$ y $7.461\times10^{-6}\,\mathrm{rad}$.

![Kinova Gen3: objetivo alcanzable resuelto y verificado en Gazebo](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/13-Trabajo_Final/MCI/kinova-gen3-alcanzable.png)

**Caso inalcanzable.** Objetivo $[0,\,1.50,\,1.20,\,0,\,0,\,1.570796]$. La mejor aproximación fue $q=[1.577484,\,-0.963171,\,-1.094960,\,-0.062860,\,-2.164877,\,-0.387342,\,0.179118]$ rad. El residuo medido en Gazebo fue $0.878629\,\mathrm{m}$ y $0.609746\,\mathrm{rad}$.

![Kinova Gen3: mejor aproximación ante un objetivo inalcanzable](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/13-Trabajo_Final/MCI/kinova-gen3-inalcanzable.png)

El nodo informó exactamente:

```text
NO ALCANZADA en Gazebo: no se llegó dentro de las tolerancias. Error residual medido=0.878629 m, 0.609746 rad. El residuo puede deberse a límites, geometría, singularidad o convergencia local; el cálculo no prueba por sí solo cuál es la causa.
```

Los casos inalcanzables muestran la respuesta del solver ante estos objetivos concretos y las restricciones de cada URDF. Un residuo distinto de cero no demuestra por sí solo la causa física ni constituye una prueba general de la frontera del espacio de trabajo. Las seis imágenes son capturas estáticas del resultado final, no vídeos ni una trayectoria temporal.

#### <a id="tf-dinamica"></a>Cálculo dinámico a partir del URDF

El paquete `manipulator_dynamics` añade al núcleo común una evaluación propia de la dinámica rígida. No emplea Pinocchio, no inicia Gazebo, no se suscribe a `/joint_states` y no envía consignas. El cliente le proporciona un estado articular para calcular sus magnitudes; por tanto, se puede evaluar una postura medida o una configuración hipotética sin mover el brazo.

Al iniciar el nodo, el launch selecciona el robot y los links base/efector, expande el URDF o Xacro y construye una vez el modelo dinámico. De cada link toma masa, origen del centro de masa y tensor de inercia; de cada joint, tipo, eje, transformación de origen y coeficiente `dynamics/damping`. Convierte la inercia de cada cuerpo a su representación espacial y conserva los cuerpos conectados mediante joints fijos, como la herramienta. La cadena y sus parámetros quedan preparados para las solicitudes posteriores. Si encuentra un joint móvil fuera de la cadena seleccionada, aborta con un diagnóstico en vez de calcular silenciosamente un modelo incompleto. El damping ausente se interpreta como cero; los coeficientes negativos o no finitos se rechazan.

Para cada solicitud, el servicio `ComputeDynamics` recibe `joint_names`, `position`, `velocity`, `acceleration` y la gravedad (o indica que se use `gravity_base` del YAML). Empareja las entradas por nombre y las reordena según la cadena del URDF. Con el algoritmo de inercia compuesta CRBA obtiene $M(q)$. Mediante RNEA obtiene el par completo, el sesgo gravitatorio y los términos dependientes de velocidad:

$$
g(q)=\mathrm{RNEA}(q,0,0,\mathbf g),\qquad
c(q,\dot q)=\mathrm{RNEA}(q,\dot q,0,\mathbf g)-g(q),
$$

$$
B=\operatorname{diag}(b_1,\ldots,b_n),\qquad
\tau_d=B\dot q,
$$

$$
\tau=\mathrm{RNEA}(q,\dot q,\ddot q,\mathbf g)+\tau_d
=M(q)\ddot q+c(q,\dot q)+g(q)+B\dot q.
$$

El servicio devuelve los nombres articulares, los grados de libertad, $M$ aplanada por filas y los vectores $c$, $g$, $\tau_d$ y $\tau$. También devuelve $B$ aplanada por filas para conservar la estructura $n\times n$. El vector de amortiguamiento y el par total usan N·m para joints rotativos y N para prismáticos; cada elemento de $B$ tiene las unidades correspondientes por velocidad articular. En la simulación del proyecto, los URDF fijan coeficientes demostrativos explícitos: $0.5\,\mathrm{N\,m\,s/rad}$ por joint rotativo y $5\,\mathrm{N\,s/m}$ en el eje prismático SCARA. Son valores elegidos para observar disipación y no parámetros identificados de los fabricantes. Así, el apartado 7 usa $g(q)$ para compensar gravedad mientras Gazebo aplica pasivamente el mismo amortiguamiento articular. La gravedad del YAML se expresa en `base_link`; las posiciones y sus derivadas usan radianes para joints rotativos y metros para prismáticos.

En el workspace, cambia `robot` en [`dynamics.yaml`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/13-Trabajo_Final/Gazebo/src/manipulator_dynamics/config/dynamics.yaml), compila y ejecuta:

```bash
colcon build
source install/setup.bash
ros2 launch manipulator_dynamics dynamics.launch.py
```

Ejemplo de solicitud para UR5e en movimiento, para observar un vector de amortiguamiento no nulo, usando la gravedad configurada:

```bash
ros2 service call /manipulator/compute_dynamics manipulator_dynamics_interfaces/srv/ComputeDynamics \
  "{joint_names: [shoulder_pan_joint, shoulder_lift_joint, elbow_joint, wrist_1_joint, wrist_2_joint, wrist_3_joint], position: [0.0, -1.57, 1.57, -1.57, -1.57, 0.0], velocity: [0.2, -0.1, 0.0, 0.0, 0.0, 0.0], acceleration: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0], use_configured_gravity: true, gravity: [0.0, 0.0, 0.0]}"
```

Los componentes implementados se encuentran en [`dynamics.py`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/13-Trabajo_Final/Gazebo/src/manipulator_core/manipulator_core/dynamics.py), [`dynamics_node.py`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/13-Trabajo_Final/Gazebo/src/manipulator_dynamics/manipulator_dynamics/dynamics_node.py) y [`ComputeDynamics.srv`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/13-Trabajo_Final/Gazebo/src/manipulator_dynamics_interfaces/srv/ComputeDynamics.srv). La validación rígida previa llamó al servicio ROS 2 en tres configuraciones por robot. Para cada estado verificó las dimensiones y finitud de las salidas, la simetría y positividad de $M$, sus columnas mediante RNEA con aceleración unitaria y la identidad $\tau=M\ddot q+c+g$; también cambió el orden de los joints enviados para comprobar la asociación por nombre. Los residuos de la tabla corresponden a esa versión anterior del modelo, antes de añadir amortiguamiento.

| Robot | Estados probados en la validación rígida previa | $\lambda_{\min}(M)$ mínima observada | Error máximo CRBA/RNEA | Error máximo $\tau-(M\ddot q+c+g)$ en el modelo rígido previo |
|---|---:|---:|---:|---:|
| SCARA RRP | 10 | $1.77\times10^{-2}$ | $1.11\times10^{-16}$ | $8.89\times10^{-16}$ |
| UR5e | 10 | $3.44\times10^{-4}$ | $1.60\times10^{-14}$ | $7.11\times10^{-15}$ |
| Kinova Gen3 | 10 | $2.42\times10^{-4}$ | $7.78\times10^{-15}$ | $7.11\times10^{-15}$ |

La simetría numérica máxima fue cero en las 30 matrices; se hicieron 160 solicitudes adicionales de RNEA con aceleración unitaria para comparar las matrices CRBA. En cada robot se usaron tres configuraciones fijadas y siete configuraciones generadas dentro de los límites de joints. Los errores observados son residuos de redondeo de coma flotante. Las pruebas cubren estados representativos y no constituyen una enumeración de todo el espacio continuo de configuraciones; el servicio recalcula las matrices y vectores para cada nueva solicitud.

Para el cambio de amortiguamiento, se inspeccionó la extracción de los coeficientes de los URDF de SCARA RRP, UR5e y Kinova Gen3 y se comprobó que la conversión a SDF conserva esos valores. Las comprobaciones del modelo confirmaron $B\dot q$ y $\tau=M\ddot q+c+g+B\dot q$ para los tres robots. Además, el servicio ROS 2 actualizado se probó en UR5e: devolvió $B=0.5I$ y, para $\dot q=[0.2,-0.1,0,0,0,0]^T$, $\tau_d=[0.1,-0.05,0,0,0,0]^T$. En una prueba gráfica limpia, el usuario observó que el UR5e sostiene bien la mayoría de las posturas, aunque con desviaciones; es una validación cualitativa y no una certificación de la exactitud dinámica completa. Durante el diagnóstico se encontraron dos lanzamientos simultáneos de la demo, cuyos puentes publicaban estados articulares con los mismos nombres. Se cerró la instancia duplicada y se confirmó un único publicador y compensador antes de repetir la prueba. Para evitar mezclar estados, se ejecuta una sola instancia de esta demo a la vez.

#### <a id="tf-compensacion-gravedad"></a>Compensación por gravedad en Gazebo

Este bloque del Trabajo Final conecta el modelo dinámico construido desde URDF con una actuación observable en Gazebo. Reutiliza el cálculo teórico de $g(q)$ del [apartado 7](Dinamica-y-control#a7) y muestra cómo se calcula con el estado del simulador y se aplica a los joints.

##### Flujo de datos y esfuerzos

El launch expande el URDF o Xacro elegido en `gravity.yaml` y utiliza esa descripción tanto para construir el modelo dinámico como para crear el modelo de Gazebo. El flujo de ejecución es:

1. Gazebo publica el estado articular; el puente lo convierte a `/joint_states`.
2. `manipulator_gravity` asocia posición y velocidad con los nombres de joint de la cadena y calcula el vector gravitatorio para la configuración observada.
3. El nodo publica los esfuerzos en el orden configurado; `manipulator_gz_gravity` los convierte a Gazebo Transport.
4. El plugin localiza cada joint por nombre y aplica su esfuerzo durante la actualización de la simulación.

En la compensación, el nodo evalúa

$$
\tau_{cmd}(q)=g(q)=\mathrm{RNEA}(q,0,0,\mathbf g).
$$

El comando solo compensa el peso propio del brazo. El amortiguamiento $B\dot q$ procede de los coeficientes `dynamics/damping` del mismo URDF y Gazebo lo aplica pasivamente mientras el joint se mueve; el nodo de compensación no lo suma otra vez al comando. En reposo, $\dot q=0$ y ese término se anula. Los coeficientes configurados son didácticos: $0.5\,\mathrm{N\,m\,s/rad}$ por joint rotativo y $5\,\mathrm{N\,s/m}$ para el joint prismático del SCARA. La especificación de SDFormat define `damping` como amortiguamiento viscoso dependiente de la velocidad y establece cero como valor por defecto ([especificación de joints](https://sdformat.org/spec/1.7/joint/)).

La cadena de `gravity.yaml` fija el orden de los joints, sus posiciones iniciales y `gazebo_effort_signs`. Este último parámetro adapta la convención de signo de la interfaz de Gazebo; no modifica el vector $g(q)$ que calcula el modelo. En SCARA el signo del joint prismático se invierte. El plugin precarga el esfuerzo de la postura inicial antes del primer paso de física y deja de mantenerlo si vence el tiempo de recepción de un comando reciente.

##### Ejecución y prueba

En `src/manipulator_gravity/config/gravity.yaml`, selecciona `scara_rrp`, `ur5e` o `kinova_gen3`. Después de compilar el workspace y cargar su entorno de ROS 2/Gazebo, inicia una sola instancia:

```bash
ros2 launch manipulator_gravity gravity.launch.py
```

La prueba acordada usa el UR5e de seis articulaciones:

1. Con `enabled: true`, espera a que el brazo se estabilice en la postura inicial.
2. En Gazebo, usa `Ctrl` + clic derecho sobre un link y arrástralo suavemente. `MouseDrag` ejerce una fuerza sobre el link; la herramienta está descrita en la [documentación de Gazebo Sim](https://gazebosim.org/api/sim/8/mouse_drag.html).
3. Observa cómo cambian las posiciones y cómo el nodo actualiza $g(q)$. Al soltar, el damping disipa velocidad y el brazo queda cerca de la postura alcanzada, sin regresar a la inicial.
4. Para comparar, reinicia con las mismas condiciones y configura `enabled: false`; el plugin deja de recibir el esfuerzo gravitatorio mientras el amortiguamiento de los joints sigue definido en el URDF.

La compensación se puede activar o desactivar en ejecución:

```bash
ros2 param set /gravity_compensation enabled false
ros2 param set /gravity_compensation enabled true
```

El CSV predeterminado es `/tmp/manipulator_robot/gravity_compensation.csv`. Registra tiempo, $q$, $\dot q$, $g(q)$, $B\dot q$, estado de habilitación y esfuerzo enviado. Para generar una gráfica de la postura y de los esfuerzos:

```bash
python3 -m manipulator_gravity.plot_gravity_log /tmp/manipulator_robot/gravity_compensation.csv
```

##### Resultado y alcance

En la prueba gráfica reportada por el usuario, el UR5e sostuvo la mayoría de las posturas probadas. La compensación no fue perfecta y quedaron desviaciones; por eso el resultado demuestra el principio y la actualización de $g(q)$ con la postura, con calidad cualitativa. La configuración admite también SCARA RRP y Kinova Gen3, aunque esta observación gráfica corresponde al UR5e. Las primeras pruebas de seguimiento están documentadas en el [control cartesiano de trayectorias](#tf-control-cartesiano-trayectorias); si aparecen errores sistemáticos atribuibles a la dinámica, se revisarán el [modelo del apartado 6](Dinamica-y-control#a6) y la compensación del [apartado 7](Dinamica-y-control#a7).

Una instancia por vez es necesaria porque los puentes usan tópicos ROS compartidos como `/joint_states` y `/manipulator/gravity/effort`. Dos simulaciones simultáneas pueden mezclar estados de juntas con nombres iguales y enviar esfuerzos calculados para la postura de la otra escena. El porcentaje de RTF mostrado por Gazebo indica la razón entre tiempo simulado y tiempo real: por debajo de 100 %, la simulación avanza más despacio; ese porcentaje por sí solo no mide la precisión del modelo.

##### Errores frecuentes

| Error frecuente | Cómo corregirlo |
|---|---|
| Lanzar dos demos de gravedad a la vez | Cierra las instancias anteriores; debe quedar un solo puente publicando `/joint_states` y un solo nodo `gravity_compensation`. |
| Aplicar los esfuerzos en un orden distinto al del modelo | Usa los nombres y el orden de la cadena en `gravity.yaml`; revisa `gazebo_effort_signs` si una articulación recibe el signo opuesto. |
| Esperar que $g(q)$ cancele la fuerza del ratón o devuelva el brazo | $g(q)$ compensa gravedad; no cancela fuerzas externas ni define una postura objetivo. |
| Interpretar RTF bajo como una medida directa de error dinámico | RTF informa velocidad de simulación. Para valorar precisión, compara estados y esfuerzos con una prueba controlada. |

##### 💡 Resumen

El Trabajo Final conecta los datos inerciales del URDF, el estado publicado por Gazebo, el cálculo de $g(q)$ y el esfuerzo aplicado a cada joint. El URDF aporta también el amortiguamiento pasivo. La prueba gráfica del UR5e muestra sostén aproximado en la mayoría de las posturas; las primeras pruebas cartesianas miden el seguimiento en recorridos pequeños y no certifican la precisión global del modelo.

##### 🔗 Contenido relacionado

| Contenido | Relación |
|---|---|
| [Cálculo dinámico a partir del URDF](#tf-dinamica) | Explica CRBA, RNEA y la lectura de la matriz de damping. |
| [Compensación por gravedad](Dinamica-y-control#a7) | Presenta la interpretación física de $g(q)$ y la demostración del apartado 7. |
| [Control de seguimiento de trayectorias](Dinamica-y-control#a8) | Incluye pruebas iniciales de la dinámica durante el movimiento; errores sistemáticos justificarían revisar este cálculo. |

##### 📚 Fuentes

| Fuente | Concepto respaldado |
|---|---|
| [SDFormat: especificación de joints](https://sdformat.org/spec/1.7/joint/) | Significado y valor por defecto de `dynamics/damping`. |
| [Gazebo Sim: API de Joint](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1Joint.html) | Aplicación de esfuerzo en una articulación mediante `SetForce`. |
| [Gazebo Sim: Mouse Drag](https://gazebosim.org/api/sim/8/mouse_drag.html) | Interacción con links mediante fuerzas y torques desde la GUI. |

#### <a id="tf-control-cartesiano-trayectorias"></a>Control cartesiano de trayectorias desde URDF

Este subapartado integra la pose cartesiana, el MCI y el control por torque en una única aplicación del Trabajo Final. La GUI acepta un objetivo para el efector final respecto de `base_link`, duración y **N**, el número de puntos uniformes que se usarán para aproximar el recorrido. La implementación actual usa una pose objetivo por ejecución; la interfaz separa esos datos en campos y podrá ampliarse más adelante a varios puntos de paso.

##### GUI y convenciones

La ventana presenta la pose actual medida y permite introducir la pose de destino. Las coordenadas `x`, `y` y `z` se expresan en metros; `roll`, `pitch` y `yaw` se introducen en grados y se convierten a radianes al enviar el mensaje. La duración debe ser positiva. **N** incluye los extremos, tiene un rango configurable de 2 a 1001 y su valor inicial es 101. La configuración de planificación establece también una duración máxima de 30 s.

Al ejecutar, el perfil cartesiano actual usa una interpolación quíntica con velocidad y aceleración nulas en los extremos; la orientación recorre el arco más corto. Es una elección de esta implementación integrada. El GUI no expone todavía coeficientes o tipos de perfil.

##### Flujo de datos y MCI

1. El puente de Gazebo publica los estados articulares medidos.
2. El planificador construye el modelo desde el URDF expandido y calcula la pose actual mediante MCD. Esa pose constituye el inicio del recorrido.
3. En los N puntos cartesianos uniformes, resuelve el MCI con DLS usando la solución del punto anterior como semilla. Rechaza un plan si no converge dentro de tolerancia, excede límites, presenta saltos articulares grandes, se acerca demasiado a una singularidad o se desvía demasiado del recorrido al interpolar entre puntos. Si el usuario aumenta N, mejora el muestreo, aunque no garantiza por sí solo que un destino sea alcanzable.
4. Interpola las soluciones articulares y genera referencias de posición, velocidad y aceleración a 200 Hz.
5. El controlador combina la referencia con `/joint_states` y calcula los torques con `RigidBodyDynamics.inverse_dynamics`. El esfuerzo enviado a Gazebo se corrige con los signos y límites configurados para el modelo.

Los nodos comparten el núcleo `manipulator_core` para MCD, Jacobiano, MCI y dinámica. El paquete admite las configuraciones incluidas para SCARA RRP, UR5e y Kinova Gen3. Cada lanzamiento aísla sus tópicos por robot para no cruzar estados o esfuerzos con los paquetes de 8.1 y 8.2.

##### Construcción y ejecución

Desde `Ejercicios/13-Trabajo_Final/Gazebo`, compila el paquete y sus dependencias:

```bash
colcon build --packages-up-to manipulator_cartesian_control
source install/setup.bash
ros2 launch manipulator_cartesian_control cartesian_control.launch.py
```

El robot predeterminado es UR5e. Se elige otro modelo con `robot:=scara_rrp` o `robot:=kinova_gen3`. `headless:=true` oculta la ventana de Gazebo; `gui:=false` oculta el panel de control.

##### Registros y lectura del resultado

El planificador escribe en `/tmp/manipulator_robot/` la pose objetivo, la pose medida, los errores cartesianos, el error de orientación, la singularidad mínima y la desviación máxima respecto del camino. El controlador registra por separado referencia y medida de cada joint y torques calculados y aplicados. El comando `plot_cartesian_control_log` recibe ambos CSV y genera gráficas de pose, errores, seguimiento articular y esfuerzos; su ruta de salida se configura con `--output-prefix`.

Estas señales permiten distinguir tres cuestiones: si el MCI acepta el objetivo, si la referencia articular aproxima el camino cartesiano entre muestras y si el brazo medido sigue la referencia bajo torques. Las gráficas no prueban que las inercias del URDF coincidan con el modelo físico de Gazebo.

##### Prueba inicial en Gazebo

Se compiló `manipulator_cartesian_control` con sus dependencias y se ejecutó en Gazebo Harmonic, en modo headless, para los tres modelos. En cada caso se envió una trayectoria de 3 s con N=31. Las metas se calcularon aplicando un pequeño cambio articular conocido y transformándolo a una pose mediante el MCD del URDF; así se probó una ruta alcanzable desde la configuración inicial.

Las figuras superponen la pose cartesiana deseada (azul), el MCD de la referencia articular (naranja) y la pose calculada desde los joints medidos en Gazebo (verde):

| Robot | Error cartesiano máximo: posición/orientación | Desviación máxima del camino: posición/orientación | Saturaciones |
|---|---:|---:|---:|
| SCARA RRP | 0,101 mm / 4,65×10⁻⁵ rad | 0,097 mm / 3,53×10⁻⁵ rad | 0 |
| UR5e | 0,099 mm / 2,83×10⁻⁴ rad | 0,071 mm / 1,18×10⁻⁴ rad | 0 |
| Kinova Gen3 | 0,093 mm / 5,07×10⁻⁴ rad | 0,098 mm / 4,08×10⁻⁴ rad | 0 |

**SCARA RRP**

![Trayectoria cartesiana deseada y pose real del SCARA RRP](images/control_cartesiano_trabajo_final_scara_rrp.png)

**UR5e**

![Trayectoria cartesiana deseada y pose real del UR5e](images/control_cartesiano_trabajo_final_ur5e.png)

**Kinova Gen3**

![Trayectoria cartesiana deseada y pose real del Kinova Gen3](images/control_cartesiano_trabajo_final_kinova_gen3.png)

En estas ejecuciones, los errores de posición se mantuvieron alrededor de 0,1 mm y los de orientación por debajo de 5,1×10⁻⁴ rad. El registro articular tuvo 1000 muestras por prueba y no mostró saturación de esfuerzo. Es una primera comprobación con desplazamientos pequeños, no valida toda la zona de trabajo ni demuestra equivalencia física entre los parámetros del URDF y Gazebo.

Después se validó también el flujo interactivo completo: con Gazebo y la ventana Tkinter abiertos, se introdujo desde la GUI un destino UR5e cercano (X=0,497 m, Y=0,133 m, Z=0,488 m), duración de 3 s y N=31. El planificador aceptó la consigna enviada por el botón, el controlador registró 1000 ciclos y no hubo saturaciones en los seis joints.

![Trayectoria cartesiana deseada y pose medida en Gazebo para la consigna enviada desde la GUI del UR5e](images/control_cartesiano_trabajo_final_ur5e_gui_20261201.png)

En esta ejecución, el error máximo fue 0,100 mm en posición y 1,41×10⁻⁴ rad en orientación; al final quedó en 0,047 mm y 1,41×10⁻⁴ rad, respectivamente. La desviación máxima respecto al camino interpolado fue 0,094 mm y 2,31×10⁻⁵ rad. Las curvas deseada, MCD de la referencia articular y pose medida quedan prácticamente superpuestas en traslación. Es una confirmación puntual de la ruta desde el GUI, no una prueba extensa de metas o posturas.

La prevalidación rechazó además una consigna SCARA de 10 mm en X con el resto de la pose fijo: aun con N=101, el mejor residuo en una muestra fue 0,113 mm y 3,8×10⁻⁴ rad, por encima de la tolerancia de posición de 0,1 mm. El brazo permaneció quieto. Después, una meta alcanzable derivada del MCD completó el recorrido con N=31. Aumentar N refina la discretización, pero no garantiza la convergencia.

##### Errores frecuentes

| Error frecuente | Cómo corregirlo |
|---|---|
| Introducir RPY en radianes | La GUI pide grados para roll, pitch y yaw; el nodo convierte esos valores a radianes. |
| Pedir una meta fuera del espacio alcanzable o incompatible con límites | Usa el estado y el mensaje del planificador para revisar la meta; no se inicia una trayectoria rechazada. |
| Aumentar N esperando corregir toda desviación | N refina la discretización del MCI, pero no resuelve una meta inalcanzable ni elimina singularidades. Cambia la meta o el recorrido. |
| Ver desviación entre la curva cartesiana y el movimiento del brazo | Separa el error de aproximación del planificador del error de seguimiento articular; consulta ambos CSV y sus gráficas. |

##### 💡 Resumen

La GUI recibe pose, duración y N. El planificador calcula una ruta cartesiana desde la medida actual, la convierte en muestras articulares con MCI DLS y valida límites y continuidad. El control por torque siguió las trayectorias de prueba en los tres modelos sin saturaciones. El usuario da por terminado este subapartado; los resultados mostrados corresponden a recorridos pequeños y no certifican toda la zona de trabajo ni la equivalencia física URDF/SDF.

##### 🔗 Contenido relacionado

| Contenido | Relación |
|---|---|
| [Control de trayectorias articulares y cartesianas](Dinamica-y-control#a8) | Apartado 8, con ejemplos prácticos de interpolación, GUI y seguimiento por torque. |
| [Cálculo dinámico a partir del URDF](#tf-dinamica) | Fuente del modelo dinámico que usa el controlador computed-torque. |
| [Compensación por gravedad en Gazebo](#tf-compensacion-gravedad) | Trabajo previo con la dinámica del URDF y limitaciones observadas. |

##### 📚 Fuentes de implementación

| Fuente | Parte que implementa |
|---|---|
| `Ejercicios/13-Trabajo_Final/Gazebo/src/manipulator_cartesian_control/manipulator_cartesian_control/gui_node.py` | Entradas de pose, duración, N, parada y visualización de pose y estado. |
| `.../planner_node.py` | Interpolación cartesiana, MCI DLS, validaciones y registro cartesiano. |
| `.../controller_node.py` | Control computed-torque desde estados medidos y dinámica URDF. |
| `.../launch/cartesian_control.launch.py` y `config/` | Selección del robot, escena Gazebo, tópicos, ganancias y tolerancias. |

#### <a id="tf-control-cartesiano-impedancia"></a>Control cartesiano de impedancia desde URDF

Este subapartado integra el control de impedancia de pose del [apartado 10.1](#s10-1) con el modelo genérico del Trabajo Final. Reutiliza el cálculo de MCD, Jacobiano geométrico y dinámica desde URDF que ya está en `manipulator_core`; no vuelve a implementar esos algoritmos ni el control cartesiano de trayectorias anterior. El controlador de impedancia existente se ejecuta con el modelo compartido y las descripciones seleccionadas para SCARA RRP, UR5e o Kinova Gen3.

##### Flujo del modelo al esfuerzo

1. El launch selecciona y expande el URDF/Xacro del robot y fija la cadena entre `base_link` y el efector.
2. `manipulator_core` construye el grafo cinemático y el modelo dinámico. A partir de cada `/joint_states`, el controlador obtiene la pose con MCD, calcula el Jacobiano geométrico completo y estima la velocidad cartesiana como $\dot{x}=J(q)\dot{q}$.
3. Al iniciar, captura la pose medida como objetivo; la orientación también se guarda. En cada ciclo calcula el error de posición y el vector logarítmico de orientación en `base_link`, y forma los wrenches virtuales de traslación y rotación con los presets de rigidez y amortiguamiento.
4. Proyecta el wrench virtual al espacio articular y suma la compensación $g(q)$ obtenida del URDF. El esfuerzo se limita con los máximos declarados en la descripción del robot antes de enviarlo a Gazebo.
5. La GUI aplica pulsos conocidos de fuerza o par al enlace físico del efector. La orden se rota desde `base_link` al mundo, se mantiene durante el pulso y se retira al terminar o vencer el watchdog. La magnitud registrada es la perturbación ordenada al simulador, no una lectura de sensor.

La ley implementada es la misma que se explica en el apartado 10.1:

$$
F_v=-K(x-x_d)-D\dot{x},\qquad
M_v=-K_R e_R-D_R\omega,\qquad
\tau=g(q)+J(q)^T\begin{bmatrix}F_v\\M_v\end{bmatrix}.
$$

El núcleo entrega velocidades angulares en las tres últimas filas del Jacobiano. El error $e_R$ y la velocidad angular $\omega$ usan `base_link`, de modo que la parte rotacional no se calcula restando ángulos RPY. El sistema no define una consigna articular para el espacio nulo: en el Gen3 la pose puede recuperarse con otra configuración de joints.

##### Ejecución integrada

El controlador está en `repo/Ejercicios/10-Control-de-Impedancia/Gazebo/src/manipulator_impedance`, pero consume `manipulator_core`, `manipulator_mcd` y los puentes construidos en el workspace del Trabajo Final. Así se conserva una sola implementación de los algoritmos URDF. Compila primero el workspace del Trabajo Final según su [README](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/13-Trabajo_Final/Gazebo/README.md); después, desde el workspace de impedancia, compila el paquete y lanza uno de los tres modelos:

```bash
cd repo/Ejercicios/10-Control-de-Impedancia/Gazebo
colcon build --merge-install
source install/setup.bash
ros2 launch manipulator_impedance impedance.launch.py robot:=ur5e
```

Usa `robot:=scara_rrp` o `robot:=kinova_gen3` para seleccionar los otros modelos. En la GUI, aplica la misma perturbación y repite desde la misma postura con presets `Baja` y `Alta`. El CSV guarda posición, errores lineal y angular, velocidad cartesiana, wrench externo y virtual, esfuerzo y saturación; la pose completa se publica como `PoseStamped`. `plot_impedance_log` produce las curvas de respuesta y esfuerzo. La compensación de gravedad, el Jacobiano y la pose proceden del cálculo genérico, mientras que la fuerza aplicada proviene del puente de Gazebo.

##### Pruebas compartidas y resultados

La aplicación integrada se validó en Gazebo Harmonic con pulsos de $+5\,\mathrm{N}$ en Y y $+0{,}3\,\mathrm{N\,m}$ alrededor de Z, durante $0{,}8\,\mathrm{s}$, en los tres modelos. Se compararon los presets bajo el mismo objetivo capturado al inicio. La tabla resume el pico angular durante el par, el error angular residual medio entre 1,4 y 1,9 s después de retirarlo, el error de posición residual y las saturaciones:

| Robot | Pico angular baja/alta | Error angular residual baja/alta | Error XYZ residual baja/alta | Saturación articular |
|---|---:|---:|---:|---:|
| SCARA RRP | 3,01° / 0,89° | 0,15° / <0,01° | 0,88 / 0,02 mm | No |
| UR5e | 7,68° / 2,14° | 0,16° / <0,01° | 0,27 / <0,01 mm | No |
| Kinova Gen3 | 6,69° / 2,07° | 0,65° / 0,01° | 1,11 / 0,01 mm | No |

En estas ejecuciones, ambos errores residuales disminuyeron hacia la pose de referencia y no se saturaron los esfuerzos. El preset `Alta` redujo el pico angular observado. Estos son los mismos ensayos del recurso práctico del [apartado 10.1](#s10-1), no una segunda implementación independiente. La tabla demuestra el funcionamiento en estas configuraciones y perturbaciones; no certifica estabilidad para toda pose, ganancia, carga o paso de simulación.

El 2 de diciembre de 2026 se volvieron a compilar el núcleo del Trabajo Final y el paquete de impedancia. La integración headless esperó a que el controlador publicara la pose inicial y, en cada preset, envió por separado +5 N en Y y +0,3 N·m en Z durante 0,8 s. Los CSV de los tres robots incluyeron ambos pulsos en ambos presets, todos los valores fueron finitos y no hubo saturación articular. Tras corregir el cierre de la suscripción Gazebo, los tres lanzamientos terminaron sin errores. Los errores finales quedaron cerca de la pose capturada:

| Robot | Muestras del CSV | Asentamiento tras el último pulso | Error final de posición | Error final de orientación | Saturación |
|---|---:|---:|---:|---:|---|
| SCARA RRP | 1525 | 0,8 s | 0,0256 mm | 0,00631° | No |
| UR5e | 1525 | 0,8 s | 0,0669 mm | 0,01387° | No |
| Kinova Gen3 | 2047 | 2,5 s | 0,00052 mm | 0,000319° | No |

El tiempo de asentamiento del Gen3 fue mayor, por lo que su error final no se compara directamente con los otros dos. La prueba detectó también dos detalles de cierre/arranque y quedaron corregidos: el puente ahora desuscribe su callback de Gazebo antes de destruirse, y el launch usa el intérprete Python activo para evitar el problema del *shebang* cuando la ruta contiene espacios. La verificación fue headless; no se volvió a abrir la GUI durante esta repetición.

##### Límites al interpretar la respuesta

| Situación | Interpretación |
|---|---|
| SCARA RRP no recupera cualquier orientación | Sus tres articulaciones no hacen alcanzable toda pose 6D; se compara solo el comportamiento en direcciones realizables. |
| El Gen3 recupera la pose con otros ángulos articulares | La prueba regula la pose del efector, no una configuración articular ni una postura de espacio nulo. |
| Se informa una fuerza externa aplicada | Es el comando conocido que envía el puente a Gazebo, no una medición de fuerza desde un sensor. |
| El robot presenta deriva o error residual | Los parámetros URDF, los límites, las singularidades y la dinámica de Gazebo condicionan el resultado; la compensación de gravedad no modela toda discrepancia física. |

##### 💡 Resumen

El Trabajo Final conecta el URDF con una impedancia cartesiana de pose: el núcleo obtiene MCD, Jacobiano y gravedad; el controlador genera un wrench virtual de traslación y rotación y lo proyecta a torques. Las pruebas compartidas con el apartado 10 muestran la respuesta de los tres robots ante perturbaciones conocidas, manteniendo explícitas las limitaciones de alcance y redundancia.

##### 🔗 Contenido relacionado

| Contenido | Relación |
|---|---|
| [Control de impedancia](#s10-1) | Desarrolla el modelo dinámico, sus parámetros y la diferencia frente a posición y fuerza. |
| [Jacobiano geométrico](Cinematica-y-restricciones#a4) | Relaciona velocidades cartesianas y articulares, y proyecta el wrench a esfuerzos. |
| [Compensación de gravedad desde URDF](#tf-compensacion-gravedad) | Explica la fuente del término $g(q)$ usado por el controlador. |
| [Control cartesiano de trayectorias](#tf-control-cartesiano-trayectorias) | Muestra la otra ley cartesiana ya integrada en el Trabajo Final. |

##### 📚 Fuentes de implementación

| Fuente | Parte que implementa |
|---|---|
| `repo/Ejercicios/13-Trabajo_Final/Gazebo/src/manipulator_core/manipulator_core/urdf_graph.py` | Grafo URDF y MCD de la cadena seleccionada. |
| `.../jacobian.py` y `.../dynamics.py` | Jacobiano geométrico y dinámica/compensación desde URDF. |
| `repo/Ejercicios/10-Control-de-Impedancia/Gazebo/src/manipulator_impedance/controller_node.py` | Ley de impedancia, captura de pose, registros y límites. |
| `.../launch/impedance.launch.py` y `config/impedance.yaml` | Selección del robot, escena, perturbaciones y parámetros. |

##### 📚 Fuentes

| Fuente utilizada | Concepto respaldado |
|---|---|
| [Hogan, “Impedance Control: An Approach to Manipulation: Part I—Theory”](https://doi.org/10.1115/1.3140702) | Relación dinámica entre movimiento y esfuerzo durante la interacción. |
| [Lynch y Park, *Modern Robotics*, capítulo 11](https://modernrobotics.northwestern.edu/chapters/chapter11/) | Control de impedancia y wrench en espacio de tarea. |

#### <a id="tf-control-fuerza-urdf"></a>Control de fuerza desde URDF

Este subapartado integra en el Trabajo Final el controlador explicado en [11.1](#s11-1). La aportación del Trabajo Final es usar la cadena y los parámetros del URDF seleccionado para obtener pose, Jacobiano del punto de contacto, dinámica y gravedad desde `manipulator_core`. El paquete del apartado 11 conserva las dos estrategias y las dos etapas; no se crea un segundo cálculo cinemático o dinámico.

##### Flujo del URDF a los esfuerzos articulares

1. El launch selecciona el robot y expande su URDF; la escena inserta el sensor ForceTorque simulado en serie con la herramienta.
2. `manipulator_core` construye la cadena entre `base_link` y el enlace del efector. El controlador obtiene MCD y dinámica desde ese modelo; calcula el Jacobiano geométrico y lo traslada al punto de contacto definido por `tip_offset`.
3. Antes de tocar la mesa, el usuario aproxima la herramienta desde la GUI. La reacción del sensor detecta el contacto; entonces el controlador fija la posición tangencial y conserva la orientación alcanzada.
4. En bucle abierto, el controlador calcula la contribución normal mediante $J_p^T w_d$ y añade compensación de gravedad. Registra la fuerza simulada y el error, pero estos no corrigen el esfuerzo.
5. En bucle cerrado, la medición se transforma al marco de tarea y el PI limitado usa $e_F=F_d-F_m$ para corregir la magnitud normal antes de proyectarla con $J_p^T$. Un PD cartesiano sigue XY en ambos modos.
6. La etapa de punto mantiene la fuerza normal. Si la configuración habilita la línea, el usuario introduce el extremo y duración; el robot recorre el segmento XY mientras conserva la regulación de fuerza en Z.

La medición no implica que el robot físico lleve un sensor en su efector. Se usa el sensor de Gazebo en ambos modos para evaluar $e_F$; solo realimenta el canal de fuerza en el modo cerrado. Las convenciones de marcos y signos y la derivación de la selección híbrida están desarrolladas en [11.1](#s11-1).

##### Modos y etapas en YAML

El experimento se selecciona en `config/force_control.yaml`. El launch valida los valores antes de iniciar la escena:

```yaml
robot: kinova_gen3
experiment:
  strategy: cerrado
  stages: [punto, linea]
  force_n: 2.0
```

| Campo | Valores | Efecto |
|---|---|---|
| `robot` | `scara_rrp`, `ur5e`, `kinova_gen3` | Selecciona URDF, cadena, herramienta, límites y escena. |
| `experiment.strategy` | `abierto`, `cerrado` | Define la estrategia inicial. La GUI la muestra seleccionada y permite cambiarla antes de iniciar; sin GUI, el controlador mantiene el valor YAML. |
| `experiment.stages` | `[punto]`, `[punto, linea]` | Habilita la retención de fuerza en el punto y, opcionalmente, la etapa de línea posterior. Una línea sin contacto previo no es una configuración válida. |
| `experiment.force_n` | Número mayor que 0 y no superior a `max_force` | Valor inicial de fuerza que muestra el panel. |

La etapa de línea sigue necesitando el contacto en el punto para establecer su origen. Con `[punto]`, el botón de línea queda deshabilitado y el controlador rechaza igualmente mensajes de línea. La interfaz mantiene los campos del extremo y duración para una ejecución con ambas etapas.

##### Construcción y ejecución

Compila primero el workspace del Trabajo Final, que proporciona `manipulator_core`, el lector URDF, la escena y los puentes; después compila el workspace del control de fuerza:

```bash
cd repo/Ejercicios/13-Trabajo_Final/Gazebo
colcon build
source install/setup.bash
cd ../../11-Control-de-Fuerza/Gazebo
colcon build --symlink-install
source install/setup.bash
ros2 launch manipulator_force_control force_control.launch.py
```

El YAML instalado fija la configuración predeterminada. Se puede pasar una copia distinta con `config:=/ruta/force_control.yaml` y sobreescribir el robot con `robot:=ur5e`, `robot:=scara_rrp` o `robot:=kinova_gen3`. En el panel, el usuario inicia el movimiento manual, ajusta la orientación disponible y se acerca hasta el contacto. La etapa de línea se ejecuta después de que el controlador indique que está manteniendo la fuerza.

##### Resultados y alcance

El recurso práctico del [apartado 11.1](#s11-1) valida las leyes de control; aquí se comprobó además la integración del YAML, el launch y las cadenas URDF. Se hicieron seis lanzamientos independientes en Gazebo Harmonic: ambos modos en los tres robots, con consigna de 2 N y etapas `[punto, linea]`. En cada ejecución se movió la herramienta manualmente hasta detectar contacto y se recorrieron 5 cm en 5 s. Los CSV completos registraron 200 Hz; cada línea tuvo 1000 muestras y mantuvo la señal del sensor válida y el contacto detectado durante las 1000 muestras. Ningún esfuerzo articular se saturó.

La tabla muestra la fuerza del punto durante los últimos 0,5 s de mantenimiento (después de la rampa de referencia) y las métricas de los 5 s de línea. El rango de línea conserva los transitorios; el error XY es la distancia entre la referencia tangencial y la posición medida.

| Robot | Modo YAML | Fuerza media en punto [N] | Fuerza media en línea [N] | Rango en línea [N] | Error XY medio/máximo [mm] | Saturación |
|---|---|---:|---:|---:|---:|---|
| SCARA RRP | Cerrado | 1,999 | 2,000 | 1,9995–2,0000 | 4,01 / 4,59 | No |
| SCARA RRP | Abierto | 1,982 | 1,982 | 1,9821–1,9821 | 3,99 / 4,57 | No |
| UR5e | Cerrado | 2,003 | 1,994 | 1,4774–4,1195 | 3,23 / 4,08 | No |
| UR5e | Abierto | 2,015 | 2,021 | 1,9003–4,1366 | 3,22 / 4,16 | No |
| Kinova Gen3 | Cerrado | 2,009 | 2,002 | 0,0376–2,6809 | 2,84 / 3,06 | No |
| Kinova Gen3 | Abierto | 2,030 | 2,022 | 1,9647–4,0317 | 2,90 / 3,38 | No |

En estas seis ejecuciones, la fuerza media de la línea quedó a menos de 0,023 N de la consigna de 2 N. El seguimiento tangencial mantuvo el error medio entre 2,84 y 4,01 mm. Los rangos revelan picos que la media oculta: por ejemplo, el Gen3 cerrado bajó brevemente a 0,038 N y el UR5e abierto alcanzó 4,137 N. El contacto no se perdió y la fuerza volvió a la referencia; aun así, estos transitorios muestran que no debe evaluarse el controlador solo por la media. En esta prueba el modo abierto también quedó cerca de 2 N, pero no corrige errores de modelo mediante la medición.

Las figuras comparan fuerza deseada/medida, error y recorrido XY durante la línea. Los CSV conservan ambas fases a 20 Hz para consulta; las cifras de la tabla se calcularon sobre los registros completos de 200 Hz.

**SCARA RRP — comparación de estrategias**

![Fuerza, error y seguimiento XY para SCARA RRP en bucle abierto y cerrado](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/13-Trabajo_Final/control_fuerza/scara_rrp_comparacion.png)

**UR5e — comparación de estrategias**

![Fuerza, error y seguimiento XY para UR5e en bucle abierto y cerrado](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/13-Trabajo_Final/control_fuerza/ur5e_comparacion.png)

**Kinova Gen3 — comparación de estrategias**

![Fuerza, error y seguimiento XY para Kinova Gen3 en bucle abierto y cerrado](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/13-Trabajo_Final/control_fuerza/kinova_gen3_comparacion.png)

Los seis registros muestreados están en [`repo/Figuras/13-Trabajo_Final/control_fuerza/datos/`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/tree/main/Figuras/13-Trabajo_Final/control_fuerza/datos). La integración muestra que una misma ley aprovecha el modelo URDF compartido en tres cadenas diferentes. Son resultados de una única configuración simulada por modo y robot; no prueban estabilidad para cualquier ganancia, carga, contacto o paso temporal, ni convierten la lectura simulada en una medición disponible en el hardware.

##### ⚠️ Errores frecuentes

| Error frecuente | Cómo corregirlo |
|---|---|
| Configurar `linea` sin `punto` | La línea necesita una posición de contacto como origen; usa `[punto, linea]`. |
| Escribir un modo distinto de `abierto` o `cerrado` | El launch valida el YAML antes de iniciar Gazebo y comunica los valores admitidos. |
| Usar el sensor simulado como si fuera parte del URDF real | El sensor se instrumenta en Gazebo para la demostración; el modo abierto no usa su error en el mando. |
| Comparar solo la fuerza media | Revisa también transitorios, error, contacto, saturación y seguimiento XY, en particular en bucle abierto. |
| Atribuir la fuerza de tarea solo a `manipulator_core` | El núcleo aporta modelo y dinámica; el controlador de fuerza forma el wrench, lo proyecta y gestiona la interacción. |

##### 💡 Resumen

El Trabajo Final conecta el URDF, `manipulator_core` y el controlador de fuerza del apartado 11. El YAML escoge el robot, la estrategia inicial y si se ejecuta solo el punto o también la línea. El bucle abierto calcula esfuerzos con $J_p^T$ y gravedad sin corregir con la medición; el cerrado corrige la fuerza con el error de sensor simulado. En ambos, la tarea combina contacto normal con movimiento tangencial.

##### 🔗 Contenido relacionado

| Contenido | Relación |
|---|---|
| [Control de fuerza durante el contacto](#s11-1) | Explica ecuaciones, bucle abierto/cerrado, selección híbrida, signos y medición. |
| [Jacobiano geométrico](Cinematica-y-restricciones#a4) | Relaciona el wrench en el punto de contacto con los esfuerzos articulares. |
| [Cálculo dinámico desde URDF](#tf-dinamica) | Proporciona la dinámica y los esfuerzos gravitatorios del modelo. |
| [Control cartesiano de trayectorias](#tf-control-cartesiano-trayectorias) | Contrasta seguimiento de posición cartesiana y fuerza normal regulada. |
| [Control cartesiano de impedancia](#tf-control-cartesiano-impedancia) | Compara regulación directa de fuerza con respuesta dinámica ante el wrench externo. |

##### 📚 Fuentes de implementación

| Fuente | Parte que implementa |
|---|---|
| [`force_control.yaml`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/11-Control-de-Fuerza/Gazebo/src/manipulator_force_control/config/force_control.yaml) | Selección de robot, estrategia inicial, etapas y parámetros del experimento. |
| [`force_control.launch.py`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/11-Control-de-Fuerza/Gazebo/src/manipulator_force_control/launch/force_control.launch.py) | Expansión URDF, instrumentación simulada, carga YAML y configuración de nodos. |
| [`controller_node.py`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/11-Control-de-Fuerza/Gazebo/src/manipulator_force_control/manipulator_force_control/controller_node.py) | Jacobiano del contacto, gravedad, canal de fuerza, detección de contacto y registro. |
| [`gui_node.py`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/11-Control-de-Fuerza/Gazebo/src/manipulator_force_control/manipulator_force_control/gui_node.py) | Aproximación manual, estrategia inicial y habilitación de la etapa de línea. |

##### 📚 Fuentes

| Fuente utilizada | Concepto respaldado |
|---|---|
| [Raibert y Craig, “Hybrid Position/Force Control of Manipulators”](https://doi.org/10.1115/1.3139652) | Asignación de movimiento y fuerza a direcciones de tarea compatibles. |
| [Modern Robotics, § 11.6: Hybrid Motion-Force Control](https://modernrobotics.northwestern.edu/nu-gm-book-resource/11-6-hybrid-motion-force-control/) | Jacobiano traspuesto y combinación de consignas de fuerza y movimiento. |
| [Gazebo Harmonic: sistema ForceTorque](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1systems_1_1ForceTorque.html) | Sensor fuerza/par simulado en una unión de Gazebo. |

### Vídeos de la demostración

En cada vídeo se arrastra un link en Gazebo y se observa cómo cambian en RViz2 los marcos articulares calculados por el MCD.

| Robot | Articulaciones | Resultado |
|---|---:|---|
| SCARA RRP | 3 DoF: 2 revolutas y 1 prismática | [Ver vídeo del SCARA](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/13-Trabajo_Final/scara.webm) |
| UR5e | 6 DoF: 6 revolutas | [Ver vídeo del UR5e](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/13-Trabajo_Final/ur5e.webm) |
| Kinova Gen3 | 7 DoF: 7 revolutas | [Ver vídeo del Gen3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/13-Trabajo_Final/gen3.webm) |

### Contraste con Pinocchio

El mismo núcleo dinámico que sirve a los paquetes del Trabajo Final se contrastó con Pinocchio en el [apartado 12](#s12-1). Para cada robot se compararon 20 estados deterministas de cinemática y dinámica, y las magnitudes quedaron dentro de las tolerancias numéricas fijadas.

La comparación de control reutiliza el controlador computed-torque articular del [apartado 8.1](Dinamica-y-control#a8), ahora con selección del backend propio o Pinocchio. Se mantuvieron el URDF, la ley, ganancias, gravedad, condiciones iniciales, límites y consigna. En Gazebo, las pruebas completaron 3 s de trayectoria y 2 s de sostén para SCARA RRP, UR5e y Kinova Gen3, sin saturaciones de esfuerzo. En las ejecuciones registradas, la mediana de RNEA fue de 0,269–0,314 ms con Pinocchio y 0,607–1,349 ms con el cálculo propio; el protocolo, las limitaciones, la figura del UR5e y los CSV están descritos en [12.2](#s12-2).

Esta evidencia compara dos implementaciones con los mismos parámetros del modelo; el acuerdo numérico no acredita la exactitud física del URDF. Los tiempos provienen de una ejecución por backend y deben interpretarse como resultados locales, no como una clasificación general de bibliotecas.

### Código y recursos pendientes

El MCD, el Jacobiano y la evaluación dinámica se integran en el workspace. Los archivos principales son [`urdf_graph.py`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/13-Trabajo_Final/Gazebo/src/manipulator_core/manipulator_core/urdf_graph.py), [`jacobian.py`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/13-Trabajo_Final/Gazebo/src/manipulator_core/manipulator_core/jacobian.py), [`dynamics.py`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/13-Trabajo_Final/Gazebo/src/manipulator_core/manipulator_core/dynamics.py), [`dynamics_node.py`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/13-Trabajo_Final/Gazebo/src/manipulator_dynamics/manipulator_dynamics/dynamics_node.py), [`ComputeDynamics.srv`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/13-Trabajo_Final/Gazebo/src/manipulator_dynamics_interfaces/srv/ComputeDynamics.srv), [`jacobian_node.py`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/13-Trabajo_Final/Gazebo/src/manipulator_jacobian/manipulator_jacobian/jacobian_node.py), [`dh.py`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/13-Trabajo_Final/Gazebo/src/manipulator_mcd/manipulator_mcd/dh.py), [`mcd_node.py`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/13-Trabajo_Final/Gazebo/src/manipulator_mcd/manipulator_mcd/mcd_node.py), [`gazebo_joint_state_bridge.cpp`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/13-Trabajo_Final/Gazebo/src/manipulator_gz_joint_state_bridge/src/gazebo_joint_state_bridge.cpp) y [`mcd.launch.py`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/13-Trabajo_Final/Gazebo/src/manipulator_mcd/launch/mcd.launch.py).

- **TODO — Pruebas:** diseñar casos unitarios para MCD, MCI, Jacobianos, dinámica, datos incompletos y características no soportadas.
- **TODO — Comparador:** implementar evaluación propia/Pinocchio para matrices, vectores y pares bajo entradas idénticas.
- **TODO — Comparación de control:** usar una única ley con backends intercambiables y métricas reproducibles.
- **TODO — Vídeo global del Trabajo Final:** integrar MCI, Jacobianos, dinámica, control cartesiano de trayectorias, impedancia de pose y control de fuerza; mostrar en Gazebo la respuesta de los brazos ante una perturbación, el contacto y la línea con fuerza regulada, junto a las gráficas, y cerrar con la comparación propia/Pinocchio. La demostración práctica del MCD ya está enlazada arriba; la aplicación de control cartesiano y las pruebas de interacción cuentan con resultados en los tres modelos. Los vídeos específicos de los apartados 10 y 11 siguen pendientes de grabación por el usuario.

### Posibles ampliaciones

- Añadir otros modelos URDF tras definir pruebas y compatibilidad para sus articulaciones.
- Incorporar parámetros dinámicos identificados experimentalmente y comparar su efecto frente a valores de catálogo.
- Extender a efectores y sensores adicionales, manteniendo separados cálculo matemático e integración de herramientas.

### Cierre

El proyecto conecta estructura, cinemática, dinámica, restricciones e interacción. Su principio central es separar el algoritmo del robot concreto, validar los datos de entrada y hacer explícita cada convención. Una biblioteca externa sirve como contraste, mientras que el cálculo propio mantiene una ruta independiente.

### 📚 Fuentes

| Fuente utilizada | Decisión o concepto respaldado |
|---|---|
| [`urdfdom`](https://github.com/ros/urdfdom) | Estructura y versiones del formato URDF y clases de articulación representables. |
| [Gazebo Sim 8: JointStatePublisher](https://gazebosim.org/api/sim/8/jointcontrollers.html) | Publicación del estado de articulaciones desde la simulación. |
| [Gazebo Harmonic: ROS 2 interoperability](https://gazebosim.org/docs/harmonic/ros2_interop/) | Conversión entre mensajes de Gazebo Transport y mensajes ROS 2. |
| [Gazebo Sim 8: Mouse Drag](https://gazebosim.org/api/sim/8/mouse_drag.html) | Interacción con links mediante fuerzas y torques aplicados con el ratón. |
| [Pinocchio: Main features](https://gepettoweb.laas.fr/doc/stack-of-tasks/pinocchio/devel/doxygen-html/md_doc_a_features_intro.html) | Algoritmos independientes de cinemática y dinámica previstos para comparación. |
| [Modern Robotics](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Definiciones matemáticas de cinemática, Jacobianos, dinámica y control integradas en las pruebas. |

---

## 🧭 Navegación

- ⬅️ [Dinámica y control](Dinamica-y-control)
- 🏠 [Inicio de esta wiki](Home)
