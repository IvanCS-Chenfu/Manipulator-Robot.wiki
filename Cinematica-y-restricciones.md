# 🦾 Cinemática y restricciones

> Esta hoja continúa el MCD con los problemas inverso y diferencial, y estudia qué configuraciones y movimientos son posibles para el manipulador.

⬅️ [Hoja anterior: Robots manipuladores](Robots-manipuladores) · ➡️ [Hoja siguiente: Dinámica y control](Dinamica-y-control)

## 📑 Índice de esta hoja

- [3. Modelo Cinemático Inverso MCI](#a3)

  - [3.1. Alcanzabilidad y soluciones](#s3-1)

  - [3.2. Solución numérica genérica](#s3-2)

- [4. Jacobianos](#a4)

  - [4.1. Tres formas de construir el Jacobiano](#s4-1)

  - [4.2. Diferencias finitas y validación del Jacobiano](#s4-2)

- [5. Espacio de trabajo, singularidades, redundancia y restricciones](#a5)

  - [5.1. Espacio de trabajo y alcanzabilidad](#s5-1)

  - [5.2. Singularidades y manipulabilidad](#s5-2)

  - [5.3. Redundancia y manipuladores de 7DoF](#s5-3)

  - [5.4. Límites articulares y restricciones de movimiento](#s5-4)

  - [5.5. Colisiones del manipulador y del entorno](#s5-5)

## <a id="a3"></a>3. Modelo Cinemático Inverso MCI

**Pregunta que responde:** dada una pose deseada, ¿qué valores articulares pueden producirla? El MCI no es en general una función única: puede no haber solución, haber varias o existir una familia continua de soluciones.

### 🧠 Mapa del apartado

```mermaid
flowchart LR
    A["3.1 Alcanzabilidad y ramas de solución"] --> B["3.2 Iteración numérica"]
    click A "#s3-1" "Ir a alcanzabilidad"
    click B "#s3-2" "Ir al método numérico"
```

### 📚 Fuentes del apartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, cap. 6: Inverse Kinematics](https://modernrobotics.northwestern.edu/nu-gm-book-resource/inverse-kinematics-of-open-chains/) | Existencia de soluciones múltiples, solución geométrica 2R, enfoque analítico y método numérico iterativo |
| [Hawkins, *Analytic Inverse Kinematics for the Universal Robots UR-5/UR-10 Arms*](https://repository.gatech.edu/server/api/core/bitstreams/e56759bc-92c8-43df-aa62-0dc47581459d/content) | Descomposición geométrica y ramas analíticas para la familia geométrica UR |
| [ROS-Industrial, `ur_kin.cpp`](https://github.com/ros-industrial/universal_robot/blob/noetic-devel/ur_kinematics/src/ur_kin.cpp) | Ecuaciones cerradas de hombro, muñeca y triángulo plano, adaptadas a los parámetros DH1 fijados para el UR5e del ejercicio. |
| [Kinova Gen3 User Guide, tabla 94](https://www.kinovarobotics.com/uploads/User-Guide-Gen3-R07.pdf) | Geometría DH del Gen3 de 7 DoF, descrito por Kinova como robot con muñeca esférica |
| [Fernández, Ros y Querol, *Closed-form solutions for the inverse kinematics of serial robots using conformal geometric algebra*](https://upcommons.upc.edu/bitstream/handle/2117/381531/2109.12411.pdf?sequence=1) | Estrategias geométricas cerradas para manipuladores seriales con muñeca esférica de 6 y 7 DoF, incluida la redundancia |
| [Universal Robots, parámetros de cinemática UR5e](https://github.com/UniversalRobots/Universal_Robots_ROS2_Description/blob/rolling/config/ur5e/default_kinematics.yaml) | Offsets nominales de muñeca del modelo UR5e; el eje de muñeca 2 incorpora el desplazamiento lateral de $0.0997\,\mathrm{m}$ usado en la comprobación de concurrencia. |
| [Modern Robotics, cap. 6.2: Numerical Inverse Kinematics](https://modernrobotics.northwestern.edu/nu-gm-book-resource/6-2-numerical-inverse-kinematics-part-1-of-2/) | Iteración de Newton, uso de la pseudoinversa, dependencia de la semilla y convergencia |
| [Wampler, *Manipulator Inverse Kinematic Solutions Based on Vector Formulations and Damped Least-Squares Methods*](https://doi.org/10.1109/TSMC.1986.289285) | Formulación de mínimos cuadrados amortiguados para limitar el efecto del mal condicionamiento |

### <a id="s3-1"></a>3.1. Alcanzabilidad y soluciones

El **Modelo Cinemático Inverso (MCI)** busca una configuración articular $q$ cuya pose calculada por el MCD coincida con una pose objetivo. Para esta comparación se usará una pose completa de seis componentes: posición $(X,Y,Z)$ y orientación $(roll,pitch,yaw)$, siempre respecto a un marco y un punto de herramienta declarados. Las seis componentes describen el objetivo; no significan que el robot tenga seis articulaciones ni que pueda variarlas de manera independiente.

La orientación se puede mostrar como ángulos roll-pitch-yaw, pero el MCI no debe restar sus valores sin considerar la representación y sus discontinuidades. Para el cálculo y la validación conviene comparar rotaciones mediante una diferencia de orientación consistente. Los objetivos y las soluciones se comprobarán con el [MCD](Robots-manipuladores#s2-1), usando el mismo marco, efector y convención articular.

#### Alcanzabilidad, soluciones y restricciones

Un objetivo puede tener cero, una, varias o infinitas configuraciones solución. La geometría puede excluir objetivos; las restricciones articulares y las colisiones pueden excluir configuraciones que sí satisfacen las ecuaciones del MCD. Una raíz matemática, por tanto, no es automáticamente una solución válida para el robot.

En el brazo plano 2R, un objetivo interior suele tener dos soluciones, correspondientes a las ramas de codo arriba y abajo. En un manipulador de seis ejes pueden aparecer ramas de hombro, codo y muñeca, según la geometría. Estas etiquetas deben derivarse de la cadena concreta: no son opciones universales. En el Gen3 de siete ejes, una pose completa impone seis restricciones a siete variables articulares; donde el Jacobiano tenga rango seis, queda localmente un grado de libertad de configuraciones que conservan la pose. A esta libertad se la llama redundancia respecto de la tarea.

Hay que separar tres preguntas: ¿existe una solución geométrica?, ¿respeta límites y colisiones?, ¿la encontró el método utilizado? Que un método iterativo no converja no prueba por sí solo que el objetivo sea inalcanzable. El resultado debe incluir el error residual y el motivo de rechazo o terminación.

#### Método geométrico y método analítico-algebraico

El método analítico-algebraico iguala el MCD con la transformación deseada, ${}^{0}T_E(q)={}^{0}T_E^*$, y resuelve las ecuaciones resultantes. Si la geometría permite reducirlas a ecuaciones polinómicas o trigonométricas simples, se obtienen expresiones cerradas y se enumeran las ramas. Los casos singulares, las soluciones fuera del dominio real y los offsets articulares requieren tratamiento explícito.

El método geométrico representa los ejes, eslabones, distancias y planos de movimiento en vistas apropiadas. Con esa figura se identifican triángulos y relaciones como la ley del coseno; `atan2` conserva el cuadrante al convertir componentes en ángulos. La geometría es una guía para construir y entender las ecuaciones, no una receta que se aplique sin cambios a cualquier brazo. Cada candidata se vuelve a evaluar con el MCD.

#### Ejemplo base: brazo plano 2R

Para dos eslabones de longitudes $l_1,l_2$ y un objetivo de posición $(x,y)$, la distancia al objetivo es $r=\sqrt{x^2+y^2}$. Aplicando la ley del coseno al triángulo formado por los dos eslabones y $r$:

$$
c_2=\frac{x^2+y^2-l_1^2-l_2^2}{2l_1l_2}.
$$

Si $|c_2|\leq1$, hay una o dos ramas según la postura:

$$
q_2=\pm\arccos(c_2),\qquad
q_1=\mathrm{atan2}(y,x)-\mathrm{atan2}(l_2\sin q_2,l_1+l_2\cos q_2).
$$

El signo de $q_2$ da las dos posturas del codo. Si $|c_2|>1$, la posición queda fuera del espacio de trabajo geométrico. En el borde externo las dos ramas se juntan con el brazo extendido; en el borde interno pueden juntarse con los eslabones plegados. En esas posturas límite cambia el rango local del Jacobiano. Las cotas articulares pueden eliminar una rama aunque el objetivo esté dentro del espacio geométrico.

![Dos ramas geométricas de un brazo plano 2R que alcanzan el mismo objetivo](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/3-MCI/brazo-plano-2r-ramas.svg)

#### Cómo cambia el problema entre los tres robots

**SCARA RRP.** El MCD de esta wiki tiene dos eslabones horizontales de $l_1=l_2=0.250\,\mathrm{m}$, dos articulaciones revolutas y una prismática positiva hacia abajo. En el marco definido por el MCD:

$$
x=l_1\cos q_1+l_2\cos(q_1+q_2),\qquad
y=l_1\sin q_1+l_2\sin(q_1+q_2),\qquad
z=z_0-s_3,\qquad
yaw=q_1+q_2+\psi_0.
$$

$z_0$ y $\psi_0$ representan offsets fijos del marco de base o de herramienta; para la tabla didáctica sin esos offsets, valen cero. La inclinación roll y pitch también queda fijada por los marcos del modelo. Primero se calculan las dos ramas posibles de $(q_1,q_2)$ desde $(x,y)$, luego $s_3$ desde $z$, y finalmente se comprueba que yaw, roll y pitch coincidan con la orientación pedida. Una posición alcanzable en X, Y y Z puede no ser una pose completa alcanzable si la orientación deseada contradice esta relación.

El Jacobiano geométrico del SCARA tiene seis filas y tres columnas. Las filas de velocidad angular alrededor de X e Y son cero porque esas articulaciones no producen esas rotaciones; la fila angular Z relaciona $q_1$ y $q_2$. La columna prismática produce movimiento vertical y no velocidad angular. El Jacobiano muestra la respuesta local: no sustituye la comprobación global de la pose objetivo.

El [CSV editable de la solución geométrica del SCARA](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/3-MCI/mci-scara-geometrico.csv) permite cambiar $(x,y,z,roll,pitch,yaw)$ y recalcular sus ramas candidatas; la hoja conserva la restricción de orientación del robot.

**UR5e.** El UR5e **no tiene muñeca esférica**: los ejes de J4, J5 y J6 no concurren en un punto común. Se comprueba con la tabla DH1 de [2.1](Robots-manipuladores#s2-1). El eje de J4 es $z_3$ y el de J6 es $z_5$; con $q_5=0$, los giros DH consecutivos $\alpha_4=+\pi/2$ y $\alpha_5=-\pi/2$ dejan $z_5$ paralelo a $z_3$. Entre ambas rectas queda el desplazamiento $d_5$ sobre $z_4$, perpendicular a ellas, así que su separación es $|d_5|=0.0997\,\mathrm{m}$. Dos ejes paralelos distintos no pueden pasar por el mismo centro de muñeca. Por tanto, no se puede separar su MCI mediante el desacoplamiento clásico posición-centro de muñeca / orientación de muñeca esférica.

##### Qué aporta que varios ejes sean paralelos

Que los ejes de J2, J3 y J4 sean **paralelos** significa que sus vectores directores mantienen la misma dirección, aunque las rectas ocupen posiciones diferentes. No significa que los ejes coincidan ni que se corten en un centro común. En DH1, para ejes con el mismo sentido, esa relación aparece como una torsión $\alpha=0$ entre ejes consecutivos; si la asignación orienta uno al revés, puede aparecer $\pi$. En la tabla de este UR5e, $\alpha_2=\alpha_3=0$.

La consecuencia geométrica es que al girar esas articulaciones los tramos del brazo se mueven en un mismo plano perpendicular a los ejes. En ese plano, cada tramo se puede dibujar como un segmento; la orientación de cada segmento es la suma acumulada de los ángulos articulares que lo preceden. Por eso parte de las ecuaciones del brazo se reduce a sumas de proyecciones seno/coseno de un manipulador plano, en vez de resolver seis ecuaciones espaciales generales a la vez. La solución analítica específica del UR aprovecha esta estructura junto con las ecuaciones de hombro y muñeca para generar ramas.

La forma general de una cadena de segmentos en ese plano es

$$
\mathbf p=\mathbf p_0+\sum_i L_i\begin{bmatrix}\cos\phi_i\\\sin\phi_i\end{bmatrix},\qquad
\phi_i=\phi_{i,0}+\sum_{j\le i}q_j.
$$

En el caso mínimo de dos revolutas paralelas, ambas con eje en $Z$, esta proyección queda

$$
x=L_1\cos q_1+L_2\cos(q_1+q_2),\qquad
y=L_1\sin q_1+L_2\sin(q_1+q_2).
$$

Así, alcanzar $(x,y)$ equivale a cerrar un triángulo de lados $L_1$, $L_2$ y $\sqrt{x^2+y^2}$. La ley del coseno despeja $q_2$ y produce las ramas de codo; después, $q_1$ se obtiene orientando el primer eslabón hacia la posición objetivo. En el UR5e se aprovecha la misma planaridad en los tres ejes J2–J4, pero con longitudes, offsets y marcos propios. La figura 2R enlazada en [la sección geométrica](#s3-1) muestra las dos ramas.

En la DH1 del UR5e, que $\alpha_2=\alpha_3=0$ evita inclinar los ejes consecutivos J2–J4. Los valores $a_2=-0.4250\,\mathrm{m}$ y $a_3=-0.3922\,\mathrm{m}$ son las longitudes dirigidas de los dos tramos principales; sus signos dependen de cómo se orientaron los ejes $x$ DH. En la vista planar, estos offsets entran como longitudes y ángulos conocidos, lo que deja relaciones trigonométricas de brazo plano.

La propiedad **simplifica las ecuaciones**, pero no garantiza por sí sola una solución, no elimina singularidades y no desacopla orientación y posición. Tampoco implica una muñeca esférica: la concurrencia requiere que tres rectas de eje compartan un punto; el paralelismo solo establece direcciones iguales. En el UR5e, esta distinción es decisiva: J2–J4 paralelos favorecen la derivación cerrada del brazo, mientras J4–J6 paralelos y separados descartan el desacoplo clásico de muñeca.

![Proyección esquemática del UR5e: los ejes J2, J3 y J4 paralelos confinan los tramos del brazo a un plano; los ejes J4 y J6 son paralelos pero están separados, por lo que no hay centro de muñeca común](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/3-MCI/ur5e-ejes-paralelos-y-muneca.svg)

Esto no impide una solución analítica o geométrica. En el UR5e, la derivación específica de la familia UR aprovecha los ejes J2–J4 paralelos: obtiene primero ramas de hombro y muñeca y reduce el resto a un problema geométrico plano de tres revolutas, tratando aparte las singularidades. La solución debe seguir los offsets, marcos y ceros DH1 del modelo local, y cada candidata se valida con el MCD. La derivación de Hawkins presenta este tipo de solución para UR-5/UR-10; su aplicación al UR5e se comprueba con los parámetros de la tabla usada aquí.

El [CSV editable de la solución analítica del UR5e](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/3-MCI/mci-ur5e-analitico.csv) muestra las ramas y candidatas calculadas al cambiar la pose objetivo.

**Kinova Gen3.** Kinova describe el modelo nominal de siete ejes como una muñeca esférica y proporciona sus parámetros DH. Al comparar la geometría nominal con la cadena del modelo local, los tres últimos ejes se apartan de una concurrencia matemática exacta unos $0.175\,\mathrm{mm}$ (distancia máxima al punto de mínimos cuadrados). Para una demostración con tolerancia submilimétrica se puede usar el desacoplo como aproximación y verificar el residuo completo; si se exige una tolerancia menor, hay que resolver la pose completa sin imponer esa separación. La pose deja una variable redundante: el método geométrico fija/explora una característica adicional de la postura del brazo —en el código se usa la semilla y un paso de mínimo cambio—, coloca el centro y luego resuelve la orientación. Esta desviación del modelo, los límites y las singularidades forman parte del diagnóstico.

La disponibilidad prevista queda resumida así:

| Robot | Analítico-algebraico / geométrico | Restricción que debe explicitarse |
|---|---|---|
| SCARA RRP | Sí: solución de posición 2R y desplazamiento prismático | Roll y pitch fijos; yaw está ligado a $q_1+q_2$; filtrar límites y ramas. |
| UR5e | Sí: solución cerrada por la estructura particular de sus ejes | No suponer muñeca esférica; respetar offsets, singularidades y marcos. |
| Kinova Gen3 | Desacoplo geométrico iterativo del centro y la orientación; la concurrencia del modelo local presenta una desviación submilimétrica | La pose no determina por sí sola una configuración única; la semilla guía la elección redundante y el MCD comprueba el residuo final. |

#### Desacoplamiento cuando existe una muñeca esférica

Una **muñeca esférica** es una disposición en la que los tres ejes revolutos de muñeca concurren en un único punto $W$. Al cambiar esos tres ángulos, el punto $W$ no se traslada: la muñeca solo cambia su orientación alrededor de él. Esta concurrencia, y no el nombre comercial del robot, es la razón matemática por la que se puede separar una pose en dos problemas menores.

El Gen3 sirve como ejemplo de una muñeca esférica nominal. Supongamos, para aislar la construcción geométrica, que la herramienta está rígidamente unida a la muñeca con un desplazamiento de $0.10\,\mathrm{m}$ desde $W$ a lo largo de $+z_E$. Se desea el origen de herramienta en

$$
{}^{0}\mathbf{p}_{E,d}=\begin{bmatrix}0.50&0.10&0.40\end{bmatrix}^{T}\mathrm{m},\quad
{}^{0}\mathbf{R}_{E,d}=R_z(90^\circ).
$$

Con esta orientación, el eje $z_E$ sigue apuntando en $+z_0$, de modo que el vector herramienta-centro expresado en la herramienta es ${}^{E}\mathbf{r}_{W\to E}=[0,0,0.10]^T\,\mathrm{m}$ y, en la base, también apunta en $+z_0$. Por tanto, el centro de muñeca objetivo es

$$
\begin{aligned}
{}^{0}\mathbf{p}_{W} &= {}^{0}\mathbf{p}_{E,d} - {}^{0}\mathbf{R}_{E,d}{}^{E}\mathbf{r}_{W\to E} \\
&= \begin{bmatrix}0.50&0.10&0.40\end{bmatrix}^{T} - R_z(90^\circ)\begin{bmatrix}0&0&0.10\end{bmatrix}^{T} \\
&= \begin{bmatrix}0.50&0.10&0.30\end{bmatrix}^{T}\mathrm{m}.
\end{aligned}
$$

La resta es un punto clave: se rota el offset fijo de la herramienta a la orientación objetivo antes de descontarlo de la posición objetivo. Si el offset no estuviera alineado con $z_E$, una orientación distinta también giraría sus componentes X e Y.

Con ese centro calculado, el desacoplo se realiza en dos etapas:

1. **Resolver la posición del centro de muñeca.** Se buscan configuraciones del brazo que sitúen $W$ en $(0.50,0.10,0.30)\,\mathrm{m}$. En el Gen3 de siete ejes, la posición sola deja varias posturas posibles; se fija o explora un parámetro de redundancia (por ejemplo, una postura del codo) y se descartan candidatas fuera de límites.
2. **Resolver la orientación de muñeca.** Para cada postura del brazo seleccionada se calculan los tres ángulos finales que hacen que la orientación del efector coincida con ${}^{0}R_{E,d}$. Si ${}^{\mathrm{wrist}}R_{E}$ es la rotación fija de la muñeca al marco de herramienta, la orientación que deben producir las juntas de muñeca es

$$
{}^{\mathrm{arm}}R_{\mathrm{wrist},d}=({}^{0}R_{\mathrm{arm}})^{T}{}^{0}R_{E,d}({}^{\mathrm{wrist}}R_{E})^{T}.
$$

Así se incluye explícitamente la orientación fija de la herramienta, además del offset de posición usado en la etapa anterior.

Al final se combinan los ángulos de brazo y muñeca, y se evalúa la cadena completa con el MCD. La verificación debe confirmar posición, orientación, límites y colisiones; el desacoplo construye candidatas, no sustituye estas comprobaciones. La imagen resume tanto la concurrencia necesaria como el cálculo de $W$.

![Desacoplamiento en una muñeca esférica: el offset de herramienta se resta en el marco base para obtener el centro W, luego se resuelven brazo y orientación de muñeca](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/3-MCI/desacoplo-muneca-esferica.svg)

En general, para el vector fijo ${}^{E}\mathbf{r}_{W\to E}$ desde el centro de muñeca al origen de herramienta, expresado en el marco de herramienta:

$$
{}^{0}\mathbf{p}_{W}={}^{0}\mathbf{p}_{E,d}-{}^{0}\mathbf{R}_{E,d}{}^{E}\mathbf{r}_{W\to E}.
$$

Se resuelve primero la posición del centro de muñeca con los joints del brazo; después se resuelve la orientación restante con los joints de muñeca. La concurrencia de ejes es la condición que permite la separación. Si no se cumple, mover la muñeca también desplaza su centro y este procedimiento deja de ser exacto. En el URDF del proyecto se configura la tolerancia de concurrencia por encima de los $0.175\,\mathrm{mm}$ medidos y se acepta el resultado solo si el residuo de pose completa queda dentro de la tolerancia declarada. Por eso el ejemplo se aplica al Gen3 conforme a su geometría nominal, no al UR5e.

Los CSV del desacoplo Gen3 permiten revisar cada parte del cálculo: el [centro de muñeca objetivo](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/3-MCI/mci-gen3-centro-muneca.csv), la [calculadora iterativa editable](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/3-MCI/mci-gen3-desacoplado-iterativo.csv) y el [registro numérico completo de una ejecución](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/3-MCI/mci-gen3-desacoplado-iteraciones.csv). La calculadora aplica diez pasos DLS para colocar el centro y diez para orientar la muñeca, limitando el paso pero sin incorporar límites articulares ni búsqueda lineal. El registro conserva todos los valores intermedios y la búsqueda lineal aplicada por el nodo; usa una semilla distinta de la pose ya resuelta para mostrar actualizaciones no triviales. El generador permite recrear ambos CSV desde los YAML.

#### De la pose solicitada a una configuración seleccionada

El flujo común a todos los métodos es: declarar base, herramienta y pose objetivo; generar una o más candidatas; descartar resultados no reales o fuera de límites; evaluar el MCD y calcular los residuos de posición y orientación; comprobar colisiones cuando el modelo las permita; y seleccionar una candidata con un criterio explícito, como continuidad desde la postura actual. Para una articulación revoluta continua, la distancia angular se calcula teniendo en cuenta la periodicidad. Si ninguna candidata pasa las comprobaciones, el solver informa el estado y el residuo por componente en vez de presentar una aproximación como solución exacta.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Afirmar que todo objetivo tiene solución | Comprueba alcanzabilidad, límites y orientación exigida. |
| Devolver una solución sin indicar error final | Informa error de posición y orientación y el criterio de aceptación. |
| Confundir varias soluciones con error del algoritmo | Evalúa el MCD de cada rama; soluciones distintas pueden producir la misma pose. |
| Forzar una fórmula analítica de un brazo a otro | Deriva la solución para la geometría concreta o usa un método numérico general. |
| Tratar «codo arriba» o «muñeca volteada» como opciones universales | Usa esas etiquetas solo cuando correspondan a la geometría y documenta la convención. |
| Confundir alcanzabilidad geométrica con una solución admisible | Comprueba límites, colisiones y requisitos de la tarea después de resolver la geometría. |
| Aplicar desacoplamiento de muñeca al UR5e o a cualquier cadena | Verifica que los tres ejes se corten en un mismo centro; usa otro despeje si la geometría es distinta. |
| Elegir la rama más cercana solo comparando números de ángulo | Considera periodicidad articular, continuidad desde la postura actual y límites. |

#### 💡 Resumen

El MCI busca configuraciones que reproduzcan una posición o pose objetivo. Puede no haber solución, haber ramas distintas o existir una familia de soluciones. Los métodos algebraicos y geométricos aprovechan la estructura del brazo; la muñeca esférica permite separar posición y orientación solo bajo una condición geométrica concreta. Las soluciones se seleccionan y verifican según la tarea, los límites y el MCD.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [MCD](Robots-manipuladores#a2) | Permite comprobar cada solución propuesta. |
| [Solución numérica](#s3-2) | Aproxima una solución en modelos donde no se usa una fórmula cerrada. |
| [Límites articulares](#s5-4) | Filtra soluciones geométricas que el robot no puede adoptar. |
| [Singularidades](#s5-2) | Afectan a la existencia, unicidad y condicionamiento de soluciones locales. |
| [Colisiones](#s5-5) | Permiten descartar soluciones geométricas que no son utilizables en el entorno. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, cap. 6](https://modernrobotics.northwestern.edu/nu-gm-book-resource/inverse-kinematics-of-open-chains/) | MCI de cadenas abiertas, ramas de solución, ejemplo geométrico 2R y método numérico iterativo. |
| [Kinova Gen3 User Guide, tabla 94](https://www.kinovarobotics.com/uploads/User-Guide-Gen3-R07.pdf) | Geometría DH de los siete ejes y clasificación del Gen3 como robot de muñeca esférica. |
| [Hawkins, solución analítica para UR-5/UR-10](https://repository.gatech.edu/server/api/core/bitstreams/e56759bc-92c8-43df-aa62-0dc47581459d/content) | Ecuaciones geométricas y ramas de la geometría UR; la tabla y los marcos locales deben coincidir con el modelo UR5e usado. |
| [ROS-Industrial, `ur_kin.cpp`](https://github.com/ros-industrial/universal_robot/blob/noetic-devel/ur_kinematics/src/ur_kin.cpp) | Despeje analítico utilizado por la implementación UR5e, adaptado a los parámetros nominales y marcos de esta cadena. |
| [Fernández, Ros y Querol, solución geométrica cerrada para robots con muñeca esférica](https://upcommons.upc.edu/bitstream/handle/2117/381531/2109.12411.pdf?sequence=1) | Extensión de las estrategias geométricas a cadenas redundantes de 7 DoF; el modelo local se trata como muñeca nominal y se valida la pose completa. |
| [Gazebo Sim 8, `Joint::ResetPosition`](https://gazebosim.org/api/sim/8/classgz_1_1sim_1_1Joint.html) | API usada por el adaptador para fijar instantáneamente la posición de un joint durante la simulación. |

#### 🧪 Comparación de métodos en Gazebo

Para cada robot se mantuvo el mismo objetivo cartesiano al comparar los métodos; se seleccionaron las semillas y tolerancias propias de cada solver. Cada candidato se aplicó como un salto instantáneo, sin trayectoria, y se leyó después desde `/joint_states`. Las capturas que siguen muestran una ejecución representativa del método que aprovecha la estructura de cada brazo.

| Robot | Método | Resultado | Error de posición | Error de orientación |
|---|---|---:|---:|---:|
| SCARA RRP | Geométrico | 2 ramas candidatas | $0$ m | $5.55\times10^{-17}$ rad |
| SCARA RRP | Pseudoinversa | 2 iteraciones | $6.24\times10^{-5}$ m | $3.32\times10^{-4}$ rad |
| SCARA RRP | DLS | 6 iteraciones | $1.54\times10^{-5}$ m | $4.49\times10^{-5}$ rad |
| UR5e | Analítico cerrado | 8 ramas candidatas | $2.56\times10^{-7}$ m | $4.26\times10^{-6}$ rad |
| UR5e | Pseudoinversa | 3 iteraciones | $6.22\times10^{-7}$ m | $1.32\times10^{-9}$ rad |
| UR5e | DLS | 8 iteraciones | $9.97\times10^{-5}$ m | $7.86\times10^{-4}$ rad |
| Kinova Gen3 | Desacoplo de muñeca nominal | 2 iteraciones | $3.65\times10^{-6}$ m | $9.35\times10^{-6}$ rad |
| Kinova Gen3 | Pseudoinversa | 9 iteraciones | $6.52\times10^{-5}$ m | $1.64\times10^{-4}$ rad |
| Kinova Gen3 | DLS | 10 iteraciones | $6.70\times10^{-5}$ m | $4.80\times10^{-4}$ rad |

Para seguir los cálculos iterativos, están disponibles las hojas editables de [SCARA con pseudoinversa](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/3-MCI/mci-scara-pinv-iterativo.csv), [SCARA con DLS](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/3-MCI/mci-scara-dls-iterativo.csv), [UR5e con pseudoinversa](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/3-MCI/mci-ur5e-pinv-iterativo.csv), [UR5e con DLS](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/3-MCI/mci-ur5e-dls-iterativo.csv), [Gen3 con pseudoinversa](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/3-MCI/mci-gen3-pinv-iterativo.csv) y [Gen3 con DLS](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/3-MCI/mci-gen3-dls-iterativo.csv). Cada hoja desarrolla ocho actualizaciones y expone la FK, el error, el Jacobiano, el incremento articular y la configuración siguiente; se pueden editar los seis componentes del objetivo. La hoja de pseudoinversa usa ecuaciones normales (en el Gen3 redundante, en el espacio de tarea), por lo que presupone rango completo y puede condicionarse mal cerca de singularidades. DLS permite editar el amortiguamiento $\lambda$. Estas hojas didácticas no aplican límites articulares ni búsqueda lineal.

Los métodos **no producen necesariamente los mismos valores articulares ni los mismos residuos**, aunque resuelvan la misma pose. En cada robot, las diferencias vienen de las ramas seleccionadas, la semilla, la estrategia de cálculo y las tolerancias. La comparación se hace sobre la pose alcanzada: las nueve ejecuciones terminaron dentro de las tolerancias configuradas y el nodo confirmó esos residuos a partir de `/joint_states`. Los valores de la tabla son las medidas del estado publicado por Gazebo, no solo el residuo interno del solver. Esto no establece una clasificación universal por iteraciones: cada iteración tiene un coste diferente y el resultado depende del condicionamiento y de la tolerancia. Los YAML alternativos permiten repetir la comparación cambiando `config` en el launch.

#### 🔧 Recursos prácticos realizados

![Captura de Gazebo del SCARA RRP con MCI geométrico](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/3-MCI/scara-rrp-mci-geometrico.png)

![Captura de Gazebo del UR5e con MCI analítico y codo arriba](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/3-MCI/ur5e-mci-analitico.png)

![Captura de Gazebo del Kinova Gen3 con desacoplo aproximado de muñeca](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/3-MCI/kinova-gen3-mci-desacoplado.png)

### <a id="s3-2"></a>3.2. Solución numérica genérica

Los métodos numéricos iterativos sirven cuando no se dispone de una fórmula cerrada apropiada o cuando se quiere una misma estructura de solver para varios robots. Parten de una configuración inicial, calculan el MCD y el Jacobiano, estiman un cambio articular que reduzca el error y repiten. La solución depende de la semilla y de las restricciones; una sola ejecución no enumera todas las ramas.

#### Error de pose y compatibilidad de marcos

Sea $T(q)=\begin{bmatrix}R(q)&p(q)\\0&1\end{bmatrix}$ el MCD de la base al punto de herramienta y $T_d=\begin{bmatrix}R_d&p_d\\0&1\end{bmatrix}$ el objetivo, expresado en la misma base. El vector de error de tarea puede organizarse como

$$
e(q)=\begin{bmatrix}p_d-p(q)\\ \mathrm{Log}\left(R_dR(q)^T\right)^\vee\end{bmatrix}.
$$

La primera parte es el error de posición en metros. La segunda es el vector de rotación que lleva la orientación actual a la deseada, expresado en el marco base y en radianes. El operador $\mathrm{Log}(R)^\vee$ convierte una rotación relativa en su vector eje-ángulo. Para errores pequeños, este vector es compatible con el Jacobiano geométrico de [4.1](#s4-1): sus tres primeras filas dan la velocidad del mismo punto de herramienta y las tres últimas su velocidad angular, ambas expresadas en la base.

No se deben mezclar un error en el marco de herramienta con un Jacobiano en la base, ni restar directamente dos ternas roll-pitch-yaw y tratarlas como velocidad angular. Cuando se utilice una representación analítica de orientación, habrá que convertirla a sus tasas con la relación de esa parametrización y considerar sus singularidades.

Las componentes de $e$ tienen unidades distintas. Se informan por separado los errores lineal y angular y se aplican tolerancias independientes. Si el algoritmo minimiza un único residuo ponderado $W e$, la escala de posición frente a orientación debe declararse: cambiar esa escala puede cambiar el compromiso entre ambas partes sin cambiar el robot.

#### Paso con pseudoinversa

La linealización local aproxima el residuo después de un pequeño cambio articular mediante $e(q+\Delta q)\approx e(q)-J(q)\Delta q$. Una elección de paso es

$$
\Delta q=J(q)^+e(q),\qquad q_{k+1}=q_k+\alpha\Delta q,
$$

donde $J^+$ es la pseudoinversa de Moore–Penrose y $0<\alpha\leq1$ limita el tamaño de la actualización. Para una tarea consistente, la pseudoinversa da el cambio de norma mínima entre los que resuelven la ecuación linealizada; si el objetivo instantáneo no pertenece al espacio columna de $J$, produce el cambio de mínimos cuadrados que reduce el residuo local.

La pseudoinversa no es una inversa ordinaria aplicable solo a matrices cuadradas. Se puede calcular mediante SVD, $J=U\Sigma V^T$, invirtiendo los valores singulares retenidos según una tolerancia. Cerca de una singularidad, un valor singular pequeño puede convertir un error moderado en un cambio articular grande; el umbral de truncado modifica el resultado y debe registrarse.

#### Paso con mínimos cuadrados amortiguados

Los mínimos cuadrados amortiguados (DLS) regularizan el paso: además de reducir el error de tarea, penalizan cambios articulares excesivos. Con una ponderación $W$ del error y una escala articular $D$:

$$
\Delta q=\arg\min_{\delta q}\left(\|W(J\delta q-e)\|^2+\lambda^2\|D\delta q\|^2\right),
$$

cuya solución, si las matrices se manejan con la formulación apropiada, puede escribirse como

$$
\Delta q=(J^TW^TWJ+\lambda^2D^TD)^{-1}J^TW^TWe.
$$

Para $W=I$ y $D=I$, el filtro singular de DLS es $\sigma_i/(\sigma_i^2+\lambda^2)$; a diferencia de $1/\sigma_i$, se mantiene acotado cuando $\sigma_i$ se aproxima a cero. Un $\lambda$ mayor reduce los pasos inestables, pero también puede frenar la convergencia y dejar más error residual. DLS mejora la robustez local; no convierte un objetivo imposible en alcanzable ni garantiza convergencia global.

| Método | Ventaja | Límite que se debe observar |
|---|---|---|
| Pseudoinversa | Paso de mínimos cuadrados; en una tarea redundante selecciona el cambio de norma mínima. | Puede amplificar el ruido y producir pasos grandes cerca de singularidades; el truncado SVD también afecta el paso. |
| Mínimos cuadrados amortiguados | Limita la ganancia asociada a valores singulares pequeños y controla el tamaño del paso. | Introduce un compromiso entre precisión de tarea y magnitud del movimiento; depende de $\lambda$ y de las escalas. |

Las hojas CSV siguientes permiten comparar las iteraciones de ambos métodos para los tres robots: [SCARA pseudoinversa](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/3-MCI/mci-scara-pinv-iterativo.csv), [SCARA DLS](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/3-MCI/mci-scara-dls-iterativo.csv), [UR5e pseudoinversa](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/3-MCI/mci-ur5e-pinv-iterativo.csv), [UR5e DLS](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/3-MCI/mci-ur5e-dls-iterativo.csv), [Gen3 pseudoinversa](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/3-MCI/mci-gen3-pinv-iterativo.csv) y [Gen3 DLS](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/3-MCI/mci-gen3-dls-iterativo.csv). Sus entradas de pose son editables; cada tabla expone ocho pasos con FK, error, Jacobiano, incremento y nueva configuración.

#### Límites articulares, paso y redundancia

La actualización debe respetar el intervalo permitido de cada articulación. Para articulaciones con límites, se puede restringir $\Delta q$ al intervalo que no cruce los límites, resolver el paso como mínimos cuadrados con cotas o probar un paso más corto. Recortar cada ángulo al límite después de actualizarlo puede cambiar la dirección calculada y hacer que el error aumente; siempre se debe volver a evaluar el MCD. Para joints continuos, se compara la distancia angular considerando periodicidad.

En el Gen3, la pseudoinversa escoge localmente el paso articular de norma mínima, pero ese criterio no es lo mismo que evitar límites, colisiones o una singularidad futura. Una solución analítica parametrizada puede explorar la familia de posturas; en el método numérico se pueden usar distintas semillas y criterios explícitos. No se añadirá una tarea secundaria en espacio nulo en este ejemplo básico, pues eso cambiaría el problema comparado.

#### Iteración, parada y diagnóstico

Una implementación repetible sigue este ciclo:

1. Recibir el objetivo, marco, herramienta, configuración semilla y método numérico.
2. Calcular el MCD y obtener por separado los residuos de posición y orientación.
3. Declarar éxito si ambos residuos cumplen sus tolerancias y la configuración pasa los límites y comprobaciones acordados.
4. Si no hay éxito, calcular el Jacobiano compatible con el residuo y resolver el paso con pseudoinversa o DLS.
5. Limitar el paso, aplicar la política de límites y aceptar la actualización solo si el residuo mejora o la regla de búsqueda lo permite.
6. Detenerse también por máximo de iteraciones, paso demasiado pequeño sin progreso, datos inválidos o restricción activa; devolver estado y causa.

Un objetivo fuera del espacio alcanzable puede provocar que el error se estanque; que el algoritmo se estanque no basta para demostrarlo. Los diagnósticos distinguirán convergencia dentro de tolerancia, mejor aproximación sin alcanzar tolerancia, objetivo geométricamente incompatible cuando exista una prueba, límite o colisión, singularidad/mal condicionamiento y fallo numérico. Para comparar métodos se usarán los mismos objetivos, semillas, marcos, tolerancias, límites y pruebas MCD; se reportarán iteraciones, errores, configuración final y estado.

#### Ejemplo numérico paso a paso: una iteración del UR5e

Usaremos la cadena DH1 del UR5e y el orden articular `[shoulder_pan, shoulder_lift, elbow, wrist_1, wrist_2, wrist_3]`. Para construir un objetivo conocido, evaluamos el MCD en la configuración de referencia

$$
q_{ref}=[0.2,-0.5,0.8,-0.4,0.6,0.3]^T\;\mathrm{rad}.
$$

El solver recibe únicamente la pose resultante: $p_d=[0.754535,0.372838,0.156765]^T\,\mathrm{m}$ y $(roll,pitch,yaw)=(1.513040,-0.217028,2.756374)\,\mathrm{rad}$. Partimos de la semilla

$$
q_0=[0.1,-0.4,0.8,-0.4,0.8,0.3]^T\;\mathrm{rad},
$$

cuyo MCD da $p(q_0)=[0.799787,0.283956,0.075573]^T\,\mathrm{m}$ y $(roll,pitch,yaw)=(1.570796,-0.300000,2.441593)\,\mathrm{rad}$. El error se construye con diferencia de posición y logaritmo de la rotación relativa, no restando los ángulos de Euler:

$$
e(q_0)=\begin{bmatrix}p_d-p(q_0)\\ \mathrm{Log}(R_dR(q_0)^T)^\vee\end{bmatrix}
=\begin{bmatrix}-0.045252\\ 0.088882\\ 0.081192\\ 0.005017\\ -0.100250\\ 0.299749\end{bmatrix},
$$

con magnitudes $\|e_p\|=0.128608\,\mathrm{m}$ y $\|e_R\|=0.316109\,\mathrm{rad}$. El Jacobiano geométrico del apartado [4.1](#s4-1), evaluado en $q_0$, expresa $[v,\omega]$ en la base. Para dar a la orientación la escala seleccionada por el YAML ($s_R=0.25$), definimos $W=\mathrm{diag}(1,1,1,s_R,s_R,s_R)$, $J_w=WJ(q_0)$ y $e_w=We(q_0)$:

$$
J_{w,1:3}\approx\begin{bmatrix}
-0.28396&-0.08649&-0.25117\\
 0.79979&-0.00868&-0.02520\\
 0&-0.82414&-0.43269\\
 0&-0.02496&-0.02496\\
 0& 0.24875& 0.24875\\
 0.25&0&0
\end{bmatrix},\qquad
J_{w,4:6}\approx\begin{bmatrix}
-0.09920& 0.07618&0\\
-0.00995&-0.06416&0\\
-0.07145&0&0\\
-0.02496&0&0.16105\\
 0.24875&0&0.19121\\
 0&-0.25&0
\end{bmatrix}.
$$

Las columnas de $J_{w,1:3}$ corresponden a hombro, elevación y codo; las de $J_{w,4:6}$, a muñeca 1, 2 y 3. El error ponderado es

$$
e_w\approx\begin{bmatrix}-0.045252\\ 0.088882\\ 0.081192\\ 0.001254\\ -0.025063\\ 0.074937\end{bmatrix}.
$$

Ahora resolvemos el paso. La pseudoinversa truncada por SVD usa $\Delta q=J_w^+e_w$. DLS usa $\Delta q=(J_w^TJ_w+\lambda^2I)^{-1}J_w^Te_w$, con amortiguamiento $\lambda=0.05$. En esta iteración ningún paso supera $0.25\,\mathrm{rad}$, así que el límite no lo recorta y la búsqueda lineal acepta $\alpha=1$:

| Método | $\Delta q$ (rad) | $q_1=q_0+\Delta q$ (rad) |
|---|---|---|
| Pseudoinversa | $[0.095045,-0.131835,0.068800,-0.032343,-0.204705,-0.006993]^T$ | $[0.195045,-0.531835,0.868800,-0.432343,0.595295,0.293007]^T$ |
| DLS | $[0.096560,-0.124993,0.054212,-0.018427,-0.196709,-0.010858]^T$ | $[0.196560,-0.524993,0.854212,-0.418427,0.603291,0.289142]^T$ |

El paso del Jacobiano es una aproximación local, por lo que después de actualizar volvemos a evaluar el MCD exacto. En esta primera actualización la pseudoinversa deja $0.011818\,\mathrm{m}$ y $0.004574\,\mathrm{rad}$; DLS deja $0.009534\,\mathrm{m}$ y $0.009505\,\mathrm{rad}$. DLS reduce el error lineal algo más en este paso, pero deja más error angular por la regularización. El proceso repite cálculo de error, Jacobiano, incremento y MCD hasta cumplir **ambas** tolerancias: $10^{-4}\,\mathrm{m}$ y $10^{-3}\,\mathrm{rad}$. Con esta semilla y parámetros, la pseudoinversa converge en 3 iteraciones y DLS en 4; sus residuos finales son, respectivamente, $(6.22\times10^{-7}\,\mathrm{m},1.32\times10^{-9}\,\mathrm{rad})$ y $(5.29\times10^{-5}\,\mathrm{m},3.75\times10^{-4}\,\mathrm{rad})$. El número de iteraciones depende de semilla, escala, amortiguamiento, paso y tolerancias.

#### Integración práctica implementada

El workspace de este apartado separa las ecuaciones MCI de la escena de Gazebo. Un YAML elige robot, método y objetivo de seis componentes; también declara la semilla y los parámetros numéricos. El nodo usa modelos DH1 explícitos que ya están definidos en el paquete: no extrae ni deriva el MCI desde el URDF. Los métodos geométrico y analítico devuelven candidatas; los iterativos devuelven configuración final, residuos, iteraciones y diagnóstico. Tras enviar las juntas al sistema de salto instantáneo, el nodo lee `/joint_states`, evalúa la FK DH1 de la postura aplicada y calcula los errores de posición y orientación respecto al objetivo. El código se encuentra en el paquete ROS 2 [`manipulator_mci`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/tree/main/Ejercicios/3-MCI/Gazebo/src/manipulator_mci); el salto de juntas lo aplica [`manipulator_gz_teleport`](https://github.com/IvanCS-Chenfu/Manipulator-Robot/tree/main/Ejercicios/3-MCI/Gazebo/src/manipulator_gz_teleport).

| Componente | Responsabilidad |
|---|---|
| `manipulator_mci` | Nodo ROS 2 que lee el objetivo y selecciona el solver mediante YAML; normaliza candidatas y diagnósticos. |
| Solvers | Implementan SCARA geométrico, UR5e analítico, desacoplo nominal de muñeca Gen3, pseudoinversa y DLS. Los métodos genéricos están disponibles para los tres brazos. |
| Verificador común | Calcula la FK completa, errores lineal y angular y cumplimiento de tolerancias y límites antes de informar éxito. |
| `manipulator_gz_teleport` | Sistema Gazebo que aplica la configuración elegida como salto instantáneo y la mantiene mientras se obtiene una captura; no produce trayectoria. |

La comparación conserva el mismo objetivo cartesiano para los tres métodos de cada brazo; los métodos iterativos pueden partir de semillas distintas y sus tolerancias quedan declaradas en sus YAML. La tabla de 3.1 informa iteraciones y residuos de pose, y las capturas muestran la postura final del método geométrico, analítico o desacoplado de cada robot.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Tratar roll-pitch-yaw como la velocidad angular del Jacobiano geométrico | Calcula la diferencia de rotaciones y expresa el error en el mismo marco que el Jacobiano. |
| Mezclar metros y radianes en una norma sin escala | Declara pesos y tolerancias lineales/angular por separado. |
| Aplicar la inversa ordinaria cerca de rango deficiente | Usa pseudoinversa con regla SVD o DLS y limita el paso. |
| Afirmar que DLS siempre alcanza el objetivo | Comprueba residuos después de cada paso; la regularización puede dejar error residual. |
| Recortar articulaciones a límites después de cualquier paso | Incorpora cotas o reduce el paso; vuelve a evaluar el MCD tras actualizar. |
| Declarar inalcanzable un objetivo porque una semilla no converge | Prueba otras semillas o un método analítico y separa la prueba geométrica del fallo iterativo. |
| Declarar éxito porque el algoritmo terminó | Exige tolerancias, estado de convergencia y cumplimiento de restricciones. |

#### 💡 Resumen

La MCI numérica combina MCD, error de pose y Jacobiano para iterar hacia un objetivo. La pseudoinversa usa el cambio de norma mínima para resolver el problema linealizado; DLS limita los pasos asociados a singularidades a cambio de precisión. Ambos dependen de la semilla, escalas, límites, tolerancias y criterio de parada, y deben informar un diagnóstico verificable.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [Jacobiano](#s4-1) | Proporciona la relación local entre cambio articular y twist del efector, bajo una convención de marco y orden compatible. |
| [Singularidades](#s5-2) | Explican por qué un paso puede volverse grande o estar mal condicionado. |
| [Pinocchio](Interaccion-y-validacion#s12-1) | Permitirá comparar resultados cinemáticos con otra implementación. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, cap. 6.2](https://modernrobotics.northwestern.edu/nu-gm-book-resource/6-2-numerical-inverse-kinematics-part-1-of-2/) | Newton-Raphson, pseudoinversa, soluciones de norma mínima y dependencia de semilla. |
| [Wampler, *Damped Least-Squares Methods*](https://doi.org/10.1109/TSMC.1986.289285) | Regularización del problema inverso cerca de configuraciones mal condicionadas. |
| [Modern Robotics, cap. 5](https://modernrobotics.northwestern.edu/nu-gm-book-resource/velocity-kinematics-and-statics/) | Jacobianos, rango y singularidades que afectan al paso numérico. |

#### 🔧 Recursos prácticos realizados

La gráfica compara pseudoinversa y DLS en tres ensayos del UR5e. En cada ensayo ambos parten de la misma semilla y reciben el mismo objetivo; las líneas discontinuas marcan las tolerancias independientes de posición y orientación. El caso cercano a singularidad comienza con $\sigma_{min}(WJ)=1.39\times10^{-4}$. El objetivo incompatible está fuera del alcance geométrico: los solvers no satisfacen las tolerancias, pero su estancamiento por sí solo no demostraría que el objetivo sea inalcanzable.

![Errores de posición y orientación por iteración para pseudoinversa y DLS en casos alcanzable, incompatible y cercano a una singularidad del UR5e](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/3-MCI/mci-convergencia-pinv-dls.png)

La [tabla de datos de la gráfica](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/3-MCI/mci-convergencia-pinv-dls.csv) conserva cada iteración y el menor valor singular del Jacobiano ponderado. El [script que la genera](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/3-MCI/tools/generar_grafica_convergencia.py) repite los parámetros y el algoritmo del paquete `manipulator_mci`.

## <a id="a4"></a>4. Jacobianos

**Pregunta que responde:** ¿cómo se relaciona el movimiento instantáneo de las articulaciones con la velocidad lineal y angular del efector? El Jacobiano es local: depende de la configuración y del marco en el que se expresa.

### 🧠 Mapa del apartado

```mermaid
flowchart LR
    A["4.1 Derivaciones analítica, geométrica y por velocidades"] --> B["4.2 Diferencias finitas y validación"]
    click A "#s4-1" "Ir al Jacobiano"
    click B "#s4-2" "Ir a la validación"
```

### 📚 Fuentes del apartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, cap. 5: Velocity Kinematics and Statics](https://modernrobotics.northwestern.edu/nu-gm-book-resource/velocity-kinematics-and-statics/) | Derivación por diferenciación, Jacobianos de espacio/cuerpo, estática y análisis de singularidades |
| [Cinemática diferencial, UPC](https://sir.upc.edu/projects/kinematics_dynamics_control_practicals/differential_kinematics/index.html) | Construcción geométrica con ejes y comparación entre Jacobiano analítico y geométrico |
| [Pinocchio: kinematic algorithms](https://gepettoweb.laas.fr/doc/stack-of-tasks/pinocchio/master/doxygen-html/md_doc_a-features_f-kinematic.html) | Cálculo de Jacobianos espaciales en marcos locales o del mundo |

### <a id="s4-1"></a>4.1. Tres formas de construir el Jacobiano

El Jacobiano describe cómo cambia localmente la tarea del efector cuando cambian las articulaciones. Para una pose completa, adoptaremos el twist con velocidad lineal primero y angular después, $V=[v^T,\omega^T]^T$, expresado en el marco base. La convención puede variar entre libros y bibliotecas: antes de comparar matrices hay que igualar el marco, el orden de filas, las unidades y el punto cuya velocidad lineal se representa.

$$
V = J_{G}(q)\dot q.
$$

Si la tarea solo especifica posición, el Jacobiano de tarea puede tener tres filas; para una pose rígida completa se usan tres componentes lineales y tres angulares. El número de columnas corresponde a las variables articulares independientes. Hay dos objetos relacionados que conviene distinguir:

- El **Jacobiano analítico** transforma velocidades articulares en tasas de cambio de las coordenadas elegidas para representar la tarea, por ejemplo posición más ángulos de Euler.
- El **Jacobiano geométrico** transforma velocidades articulares en velocidad lineal y velocidad angular físicas, reunidas en un twist.

En un problema plano donde la orientación se representa con un único ángulo, ambas descripciones coinciden en la componente angular. En 3D no se debe asumir que las tasas de roll, pitch y yaw son iguales a las componentes de $\omega$: la relación depende de la orientación. La elección del Jacobiano debe corresponder al error y la velocidad que usará la aplicación.

Los ejemplos del resto de este apartado parten de las tablas y matrices DH1 de [2.1, MCD](Robots-manipuladores#s2-1). En ese apartado se muestra la transformación final completa de cada brazo; las tablas DH1 definen las transformaciones entre joints que componen el producto. Los programas conservan $q$ como variable y calculan $J_{G}(q)$ simbólicamente, sin fijar una postura numérica. Para mantener una comparación común, todas las matrices de estos ejemplos expresan el twist en la base, con las filas ordenadas como $[v_{x},v_{y},v_{z},\omega_{x},\omega_{y},\omega_{z}]$.

#### Diferenciación de la cinemática directa

Si $T(q)$ es la transformación del MCD, se deriva su posición $p(q)$ respecto de cada variable articular. Esto da la parte lineal del Jacobiano. Para obtener la velocidad angular física desde la matriz de rotación $R(q)$, se forma la matriz antisimétrica que resulta de $\frac{\partial R}{\partial q_{i}}R^T$ y se extrae su vector axial:

$$
J_{v,i}=\frac{\partial p}{\partial q_{i}},
\qquad
\left[ J_{\omega,i}\right]_{\times}=\frac{\partial R}{\partial q_{i}}R^T.
$$

Esta vía aplica la regla de la cadena a las matrices del MCD y obtiene $J_{G}(q)$. En las expresiones de orientación la derivada no consiste en derivar una posición: hay que convertir la derivada de $R$ en velocidad angular. Si se eligen coordenadas roll-pitch-yaw, la derivada de esas coordenadas produce el Jacobiano analítico; para compararlo con el geométrico hay que aplicar la relación cinemática de la parametrización y evitar sus singularidades.

Los programas simbólicos calculan primero $J_{v}=\partial p/\partial q$. Para la orientación aprovechan la factorización DH1: al derivar la rotación de un joint, las rotaciones posteriores se cancelan al multiplicar por $R^T$. Así evitan expandir expresiones trigonométricas innecesarias sin sustituir valores articulares.

```python
T, prefijos = cinematica_directa()
p = T[:3, 3]
Jv = p.jacobian(Q)
for i, fila in enumerate(DH):
    if fila[4] == "R":
        R_pre = prefijos[i][:3, :3]
        R_i = transformacion_dh(*fila, Q[i])[:3, :3]
        S_local = R_i.diff(Q[i]) * R_i.T
        S_base = R_pre * S_local * R_pre.T
```

Cada archivo de diferenciación imprime la matriz simbólica completa de su brazo. Las dimensiones muestran las variables de tarea y los grados de libertad:

| Brazo | Matriz obtenida | Código independiente |
|---|---:|---|
| SCARA RRP | $6\times3$, columnas $q_{1},q_{2},s_{3}$ | [Diferenciación del SCARA](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/Python/4-Jacobiano/1-diferenciacion/scara_diferenciacion_analitica.py) |
| UR5e | $6\times6$, columnas $q_{1},\ldots,q_{6}$ | [Diferenciación del UR5e](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/Python/4-Jacobiano/1-diferenciacion/ur5e_diferenciacion_analitica.py) |
| Kinova Gen3 | $6\times7$, columnas $q_{1},\ldots,q_{7}$ | [Diferenciación del Gen3](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/Python/4-Jacobiano/1-diferenciacion/gen3_diferenciacion_analitica.py) |

#### Construcción geométrica desde los ejes articulares

El método geométrico obtiene cada columna desde el eje de movimiento y su posición. Para DH1, antes de aplicar $A_{i}$, el eje del joint $i$ es el eje $z$ del marco anterior. Si $T_{0,i-1}$ es la transformación acumulada hasta ese marco, entonces $z_{i}$ y $o_{i}$ se extraen de su orientación y traslación. Para una revoluta, la columna es $z_{i}\times(p_{E}-o_{i})$ en su bloque lineal y $z_{i}$ en el angular. Para una prismática, la columna lineal sigue al eje y el bloque angular es cero.

$$
J_{G,i}^{R}=\bigl(z_{i}\times(p_{E}-o_{i}),\;z_{i}\bigr),
\qquad
J_{G,i}^{P}=\bigl(\sigma_{i} z_{i},\;0_{3}\bigr),
$$

donde $\sigma_{i}$ representa el sentido en que aumenta la coordenada articular. En el SCARA, $d_{3}=-s_{3}$, por lo que $\sigma_{3}=-1$: si $s_{3}$ crece hacia abajo, su velocidad apunta en sentido opuesto al eje $z_{2}$ elegido para DH1. Omitir ese signo invertiría la columna prismática.

```python
o_i, z_i = T[:3, 3], T[:3, 2]
if tipo == "R":
    columna = Matrix.vstack(z_i.cross(p_efector - o_i), z_i)
else:
    columna = Matrix.vstack(signo * z_i, zeros(3, 1))
```

La tabla resume el resultado generado por cada programa; el archivo imprime todos los términos de $J_{G}(q)$ para el brazo indicado, sin asignar valores a $q$.

| Brazo | Matriz geométrica | Código independiente |
|---|---:|---|
| SCARA RRP | $6\times3$; la columna de $s_{3}$ tiene velocidad lineal $-z_{2}$ | [Método geométrico del SCARA](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/Python/4-Jacobiano/2-geometrico/scara_geometrico.py) |
| UR5e | $6\times6$; seis columnas revolutas | [Método geométrico del UR5e](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/Python/4-Jacobiano/2-geometrico/ur5e_geometrico.py) |
| Kinova Gen3 | $6\times7$; siete columnas revolutas | [Método geométrico del Gen3](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/Python/4-Jacobiano/2-geometrico/gen3_geometrico.py) |

En el brazo plano 2R, las mismas columnas se reducen a $[-y,x,1]^T$ para el primer joint y $[-l_{2}\sin(q_{1}+q_{2}),l_{2}\cos(q_{1}+q_{2}),1]^T$ para el codo. Cada columna responde a «¿qué velocidad del efector produce una velocidad articular unitaria, dejando las demás en cero?».

#### Derivación mediante propagación de velocidades

La propagación sigue las velocidades desde los joints hasta el efector. Cada joint aporta un twist local: para una revoluta es una velocidad angular alrededor de $z_{i}$; para una prismática es una velocidad lineal. La matriz adjunta de la transformación hasta el joint lleva ese twist al marco base. Después se traslada la velocidad lineal desde el origen del joint hasta $p_{E}$:

$$
\omega_{E}=\omega_{i},
\qquad
v_{E}=v_{i}+\omega_{i}\times(p_{E}-o_{i}).
$$

Se repite la operación con una velocidad unitaria por joint. Las contribuciones resultantes forman las columnas de $J_{G}$. La propagación y el método geométrico producen la misma matriz; difieren en cómo transportan y suman las velocidades a lo largo de la cadena, no en la magnitud física calculada.

```python
Ad[:3, :3] = R_0i
Ad[3:, :3] = skew(o_i) * R_0i
Ad[3:, 3:] = R_0i
omega, v_origen = (Ad * S_i)[:3, :], (Ad * S_i)[3:, :]
v_efector = v_origen + omega.cross(p_efector)
columna = Matrix.vstack(v_efector, omega)
```

La adjunta del ejemplo usa el orden interno $[\omega,v]$; antes de apilar columnas, el código lo reordena a la convención de salida $[v,\omega]$. Esta convención debe ser explícita porque otras fuentes colocan primero la velocidad angular o expresan el twist en el marco del efector.

| Brazo | Matriz propagada | Código independiente |
|---|---:|---|
| SCARA RRP | $6\times3$; considera el signo de $s_{3}$ | [Propagación del SCARA](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/Python/4-Jacobiano/3-propagacion-velocidades/scara_propagacion_velocidades.py) |
| UR5e | $6\times6$ | [Propagación del UR5e](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/Python/4-Jacobiano/3-propagacion-velocidades/ur5e_propagacion_velocidades.py) |
| Kinova Gen3 | $6\times7$ | [Propagación del Gen3](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/Python/4-Jacobiano/3-propagacion-velocidades/gen3_propagacion_velocidades.py) |

Los nueve archivos simbólicos mantienen $q$ como variable. Para cada robot, los métodos de diferenciación, geometría y propagación producen el mismo $J_{G}(q)$ y la misma convención; las matrices se imprimen completas al ejecutar cada archivo. El Gen3 da una matriz $6\times7$: puede haber movimientos articulares que no cambien instantáneamente la pose si la matriz tiene rango seis.

#### Matrices Jacobianas simbólicas comunes

Los métodos simbólicos de diferenciación, geometría y propagación producen las mismas matrices geométricas. A continuación se muestra cada entrada de las matrices, con la presentación por componentes utilizada en el MCD. No se fija ninguna configuración articular.

Para los joints revolutos se definen $c_i=\cos(q_i)$ y $s_i=\sin(q_i)$. En el SCARA, $s_3$ es la variable prismática. Los valores geométricos DH se conservan como fracciones exactas. Las filas siguen el orden $[v_x,v_y,v_z,\omega_x,\omega_y,\omega_z]$ y las columnas, el orden de articulaciones que aparece en cada tabla. Los CSV enlazados bajo cada matriz calculan sus entradas con la configuración editable; usan las funciones `SIN` y `COS` para poder importarse en Hojas de cálculo de Google. En su interfaz en español, Google puede mostrar `SIN` como `SENO`.

##### SCARA RRP — Jacobiano simbólico completo

Matriz 6×3; columnas en el orden articular indicado. La tabla usa SVG por celda para conservar el tamaño de lectura y permitir el desplazamiento horizontal.

|  Componente  | &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; $q₁$  | &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; $q₂$  | &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; $s₃$  |
|---|---:|---:|---:|
| v<sub>x</sub> | ![Entrada v<sub>x</sub>, articulación q₁](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Scara_Figura/scara-vx-q1.svg) | ![Entrada v<sub>x</sub>, articulación q₂](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Scara_Figura/scara-vx-q2.svg) | ![Entrada v<sub>x</sub>, articulación s₃](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Scara_Figura/scara-vx-s3.svg) |
| v<sub>y</sub> | ![Entrada v<sub>y</sub>, articulación q₁](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Scara_Figura/scara-vy-q1.svg) | ![Entrada v<sub>y</sub>, articulación q₂](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Scara_Figura/scara-vy-q2.svg) | ![Entrada v<sub>y</sub>, articulación s₃](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Scara_Figura/scara-vy-s3.svg) |
| v<sub>z</sub> | ![Entrada v<sub>z</sub>, articulación q₁](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Scara_Figura/scara-vz-q1.svg) | ![Entrada v<sub>z</sub>, articulación q₂](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Scara_Figura/scara-vz-q2.svg) | ![Entrada v<sub>z</sub>, articulación s₃](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Scara_Figura/scara-vz-s3.svg) |
| ω<sub>x</sub> | ![Entrada ω<sub>x</sub>, articulación q₁](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Scara_Figura/scara-wx-q1.svg) | ![Entrada ω<sub>x</sub>, articulación q₂](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Scara_Figura/scara-wx-q2.svg) | ![Entrada ω<sub>x</sub>, articulación s₃](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Scara_Figura/scara-wx-s3.svg) |
| ω<sub>y</sub> | ![Entrada ω<sub>y</sub>, articulación q₁](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Scara_Figura/scara-wy-q1.svg) | ![Entrada ω<sub>y</sub>, articulación q₂](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Scara_Figura/scara-wy-q2.svg) | ![Entrada ω<sub>y</sub>, articulación s₃](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Scara_Figura/scara-wy-s3.svg) |
| ω<sub>z</sub> | ![Entrada ω<sub>z</sub>, articulación q₁](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Scara_Figura/scara-wz-q1.svg) | ![Entrada ω<sub>z</sub>, articulación q₂](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Scara_Figura/scara-wz-q2.svg) | ![Entrada ω<sub>z</sub>, articulación s₃](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Scara_Figura/scara-wz-s3.svg) |

Descarga el [CSV del Jacobiano del SCARA RRP](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Scara_Figura/jacobiano_scara.csv). Edita las coordenadas articulares para recalcular las entradas numéricas de $J(q)$.

##### UR5e — Jacobiano simbólico completo

Matriz 6×6; columnas en el orden articular indicado. La tabla usa SVG por celda para conservar el tamaño de lectura y permitir el desplazamiento horizontal.

|  Componente  | &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; $q_1$  | &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; $q_2$  | &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; $q_3$  | &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; $q_4$  | &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; $q_5$  | &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp; $q_6$  |
|---|---:|---:|---:|---:|---:|---:|
| v<sub>x</sub> | ![Entrada v<sub>x</sub>, articulación q<sub>1</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-vx-q1.svg) | ![Entrada v<sub>x</sub>, articulación q<sub>2</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-vx-q2.svg) | ![Entrada v<sub>x</sub>, articulación q<sub>3</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-vx-q3.svg) | ![Entrada v<sub>x</sub>, articulación q<sub>4</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-vx-q4.svg) | ![Entrada v<sub>x</sub>, articulación q<sub>5</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-vx-q5.svg) | ![Entrada v<sub>x</sub>, articulación q<sub>6</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-vx-q6.svg) |
| v<sub>y</sub> | ![Entrada v<sub>y</sub>, articulación q<sub>1</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-vy-q1.svg) | ![Entrada v<sub>y</sub>, articulación q<sub>2</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-vy-q2.svg) | ![Entrada v<sub>y</sub>, articulación q<sub>3</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-vy-q3.svg) | ![Entrada v<sub>y</sub>, articulación q<sub>4</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-vy-q4.svg) | ![Entrada v<sub>y</sub>, articulación q<sub>5</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-vy-q5.svg) | ![Entrada v<sub>y</sub>, articulación q<sub>6</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-vy-q6.svg) |
| v<sub>z</sub> | ![Entrada v<sub>z</sub>, articulación q<sub>1</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-vz-q1.svg) | ![Entrada v<sub>z</sub>, articulación q<sub>2</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-vz-q2.svg) | ![Entrada v<sub>z</sub>, articulación q<sub>3</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-vz-q3.svg) | ![Entrada v<sub>z</sub>, articulación q<sub>4</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-vz-q4.svg) | ![Entrada v<sub>z</sub>, articulación q<sub>5</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-vz-q5.svg) | ![Entrada v<sub>z</sub>, articulación q<sub>6</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-vz-q6.svg) |
| ω<sub>x</sub> | ![Entrada ω<sub>x</sub>, articulación q<sub>1</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-wx-q1.svg) | ![Entrada ω<sub>x</sub>, articulación q<sub>2</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-wx-q2.svg) | ![Entrada ω<sub>x</sub>, articulación q<sub>3</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-wx-q3.svg) | ![Entrada ω<sub>x</sub>, articulación q<sub>4</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-wx-q4.svg) | ![Entrada ω<sub>x</sub>, articulación q<sub>5</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-wx-q5.svg) | ![Entrada ω<sub>x</sub>, articulación q<sub>6</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-wx-q6.svg) |
| ω<sub>y</sub> | ![Entrada ω<sub>y</sub>, articulación q<sub>1</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-wy-q1.svg) | ![Entrada ω<sub>y</sub>, articulación q<sub>2</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-wy-q2.svg) | ![Entrada ω<sub>y</sub>, articulación q<sub>3</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-wy-q3.svg) | ![Entrada ω<sub>y</sub>, articulación q<sub>4</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-wy-q4.svg) | ![Entrada ω<sub>y</sub>, articulación q<sub>5</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-wy-q5.svg) | ![Entrada ω<sub>y</sub>, articulación q<sub>6</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-wy-q6.svg) |
| ω<sub>z</sub> | ![Entrada ω<sub>z</sub>, articulación q<sub>1</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-wz-q1.svg) | ![Entrada ω<sub>z</sub>, articulación q<sub>2</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-wz-q2.svg) | ![Entrada ω<sub>z</sub>, articulación q<sub>3</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-wz-q3.svg) | ![Entrada ω<sub>z</sub>, articulación q<sub>4</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-wz-q4.svg) | ![Entrada ω<sub>z</sub>, articulación q<sub>5</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-wz-q5.svg) | ![Entrada ω<sub>z</sub>, articulación q<sub>6</sub>](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/ur5e-wz-q6.svg) |

Descarga el [CSV del Jacobiano del UR5e](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/UR5e_Figura/jacobiano_ur5e.csv). Edita las coordenadas articulares para recalcular las entradas numéricas de $J(q)$.

##### Kinova Gen3 — Jacobiano simbólico completo

Una sola tabla 6×7 reúne las componentes lineales y angulares frente a las siete articulaciones. Por su anchura, se puede desplazar horizontalmente para recorrer las columnas.

| Componente | &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;q₁ | &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;q₂ | &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;q₃ | &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;q₄ | &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;q₅ | &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;q₆ | &nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;&nbsp;q₇ |
|---|---:|---:|---:|---:|---:|---:|---:|
| vₓ | ![Entrada vₓ, articulación q₁](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-vx-q1.svg) | ![Entrada vₓ, articulación q₂](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-vx-q2.svg) | ![Entrada vₓ, articulación q₃](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-vx-q3.svg) | ![Entrada vₓ, articulación q₄](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-vx-q4.svg) | ![Entrada vₓ, articulación q₅](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-vx-q5.svg) | ![Entrada vₓ, articulación q₆](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-vx-q6.svg) | ![Entrada vₓ, articulación q₇](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-vx-q7.svg) |
| vᵧ | ![Entrada vᵧ, articulación q₁](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-vy-q1.svg) | ![Entrada vᵧ, articulación q₂](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-vy-q2.svg) | ![Entrada vᵧ, articulación q₃](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-vy-q3.svg) | ![Entrada vᵧ, articulación q₄](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-vy-q4.svg) | ![Entrada vᵧ, articulación q₅](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-vy-q5.svg) | ![Entrada vᵧ, articulación q₆](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-vy-q6.svg) | ![Entrada vᵧ, articulación q₇](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-vy-q7.svg) |
| v<sub>z</sub> | ![Entrada v_z, articulación q₁](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-vz-q1.svg) | ![Entrada v_z, articulación q₂](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-vz-q2.svg) | ![Entrada v_z, articulación q₃](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-vz-q3.svg) | ![Entrada v_z, articulación q₄](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-vz-q4.svg) | ![Entrada v_z, articulación q₅](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-vz-q5.svg) | ![Entrada v_z, articulación q₆](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-vz-q6.svg) | ![Entrada v_z, articulación q₇](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-vz-q7.svg) |
| ωₓ | ![Entrada ωₓ, articulación q₁](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-wx-q1.svg) | ![Entrada ωₓ, articulación q₂](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-wx-q2.svg) | ![Entrada ωₓ, articulación q₃](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-wx-q3.svg) | ![Entrada ωₓ, articulación q₄](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-wx-q4.svg) | ![Entrada ωₓ, articulación q₅](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-wx-q5.svg) | ![Entrada ωₓ, articulación q₆](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-wx-q6.svg) | ![Entrada ωₓ, articulación q₇](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-wx-q7.svg) |
| ωᵧ | ![Entrada ωᵧ, articulación q₁](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-wy-q1.svg) | ![Entrada ωᵧ, articulación q₂](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-wy-q2.svg) | ![Entrada ωᵧ, articulación q₃](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-wy-q3.svg) | ![Entrada ωᵧ, articulación q₄](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-wy-q4.svg) | ![Entrada ωᵧ, articulación q₅](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-wy-q5.svg) | ![Entrada ωᵧ, articulación q₆](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-wy-q6.svg) | ![Entrada ωᵧ, articulación q₇](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-wy-q7.svg) |
| ω<sub>z</sub> | ![Entrada ω_z, articulación q₁](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-wz-q1.svg) | ![Entrada ω_z, articulación q₂](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-wz-q2.svg) | ![Entrada ω_z, articulación q₃](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-wz-q3.svg) | ![Entrada ω_z, articulación q₄](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-wz-q4.svg) | ![Entrada ω_z, articulación q₅](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-wz-q5.svg) | ![Entrada ω_z, articulación q₆](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-wz-q6.svg) | ![Entrada ω_z, articulación q₇](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/gen3-wz-q7.svg) |

Descarga la [plantilla CSV del Jacobiano del Kinova Gen3](https://raw.githubusercontent.com/IvanCS-Chenfu/Manipulator-Robot/main/Figuras/4-Jacobiano/Gent3_Figura/jacobiano_gen3.csv). La columna `Valor (rad)` contiene una configuración inicial editable; al cambiarla, las fórmulas de la matriz $6\times7$ se recalculan en Hojas de cálculo de Google (Google Sheets). En este modelo el marco final está sobre el eje de la articulación 7, por lo que $J(q)$ no depende de $q_7$.

#### Interpretación y estática

Cada columna indica el twist instantáneo producido por una velocidad unitaria en su articulación. El Jacobiano también relaciona fuerzas y pares por dualidad de potencia. Si $W=[f^T,m^T]^T$ es un wrench expresado en el marco compatible,

$$
\tau = J_{G}^T W.
$$

Esta relación usa el Jacobiano geométrico y un wrench compatible con su convención de twist. No requiere invertir $J$. Si se mezclan marco, orden lineal/angular o punto de referencia, la multiplicación puede dar números sin significado físico.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Mezclar marco de ejes y marco del punto final | Expresa $z_{i}$, $o_{i}$ y $p_{E}$ en el mismo marco antes del producto vectorial. |
| Cambiar el orden lineal/angular sin avisar | Documenta la convención y reordena al cruzar interfaces de software. |
| Usar el Jacobiano como una matriz constante | Recalcula $J(q)$ al cambiar la configuración. |
| Tratar el Jacobiano analítico y el geométrico como intercambiables en 3D | Comprueba qué representa la parte angular y usa la conversión adecuada para la parametrización de orientación. |
| Contar la propagación de velocidades como una matriz distinta | Reconoce que produce el Jacobiano geométrico al reunir las contribuciones de las articulaciones. |
| Invertir $J$ para mapear fuerza a par | Usa $J_{G}^T$ con wrench y marcos compatibles. |
| Ignorar articulaciones prismáticas | Su columna aporta velocidad lineal en su eje y velocidad angular nula. |

#### 💡 Resumen

El Jacobiano puede derivarse diferenciando la cinemática directa o construirse desde la geometría y la propagación de velocidades. Estas últimas dos describen el mismo Jacobiano geométrico desde perspectivas equivalentes. Marco, representación de orientación y orden de componentes determinan qué matriz se está usando.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [MCI numérica](#s3-2) | Usa el Jacobiano para convertir error de tarea en un paso articular. |
| [Singularidades](#s5-2) | Se identifican por pérdida de rango o mal condicionamiento del Jacobiano. |
| [Contacto y fuerzas](Interaccion-y-validacion#s9-1) | Usa $J^T$ para relacionar un wrench externo con pares articulares. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, cap. 5](https://modernrobotics.northwestern.edu/nu-gm-book-resource/velocity-kinematics-and-statics/) | Derivación por diferenciación, Jacobiano geométrico y dualidad estática de fuerzas/pares. |
| [Cinemática diferencial, UPC](https://sir.upc.edu/projects/kinematics_dynamics_control_practicals/differential_kinematics/index.html) | Construcción geométrica y relación entre Jacobiano analítico y geométrico. |
| [Pinocchio: kinematic algorithms](https://gepettoweb.laas.fr/doc/stack-of-tasks/pinocchio/master/doxygen-html/md_doc_a-features_f-kinematic.html) | Convenciones local y global para Jacobianos espaciales. |
| [SymPy: matrices y `Matrix.jacobian`](https://docs.sympy.org/latest/modules/matrices/matrices.html) | Diferenciación simbólica de una función vectorial para obtener su matriz Jacobiana. |

### <a id="s4-2"></a>4.2. Diferencias finitas y validación del Jacobiano

La diferenciación numérica aproxima las columnas del Jacobiano perturbando una articulación y observando cuánto cambia la salida del MCD. No es una cuarta definición de Jacobiano: aproxima numéricamente la derivada de la función elegida. Es útil para validar las derivaciones analítica y geométrica y para sistemas donde solo se puede consultar la cinemática directa.

#### Diferencias hacia delante y centradas

Sea $f(q)$ la salida de tarea usada para el Jacobiano y $e_{i}$ el vector que selecciona la articulación $i$. La diferencia hacia delante aproxima la columna $i$ como

$$
J_{i}(q) \approx \frac{f(q+\varepsilon e_{i})-f(q)}{\varepsilon}.
$$

La diferencia centrada evalúa ambos lados de la configuración y, para una función suave, reduce el error de truncamiento:

$$
J_{i}(q) \approx \frac{f(q+\varepsilon e_{i})-f(q-\varepsilon e_{i})}{2\varepsilon}.
$$

En el ejemplo 2R, $f(q)=[x(q),y(q),\phi(q)]^T$, por lo que se puede comparar cada columna numérica con la matriz obtenida en 4.1. Al restar $\phi$, se toma la diferencia angular principal para evitar un salto artificial al cruzar $-\pi/\pi$. Si se usa el Jacobiano geométrico espacial, la diferencia de posición aproxima la parte lineal. Para su parte angular, se calcula la rotación relativa entre las poses perturbada y original y se expresa como un vector eje-ángulo; no se restan directamente matrices de rotación.

Para una perturbación hacia delante en el marco base, puede escribirse

$$
J_{\omega,i}^{s}(q)\approx
\frac{\phi\left(R(q+\varepsilon e_{i})R(q)^T\right)}{\varepsilon},
$$

donde $\phi(R)$ devuelve el vector de rotación equivalente a $R$. Para una diferencia centrada en el marco base, se usa

$$
J_{\omega,i}^{s}(q)\approx
\frac{\phi\left(R(q+\varepsilon e_{i})R(q-\varepsilon e_{i})^T\right)}{2\varepsilon}.
$$

En el marco del efector cambia el orden de la rotación relativa; debe coincidir con la convención del Jacobiano que se valida.

#### Código de diferencias finitas para los tres brazos

Una transición entre dos configuraciones generales solo mide el movimiento en una dirección articular y permite estimar $J\dot q$, pero no todas las columnas de $J$. Para formar la matriz completa, el programa parte de una configuración $q_{0}$ en $t_{0}$ y repite la medición: en cada ensayo crea un $q_{1}$ que cambia un solo joint. La columna se calcula dividiendo la variación de velocidad del efector por la velocidad de ese joint. Se mantiene así la interpretación temporal de la diferencia y se identifica qué articulación genera cada columna.

En estos ejemplos se usa $t_{0}=0\,s$, $t_{1}=0.1\,s$ y un incremento de $0.001$ por articulación: radianes para las revolutas y metros para la prismática del SCARA. En cada ensayo $i$, $q_{1}^{(i)}=q_{0}+\Delta q_{i} e_{i}$: todas las coordenadas conservan el valor inicial salvo la del joint perturbado. Las configuraciones iniciales son distintas porque cada brazo tiene una geometría y un número de joints diferentes; los programas imprimen $q_{0}$, cada $q_{1}^{(i)}$ y las unidades. Para la parte angular se calcula el logaritmo de la rotación relativa $R_{1}R_{0}^T$, expresado en el marco base.

```python
dt = t1 - t0
for i, delta_q in enumerate(incrementos):
    q1 = q0.copy()
    q1[i] += delta_q
    p1, R1 = pose(q1)
    qdot_i = delta_q / dt
    J[:3, i] = ((p1 - p0) / dt) / qdot_i
    J[3:, i] = (vector_rotacion(R1 @ R0.T) / dt) / qdot_i
```

Cada archivo ejecutable muestra su matriz numérica completa. Con las configuraciones y pasos indicados, los resultados redondeados son:

**SCARA RRP — $q_{0}=[0.35,-0.60,0.08]^T$ rad/m; matriz $6\times3$.** La tercera columna corresponde a $s_{3}$ positivo hacia abajo.

```text
[[-0.024112  0.061730  0.000000]
 [ 0.477059  0.242259  0.000000]
 [ 0.000000  0.000000 -1.000000]
 [ 0.000000  0.000000  0.000000]
 [ 0.000000  0.000000  0.000000]
 [ 1.000000  1.000000  0.000000]]
```

**UR5e — $q_{0}=[0.25,-1.15,1.00,-0.45,0.85,-0.20]^T$ rad; matriz $6\times6$.**

```text
[[ 0.361251 -0.393533 -0.017752  0.038848 -0.071057  0.000000]
 [-0.608911 -0.100485 -0.004533  0.009919  0.059118  0.000000]
 [ 0.000000 -0.679659 -0.505858 -0.118033  0.037095  0.000000]
 [ 0.000000  0.247404  0.247404  0.247404 -0.547089 -0.437500]
 [ 0.000000 -0.968912 -0.968912 -0.968912 -0.139695 -0.792871]
 [ 1.000000  0.000000  0.000000  0.000000 -0.825336  0.424205]]
```

**Kinova Gen3 — $q_{0}=[0.20,-0.50,0.60,0.70,-0.40,0.50,0.30]^T$ rad; matriz $6\times7$.**

```text
[[-0.175850  0.766448 -0.218821  0.348509 -0.024311  0.137877  0.000000]
 [ 0.120162 -0.155367 -0.264001 -0.246338 -0.071090 -0.009579  0.000000]
 [ 0.000000  0.082342 -0.088507 -0.189830 -0.028216 -0.094451  0.000000]
 [ 0.000000  0.198669  0.469869  0.649612 -0.025664  0.302439 -0.479330]
 [ 0.000000  0.980067 -0.095247  0.710439  0.376353  0.885934  0.460239]
 [-1.000000  0.000000 -0.877583  0.270704 -0.926121  0.351641 -0.747277]]
```

En cada robot, estas matrices aproximadas se comparan en el programa con la matriz geométrica evaluada en el mismo $q_{0}$. La mayor diferencia absoluta con el paso escogido es menor que $4\times10^{-4}$ en los tres casos. El error depende de la configuración, del tamaño del paso y de la precisión numérica; el resultado no sustituye la forma simbólica de los tres métodos de 4.1.

Los programas independientes son [SCARA](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/Python/4-Jacobiano/4-diferencias-finitas/scara_diferencias_finitas.py), [UR5e](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/Python/4-Jacobiano/4-diferencias-finitas/ur5e_diferencias_finitas.py) y [Kinova Gen3](https://github.com/IvanCS-Chenfu/Manipulator-Robot/blob/main/Ejercicios/Python/4-Jacobiano/4-diferencias-finitas/gen3_diferencias_finitas.py). Cada uno imprime el Jacobiano completo y el estado usado para calcularlo.

#### Elección del paso y lectura del error

El paso $\varepsilon$ crea un compromiso. Si es grande, el cambio ya no representa bien el comportamiento local; si es demasiado pequeño, la resta de valores casi iguales amplifica el redondeo. La diferencia centrada suele ser más precisa para pasos adecuados, aunque requiere dos evaluaciones por columna. Si una articulación está en un límite y una de las perturbaciones no es admisible, se usa una diferencia unilateral o se elige otra configuración.

Para validar, se compara $J(q)\dot q$ con el cambio de tarea obtenido al avanzar una pequeña cantidad en la dirección $\dot q$. La comparación debe usar el mismo marco, convención angular, punto del efector, orden de componentes y unidades. Repetir con varias configuraciones y varios pasos permite distinguir un error de fórmula de una perturbación mal elegida.

Para una salida de tarea en coordenadas $f(q)$, una comprobación direccional es

$$
V_{FD}(\varepsilon)=\frac{f(q+\varepsilon\dot q)-f(q)}{\varepsilon}.
$$

Se compara con $J_{A}(q)\dot q$.

Esta comprobación en coordenadas de tarea corresponde al Jacobiano analítico $J_{A}$. En los programas de este apartado, que devuelven el Jacobiano geométrico, la diferencia lineal usa $p_{1}-p_{0}$ y la angular usa el vector de la rotación relativa; así se compara con $J_{G}(q)\dot q$ sin tratar los ángulos de Euler como si fueran $\omega$.

En un robot con articulaciones revolutas y prismáticas, el paso de cada coordenada debe respetar sus unidades (radianes o metros); el mismo valor numérico no representa necesariamente una perturbación comparable.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Validar solo la parte lineal y afirmar que todo el Jacobiano es correcto | Prueba también la parte angular con una métrica de orientación consistente. |
| Escoger un único ε | Repite con varios pasos y busca una región estable del error. |
| Perturbar un joint más allá de sus límites y no anotarlo | Valida la derivada local en el dominio permitido o marca el ensayo como inválido. |
| Comparar vectores de marcos distintos | Transporta ambos resultados al mismo marco antes de calcular la diferencia. |
| Restar directamente matrices de rotación o ángulos que envuelven | Calcula una rotación relativa y expresa su incremento con la convención angular acordada. |

#### 💡 Resumen

La diferenciación numérica aproxima cada columna del Jacobiano mediante perturbaciones del MCD. Las diferencias centradas suelen reducir el error de truncamiento, pero el paso, los límites, la orientación y el marco deben tratarse explícitamente.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [Comprobación del MCD](Robots-manipuladores#s2-2) | Asegura que la función de referencia del Jacobiano es fiable. |
| [MCI numérica](#s3-2) | Una MCI iterativa depende de la calidad del Jacobiano. |
| [Singularidades](#s5-2) | El rango y valores singulares también permiten detectar degeneración. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, cap. 5](https://modernrobotics.northwestern.edu/nu-gm-book-resource/velocity-kinematics-and-statics/) | Derivación e interpretación del Jacobiano de manipulador. |
| [SciPy, `differentiate.derivative`](https://docs.scipy.org/doc/scipy/reference/generated/scipy.differentiate.derivative.html) | Diferencias finitas, variación del tamaño de paso, diferencias centrales y pérdida de precisión con pasos no resolubles. |
| [Pinocchio: kinematic algorithms](https://gepettoweb.laas.fr/doc/stack-of-tasks/pinocchio/master/doxygen-html/md_doc_a-features_f-kinematic.html) | Salidas de Jacobianos para comparación independiente. |
| [SymPy: `lambdify`](https://docs.sympy.org/latest/modules/utilities/lambdify.html) | Evaluación numérica con NumPy de la transformación simbólica del MCD. |

**TODO — Gráfica del error frente al paso:** barrer pasos articulares adecuados a las unidades de cada joint y comparar las diferencias hacia delante y centradas con el Jacobiano geométrico de referencia en SCARA RRP, UR5e y Kinova Gen3. Mostrar por separado los errores lineales y angulares para ilustrar el compromiso entre truncamiento y redondeo, y justificar la elección del paso.

## <a id="a5"></a>5. Espacio de trabajo, singularidades, redundancia y restricciones

**Pregunta que responde:** ¿qué poses y movimientos son realmente alcanzables, y cuáles se vuelven difíciles o están prohibidos? La geometría, el rango del Jacobiano, los límites y las colisiones imponen restricciones diferentes.

### 🧠 Mapa del apartado

```mermaid
flowchart LR
    A["5.1 Espacio de trabajo"] --> B["5.2 Singularidades"]
    B --> C["5.3 Redundancia"]
    A --> D["5.4 Límites articulares"]
    D --> E["5.5 Colisiones"]
    B --> E
    click A "#s5-1" "Ir a espacio de trabajo"
    click B "#s5-2" "Ir a singularidades"
    click C "#s5-3" "Ir a redundancia"
    click D "#s5-4" "Ir a límites"
    click E "#s5-5" "Ir a colisiones"
```

### 📚 Fuentes del apartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, cap. 2](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Espacio de configuración, restricciones y espacio de trabajo |
| [Modern Robotics, cap. 5](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Singularidades, rango del Jacobiano y medidas de manipulabilidad |
| [Pinocchio: Main features](https://gepettoweb.laas.fr/doc/stack-of-tasks/pinocchio/devel/doxygen-html/md_doc_a_features_intro.html) | Modelos geométricos y cálculo de colisiones/distancias como capacidad de software |

### <a id="s5-1"></a>5.1. Espacio de trabajo y alcanzabilidad

El **espacio de trabajo** es el conjunto de posiciones —o poses, si también se incluye orientación— que el efector puede alcanzar bajo una definición concreta del robot y sus restricciones. El **espacio de configuración** reúne las configuraciones articulares posibles. El MCD lleva configuraciones a poses; el MCI busca el camino inverso.

#### Dependencia de la geometría y las restricciones

El alcance depende de longitudes, ejes y límites. Una representación geométrica simple suele mostrar solo posiciones; la tarea puede exigir además una orientación, evitar una colisión o mantener ciertas articulaciones lejos de sus límites. Por tanto, no basta con decir que “el punto está dentro del alcance”: hay que especificar qué orientación, configuración y restricciones se exigen.

En un SCARA, la estructura RRP da un patrón de alcance distinto al de un brazo antropomórfico de seis revolutas. Un séptimo eje puede permitir posturas alternativas, pero no garantiza que el volumen alcanzable de posición aumente en todas las direcciones.

#### Muestreo y límites de una visualización

Un muestreo de configuraciones válidas puede producir una nube de puntos del alcance. El resultado depende del muestreo y no demuestra por sí solo la frontera exacta ni que todas las orientaciones sean alcanzables. Una imagen debe etiquetar qué se muestreó y qué no.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Equiparar espacio de posición y espacio de pose | Indica si se exige orientación además de posición. |
| Declarar que una nube muestreada es la frontera exacta | Describe número y método de muestreo y la incertidumbre resultante. |
| Ignorar límites al calcular el alcance | Separa alcance geométrico de alcance admisible bajo límites. |
| Comparar volúmenes de brazos con escalas gráficas distintas | Usa los mismos ejes, unidades y escena de referencia. |

#### 💡 Resumen

El espacio de trabajo depende del modelo y de las restricciones, y puede referirse solo a posiciones o a poses completas. Un muestreo es una aproximación visual, no una prueba de la frontera exacta.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [MCI](#a3) | Resuelve si un objetivo concreto pertenece al alcance admisible. |
| [Singularidades](#s5-2) | Algunas poses alcanzables pueden coincidir con configuraciones degeneradas. |
| [Límites](#s5-4) | Cambian el conjunto de configuraciones válidas y el espacio alcanzable. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, cap. 2.5](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Espacio de tarea, configuración y restricciones. |

#### 🔧 Recursos prácticos realizados

- **TODO — Código:** muestrear configuraciones admisibles y generar puntos de alcance para SCARA, UR5e y Gen3 con la misma escala.
- **TODO — Imagen:** comparar las nubes y distinguir alcance de posición frente a alcance de pose completa.
- **TODO — Vídeo:** mover la herramienta por puntos de la frontera aproximada y mostrar un objetivo inalcanzable.

### <a id="s5-2"></a>5.2. Singularidades y manipulabilidad

Una configuración es singular para una tarea cuando el Jacobiano pierde rango y alguna dirección de velocidad cartesiana no puede producirse de manera instantánea. Cerca de una singularidad, ciertas velocidades de herramienta pueden requerir velocidades articulares muy grandes.

#### Rango y valores singulares

Para una tarea de dimensión $m$, el rango de $J(q)$ indica cuántas direcciones de movimiento instantáneo son independientes. La singularidad se estudia mediante rango o valores singulares; el determinante solo es un criterio aplicable a matrices cuadradas y no detecta adecuadamente todos los casos de un brazo con más o menos variables que la dimensión de tarea.

La **manipulabilidad** resume cómo el Jacobiano transforma una región de velocidades articulares en velocidades del efector. En un caso cuadrado y con métricas definidas, una medida clásica es proporcional a

$$
w(q)=\sqrt{\det(JJ^T)}.
$$

El valor no debe compararse a ciegas: las componentes lineales y angulares tienen unidades distintas, por lo que una escala o métrica de tarea debe declararse. Valores singulares mínimos y número de condición también ayudan a describir el condicionamiento.

#### Consecuencias para el control

Si se aproxima una singularidad siguiendo una referencia cartesiana, el solver puede aumentar la velocidad articular, oscilar o perder seguimiento. Una acción segura puede reducir la velocidad de tarea, modificar la postura redundante o detenerse cuando el margen sea insuficiente. La elección depende de los límites y del controlador.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Usar siempre $|\det J|$ como indicador | Analiza rango/valores singulares y recuerda que J puede no ser cuadrada. |
| Decir que el brazo “se para” en toda singularidad | Identifica qué dirección de tarea pierde capacidad; otras direcciones pueden seguir siendo realizables. |
| Comparar manipulabilidad sin normalizar unidades | Declara una métrica o escala entre orientación y traslación. |
| Resolver una singularidad aumentando ganancias | Comprueba comandos articulares y límites; una ganancia alta no recupera el rango perdido. |

#### 💡 Resumen

La singularidad es una propiedad local del Jacobiano y de la tarea. Se detecta mediante rango o valores singulares; la manipulabilidad permite describir capacidad, pero su valor depende de la métrica usada.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [Jacobianos](#a4) | Proporcionan la matriz cuyo rango se analiza. |
| [MCI numérica](#s3-2) | Puede volverse mal condicionada cerca de singularidades. |
| [Redundancia](#s5-3) | Permite elegir posturas alternativas para alejarse de una singularidad. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, cap. 5.3–5.4](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Singularidades y manipulabilidad de mecanismos robóticos. |
| [Yoshikawa, “Manipulability of Robotic Mechanisms”](https://doi.org/10.1177/027836498500400201) | Medida clásica de manipulabilidad basada en el Jacobiano. |

#### 🔧 Recursos prácticos realizados

- **TODO — Código:** barrer configuraciones, calcular valores singulares y señalar posturas de mal condicionamiento sin depender de determinantes cuadrados.
- **TODO — Gráfica:** comparar menor valor singular y error del solver al acercarse a una singularidad.
- **TODO — Vídeo:** aproximar el brazo a una postura singular y mostrar la pérdida de movimiento o el aumento de velocidad articular requerida.

### <a id="s5-3"></a>5.3. Redundancia y manipuladores de 7DoF

Un manipulador es **redundante respecto a una tarea** cuando tiene más variables articulares independientes que dimensiones de tarea localmente controladas. La redundancia depende de la tarea: un brazo de siete ejes puede ser redundante para controlar solo posición, y puede tener una dimensión redundante para una pose de seis componentes si el Jacobiano alcanza rango seis.

#### Espacio nulo y tareas secundarias

Si $J\dot q=V_d$, una solución diferencial puede escribirse como

$$
\dot q = J^+V_d + (I-J^+J)z,
$$

donde $J^+$ es la pseudoinversa y el segundo término se proyecta en el espacio nulo de la tarea primaria. En el caso ideal no cambia instantáneamente la velocidad de tarea, mientras permite atender un objetivo secundario, por ejemplo alejar una articulación de su límite. Cerca de singularidades o con pseudoinversas aproximadas se requieren cuidados adicionales.

#### Comparación de seis y siete ejes

El UR5e y Gen3 permiten contrastar seis y siete articulaciones revolutas. El séptimo eje no significa “más control cartesiano” en toda configuración: puede ofrecer libertad para elegir postura del codo, evitar límites o mejorar el condicionamiento. El SCARA, con tres variables y una tarea de menor dimensión, ilustra otro tipo de relación entre grados de libertad y tarea.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Definir redundancia contando joints sin especificar tarea | Compara dimensión de tarea y rango local del Jacobiano. |
| Suponer que el movimiento nulo siempre es inocuo | Verifica límites, colisiones, dinámica y variación de la tarea durante pasos finitos. |
| Creer que siete articulaciones implican siete coordenadas cartesianas | Separa variables articulares de dimensiones del espacio de tarea. |
| Dejar que la tarea secundaria desplace la primaria | Usa una proyección y prioridad coherentes, y valida el error primario. |

#### 💡 Resumen

La redundancia ofrece configuraciones alternativas para una misma tarea. El espacio nulo permite expresar objetivos secundarios, pero la prioridad y las restricciones deben verificarse en cada paso.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [Jacobianos](#a4) | El rango y el espacio nulo se calculan a partir de J. |
| [MCI](#a3) | Explica por qué una pose puede corresponder a una familia de soluciones. |
| [Límites y colisiones](#s5-4) | Pueden ser criterios para escoger entre posturas redundantes. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, cap. 5](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Jacobiano, singularidad y grados de libertad de tarea. |
| [Siciliano et al., *Robotics: Modelling, Planning and Control*](https://doi.org/10.1007/978-1-84628-642-1) | Resolución de redundancia y control de manipuladores redundantes. |

#### 🔧 Recursos prácticos realizados

- **TODO — Código:** para Gen3, conservar aproximadamente fija la pose mientras una tarea secundaria centra el codo sin cruzar límites.
- **TODO — Diagrama:** mostrar velocidades primarias y componentes proyectadas en el espacio nulo.
- **TODO — Vídeo:** comparar dos posturas del Gen3 que realizan una pose similar y observar cómo cambia el codo.

### <a id="s5-4"></a>5.4. Límites articulares y restricciones de movimiento

Los límites transforman un problema puramente geométrico en uno de movimiento admisible. Una pose puede ser geométricamente alcanzable y, sin embargo, exigir una articulación fuera de su rango, una velocidad excesiva o un esfuerzo que el modelo declara prohibido.

#### Tipos de límite

- **Posición:** intervalo de configuraciones admisibles para una articulación finita.
- **Velocidad y aceleración:** restringen la rapidez y suavidad del movimiento.
- **Esfuerzo:** limita la orden de par o fuerza permitida en el modelo.
- **Restricciones cartesianas:** acotan posición u orientación de un punto o enlace.

Los límites disponibles dependen de la especificación del brazo y de la tarea. Si se desconoce un límite que el cálculo necesita, no debe suponerse infinito ni inventarse un valor: hay que declarar la hipótesis o limitar el resultado.

#### Incorporación en los cálculos

En MCI, los límites pueden usarse para filtrar soluciones, limitar pasos o formular una optimización. En seguimiento, el planificador o controlador debe comparar referencias y comandos con límites de velocidad, aceleración y esfuerzo. Recortar un valor después de calcularlo puede cambiar la tarea y provocar error; debe medirse y comunicarse.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Tratar un límite ausente como infinito físico | Emite diagnóstico o pide configuración adicional si el cálculo lo necesita. |
| Aplicar solo límites de posición | Revisa también velocidad, aceleración y esfuerzo cuando la tarea los usa. |
| Saturar una orden y asumir que la referencia se cumplió | Calcula el error y registra el periodo de saturación. |
| Rechazar una articulación continua por no tener lower/upper | Usa semántica angular continua o una ventana configurada para esa tarea. |

#### 💡 Resumen

Los límites pueden existir en distintos niveles y cambiar soluciones o movimientos. El algoritmo debe registrar qué límite conoce, cómo lo aplica y qué hace cuando falta.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [Estado y límites](Robots-manipuladores#s1-2) | Introduce unidades y configuración admisible. |
| [Seguimiento de trayectorias](Dinamica-y-control#a8) | Debe respetar las restricciones durante toda la referencia. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Modern Robotics, caps. 2 y 10](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Restricciones de configuración y su relación con movimiento. |

#### 🔧 Recursos prácticos realizados

- **TODO — Código:** comparar soluciones MCI con y sin restricciones, informando qué joint o límite causa cada rechazo.
- **TODO — Tabla:** resumir qué límites articulares y de movimiento exige cada método y cómo se diagnostica un dato desconocido.
- **TODO — Vídeo:** mostrar una referencia saturada por límite y la diferencia entre movimiento ordenado y realizado.

### <a id="s5-5"></a>5.5. Colisiones del manipulador y del entorno

Una configuración puede cumplir los límites articulares y aun así colocar dos enlaces en intersección. Se distinguen **colisiones propias** entre partes del robot y **colisiones externas** con mesa, objeto u obstáculo.

#### Geometría de colisión y configuración segura

La geometría visual sirve para representar el robot; la geometría de colisión se usa para comprobar proximidad o intersección y puede ser una aproximación simplificada. La distancia entre cuerpos aporta más información que una etiqueta binaria cuando hace falta conservar margen.

La comprobación de una configuración solo indica si esa postura está libre de colisión según las geometrías y tolerancias usadas. Una secuencia de puntos libres no garantiza por sí sola que el movimiento continuo entre ellos también esté libre. La planificación de movimientos libres de colisión es distinta del control que sigue una trayectoria ya generada. Esta wiki trata la restricción del manipulador y su validación; el tutorial de herramientas como MoveIt 2 corresponde a la wiki ROS 2.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Usar solo la malla visual como colisión validada | Identifica la geometría de colisión y su simplificación. |
| Comprobar únicamente la posición final | Muestrea o verifica el trayecto completo con margen apropiado. |
| Confundir contacto intencional de agarre con colisión prohibida | Declara pares de contacto permitidos para la tarea. |
| Afirmar seguridad física a partir de colisión geométrica | La geometría no valida fuerzas, flexión, incertidumbre ni integridad del hardware. |

#### 💡 Resumen

Las colisiones dependen de geometrías y pares de cuerpos comprobados. Una configuración libre no hace que cualquier trayectoria hacia ella sea libre ni demuestra seguridad física completa.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [Espacio de trabajo](#s5-1) | El alcance admisible puede excluir poses por obstáculos. |
| [Contacto y agarre](Interaccion-y-validacion#a9) | Un contacto objetivo debe distinguirse de una colisión accidental. |
| [Planificación en MoveIt 2](https://github.com/IvanCS-Chenfu/ROS2/wiki) | La configuración y el uso de herramientas se explicarán en la wiki ROS 2. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Pinocchio: modelos geométricos y colisiones](https://gepettoweb.laas.fr/doc/stack-of-tasks/pinocchio/devel/doxygen-html/md_doc_a_features_intro.html) | Separación de modelo cinemático y modelo geométrico y cálculo de colisiones/distancias. |
| [Modern Robotics, cap. 10](https://modernrobotics.northwestern.edu/nu-gm-book-resource/) | Obstáculos en espacio de configuración y diferencia entre caminos y restricciones. |

#### 🔧 Recursos prácticos realizados

- **TODO — Código:** comprobar colisión propia y con mesa/obstáculo en posturas elegidas y reportar el par de cuerpos implicado.
- **TODO — Imagen:** contrastar geometría visual con geometría de colisión simplificada en un enlace.
- **TODO — Vídeo:** recorrer una configuración libre hacia una colisión y mostrar por qué comprobar solo el punto final no basta.

---

## 🧭 Navegación

- ⬅️ [Robots manipuladores](Robots-manipuladores)
- ➡️ [Dinámica y control](Dinamica-y-control)
- 🏠 [Inicio de esta wiki](Home)
