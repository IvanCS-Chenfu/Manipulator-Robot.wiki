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

- **TODO — Ejemplos y CSV de dinámica:** resolver un estado numérico común con Euler–Lagrange y Newton–Euler para SCARA, UR5e y Gen3; mostrar las matrices y vectores comparables y permitir cambiar $q$, $\dot q$ y $\ddot q$.
- **TODO — Diagrama:** contrastar el recorrido desde energía de Euler–Lagrange con la propagación de movimientos y fuerzas de Newton–Euler.

### <a id="s6-2"></a>6.2. Matriz de masa y algoritmos de dinámica

La matriz $M(q)$ describe cómo las aceleraciones articulares se relacionan con los pares inerciales. Para una configuración dada es cuadrada de tamaño $n\times n$; en los ejemplos tendrá dimensiones $3\times3$, $6\times6$ y $7\times7$. En un modelo rígido bien formado es simétrica, propiedad útil para detectar errores de cálculo o de transformación de inercias.

#### Formulación y algoritmos

Euler–Lagrange es una formulación energética de las ecuaciones, mientras que Newton–Euler obtiene las mismas relaciones a partir de balances de cuerpo rígido. Ninguna cambia la física descrita; difieren en cómo se organiza el cálculo.

Para distinguir las operaciones se usarán los nombres de sus algoritmos:

| Algoritmo | Entradas principales | Salida | Papel en la comparación |
|---|---|---|---|
| RNEA (Recursive Newton–Euler Algorithm) | $q$, $\dot q$, $\ddot q$, gravedad | $\tau$ | Dinámica inversa; permite aislar gravedad, velocidad y columnas de $M$. |
| CRBA (Composite Rigid Body Algorithm) | $q$ y parámetros inerciales | $M(q)$ | Construye la matriz de masa directamente por composición de cuerpos. |
| ABA (Articulated Body Algorithm) | $q$, $\dot q$, $\tau$, gravedad | $\ddot q$ | Resuelve dinámica directa sin formar e invertir explícitamente toda $M$. |

RNEA y CRBA pueden calcularse por rutas distintas y compararse con los resultados obtenidos por Euler–Lagrange. ABA no produce una matriz: entrega aceleraciones. Su ejemplo numérico se comprobará insertando esas aceleraciones en la ecuación dinámica y verificando que se recupera el par aplicado.

También se puede construir $M$ columna a columna mediante $n$ llamadas a dinámica inversa, imponiendo velocidad y gravedad nulas y una aceleración unitaria cada vez. Para separar el resto de términos se usa una llamada con aceleración nula; el caso en reposo aísla $g$, y restar ese resultado del caso con velocidad no nula aísla el vector $c$. Este procedimiento permite una comparación entrada a entrada sin inventar una matriz de Coriolis única.

#### Lectura y verificación de inercias

El tensor de inercia debe estar referido a un marco y un punto definidos. Si el centro de masa no coincide con el origen del enlace, hay que incluir su transformación. El algoritmo debe validar simetría numérica, valores finitos, unidades y estructura requerida; la plausibilidad física exige más que poder parsear XML.

Para separar errores, se pueden comprobar casos sencillos: una articulación aislada, velocidad cero y aceleración conocida. Después se incrementa la complejidad y se comparan Euler–Lagrange y Newton–Euler con exactamente el mismo modelo, entradas y gravedad.

#### ⚠️ Errores frecuentes

| Error frecuente | Cómo reconocerlo o corregirlo |
|---|---|
| Interpretar el tensor respecto al marco equivocado | Documenta origen y orientación del marco inercial y transforma el tensor cuando corresponda. |
| Tratar RNEA, CRBA y ABA como tres formulaciones físicas | Identifica qué magnitud calcula cada algoritmo y qué formulación organiza sus ecuaciones. |
| Afirmar que ABA calcula una matriz de masa | ABA devuelve aceleraciones; CRBA devuelve $M(q)$. |
| Interpretar una diferencia entre matrices como diferencia entre leyes físicas | Comprueba primero entradas, marcos, unidades, parámetros y tolerancias numéricas. |
| Usar masas estimadas como parámetros calibrados | Etiqueta procedencia y limita las conclusiones de simulación. |
| Mezclar grados, radianes, gramos o milímetros con unidades SI | Normaliza unidades en la entrada y valida magnitudes. |
| Esperar que la matriz de masa sea constante | Evalúa $M(q)$ en varias configuraciones. |
| Comparar algoritmos con distintos vectores de gravedad | Fija el mismo vector, marco y signo antes de comparar. |

#### 💡 Resumen

Euler–Lagrange y Newton–Euler describen la misma dinámica mediante derivaciones diferentes. RNEA, CRBA y ABA calculan pares, matriz de masa y aceleraciones, respectivamente. La comparación debe usar parámetros y entradas comunes y contrastar magnitudes definidas de forma equivalente.

#### 🔗 Contenido relacionado

| Contenido | Relación con este subapartado |
|---|---|
| [Compensación por gravedad](#s7-1) | Es un caso especial del cálculo de pares requeridos. |
| [Control de trayectorias](#a8) | Usará después el modelo para relacionar el movimiento con los pares articulares. |

#### 📚 Bibliografía del subapartado

| Fuente utilizada | Afirmación o concepto respaldado |
|---|---|
| [Roy Featherstone, Spatial Vector and Rigid-Body Dynamics Functions](https://royfeatherstone.org/spatial/v1/documentation.html) | Definición operativa de la dinámica inversa con Newton–Euler, la matriz de masa y la dinámica directa recursiva. |
| [Modern Robotics, 8.5](https://modernrobotics.northwestern.edu/nu-gm-book-resource/8-5-forward-dynamics-of-open-chains/) | Construcción de la matriz de masa a partir de dinámica inversa y resolución de dinámica directa. |

#### 🔧 Recursos prácticos pendientes

- **TODO — Tres CSV calculables:** uno por robot, con celdas de entrada para $q$, $\dot q$, $\ddot q$ y gravedad; presentar bloques de Euler–Lagrange, Newton–Euler/RNEA y resultados comparados para $M$, $c$, $g$ y $\tau$.
- **TODO — Ejemplos numéricos:** desarrollar paso a paso el caso de cada brazo y añadir casos acotados de RNEA, CRBA y ABA que ilustren sus entradas, salidas y relación con la ecuación de movimiento.
- **TODO — Tabla:** enumerar parámetros requeridos por algoritmo, unidad, significado físico y limitaciones de los valores estimados o simplificados.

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
