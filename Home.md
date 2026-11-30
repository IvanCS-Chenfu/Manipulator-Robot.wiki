# 🦾 Robots manipuladores: modelado, cinemática, dinámica y control

> Aprende desde cero cómo se describe, calcula y controla un brazo robótico, y cómo comprobar que los algoritmos funcionan con modelos distintos.

Esta wiki desarrolla la teoría propia de robots manipuladores y la conecta con un workspace práctico en ROS 2 y simulaciones en Gazebo/RViz2. No es un curso de programación, ROS 2, Gazebo ni métodos matemáticos generales: cuando haga falta uno de esos temas, enlaza a las wikis relacionadas.

La primera versión teórica está aceptada y los recursos se desarrollan de forma incremental. El MCD y el Jacobiano del Trabajo Final se han probado con los tres robots. El apartado 3-MCI ya cuenta con sus métodos específicos, pseudoinversa y DLS comparados en Gazebo, capturas estáticas y CSV de fórmulas editables para métodos directos, iterativos y el desacoplo del Gen3; este último incluye además una traza numérica completa. El nodo usa ecuaciones DH1 fijadas y el MCI derivado automáticamente desde URDF se reserva al Trabajo Final posterior.

## 🎯 Qué aprenderás

Empezarás por entender enlaces, articulaciones y grados de libertad. Después calcularás la pose del efector final, resolverás el problema inverso, estudiarás velocidades y singularidades, y añadirás restricciones y colisiones. Con esa base pasarás al modelo dinámico, compensación por gravedad y seguimiento de referencias. Los últimos bloques explican contacto, agarre, impedancia, fuerza y la comparación con Pinocchio.

El Trabajo Final propone un modelo computacional genérico a partir de URDF y algoritmos propios, sin Pinocchio como motor de cálculo. Su validación prevista usa SCARA RRP, UR5e y Kinova Gen3.

## 🧭 Explorar la wiki

### 🦾 Fundamentos y cinemática

| Hoja | Qué aprenderás | Nivel | Enlace |
|---|---|---|---|
| Robots manipuladores | Estructura del brazo y Modelo Cinemático Directo MCD | Inicial | [Abrir](Robots-manipuladores) |
| Cinemática y restricciones | MCI, Jacobianos, espacio de trabajo, singularidades, redundancia y colisiones | Inicial → avanzado | [Abrir](Cinematica-y-restricciones) |

### ⚙️ Dinámica y control

| Hoja | Qué aprenderás | Nivel | Enlace |
|---|---|---|---|
| Dinámica y control | Ecuación dinámica, compensación por gravedad y seguimiento de trayectorias | Intermedio → avanzado | [Abrir](Dinamica-y-control) |

### 🤝 Interacción y validación

| Hoja | Qué aprenderás | Nivel | Enlace |
|---|---|---|---|
| Interacción y validación | Contacto, agarre, control de impedancia y fuerza, contraste con Pinocchio y Trabajo Final | Intermedio → avanzado | [Abrir](Interaccion-y-validacion) |

## 🧠 Mapa global de conocimiento

```mermaid
flowchart LR
    A["1. Estructura del manipulador"] --> B["2. MCD"]
    B --> C["3. MCI"]
    B --> D["4. Jacobianos"]
    C --> E["5. Espacio de trabajo, singularidades, restricciones"]
    D --> E
    B --> F["6. Modelo dinámico"]
    F --> G["7. Compensación por gravedad"]
    F --> H["8. Seguimiento de trayectorias"]
    C --> H
    D --> H
    E --> H
    H --> I["9. Contacto y agarre"]
    I --> J["10. Impedancia"]
    I --> K["11. Control de fuerza"]
    F --> J
    F --> K
    B --> L["12. Contraste con Pinocchio"]
    D --> L
    F --> L
    G --> M["Trabajo Final"]
    H --> M
    J --> M
    K --> M
    L --> M
    click A "Robots-manipuladores#a1" "Fundamentos"
    click B "Robots-manipuladores#a2" "MCD"
    click C "Cinematica-y-restricciones#a3" "MCI"
    click D "Cinematica-y-restricciones#a4" "Jacobianos"
    click E "Cinematica-y-restricciones#a5" "Análisis y restricciones"
    click F "Dinamica-y-control#a6" "Modelo dinámico"
    click G "Dinamica-y-control#a7" "Gravedad"
    click H "Dinamica-y-control#a8" "Seguimiento"
    click I "Interaccion-y-validacion#a9" "Contacto y agarre"
    click J "Interaccion-y-validacion#a10" "Impedancia"
    click K "Interaccion-y-validacion#a11" "Fuerza"
    click L "Interaccion-y-validacion#a12" "Pinocchio"
    click M "Interaccion-y-validacion#trabajo-final" "Trabajo Final"
```

## 📚 Ruta de lectura

1. [Qué es un robot manipulador y cómo se representa](Robots-manipuladores#a1) — aprende el vocabulario y las variables del brazo.
2. [Modelo Cinemático Directo](Robots-manipuladores#a2) — calcula dónde queda el efector final.
3. [MCI, Jacobianos y restricciones](Cinematica-y-restricciones#a3) — calcula movimientos posibles y reconoce sus límites.
4. [Modelo dinámico y control](Dinamica-y-control#a6) — relaciona movimiento con pares y sigue referencias.
5. [Interacción, validación y Trabajo Final](Interaccion-y-validacion#a9) — usa el brazo para actuar sobre un objeto y valida los cálculos.

## 🧪 Prácticas y Trabajo Final

Se prevé un paquete práctico por apartado, con nodos que permitan observar los cálculos matemáticos sobre los modelos de referencia. El Trabajo Final ya lee la cinemática del URDF, calcula MCD DH1/DH2 y publica el Jacobiano geométrico. Más adelante incorporará el MCI derivado desde el URDF o desde modelos cinemáticos calculados previamente. Mientras tanto, el apartado 3-MCI contiene un nodo ROS 2 que usa las soluciones ya implementadas para los tres robots. Las capacidades de dinámica, control y contraste con Pinocchio se completarán progresivamente.

> [!NOTE]
> **Estado:** el flujo de MCD y el Jacobiano geométrico del Trabajo Final se han ejecutado con SCARA RRP, UR5e y Kinova Gen3. La primera versión teórica está aceptada; el workspace del apartado MCI compiló en ROS 2 Jazzy/Gazebo Harmonic y sus nueve combinaciones robot/método confirmaron la pose desde `/joint_states`. Las calculadoras iterativas de pseudoinversa y DLS están disponibles para los tres robots, junto con una calculadora editable y una traza de referencia para el desacoplo Gen3. La captura analítica del UR5e muestra la rama de codo arriba sin tocar la mesa. La dinámica y la comparación con Pinocchio siguen pendientes.

## 🛠️ Recursos pendientes

- **TODO — Paquetes y códigos:** crear los paquetes de cada apartado y nodos didácticos que muestren cálculos, errores y salidas; cada recurso queda descrito en su subapartado.
- **TODO — Diagramas e imágenes:** preparar ilustraciones propias de marcos, Jacobianos, colisiones, contacto y controles cuando ayuden a observar una relación matemática.
- **TODO — Vídeos de simulación restantes:** están listos los tres vídeos del MCD del Trabajo Final; el usuario grabará las demostraciones de los demás apartados cuando se desarrollen.
- **TODO — Comandos articulares simulados:** el MCD ya se demuestra arrastrando links con el ratón en Gazebo. Una interfaz que mueva los joints mediante comandos queda fuera de este bloque y podrá integrarse en los apartados de control.

## 🔗 Conexiones con otras wikis

| Wiki | Para qué se enlaza |
|---|---|
| [Métodos Matemáticos](https://github.com/IvanCS-Chenfu/M-todos-Matem-ticos/wiki) | Desarrollo general de transformadas, álgebra y generación de trayectorias. Las páginas concretas aún están pendientes de consolidarse. |
| [Programación](https://github.com/IvanCS-Chenfu/Programacion/wiki) | Fundamentos del lenguaje, compilación y depuración de los paquetes. |
| [ROS 2](https://github.com/IvanCS-Chenfu/ROS2/wiki) | Conceptos y procedimientos de paquetes, nodos, interfaces y ejecución. |
| [Gazebo](https://github.com/IvanCS-Chenfu/Gazebo/wiki) | Instalación, mundos, modelos y operación de la simulación. |
| [Controladores](https://github.com/IvanCS-Chenfu/Controladores/wiki) | Fundamentos generales de control que se aplican a los controladores de manipuladores. |

## 🌐 Accesos

- 🏠 [Wiki principal](https://github.com/IvanCS-Chenfu/IvanCS-Chenfu/wiki)
- 💻 [Repositorio Manipulator-Robot](https://github.com/IvanCS-Chenfu/Manipulator-Robot)
- 🧭 [Inicio de esta wiki](Home)
