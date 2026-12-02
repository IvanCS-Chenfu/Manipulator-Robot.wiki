# 🦾 Robots manipuladores: modelado, cinemática, dinámica y control

> Aprende desde cero cómo se describe, calcula y controla un brazo robótico, y cómo comprobar que los algoritmos funcionan con modelos distintos.

Esta wiki desarrolla la teoría propia de robots manipuladores y la conecta con un workspace práctico en ROS 2 y simulaciones en Gazebo/RViz2. No es un curso de programación, ROS 2, Gazebo ni métodos matemáticos generales: cuando haga falta uno de esos temas, enlaza a las wikis relacionadas.

La primera versión teórica está aceptada y los recursos se desarrollan de forma incremental. El MCD y el Jacobiano del Trabajo Final se han probado con los tres robots. El apartado 3-MCI cuenta con sus métodos específicos, pseudoinversa y DLS comparados en Gazebo, capturas estáticas y CSV de fórmulas editables para métodos directos, iterativos y el desacoplo del Gen3. El Trabajo Final añade un nodo DLS que deriva el MCI directamente de la cadena URDF, parte de la configuración actual y verifica si Gazebo alcanzó la pose completa o conserva la mejor aproximación.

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

Los recursos prácticos se incorporan por apartado, una vez acordado su diseño. Ya hay herramientas para el MCI, cálculos que leen el URDF, dinámica y gravedad, seguimiento de trayectorias y control de impedancia y fuerza; cada hoja especifica qué cubre cada implementación y cómo se validó. El Trabajo Final calcula MCD DH1/DH2, publica el Jacobiano geométrico y resuelve MCI iterativo DLS desde el URDF. El apartado 3-MCI conserva además métodos analíticos y numéricos propios para los tres brazos.

> [!NOTE]
> **Estado del Trabajo Final:** el MCD, el Jacobiano geométrico y el MCI DLS derivados del URDF se ejecutaron con SCARA RRP, UR5e y Kinova Gen3. UR5e y Gen3 alcanzaron y verificaron sus poses completas desde `/joint_states`; SCARA conservó la mejor postura ante una orientación con roll no realizable e informó el residuo. La comparación con Pinocchio sigue pendiente; los detalles y límites de cada controlador aparecen en sus subapartados.

## 🛠️ Recursos pendientes

- **TODO — Recursos prácticos de apartados pendientes:** completar los ejemplos y recursos concretos aún planificados para comprobación de MCD, error del Jacobiano numérico, espacio de trabajo, singularidades, redundancia, restricciones, colisiones, contacto y agarre, y contraste con Pinocchio. Cada recurso tiene su objetivo y alcance descritos junto al apartado correspondiente.
- **TODO — Vídeos de demostración:** los vídeos que faltan están especificados en sus subapartados; el usuario realizará las grabaciones. Los tres vídeos del MCD del Trabajo Final ya están disponibles.
- **Alcance futuro:** el MCD se puede observar arrastrando los links en Gazebo. Una interfaz para mover las articulaciones mediante comandos no forma parte de esa demostración básica.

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
