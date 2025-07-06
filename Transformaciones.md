# Introducción
Primeramente, es necesario saber como moverse en el espacio. Debido a esto, es necesario explicar las matrices de transformación.

## Transformations
No es lo mismo representar un punto desde un sistema de coordenadas que de otro. Cuando se utilice un brazo manipulador, cada una de las articulaciones de dicho brazo será un sistema de coordenadas diferente. El punto al que se quiere llegar con el brazo manipulador no es el mismo visto desde el sistema de coordenadas principal "world" que desde el efector final (pinza, válvula...).

Debido a que para pasar de un sistemas de coordenadas a otro se puede transformar tanto la posición como la orientación, la matriz de transformación será 4x4 y tendrá el siguiente formato:

$$
\begin{bmatrix} 
r_{11} & r_{12} & r_{13} & P_x \\
r_{21} & r_{22} & r_{23} & P_y \\
r_{31} & r_{32} & r_{33} & P_z \\
0 & 0 & 0 & 1 \\
\end{bmatrix}
$$

### Desplazamiento
Imaginemos que desde el sistema de coordenadas inicial tenemos un punto en (el cuarto elemento es debido a que la matriz de transformación es 4x4): 

$$
\begin{bmatrix} 
Px & Py & Pz & 1
\end{bmatrix}
$$

Si queremos mover nuestro sistema de coordenadas a ese punto. Ese punto será visto de la siguiente manera:

$$
\begin{bmatrix} 
0 & 0 & 0 & 1
\end{bmatrix}
$$

Debido a eso, tenemos la siguiente ecuación para obtener la matriz de transformación (eliminamos los elementos relacionados con la rotación).

$$
\begin{bmatrix}
Px & Py & Pz & 1
\end{bmatrix}
\cdot
\begin{bmatrix}
1 & 0 & 0 & a \\
0 & 1 & 0 & b \\
0 & 0 & 1 & c \\
0 & 0 & 0 & 1 \\
\end{bmatrix} =
\begin{bmatrix}
0 & 0 & 0 & 1
\end{bmatrix}
$$

Para obtener las variables obtenemos las siguientes 4 ecuaciones

$P_x \cdot 1 + P_y \cdot 0 + P_z \cdot 0 + 1 \cdot a = 0$
$P_x \cdot 1 + P_y \cdot 0 + P_z \cdot 0 + 1 \cdot a = 0$
$P_x \cdot 1 + P_y \cdot 0 + P_z \cdot 0 + 1 \cdot a = 0$

### Rotation

### Combination


asd $F = ma$
hola

$$
\int_{a}^{b} f(x)\,dx = F(b) - F(a)
$$