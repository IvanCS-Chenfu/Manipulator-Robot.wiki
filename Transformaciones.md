# Introducción
Primeramente, es necesario saber como moverse en el espacio. Debido a esto, es necesario explicar las matrices de transformación.

## Transformaciones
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
Si queremos pasar del sistema de coordenadas inicial {A} a un sistema {B} utilizaremos la matriz de transformación $^{A}T_{B}$. Imaginemos que tenemos el siguiente punto visto desde {A} (el "1" final es devido al tamaño 4x4 de la matriz de transformación):

$$
{^{A}P} =
\begin{bmatrix} 
P_x & P_y & P_z & 1
\end{bmatrix}
$$

Si queremos mover nuestro sistema de coordenadas a ese punto (llamemos {B} a este nuevo sistema), ese mismo punto desde {B} será visto de la siguiente manera:

$$
{^{B}P} =
\begin{bmatrix} 
0 & 0 & 0 & 1
\end{bmatrix}
$$

Debido a eso, tenemos la siguiente ecuación para obtener la matriz de transformación ${^{B}P} = {^{B}T_{A}} \cdot {^{A}P}$ (Hay que tener en cuenta que $^{A}T_{B} = {{^{B}T_{A}}^{-1}}$). De la matriz de transformación eliminamos los elementos relacionados con la rotación.

$$
\begin{bmatrix}
0 & 0 & 0 & 1
\end{bmatrix} =
\begin{bmatrix}
1 & 0 & 0 & a \\
0 & 1 & 0 & b \\
0 & 0 & 1 & c \\
0 & 0 & 0 & 1 \\
\end{bmatrix}
\cdot
\begin{bmatrix}
P_x & P_y & P_z & 1
\end{bmatrix}
$$

Para obtener las variables obtenemos las siguientes 3 ecuaciones:

$P_x \cdot 1 + P_y \cdot 0 + P_z \cdot 0 + 1 \cdot a = 0 \Rightarrow a = -P_x$

$P_x \cdot 0 + P_y \cdot 1 + P_z \cdot 0 + 1 \cdot b = 0 \Rightarrow b = -P_y$

$P_x \cdot 0 + P_y \cdot 0 + P_z \cdot 1 + 1 \cdot c = 0 \Rightarrow c = -P_z$

Sabemos ya que:

$$
{^{B}T_{A}} = 
\begin{bmatrix}
1 & 0 & 0 & -P_x \\
0 & 1 & 0 & -P_y \\
0 & 0 & 1 & -P_z \\
0 & 0 & 0 & 1 \\
\end{bmatrix}
\Rightarrow
{^{A}T_{B}} = {{^{B}T_{A}}^{-1}} =
\begin{bmatrix}
1 & 0 & 0 & P_x \\
0 & 1 & 0 & P_y \\
0 & 0 & 1 & P_z \\
0 & 0 & 0 & 1 \\
\end{bmatrix}
$$

Finalmente tenemos que la matriz que desplaza el sistema de coordenadas hacia el punto:

$$
\begin{bmatrix}
P_x & P_y & P_z & 1
\end{bmatrix}
$$

es:

$$
{^{A}T_{B}} =
\begin{bmatrix}
1 & 0 & 0 & P_x \\
0 & 1 & 0 & P_y \\
0 & 0 & 1 & P_z \\
0 & 0 & 0 & 1 \\
\end{bmatrix}
$$

FOTO DE MATLAB

### Rotaciones

### Combinaciones


asd $F = ma$
hola

$$
\int_{a}^{b} f(x)\,dx = F(b) - F(a)
$$