# Índice
- [1. Introdución](#1-Introducción)
- [2. Transformaciones](#2-Transformaciones)
   - [2.1. Desplazamiento](#21-Desplazamiento)
   - [2.2. Rotaciones](#22-Rotaciones)
   - [2.3. Combinaciones](#23-Combinaciones)
- [3. Representación de la Orientación](#3-Representación-de-la-Orientación)
   - [3.1. Ángulos XYZ](#31-Ángulos-XYZ)
   - [3.2. Ángulos de Euler ZYX](#32-Ángulos-de-Euler-ZYX)

# 1. Introducción
Primeramente, es necesario saber como moverse en el espacio. Debido a esto, es necesario explicar las matrices de transformación.

# 2. Transformaciones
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

## 2.1. Desplazamiento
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

Debido a eso, tenemos la siguiente ecuación para obtener la matriz de transformación ${^{B}P} = {^{B}T_{A}} \cdot {^{A}P}$ (Hay que tener en cuenta que $^{A}T_{B} = {{^{B}T_{A}}^{-1}}$). 

```mermaid
flowchart LR
   A --> aP
   A -- aTb --> B
   B -- bTa --> A
   B --> bP
```

En el diagrama anterior queremos llegar de ${^{B}P}$ a ${^{A}P}$. Debido a eso multiplicamos siguiendo las líneas y obtenemos la ecuación ${^{B}P} = {^{B}T_{A}} \cdot {^{A}P}$

De la matriz de transformación eliminamos los elementos relacionados con la rotación.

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

#### Ejemplo Visual Matlab
Para ello utilizamos la function ```createFRAME(T,'color','etiqueta')``` la cual muestra la transformada en el espacio.

```Matlab
Px = 1;
Py = -0.5;
Pz = 2;

aTb = [1 0 0 Px ; 0 1 0 Py ; 0 0 1 Pz ; 0 0 0 1];


figure();
createFRAME(eye(4),'b','A');
createFRAME(aTb,'r','B');
grid on;
```

<p align="center">
   <img height="300" alt="image" src="https://github.com/user-attachments/assets/5f2f48d7-c194-405f-ac64-a66753635e86" />
</p>

Se puede observar como {B} se mueve ciertas unidades respecto a {A} sin cambiar su orientación.

## 2.2. Rotaciones

En cuanto a la rotación de un sistema de referencia, dejaremos a un lado los elementos de la última columna y utilizaremos los de las tres primeras columnas. Debido a que la explicación de la formación de la matriz de transformación es más compleja (sin dibujos, los senos y cosenos de las matrices son difíciles de entender) se dará directamente las matrices que realizan los 3 giros (un giro por cada eje).

$$
{R_x(\theta)} = 
\begin{bmatrix}
1 & 0 & 0 & 0 \\
0 & cos(\theta) & -sin(\theta) & 0 \\
0 & sin(\theta) & cos(\theta) & 0 \\
0 & 0 & 0 & 1 \\
\end{bmatrix}
$$

$$
{R_y(\theta)} = 
\begin{bmatrix}
cos(\theta) & 0 & sin(\theta) & 0 \\
0 & 1 & 0 & 0 \\
-sin(\theta) & 0 & cos(\theta) & 0 \\
0 & 0 & 0 & 1 \\
\end{bmatrix}
$$

$$
{R_z(\theta)} = 
\begin{bmatrix}
cos(\theta) & -sin(\theta) & 0 & 0 \\
sin(\theta) & cos(\theta) & 0 & 0 \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1 \\
\end{bmatrix}
$$

De las matrices de transformación eliminamos los elementos relacionados con la traslación.

#### Ejemplo Visual Matlab

```Matlab
theta = pi/2;

c = cos(theta);
s = sin(theta);

aTb = [c -s 0 0 ; s c 0 0 ; 0 0 1 0 ; 0 0 0 1];

figure();
createFRAME(eye(4),'b','A');
createFRAME(aTb,'r','B');
grid on;
```

<p align="center">
   <img height="400" alt="image" src="https://github.com/user-attachments/assets/5f5acc32-12ae-4287-a91b-b218917ad529" />
</p>

Se puede observar como {B} gira 90º sobre el eje "Z" respecto a {A} sin cambiar la posición de su origen.

## 2.3. Combinaciones
Una combinación no es más que la ejecución de un movimiento tras otro. Hay que tener en cuenta que el orden en el cual los movimientos se realiza es importante. Tenemos que saber que $${^{A}T_{C}} = {^{A}T_{B}} \cdot {^{B}T_{C}}$$

```mermaid
flowchart LR
   A -- aTb --> B
   B -- bTa --> A
   B -- bTc --> C
   C -- cTb --> B
   A -- aTc --> C
   C -- cTa --> A
```

### 2.3.1. Giro + Desplazamiento

```Matlab
theta = pi/2;
c = cos(theta);
s = sin(theta);

aTb = [c -s 0 0 ; s c 0 0 ; 0 0 1 0 ; 0 0 0 1];

Px = 0;
Py = 5;
Pz = 0;

bTc = [1 0 0 Px ; 0 1 0 Py ; 0 0 1 Pz ; 0 0 0 1];

aTc = aTb * bTc;

figure();
createFRAME(eye(4),'b','A');
createFRAME(aTb,'r','B');
createFRAME(aTc,'g','C');
grid on;
```

<p align="center">
   <img height="400" alt="image" src="https://github.com/user-attachments/assets/a486f08a-aef1-4b62-ac3c-b6ed2f70b036" />
</p>

Se puede observar como para pasar de {A} a {B} se realiza un giro de 90º sobre el eje "Z" y desde el nuevo eje "Y" se desplazan 5 unidades.

### 2.3.2. Desplazamiento + Giro

```Matlab
Px = 0;
Py = 5;
Pz = 0;

aTb = [1 0 0 Px ; 0 1 0 Py ; 0 0 1 Pz ; 0 0 0 1];

theta = pi/2;
c = cos(theta);
s = sin(theta);

bTc = [c -s 0 0 ; s c 0 0 ; 0 0 1 0 ; 0 0 0 1];

aTc = aTb * bTc;

figure();
createFRAME(eye(4),'b','A');
createFRAME(aTb,'r','B');
createFRAME(aTc,'g','C');
grid on;
```

<p align="center">
  <img height="400" alt="image" src="https://github.com/user-attachments/assets/0d0af68a-5ed3-47e0-9fd8-0c45227d8b3e" />
<p>

Se puede observar como primero se realiza el desplazamiento en el eje "Y" y finalmente se realiza el giro de 90º respecto al nuevo eje "Z".

### 2.3.3. Ejes Fijos y Ejes Actuales
Cada vez que se le aplica al sistema una matriz de transformación, se cambian los ejes del mismo. Al combinar distintas transformaciones se debe tener en cuenta si la siguiente transformación se quiere sobre los ejes fijos (ejes principales o del mundo) o sobre los ejes actuales.
Si tras realizar varias transformaciones se quiere mover, por ejemplo, 2 unidades en el eje X del mundo, no es lo mismo que si se quiere mover 2 unidades en el nuevo eje X tras las transformaciones previas.

Cuando la siguiente transformación sea sobre los ejes principales se deberá pre-multiplicar, es decir, se deberá poner dicha matriz de transformación al principio de la lista de multiplicaciones entre matrices de rotación.

$$
T_{fin} = T_{ejes-prin} * T_{i}
$$

Cuando la siguiente transformación sea sobre los ejes actuales, al igual que se ha enseñado en los ejemplos anteriores, se deberá post-multiplicar.

$$
T_{fin} = T_{i} * T_{ejes-act}
$$

```Matlab
Px = 0;
Py = 5;
Pz = 0;

aTb = [1 0 0 Px ; 0 1 0 Py ; 0 0 1 Pz ; 0 0 0 1];

theta = pi/2;
c = cos(theta);
s = sin(theta);

bTc = [c -s 0 0 ; s c 0 0 ; 0 0 1 0 ; 0 0 0 1];


% Post-multiplico para girar sobre ejes actuales
aTc1 = aTb * bTc;

% Pre-multiplico para girar sobre ejes principales
aTc2 = bTc * aTb;

figure();
createFRAME(eye(4),'b','A');
createFRAME(aTb,'r','B');
createFRAME(aTc1,'g','C_act');
createFRAME(aTc2,'g','C_prin');
grid on;
```

Se observa como en el primer ejemplo ${C}$ gira sobre el eje Z actual (Sistema rojo ${B}$) y en el segundo sobre el eje Z del mundo (Sistema azul ${A}$).SS

<p align="center">
   <img weight="400" alt="image" src="https://github.com/user-attachments/assets/a9e37f7c-2ca9-4d6b-8286-ec3322220bc8" />
</p>

# 3. Representación de la Orientación
# 3.1. Ángulos XYZ
# 3.2. Ángulos de Euler ZYX