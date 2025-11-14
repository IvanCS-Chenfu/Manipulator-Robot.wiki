# Índice
- [1. Introducción](#1-Introducción)
- [2. Procedimiento](#2-Procedimiento)
   - [2.1. Posición Muñeca](#21-Posición-Muñeca)
   - [2.2. Base-Muñeca](#22-Base-Muñeca)
   - [2.3. Orientación Muñeca](#23-Orientación-Muñeca)
- [3. Problemas](#3-Problemas)

# 1. Introducción

Al igual que el Modelo Cinemático Directo (MCD) sirve para saber la posición y la orientación del efector final del manipulador dados ciertos valores de cada articulación, el Modelo Cinemático Inverso (MCI) calcula todos los valores necesarios de las articulaciones con el fin de que el efector final llegue a un punto deseado con la orientación deseada. 

Esto se puede realizar de dos métodos, algebráico y gráfico, cada uno con sus limitaciones, por lo que se suelen utilizar ambos métodos a la vez para conseguir el MCI del manipulador. Para realizarlo es necesario haber concluido el MCD anteriormente.

Aquí es muy importante tener en cuenta lo que significa desacoplo cinemático y cómo utilizarlo para ayudarnos a calcular el MCI. El desacoplo cinemático es una forma de poder separar el problema del cálculo del MCI en dos partes, primero tratando la orientación del efector final y finalmente la posición. Solo se puede realizar el desacoplo cinemático si tenemos una "muñeca esférica", es decir, que las 3 últimas articulaciones apunten a direcciones diferentes y que dichas direcciones se corten en un mismo punto.

<p align="center">
   <img height="175" alt="image" src="https://github.com/user-attachments/assets/a3bcc9cc-4b89-47ce-96a4-2abedb3342ae" />
</p>

Sabiendo esto, la explicación siguiente se realizará junto a ejemplos de un efector final que quiere llegar a la siguiente posición con la siguiente orientación.

<p align="center">
   <img width="250" alt="image" src="https://github.com/user-attachments/assets/55b2ffae-f458-4111-901e-26692c872acc" />
   <img width="250" alt="image" src="https://github.com/user-attachments/assets/6c33d65a-c461-415a-90a6-d3bf2dd5fcd8" />
</p>


# 2. Procedimiento
## 2.1. Posición Muñeca
Sabiendo que se tiene una muñeca esférica y sabiendo que el módulo de la distancia entre el efector final y la muñeca tiene un valor de $d_H = 100$ podemos calcular la posición de la muñeca.

```Matlab
% Posición y Orientación deseadas
PH=[-37.5835;-293.4638;462.6826];
R06=[-0.6597,0.4160,-0.6258;0.4356,-0.4669,-0.7696;-0.6124,-0.7803,0.1268];

% Distancia entre en Efector Final y la Muñeca
dH=100;

% Posición de la muñeca
PM=PH-dH*R06*[0 0 1]'
x=PM(1);
y=PM(2);
z=PM(3);
```
## 2.2. Base-Muñeca
Teniendo las matrices del MCD y la posición de la muñeca se procederá a calcular los valores de $\theta_1$, $\theta_2$ y $d_3$ para conseguir que el final del tercer eslabón llegue a la posición de la muñeca.

### 2.2.1. Método Algebraico
Antes de explicar el método algebraico, es importante saber que hay dos expresiones algebraicas "complicadas" en las cuales se pueden utilizar estos cambios de variable para solucionarlas.

<p align="center">
   <img height="325" alt="image" src="https://github.com/user-attachments/assets/ee4a4231-5709-4675-a5bd-36727a7f48cc" />
</p>

Una vez sabido esto, calculamos $^{0}T_{3}$ con variables simbólicas con el fin de igualar las variables "X", "Y" y "Z" calculadas en el primer apartado.

```Matlab
syms theta1 theta2 d3 d1 d2 real
T01 = desp([0 0 d1])*rotZ(theta1)*desp([0 0 0])*rotX(pi/2);
T12 = desp([0 0 d2])*rotZ(theta2)*desp([0 0 0])*rotX(-pi/2);
T23 = desp([0 0 d3])*rotZ(0)*desp([0 0 0])*rotX(0);

T03 = T01*T12*T23
```

<p align="center">
   <img height="150" alt="image" src="https://github.com/user-attachments/assets/ad9429cc-dd7c-45be-a828-d236061b738b" />
</p>

Se procede a la resolución:
<p align="center">
   <img height="400" alt="image" src="https://github.com/user-attachments/assets/dd530414-f50a-4c55-896a-f1d1a5e218a3" />
</p>

```Matlab
d1 = 400;
d2 = 200;

% Tercera articulación

d3 = sqrt(x^2+y^2+(z-d1)^2-d2^2);

% Segunda articulación (dos soluciones)

C2 = (z-d1)/d3;
S2_1 = sqrt((x^2+y^2-d2^2)/d3^2);
S2_2 = -sqrt((x^2+y^2-d2^2)/d3^2);

theta2_1=rad2deg(atan2(S2_1,C2));
theta2_2=rad2deg(atan2(S2_2,C2));

% Primera articulación (dos soluciones)

K1_1 = -d3*S2_1;
K1_2 = -d3*S2_2;

K2 = -d2;

theta1_1 = rad2deg(atan2(y,x)-atan2(K2,K1_1));
theta1_2 = rad2deg(atan2(y,x)-atan2(K2,K1_2));

% Soluciones completas
Q1 = [theta1_1, theta2_1, d3]
Q2 = [theta1_2, theta2_2, d3]
```

### 2.2.2. Método Gráfico
Para utilizar el método geométrico es necesario saber utilizar el [teorema del coseno](https://es.wikipedia.org/wiki/Teorema_del_coseno) y saber sumar y restar ángulos segun el sentido de estos.

Los esquemas siempre estarán dibujados respecto a uno o más ejes iniciales (se tiene que llegar a las coordenadas "X", "Y" y "Z" de la muñeca y estas coordenadas están descritas desde los ejes iniciales). 

Con los dibujos se deben mostrar las tres coordenadas a las que queremos llegar, por ejemplo, en los dos primeros dibujos de la siguiente imagen se muestran las coordenadas "X" e "Y" mientras que en los dos últimos se muestra la coordenada "Z" (se muestran todas las coordenadas).

Se utilizará tanto el teorema del coseno como la suma/resta de ángulos para obtener unas ecuaciones que representen el valor de las articulaciones.

<p align="center">
   <img height="400" alt="image" src="https://github.com/user-attachments/assets/1d6b7ecf-d0a1-42bc-986f-ca3fd8c2017a" />
</p>

```Matlab
R = sqrt(x^2+y^2);
chi = acos(d2/R);
sigma = atan2(y,x);

% Solución para primera articulación
theta1_1 = rad2deg(sigma+chi+pi/2);
theta1_2 = rad2deg(pi/2+sigma-chi);

% Solución para tercera articulación
r = sqrt(R^2-d2^2);
d3 = sqrt(r^2+(z-d1)^2);

% Solución para segunda articulación
thetha2_1=rad2deg(atan2(r,z-d1));
thetha2_2=rad2deg(-atan2(r,z-d1));

% Soluciones completas
Q1 = [theta1_1, thetha2_1, d3]
Q2 = [theta1_2, thetha2_2, d3]
```

## 2.3. Orientación Muñeca
Se suele utilizar también el método algebraico con el fin de obtener los valores de $\theta_4$, $\theta_5$ y $\theta_6$. 

```Matlab
syms theta4 theta5 theta6 d6 real
T34 = desp([0 0 0])*rotZ(theta4)*desp([0 0 0])*rotX(pi/2);
T45 = desp([0 0 0])*rotZ(theta5)*desp([0 0 0])*rotX(-pi/2);
T56 = desp([0 0 d6])*rotZ(theta6)*desp([0 0 0])*rotX(0);

T36 = T34*T45*T56;
R36_variables = T36(1:3 , 1:3)
```

<p align="center">
   <img height="150" alt="image" src="https://github.com/user-attachments/assets/978b8277-b66d-4f63-ad4d-828e31b3d2ca" />
</p>

Se procede a la resolución:

<p align="center">
   <img height="300" alt="image" src="https://github.com/user-attachments/assets/138b275c-ab3a-4e28-8b7d-85b5df9a1585" />
</p>

Para la resulución se necesita una matriz con valores numéricos. Utilizaremos la ecuación $^{3}R_{6} = {(^{0}R_{3})}^{-1} * ^{0}R_{6}$ siendo $^{0}R_{3}$ la matriz de rotación de $^{0}T_{3}$ evaluada con los valores de las articulaciones ($\theta_1$, $\theta_2$ y $d_3$) calculados anteriomente.

```Matlab
% Obtención de la matriz numerica
R36_querida = (eval(R03))'*R06

C5 = R36_querida(3,3);
S5_1 = sqrt((R36_querida(1,3)^2)+(R36_querida(2,3)^2));
S5_2 = -sqrt((R36_querida(1,3)^2)+(R36_querida(2,3)^2));

C4_1 = -R36_querida(1,3)/S5_1;
C4_2 = -R36_querida(1,3)/S5_2;
S4_1 = -R36_querida(2,3)/S5_1;
S4_2 = -R36_querida(2,3)/S5_2;

C6_1 = R36_querida(3,1)/S5_1;
C6_2 = R36_querida(3,1)/S5_2;
S6_1 = -R36_querida(3,2)/S5_1;
S6_2 = -R36_querida(3,2)/S5_2;

theta4_1_1 = rad2deg(atan2(S4_1,C4_1));
theta5_1_1 = rad2deg(atan2(S5_1,C5));
theta6_1_1 = rad2deg(atan2(S6_1,C6_1));

theta4_1_2 = rad2deg(atan2(S4_2,C4_2));
theta5_1_2 = rad2deg(atan2(S5_2,C5));
theta6_1_2 = rad2deg(atan2(S6_2,C6_2));
```

Finalmente tendremos una 4 soluciones, ya que por cada conjunto de articulaciones primarias ($\theta_1$, $\theta_2$ y $d_3$) tenemos 2 combinaciones de articulaciones secundarias ($\theta_4$, $\theta_5$ y $\theta_6$).

La siguiente tabla muestra cuantas articulaciones máximas podemos tener dependiendo de las articulaciones de nuestro manipulador (prismáticas o rotacionales). Sin embargo, también afectan otros parámetros como los valores de los $a_i$.

<p align="center">
   <img height="250" alt="image" src="https://github.com/user-attachments/assets/af1d00ae-1dfd-4de7-9e37-024bb332101a" />
</p>

# 3. Problemas
