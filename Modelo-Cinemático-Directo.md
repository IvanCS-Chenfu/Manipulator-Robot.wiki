# Índice
- [1. Introducción](#1-Introducción)
- [2. Métodos](#2-Métodos)
   - [2.1. DH1](#21-DH1)
   - [2.2. DH2](#22-DH2)

# 1. Introducción

Como se ha explicado anteriormente, cada una de las articulaciones de un robot manipulador deberá ser un sistema de coordenadas diferente con el fin de controlar el manipulador en su totalidad.

El Modelo Cinemático Directo (MCD) sirve para saber la posición y la orientación del efector final del manipulador dados ciertos valores de cada articulación. Lo hace calculando las matrices de transformación entre los sistemas de coordenadas de cada articulación del manipulador sabiendo todos los parámetros físicos del mismo. Existen 2 métodos para calcularlo.

Como se ve en las primeras imágenes de cada método, para conseguir la matriz de transformación necesitamos saber la distancia en X ($a_i$) y en Z ($d_i$) y los ángulos en X ($\alpha_i$) y en Z ($\theta_i$) entre sistemas de coordenadas.

A continuación se realizarán los ejemplos con este manipulador

<p align="center">
   <img height="300" alt="image" src="https://github.com/user-attachments/assets/3233c102-3531-481a-b96c-e1cbf05351f5" />
   <img height="300" alt="image" src="https://github.com/user-attachments/assets/c7cf7ff1-e74e-46a1-bfdc-32c78d6dc841" />
</p>

Lo del giro de $\theta_2$ es necesario debido a que todos los ejes $x_i$ deben estar alineados (por lo que no podrán coincidir con ningún $z_i$) cuando las variables articulares valgan 0. 

Según la descripción de los $x_i$ (se ve en las imágenes iniciales de cada método), su dirección sigue la linea entre un eje y el siguiente. En este ejemplo (primer diagrama antes de realizar el giro de $\theta_2$), la $x_i$ que pasa de $\theta_2$ a $\theta_3$ es vertical, al igual que dirección del eje $z_i$ que corresponde con $\theta_1$. Por lo dicho al principio esto no puede ocurrir, y por ello se gira $\theta_2$ 90º.

# 2. Métodos
## 2.1. DH1
<p align="center">
   <img width="386" height="291" alt="image" src="https://github.com/user-attachments/assets/45396baa-2840-4807-8650-95615dde7537" />
</p>

### 2.1.1. Normas

- El eje de giro $i+1$ coincide con el eje $z_i$ del sistema {i}.
- Si $a_i$ es 0, $x_i$ es la normal de $z_{i-1}$ y de $z_i$. Si no lo es, $x_i$ es la prolongación de $a_i$.
- El ultimo sistema {N} se situará de modo que la dirección de $Z_N$ coincida con $Z_{N-1}$ y que $X_N$ sea la normal de $Z_N$ y $Z_{N-1}$.

### 2.1.2. Ejemplo
<p align="center">
   <img height="350" alt="image" src="https://github.com/user-attachments/assets/507726cf-f7c9-4a7a-b454-8e64f0485f6a" />
   <img height="350" alt="image" src="https://github.com/user-attachments/assets/01b8fb8a-56fa-481d-bdfb-4bf7445cc8ea" />
</p>

Una vez obtenidos los parámetros de las matrices, se realizan las matrices de transformación con variables simbólicas en las articulaciones.
```Matlab
%Declaración de variables simbólicas:
syms theta1 theta2 theta3 theta4 theta5 theta6
T01 = desp([0 0 0])*rotZ(theta1)*desp([0.320 0 0])*rotX(pi/2);
T12 = desp([0 0 0])*rotZ(theta2)*desp([0.975 0 0])*rotX(0);
T23 = desp([0 0 0])*rotZ(theta3)*desp([0.200 0 0])*rotX(pi/2);
T34 = desp([0 0 0.887])*rotZ(theta4)*desp([0 0 0])*rotX(-pi/2);
T45 = desp([0 0 0])*rotZ(theta5)*desp([0 0 0])*rotX(pi/2);
T5H = desp([0 0 0.200])*rotZ(theta6)*desp([0 0 0])*rotX(0);


%Cálculo de la matriz de paso genérica para DH1:
T0H = T01*T12*T23*T34*T45*T5H;
```

Para poder mostrarlas con el comando ```createFRAME``` se deberán evaluar las variables simbólicas.

```Matlab
%Declaración de variables para la sustitución (simbólicas y numéricas):
theta1 = 0;
theta2 = 0;
theta3 = 0;
theta4 = 0;
theta5 = 0;
theta6 = 0;

%Obtención de las matrices de paso:
T01=eval(T01);
T12=eval(T12);
T23=eval(T23);
T34=eval(T34);
T45=eval(T45);
T5H=eval(T5H);
T0H=eval(T0H);
```

Finalmente se muestran los sistemas para comprobar si están descritos de forma correcta.
```Matlab
% Cálculo de las matrices de paso en relación al sistema de la base:
T02=T01*T12;
T03=T02*T23;
T04=T03*T34;
T05=T04*T45;
T0H=T05*T5H;

% Representaación gráfica de todos los sistemas de referencia, desde el 0 al 6
figure();
createFRAME(eye(4),'k','0');
createFRAME(T01,'r','1');
createFRAME(T02,'m','2');
createFRAME(T03,'b','3');
createFRAME(T04,'c','4');
createFRAME(T05,'g','5');
createFRAME(T0H,'y','H');
grid on;
```

<p align="center">
   <img height="300" alt="image" src="https://github.com/user-attachments/assets/507726cf-f7c9-4a7a-b454-8e64f0485f6a" />
   <img height="300" alt="image" src="https://github.com/user-attachments/assets/0c537e72-fe6a-4a56-8830-209b309b37e7" />
</p>

## 2.2. DH2

<p align="center">
   <img width="439" height="288" alt="image" src="https://github.com/user-attachments/assets/ee3ab31f-940d-4396-b68c-800f14187877" />
</p>

### 2.2.1. Normas

- El primer sistema {0} coincide con {1} cuando la variable articular ($\theta_1$ si es un movimiento de revolución o $d_1$ si es un movimiento prismático) es nula.
- El eje de giro $i$ coincide con el eje $z_i$ del sistema {i}.
- Si $a_i$ es 0, $x_i$ es la normal de $z_i$ y de $z_{i+1}$. Si no lo es, $x_i$ es el inicio de $a_i$.
- El ultimo sistema {N} se situará:
   - Si la articulación es de revolución: $X_N$ es paralelo a $X_{N-1}$ cuando $\theta_N = 0$. $d_N = 0$ (es decir, no hay movimiento en el eje $N-1$).
   - Si la articulación es prismática: $\theta_N = 0$ (es decir, $X_N$ es paralelo a $X_{N-1}$) y $Z_N$ es igual a $Z_{N-1}$ cuando $d = 0$


### 2.2.2. Ejemplo
<p align="center">
   <img height="350" alt="image" src="https://github.com/user-attachments/assets/130b0d44-397f-4828-a4b2-fe22882a8ecf" />
   <img height="350" alt="image" src="https://github.com/user-attachments/assets/a849dbab-bfbe-4ae5-8b7d-5ae860e95943" />
</p>

Una vez obtenidos los parámetros de las matrices, se realizan las matrices de transformación con variables simbólicas en las articulaciones.
```Matlab
%Declaración de variables simbólicas:

syms theta1 theta2 theta3 theta4 theta5 theta6
T01 = rotX(0)*desp([0 0 0])*rotZ(theta1)*desp([0 0 0]);
T12 = rotX(pi/2)*desp([0.320 0 0])*rotZ(theta2)*desp([0 0 0]);
T23 = rotX(0)*desp([0.975 0 0])*rotZ(theta3)*desp([0 0 0]);
T34 = rotX(pi/2)*desp([0.200 0 0])*rotZ(theta4)*desp([0 0 0.887]);
T45 = rotX(-pi/2)*desp([0 0 0])*rotZ(theta5)*desp([0 0 0]);
T56 = rotX(pi/2)*desp([0 0 0])*rotZ(theta6)*desp([0 0 0]);
T6H = rotX(0)*desp([0 0 0])*rotZ(0)*desp([0 0 0.200]);

%Cálculo de la matriz de paso genérica para DH2:
T0H = T01*T12*T23*T34*T45*T56*T6H;
```

Para poder mostrarlas con el comando ```createFRAME``` se deberán evaluar las variables simbólicas.

```Matlab
% Declaración de variables para la sustitución (simbólicas y numéricas):
theta1 = 0;
theta2 = 0;
theta3 = 0;
theta4 = 0;
theta5 = 0;
theta6 = 0;

% Obtención de las matrices de paso:
T01=eval(T01);
T12=eval(T12);
T23=eval(T23);
T34=eval(T34);
T45=eval(T45);
T56=eval(T56);
T0H=eval(T0H)
```

Finalmente se muestran los sistemas para comprobar si están descritos de forma correcta.
```Matlab
% Cálculo de las matrices de paso en relación al sistema de la base:
T02=T01*T12;
T03=T02*T23;
T04=T03*T34;
T05=T04*T45;
T06=T05*T56;
T0H=T06*T6H;

% Representaación gráfica de todos los sistemas de referencia, desde el 0 al H

figure();
createFRAME(eye(4),'k','0');
createFRAME(T01,'r','1');
createFRAME(T02,'m','2');
createFRAME(T03,'b','3');
createFRAME(T04,'c','4');
createFRAME(T05,'g','5');
createFRAME(T06,'m','6');
createFRAME(T0H,'y','H');

grid on;
```

<p align="center">
   <img height="300" alt="image" src="https://github.com/user-attachments/assets/362fc824-d97e-41f9-a944-8e585c50c061" />
   <img height="300" alt="image" src="https://github.com/user-attachments/assets/f037fde6-1726-4b0d-8756-92fe69bbfc37" />
</p>