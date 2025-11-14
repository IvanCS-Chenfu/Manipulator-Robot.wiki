# Índice
- [1. Introducción](#1-Introducción)
- [2. Procedimiento](#2-Procedimiento)
   - [2.1. Posición Muñeca](#21-Posición-Muñeca)
   - [2.2. Base-Muñeca](##22-BaseMuñeca)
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
### 2.2.1. Método Algebraico
Antes de 
### 2.2.2. Método Gráfico
## 2.3. Orientación Muñeca
# 3. Problemas
