# Introducción
Como se ha explicado anteriormente, cada una de las articulaciones de un robot manipulador deberá ser un sistema de coordenadas diferente con el fin de controlar el manipulador en su totalidad.

El Modelo Cinemático Directo (MCD) calcula las matrices de transformación entre los sistemas de coordenadas de cada articulación del manipulador sabiendo todos los parámetros físicos del mismo. Existen 2 métodos para calcularlo.

Como se ve en las primeras imágenes de cada método, para conseguir la matriz de transformación necesitamos saber la distancia en X ($a_i$) y en Z ($d_i$) y los ángulos en X ($\alpha_i$) y en Z ($\theta_i$) entre sistemas de coordenadas.

# Métodos
## DH1
![image](https://github.com/user-attachments/assets/e8f11c33-0d93-4606-9531-868dceba3226)
### Normas
- El eje de giro $i+1$ coincide con el eje $z_i$ del sistema {i}.
- Si $a_i$ es 0, $x_i$ es la normal de $z_{i-1}$ y de $z_i$. Si no lo es, $x_i$ es la prolongación de $a_i$.
- El ultimo sistema {N} se situará de modo que la dirección de $Z_N$ coincida con $Z_{N-1}$ y que $X_N$ sea la normal de $Z_N$ y $Z_{N-1}$
## DH2
![image](https://github.com/user-attachments/assets/86a0320a-af09-4116-afdb-107b92d3d819)
