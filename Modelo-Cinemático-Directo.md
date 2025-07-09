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
- El ultimo sistema {N} se situará de modo que la dirección de $Z_N$ coincida con $Z_{N-1}$ y que $X_N$ sea la normal de $Z_N$ y $Z_{N-1}$.

### Ejemplo


## DH2
![image](https://github.com/user-attachments/assets/86a0320a-af09-4116-afdb-107b92d3d819)
### Normas
- El primer sistema {0} coincide con {1} cuando la variable articular ($\theta_1$ si es un movimiento de revolución o $d_1$ si es un movimiento prismático) es nula.
- El eje de giro $i$ coincide con el eje $z_i$ del sistema {i}.
- Si $a_i$ es 0, $x_i$ es la normal de $z_i$ y de $z_{i+1}$. Si no lo es, $x_i$ es el inicio de $a_i$.
- El ultimo sistema {N} se situará:
   - Si la articulación es de revolución: $X_N$ es paralelo a $X_{N-1}$ cuando $\theta_N = 0$. $d_N = 0$ (es decir, no hay movimiento en el eje $N-1$).
   - Si la articulación es prismática: $\theta_N = 0$ (es decir, $X_N$ es paralelo a $X_{N-1}$) y $Z_N$ es igual a $Z_{N-1}$ cuando $d = 0$
