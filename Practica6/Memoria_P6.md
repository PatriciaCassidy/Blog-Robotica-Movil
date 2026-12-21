# P6: Autolocalización Monte Carlo Adaptativa (AMCL) con láser

## 1. Enunciado y objetivos
El objetivo de la práctica es programar un robot aspiradora con sensor láser y odometría para que se autolocalice en un entorno doméstico cuyo mapa conocemos de antemano.

Para resolverlo, se ha implementado un **filtro de partículas adaptativo (AMCL)**, donde cada partícula representa una posible posición y orientación $(x, y, \theta)$ del robot junto con un peso que indica qué tan probable es. Los requisitos que cumple el código son:
- **Modelo de observación láser:** compara las medidas reales del láser con lo que debería ver cada partícula sobre el mapa.
- **Modelo de movimiento:** mueve las partículas usando el incremento de odometría del robot con un poco de ruido.
- **Remuestreo por ruleta:** genera la siguiente población dando más copias a las partículas más probables y añadiendo un pequeño ruido térmico para seguir explorando.
- **Recuperación si se pierde:** si la nube se concentra en un sitio equivocado o el robot se pierde, inyecta partículas aleatorias (**Augmented-MCL**) y, si sigue mal, reinicia la población.
- **Población dinámica (adaptativa):** baja el número de partículas cuando el robot está bien localizado para ir más rápido y lo sube cuando hay incertidumbre.
- **Estimación y visualización:** calcula y pinta en pantalla la pose estimada junto con la nube de partículas.

## 2. Base teórica de clase
En clase hemos visto que la autolocalización probabilística se puede abordar como un problema de **fusión bayesiana** sobre la pose $(x, y, \theta)$ del robot:
- **Rejilla (discretizado):** se divide el mapa en miles de celdas fijas y se calcula la probabilidad de cada una. Funciona, pero gasta muchísima memoria y CPU evaluando zonas donde el robot no puede estar.
- **Monte Carlo (muestreado):** en lugar de una rejilla fija, usamos una nube de partículas $\{ (x_i, y_i, \theta_i, w_i) \}_{i=1}^{N}$. Cuantas más partículas se acumulan en una zona, mayor es la probabilidad de que el robot esté ahí. Así concentramos el cálculo solo donde tiene sentido.

Cada iteración repite dos pasos:
1. **Predicción (movimiento):** cuando el robot se mueve, desplazamos todas las partículas según la odometría y las dispersamos un poco con ruido para tener en cuenta el deslizamiento de las ruedas.
2. **Corrección (observación):** cuando llega el láser, actualizamos el peso de cada partícula según lo bien que encaje con el mapa.

Después, el **remuestreo por ruleta** se queda con las mejores partículas y descarta las peores. La parte **adaptativa (AMCL)** simplemente ajusta cuántas partículas usamos: muchas al principio (incertidumbre total) y pocas cuando ya estamos localizados.

## 3. API utilizada
- **Básicos de Unibotics:** `HAL`, `WebGUI`, `Frequency`.
- **Robot y mapa:** `HAL.getLaserData()`, `HAL.getOdom()`, `HAL.setV()`, `HAL.setW()`, `WebGUI.getMap()`, `WebGUI.poseToMap()`, `WebGUI.showParticles()`, `WebGUI.showPosition()`.
- **Depuración (solo para medir el error):** `HAL.getPose3d()` (no se usa en el filtro; solo si `DEBUG_TRUTH = True`).
- **Librerías:** `math`, `time`, `resource`, `numpy`.

## 4. Cómo funciona el algoritmo

### 4.1. Mapa y cambio de coordenadas
Cargamos la imagen del mapa con `WebGUI.getMap()` y la pasamos a escala de grises: los píxeles oscuros (`< 128`) son pared y los claros son suelo libre. Además, engordamos 1 píxel las paredes para evitar que algún rayo se cuele por un muro fino en diagonal.

Para no llamar a `WebGUI.poseToMap()` miles de veces por segundo, calculamos al principio una transformación afín (`M_W2P` y su inversa `M_P2W`) usando 3 puntos de referencia. Con eso, pasar de metros a píxeles y al revés se hace de golpe con `numpy` en `float32`.

### 4.2. Población inicial (localización global)
Como al arrancar no sabemos dónde está el robot, `sample_free()` reparte **`N_MAX = 800`** partículas aleatorias solo por el espacio libre del mapa, con ángulo aleatorio entre $-\pi$ y $\pi$ y el mismo peso inicial ($1/N_{MAX}$).

Al principio es normal ver **dos iconos de robot** en el mapa 2D: uno es el robot real del simulador y el otro es nuestra estimación (`WebGUI.showPosition()`). Al principio salen separados porque las partículas están repartidas por toda la casa, y en cuanto el filtro converge se juntan.

### 4.3. Actualización solo cuando hay movimiento
El filtro solo se ejecuta cuando la odometría dice que el robot ha avanzado más de **0.08 m** (`UPDATE_DIST`) o girado más de **6°** (`UPDATE_ANGLE`). Si remuestreáramos estando parados, no aportaríamos información nueva y las partículas acabarían colapsando todas en el mismo punto.

### 4.4. Modelo de movimiento
En `motion_update()` descomponemos el movimiento de odometría entre la pose anterior y la actual en tres partes: giro inicial (`rot1`), avance (`trans`) y giro final (`rot2`). A cada partícula le aplicamos ese movimiento sumándole ruido gaussiano proporcional a lo que se ha movido (parámetros `A1..A4`). Así la nube sigue al robot pero se abre un poco para cubrir posibles fallos de odometría.

### 4.5. Modelo de observación láser
Para saber qué partículas coinciden mejor con lo que ve el robot:
- **Submuestreo:** en vez de los 180 rayos del láser, cogemos **18 rayos** repartidos uniformemente (uno cada 10°), con un máximo de **6.0 m** (`MAX_RANGE`).
- **Láser teórico (ray-casting por bloques):** con `numpy` y en bloques de **`CHUNK = 150`** partículas en `float32` (para no saturar memoria ni CPU), lanzamos los 18 rayos en pasos de **0.08 m** (`RAY_STEP`) hasta chocar con una pared.
- **Comparación (distancia Manhattan):** calculamos la diferencia media absoluta entre el láser real y el teórico (recortando cada rayo a `DIFF_CLIP = 1.0 m` para que un obstáculo raro no hunda a una buena partícula). El peso se saca con:
  $$p(\text{obs} \mid \text{pose}) = e^{-d / \sigma}$$
  usando $\sigma = 0.25$.
- Si una partícula cae dentro de una pared, su peso pasa directamente a `0`.

### 4.6. Remuestreo por ruleta y ruido térmico
Normalizamos los pesos para que sumen 1 y aplicamos el **algoritmo de la ruleta** (`roulette()`) con `np.cumsum` y `np.searchsorted`. Así las partículas con más peso tienen más opciones de copiarse y las de poco peso desaparecen.

Justo después sumamos un pequeño **ruido térmico** (`JITTER_XY = 0.02 m`, `JITTER_YAW = 0.015 rad`) para que las copias no queden exactamente encima unas de otras y la nube pueda seguir explorando alrededor.

### 4.7. Población adaptativa (KLD-Sampling), modo fijado y recuperación
- **Calidad de la nube:** en vez de la media de todas las partículas (que baja demasiado cuando hay partículas aleatorias), usamos la media del **tercio mejor** de verosimilitudes.
- **KLD-Sampling con histéresis:** `kld_particles()` divide el espacio en celdas de `0.45 m x 0.45 m x 25°` y cuenta cuántas celdas ($k$) están ocupadas para calcular el número ideal de partículas $n_{KLD}$. Para que no esté pegando saltos en cada ciclo, usamos histéresis:
  - Si `calidad < Q_LOW (0.12)`: sube rápido (`x1.5`) hasta `N_MAX = 800`.
  - Si `calidad > Q_HIGH (0.25)`: baja poco a poco (`x0.9`) hasta `max(n_kld, N_MIN)` con `N_MIN = 150`.
  - Entre medias mantiene el tamaño.
- **Augmented-MCL:** comparamos dos medias de la calidad, una lenta (`ALPHA_SLOW = 0.05`) y una rápida (`ALPHA_FAST = 0.5`). Si la calidad reciente cae de golpe, inyectamos partículas aleatorias en el espacio libre (mínimo `RANDOM_FRAC = 0.01`, máximo `MAX_INJECT = 0.10`) antes de pesarlas, para poder escapar si el filtro se ha metido en un sitio equivocado.
- **Modo *fijado* y reinicio aleatorio:** tras `LOCK_ITERS = 15` actualizaciones seguidas por encima de `Q_HIGH`, se dejan de meter aleatorias y se da más margen antes de reiniciar (`LOST_ITERS_LOCKED = 25`). Si la nube está concentrada (`k < 30` celdas) y la calidad cae por debajo de `LOST_MEAN = 0.10` durante `LOST_ITERS = 6` actualizaciones seguidas (o `25` si está fijado), se reinicia con 800 partículas aleatorias.

### 4.8. Estimación de la pose y visualización
Hacer la media simple de todas las partículas falla si hay dos grupos en habitaciones distintas (la media caería en una pared). Por eso `estimate_pose()` busca la **celda de `0.5 m` con más partículas** y promedia solo las de esa zona. Para el ángulo `yaw` usamos la media circular (`atan2` de la media de senos y cosenos) para evitar problemas al pasar de $\pi$ a $-\pi$.

Al pintar con `WebGUI.showParticles()`, escalamos los pesos respecto al máximo (`w / w.max()`) para que no salgan casi transparentes. La pose estimada se envía en cada vuelta, pero la nube de partículas solo cuando el filtro se ha actualizado, para no saturar el navegador.

### 4.9. Conducción reactiva
Para que el robot recorra la casa y pueda distinguir entre zonas parecidas, `reactive_drive()` lo hace avanzar a `0.5 m/s` centrándose según la diferencia entre izquierda y derecha. Si ve algo de frente a menos de `0.7 m`, gira en el sitio (`0.8 rad/s`) hacia el lado más libre hasta tener paso (`> 1.3 m`).

## 5. Problemas encontrados y mejoras
1. **Ejes cambiados en `poseToMap()`:** al principio las partículas no cuadraban con el mapa porque `WebGUI.poseToMap()` devuelve `[fila, columna]`. Se arregló con el flag `POSE_TO_MAP_IS_ROW_COL = True`.
2. **Lag y consumo de memoria:** lanzar los rayos de todas las partículas a la vez en `float64` y dibujar la nube 20 veces por segundo iba demasiado lento. Pasar a bloques (`CHUNK = 150`) con `float32`, estimar la pose con una rejilla de `0.5 m` ($O(N)$) y dibujar solo al actualizar bajó el tiempo a `0.02–0.04 s` (una vez localizado) y dejó la memoria fija en `~177 MB`.
3. **Arreglo del `Elapsed` en terminal:** antes salía `0.00` en las vueltas donde no tocaba actualizar. Añadiendo `last_elapsed`, ahora muestra siempre lo que tardó la última actualización real del filtro.
4. **Falsos positivos por zonas parecidas:** como la casa tiene pasillos muy parecidos, en alguna prueba el filtro puede irse al principio a un sitio equivocado. Es algo típico de Monte Carlo en mapas simétricos; por eso se usa `N_MAX = 800`, la inyección de `Augmented-MCL` y el reinicio aleatorio si lleva varias actualizaciones encajando mal.

## 6. Resultados y vídeos

### Vídeos de la solución
- **Localización global, seguimiento y adaptación KLD:** `[Pega aquí tu enlace de YouTube]`
  - `Video 1`: localización global inicial con 800 partículas y convergencia.
    

https://github.com/user-attachments/assets/c3a1327b-f904-4f72-9617-c924f1a8ffb5

  - `Video 2`: seguimiento estable con 150 partículas.
    

https://github.com/user-attachments/assets/b3c89bd9-aa1b-4efd-8058-4a3118d1acaf

  - `Video 3`: subida dinámica de partículas (`150 → 300`) en zona de giro/esquina.
    

https://github.com/user-attachments/assets/9857fba8-11fd-4dd2-a207-e352f055ac79

- **Prueba de secuestro / reinicio (opcional):**

https://github.com/user-attachments/assets/cb850820-346b-4440-9718-fc5808963a2f

### Resumen en ejecución (*Vacuums House*)

| Fase | Partículas | Memoria | Tiempo por actualización (`Elapsed`) |
| :--- | :---: | :---: | :---: |
| Localización global inicial | 800 | ~177 – 179 MB | 0.11 – 0.46 s |
| Convergencia hacia el robot | 800 → 207 | ~177 – 179 MB | 0.05 – 0.19 s |
| Seguimiento estable | 150 | ~177 – 179 MB | 0.02 – 0.04 s |
| Giro / aumento de incertidumbre | 150 → 300 | ~177 – 179 MB | 0.02 – 0.07 s |

## 7. Conclusión
El filtro AMCL localiza bien al robot por la casa combinando odometría y láser, aplicando todo lo visto en clase: partículas, modelo de movimiento con ruido, modelo de observación láser con distancia Manhattan, remuestreo por ruleta con ruido térmico, adaptación del número de partículas (**KLD-Sampling**) y recuperación si se pierde (**Augmented-MCL** y reinicio aleatorio).

Los parámetros (`A1..A4`, `SIGMA`, `RAY_STEP`, umbrales de histéresis, KLD y reinicio) se han ido ajustando probando en el simulador hasta conseguir un buen equilibrio entre converger rápido, ser preciso y que la simulación vaya fluida (`150` partículas y `0.02–0.04 s` por actualización cuando ya está localizado).
