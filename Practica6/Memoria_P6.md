# P6: Autolocalización Monte Carlo Adaptativa con láser

## 1. Enunciado y objetivos
El objetivo de la práctica es programar un robot aspiradora equipado con un sensor láser y odometría para que sea capaz de autolocalizarse en un entorno doméstico cuyo mapa conocemos de antemano. Para ello, se ha implementado un filtro de partículas adaptativo (**AMCL**) donde cada partícula representa una posible posición y orientación `(x, y, θ)` del robot junto con un peso que indica qué tan probable es.

Los requisitos principales que cumple el código son:
- **Modelo de observación láser:** compara las medidas reales del láser con el láser teórico que se vería desde la posición de cada partícula sobre el mapa.
- **Modelo de movimiento:** desplaza las partículas usando el incremento de odometría del robot con un pequeño ruido añadido.
- **Remuestreo por ruleta:** genera la nueva población dando más copias a las partículas más probables, y reinicia la población de forma aleatoria si el filtro degenera (o si el robot se pierde/secuestra).
- **Población dinámica (adaptativa):** reduce el número de partículas cuando el robot está bien localizado para ahorrar cálculo, y lo aumenta cuando hay incertidumbre.
- **Estimación y visualización:** calcula y muestra en pantalla en cada iteración la pose estimada junto con la nube de partículas.

## 2. API utilizada
- **Básicos de Unibotics:** `HAL`, `WebGUI`, `Frequency`.
- **Funciones del robot y mapa:** `HAL.getLaserData()`, `HAL.getOdom()`, `HAL.setV()`, `HAL.setW()`, `WebGUI.getMap()`, `WebGUI.poseToMap()`, `WebGUI.showParticles()`, `WebGUI.showPosition()`.
- **Depuración (solo para medir el error):** `HAL.getPose3d()` (no se usa en el filtro, únicamente para imprimir el error real en la terminal).
- **Librerías:** `math`, `time`, `resource`, `numpy`.

## 3. Cómo funciona el algoritmo

### 3.1. Mapa y cambio de coordenadas
Cargamos la imagen del mapa con `WebGUI.getMap()` y la pasamos a escala de grises: los píxeles oscuros (`< 128`) se marcan como pared y los claros como suelo libre. Además, **engordamos 1 píxel las paredes** para evitar que en el trazado de rayos algún rayo se cuele a través de muros finos en diagonal.

Para no llamar a `WebGUI.poseToMap()` miles de veces por segundo, calculamos una transformación afín (`M_W2P` y su inversa `M_P2W`) usando 3 puntos de referencia al inicio del programa. De esta forma, convertir de metros a píxeles y viceversa se hace de golpe con `numpy`.

### 3.2. Población inicial (localización global)
Como al principio no sabemos dónde está el robot, la función `sample_free()` reparte `N_MAX = 600` partículas de forma aleatoria únicamente por el espacio libre del mapa, con orientación aleatoria entre $-\pi$ y $\pi$ y el mismo peso inicial (`1 / N_MAX`).

Al arrancar la simulación es normal ver **dos robots** en el mapa 2D: uno es el robot real que pinta el simulador y el otro es nuestra estimación (`WebGUI.showPosition()`). Al principio salen separados porque las partículas están repartidas por toda la casa; en cuanto el filtro converge, se superponen.

### 3.3. Actualización condicionada al movimiento
El filtro solo se ejecuta cuando la odometría indica que el robot ha **avanzado más de 0.08 m** o **girado más de 6°** desde la última actualización. Si remuestreáramos estando parados, no estaríamos añadiendo información nueva y la nube de partículas colapsaría demasiado rápido en un solo sitio.

### 3.4. Modelo de movimiento
En `motion_update()` se descompone el incremento de odometría entre la posición anterior y la actual en tres pasos: giro inicial (`rot1`), avance (`trans`) y giro final (`rot2`). A cada partícula se le aplica ese mismo movimiento pero sumándole **ruido gaussiano** proporcional a lo que se ha movido (parámetros `A1`..`A4`), para modelar el deslizamiento y los errores típicos de la odometría.

### 3.5. Modelo de observación láser
Es la parte que nos dice qué partículas encajan mejor con lo que está viendo el robot:
- **Submuestreo:** en vez de comparar los 180 rayos del láser, cogemos **18 rayos** repartidos uniformemente (uno cada 10°), con un alcance máximo de `6.0 m`.
- **Láser teórico (*ray-casting*):** de forma vectorizada con `numpy`, se lanzan los 18 rayos desde todas las partículas a la vez en pasos de `0.08 m` hasta chocar con una pared del mapa.
- **Comparación (distancia Manhattan):** se calcula la diferencia media absoluta entre el láser real y el teórico (recortando cada rayo a `1.0 m` para que un obstáculo no mapeado no hunda a una partícula buena). Con esa distancia $d$, el peso se calcula como:
  $$p(\text{obs} \mid \text{pose}) = e^{-d / \sigma}$$
  con $\sigma = 0.25$.
- Cualquier partícula que caiga dentro de una pared recibe peso `0`.

### 3.6. Remuestreo por ruleta y ruido térmico
Una vez actualizados los pesos, los normalizamos para que sumen 1 y aplicamos el **algoritmo de la ruleta** (`roulette()`): mediante la suma acumulada (`np.cumsum`) y `np.searchsorted`, las partículas con más peso tienen más probabilidad de copiarse en la siguiente generación y las de peso bajo desaparecen.

Justo después añadimos un pequeño **ruido térmico** (`JITTER_XY = 0.02 m`, `JITTER_YAW = 0.015 rad`) para que los clones no queden exactamente en el mismo punto y la nube pueda seguir explorando alrededor.

### 3.7. Población adaptativa (KLD-Sampling) y degeneración
Para que el algoritmo sea adaptativo (AMCL), la función `kld_particles()` divide el espacio en celdas de `0.45 m x 0.45 m x 25°` y cuenta cuántas celdas distintas ocupan las partículas. Cuanto más dispersa está la nube (más incertidumbre), más celdas ocupadas hay y más partículas se usan (hasta `N_MAX = 600`). Cuando el robot está bien localizado y la nube se concentra, se reduce hasta `N_MIN = 150` para bajar el coste computacional. Si la verosimilitud media baja de `GOOD_LIK = 0.12`, vuelve a subir a `N_MAX`.

Si la verosimilitud media cae por debajo de `LOST_MEAN = 0.05` durante **4 actualizaciones seguidas** (`LOST_ITERS`), asumimos que el filtro ha degenerado o que el robot ha sido secuestrado y reiniciamos toda la población con `600` partículas aleatorias.

### 3.8. Estimación de la pose y visualización
En vez de hacer una media simple de todas las partículas (que fallaría si hay dos grupos en habitaciones distintas), `estimate_pose()` busca la **celda de 0.5 m con mayor densidad de partículas** y promedia solo las que están en esa zona. Para el ángulo `yaw` se usa la media circular (`atan2` de la media de senos y cosenos) para evitar problemas al pasar de $\pi$ a $-\pi$.

En la visualización con `WebGUI.showParticles()`, escalamos los pesos respecto al peso máximo (`w / w.max()`) para que el visor no las pinte casi transparentes al valer `1/N`.

### 3.9. Conducción reactiva
Para que el robot se mueva por la casa y deshaga las ambigüedades entre zonas parecidas, `reactive_drive()` hace que avance a `0.5 m/s` centrándose suavemente según las distancias izquierda/derecha. Si detecta un obstáculo frontal a menos de `0.7 m`, gira en el sitio (`0.8 rad/s`) hacia el lado más despejado hasta tener el paso libre (`> 1.3 m`).

## 4. Problemas encontrados y mejoras realizadas
Durante el desarrollo surgieron varios problemas que se fueron corrigiendo:
1. **Orientación de los ejes en `poseToMap()`:** al principio las partículas no encajaban con las paredes porque `WebGUI.poseToMap()` devuelve `[fila, columna]` en lugar de `[columna, fila]`. Se dejó un flag (`POSE_TO_MAP_IS_ROW_COL = True`) para corregirlo de forma clara.
2. **Coste computacional al estimar la pose:** en una primera versión se calculaba una matriz de distancias de todas las partículas contra todas ($O(N^2)$), lo que ralentizaba mucho el bucle. Cambiarlo a una rejilla de `0.5 m` ($O(N)$) redujo el tiempo por iteración a **0.02–0.09 s** y la memoria a **~183 MB**.
3. **Nube dispersa en esquinas y exceso de parámetros:** inicialmente se combinaban tres mecanismos de reinicio/inyección aleatoria a la vez, lo que hacía que en zonas estrechas se dispersaran partículas innecesariamente por toda la casa. Simplificarlo dejando solo **KLD-Sampling** y el reinicio por `LOST_MEAN` hizo el código unas 140 líneas más corto y mucho más limpio.

## 5. Resultados y vídeos

### Vídeos de la solución
- **Localización global y seguimiento:** [Pega aquí tu enlace de YouTube]
- **Prueba de secuestro / reinicio (opcional):** [Pega aquí tu enlace de YouTube]

### Resumen de resultados en ejecución
En las pruebas realizadas en `Vacuums House`, el algoritmo converge rápido, mantiene un error bajo durante todo el recorrido y adapta el número de partículas en las zonas más ambiguas:

| Fase de la ejecución | Iteraciones | Partículas | Error respecto a pose real | Tiempo por actualización |
| :--- | :--- | :--- | :--- | :--- |
| Convergencia inicial | `it 200 – 400` | `150` | `0.21 – 0.26 m` | `0.04 – 0.09 s` |
| Seguimiento estable | `it 1300 – 1500` | `150` | `0.06 – 0.12 m` | `0.04 – 0.08 s` |
| Adaptación KLD (zona estrecha) | `it 2950 – 3000` | `164 → 227` | `0.21 – 0.28 m` | `0.05 – 0.19 s` |
| Mejor precisión observada | `it 3550 – 3800` | `150` | **`0.03 – 0.17 m`** | `0.02 – 0.08 s` |
| Giro en esquina (habitación derecha) | `it 5150 – 5350` | `150 – 196` | `0.11 – 0.20 m` | `0.03 – 0.06 s` |

## 6. Conclusión
El filtro AMCL implementado localiza correctamente al robot por toda la casa combinando odometría y láser, reduciendo las partículas a `150` cuando está bien localizado y ampliándolas dinámicamente hasta `600` cuando aumenta la incertidumbre o necesita recuperarse. Todos los parámetros (ruidos `A1..A4`, `SIGMA`, `RAY_STEP`, umbrales de KLD y reinicio) se han ajustado de forma empírica hasta conseguir un buen equilibrio entre precisión (`~0.03–0.20 m` de error habitual) y fluidez en la simulación.
