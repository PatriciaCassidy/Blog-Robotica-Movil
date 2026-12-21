# P6: Autolocalización Monte Carlo Adaptativa (AMCL) con láser

## 1. Enunciado y objetivos
El objetivo de esta práctica es programar un robot aspiradora equipado con un sensor láser y odometría para que sea capaz de autolocalizarse de forma fiable en un entorno doméstico cuyo mapa conocemos de antemano.

Frente a los métodos puramente geométricos, se ha optado por un enfoque probabilístico basado en un **filtro de partículas adaptativo (AMCL)**, que mantiene en cada instante una población de hipótesis sobre la posición y orientación $(x, y, \theta)$ del robot junto con un peso que estima su probabilidad. Los objetivos principales que cubre el código son:
- **Modelo de observación láser:** compara las lecturas reales del sensor con las distancias teóricas que se observarían desde la posición de cada partícula sobre el mapa conocido.
- **Modelo de movimiento:** actualiza la posición de las partículas aplicando los incrementos de odometría del robot junto con ruido gaussiano para modelar el error del movimiento.
- **Remuestreo por ruleta:** genera las poblaciones sucesivas seleccionando con mayor probabilidad las partículas más verosímiles y añadiendo un pequeño ruido térmico para seguir explorando.
- **Recuperación ante degeneración:** detecta si la nube ha convergido en una zona equivocada o si el robot se ha perdido/secuestrado, inyectando partículas aleatorias (**Augmented-MCL**) y reiniciando la población si es necesario.
- **Población dinámica (adaptativa):** ajusta el tamaño de la población sobre la marcha (**KLD-Sampling** con histéresis), reduciéndola cuando el robot está bien localizado para ahorrar coste computacional y aumentándola cuando crece la incertidumbre.
- **Estimación y visualización continua:** entrega y muestra en pantalla la pose estimada junto con la nube de partículas en cada ciclo.

## 2. Fundamento teórico
En los apuntes de clase se plantea la autolocalización probabilística como un problema de **fusión bayesiana** sobre el espacio de poses del robot $(x, y, \theta)$:
1. En una **localización discretizada en rejilla** (*grid localization*), el mapa se divide en miles de celdillas fijas y se calcula la probabilidad de cada una en cada iteración. Esto es exacto, pero muy costoso en memoria y tiempo de cómputo porque se evalúan constantemente zonas donde es imposible que esté el robot.
2. En la **localización muestreada (Monte Carlo / MCL)**, la función de densidad de probabilidad se aproxima mediante una nube de **partículas** $\{ (x_i, y_i, \theta_i, w_i) \}_{i=1}^{N}$. La densidad de partículas en una zona representa la probabilidad de que el robot esté allí. Esto permite concentrar el cálculo únicamente en las zonas plausibles del mapa.
3. Cada iteración del filtro sigue un ciclo de dos pasos:
   - **Predicción (modelo de movimiento):** tras cada desplazamiento del robot, *"la probabilidad se desplaza y se dispersa un poco"*. Se aplica el incremento de odometría a todas las partículas y se añade ruido para reflejar la incertidumbre por deslizamiento o irregularidades del suelo.
   - **Corrección (modelo de observación):** cuando llega una nueva lectura del láser, se actualiza el peso $w_i$ de cada partícula según lo bien que coincida la observación real con la teórica esperada desde $(x_i, y_i, \theta_i)$ en el mapa.
4. Para evitar que la mayoría de partículas acaben con peso casi nulo, se aplica el **remuestreo por ruleta** (*roulette wheel selection*), clonando con más frecuencia las partículas probables y descartando las improbables.
5. Finalmente, la versión **adaptativa (AMCL)** incorpora la idea de que no hace falta el mismo número de partículas al arrancar (incertidumbre máxima en toda la casa) que cuando el robot ya sabe dónde está (nube concentrada en un único modo).

## 3. API utilizada
- **Básicos de Unibotics:** `HAL`, `WebGUI`, `Frequency`.
- **Funciones del robot y mapa:** `HAL.getLaserData()`, `HAL.getOdom()`, `HAL.setV()`, `HAL.setW()`, `WebGUI.getMap()`, `WebGUI.poseToMap()`, `WebGUI.showParticles()`, `WebGUI.showPosition()`.
- **Depuración (solo para medir el error real):** `HAL.getPose3d()` (no interviene en el filtro; únicamente se usa cuando `DEBUG_TRUTH = True`).
- **Librerías:** `math`, `time`, `resource`, `numpy`.

## 4. Cómo funciona el algoritmo

### 4.1. Mapa y cambio de coordenadas
Cargamos la imagen del mapa con `WebGUI.getMap()` y la pasamos a escala de grises: los píxeles oscuros (`< 128`) se marcan como pared y los claros como suelo libre. Además, **engordamos 1 píxel las paredes** (dilatación simple en las 4 direcciones) para evitar que en el trazado de rayos algún rayo se cuele a través de muros finos o esquinas en diagonal.

Para no llamar a `WebGUI.poseToMap()` miles de veces por segundo, calculamos una transformación afín (`M_W2P` y su inversa `M_P2W`) usando 3 puntos de referencia al inicio del programa. Así, convertir de metros a píxeles y viceversa se hace de golpe con `numpy` usando escalares en `float32`.

### 4.2. Población inicial (localización global)
Como al principio no tenemos información previa de la pose del robot, nos encontramos en el problema de **localización global**. La función `sample_free()` reparte **`N_MAX = 800`** partículas de forma uniforme únicamente sobre el espacio libre del mapa, con orientación aleatoria entre $-\pi$ y $\pi$ y el mismo peso inicial ($1 / N_{MAX}$).

Al arrancar la simulación es normal ver **dos iconos de robot** en el mapa 2D: uno es el robot real que pinta el simulador y el otro es nuestra estimación (`WebGUI.showPosition()`). Al principio salen separados porque las partículas están repartidas por toda la casa; en cuanto el filtro converge, se superponen.

### 4.3. Actualización condicionada al movimiento
El filtro solo ejecuta el ciclo completo de predicción, corrección y remuestreo cuando la odometría indica que el robot ha avanzado más de **0.08 m** (`UPDATE_DIST`) o girado más de **6°** (`UPDATE_ANGLE`) desde la última actualización. Si remuestreáramos estando parados, no estaríamos añadiendo información nueva y la nube de partículas colapsaría prematuramente por el propio ruido del muestreo.

### 4.4. Modelo probabilístico de movimiento
En `motion_update()` se descompone el incremento de odometría entre la posición anterior y la actual en tres parámetros: giro inicial (`rot1`), traslación (`trans`) y giro final (`rot2`). A cada partícula se le aplica ese mismo movimiento sumándole ruido gaussiano proporcional a lo que se ha movido (coeficientes `A1..A4`):
- Un avance recto añade incertidumbre principalmente en distancia y algo en ángulo.
- Un giro añade incertidumbre en orientación.
De este modo, la nube se desplaza siguiendo al robot pero también se abre ligeramente, cubriendo los posibles errores de la odometría.

### 4.5. Modelo probabilístico de observación láser
Es la parte que implementa la corrección bayesiana comparando lo que ve el sensor real con lo que debería ver cada partícula en el mapa:
- **Submuestreo:** en vez de comparar los 180 rayos del láser, cogemos **18 rayos** repartidos uniformemente (uno cada 10°), recortados a un alcance máximo de **6.0 m** (`MAX_RANGE`).
- **Láser teórico (ray-casting por bloques):** de forma vectorizada con `numpy` y procesando en bloques de **`CHUNK = 150`** partículas en `float32` (para limitar el consumo de memoria y evitar picos de CPU), se lanzan los 18 rayos en pasos de **0.08 m** (`RAY_STEP`) hasta chocar con una pared del mapa.
- **Comparación (distancia Manhattan):** siguiendo la teoría de clase, se calcula la diferencia media absoluta entre el láser real y el teórico (recortando cada rayo a `DIFF_CLIP = 1.0 m` para que un obstáculo no mapeado no hunda a una partícula buena). Con esa distancia $d$, la verosimilitud se obtiene como:
  $$p(\text{obs} \mid \text{pose}) = e^{-d / \sigma}$$
  con $\sigma = 0.25$.
- Cualquier partícula que caiga dentro de una pared recibe directamente peso `0`.

### 4.6. Remuestreo por ruleta y ruido térmico
Una vez actualizados los pesos, los normalizamos para que sumen 1 y aplicamos el **algoritmo de la ruleta** (`roulette()`): mediante la suma acumulada (`np.cumsum`) y búsqueda binaria (`np.searchsorted`), cada partícula ocupa un sector proporcional a su peso. Las partículas con más peso tienen más probabilidad de copiarse en la siguiente generación y las de peso bajo desaparecen.

Justo después añadimos un pequeño **ruido térmico** (`JITTER_XY = 0.02 m`, `JITTER_YAW = 0.015 rad`) para evitar el problema de los clones idénticos (*sample impoverishment*): si todas las copias cayeran en el mismo punto exacto, la población dejaría de explorar alrededor de la pose estimada.

### 4.7. Población adaptativa (KLD-Sampling con histéresis), modo fijado y recuperación
- **Calidad de la nube:** en lugar de usar la media global (que se vería hundida por partículas aleatorias o unos pocos rayos raros), se calcula la calidad como la media del **tercio mejor** de verosimilitudes.
- **KLD-Sampling con histéresis:** `kld_particles()` divide el espacio en celdas de `0.45 m x 0.45 m x 25°` y cuenta cuántas celdas distintas ($k$) ocupan las partículas. Con esto calcula el tamaño ideal $n_{KLD}$. Para evitar cambios bruscos de tamaño en cada ciclo, se usa histéresis:
  - Si `calidad < Q_LOW (0.12)`: la población sube rápido (`x1.5`) hasta `N_MAX = 800`.
  - Si `calidad > Q_HIGH (0.25)`: baja suavemente (`x0.9`) hasta `max(n_kld, N_MIN)` con `N_MIN = 150`.
  - Entre ambos valores se mantiene estable.
- **Augmented-MCL (recuperación ante modos equivocados):** se mantienen dos medias exponenciales de verosimilitud, una lenta (`ALPHA_SLOW = 0.05`) y una rápida (`ALPHA_FAST = 0.5`). Si la verosimilitud reciente cae de golpe respecto a la histórica, se inyectan partículas aleatorias en el espacio libre (una base de `RANDOM_FRAC = 0.01` más un extra de hasta `MAX_INJECT = 0.10`) **antes de pesar**, de modo que solo sobreviven al remuestreo las que realmente encajan con el láser.
- **Modo *fijado* y reinicio aleatorio:** tras `LOCK_ITERS = 15` actualizaciones seguidas con calidad superior a `Q_HIGH`, se asume que el robot está bien localizado: se deja de inyectar ruido aleatorio y se aumenta la paciencia antes de reiniciar (`LOST_ITERS_LOCKED = 25`). Si la nube está concentrada (`k < 30` celdas) y la calidad cae por debajo de `LOST_MEAN = 0.10` de forma sostenida (`LOST_ITERS = 6`, o `25` si está fijado), se considera que la población ha degenerado y se reinicia con 800 partículas aleatorias.

### 4.8. Estimación de la pose y visualización
En los apuntes se advierte que hacer una media simple de todas las partículas falla cuando existen varios grupos (modos) en habitaciones distintas, ya que la media caería en medio de una pared. Por ello, `estimate_pose()` busca la **celda de `0.5 m` con mayor densidad de partículas** y promedia solo las que están en esa zona. Para el ángulo `yaw` se usa la media circular (`atan2` de la media de senos y cosenos) para evitar saltos al cruzar entre $\pi$ y $-\pi$.

En la visualización con `WebGUI.showParticles()`, se escalan los pesos respecto al máximo (`w / w.max()`) porque el visor usa el peso como opacidad y con pesos normalizados ($1/N$) serían casi invisibles. Para no saturar el navegador, la pose estimada se publica en cada iteración, pero la nube de partículas solo se envía cuando el filtro se ha actualizado.

### 4.9. Conducción reactiva
Para que el filtro reciba observaciones variadas y pueda deshacer ambigüedades entre habitaciones parecidas, `reactive_drive()` hace que el robot avance a `0.5 m/s` centrándose suavemente según las distancias izquierda/derecha. Si detecta un obstáculo frontal a menos de `0.7 m`, gira en el sitio (`0.8 rad/s`) hacia el lado más despejado hasta tener el paso libre (`> 1.3 m`).

## 5. Problemas encontrados y mejoras realizadas
1. **Orientación de los ejes en `poseToMap()`:** al principio las partículas no encajaban con las paredes porque `WebGUI.poseToMap()` devuelve `[fila, columna]` en lugar de `[columna, fila]`. Se corrigió con el flag `POSE_TO_MAP_IS_ROW_COL = True`.
2. **Coste computacional y picos de memoria:** procesar el trazado de rayos de todas las partículas a la vez en `float64` y enviar la nube al navegador 20 veces por segundo provocaba retrasos. Procesar en bloques (`CHUNK = 150`) con `float32`, usar una rejilla de `0.5 m` ($O(N)$) para estimar la pose y dibujar partículas solo al actualizar dejó el tiempo estable en `0.02–0.04 s` (cuando converge) y la memoria plana en `~177 MB`.
3. **Medición real de `Elapsed`:** la impresión en terminal mostraba `0.00` en las iteraciones donde el robot no se movía lo suficiente para actualizar. Se añadió `last_elapsed` para mostrar siempre el tiempo que tardó la última actualización real del filtro.
4. **Falsos positivos por simetría del mapa:** en alguna ejecución puntual, al haber pasillos parecidos en *Vacuums House*, el filtro puede concentrarse inicialmente en una zona equivocada. Es una limitación conocida del método en entornos simétricos; se mitiga combinando `N_MAX = 800`, la inyección de `Augmented-MCL` y el reinicio aleatorio tras pérdida sostenida.

## 6. Resultados y vídeos

### Vídeos de la solución
- **Localización global, seguimiento y adaptación KLD:** `[Pega aquí tu enlace de YouTube]`
  - `00:08–00:22`: localización global inicial con 800 partículas y convergencia.
  - `00:38–01:18`: seguimiento estable con 150 partículas (`Elapsed: 0.02–0.04 s`).
  - `01:20–01:30`: aumento dinámico de partículas (`150 → 300`) en zona de giro/esquina.
- **Prueba de secuestro / reinicio (opcional):** `[Pega aquí tu enlace de YouTube]`

### Resumen de resultados en ejecución
En las pruebas realizadas en *Vacuums House*:

| Fase de la ejecución | Partículas | Memoria | Tiempo por actualización (`Elapsed`) |
| :--- | :---: | :---: | :---: |
| Localización global inicial | 800 | ~177.4 MB | 0.11 – 0.32 s |
| Convergencia hacia el robot | 800 → 207 | ~177.4 MB | 0.05 – 0.19 s |
| Seguimiento estable | 150 | ~177.4 MB | 0.02 – 0.04 s |
| Giro / aumento de incertidumbre | 150 → 300 | ~177.4 MB | 0.02 – 0.07 s |

## 7. Conclusión
El filtro AMCL implementado resuelve el problema de la autolocalización en un entorno doméstico combinando odometría y láser de forma probabilística, aplicando todos los conceptos vistos en clase: población de partículas, modelo de movimiento con ruido, modelo de observación láser por distancia Manhattan, remuestreo por ruleta con ruido térmico, adaptación dinámica del tamaño de la población (KLD-Sampling) y recuperación ante degeneración (Augmented-MCL y reinicio aleatorio).

Todos los parámetros (`A1..A4`, `SIGMA`, `RAY_STEP`, umbrales de histéresis, KLD y reinicio) se han ajustado de forma empírica hasta lograr un buen equilibrio entre velocidad de convergencia, precisión y fluidez en la simulación (reduciendo a `150` partículas con `0.02–0.04 s` por actualización una vez localizado).
