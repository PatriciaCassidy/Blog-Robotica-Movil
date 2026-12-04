# Práctica 5: Mapa de ocupación probabilístico con láser (Laser Mapping)

## 1. Introducción

El objetivo de esta práctica es programar un robot equipado con un sensor láser y con autolocalización (`HAL.getOdom`) para que construya, de forma autónoma, un mapa de ocupación probabilístico en forma de rejilla de la nave industrial en la que se encuentra. El resultado se muestra en la interfaz con `WebGUI.setUserMap()`.

El problema tiene dos partes que se resuelven a la vez:

- **Exploración:** el robot debe deambular por el entorno visitando las zonas aún no exploradas hasta cubrirlo por completo, sin chocar.
- **Construcción del mapa:** con cada barrido del láser se actualiza una rejilla de ocupación usando un modelo sensorial probabilístico y la regla de Bayes para combinar las evidencias, con mecanismos de saturación para que la inercia de la creencia no sea excesiva.

La solución está realizada en Python y utiliza únicamente `HAL`, `WebGUI` y `Frequency` junto con `numpy` y `math`. Además, se ha probado la misma técnica con una odometría con más ruido, añadido por software sobre `HAL.getOdom`, para comprobar cómo se deteriora el mapa al empeorar la localización.

## 2. Planteamiento del problema

### 2.1. La rejilla y el sistema de coordenadas

El mapa es una imagen de 1500x970 píxeles. Cada celda guarda su creencia de ocupación en forma de **log-odds** (`grid`), con valor 0 para "desconocido" (probabilidad 0,5), y hay una máscara booleana (`visto`) con las celdas observadas alguna vez por el láser. Una tercera matriz (`pasado`) marca por dónde ha pasado el robot.

Las posiciones del robot vienen en metros y la rejilla se indexa en píxeles. La conversión se hace con una transformación afín que se calibra una sola vez al inicio con `WebGUI.poseToMap()`. Como esa función redondea a píxeles enteros, la calibración se hace con puntos separados 10 m y se divide después, de forma que no se acumule el error de redondeo:

`A = [px(10, 0) − px(0, 0), px(0, 10) − px(0, 0)] / 10`

Con `A` y su inversa se pasa de metros a píxeles y viceversa, y se obtiene la escala en píxeles por metro (`PX_M`).

### 2.2. Lectura del láser

La función `lee_laser()` devuelve las distancias, los ángulos y el instante de simulación (`timeStamp`). Hay que tener en cuenta que `HAL` suma 90º a los ángulos del láser, por lo que se restan para que el ángulo 0 sea el frente del robot. El instante de simulación se usa como reloj de toda la aplicación (en lugar del tiempo real) y para detectar cuándo llega un barrido nuevo.

La función `hueco(dist, ang, rumbo)` calcula la distancia libre en un pasillo con el ancho del robot (`ANCHO = 0.35 m` a cada lado) en una dirección dada: se pasan los puntos del láser a un sistema alineado con ese rumbo y se toma el más cercano que esté delante y dentro del pasillo. Se utiliza para saber si se puede avanzar, para detectar choques inminentes y para esquivar.

## 3. Construcción del mapa

### 3.1. Modelo sensorial

El láser se abre muy poco angularmente, así que se utiliza la **geometría axial**: cada rayo es una línea recta.

- Las celdas que atraviesa el rayo antes del impacto aportan evidencia de **vacío**, con `p(ocupada) = 0,30`, es decir, `L_FREE = −0,85`.
- La celda donde termina el rayo aporta evidencia de **ocupación**, con `p(ocupada) = 0,80`, es decir, `L_OCC = +1,4`.
- Si el rayo no devuelve eco (infinito o alcance máximo) solo aporta vacío y no se marca ninguna celda como ocupada. El alcance considerado es el real del láser de este robot, `RANGO = 3,5 m`.

Cada rayo se muestrea cada píxel (`RADIOS`), y se deja un margen de 6 cm antes del impacto para que el borde de la pared no quede marcado como libre. Si una celda es a la vez atravesada por un rayo e impacto de otro en el mismo barrido, manda el impacto.

### 3.2. Regla de Bayes

La actualización de cada celda es la regla de Bayes en forma de razón de probabilidades vista en teoría:

`ρ_mapa(t) = ρ_obs / ρ_apriori · ρ_mapa(t−1)`

Con probabilidad a priori 0,5 se cumple `ρ_apriori = 1`, y al tomar logaritmos el producto se convierte en una **suma**: la creencia de cada celda es la suma de los log-odds de todas sus observaciones. Esto evita multiplicar probabilidades y simplifica el código: `g[libres] += L_FREE` y `g[ocupadas] += L_OCC`. Para dibujar, la creencia se convierte de nuevo en probabilidad y en color (`(1 − p) · 255`): negro es ocupado, blanco es libre y gris es desconocido.

Todos los rayos de un barrido se procesan a la vez con `numpy`, y cada celda suma como máximo una vez por barrido, para que un mismo barrido no cuente varias veces la misma evidencia.

### 3.3. Saturación

Si la creencia pudiera crecer sin límite, para cambiar de opinión una celda necesitaría tantas lecturas contrarias como acumuló (la inercia de la aproximación probabilística vista en clase). Por eso, los log-odds se limitan al rango `[−L_MAX, +L_MAX]` con `L_MAX = 4` (probabilidad en torno a 0,02 y 0,98). Con ese tope bastan unas 5 lecturas de vacío para que una celda saturada como ocupada deje de serlo, y tres de ocupación para el cambio contrario. Es decir, se incorpora antes un obstáculo que un hueco, como ocurre en el enfoque histogramático.

### 3.4. Cuándo se integra un barrido

Para que las evidencias sean independientes y no se degrade el mapa con la localización, un barrido solo se integra si:

- es un barrido nuevo (`timeStamp` distinto del anterior),
- el robot no está girando rápido (`|W| ≤ 1 rad/s`), porque el error de orientación de la odometría se multiplica con la distancia a la pared,
- y el robot se ha movido más de 5 cm o girado más de 0,1 rad desde el último barrido integrado.

## 4. Exploración

### 4.1. Mapa grueso

Para decidir, el mapa se agrupa en celdas de 8x8 píxeles (`mapa_grueso()`): una celda gruesa es **ocupada** si alguna de sus celdas supera un log-odds de 1,0, **vista** si alguna ha sido observada y **libre** si está vista, tiene alguna celda claramente libre y no es ocupada. Trabajar a este nivel evita los huecos que dejan los rayos entre sí y reduce mucho el coste de las decisiones.

### 4.2. Barrido por pasadas

La exploración principal es un barrido de tipo "cortacésped", pensado para una nave con pasillos entre estanterías, mediante una máquina de estados:

- **RUNNING:** avanza en línea recta siguiendo el rumbo de la pasada (`yaw_run`). La velocidad depende de la distancia libre delante, con un suelo de 0,35 m/s. Si hay un obstáculo a menos de `D_FRENTE = 0,75 m`, elige hacia qué lado desplazarse.
- **SPINNING:** gira 90º hacia ese lado.
- **RUNNING_SIDE:** se desplaza lateralmente `D_PASO = 1 m`, que es la separación entre pasadas.
- **SPINNING_2:** gira otros 90º para encarar la pasada contraria.

La elección del lado (`decide()`) usa el propio mapa: para cada lado se examinan puntos hasta 4 m, en pasos de 30 cm. Si aparece una pared cerca (a menos de 1,3 m) el lado se descarta; si no, se cuenta cuántas celdas **aún no se han visto**. El robot se desplaza hacia donde hay más zona sin explorar. Si los dos lados están cerrados (callejón), da media vuelta, y si hay empate alterna el lado.

### 4.3. Ir a la zona gris más cercana (GOTO)

Un barrido por pasadas deja huecos en zonas de formas irregulares. Para completarlos, cuando el barrido deja de descubrir mapa (menos de 1500 celdas nuevas en `T_NUEVO = 8 s` de simulación), cuando no hay sitio para otra pasada o tras un choque, se pasa al estado **GOTO**:

- `elige_objetivo()` busca las celdas **blancas que tocan una zona gris**, es decir, las fronteras entre lo explorado y lo no explorado, y descarta las que ya se han pisado (`pasado`) o se han dado por inalcanzables (`descartados`).
- De ellas se toma la más cercana con camino recto despejado de obstáculos, mirando las 60 más próximas. Si no hay ninguna, se elige una de las 60 más cercanas al azar.
- `esquiva()` busca la dirección con hueco suficiente más parecida a la del objetivo, probando desvíos cada vez mayores a ambos lados, y se gira con `W = 2,5 · rumbo`.
- Se considera alcanzado a menos de 0,6 m. Si pasan 25 s sin llegar, el objetivo y sus vecinos se descartan. Al terminar, el rumbo se redondea a un múltiplo de 90º y se reanuda el barrido.
- Si no queda ninguna frontera alcanzable durante 40 iteraciones seguidas, se pasa al estado **FIN**, el robot se detiene y se imprime "Exploracion completada".

### 4.4. Choques y atascos

Si el robot intenta avanzar y hay un obstáculo a menos de `D_CHOQUE = 0,45 m`, o apenas se ha movido (menos de 15 cm en 1,5 s), pasa al estado **BACK**: marcha atrás durante 1 s (o hasta que detrás haya menos de 0,45 m) y después va a GOTO. Si el atasco ocurre yendo a un objetivo, este se descarta.

### 4.5. Control

La velocidad lineal se calcula como `V = VMAX · (frente − D_CHOQUE) / (2 − D_CHOQUE)`, limitada entre 0,35 m/s y `VMAX`: va rápido con el frente libre y frena al acercarse a un obstáculo. El giro en los estados de rotación es decidido, con un mínimo de 0,8 rad/s, y para mantener el rumbo en las pasadas se usa un control proporcional con W limitada a ±1 rad/s. Si el error de ángulo es grande, el robot gira sin avanzar.

## 5. Parámetros de la versión final

| Parámetro  | Valor    | Función                                            |
| ---------- | -------- | -------------------------------------------------- |
| `L_OCC`    | 1,4      | Evidencia de ocupado (p ≈ 0,80)                    |
| `L_FREE`   | −0,85    | Evidencia de libre (p ≈ 0,30)                      |
| `L_MAX`    | 4,0      | Saturación de la creencia                          |
| `RANGO`    | 3,5 m    | Alcance del láser                                  |
| `CS`       | 8 px     | Tamaño de la celda gruesa de exploración           |
| `VMAX`     | 1,5 m/s  | Velocidad lineal máxima                            |
| `WMAX`     | 2,0 rad/s| Velocidad angular máxima                           |
| `ANCHO`    | 0,35 m   | Medio ancho del pasillo del robot                  |
| `D_FRENTE` | 0,75 m   | Obstáculo delante: hay que girar                   |
| `D_CHOQUE` | 0,45 m   | Demasiado cerca: marcha atrás                      |
| `D_PASO`   | 1,0 m    | Separación entre pasadas del barrido               |
| `T_NUEVO`  | 8 s      | Sin descubrir mapa: ir a la zona gris              |
| `FREQ`     | 20 Hz    | Frecuencia pedida al bucle                         |

## 6. Funcionamiento del código final

En cada iteración del bucle principal se realizan los siguientes pasos:

1. Se leen el láser (con su instante de simulación) y la odometría (`ODOM()`).
2. Si ha llegado un barrido nuevo y el robot se ha movido y no gira deprisa, se integra en el mapa con el modelo axial y Bayes.
3. Se marca en `pasado` la zona alrededor del robot (unos 0,8 m).
4. Se ejecuta la máquina de estados: RUNNING, SPINNING, RUNNING_SIDE, SPINNING_2, BACK, GOTO o FIN.
5. Cada 8 s de simulación se comprueba si el barrido sigue descubriendo mapa; si no, se pasa a GOTO.
6. Se detectan choques y atascos, y en ese caso se pasa a BACK.
7. Se envían las órdenes con `HAL.setV()` y `HAL.setW()`, y se cambia de estado si procede.
8. Cada 10 iteraciones se muestra el mapa con `WebGUI.setUserMap()`, y se regula la frecuencia con `Frequency.tick(FREQ)`.

## 7. Problemas encontrados

- **Ángulos del láser.** Al principio se seleccionaban los rayos frontales por ángulo, y el programa se detenía con el error `zero-size array to reduction operation minimum`, porque no había ningún rayo en el rango esperado. `HAL` suma 90º a los ángulos del láser, por lo que hay que restarlos para que 0 sea el frente.
- **Redondeo de `poseToMap`.** Calibrar la conversión con 1 m daba una escala imprecisa, porque la función devuelve píxeles enteros. Se solucionó calibrando con 10 m.
- **Alcance del láser.** El láser de este robot llega a 3,5 m, menos de lo que se supuso en un principio, y eso cambia el tamaño de los huecos y la forma de decidir qué está explorado.
- **Exploración pseudoaleatoria insuficiente.** Una exploración como la de la aspiradora (avanzar, girar al azar) cubre el entorno pero repite zonas y puede dejar huecos. Por eso se pasó a un barrido por pasadas guiado por el propio mapa, que complementa con una búsqueda de fronteras blanco-gris.
- **Mapa deformado al girar.** Integrar barridos mientras el robot gira deprisa emborrona las paredes, porque un pequeño error de orientación se amplifica con la distancia. Se solucionó no integrando barridos con `|W| > 1 rad/s`.
- **Rayos que se solapan.** Sumar varias veces la misma evidencia de una celda en un mismo barrido hacía que se saturaran demasiado pronto, por lo que cada celda suma una vez por barrido.
- **Bucles y atascos.** Algunos objetivos son inalcanzables o el robot se queda pegado a una estantería. Se resolvió con la marcha atrás, el descarte de objetivos y los tiempos máximos.
- **Odometrías ruidosas inexistentes.** `HAL.getOdom2` y `HAL.getOdom3` no existen en esta versión de Unibotics y dan `AttributeError`. Se resolvió añadiendo ruido por software sobre `HAL.getOdom` (apartado 8.1).
- **Lentitud del simulador.** El RTF estuvo en torno a 0,11-0,14 y la aplicación funcionaba a unos 8 Hz en vez de los 20 Hz pedidos, así que los tiempos reales son mucho mayores que los simulados. Por eso todos los temporizadores del programa usan el tiempo de simulación.

## 8. Resultados

Con `HAL.getOdom` el robot recorre toda la nave y construye un mapa completo y limpio, con los pasillos en blanco, las paredes y estanterías en negro y el exterior en gris. La exploración se completa en aproximadamente **2 min 49 s de tiempo simulado**, que en tiempo real fueron unos 15 minutos por la lentitud del simulador.  


<img width="2736" height="1558" alt="image" src="https://github.com/user-attachments/assets/bbb7ac5f-dae9-46df-804b-d10a76a6d520" />


### 8.1. Prueba con odometría ruidosa

El enunciado propone repetir la construcción del mapa con localizaciones más ruidosas (`HAL.getOdom2` y `HAL.getOdom3`). Esas funciones no existen en la versión de Unibotics utilizada, por lo que el ruido se ha **añadido por software** sobre `HAL.getOdom`.

Para ello, la línea `ODOM = HAL.getOdom` se sustituye por una función `ODOM()` que simula una odometría real. En cada iteración calcula cuánto se ha movido y girado el robot entre dos lecturas de `HAL.getOdom` y suma ese avance a una posición estimada propia, pero con error:

- **Distancia recorrida:** se multiplica por `1 + N(0, SIG_D)`, un error relativo con distribución normal.
- **Giro:** se multiplica por `1 + N(0, SIG_W)`, y se añade un pequeño ruido aditivo de 0,0005 rad.

Como el error se integra paso a paso, se acumula con el tiempo (deriva), igual que en una odometría real, y la posición estimada se separa cada vez más de la verdadera. El mapa se construye colocando cada barrido del láser en esa posición estimada, y el resto del algoritmo no cambia: solo la fuente de localización. Se han probado tres niveles de ruido (con `SIG_W = 0,05` fijo en todas las pruebas con ruido), además de la referencia sin ruido:

| Prueba                 | `SIG_D` | `SIG_W` |
| ---------------------- | ------- | ------- |
| Sin ruido (`getOdom`)  | 0       | 0       |
| Ruido bajo             | 0,02    | 0,05    |
| Ruido medio            | 0,05    | 0,05    |
| Ruido alto             | 0,10    | 0,05    |

## 9. Conclusión

Se ha desarrollado un programa que explora de forma autónoma una nave industrial y construye un mapa de ocupación probabilístico en rejilla a partir del láser y de la odometría.

El mapa utiliza un modelo sensorial axial y la regla de Bayes en forma de log-odds, con saturación para limitar la inercia, y solo integra barridos nuevos cuando el robot se ha movido y no gira deprisa. La exploración combina un barrido por pasadas, que elige el lado donde hay más zona sin explorar, con una búsqueda de fronteras entre zonas blancas y grises que completa los huecos, además de la marcha atrás y el descarte de objetivos para no quedarse atascado.

La principal ventaja del enfoque es su sencillez y su robustez: cada celda se actualiza de forma independiente, se pueden fusionar evidencias ruidosas y el mapa se utiliza directamente para decidir adónde ir. Como contrapartida, la exploración es heurística y no garantiza cubrir todos los rincones en todos los mundos, el mapa es estático y 2D, y sobre todo depende de la calidad de la localización: sin SLAM, un error de odometría deforma el mapa, como se comprueba con la odometría a la que se ha añadido ruido. Una posible mejora sería corregir la posición del robot comparando cada barrido con el mapa ya construido.

## 10. Capturas y vídeo de demostración

### Capturas del simulador  

<img width="2040" height="1144" alt="image" src="https://github.com/user-attachments/assets/1b8e9c2d-89d2-4629-a02a-ddd589badf24" />


### Vídeo de demostración  





https://github.com/user-attachments/assets/b78271f5-dfa0-42c8-835c-cc71cc920bdd







