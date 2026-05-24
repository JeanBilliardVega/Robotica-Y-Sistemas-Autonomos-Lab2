# Robotica-Y-Sistemas-Autonomos-Lab2
**Integrantes:** Jean Billiard  
**Nombre del laboratorio:** Control y Estimación para Navegación con Evasión de Obstáculos

## Objetivo
Implementar un sistema de navegación reactiva para un robot e-puck en Webots, capaz de detectar obstáculos frontales mediante sensores infrarrojos y un filtro de Kalman 1D, y ejecutar maniobras de evasión (giro de 90°) para evitar colisiones.

## Descripción del robot y sensores utilizados
- **Robot:** e-puck (diferencial, dos ruedas).
- **Actuadores:** motores `left wheel motor` y `right wheel motor`.
- **Sensores de distancia:**  
  - `ps7` (frontal izquierdo)  
  - `ps0` (frontal derecho)  
  - Rango efectivo: aprox. 0.02 – 0.4 m.  
- **Encoders:** `left wheel sensor` y `right wheel sensor` para odometría.

## Frecuencia de muestreo empleada
- Paso de simulación: `TIME_STEP = 64 ms`.
- El filtro de Kalman se ejecuta en cada paso (15.625 Hz).  
- Los sensores se habilitan con el mismo período.

## Análisis de las señales registradas
Los sensores IR del e-puck entregan valores crudos (`raw`) inversamente proporcionales a la distancia:
- **Sin obstáculo:** raw ≈ 60 – 70 (valores bajos).
- **Obstáculo a 10‑15 cm:** raw ≈ 400 – 500 (valores altos).
- **Obstáculo muy cerca (< 5 cm):** raw > 1000.

Esta relación no lineal hace conveniente aplicar un filtro de Kalman directamente sobre la medición raw, evitando conversiones a metros que introducen ruido.

## Estimación del avance mediante encoders
La odometría se calcula con:  
`delta_l = (left_enc - prev_left_enc) * WHEEL_RADIUS`  
`delta_r = (right_enc - prev_right_enc) * WHEEL_RADIUS`  
`delta_s = (delta_l + delta_r) / 2.0`  
Este `delta_s` (desplazamiento lineal) se usa en la etapa de predicción del filtro de Kalman para actualizar la distancia estimada al obstáculo.

## Filtro simple aplicado
Previo al Kalman, se implementó un suavizado por media móvil de 3 muestras en las lecturas raw, pero se descartó por no manejar adecuadamente la incertidumbre de la odometría. Finalmente se optó directamente por el filtro de Kalman.

## Implementación del filtro de Kalman
Se diseñó un filtro de Kalman 1D para estimar el valor `raw` máximo de los dos sensores frontales (el que indica mayor proximidad).

**Variables de estado:**
- `raw_est`: valor raw estimado.
- `P`: covarianza del error de estimación.

**Parámetros:**  
- `Q = 0.01` (ruido del proceso)  
- `R = 0.05` (ruido de medición)

### Etapa de predicción
`raw_est_pred = raw_est_prev` (sin modelo de movimiento)  
`P_pred = P_prev + Q`

### Etapa de corrección
`K = P_pred / (P_pred + R)`  
`raw_est_corr = raw_est_pred + K * (z - raw_est_pred)`  
`P_corr = (1 - K) * P_pred`  
Donde `z` es el máximo de los dos sensores frontales (`max(rawL, rawR)`).

## Lógica de navegación reactiva implementada
La máquina de estados consta de tres modos:

1. **FORWARD** (avance recto)  
   - Se leen los sensores y se actualiza el filtro.  
   - Si `raw_est > OBSTACLE_THRESHOLD` (por ejemplo 300), se transita a `TURNING`.

2. **TURNING** (giro de 90°)  
   - Se gira en el lugar: `left_motor = +turn_speed`, `right_motor = -turn_speed`.  
   - Duración fija de `TURN_DURATION = 18` steps (≈1.15 s).  
   - Al terminar, se reinicia el Kalman y se pasa a `COOLDOWN`.

3. **COOLDOWN** (alejamiento ciego)  
   - El robot avanza recto sin evaluar sensores durante `COOLDOWN_STEPS = 20` pasos.  
   - Evita reaccionar al mismo obstáculo después del giro.  
   - Luego vuelve a `FORWARD`.

## Resultados obtenidos en los escenarios de prueba
- **Escenario 1 (pared frontal a 0.2 m):**  
  El robot detecta el aumento del raw, gira 90° hacia la derecha, avanza unos centímetros y continúa.  
- **Escenario 2 (múltiples obstáculos):**  
  Tras esquivar el primero, el cooldown permite alejarse lo suficiente para que el siguiente obstáculo active nuevamente el giro.  
- **Escenario 3 (sin obstáculos):**  
  El robot avanza en línea recta indefinidamente sin giros espurios.

## Análisis final y conclusiones
- El filtro de Kalman sobre los valores raw resultó eficaz para suavizar las lecturas y manejar la incertidumbre de la odometría.  
- La decisión de no convertir a metros evitó errores de calibración y simplificó el ajuste del umbral.  
- El período de cooldown después del giro es crítico para prevenir ciclos de evasión infinitos.  
- Se logró el objetivo de evasión reactiva con una implementación robusta y de bajo costo computacional.

## Instrucciones para ejecutar la simulación

### Para el mundo simple (`MiMundoJean(Simple)`):
1. Abrir Webots y cargar el mundo `MiMundoJean(Simple)`.
2. En la ventana de código de Webots, abrir el archivo `JeanController.c`.
3. Presionar `F7` (o usar la opción `Build` → `Build`) para compilar.
4. Hacer un `Reload` del mundo (desde el menú `Simulation` → `Reload` o con `Ctrl+Shift+R`). El robot comenzará a ejecutar el programa.

### Para el mundo complejo (`MiMundoJean(Complejo)`):
1. Abrir Webots y cargar el mundo `MiMundoJean(Complejo)`.
2. En la ventana de código, abrir el archivo `JeanController3.c`.
3. Compilar con `F7` (o `Build`).
4. Hacer `Reload` al mundo. El programa `JeanController3` se ejecutará automáticamente.
