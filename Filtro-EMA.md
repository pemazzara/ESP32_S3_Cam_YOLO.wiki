¿Cómo aplicar un filtro de suavizado exponencial (EMA) al ángulo de dirección en Python para evitar oscilaciones bruscas en los motores?

El filtro de suavizado exponencial (o promedio móvil exponencial, **EMA**) actúa como un filtro paso bajo (*low-pass filter*). Reduce el ruido de jitter proveniente del procesamiento de visión por computador ajustando el ángulo actual en función de la diferencia respecto al frame anterior.

La fórmula matemática es:

$$\theta_{\text{suavizado}} = \alpha \cdot \theta_{\text{nuevo}} + (1 - \alpha) \cdot \theta_{\text{anterior}}$$

Donde $\alpha \in (0, 1]$ es el factor de suavizado:

* **$\alpha$ alto ($\approx 0.5 - 0.8$):** Respuesta rápida, menor suavizado.
* **$\alpha$ bajo ($\approx 0.1 - 0.3$):** Respuesta muy suave y progresiva, introduce ligero retardo (*lag*).

---

### 1. Clase de Filtro EMA en Python

```python
class EMAFilter:
    def __init__(self, alpha=0.2, initial_value=90.0):
        self.alpha = alpha
        self.value = float(initial_value)

    def update(self, target_value: float) -> float:
        """Calcula y retorna el valor suavizado."""
        self.value = (self.alpha * target_value) + ((1.0 - self.alpha) * self.value)
        return self.value

    def reset(self, reset_value=90.0):
        """Reinicia el estado del filtro al centro (90°)."""
        self.value = float(reset_value)

```

---

### 2. Integración en el Bucle de Control

Inicializas el filtro fuera del bucle y filtras el ángulo calculando `angle_target` antes de enviarlo por WebSocket:

```python
# Inicialización (fuera del bucle)
# A 45 FPS, alpha = 0.20 a 0.25 ofrece un excelente balance entre suavidad y latencia (~50ms de lag)
angle_filter = EMAFilter(alpha=0.22, initial_value=90.0)

# -------------------------------------------------------------
# DENTRO DEL BUCLE PRINCIPAL (donde detectas la persona)
# -------------------------------------------------------------
if found and cx > 0 and cy > 0:
    person_lost_frames = 0
    person_visible = True

    # 1. Ángulo 'bruto' (RAW) desde la visión
    error_x = cx - FRAME_CENTER_X
    if abs(error_x) <= DEAD_ZONE_X:
        angle_raw = 90.0
    else:
        angle_raw = 90.0 + (error_x * Kp_angle)
        angle_raw = float(np.clip(angle_raw, 45.0, 135.0))

    # 2. Aplicar filtro EMA
    angle_smoothed = angle_filter.update(angle_raw)

    # 3. Velocidad
    error_h = TARGET_HEIGHT_PX - h
    speed_target = int(np.clip(80 + (error_h * 0.5), 80, 180)) if error_h > 30 else 0

    # 4. Enviar comando suavizado al robot
    last_command = (0x01, cx, cy, angle_smoothed, speed_target)
    robot.send_command(0x01, cx, cy, angle_smoothed, speed_target)

else:
    person_lost_frames += 1

    if person_visible and person_lost_frames > MAX_LOST_FRAMES:
        person_visible = False
        angle_filter.reset(90.0)  # Reajustar filtro al centro si se pierde al objetivo
        robot.send_command(0x00, 160, 160, 90.0, 0)

```

---

### 💡 Ajuste Fino para Robot de Bounding-Box

* **Tasa de refresco (45 FPS):** Dado que tienes un procesamiento rápido (cada frame toma $\approx 22\text{ ms}$), un $\alpha = 0.20$ promedia las variaciones en una ventana efectiva de aproximadamente 4-5 frames ($100\text{ ms}$), suficiente para absorber saltos repentinos del *bounding box* sin ralentizar la reacción ante giros reales.
* **EMA Adaptativo (Opcional):** Si el error de alineación es grande ($\vert{}error\_x\vert{} > 80\text{ px}$), puedes incrementar $\alpha$ temporalmente a $0.5$ para responder más rápido, y reducirlo a $0.15$ cuando la persona esté cerca del centro para eliminar cualquier micro-vibración del servo o motor.