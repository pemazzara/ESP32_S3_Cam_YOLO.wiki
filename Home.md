Welcome to the ESP32_S3_Cam_YOLO wiki!

Se trata de un sistema que maneja un carro de dos ruedas mediante la Web. Tengo dos procesadores Esp32-S3 conectados entre si por SPI. El esclavo: 

1) lee tres sensores tof fijos (frente, izquierda y derecha) y dos encoders de las ruedas 

2) maneja los motores mediante PID en base a comandos del máster y 

3) envía al máster las lecturas de los sensores. El máster a su vez tiene una cámara, manda las imágenes por WebSockets a una página web que controla el sistema.

Combinar encoders (odometría) con sensores TOF es una técnica clásica en robótica para construir un mapa del entorno y estimar la posición del robot (lo que se conoce como SLAM – Localización y Mapeo Simultáneos).
Vamos a potenciar específicamente el ESP32 esclavo para que, además de enviar datos crudos, procese localmente la fusión sensorial y envíe al maestro información de más alto nivel.

1. Odometría (encoders)
   · A partir de los pulsos de las ruedas calculas el desplazamiento lineal y el giro.
   · Integrando en el tiempo obtienes una estimación de la posición (x, y) y la orientación (θ) del robot.
   · Problema: la odometría acumula error con la distancia (deriva).
2. Sensor TOF
   · Mide la distancia a objetos en una dirección concreta.
   · Si el sensor está fijo mirando hacia adelante, obtienes un punto (distancia, ángulo=0).
   · Si el sensor gira (ej. montado en un servomotor) o tienes varios, obtienes múltiples puntos.
3. Fusión
   · Toma la posición estimada (x, y, θ) y la distancia medida (d) con su ángulo relativo (α).
   · Proyecta ese punto al sistema de coordenadas global:
     ```
     x_obj = x + d * cos(θ + α)
     y_obj = y + d * sin(θ + α)
     ```
   · Vas acumulando esos puntos en un mapa (por ejemplo, una cuadrícula de ocupación) para construir una representación del entorno.

Cómo implementarlo en tu sistema actual

Ya tienes:

· Encoders leyendo pulsos (50 Hz).
· Control de motores con FreeRTOS.
· Variables atómicas para compartir datos entre tareas.

Solo necesitas añadir:

1. Lectura del sensor TOF (ej. VL53L1X por I2C) en otra tarea.
2. Cálculo de odometría (integrar desplazamientos) a partir de los mismos pulsos que ya usas para el PID.
3. Transformación de coordenadas y acumulación en un mapa simple.

Paso 1: Añadir el sensor TOF

Conecta un VL53L0X/VL53L1X al I2C del ESP32. Usa una librería como Adafruit_VL53L1X o SparkFun_VL53L1X. Crea una tarea que lea la distancia cada 50-100 ms.

```cpp
#include <Adafruit_VL53L1X.h>
Adafruit_VL53L1X tof;

std::atomic<uint16_t> distance_mm{0};
std::atomic<bool> new_tof_data{false};

void tofTask(void *pv) {
    while (1) {
        if (tof.dataReady()) {
            int16_t d = tof.distance();
            if (d > 0) {
                distance_mm.store((uint16_t)d, std::memory_order_release);
                new_tof_data.store(true, std::memory_order_release);
            }
            tof.clearInterrupt();
        }
        vTaskDelay(pdMS_TO_TICKS(50));
    }
}
```

Paso 2: Calcular odometría con los mismos pulsos    

Ya estás leyendo pulsos en updateControl(). Puedes duplicar esa lectura (o mejor, compartir los pulsos acumulados) para una tarea de odometría. Como usas exchange(0), los pulsos se resetean cada 20 ms. Puedes guardar una copia antes de resetear en una variable global atómica.

Por ejemplo, en motorTask (o en una nueva tarea) captura los pulsos y calcula el desplazamiento:

```cpp
// Variables de odometría (globales)
std::atomic<float> robotX{0}, robotY{0}, robotTheta{0};
const float WHEEL_RADIUS = 0.05; // metros
const float WHEEL_BASE = 0.20;   // separación entre ruedas
const float PULSES_PER_REV = ENCODER_PPR * GEAR_RATIO; // pulsos por revolución completa de la rueda
const float DIST_PER_PULSE = (2.0 * PI * WHEEL_RADIUS) / PULSES_PER_REV;

void updateOdometry(uint32_t pulsesL, uint32_t pulsesR) {
    float dLeft = pulsesL * DIST_PER_PULSE;
    float dRight = pulsesR * DIST_PER_PULSE;
    float dCenter = (dLeft + dRight) / 2.0;
    float dTheta = (dRight - dLeft) / WHEEL_BASE;
    
    float theta = robotTheta.load();
    float x = robotX.load();
    float y = robotY.load();
    
    x += dCenter * cos(theta);
    y += dCenter * sin(theta);
    theta += dTheta;
    // Normalizar theta a [-π, π]
    theta = atan2(sin(theta), cos(theta));
    
    robotX.store(x, std::memory_order_release);
    robotY.store(y, std::memory_order_release);
    robotTheta.store(theta, std::memory_order_release);
}
```


Llamas a esta función en motorTask justo después de capturar los pulsos (antes de resetearlos) o en una tarea separada que se sincronice con updateControl.

Paso 3: Fusionar y construir el mapa

En una tarea de mapeo (puede ser de baja prioridad, cada 200 ms), tomas la posición actual y la distancia TOF, y agregas un punto al mapa.

Podrías almacenar una cuadrícula de ocupación simple:

```cpp
#define MAP_WIDTH 100  // celdas
#define MAP_HEIGHT 100
#define RESOLUTION 0.05 // 5 cm por celda
int8_t occupancyGrid[MAP_WIDTH][MAP_HEIGHT] = {0}; // 0=desconocido, 100=ocupado

void mappingTask(void *pv) {
    while (1) {
        if (new_tof_data.load(std::memory_order_acquire)) {
            uint16_t d = distance_mm.load(std::memory_order_acquire);
            new_tof_data.store(false);
            
            float x = robotX.load();
            float y = robotY.load();
            float theta = robotTheta.load();
            
            // Asumiendo sensor TOF apunta al frente (α=0)
            float objX = x + (d / 1000.0) * cos(theta);
            float objY = y + (d / 1000.0) * sin(theta);
            
            // Convertir a índices de grid
            int gridX = (int)(objX / RESOLUTION) + MAP_WIDTH/2;
            int gridY = (int)(objY / RESOLUTION) + MAP_HEIGHT/2;
            if (gridX >= 0 && gridX < MAP_WIDTH && gridY >= 0 && gridY < MAP_HEIGHT) {
                occupancyGrid[gridX][gridY] = 100; // marcar como ocupado
                // Opcional: marcar celdas intermedias como libres (ray casting)
            }
        }
        vTaskDelay(pdMS_TO_TICKS(200));
    }
}
```

Desafíos a tener en cuenta

· Deriva de la odometría: los errores se acumulan. Para mitigarlo, puedes reiniciar la posición con marcas externas (beacons, cámara, etc.) o usar filtros de Kalman si tienes más sensores.
· Sincronización temporal: el TOF y los encoders deben estar alineados en el tiempo. Leer ambos en la misma tarea o usar timestamps ayuda.
· Precisión del TOF: los sensores VL53L1X tienen un campo de visión (FoV) de unos 15-27°, por lo que una sola medición te da un cono, no un punto fino. Puedes usar varios sensores o un servo para escanear.
· Múltiples obstáculos: para mapear áreas más amplias necesitas girar el robot o el sensor.

Posible extensión de tu arquitectura

Podrías añadir una nueva tarea fusionTask que lea los datos de odometría (posición) y del TOF (distancia), y publique en una cola los puntos del mapa. Incluso podrías enviarlos por WiFi a un PC para visualizarlos en tiempo real.

Si me dices qué sensor TOF concreto tienes y si el sensor está fijo o sobre un servomotor, puedo darte un ejemplo más preciso y ayudarte a integrarlo sin romper tu excelente estructura actual.
Arquitectura actual vs. mejorada

Actual (Esclavo → Maestro):

```
Encoders → Pulsos crudos → SPI → Maestro
TOFs    → Distancias mm → SPI → Maestro
```
Propuesta mejorada (Esclavo → Maestro):

```
Encoders → Pulsos → Odometría (x,y,θ) ┐
TOFs    → Distancias                ├→ Fusión local → Mapa de ocupación → SPI → Maestro
                                     └→ Detección de obstáculos