La situación actual, es un sistema que se maneja mediante la Web. Tengo dos procesadores Esp32 conectados entre si por SPI. El esclavo 1) lee tres sensores tof fijos (frente, izquierda y derecha) 
 y dos encoders de las ruedas 2) maneja los motores mediante PID en base a comandos del máster y 3) envía al máster las lecturas de los sensores. El máster a su vez tiene una cámara, manda las imágenes por WebSockets a una página web que controla el sistema.
---
¡Excelente arquitectura! Tienes un sistema muy bien estructurado con división clara de responsabilidades entre los dos ESP32. Vamos a potenciar específicamente el ESP32 esclavo para que, además de enviar datos crudos, procese localmente la fusión sensorial y envíe al maestro información de más alto nivel.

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
```

Implementación en el ESP32 Esclavo

1. Estructura de datos para el mapa local

```cpp
// MappingTypes.h - Nuevo archivo para el esclavo
#pragma once
#include <stdint.h>

#define MAP_SIZE_X 50    // 50 celdas
#define MAP_SIZE_Y 50
#define CELL_SIZE_MM 100 // Cada celda = 10cm → mapa de 5m x 5m
#define MAX_OBSTACLES 10

// Punto en el mapa global
struct MapPoint {
    float x_m;      // metros
    float y_m;
    uint8_t confidence; // 0-255
};

// Mapa de ocupación compacto (1 byte por celda)
struct OccupancyGrid {
    uint8_t grid[MAP_SIZE_X][MAP_SIZE_Y]; // 0=libre, 255=ocupado, 127=desconocido
    float origin_x_m;  // Esquina inferior izquierda del mapa
    float origin_y_m;
    uint32_t timestamp_ms;
};

// Paquete de obstáculos detectados para enviar por SPI
struct ObstacleData {
    uint8_t count;  // Número de obstáculos
    struct {
        uint16_t distance_mm;   // Distancia
        int16_t angle_deg;      // Ángulo respecto al robot (0=frente, 90=izq, -90=der)
        uint8_t sensor_id;      // 0=frente, 1=izq, 2=der
    } obstacles[MAX_OBSTACLES];
};

// Datos de odometría y estado
struct RobotState {
    float x_m;
    float y_m;
    float theta_rad;
    float linear_vel_m_s;
    float angular_vel_rad_s;
    uint32_t timestamp_ms;
};
```

2. Tarea de odometría (basada en tus encoders existentes)

```cpp
// OdometryProcessor.h
#include "MappingTypes.h"
#include <atomic>
#include <math.h>

class OdometryProcessor {
private:
    // Parámetros físicos del robot (ajusta según tu robot)
    static constexpr float WHEEL_RADIUS_M = 0.0325;  // 32.5mm radio rueda
    static constexpr float WHEEL_BASE_M = 0.15;      // 150mm entre ruedas
    static constexpr float PULSES_PER_REV = 20.0;    // Pulsos por revolución del encoder
    static constexpr float DIST_PER_PULSE_M = (2.0 * M_PI * WHEEL_RADIUS_M) / PULSES_PER_REV;
    
    // Estado actual
    float x_m = 0.0f;
    float y_m = 0.0f;
    float theta_rad = 0.0f;
    float linear_vel = 0.0f;
    float angular_vel = 0.0f;
    
    SemaphoreHandle_t mutex;
    
public:
    void init() {
        mutex = xSemaphoreCreateMutex();
    }
    
    // Llamar cada 20ms con los pulsos acumulados
    void update(uint32_t pulsesLeft, uint32_t pulsesRight) {
        float dL = pulsesLeft * DIST_PER_PULSE_M;
        float dR = pulsesRight * DIST_PER_PULSE_M;
        float dCenter = (dL + dR) / 2.0f;
        float dTheta = (dR - dL) / WHEEL_BASE_M;
        
        xSemaphoreTake(mutex, portMAX_DELAY);
        
        // Actualizar posición
        x_m += dCenter * cosf(theta_rad);
        y_m += dCenter * sinf(theta_rad);
        theta_rad += dTheta;
        
        // Normalizar theta a [-π, π]
        theta_rad = atan2f(sinf(theta_rad), cosf(theta_rad));
        
        // Velocidades (para 20ms)
        linear_vel = dCenter / 0.02f;
        angular_vel = dTheta / 0.02f;
        
        xSemaphoreGive(mutex);
    }
    
    RobotState getState() {
        RobotState state;
        xSemaphoreTake(mutex, portMAX_DELAY);
        state.x_m = x_m;
        state.y_m = y_m;
        state.theta_rad = theta_rad;
        state.linear_vel_m_s = linear_vel;
        state.angular_vel_rad_s = angular_vel;
        state.timestamp_ms = millis();
        xSemaphoreGive(mutex);
        return state;
    }
    
    void resetPosition(float x = 0, float y = 0, float theta = 0) {
        xSemaphoreTake(mutex, portMAX_DELAY);
        x_m = x;
        y_m = y;
        theta_rad = theta;
        xSemaphoreGive(mutex);
    }
};
```

3. Fusión sensorial TOF + Odometría

```cpp
// SensorFusion.h
#include "MappingTypes.h"
#include "OdometryProcessor.h"
#include <atomic>

class SensorFusion {
private:
    OccupancyGrid localMap;
    OdometryProcessor* odom;
    
    // Distancias actuales de los 3 TOF
    std::atomic<uint16_t> tof_front{0};
    std::atomic<uint16_t> tof_left{0};
    std::atomic<uint16_t> tof_right{0};
    std::atomic<bool> new_tof_data{false};
    
    SemaphoreHandle_t mapMutex;
    
    // Ángulos de montaje de cada TOF respecto al frente del robot
    static constexpr float TOF_ANGLES[3] = {
        0.0f,           // Frente
        M_PI / 2.0f,    // Izquierda (90°)
        -M_PI / 2.0f    // Derecha (-90°)
    };
    
    // Convertir coordenadas de mundo a índice del mapa
    void worldToGrid(float x_m, float y_m, int& gx, int& gy) {
        gx = (int)((x_m - localMap.origin_x_m) / (CELL_SIZE_MM / 1000.0f));
        gy = (int)((y_m - localMap.origin_y_m) / (CELL_SIZE_MM / 1000.0f));
    }
    
    // Algoritmo de Bresenham para marcar celdas libres entre robot y obstáculo
    void markFreeLine(int x0, int y0, int x1, int y1) {
        int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
        int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
        int err = dx + dy, e2;
        
        while (true) {
            if (x0 >= 0 && x0 < MAP_SIZE_X && y0 >= 0 && y0 < MAP_SIZE_Y) {
                if (localMap.grid[x0][y0] < 128) {
                    localMap.grid[x0][y0] = max(0, localMap.grid[x0][y0] - 5);
                }
            }
            if (x0 == x1 && y0 == y1) break;
            e2 = 2 * err;
            if (e2 >= dy) { err += dy; x0 += sx; }
            if (e2 <= dx) { err += dx; y0 += sy; }
        }
    }
    
public:
    void init(OdometryProcessor* odom_ptr) {
        odom = odom_ptr;
        mapMutex = xSemaphoreCreateMutex();
        
        // Inicializar mapa como desconocido
        memset(localMap.grid, 127, sizeof(localMap.grid));
        localMap.origin_x_m = -1.25f;  // Centro del mapa en (0,0)
        localMap.origin_y_m = -1.25f;
    }
    
    // Actualizar distancias de TOF (llamar desde ISR de SPI o tarea de sensores)
    void updateTOF(uint8_t sensor_id, uint16_t distance_mm) {
        switch(sensor_id) {
            case 0: tof_front.store(distance_mm, std::memory_order_release); break;
            case 1: tof_left.store(distance_mm, std::memory_order_release); break;
            case 2: tof_right.store(distance_mm, std::memory_order_release); break;
        }
        new_tof_data.store(true, std::memory_order_release);
    }
    
    // Procesar fusión (llamar cada 100ms)
    void processFusion() {
        if (!new_tof_data.load(std::memory_order_acquire)) return;
        new_tof_data.store(false);
        
        RobotState state = odom->getState();
        uint16_t distances[3] = {
            tof_front.load(std::memory_order_acquire),
            tof_left.load(std::memory_order_acquire),
            tof_right.load(std::memory_order_acquire)
        };
        
        xSemaphoreTake(mapMutex, portMAX_DELAY);
        
        int robotGX, robotGY;
        worldToGrid(state.x_m, state.y_m, robotGX, robotGY);
        
        for (int i = 0; i < 3; i++) {
            if (distances[i] == 0 || distances[i] > 4000) continue; // Ignorar lecturas inválidas
            
            // Calcular posición del obstáculo en coordenadas globales
            float global_angle = state.theta_rad + TOF_ANGLES[i];
            float obs_x = state.x_m + (distances[i] / 1000.0f) * cosf(global_angle);
            float obs_y = state.y_m + (distances[i] / 1000.0f) * sinf(global_angle);
            
            int obsGX, obsGY;
            worldToGrid(obs_x, obs_y, obsGX, obsGY);
            
            // Marcar línea libre y punto ocupado
            if (robotGX >= 0 && robotGX < MAP_SIZE_X && 
                robotGY >= 0 && robotGY < MAP_SIZE_Y &&
                obsGX >= 0 && obsGX < MAP_SIZE_X && 
                obsGY >= 0 && obsGY < MAP_SIZE_Y) {
                
                markFreeLine(robotGX, robotGY, obsGX, obsGY);
                localMap.grid[obsGX][obsGY] = min(255, localMap.grid[obsGX][obsGY] + 50);
            }
        }
        
        localMap.timestamp_ms = millis();
        xSemaphoreGive(mapMutex);
    }
    
    // Obtener obstáculos detectados para enviar al maestro
    ObstacleData getObstacles() {
        ObstacleData data;
        data.count = 0;
        
        RobotState state = odom->getState();
        uint16_t distances[3] = {
            tof_front.load(), tof_left.load(), tof_right.load()
        };
        
        for (int i = 0; i < 3 && data.count < MAX_OBSTACLES; i++) {
            if (distances[i] > 0 && distances[i] <= 4000) {
                data.obstacles[data.count].distance_mm = distances[i];
                data.obstacles[data.count].angle_deg = (int16_t)(TOF_ANGLES[i] * 180.0f / M_PI);
                data.obstacles[data.count].sensor_id = i;
                data.count++;
            }
        }
        
        return data;
    }
    
    // Obtener el mapa completo (para debug o visualización)
    void getMap(OccupancyGrid& map_out) {
        xSemaphoreTake(mapMutex, portMAX_DELAY);
        memcpy(&map_out, &localMap, sizeof(OccupancyGrid));
        xSemaphoreGive(mapMutex);
    }
};
```

4. Integración en tu tarea principal del esclavo

```cpp
// En tu archivo principal del ESP32 esclavo

OdometryProcessor odom;
SensorFusion fusion;
RobotState currentState;
ObstacleData currentObstacles;

// Modificar tu motorTask para incluir odometría
void motorTask(void *pvParameters) {
    // ... tu código existente ...
    
    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
        
        // Capturar pulsos de encoders
        uint32_t pLeft = pulsesLeft.exchange(0, std::memory_order_relaxed);
        uint32_t pRight = pulsesRight.exchange(0, std::memory_order_relaxed);
        
        // Actualizar odometría
        odom.update(pLeft, pRight);
        
        // ... resto de tu lógica de control PID ...
    }
}

// Nueva tarea de fusión sensorial (baja prioridad)
void fusionTask(void *pvParameters) {
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(100); // 10 Hz
    
    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
        
        // Procesar fusión TOF + odometría
        fusion.processFusion();
        
        // Actualizar datos para enviar al maestro
        currentState = odom.getState();
        currentObstacles = fusion.getObstacles();
    }
}

// En tu tarea de comunicación SPI con el maestro
void spiTask(void *pvParameters) {
    for (;;) {
        // Esperar solicitud del maestro
        // ...
        
        // Enviar paquete con:
        // 1. Estado del robot (odometría)
        // 2. Obstáculos detectados
        // 3. Distancias TOF crudas (opcional)
        
        // Ejemplo de estructura del paquete SPI:
        // [Header][RobotState][ObstacleData][CRC]
        
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void setup() {
    // ... tu inicialización existente ...
    
    odom.init();
    fusion.init(&odom);
    
    xTaskCreatePinnedToCore(fusionTask, "Fusion", 4096, NULL, 2, NULL, 1);
}
```

5. Estructura del paquete SPI para el maestro

```cpp
// SPIDataProtocol.h
#pragma once
#include "MappingTypes.h"

struct SlaveToMasterData {
    uint8_t header = 0xAA;
    uint8_t packetType = 0x01;  // 0x01 = datos sensoriales
    
    // Odometría
    RobotState robotState;
    
    // Obstáculos procesados
    ObstacleData obstacles;
    
    // Datos crudos (opcional)
    uint16_t tof_front_raw;
    uint16_t tof_left_raw;
    uint16_t tof_right_raw;
    uint32_t encoder_left_total;
    uint32_t encoder_right_total;
    
    uint16_t crc16;
    
    // Calcular CRC simple
    void computeCRC() {
        crc16 = 0;
        uint8_t* data = (uint8_t*)this;
        for (size_t i = 0; i < sizeof(SlaveToMasterData) - 2; i++) {
            crc16 ^= data[i] << 8;
            for (int j = 0; j < 8; j++) {
                if (crc16 & 0x8000) crc16 = (crc16 << 1) ^ 0x1021;
                else crc16 <<= 1;
            }
        }
    }
};
```

Beneficios de esta arquitectura

1. Procesamiento distribuido: El esclavo hace el trabajo pesado de fusión sensorial, liberando al maestro para gestionar la cámara y WebSockets.
2. Menor latencia: Los datos de obstáculos ya vienen procesados, el maestro solo necesita reenviarlos a la interfaz web.
3. Robustez: Si la comunicación SPI falla momentáneamente, el esclavo sigue mapeando y puede tomar decisiones locales de evasión de obstáculos.
4. Visualización rica: Desde la página web puedes mostrar:
   · Stream de video de la cámara
   · Mapa de ocupación en tiempo real
   · Trayectoria del robot
   · Obstáculos detectados como puntos rojos

Posibles extensiones futuras

· Evasión de obstáculos autónoma: El esclavo podría modificar localmente los comandos del maestro si detecta una colisión inminente.
· SLAM básico: Con los datos del mapa, implementar un algoritmo de cierre de bucle simple.
· Navegación por waypoints: El maestro envía puntos objetivo y el esclavo planifica rutas locales.

¿Te gustaría que profundice en alguna parte específica, como la evasión de obstáculos o la visualización en la página web?