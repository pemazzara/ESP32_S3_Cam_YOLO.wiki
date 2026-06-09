



--- //1. Archivo spi_master.h

```cpp
// spi_master.h
#ifndef SPI_MASTER_H
#define SPI_MASTER_H

#include <Arduino.h>
#include <driver/spi_master.h>
#include <freertos/semphr.h>
#include "SPIDataProtocol.h"

// Pines SPI (ajusta según tu hardware)
#define SPI_MASTER_MOSI 41
#define SPI_MASTER_MISO 47
#define SPI_MASTER_CLK  21
#define SPI_MASTER_SS   42

class SPIMaster {
private:
    spi_device_handle_t spi;
    bool initialized;
    int errorCounter = 0;
    
    // Buffers alineados para DMA
    SPICommandFrame_t master_tx_buffer;
    SPIResponseFrame_t master_rx_buffer;
    
    // Mutex para thread-safety
    SemaphoreHandle_t spi_mutex;
    SemaphoreHandle_t data_mutex;
    
    // Último comando enviado (para reenviar si es necesario)
    ControlPayload_t last_drive_payload;
    
    // Métodos privados
    bool sendSPIFrame(uint8_t* data, size_t len);
    bool receiveSPIFrame(uint8_t* data, size_t len);
    void handleCommunicationErrors(uint8_t magic);
    
public:
    SPIMaster();
    ~SPIMaster();
    
    bool begin();
    bool reconnect();
    bool testSPI();
    
    // Envío de comandos
    void sendDriveCommand(float speed, float angle_deg, bool tracking);
    void sendStopCommand();
    void sendHeartbeat();
    
    // Recepción de datos
    void receiveSensorData();
    SensorPayload_t getLastResponse(SensorPayload_t* payload = nullptr);
    
    // Consultas de estado
    bool isInitialized() const { return initialized; }
    bool isSlaveInEmergency();
    bool isSlaveMoving();
    int getErrorCount() const { return errorCounter; }
};

#endif
```

--- 2. Archivo spi_master.cpp

```cpp
// spi_master.cpp
#include "spi_master.h"
#include <esp_err.h>
#include <esp_log.h>

SPIMaster::SPIMaster() : initialized(false), spi(nullptr), errorCounter(0) {
    spi_mutex = xSemaphoreCreateMutex();
    data_mutex = xSemaphoreCreateMutex();
    
    // Inicializar buffers
    memset(&master_tx_buffer, 0, sizeof(SPICommandFrame_t));
    memset(&master_rx_buffer, 0, sizeof(SPIResponseFrame_t));
    memset(&last_drive_payload, 0, sizeof(ControlPayload_t));
}

SPIMaster::~SPIMaster() {
    if (spi_mutex) vSemaphoreDelete(spi_mutex);
    if (data_mutex) vSemaphoreDelete(data_mutex);
    if (spi) spi_bus_remove_device(spi);
}

bool SPIMaster::begin() {
    Serial.println("[SPI Master] Inicializando...");
    
    if (!spi_mutex || !data_mutex) {
        Serial.println("[SPI Master] ❌ Error creando mutex");
        return false;
    }
    
    // Configurar pines
    pinMode(SPI_MASTER_SS, OUTPUT);
    digitalWrite(SPI_MASTER_SS, HIGH);
    
    // 1. Configuración del bus SPI
    spi_bus_config_t buscfg = {
        .mosi_io_num = SPI_MASTER_MOSI,
        .miso_io_num = SPI_MASTER_MISO,
        .sclk_io_num = SPI_MASTER_CLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = (int)std::max(sizeof(SPICommandFrame_t), sizeof(SPIResponseFrame_t)),
        .flags = 0,
        .intr_flags = 0
    };
    
    // 2. Configuración del dispositivo SPI
    spi_device_interface_config_t devcfg = {
        .command_bits = 0,
        .address_bits = 0,
        .dummy_bits = 0,
        .mode = 0,                          // SPI Mode 0
        .duty_cycle_pos = 128,
        .cs_ena_pretrans = 0,
        .cs_ena_posttrans = 0,
        .clock_speed_hz = 1000000,          // 1 MHz (conservador)
        .input_delay_ns = 0,
        .spics_io_num = SPI_MASTER_SS,
        .flags = SPI_DEVICE_HALFDUPLEX,     // Half-duplex para evitar colisiones
        .queue_size = 1,
        .pre_cb = NULL,
        .post_cb = NULL,
    };
    
    // 3. Inicializar bus SPI
    esp_err_t ret = spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO);
    if (ret != ESP_OK) {
        Serial.printf("[SPI Master] ❌ Error init bus: %s\n", esp_err_to_name(ret));
        return false;
    }
    
    // 4. Añadir dispositivo al bus
    ret = spi_bus_add_device(SPI2_HOST, &devcfg, &spi);
    if (ret != ESP_OK) {
        Serial.printf("[SPI Master] ❌ Error add device: %s\n", esp_err_to_name(ret));
        return false;
    }
    
    initialized = true;
    
    // Enviar comando STOP inicial
    sendStopCommand();
    
    Serial.println("[SPI Master] ✅ Inicializado correctamente");
    return true;
}

bool SPIMaster::testSPI() {
    if (!initialized) {
        Serial.println("❌ SPI no inicializado");
        return false;
    }
    
    SPICommandFrame_t test_cmd;
    memset(&test_cmd, 0, sizeof(test_cmd));
    prepareCommandFrame(&test_cmd);
    
    SPIResponseFrame_t test_resp;
    memset(&test_resp, 0, sizeof(test_resp));
    
    spi_transaction_t trans;
    memset(&trans, 0, sizeof(trans));
    trans.length = sizeof(SPICommandFrame_t) * 8;
    trans.tx_buffer = &test_cmd;
    trans.rx_buffer = &test_resp;
    
    esp_err_t ret = spi_device_transmit(spi, &trans);
    
    if (ret == ESP_OK) {
        Serial.printf("✅ Test SPI exitoso. Magic recibido: 0x%02X\n", test_resp.magic);
        return true;
    } else {
        Serial.printf("❌ Test SPI fallido: %s\n", esp_err_to_name(ret));
        return false;
    }
}

bool SPIMaster::sendSPIFrame(uint8_t* data, size_t len) {
    if (!data || !initialized) return false;
    
    // Limpiar buffer de recepción
    memset(&master_rx_buffer, 0, sizeof(SPIResponseFrame_t));
    
    // Configurar transacción
    spi_transaction_t trans;
    memset(&trans, 0, sizeof(trans));
    trans.length = len * 8;
    trans.tx_buffer = data;
    trans.rx_buffer = &master_rx_buffer;
    
    // Transmitir
    esp_err_t ret = spi_device_transmit(spi, &trans);
    if (ret != ESP_OK) {
        errorCounter++;
        Serial.printf("[SPI] Error transmisión: %s\n", esp_err_to_name(ret));
        return false;
    }
    
    // Validar respuesta
    if (master_rx_buffer.magic == SPI_MAGIC_SLAVE) {
        uint16_t computed_crc = calculateCRC16(
            (const uint8_t*)&master_rx_buffer.payload, 
            sizeof(SensorPayload_t)
        );
        
        if (computed_crc == master_rx_buffer.crc16) {
            errorCounter = 0;
            return true;
        } else {
            errorCounter++;
            Serial.printf("[SPI] Error CRC: esperado=0x%04X recibido=0x%04X\n", 
                         computed_crc, master_rx_buffer.crc16);
            return false;
        }
    } else {
        errorCounter++;
        handleCommunicationErrors(master_rx_buffer.magic);
        return false;
    }
}

void SPIMaster::sendDriveCommand(float speed, float angle_deg, bool tracking) {
    if (!initialized) return;
    
    // Preparar payload
    master_tx_buffer.payload.type = CMD_DRIVE;
    master_tx_buffer.payload.speed = (int16_t)constrain(speed, -1023, 1023);
    master_tx_buffer.payload.angle = angleToPayload(angle_deg);
    master_tx_buffer.payload.xCentroid = 128;
    master_tx_buffer.payload.yCentroid = 128;
    master_tx_buffer.payload.flags = packFlags(tracking, false);
    
    // Guardar último comando
    last_drive_payload = master_tx_buffer.payload;
    
    // Calcular CRC y enviar
    prepareCommandFrame(&master_tx_buffer);
    
    if (sendSPIFrame((uint8_t*)&master_tx_buffer, sizeof(SPICommandFrame_t))) {
        // Éxito - los datos ya están en master_rx_buffer
    }
}

void SPIMaster::sendStopCommand() {
    if (!initialized) return;
    
    master_tx_buffer.payload.type = CMD_STOP;
    master_tx_buffer.payload.speed = 0;
    master_tx_buffer.payload.angle = angleToPayload(90.0f);
    master_tx_buffer.payload.xCentroid = 128;
    master_tx_buffer.payload.yCentroid = 128;
    master_tx_buffer.payload.flags = 0;
    
    last_drive_payload = master_tx_buffer.payload;
    prepareCommandFrame(&master_tx_buffer);
    sendSPIFrame((uint8_t*)&master_tx_buffer, sizeof(SPICommandFrame_t));
}

void SPIMaster::sendHeartbeat() {
    if (!initialized) return;
    
    // Reenviar último comando con tipo HEARTBEAT
    SPICommandFrame_t hb_frame;
    memcpy(&hb_frame.payload, &last_drive_payload, sizeof(ControlPayload_t));
    hb_frame.payload.type = CMD_HEARTBEAT;
    prepareCommandFrame(&hb_frame);
    sendSPIFrame((uint8_t*)&hb_frame, sizeof(SPICommandFrame_t));
}

void SPIMaster::handleCommunicationErrors(uint8_t magic) {
    switch (magic) {
        case 0xFF:
            Serial.println("[SPI] 🚨 Slave desconectado o MISO en HIGH");
            break;
        case 0x00:
            Serial.println("[SPI] ⚠️ MISO en LOW (respuesta vacía)");
            break;
        case SPI_MAGIC_MASTER:  // 0xA5
            Serial.println("[SPI] 🔄 Error de espejo (MOSI=MISO?)");
            break;
        default:
            Serial.printf("[SPI] ❓ Magic inesperado: 0x%02X\n", magic);
            break;
    }
    
    // Si hay muchos errores, intentar reconectar
    if (errorCounter > 10) {
        Serial.println("[SPI] Demasiados errores, reintentando...");
        reconnect();
    }
}

bool SPIMaster::reconnect() {
    Serial.println("[SPI] Re-inicializando bus...");
    if (spi) {
        spi_bus_remove_device(spi);
        spi = nullptr;
    }
    initialized = false;
    errorCounter = 0;
    return begin();
}

SensorPayload_t SPIMaster::getLastResponse(SensorPayload_t* payload) {
    if (xSemaphoreTake(data_mutex, pdMS_TO_TICKS(10)) == pdTRUE) {
        if (payload) {
            memcpy(payload, &master_rx_buffer.payload, sizeof(SensorPayload_t));
        }
        SensorPayload_t result = master_rx_buffer.payload;
        xSemaphoreGive(data_mutex);
        return result;
    }
    return SensorPayload_t{};
}

bool SPIMaster::isSlaveInEmergency() {
    return (master_rx_buffer.payload.system_flags & 0x01) != 0;
}

bool SPIMaster::isSlaveMoving() {
    return (master_rx_buffer.payload.system_flags & 0x02) != 0;
}
```

--- 4. spiMasterTask del main.cpp

```cpp
void spiMasterTask(void *pvParameters) {
    SPIMaster* spiMasterPtr = (SPIMaster*)pvParameters;
    
    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(20); // 50 Hz
    float lastPWM = 0;
    
    for (;;) {
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
        
        uint32_t ahora = millis();
        uint32_t tUltimoCmd = lastCommandTime.load(std::memory_order_acquire);
        
        if (ahora - tUltimoCmd > 1000) {
            // FAILSAFE: timeout sin comandos
            if (lastPWM != 0) {
                Serial.println("⚠️ FAILSAFE: Timeout, enviando STOP");
                spiMasterPtr->sendStopCommand();
                lastPWM = 0;
            } else {
                // Enviar heartbeat para mantener conexión
                static uint32_t lastHeartbeat = 0;
                if (ahora - lastHeartbeat > 500) {
                    spiMasterPtr->sendHeartbeat();
                    lastHeartbeat = ahora;
                }
            }
        } else {
            // Comando activo
            float angulo = targetAngle.load(std::memory_order_acquire);
            int velocidad = targetSpeed.load(std::memory_order_acquire);
            
            float pwm_target = (velocidad / 255.0f) * 1023.0f;
            
            spiMasterPtr->sendDriveCommand(pwm_target, angulo, false);
            lastPWM = pwm_target;
            
            // Debug periódico
            static uint32_t lastDebug = 0;
            if (ahora - lastDebug > 1000) {
                SensorPayload_t data = spiMasterPtr->getLastResponse();
                Serial.printf("📡 Slave: (%.2f,%.2f) θ=%.1f° Obst=%d\n",
                             data.pos_x_m, data.pos_y_m,
                             data.theta_rad * 180.0f / PI,
                             data.obstacle_count);
                lastDebug = ahora;
            }
        }
    }
}
```

--- 5. setup() del main.cpp

```cpp
void setup() {
    Serial.begin(115200);
    delay(1000);
    
    printResetReason();
    
    // Inicializar SPI Master ANTES de crear tareas
    if (!spiMaster.begin()) {
        Serial.println("❌ Error fatal: SPI Master no inicializado");
        while(1) { delay(1000); }
    }
    
    // Cámara, WiFi, etc...
    setupCamera();
    // ...
    
    // Crear tareas DESPUÉS de inicializar hardware
    setupFreeRTOS();
    
    Serial.println("✅ Sistema listo");
}
```

