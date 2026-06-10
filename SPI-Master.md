¡Perfecto! Tu análisis y las correcciones son exactamente lo que se necesita. El código está muy bien estructurado. Solo quedan un par de detalles menores para que compile sin errores:

1. Falta incluir <algorithm> para std::min

```cpp
// spi_master.cpp - Añadir al inicio
#include "spi_master.h"
#include <algorithm>  // ✅ Para std::min
```

O puedes reemplazar std::min por una versión C:

```cpp
// Alternativa sin <algorithm>
size_t copy_len = (len < sizeof(SPICommandFrame_t)) ? len : sizeof(SPICommandFrame_t);
memcpy(tx_buffer_dma, data, copy_len);
```

2. El método swapBuffers() necesita implementación

```cpp
// spi_master.cpp
void SPIMaster::swapBuffers() {
    // ✅ Intercambio atómico de punteros (operación O(1))
    if (xSemaphoreTake(swap_mutex, pdMS_TO_TICKS(2)) == pdTRUE) {
        SPIResponseFrame_t* temp = rx_safe;
        rx_safe = rx_dma;
        rx_dma = temp;
        xSemaphoreGive(swap_mutex);
    }
}
```

3. Añadir sendStopCommand() y sendDriveCommand()

```cpp
// spi_master.cpp
void SPIMaster::sendDriveCommand(float speed, float angle_deg, bool tracking) {
    if (!initialized || !tx_buffer_dma) return;
    
    SPICommandFrame_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.magic = SPI_MAGIC_MASTER;
    cmd.payload.type = CMD_DRIVE;
    cmd.payload.speed = (int16_t)constrain(speed, -1023.0f, 1023.0f);
    cmd.payload.angle = angleToPayload(angle_deg);
    cmd.payload.xCentroid = 128;
    cmd.payload.yCentroid = 128;
    cmd.payload.flags = packFlags(tracking, false);
    
    prepareCommandFrame(&cmd);
    sendSPIFrame((uint8_t*)&cmd, sizeof(SPICommandFrame_t));
}

void SPIMaster::sendStopCommand() {
    if (!initialized || !tx_buffer_dma) return;
    
    SPICommandFrame_t cmd;
    memset(&cmd, 0, sizeof(cmd));
    cmd.magic = SPI_MAGIC_MASTER;
    cmd.payload.type = CMD_STOP;
    cmd.payload.speed = 0;
    cmd.payload.angle = angleToPayload(90.0f);
    cmd.payload.xCentroid = 128;
    cmd.payload.yCentroid = 128;
    cmd.payload.flags = 0;
    
    prepareCommandFrame(&cmd);
    sendSPIFrame((uint8_t*)&cmd, sizeof(SPICommandFrame_t));
}
```

4. En el Slave, ajustar el tamaño del buffer de recepción

```cpp
// SPISlave.cpp - init()
bool SPISlave::init(SensorFusion* fusion_ptr, OdometryProcessor* odom_ptr) {
    // ...
    
    // ✅ El buffer de recepción debe ser al menos sizeof(SPIResponseFrame_t)
    // porque el Master genera sizeof(SPIResponseFrame_t)*8 pulsos de reloj
    size_t rx_size = (sizeof(SPIResponseFrame_t) + 3) & ~3;  // Redondear a 4 bytes
    size_t tx_size = (sizeof(SPIResponseFrame_t) + 3) & ~3;
    
    spi_rx_buffer = (SPICommandFrame_t*) heap_caps_aligned_alloc(
        32, rx_size, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    spi_tx_buffer = (SPIResponseFrame_t*) heap_caps_aligned_alloc(
        32, tx_size, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    
    // ✅ Asegurar que el buffer RX es suficientemente grande
    Serial.printf("   SPI buffers: RX=%d bytes TX=%d bytes\n", rx_size, tx_size);
    
    // ...
}
```

5. Añadir getLastResponse() completo

```cpp
// spi_master.cpp
SensorPayload_t SPIMaster::getLastResponse(SensorPayload_t* payload) {
    SensorPayload_t result = {};
    
    if (xSemaphoreTake(swap_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        if (rx_safe) {
            result = rx_safe->payload;
        }
        xSemaphoreGive(swap_mutex);
    }
    
    if (payload) {
        *payload = result;
    }
    return result;
}
```

6. Archivo completo spi_master.cpp

```cpp
// spi_master.cpp - VERSIÓN FINAL
#include "spi_master.h"
#include <algorithm>
#include <esp_err.h>

SPIMaster::SPIMaster() : initialized(false), spi(nullptr), errorCounter(0) {
    tx_buffer_dma = (SPICommandFrame_t*) heap_caps_aligned_alloc(
        32, sizeof(SPICommandFrame_t), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    rx_buffer_a = (SPIResponseFrame_t*) heap_caps_aligned_alloc(
        32, sizeof(SPIResponseFrame_t), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    rx_buffer_b = (SPIResponseFrame_t*) heap_caps_aligned_alloc(
        32, sizeof(SPIResponseFrame_t), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);

    rx_dma  = rx_buffer_a;
    rx_safe = rx_buffer_b;

    spi_mutex  = xSemaphoreCreateMutex();
    swap_mutex = xSemaphoreCreateMutex();

    if (tx_buffer_dma) memset(tx_buffer_dma, 0, sizeof(SPICommandFrame_t));
    if (rx_buffer_a)   memset(rx_buffer_a, 0, sizeof(SPIResponseFrame_t));
    if (rx_buffer_b)   memset(rx_buffer_b, 0, sizeof(SPIResponseFrame_t));
}

SPIMaster::~SPIMaster() {
    if (tx_buffer_dma) { heap_caps_free(tx_buffer_dma); tx_buffer_dma = nullptr; }
    if (rx_buffer_a)   { heap_caps_free(rx_buffer_a);   rx_buffer_a = nullptr; }
    if (rx_buffer_b)   { heap_caps_free(rx_buffer_b);   rx_buffer_b = nullptr; }
    if (spi_mutex)     { vSemaphoreDelete(spi_mutex);   spi_mutex = nullptr; }
    if (swap_mutex)    { vSemaphoreDelete(swap_mutex);  swap_mutex = nullptr; }
    if (spi)           { spi_bus_remove_device(spi);    spi = nullptr; }
}

bool SPIMaster::begin() {
    if (!tx_buffer_dma || !rx_buffer_a || !rx_buffer_b) {
        Serial.println("❌ Error: Buffers DMA no asignados");
        return false;
    }

    pinMode(SPI_MASTER_SS, OUTPUT);
    digitalWrite(SPI_MASTER_SS, HIGH);

    spi_bus_config_t buscfg = {
        .mosi_io_num = SPI_MASTER_MOSI,
        .miso_io_num = SPI_MASTER_MISO,
        .sclk_io_num = SPI_MASTER_CLK,
        .quadwp_io_num = -1,
        .quadhd_io_num = -1,
        .max_transfer_sz = sizeof(SPIResponseFrame_t),
        .flags = 0,
        .intr_flags = 0
    };

    spi_device_interface_config_t devcfg = {
        .command_bits = 0,
        .address_bits = 0,
        .dummy_bits = 0,
        .mode = 0,
        .duty_cycle_pos = 128,
        .cs_ena_pretrans = 0,
        .cs_ena_posttrans = 0,
        .clock_speed_hz = 1000000,
        .input_delay_ns = 0,
        .spics_io_num = SPI_MASTER_SS,
        .flags = 0,
        .queue_size = 1,
        .pre_cb = NULL,
        .post_cb = NULL,
    };

    esp_err_t ret = spi_bus_initialize(SPI2_HOST, &buscfg, SPI_DMA_CH_AUTO);
    if (ret != ESP_OK) {
        Serial.printf("❌ Error bus SPI: %s\n", esp_err_to_name(ret));
        return false;
    }

    ret = spi_bus_add_device(SPI2_HOST, &devcfg, &spi);
    if (ret != ESP_OK) {
        Serial.printf("❌ Error dispositivo SPI: %s\n", esp_err_to_name(ret));
        return false;
    }

    initialized = true;
    Serial.printf("✅ SPI Master listo (%d bytes/transacción)\n", sizeof(SPIResponseFrame_t));
    return true;
}

void SPIMaster::swapBuffers() {
    if (xSemaphoreTake(swap_mutex, pdMS_TO_TICKS(2)) == pdTRUE) {
        SPIResponseFrame_t* temp = rx_safe;
        rx_safe = rx_dma;
        rx_dma = temp;
        xSemaphoreGive(swap_mutex);
    }
}

bool SPIMaster::sendSPIFrame(uint8_t* data, size_t len) {
    if (!data || !initialized || !tx_buffer_dma || !rx_dma) return false;
    if (xSemaphoreTake(spi_mutex, pdMS_TO_TICKS(10)) != pdTRUE) return false;

    size_t copy_len = std::min(len, sizeof(SPICommandFrame_t));
    memcpy(tx_buffer_dma, data, copy_len);
    memset(rx_dma, 0, sizeof(SPIResponseFrame_t));

    spi_transaction_t trans = {};
    trans.length = sizeof(SPIResponseFrame_t) * 8;
    trans.tx_buffer = tx_buffer_dma;
    trans.rx_buffer = rx_dma;

    esp_err_t ret = spi_device_transmit(spi, &trans);
    bool success = false;

    if (ret == ESP_OK) {
        swapBuffers();
        if (rx_safe->magic == SPI_MAGIC_SLAVE) {
            uint16_t crc = calculateCRC16(
                (const uint8_t*)&rx_safe->payload, sizeof(SensorPayload_t));
            if (crc == rx_safe->crc16) {
                errorCounter = 0;
                success = true;
            }
        }
    }

    if (!success) errorCounter++;
    xSemaphoreGive(spi_mutex);
    return success;
}

void SPIMaster::sendDriveCommand(float speed, float angle_deg, bool tracking) {
    if (!initialized) return;
    SPICommandFrame_t cmd = {};
    cmd.magic = SPI_MAGIC_MASTER;
    cmd.payload.type = CMD_DRIVE;
    cmd.payload.speed = (int16_t)constrain(speed, -1023.0f, 1023.0f);
    cmd.payload.angle = angleToPayload(angle_deg);
    cmd.payload.xCentroid = 128;
    cmd.payload.yCentroid = 128;
    cmd.payload.flags = packFlags(tracking, false);
    prepareCommandFrame(&cmd);
    sendSPIFrame((uint8_t*)&cmd, sizeof(SPICommandFrame_t));
}

void SPIMaster::sendStopCommand() {
    if (!initialized) return;
    SPICommandFrame_t cmd = {};
    cmd.magic = SPI_MAGIC_MASTER;
    cmd.payload.type = CMD_STOP;
    cmd.payload.speed = 0;
    cmd.payload.angle = angleToPayload(90.0f);
    cmd.payload.xCentroid = 128;
    cmd.payload.yCentroid = 128;
    cmd.payload.flags = 0;
    prepareCommandFrame(&cmd);
    sendSPIFrame((uint8_t*)&cmd, sizeof(SPICommandFrame_t));
}

SensorPayload_t SPIMaster::getLastResponse(SensorPayload_t* payload) {
    SensorPayload_t result = {};
    if (xSemaphoreTake(swap_mutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        if (rx_safe) result = rx_safe->payload;
        xSemaphoreGive(swap_mutex);
    }
    if (payload) *payload = result;
    return result;
}
```

Con estos ajustes, el sistema SPI debería funcionar sin los tres problemas identificados:

· ✅ Efecto Tijera: Transacción de 64 bytes en ambos lados
· ✅ Data Race: Doble buffer con swap atómico
· ✅ Alineación DMA: heap_caps_aligned_alloc(32, ...)