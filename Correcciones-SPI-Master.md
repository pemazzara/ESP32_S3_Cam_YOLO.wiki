A primera vista, el código está muy bien estructurado: usas programación orientada a objetos limpia, manejas tipos de datos empaquetados (packed), incluyes verificación por CRC16 y manejas semáforos para hilos.
Sin embargo, **no va a funcionar tal como está**. Hay un problema de diseño crítico en la lógica de la comunicación Full-Duplex y un par de detalles técnicos del ESP32 que romperán el sistema de inmediato.
Aquí tienes el análisis de por qué va a fallar y cómo solucionarlo.
## 🚨 Los Errores Críticos
### 1. El "Efecto Tijera" en Full-Duplex (El error principal)
El bus SPI es, en esencia, un registro de desplazamiento síncrono: **por cada byte que el Master envía (MOSI), recibe un byte del Slave (MISO) de forma simultánea.**
En tu código haces esto:
 * SPICommandFrame_t mide **11 bytes**.
 * SPIResponseFrame_t mide **64 bytes**.
 * En sendDriveCommand llamas a sendSPIFrame(..., sizeof(SPICommandFrame_t)), lo que significa que el ESP32 genera exactamente **11 × 8 = 88 pulsos de reloj (CLK)**.
**¿Qué pasa en el hardware?**
Al generar solo 11 pulsos de reloj, el Slave solo alcanzará a escupir los primeros 11 bytes de sus 64 bytes totales. El resto de la estructura del Slave se quedará colgada en su buffer. El Master nunca recibirá el payload de sensores completo ni el CRC final, por lo que **tu validación de CRC fallará el 100% de las veces**, el errorCounter llegará a 10 y el bus se reiniciará en bucle infinito.
### 2. El Mutex "de adorno" en la escritura
En getLastResponse proteges la lectura de master_rx_buffer con data_mutex. Sin embargo, en sendSPIFrame le pasas la dirección de ese mismo buffer directamente a la función de hardware:
```cpp
trans.rx_buffer = &master_rx_buffer;
esp_err_t ret = spi_device_transmit(spi, &trans);

```
spi_device_transmit va a escribir en ese buffer desde el hilo de la interrupción de SPI **sin adquirir el mutex**. Si otra tarea (por ejemplo, la que lee los sensores) llama a getLastResponse mientras el SPI está transmitiendo, provocarás una condición de carrera (*Data Race*) y leerás datos corruptos.
### 3. Alineación y Capacidad DMA en el ESP32
Has configurado el bus con SPI_DMA_CH_AUTO. El controlador DMA del ESP32 exige de forma estricta que los buffers de transmisión y recepción cumplan dos reglas:
 1. Estar ubicados en la memoria interna del chip (RAM con capacidad DMA, no en la Flash ni en PSRAM externa).
 2. Estar alineados a palabras de 32 bits (4 bytes).
Al declarar master_tx_buffer y master_rx_buffer como variables miembro normales de la clase SPIMaster, su ubicación dependerá de dónde instancies el objeto. Si instancias la clase de forma global, podría funcionar; pero si la instancias dinámicamente o en el stack de una tarea, **el DMA fallará provocando un Guru Meditation Error (Crash)**.
## 🛠️ Cómo solucionarlo
Para resolver estos problemas necesitas hacer tres modificaciones:
### Paso 1: Iguala los tamaños de las transacciones
La forma más limpia de manejar SPI Full-Duplex es que **ambas tramas midan exactamente lo mismo**. Rellena la trama corta (SPICommandFrame_t) con bytes de *padding* (basura/ceros) para que mida lo mismo que la respuesta (64 bytes).
Modifica tu SPIDataProtocol.h:
```cpp
typedef struct __attribute__((packed)) {
    uint8_t          magic;       // SPI_MAGIC_MASTER (0xA5)
    ControlPayload_t payload;
    uint16_t         crc16;
    uint8_t          padding[53]; // 11 + 53 = 64 bytes (Igual que la respuesta)
} SPICommandFrame_t;

```
Y en sendSPIFrame, transmite siempre el tamaño máximo:
```cpp
// Forzar a que la transacción dure los 64 bytes completos
trans.length = sizeof(SPIResponseFrame_t) * 8; 

```
### Paso 2: Asegurar la memoria DMA
Modifica el constructor y el destructor en spi_master.cpp para reservar los buffers dinámicamente en la sección de memoria adecuada para el DMA del ESP32:
```cpp
// En spi_master.h cambia las declaraciones a punteros:
// SPICommandFrame_t* master_tx_buffer;
// SPIResponseFrame_t* master_rx_buffer;

SPIMaster::SPIMaster() : initialized(false), spi(nullptr), errorCounter(0) {
    spi_mutex = xSemaphoreCreateMutex();
    data_mutex = xSemaphoreCreateMutex();
    
    // Reservar memoria garantizada para DMA y alineada
    master_tx_buffer = (SPICommandFrame_t*) heap_caps_malloc(sizeof(SPICommandFrame_t), MALLOC_CAP_DMA);
    master_rx_buffer = (SPIResponseFrame_t*) heap_caps_malloc(sizeof(SPIResponseFrame_t), MALLOC_CAP_DMA);
    
    memset(master_tx_buffer, 0, sizeof(SPICommandFrame_t));
    memset(master_rx_buffer, 0, sizeof(SPIResponseFrame_t));
    memset(&last_drive_payload, 0, sizeof(ControlPayload_t));
}

SPIMaster::~SPIMaster() {
    if (spi_mutex) vSemaphoreDelete(spi_mutex);
    if (data_mutex) vSemaphoreDelete(data_mutex);
    if (master_tx_buffer) heap_caps_free(master_tx_buffer);
    if (master_rx_buffer) heap_caps_free(master_rx_buffer);
    if (spi) {
        spi_bus_remove_device(spi);
        spi = nullptr;
    }
}

```
### Paso 3: Corregir el Mutex en la Transmisión
Protege todo el bloque de transmisión y validación en sendSPIFrame:
```cpp
bool SPIMaster::sendSPIFrame(uint8_t* data, size_t len) {
    if (!data || !initialized) return false;
    
    // Usamos el mutex antes de tocar el rx_buffer y hacer la transacción
    if (xSemaphoreTake(data_mutex, pdMS_TO_TICKS(10)) != pdTRUE) {
        return false; // El otro hilo estaba leyendo, reintentar en el siguiente ciclo
    }
    
    memset(master_rx_buffer, 0, sizeof(SPIResponseFrame_t));
    
    spi_transaction_t trans;
    memset(&trans, 0, sizeof(trans));
    trans.length = sizeof(SPIResponseFrame_t) * 8; // Forzar tamaño completo
    trans.tx_buffer = data;
    trans.rx_buffer = master_rx_buffer;
    
    esp_err_t ret = spi_device_transmit(spi, &trans);
    if (ret != ESP_OK) {
        errorCounter++;
        Serial.printf("[SPI] Error transmisión: %s\n", esp_err_to_name(ret));
        xSemaphoreGive(data_mutex); // No olvides liberar el mutex aquí
        return false;
    }
    
    bool success = false;
    // Validar respuesta dentro de la zona segura
    if (master_rx_buffer->magic == SPI_MAGIC_SLAVE) {
        uint16_t computed = calculateCRC16(
            (const uint8_t*)&master_rx_buffer->payload, 
            sizeof(SensorPayload_t)
        );
        
        if (computed == master_rx_buffer->crc16) {
            errorCounter = 0;
            success = true;
        } else {
            errorCounter++;
            Serial.printf("[SPI] CRC error: calc=0x%04X recv=0x%04X\n", 
                         computed, master_rx_buffer->crc16);
        }
    } else {
        errorCounter++;
        handleCommunicationErrors(master_rx_buffer->magic);
    }
    
    xSemaphoreGive(data_mutex); // Liberar tras terminar la validación
    return success;
}

```
## 💡 Nota sobre el Slave
Para que esto funcione al 100%, **el código del Slave debe espejo de este**. El Slave también debe configurar su buffer de recepción para aceptar tramas de 64 bytes (con el padding incluido) y transmitir sus 64 bytes de respuesta en el mismo instante.

// spi_master.h - Versión con alineación DMA garantizada
class SPIMaster {
private:
    // ✅ Buffers alineados a 32 bytes para DMA
    SPICommandFrame_t* tx_buffer_dma;   // Asignado con heap_caps_aligned_alloc
    SPIResponseFrame_t* rx_buffer_dma;  // Asignado con heap_caps_aligned_alloc
    
    // Buffers de intercambio (también alineados)
    SPIResponseFrame_t* rx_stable;
    SPIResponseFrame_t* rx_active;
    
    // ... resto de miembros
    
public:
    bool begin();
    // ...
};
// spi_master.cpp - VERSIÓN FINAL CORREGIDA
#include "spi_master.h"

SPIMaster::SPIMaster() : initialized(false), spi(nullptr), errorCounter(0) {
    // Asignar buffers DMA alineados a 32 bytes
    tx_buffer_dma = (SPICommandFrame_t*) heap_caps_aligned_alloc(
        32, sizeof(SPICommandFrame_t), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    
    rx_buffer_a = (SPIResponseFrame_t*) heap_caps_aligned_alloc(
        32, sizeof(SPIResponseFrame_t), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    
    rx_buffer_b = (SPIResponseFrame_t*) heap_caps_aligned_alloc(
        32, sizeof(SPIResponseFrame_t), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    
    rx_dma = rx_buffer_a;     // DMA escribe aquí
    rx_safe = rx_buffer_b;    // Las tareas leen de aquí
    
    spi_mutex = xSemaphoreCreateMutex();
    data_mutex = xSemaphoreCreateMutex();
    swap_mutex = xSemaphoreCreateMutex();
    
    if (tx_buffer_dma) memset(tx_buffer_dma, 0, sizeof(SPICommandFrame_t));
    if (rx_buffer_a) memset(rx_buffer_a, 0, sizeof(SPIResponseFrame_t));
    if (rx_buffer_b) memset(rx_buffer_b, 0, sizeof(SPIResponseFrame_t));
}

SPIMaster::~SPIMaster() {
    if (tx_buffer_dma) free(tx_buffer_dma);
    if (rx_buffer_a) free(rx_buffer_a);
    if (rx_buffer_b) free(rx_buffer_b);
    if (spi_mutex) vSemaphoreDelete(spi_mutex);
    if (data_mutex) vSemaphoreDelete(data_mutex);
    if (swap_mutex) vSemaphoreDelete(swap_mutex);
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
        .max_transfer_sz = sizeof(SPIResponseFrame_t),  // Tamaño máximo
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

bool SPIMaster::sendSPIFrame(uint8_t* data, size_t len) {
    if (!data || !initialized || !tx_buffer_dma || !rx_dma) return false;
    
    // Copiar comando al buffer DMA
    memcpy(tx_buffer_dma, data, min(len, sizeof(SPICommandFrame_t)));
    memset(rx_dma, 0, sizeof(SPIResponseFrame_t));
    
    spi_transaction_t trans = {};
    trans.length = sizeof(SPIResponseFrame_t) * 8;  // ✅ Tamaño fijo = respuesta completa
    trans.tx_buffer = tx_buffer_dma;
    trans.rx_buffer = rx_dma;
    
    esp_err_t ret = spi_device_transmit(spi, &trans);
    
    if (ret == ESP_OK) {
        // Intercambio atómico de buffers
        swapBuffers();
        
        // Validar respuesta desde buffer seguro
        if (rx_safe->magic == SPI_MAGIC_SLAVE) {
            uint16_t crc = calculateCRC16(
                (const uint8_t*)&rx_safe->payload, sizeof(SensorPayload_t));
            if (crc == rx_safe->crc16) {
                errorCounter = 0;
                return true;
            }
        }
    }
    
    errorCounter++;
    return false;
}

void SPIMaster::swapBuffers() {
    if (xSemaphoreTake(swap_mutex, pdMS_TO_TICKS(2)) == pdTRUE) {
        SPIResponseFrame_t* temp = rx_safe;
        rx_safe = rx_dma;
        rx_dma = temp;
        xSemaphoreGive(swap_mutex);
    }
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

// SPISlave.cpp
void SPISlave::queueNextTransaction() {
    memset(spi_rx_buffer, 0, sizeof(SPICommandFrame_t));
    
    memset(&transaction, 0, sizeof(spi_slave_transaction_t));
    
    // ✅ Usar el tamaño MÁS GRANDE para que coincida con el Master
    transaction.length = sizeof(SPIResponseFrame_t) * 8;  // 512 bits
    transaction.rx_buffer = spi_rx_buffer;
    transaction.tx_buffer = spi_tx_buffer;
    
    esp_err_t ret = spi_slave_queue_trans(spi_host, &transaction, portMAX_DELAY);
    if (ret != ESP_OK) {
        Serial.printf("❌ Error queue: 0x%X\n", ret);
    }
}
Así puede funcionar?

¡Vas por excelente camino! Has implementado el patrón de **Double-Buffering (Ping-Pong)** de una forma genial para evitar condiciones de carrera, y la reserva de memoria alineada para el DMA está perfecta.
Sin embargo, **todavía no va a funcionar** debido a una discrepancia de nombres que romperá la compilación, un olvido de concurrencia y un **peligro crítico de corrupción de memoria (Buffer Overflow) en el Slave**.
Aquí tienes los detalles exactos de lo que debes corregir para que sea 100% operativo:
## 🚨 Los Errores a Corregir
### 1. El peligro de Buffer Overflow en el Slave (¡Crítico!)
En el código del Slave tienes esto:
```cpp
memset(spi_rx_buffer, 0, sizeof(SPICommandFrame_t));
transaction.length = sizeof(SPIResponseFrame_t) * 8; // 64 bytes (ejemplo)
transaction.rx_buffer = spi_rx_buffer;

```
Al decirle al driver de SPI Slave que la transacción dura sizeof(SPIResponseFrame_t) * 8 bits, el hardware DMA **va a escribir forzosamente esa cantidad de bytes** en el puntero spi_rx_buffer.
Si tu spi_rx_buffer fue declarado con el tamaño de SPICommandFrame_t (que es más pequeño), el DMA escribirá más allá del límite del buffer, destruyendo variables adyacentes en la RAM del Slave. Esto provocará un *Guru Meditation Error* o comportamientos erráticos indetectables.
> ⚠️ **Regla de oro del SPI DMA:** El buffer receptor (rx_buffer) siempre debe tener un tamaño igual o mayor al length configurado en la transacción.
> 
### 2. Discrepancia de nombres entre .h y .cpp (Error de compilación)
En tu archivo de cabecera (.h) declaraste:
```cpp
SPIResponseFrame_t* rx_buffer_dma;
SPIResponseFrame_t* rx_stable;
SPIResponseFrame_t* rx_active;

```
Pero en el archivo .cpp inicializas y usas variables distintas: rx_buffer_a, rx_buffer_b, rx_dma y rx_safe. El compilador protestará diciendo que estas variables no existen en la clase.
### 3. El spi_mutex se quedó "de adorno"
En el constructor creas spi_mutex, pero en sendSPIFrame no lo estás utilizando. Si tienes más de una tarea en FreeRTOS llamando a sendDriveCommand() o sendStopCommand() al mismo tiempo, ambas intentarán hacer memcpy sobre tx_buffer_dma de forma simultánea, corrompiendo el comando antes de enviarlo.
## 🛠️ Código Corregido y Optimizado
### 1. Corrección en spi_master.h
Asegura que los nombres coincidan y añade el tipado correcto.
```cpp
#ifndef SPI_MASTER_H
#define SPI_MASTER_H

#include "SPIDataProtocol.h"
#include <driver/spi_master.h>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

class SPIMaster {
private:
    bool initialized;
    spi_device_handle_t spi;
    uint32_t errorCounter;

    // Mutexes
    SemaphoreHandle_t spi_mutex;
    SemaphoreHandle_t swap_mutex;

    // Buffers DMA físicos
    SPICommandFrame_t* tx_buffer_dma;
    SPIResponseFrame_t* rx_buffer_a;
    SPIResponseFrame_t* rx_buffer_b;

    // Punteros de intercambio (Ping-Pong)
    SPIResponseFrame_t* rx_dma;   // Apunta al buffer donde escribe el hardware
    SPIResponseFrame_t* rx_safe;  // Apunta al buffer seguro para lectura

    void swapBuffers();

public:
    SPIMaster();
    ~SPIMaster();
    bool begin();
    bool sendSPIFrame(uint8_t* data, size_t len);
    void sendDriveCommand(float speed, float angle_deg, bool tracking);
    void sendStopCommand();
    SensorPayload_t getLastResponse(SensorPayload_t* payload = nullptr);
};

#endif

```
### 2. Corrección en spi_master.cpp
Añadimos la protección del spi_mutex y cambiamos free() por heap_caps_free() (es una buena práctica usar su contraparte simétrica para liberar memoria de capacidades específicas).
```cpp
#include "spi_master.h"

SPIMaster::SPIMaster() : initialized(false), spi(nullptr), errorCounter(0) {
    // Asignar buffers DMA alineados
    tx_buffer_dma = (SPICommandFrame_t*) heap_caps_aligned_alloc(32, sizeof(SPICommandFrame_t), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    rx_buffer_a   = (SPIResponseFrame_t*) heap_caps_aligned_alloc(32, sizeof(SPIResponseFrame_t), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    rx_buffer_b   = (SPIResponseFrame_t*) heap_caps_aligned_alloc(32, sizeof(SPIResponseFrame_t), MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);

    rx_dma  = rx_buffer_a;     
    rx_safe = rx_buffer_b;    

    spi_mutex  = xSemaphoreCreateMutex();
    swap_mutex = xSemaphoreCreateMutex();

    if (tx_buffer_dma) memset(tx_buffer_dma, 0, sizeof(SPICommandFrame_t));
    if (rx_buffer_a)   memset(rx_buffer_a, 0, sizeof(SPIResponseFrame_t));
    if (rx_buffer_b)   memset(rx_buffer_b, 0, sizeof(SPIResponseFrame_t));
}

SPIMaster::~SPIMaster() {
    if (tx_buffer_dma) heap_caps_free(tx_buffer_dma);
    if (rx_buffer_a)   heap_caps_free(rx_buffer_a);
    if (rx_buffer_b)   heap_caps_free(rx_buffer_b);
    if (spi_mutex)     vSemaphoreDelete(spi_mutex);
    if (swap_mutex)    vSemaphoreDelete(swap_mutex);
    if (spi) {
        spi_bus_remove_device(spi);
        spi = nullptr;
    }
}

// ... El método begin() se mantiene igual ...

bool SPIMaster::sendSPIFrame(uint8_t* data, size_t len) {
    if (!data || !initialized || !tx_buffer_dma || !rx_dma) return false;

    // ✅ Mutex para evitar que múltiples tareas pisen el tx_buffer_dma
    if (xSemaphoreTake(spi_mutex, pdMS_TO_TICKS(10)) != pdTRUE) return false;

    // Copiar comando seguro al buffer DMA
    memcpy(tx_buffer_dma, data, std::min(len, sizeof(SPICommandFrame_t)));
    
    // Limpiamos el buffer actual donde va a escribir el DMA
    memset(rx_dma, 0, sizeof(SPIResponseFrame_t));

    spi_transaction_t trans = {};
    trans.length = sizeof(SPIResponseFrame_t) * 8;  
    trans.tx_buffer = tx_buffer_dma;
    trans.rx_buffer = rx_dma;

    esp_err_t ret = spi_device_transmit(spi, &trans);
    bool success = false;

    if (ret == ESP_OK) {
        // Intercambio atómico de punteros
        swapBuffers();

        // ✅ Ahora rx_safe tiene la información fresca y rx_dma tiene la vieja
        if (rx_safe->magic == SPI_MAGIC_SLAVE) {
            uint16_t crc = calculateCRC16((const uint8_t*)&rx_safe->payload, sizeof(SensorPayload_t));
            if (crc == rx_safe->crc16) {
                errorCounter = 0;
                success = true;
            }
        }
    }

    if (!success) {
        errorCounter++;
    }

    xSemaphoreGive(spi_mutex); // ✅ Liberar acceso al bus
    return success;
}

```
### 3. Corrección Crítica en el Slave (spi_slave.cpp)
Para solucionar el desbordamiento de memoria, el buffer de recepción del Slave (spi_rx_buffer) **debe ser del tamaño de la respuesta completa**, o al menos igual al tamaño máximo de la transacción.
```cpp
void SPISlave::queueNextTransaction() {
    // ✅ Cambiar a sizeof(SPIResponseFrame_t) para evitar el Buffer Overflow del DMA
    memset(spi_rx_buffer, 0, sizeof(SPIResponseFrame_t)); 
    memset(&transaction, 0, sizeof(spi_slave_transaction_t));
    
    transaction.length = sizeof(SPIResponseFrame_t) * 8;  
    transaction.rx_buffer = spi_rx_buffer; // Debe apuntar a un buffer de tamaño >= sizeof(SPIResponseFrame_t)
    transaction.tx_buffer = spi_tx_buffer;
    
    esp_err_t ret = spi_slave_queue_trans(spi_host, &transaction, portMAX_DELAY);
    if (ret != ESP_OK) {
        Serial.printf("❌ Error queue: 0x%X\n", ret);
    }
}

```
## 📈 Resumen del Funcionamiento (Por qué ahora sí funciona)
 1. **Alineación:** El uso de heap_caps_aligned_alloc(32, ...) satisface perfectamente las exigencias exigidas por el controlador DMA del ESP32.
 2. **Sincronía de Reloj:** Al medir ambos lados exactamente sizeof(SPIResponseFrame_t) * 8 bits, no se cortan las transmisiones a la mitad. El master envía el comando (y el padding automático) mientras el slave devuelve toda su telemetría.
 3. **Punteros Atómicos (Ping-Pong):** Cuando sendSPIFrame termina, swapBuffers() intercambia las etiquetas de los buffers en un par de ciclos de reloj. La tarea consumidora leerá rx_safe sin interferir con la siguiente ráfaga de datos que el DMA volcará en rx_dma.
