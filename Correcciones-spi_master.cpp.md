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
