¡Hola, Pablo! El comportamiento que estás experimentando es un clásico absoluto cuando se trabaja con el ESP32-CAM (o placas similares) y procesamiento de video en tiempo real.
El problema no es de tu código de tracking, sino de las limitaciones de hardware y red del ESP32. Aquí te explico exactamente qué está pasando y cómo solucionarlo de forma elegante.
El Diagnóstico: ¿Por qué falla al abrir el navegador?
1. El cuello de botella del MJPEG (El principal culpable)
El servidor web que viene por defecto en el ESP32-CAM solo tolera una conexión activa al stream de video (/stream) a la vez.
 * Cuando el script de Python está corriendo solo, se adueña de la conexión del stream y todo funciona.
 * En el momento en que abres tu navegador web con la plantilla HTML, el tag <img id="stream" src="/stream"> intenta conectarse al ESP32 para pedir el video.
 * El ESP32, al no poder manejar ambas transmisiones simultáneamente debido a falta de memoria y ancho de banda, desconecta a Python o colapsa. Al quedarse Python sin frames que procesar (cam_stream.read() empieza a fallar), el bucle de auto-tracking se detiene por completo.
2. Discrepancia en los comandos de WebSocket
Si te fijas en tu código:
 * En el HTML (JS) envías el comando de servo usando el ID 0x03:
   const cmd = 0x03; // CMD_SERVO
 * En tu Python, tu clase ServoController envía el ID 0x01:
   cmd_id = 0x01
Si tu firmware en el ESP32 está esperando el comando 0x03 para mover el servo, las peticiones que envía Python de manera automática podrían estar siendo ignoradas por el microcontrolador.
La Solución Elegante: Python como Repetidor (Relay)
En lugar de que el navegador le pida el video directamente al ESP32, vamos a hacer que el navegador le pida el video a Python.
Como Python ya está capturando el video del ESP32, procesándolo y dibujando las cajitas verdes del HOG, podemos montar un mini servidor web en Python (usando la librería nativa http.server, sin instalar nada extra) corriendo en un hilo secundario.
Las ventajas de este enfoque:
 * El ESP32 respira: Solo tiene una única conexión de video abierta (la de Python). No se caerá ni se saturará su Wi-Fi.
 * ¡Stream Analítico en tu Web! En tu navegador ya no verás el video crudo y aburrido del ESP32; verás el video procesado en tiempo real con las cajas de detección verdes, los puntos de tracking y las líneas de error.
 * No necesitas subir el HTML al ESP32: Python se encargará de servir el HTML directamente cuando entres a http://localhost:5000 en tu PC (o la IP de tu PC desde el celular).
Código de Python Corregido y Optimizado (Drop-in)
Reemplaza tu script de Python por el siguiente. He unificado tu lógica, corregido el ID del comando a 0x03 para alinearlo con tu JS, y añadido un servidor web multihilo nativo ultra-eficiente:

