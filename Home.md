Welcome to the ESP32_S3_Cam_YOLO wiki!

Se trata de un sistema que maneja un carro de dos ruedas mediante la Web. Tengo dos procesadores Esp32-S3 conectados entre si por SPI. El esclavo: 

1) lee tres sensores tof fijos (frente, izquierda y derecha) y dos encoders de las ruedas 

2) maneja los motores mediante PID en base a comandos del máster y 

3) envía al máster las lecturas de los sensores. El máster a su vez tiene una cámara, manda las imágenes por WebSockets a una página web que controla el sistema.

Combinar encoders (odometría) con sensores TOF es una técnica clásica en robótica para construir un mapa del entorno y estimar la posición del robot (lo que se conoce como SLAM – Localización y Mapeo Simultáneos).
Vamos a potenciar específicamente el ESP32 esclavo para que, además de enviar datos crudos, procese localmente la fusión sensorial y envíe al maestro información de más alto nivel.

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