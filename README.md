# Guía Edge

**Módulo IoT para museos.** Cuando alguien se detiene frente a una pieza, enciende la luz, saluda y cuenta su historia en español o inglés. Funciona sin internet.

<p align="center"><img src="docs/img/prototipo.jpg" width="330" alt="Prototipo: sensor y tira LED en el mástil, botones ES, EN y OFF al frente"></p>

| Qué buscas | Dónde está |
|---|---|
| **Informe final** | [docs/Informe_Final_Guia_Edge.pdf](docs/Informe_Final_Guia_Edge.pdf) |
| **Código de la placa** | [firmware/PunoS3_V4](firmware/PunoS3_V4) |
| **Circuito en KiCad** | [hardware](hardware) |
| **Demostración del panel** | [simulador](simulador) |

## Cómo funciona

1. El sensor detecta a alguien a 1 m o menos.
2. Si se queda 3 s, se enciende la luz y suena el saludo.
3. Con **ES** o **EN** se escucha la historia. **OFF** detiene el audio.
4. Al irse, el audio se corta y la luz se apaga a los 5 s.

El encargado ve todo desde el celular y puede controlar la luz y el audio.

![Panel web durante una visita](docs/img/panel.png)

## Arquitectura

![Arquitectura por capas](docs/img/arquitectura.png)

## Circuito

![Esquema del circuito](docs/img/circuito.png)

| Módulo | Pines del ESP32-S3 |
|---|---|
| VL53L1X (I²C) | SDA 8, SCL 9 |
| LDR | GPIO 7 alimenta el divisor, GPIO 1 lee |
| Botones ES, EN, OFF | 4, 5, 6 |
| MP3-TF-16P (UART) | TX 17 con 1 kΩ, RX 16 |
| D4184 y tira LED (PWM) | 14 |
| HW-125 (SPI) | CS 10, MOSI 11, SCK 12, MISO 13 |

## Componentes

![Componentes y precios](docs/img/componentes.png)

## Instalación

1. Abre `firmware/PunoS3_V4/PunoS3_V4.ino` en Arduino IDE.
2. Instala el paquete **esp32** de Espressif y la biblioteca **VL53L1X** de Pololu.
3. Copia `clave.example.h` como `clave.h` y escribe la clave de tu red Wi-Fi.
4. Elige la placa **ESP32S3 Dev Module** y sube el programa.
5. En la microSD del reproductor crea la carpeta `mp3` con estos archivos:

| Archivo | Contenido |
|---|---|
| `0001.mp3` | Historia en español |
| `0002.mp3` | Historia en inglés |
| `0003.mp3` | Reservado para quechua |
| `0004.mp3` | Saludo |

6. Conéctate a la red **Puno-S3** y abre `http://192.168.4.1`.

> **Cuidado:** no conectes el USB y la fuente externa a la vez, y no apliques 12 V a la placa. La fuente es de 12 V y 2 A: con una tira LED demasiado larga, la placa se reinicia.

## Equipo

Anderson Alexis Condori Castillo · Crisberth Aparicio Juli Yana · Joel Edwars Mallea Bustinza · Yeferson Miranda Josec · Alex Daniel Quispe Tapia

Curso Internet de las Cosas · Docente: Pablo Cesar Tapia Catacora
Escuela Profesional de Ingeniería de Sistemas, Universidad Nacional del Altiplano, Puno, 2026
