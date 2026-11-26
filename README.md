# Proyecto Microcontroladores

Sistema de control e interfaz HMI para un brazo robótico manipulador de **4-DOF** en **MicroPython** sobre **ESP32-S3 DevKitC**.

## Módulos principales

- `main.py`: Definición de pines ESP32-S3, parámetros físicos y bucle principal no bloqueante.
- `systemconfig.py`: Abstracción de hardware (PCNT, PWM 20 kHz, I2C/ADS1115, ADC, NVS, SPI ST7789 y botonera HMI con antirrebote).
- `kinematic.py`: Cinemática directa (DH), inversa y Jacobiano 3×4 / DLS.
- `controlmanager.py`: Control en cascada P–PI, filtro de Kalman 1D, compensación de gravedad y `syncJointZero`.
- `menumanager.py`: Consola serial no bloqueante (`select.poll`).
- `st7789.py`: Driver SPI para pantalla TFT ST7789 (320×240, `MADCTL=0xA0`, primitivas geométricas y `framebuf`).
- `menuview.py`: Vistas gráficas de menú principal, *jogging* angular, modo posición con diagrama cinemático vivo, calibración y estado/control Wi-Fi.
- `menucontroller.py`: Máquina de estados MVC que coordina entradas físicas (`OK`/`Back` + keypad 5 botones), pantalla, `ControlManager` y `WifiManager`.
- `wifimanager.py`: Conexión Wi-Fi STA y servidor HTTP embebido (`/`, `/datos`, `/cmd`) 100 % no bloqueantes.
- `CodigoOriginalArduino/`: Código fuente original de referencia en C++/Arduino.
