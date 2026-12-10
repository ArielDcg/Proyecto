# Brazo Robótico 4-DOF Strelet I y Teach Pendant HMI (MicroPython)

Sistema de control e interfaz física (**Teach Pendant**) para un **brazo robótico manipulador de 4 grados de libertad (4-DOF)** programado en **MicroPython**, organizado en dos nodos ESP32 desacoplados:

1. **Controlador del Brazo (`brazo_esp32s3/` → `ESP32-S3 DevKitC`):** control en cascada P–PI (`100 Hz / 400 Hz`) sobre PWM a `20 kHz`, lectura de encoders por hardware (`PCNT 4x`), filtro de Kalman 1D escalar, cinemática directa/inversa (`DH` + `DLS`), supervisión por corriente (`ADS1115`) y persistencia en `NVS`.
2. **Teach Pendant Portátil (`mando_esp32/` → `ESP-WROOM-32` 30 pines):** pantalla TFT 2.8" `320×240` (`TPM408-2.8`), 2 joysticks `HW-504` y teclado de 5 botones (`ZRX-543`) con **Calibración**, **Movimiento Angular** y **Movimiento Cartesiano** (diagrama cinemático 2D + radar `Q1` y validación IK en vivo) vía `CommandBridge`.

| Modelo CAD de referencia | Prototipo físico ensamblado |
| :---: | :---: |
| ![Modelo CAD Brazo Strelet I](docs/img/brazo_cad.jpg) | ![Prototipo físico Brazo Strelet I](docs/img/brazo_real.jpg) |

---

## 1. Documentación Técnica y Académica (`docs/`)

| Documento | Contenido |
| :--- | :--- |
| [`docs/01_materiales_ensamble_y_brazo.md`](docs/01_materiales_ensamble_y_brazo.md) | Lista de materiales (BOM en COP), manual ilustrado de ensamble mecánico y puesta en marcha de la `ESP32-S3` |
| [`docs/02_guia_teach_pendant_y_esquematico.md`](docs/02_guia_teach_pendant_y_esquematico.md) | Tabla completa pin por pin (`30 pines`), criterios eléctricos, carga en flash y manual de las 3 interfaces HMI |
| [`docs/03_arquitectura_codigo_y_librerias.md`](docs/03_arquitectura_codigo_y_librerias.md) | Arquitectura por capas, librerías nativas de MicroPython, protocolo Serial (`Reto 3`) y láminas de exposición |
| [`docs/04_resultados_dificultades_y_conclusiones.md`](docs/04_resultados_dificultades_y_conclusiones.md) | Resultados, dificultades resueltas, conclusiones, viabilidad académica y retos para futuros estudiantes |
| [`docs/esquematico_brazo_esp32s3.svg`](docs/esquematico_brazo_esp32s3.svg) | Esquemático eléctrico vectorial del controlador del brazo (`ESP32-S3`) |
| [`docs/esquematico_teach_pendant.svg`](docs/esquematico_teach_pendant.svg) | Esquemático eléctrico vectorial del Teach Pendant (`ESP-WROOM-32`) |

---

## 2. Esquemáticos de Conexión y Resumen Rápido de Pines

### 2.1 Controlador del Brazo (`ESP32-S3 DevKitC`)

![Esquemático eléctrico del brazo ESP32-S3](docs/esquematico_brazo_esp32s3.svg)

| Función (`brazo_esp32s3/main.py`) | Pines GPIO (`ESP32-S3`) | Notas |
| :--- | :--- | :--- |
| **PWM Puentes H (`M1..M4`, 20 kHz)** | `LPWM: [7, 5, 16, 18]` · `RPWM: [6, 4, 15, 17]` | Ejes Base, Hombro, Codo y Muñeca |
| **Encoders Cuadratura (`PCNT 4x`)** | `A: [14, 12, 47, 19]` · `B: [13, 11, 48, 20]` | Referencia lógica a `3.3 V` |
| **Sensado de Corriente (`I2C`)** | `SDA: 8`, `SCL: 9` | `ADS1115` (`0x48`, `A0..A3 ← IS1..IS4`) |
| **Voltaje Fuente `12 V` (`ADC1`)** | `10` | Divisor resistivo (`factor = 7.66`, sin `3V3`) |
| **Electroimán (`TCP`)** | `2` | Salida digital hacia módulo relé `12 V` |

*(Respaldo de configuraciones alternativas y restricciones de placa en [`CodigoOriginalArduino/referencia_pines_esp32s3.md`](CodigoOriginalArduino/referencia_pines_esp32s3.md)).*

### 2.2 Teach Pendant HMI (`ESP-WROOM-32`, 30 pines)

![Esquemático eléctrico del Teach Pendant ESP-WROOM-32](docs/esquematico_teach_pendant.svg)

| Periférico | Pines (`ESP-WROOM-32`) | Configuración verificada |
| :--- | :--- | :--- |
| **TFT 2.8" (`TPM408-2.8`)** | `CS: D5`, `DC: D2`, `SCK: D18`, `MOSI: D23` | `SPI(2)` `20 MHz`, `MADCTL = 0xA0`, `INVOFF`, `RGB` (`VCC/RST/LED → 3.3V`) |
| **Joystick 1 Izq. (`HW-504`, rotado `180°`)** | `VRx: D32`, `VRy: D33`, `SW: D25` | `ADC1` a `3.3 V`, ejes invertidos en software (`4095 - raw`) |
| **Joystick 2 Der. (`HW-504`)** | `VRx: D34`, `VRy: D35`, `SW: D26` | `ADC1` a `3.3 V` (`D34/D35` solo entrada analógica) |
| **Teclado `ZRX-543` (`5 botones`)** | `B1..B5: D17, D27, D16, D14, D13` (`GND` común) | `INPUT_PULLUP` (`35 ms` antirrebote); `D12` **libre** (*strapping* `MTDI`) |

*(Tabla completa de los 30 pines y manual de operación en [`docs/02_guia_teach_pendant_y_esquematico.md`](docs/02_guia_teach_pendant_y_esquematico.md)).*

---

## 3. Estructura del Repositorio y Carga en Thonny

```text
Proyecto/
├── cad/                                          # Modelos 3D (.stl) del brazo y herramientas en orden de ensamble
│   ├── 01_base.stl .. 06_articulacion_muneca.stl
│   └── 07_tool_calibracion.stl, 08_tool_electroiman.stl
├── docs/                                         # Documentacion unificada, imagenes y esquematicos SVG
│   ├── img/                                      # Fotos del brazo y 16 figuras del manual de ensamble
│   ├── esquematico_brazo_esp32s3.svg
│   ├── esquematico_teach_pendant.svg
│   ├── 01_materiales_ensamble_y_brazo.md
│   ├── 02_guia_teach_pendant_y_esquematico.md
│   ├── 03_arquitectura_codigo_y_librerias.md
│   └── 04_resultados_dificultades_y_conclusiones.md
├── brazo_esp32s3/                                # Firmware del controlador (subir a / de la ESP32-S3)
│   ├── main.py, controlmanager.py, kinematic.py, systemconfig.py, menumanager.py
│   └── wifimanager.py, menucontroller.py, menuview.py, st7789.py
├── mando_esp32/                                  # Firmware del mando (subir a / de la ESP-WROOM-32)
│   ├── main.py, mando_main.py, mando_config.py, kinematic.py
│   └── test_mando.py                             # Utilidad de diagnostico de hardware (11/11)
└── CodigoOriginalArduino/                        # Codigo C++/Arduino original y respaldo de pines ESP32-S3
```

### Carga rápida en memoria flash (arranque autónomo)
En **Thonny** (`View → Files`), subir con **Upload to /** a la raíz de la memoria flash de cada tarjeta para evitar que ejecuten solo en RAM (`F5`) y arranquen directo al energizarse:
* **En `ESP-WROOM-32` (`mando_esp32/`):** `main.py`, `mando_main.py`, `mando_config.py` y `kinematic.py`.
* **En `ESP32-S3` (`brazo_esp32s3/`):** `main.py`, `systemconfig.py`, `kinematic.py`, `controlmanager.py` y `menumanager.py` *(más `ads1x15.py` si se usa el módulo `ADS1115`)*.
