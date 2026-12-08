# Control y Teach Pendant HMI — Brazo Robótico 4-DOF (MicroPython)

Sistema de control e interfaz física (**Teach Pendant**) para un **brazo robótico manipulador de 4 grados de libertad (4-DOF)** programado en **MicroPython**, dividido en dos tarjetas ESP32:

1. **Mando Portátil / Teach Pendant (`mando_esp32/` → `ESP-WROOM-32`, 30 pines USB-C):**
   - Pantalla TFT 2.8" `320×240` SPI (`TPM408-2.8`), 2 joysticks `HW-504` y botonera de membrana de 5 teclas (`ZRX-543`).
   - Implementa 3 interfaces locales en [`mando_esp32/mando_main.py`](mando_esp32/mando_main.py): **Calibración** (`Z1..Z4`, `HZ`, `H`), **Movimiento Angular** (`Q1..Q4`) y **Movimiento Cartesiano** (`X, Y, Z, Phi/Q4` con diagrama cinemático 2D en vivo y validación de IK), emitiendo comandos compatibles con la consola de `Reto 3` (puente desacoplado listo para conectar Wi-Fi en la siguiente fase).
2. **Controlador del Brazo (`brazo_esp32s3/` → `ESP32-S3 DevKitC`):**
   - Control en cascada P–PI a `20 kHz` PWM, lectura de encoders por hardware (`PCNT`), filtro de Kalman 1D, cinemática directa/inversa (`DH` + Jacobiano `DLS`), anti-colisión por corriente (`ADS1115`), electroimán y persistencia en `NVS`.

---

## 1. Diagrama de Conexiones — `ESP-WROOM-32` (Mando HMI)

![Esquemático eléctrico del Teach Pendant ESP-WROOM-32](docs/esquematico_teach_pendant.svg)

Vista superior de la placa (`30 pines`) con el conector **USB-C arriba** y la **antena Wi-Fi abajo**:

```text
                       [  USB-C  ]
                     +-------------+
  3V3 (TFT+Joys)  1  | 3V3     VIN |  1  (Libre - 5V, NO usar en 3.3V)
  GND (TFT+Joys)  2  | GND     GND |  2  Teclado Pin 1 (Comun GND - Marron)
  Libre           3  | D15     D13 |  3  Teclado B5 (Verde - OK / Vel)
  TFT DC          4  | D2      D12 |  4  [NO USAR - Strapping MTDI]
  Libre           5  | D4      D14 |  5  Teclado B4 (Amarillo 3 - Atras)
  Teclado B3      6  | D16     D27 |  6  Teclado B2 (Amarillo 1 - Home)
  Teclado B1      7  | D17     D26 |  7  Joystick 2 (Der) SW
  TFT CS          8  | D5      D25 |  8  Joystick 1 (Izq) SW
  TFT SCK (SPI2)  9  | D18     D33 |  9  Joystick 1 (Izq) VRy (Inv)
  Libre          10  | D19     D32 | 10  Joystick 1 (Izq) VRx (Inv)
  Libre (I2C)    11  | D21     D35 | 11  Joystick 2 (Der) VRy (Input only)
  [USB Serial]   12  | RX0     D34 | 12  Joystick 2 (Der) VRx (Input only)
  [USB Serial]   13  | TX0      VN | 13  Libre (GPIO 39 - ADC1 Input only)
  Libre (I2C)    14  | D22      VP | 14  Libre (GPIO 36 - ADC1 Input only)
  TFT SDI (MOSI) 15  | D23      EN | 15  Reset (NO conectar)
                     +-------------+
                       [  ANTENA ]
```

---

## 2. Tabla Completa Pin por Pin — `ESP-WROOM-32` (30 pines)

### Fila Izquierda (de arriba hacia abajo, USB-C arriba)

| Pin | Etiqueta | GPIO | Periférico / Señal conectada | Configuración / Notas |
| :-: | :--- | :-: | :--- | :--- |
| 1 | **`3V3`** | — | **Nodo común `3.3V`** (Rojo) | Alimenta TFT (`VCC`, `RESET`, `LED`) y Joysticks (`+5V` conectados a `3.3V`) |
| 2 | **`GND`** | — | **Nodo común `GND`** (Marrón) | Tierra común para TFT (`GND`) y Joysticks (`GND`) |
| 3 | `D15` | `15` | *Libre* | Disponible |
| 4 | **`D2`** | `2` | **Pantalla TFT → `DC`** | Salida digital (Datos/Comando) |
| 5 | `D4` | `4` | *Libre* | Disponible |
| 6 | **`D16`** | `16` | **Teclado `B3`** (Amarillo 2, centro) | `INPUT_PULLUP` — Electroimán (`E1`/`E0`) |
| 7 | **`D17`** | `17` | **Teclado `B1`** (Rojo, arriba) | `INPUT_PULLUP` — `STOP` de emergencia (`S`) |
| 8 | **`D5`** | `5` | **Pantalla TFT → `CS`** | Salida digital (Chip Select SPI) |
| 9 | **`D18`** | `18` | **Pantalla TFT → `SCK`** | `SPI(2)` Clock (`20 MHz`, Mode 0) |
| 10 | `D19` | `19` | *Libre* | Disponible (MISO de `SPI(2)` sin conectar) |
| 11 | `D21` | `21` | *Libre* | Reservado si se agrega I2C (`SDA`) |
| 12 | `RX0` | `3` | *Reservado USB Serial* | **No conectar** (bloquea consola/programación USB) |
| 13 | `TX0` | `1` | *Reservado USB Serial* | **No conectar** (bloquea consola/programación USB) |
| 14 | `D22` | `22` | *Libre* | Reservado si se agrega I2C (`SCL`) |
| 15 | **`D23`** | `23` | **Pantalla TFT → `SDI (MOSI)`** | `SPI(2)` Datos hacia pantalla |

### Fila Derecha (de arriba hacia abajo, USB-C arriba)

| Pin | Etiqueta | GPIO | Periférico / Señal conectada | Configuración / Notas |
| :-: | :--- | :-: | :--- | :--- |
| 1 | `VIN` | — | *Libre (`5V` USB)* | **No usar** para los módulos (el ADC del ESP32 es de `3.3V`) |
| 2 | **`GND`** | — | **Teclado Pin 1 — Común (`GND`)** | Cable marrón del conector `ZRX-543` |
| 3 | **`D13`** | `13` | **Teclado `B5`** (Verde, abajo) | `INPUT_PULLUP` — `OK / Ejecutar` y velocidad `x1/x2/x5/x10` |
| 4 | `D12` | `12` | ⚠️ **NO USAR** | Pin *strapping* (`MTDI`): un `PULL_UP` impide el arranque |
| 5 | **`D14`** | `14` | **Teclado `B4`** (Amarillo 3, junto al verde) | `INPUT_PULLUP` — `Atrás / Volver al Menú` |
| 6 | **`D27`** | `27` | **Teclado `B2`** (Amarillo 1, junto al rojo) | `INPUT_PULLUP` — `Home Operativo` (`H 25.0`) |
| 7 | **`D26`** | `26` | **Joystick 2 (Derecho) → `SW`** | `INPUT_PULLUP` — Alterna `PHI ↔ Q4` (Cart.) / `Q4=0°` (Ang.) |
| 8 | **`D25`** | `25` | **Joystick 1 (Izquierdo) → `SW`** | `INPUT_PULLUP` — Velocidad `x1/x2/x5/x10` / `OK` en Menú |
| 9 | **`D33`** | `33` | **Joystick 1 (Izquierdo) → `VRy`** | `ADC1_CH5` (`ATTN_11DB`), **invertido (`4095 - raw`)** |
| 10 | **`D32`** | `32` | **Joystick 1 (Izquierdo) → `VRx`** | `ADC1_CH4` (`ATTN_11DB`), **invertido (`4095 - raw`)** |
| 11 | **`D35`** | `35` | **Joystick 2 (Derecho) → `VRy`** | `ADC1_CH7` (`ATTN_11DB`), normal *(solo entrada, sin `PULL_UP`)* |
| 12 | **`D34`** | `34` | **Joystick 2 (Derecho) → `VRx`** | `ADC1_CH6` (`ATTN_11DB`), normal *(solo entrada, sin `PULL_UP`)* |
| 13 | `VN` | `39` | *Libre* | `ADC1_CH3` disponible *(solo entrada)* |
| 14 | `VP` | `36` | *Libre* | `ADC1_CH0` disponible *(solo entrada)* |
| 15 | `EN` | — | *Reset de placa* | **No conectar** |

---

## 3. Detalle y Calibración por Periférico (Mando)

### Pantalla TFT 2.8" (`TPM408-2.8`, `240×320`)
- **Pines conectados:** `VCC`, `RESET` y `LED` puenteados a **`3.3V`**; `GND` a **`GND`**; `CS` → **`D5`**; `DC` → **`D2`**; `SDI(MOSI)` → **`D23`**; `SCK` → **`D18`**. (`SDO(MISO)`, `T_*` y `SD_*` sin conectar).
- **Parámetros verificados:** `SPI(2)` a `20 MHz` **Mode 0** (`polarity=0, phase=0`), resolución horizontal `320×240`, **`MADCTL = 0xA0`**, **`INVOFF (0x20)`**, orden de color **`RGB`** (`BGR = False`).

### Joysticks `HW-504` (`3.3V` en `ADC1`)
- Se alimentan a **`3.3V`** (no a `5V`) y usan exclusivamente canales **`ADC1`** (`D32`, `D33`, `D34`, `D35`) para mantener compatibilidad cuando se active el Wi-Fi.
- **Joystick 1 (Izquierdo)** está montado rotado `180°`, por lo que `VRx` (`D32`) y `VRy` (`D33`) aplican `4095 - lectura` en software.
- Los pines `D34` y `D35` del ESP32 no tienen resistencia pull-up interna, por lo que solo deben recibir ejes analógicos (`VRx`/`VRy`) y nunca pulsadores (`SW`).

### Tecladito de Membrana 5 Botones (`ZRX-543`)
- Pin 1 (cable marrón) a **`GND`**; pines 2–6 a entradas con **`Pin.PULL_UP`** (activos en `0`, antirrebote `35 ms`).
- Orden físico de arriba hacia abajo: **`B1` Rojo (`D17`) → `B2` Amarillo (`D27`) → `B3` Amarillo (`D16`) → `B4` Amarillo (`D14`) → `B5` Verde (`D13`)**.

---

## 4. Referencia de Pines — `ESP32-S3 DevKitC` (Controlador del Brazo)

Definidos en [`brazo_esp32s3/main.py`](brazo_esp32s3/main.py):

| Función | Pines GPIO (`ESP32-S3`) |
| :--- | :--- |
| **Entrada analógica fuente (`ADC`)** | `[10]` |
| **PWM Izquierdo (`M1..M4`, 20 kHz)** | `[7, 5, 16, 18]` |
| **PWM Derecho (`M1..M4`, 20 kHz)** | `[6, 4, 15, 17]` |
| **I2C (`SDA, SCL` — `ADS1115`)** | `[8, 9]` |
| **Encoders Canal A (`M1..M4`)** | `[14, 12, 47, 19]` |
| **Encoders Canal B (`M1..M4`)** | `[13, 11, 48, 20]` |
| **Salida digital (Electroimán)** | `[2]` |

---

## 5. Documentación Técnica y Académica (`docs/`)

| Documento | Contenido principal |
| :--- | :--- |
| [`docs/esquematico_teach_pendant.svg`](docs/esquematico_teach_pendant.svg) | Esquemático eléctrico vectorial de la `ESP-WROOM-32` y periféricos del mando |
| [`docs/01_guia_teach_pendant_y_esquematico.md`](docs/01_guia_teach_pendant_y_esquematico.md) | Guía de implementación, montaje, carga en flash y manual de las 3 interfaces |
| [`docs/02_arquitectura_codigo_y_librerias.md`](docs/02_arquitectura_codigo_y_librerias.md) | Arquitectura por capas, librerías de MicroPython, código comentado y resumen para diapositivas |
| [`docs/03_resultados_dificultades_y_conclusiones.md`](docs/03_resultados_dificultades_y_conclusiones.md) | Resultados obtenidos, 7 dificultades resueltas, conclusiones y viabilidad académica |
| [`docs/Lista de Materiales - Brazo Robótico Strelet I.pdf`](<docs/Lista de Materiales - Brazo Robótico Strelet I.pdf>) | Lista de materiales, componentes y referencias del brazo robótico Strelet I |
| [`docs/Manual de Ensamble - Brazo Robótico Strelet I.pdf`](<docs/Manual de Ensamble - Brazo Robótico Strelet I.pdf>) | Manual de montaje mecánico y ensamble del brazo robótico Strelet I |

---

## 6. Estructura del Repositorio y Carga en Thonny

```text
Proyecto/
├── docs/                     # Documentacion tecnica y esquematico para entrega final
│   ├── esquematico_teach_pendant.svg
│   ├── 01_guia_teach_pendant_y_esquematico.md
│   ├── 02_arquitectura_codigo_y_librerias.md
│   ├── 03_resultados_dificultades_y_conclusiones.md
│   ├── Lista de Materiales - Brazo Robótico Strelet I.pdf
│   └── Manual de Ensamble - Brazo Robótico Strelet I.pdf
├── mando_esp32/              # Firmware del mando (subir contenido a / de la ESP-WROOM-32)
│   ├── main.py               # Auto-arranque al encender (llama mando_main.main())
│   ├── mando_main.py         # Menu + Calibracion + Mov. Angular + Mov. Cartesiano
│   ├── mando_config.py       # Pines, calibracion TFT (M0:OFF+RGB) y ejes verificados
│   ├── kinematic.py          # Cinematica directa (DH) e inversa 4-DOF
│   └── test_mando.py         # Utilidad de diagnostico de pantalla, joysticks y teclado
├── brazo_esp32s3/            # Firmware del brazo (subir contenido a / de la ESP32-S3)
│   ├── main.py               # Bucle principal 100 Hz + NVS
│   ├── controlmanager.py     # Control en cascada P-PI, Kalman 1D y trayectorias
│   ├── kinematic.py          # Cinematica DH / IK / DLS
│   ├── systemconfig.py       # Hardware (PCNT, PWM 20 kHz, I2C/ADS1115, ADC, NVS)
│   ├── menumanager.py        # Consola serial no bloqueante
│   ├── wifimanager.py        # Servidor HTTP /datos y /cmd (fase siguiente)
│   ├── menucontroller.py     # Maquina de estados HMI de referencia
│   ├── menuview.py           # Vistas TFT de referencia
│   └── st7789.py             # Driver ST7789 de referencia
└── CodigoOriginalArduino/    # Codigo fuente original en C++/Arduino
```

### Cómo evitar que la pantalla quede en blanco al desconectar y reconectar
Al pulsar **Run (`F5`)** en Thonny el script se ejecuta solo en **RAM**; al quitar y volver a poner el USB, MicroPython busca automáticamente `/main.py` en la **memoria flash** de la placa.
Para que el mando arranque solo cada vez que lo conectes:
1. En Thonny activa **View → Files** (*Ver → Archivos*).
2. En el panel izquierdo (tu PC) entra a `mando_esp32/` y sube a la raíz `/` de la `ESP-WROOM-32` (`Upload to /`): `main.py`, `mando_main.py`, `mando_config.py` y `kinematic.py`.
3. Pulsa **EN/Reset** o desconecta y reconecta el USB: ahora arrancará directo en el Menú Principal.
