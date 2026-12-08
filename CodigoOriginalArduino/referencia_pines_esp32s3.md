# Referencia de Asignación de Pines — `ESP32-S3 DevKitC` (Respaldo)

Este documento conserva las dos asignaciones de pines de la tarjeta **ESP32-S3 DevKitC** registradas durante el desarrollo del controlador del brazo robótico **Strelet I (4-DOF)**, con el fin de mantener respaldo directo al realizar pruebas sobre el hardware físico.

---

## 1. Configuración Activa en Firmware MicroPython ([`brazo_esp32s3/main.py`](../brazo_esp32s3/main.py))

Asignación utilizada actualmente en [`brazo_esp32s3/main.py`](../brazo_esp32s3/main.py) y reflejada en el esquemático [`docs/esquematico_brazo_esp32s3.svg`](../docs/esquematico_brazo_esp32s3.svg):

```python
# Entradas / Salidas generales
analogInputPin   = [10]             # Divisor resistivo fuente 12V (factor 7.66)
i2cPin           = [8, 9]           # SDA = GPIO 8, SCL = GPIO 9 (ADS1115 @ 0x48)
digitalOutputPin = [2]              # Módulo relé / electroimán 12V

# Canales [M1 Base, M2 Hombro, M3 Codo, M4 Muñeca]
PWMLeftPin   = [7, 5, 16, 18]
PWMRightPin  = [6, 4, 15, 17]
QEncoderAPin = [14, 12, 47, 19]
QEncoderBPin = [13, 11, 48, 20]
```

| Canal | Articulación | Motor | `LPWM` | `RPWM` | `Encoder A` | `Encoder B` | Canal `IS` (`ADS1115`) |
| :-: | :--- | :--- | :-: | :-: | :-: | :-: | :-: |
| `M1` | Base (`Q1`) | JGY370 6 RPM 12V | `GPIO 7` | `GPIO 6` | `GPIO 14` | `GPIO 13` | `A0` |
| `M2` | Hombro (`Q2`) | 555 31ZY 7 RPM 12V | `GPIO 5` | `GPIO 4` | `GPIO 12` | `GPIO 11` | `A1` |
| `M3` | Codo (`Q3`) | JGY370 6 RPM 12V | `GPIO 16` | `GPIO 15` | `GPIO 47` | `GPIO 48` | `A2` |
| `M4` | Muñeca (`Q4`) | JGY370 6 RPM 12V | `GPIO 18` | `GPIO 17` | `GPIO 19` | `GPIO 20` | `A3` |

---

## 2. Configuración Alternativa de Tarjeta y Mapa Completo de Pines (`ESP32-S3`)

Respaldo completo de la asignación por fila física de la placa (con permutación `M1 ↔ M2` en los pines `GPIO 4..7` / `11..14` y restricción de pines *Strapping* y `PSRAM Octal`):

### 2.1 Bloque equivalente para `brazo_esp32s3/main.py` (si se usa el orden alternativo `M1/M2`)

```python
analogInputPin   = [10]
i2cPin           = [8, 9]
digitalOutputPin = [2]

# Orden alternativo [Canal 1 (GPIO 4/5, Enc 11/12), Canal 2 (GPIO 6/7, Enc 13/14), Canal 3, Canal 4]
PWMLeftPin   = [5, 7, 16, 18]
PWMRightPin  = [4, 6, 15, 17]
QEncoderAPin = [11, 13, 48, 20]
QEncoderBPin = [12, 14, 47, 19]
```

### 2.2 Tabla de restricciones y asignación por fila física de la `ESP32-S3`

#### Columna Izquierda

| Pin físico | Función / Restricciones de hardware | Asignación registrada |
| :--- | :--- | :--- |
| `3V3` | Salida regulada `3.3V` | Alimentación lógica `3.3V` |
| `3V3` | Salida regulada `3.3V` | Alimentación lógica `3.3V` |
| `RST` | Reset físico (Botón `EN`) | No conectar |
| `GPIO 4` | `ADC1_CH3` (limpio) | `PWM 1 R` |
| `GPIO 5` | `ADC1_CH4` (limpio) | `PWM 1 L` |
| `GPIO 6` | `ADC1_CH5` (limpio) | `PWM 2 R` |
| `GPIO 7` | `ADC1_CH6` (limpio) | `PWM 2 L` |
| `GPIO 15` | `ADC2_CH4` *(conflicto con Wi-Fi si se usa ADC)* | `PWM 3 R` |
| `GPIO 16` | `ADC2_CH5` *(conflicto con Wi-Fi si se usa ADC)* | `PWM 3 L` |
| `GPIO 17` | `ADC2_CH6` *(conflicto con Wi-Fi si se usa ADC)* | `PWM 4 R` |
| `GPIO 18` | `ADC2_CH7` *(conflicto con Wi-Fi si se usa ADC)* | `PWM 4 L` |
| `GPIO 8` | `ADC1_CH7` (preferente `I2C`) | `I2C SDA` (`ADS1115`) |
| `GPIO 3` | *Strapping*: JTAG al inicio | Libre / precaución |
| `GPIO 46` | *Strapping*: iniciar en `LOW` | Libre / precaución |
| `GPIO 9` | `ADC1_CH8` (preferente `I2C`) | `I2C SCL` (`ADS1115`) |
| `GPIO 10` | `ADC1_CH9` (preferente `SPI`) | `ADC 1` (Voltaje fuente `12V`) |
| `GPIO 11` | `ADC2_CH0` (preferente `SPI`) | `ENCODER L 1` |
| `GPIO 12` | `ADC2_CH1` (preferente `SPI`) | `ENCODER R 1` |
| `GPIO 13` | `ADC2_CH2` (preferente `SPI`) | `ENCODER L 2` |
| `GPIO 14` | `ADC2_CH3` *(conflicto con Wi-Fi si se usa ADC)* | `ENCODER R 2` |
| `5V0` | Alimentación USB (`VBUS`) | `5V` |
| `GND` | Tierra común inferior | `GND` |

#### Columna Derecha

| Pin físico | Función / Restricciones de hardware | Asignación registrada |
| :--- | :--- | :--- |
| `GND` | Tierra común de referencia | `GND` |
| `GPIO 43` | `UART0 TX` (Monitor serie) | `UART` |
| `GPIO 44` | `UART0 RX` (Monitor serie) | `UART` |
| `GPIO 1` | `ADC1_CH0` (limpio) | Reserva (`PWM 5 R` o `ADC`) |
| `GPIO 2` | `ADC1_CH1` (limpio) | Control Electroimán (o `PWM 5 L`) |
| `GPIO 42` | `MTMS` (digital limpio) | Reserva `JTAG` |
| `GPIO 41` | **PROHIBIDO** (`MTDI` *strapping*) | No usar |
| `GPIO 40` | `MTDO` (digital limpio) | Reserva `JTAG` |
| `GPIO 39` | `MTCK` (digital limpio) | Reserva (`ENCODER R 5`) |
| `GPIO 38` | **PROHIBIDO** (`PSRAM Octal`) | No usar |
| `GPIO 37` | **PROHIBIDO** (`PSRAM Octal`) | No usar |
| `GPIO 36` | **PROHIBIDO** (`PSRAM Octal`) | No usar |
| `GPIO 35` | **PROHIBIDO** (`PSRAM Octal`) | No usar |
| `GPIO 34` | **PROHIBIDO** (`PSRAM Octal`) | No usar |
| `GPIO 33` | **PROHIBIDO** (`PSRAM Octal`) | No usar |
| `GPIO 0` | *Strapping*: botón `BOOT` | No usar (requiere `HIGH`) |
| `GPIO 45` | *Strapping*: voltaje Flash | No usar |
| `GPIO 48` | Digital limpio | `ENCODER L 3` |
| `GPIO 47` | Digital limpio | `ENCODER R 3` |
| `GPIO 21` | Digital / Wakeup | Reserva (`ENCODER L 5`) |
| `GPIO 20` | `USB_D+` *(si se usa USB nativo)* | `ENCODER L 4` |
| `GPIO 19` | `USB_D-` *(si se usa USB nativo)* | `ENCODER R 4` |
| `GND` | Tierra común inferior | `GND` |
