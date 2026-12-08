# Guía de Implementación y Esquemático — Teach Pendant HMI (`ESP-WROOM-32`)

Documentación técnica del subsistema de interfaz hombre-máquina (**Teach Pendant**) desarrollado en **MicroPython** para la operación del **brazo robótico manipulador de 4 grados de libertad (4-DOF)**.

> **Alcance actual:** El mando opera de forma local y autónoma con visualización gráfica y cinemática directa/inversa en tiempo real, generando por consola la sintaxis exacta de comandos compatible con la consola de `Reto 3` mediante `CommandBridge` (sin enlace Wi-Fi activo en esta etapa).

---

## 1. Rol del Teach Pendant en la Arquitectura del Sistema

El sistema completo está dividido en dos nodos independientes:

* **Nodo de Control del Brazo (`ESP32-S3 DevKitC`, carpeta `../brazo_esp32s3/`):** ejecuta los lazos de control en cascada P–PI (`100 Hz` posición / `400 Hz` velocidad), lectura de encoders por hardware (`PCNT`), filtro de Kalman 1D, protección por corriente (`ADS1115`), electroimán y memoria no volátil (`NVS`).
* **Nodo Teach Pendant (`ESP-WROOM-32` 30 pines, carpeta `../mando_esp32/`):** consola portátil tipo industrial con pantalla TFT 2.8" (`320×240`), dos joysticks analógicos de 2 ejes con pulsador y teclado de membrana de 5 botones, diseñada para calibrar ceros y comandar el brazo en espacio articular o cartesiano.

---

## 2. Esquemático Eléctrico de Conexiones

![Esquemático eléctrico del Teach Pendant ESP-WROOM-32](./esquematico_teach_pendant.svg)

```mermaid
flowchart LR
    subgraph TFT["Pantalla TFT 2.8'' TPM408-2.8"]
        T1["VCC / RESET / LED"]
        T2["GND"]
        T3["CS / DC / SCK / SDI(MOSI)"]
    end

    subgraph ESP["ESP-WROOM-32 (30 Pines)"]
        E_PWR["3V3 / GND"]
        E_SPI["D5 / D2 / D18 / D23"]
        E_ADC["D32..D35 (ADC1)"]
        E_SW["D25 / D26 (PULL_UP)"]
        E_KEY["D17, D27, D16, D14, D13"]
    end

    subgraph JOYS["2x Joysticks HW-504 (a 3.3V)"]
        J1["Joy 1 Izq: VRx, VRy, SW"]
        J2["Joy 2 Der: VRx, VRy, SW"]
    end

    subgraph KEYS["Teclado ZRX-543 (5 Botones)"]
        K0["Pin 1 Comun -> GND"]
        K1["B1..B5 (Rojo..Verde)"]
    end

    T1 --> E_PWR
    T2 --> E_PWR
    T3 --> E_SPI
    J1 --> E_ADC
    J1 --> E_SW
    J2 --> E_ADC
    J2 --> E_SW
    K0 --> E_PWR
    K1 --> E_KEY
```

---

## 3. Tablas de Conexión Pin por Pin (`ESP-WROOM-32`, 30 pines)

### 3.1 Mapeo completo de la placa (vista con `USB-C` arriba)

| Pin | Izquierda | Señal / Módulo | | Pin | Derecha | Señal / Módulo |
| :-: | :--- | :--- | :-: | :-: | :--- | :--- |
| 1 | **`3V3`** | Nodo `3.3V` (Rojo): TFT `VCC/RESET/LED` + Joysticks `+5V` | | 1 | `VIN` | Libre (`5V` USB, **no usar** en módulos `3.3V`) |
| 2 | **`GND`** | Nodo `GND` (Marrón): TFT `GND` + Joysticks `GND` | | 2 | **`GND`** | Teclado Pin 1 — Común (`GND`, cable marrón) |
| 3 | `D15` | Libre | | 3 | **`D13`** | Teclado `B5` (Verde, abajo — `OK` / Velocidad) |
| 4 | **`D2`** | Pantalla TFT → **`DC`** | | 4 | `D12` | ⚠️ **NO USAR** (*strapping* `MTDI`, bloquea boot con `PULL_UP`) |
| 5 | `D4` | Libre | | 5 | **`D14`** | Teclado `B4` (Amarillo 3 — `Atrás`) |
| 6 | **`D16`** | Teclado `B3` (Amarillo 2, centro — `Imán E1/E0`) | | 6 | **`D27`** | Teclado `B2` (Amarillo 1 — `Home Operativo`) |
| 7 | **`D17`** | Teclado `B1` (Rojo, arriba — `STOP S`) | | 7 | **`D26`** | Joystick 2 (Derecho) → **`SW`** (`INPUT_PULLUP`) |
| 8 | **`D5`** | Pantalla TFT → **`CS`** | | 8 | **`D25`** | Joystick 1 (Izquierdo) → **`SW`** (`INPUT_PULLUP`) |
| 9 | **`D18`** | Pantalla TFT → **`SCK`** (`SPI2`) | | 9 | **`D33`** | Joystick 1 (Izquierdo) → **`VRy`** (`ADC1`, inv. `4095 - raw`) |
| 10 | `D19` | Libre (`MISO` de `SPI2` sin conectar) | | 10 | **`D32`** | Joystick 1 (Izquierdo) → **`VRx`** (`ADC1`, inv. `4095 - raw`) |
| 11 | `D21` | Libre (disponible `I2C SDA`) | | 11 | **`D35`** | Joystick 2 (Derecho) → **`VRy`** (`ADC1`, solo entrada) |
| 12 | `RX0` | ⚠️ Reservado USB-Serial (**no conectar**) | | 12 | **`D34`** | Joystick 2 (Derecho) → **`VRx`** (`ADC1`, solo entrada) |
| 13 | `TX0` | ⚠️ Reservado USB-Serial (**no conectar**) | | 13 | `VN` | Libre (`GPIO 39`, `ADC1` solo entrada) |
| 14 | `D22` | Libre (disponible `I2C SCL`) | | 14 | `VP` | Libre (`GPIO 36`, `ADC1` solo entrada) |
| 15 | **`D23`** | Pantalla TFT → **`SDI (MOSI)`** (`SPI2`) | | 15 | `EN` | Reset de placa (**no conectar**) |

### 3.2 Resumen por periférico y criterios eléctricos

1. **Pantalla TFT 2.8" (`TPM408-2.8`, `240×320`):**
   * `VCC`, `RESET` y `LED` puenteados a **`3.3V`** (retroiluminación fija y reinicio por comando `SWRESET 0x01`); `GND` a tierra.
   * Bus **`SPI(2)`** a `20 MHz`, **Mode 0** (`polarity=0, phase=0`), `SCK=D18`, `MOSI=D23`, `DC=D2`, `CS=D5`.
   * Calibración visual verificada: **`MADCTL = 0xA0`** (horizontal `320×240`), **`INVOFF (0x20)`**, orden **`RGB`** (`BGR = False`).
   * Los pines `SDO(MISO)`, táctil (`T_*`) y microSD (`SD_*`) quedan sin conectar.
2. **Joysticks analógicos (`2× HW-504`):**
   * Aunque la serigrafía indica `+5V`, **se alimentan a `3.3V`** para trabajar dentro del rango seguro del ADC de la ESP32 (`0–3.3 V`).
   * Los 4 ejes están asignados exclusivamente al bloque **`ADC1`** (`D32`, `D33`, `D34`, `D35`) porque `ADC2` entra en conflicto cuando se habilita el radio Wi-Fi.
   * Los pines `D34` y `D35` son de solo entrada sin resistencia *pull-up* interna; por eso los pulsadores `SW` se conectaron en `D25` y `D26`.
3. **Teclado de membrana (`ZRX-543`, 5 botones en línea):**
   * Pin 1 (cable marrón) conectado al segundo `GND` de la placa; los pines 2–6 van a entradas con **`Pin.PULL_UP`** (activos en nivel bajo `0`, antirrebote `35 ms`).

---

## 4. Integración en la Carcasa y Ergonomía

* La pantalla queda montada en orientación **horizontal (`320×240`)** al centro del mando.
* El **Joystick 1 (izquierdo)** quedó montado físicamente rotado `180°` dentro de la carcasa para facilitar la salida del mazo de cables; esto se compensa en [`mando_config.py`](../mando_esp32/mando_config.py) con `J1_INV_X = True` y `J1_INV_Y = True` (`4095 - lectura`).
* El **tecladito de 5 botones** se ubica en vertical de arriba hacia abajo siguiendo código de colores tipo semáforo (`B1` Rojo arriba → `B2, B3, B4` Amarillos → `B5` Verde abajo).

---

## 5. Procedimiento de Puesta en Funcionamiento

### Etapa A — Diagnóstico previo de hardware ([`test_mando.py`](../mando_esp32/test_mando.py))
1. Conectar la `ESP-WROOM-32` por USB al PC y abrir **Thonny** con intérprete *MicroPython (ESP32)*.
2. Ejecutar `mando_esp32/test_mando.py` (`F5`) para correr el diagnóstico integral:
   * Verifica por consola Serial los valores en reposo de `ADC1` (`~1800–2100` en centro) y que ningún botón inicie en `LOW`.
   * Pinta 5 franjas de color (`ROJO`, `VERDE`, `AZUL`, `AMARILLO`, `BLANCO`) para comprobar integridad de píxeles y orden RGB.
   * Muestra el tablero `11/11`: mover ambos joysticks a sus 4 extremos y presionar `SW1`, `SW2` y `B1..B5` hasta completar `11/11 TODO PROBADO OK!`.

### Etapa B — Carga permanente en memoria flash (arranque autónomo)
Para evitar que la pantalla quede blanca al desconectar y reconectar la alimentación (lo cual ocurre si solo se corre el código en RAM con `F5`):
1. En Thonny activar **View → Files**.
2. En el panel del PC navegar hasta `mando_esp32/`.
3. Subir (`Upload to /`) a la raíz `/` de la memoria flash de la `ESP-WROOM-32` los 4 archivos de producción:
   * `main.py` *(punto de entrada automático al energizar)*
   * `mando_main.py`
   * `mando_config.py`
   * `kinematic.py`
4. Desconectar y reconectar el USB: tras `150 ms` de estabilización en frío (`RESET` en `3.3V`), la pantalla inicia directo en el **Menú Principal**.

---

## 6. Manual de Operación del Teach Pendant (3 Interfaces)

### Controles globales (pulsación simple en cualquier pantalla)

| Control físico | Acción | Comando generado (`Reto 3`) |
| :--- | :--- | :--- |
| **`B1` Rojo (`D17`)** | **Parada de emergencia (`STOP`)** | `S` |
| **`B2` Amarillo 1 (`D27`)** | Ir a **Home Operativo** (`Q = [-90, 90, -90, 90]`) | `H 25.0` |
| **`B3` Amarillo 2 (`D16`)** | Activar / desactivar **Electroimán** | `E1` / `E0` |
| **`B4` Amarillo 3 (`D14`)** | **Atrás / Volver** al Menú Principal | — |
| **`B5` Verde (`D13`)** | **OK / Ejecutar** (Menú y Calibración) · **Velocidad `x1→x2→x5→x10`** (Angular y Cartesiano) | — |
| **`SW1` (`D25`)** | Ciclar velocidad **`x1 → x2 → x5 → x10`** *(y `OK` en Menú)* | — |
| **`SW2` (`D26`)** | **Cartesiano:** alterna **`PHI` ↔ `Q4`** · **Angular:** centra **`Q4 = 0°`** | `MA ...` |

### Descripción de las 3 interfaces

1. **Interfaz 1 — Calibración (`1. Calibracion`):**
   * Muestra en vivo los 4 ángulos `M1..M4`.
   * Permite seleccionar `Cero M1..M4` (`Z1..Z4`), `Cero Global` (`Z1..Z4`), `Home Cero 0°` (`HZ 25.0`) o `Home Operativo` (`H 25.0`) y ejecutar con `B5`.
   * Estando sobre `M1..M4`, mover `Joystick 1` o `Joystick 2` en horizontal ajusta manualmente esa articulación antes de fijar el cero.
2. **Interfaz 2 — Movimiento Angular (`2. Movimiento Angular`):**
   * Control directo e independiente de cada articulación con barras proporcionales y marca amarilla del `0°` mecánico dentro de sus límites (`Q1: ±175°`, `Q2: -3°..135°`, `Q3: ±160°`, `Q4: ±100°`).
   * Mapeo: **`J2 Y` → `Q1` (Base)** · **`J1 Y` → `Q2` (Hombro)** · **`J1 X` → `Q3` (Codo)** · **`J2 X` → `Q4` (Muñeca)**.
   * Emite `MA q1 q2 q3 q4 vel` y actualiza la posición cartesiana TCP `(X, Y, Z, Phi)` mediante cinemática directa.
3. **Interfaz 3 — Movimiento Cartesiano (`3. Movimiento Cartesiano`):**
   * **Panel izquierdo:** diagrama cinemático 2D en vivo del perfil radial `(r, z)` del brazo + radar cenital de orientación de base `Q1` + indicador `IK: EN RANGO` / `IK: FUERA LIM!`.
   * **Panel derecho:** coordenadas objetivo (`J1 Y → X`, `J1 X → Y`, `J2 Y → Z`, `J2 X → Phi` o `Q4`) y resumen `Q1..Q4`.
   * Antes de aceptar cada paso (`1–20 mm`), valida la solución de **cinemática inversa** y los límites de las 4 articulaciones; si el punto es alcanzable emite `MJ x y z vel phi`.
