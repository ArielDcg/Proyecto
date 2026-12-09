# Arquitectura del Código Fuente y Librerías — Brazo 4-DOF y Teach Pendant

Documentación técnica del software embebido en **MicroPython** para ambos microcontroladores del sistema (`brazo_esp32s3/` en `ESP32-S3` y `mando_esp32/` en `ESP-WROOM-32`), elaborada como soporte académico de arquitectura, módulos y librerías empleadas.

> **Estado actual de comunicación:** El enlace inalámbrico Wi-Fi no está habilitado en esta entrega; ambos nodos operan de forma desacoplada y el Teach Pendant genera por consola serial la sintaxis exacta de comandos de `brazo_esp32s3/menumanager.py` (`Reto 3`) a través de `CommandBridge`.

---

## 1. Arquitectura General por Capas

```mermaid
flowchart TB
    subgraph BRAZO["Nodo Brazo (ESP32-S3 DevKitC) — brazo_esp32s3/"]
        B_APP["main.py (Lazo 100 Hz + setup)"]
        B_CON["menumanager.py (Consola Serial select.poll + Anti-colision)"]
        B_CTL["controlmanager.py (Kalman 1D + Cascada 100/400 Hz + Stribeck)"]
        B_KIN["kinematic.py (DH + IK + DLS)"]
        B_HAL["systemconfig.py (PCNT 4x, PWM 20kHz, I2C/ADS1115, ADC, NVS)"]
        B_APP --> B_CON
        B_APP --> B_CTL
        B_CTL --> B_KIN
        B_CTL --> B_HAL
        B_CON --> B_CTL
    end

    subgraph MANDO["Nodo Teach Pendant (ESP-WROOM-32) — mando_esp32/"]
        M_BOOT["main.py -> mando_main.py (Lazo HMI 50 Hz)"]
        M_APP["MandoApp (Maquina de estados: Menu, Calibracion, Angular, Cartesiano)"]
        M_VIEW["MandoView + MandoTFT (Cache diferencial + Diagrama 2D + SPI2)"]
        M_IN["DualJoystickInput + ButtonInput (ADC1 + Pull-Up 35 ms)"]
        M_KIN["kinematic.py (FK/IK local para validacion en vivo)"]
        M_BR["CommandBridge (Emisor de comandos estilo Reto 3 por Serial)"]
        M_BOOT --> M_APP
        M_APP --> M_VIEW
        M_APP --> M_IN
        M_APP --> M_KIN
        M_APP --> M_BR
    end
```

---

## 2. Librerías Empleadas y Justificación Técnica

Todo el sistema se apoya en **módulos estándar integrados en el firmware de MicroPython**, evitando dependencias pesadas de terceros (`numpy`/`ulab` o drivers gráficos genéricos lentos):

| Librería | Nodo donde se usa | Función específica en el proyecto |
| :--- | :--- | :--- |
| **`machine.Pin`** | Ambos | Entradas digitales con `Pin.PULL_UP` (teclado, `SW`), salidas (`CS`, `DC`, electroimán) y pines de potencia. |
| **`machine.PWM`** | `ESP32-S3` | Generación de señal PWM a **`20 kHz`** (`duty_u16`) hacia los puentes H de los 4 motores DC. |
| **`machine.ADC`** | Ambos | Lectura analógica `12 bits` (`ATTN_11DB`, `0–3.3 V`) para voltaje de fuente (`ESP32-S3`) y los 4 ejes `ADC1` de los joysticks (`ESP-WROOM-32`). |
| **`machine.SPI`** | `ESP-WROOM-32` | Bus `SPI(2)` por hardware a **`20 MHz`** (Mode 0) para refrescar la pantalla TFT `320×240` sin saturar la CPU. |
| **`machine.I2C`** | `ESP32-S3` | Comunicación I2C (`400 kHz`) con el conversor externo **`ADS1115`** (`0x48`) para medir corriente de motores. |
| **`machine.Encoder` (`PCNT`)** | `ESP32-S3` | Contadores de pulsos por hardware en cuadratura `4x` (`filter_ns=1000`) para leer los 4 encoders sin perder pasos. |
| **`esp32.NVS`** | `ESP32-S3` | Almacenamiento no volátil en memoria flash de la posición de encoders (`E_0..E_3`) y ganancias sintonizadas (`G0_P..`). |
| **`framebuf`** | `ESP-WROOM-32` | Renderizado rápido en RAM de texto (`8×8`) en formato `RGB565` antes de transferirlo por SPI a la pantalla. |
| **`uselect` / `select`** | Ambos | Multiplexación no bloqueante (`select.poll()`) sobre `sys.stdin` para leer comandos seriales sin frenar el lazo de control. |
| **`utime`** | Ambos | Temporización determinista en microsegundos (`ticks_us`) para el control en cascada y milisegundos (`ticks_ms`) para antirrebote. |
| **`ustruct`** | Ambos | Empaquetado binario (`">HH"` para ventanas `CASET`/`RASET` de la pantalla y `'f'` para floats en `NVS`). |
| **`math`** | Ambos | Trigonometría (`sin`, `cos`, `atan2`, `sqrt`, `exp`) para cinemática `DH`/IK, Jacobiano y fricción de Stribeck. |
| **`ads1x15` *(opcional)*** | `ESP32-S3` | Driver I2C para el ADC externo de 16 bits `ADS1115` (importado de forma protegida con `try/except ImportError`). |

### 2.1 Comparativa de Librerías: C++ / Arduino (`CodigoOriginalArduino/`) vs. MicroPython

| Subsistema / Tarea | C++ / Arduino (Referencia) | MicroPython (Implementación actual) | Ventaja / Equivalencia técnica |
| :--- | :--- | :--- | :--- |
| **Encoders cuadratura** | `ESP32Encoder.h` (`attachFullQuad`) | `machine.Encoder` (`PCNT 4x`) | Conteo hardware directo (`filter_ns=1000`, hasta `44,000 PPR`) sin interrumpir CPU |
| **Actuación PWM** | `ledcSetup` / `ServoEasing.hpp` | `machine.PWM` (`20 kHz`, `duty_u16`) | 8 canales inaudibles nativos sin dependencias externas |
| **Álgebra y cinemática** | `ArduinoEigenDense.h` (`Eigen`) | `math` + Python puro (`kinematic.py`) | `DH`, `IK`, Gauss-Jordan y `DLS` sin compilar `ulab` ni sobrecargar flash |
| **Pantalla TFT SPI** | `Adafruit_GFX` + `Adafruit_ST7789` + `SPI.h` | `machine.SPI(2)` + `framebuf` | Driver ligero `MandoTFT` con caché diferencial (`40–228` escrituras/paso) |
| **Teclado, ADC e I2C** | `Keypad.h` + `Wire.h` + `analogRead` | `machine.Pin(PULL_UP)` + `ADC` + `I2C` | API unificada en `machine` para `ZRX-543`, `ADC1 3.3V` y `ADS1115` |
| **Persistencia flash** | `Preferences.h` | `esp32.NVS` + `ustruct` | Guardado binario de ceros de encoders y ganancias `P–PI` cada `5 s` |
| **Tiempo real y Serial** | `micros()` + `Serial.available()` | `utime.ticks_us()` + `uselect.poll()` | Temporización segura ante desborde y consola asíncrona sin frenar `400 Hz` |

---

## 3. Código del Controlador del Brazo (`brazo_esp32s3/`)

### 3.1 Cinemática Directa, Inversa y DLS ([`kinematic.py`](../brazo_esp32s3/kinematic.py))
Implementa álgebra matricial en Python puro (`mat_mul`, `mat_inv` por Gauss-Jordan y `dls_solve` por mínimos cuadrados amortiguados) usando la convención **Denavit–Hartenberg estándar** (`getDH(theta, alpha, d, a)`):

| Eje `i` | Articulación | $\theta_i$ | $\alpha_i$ | $d_i$ (`mm`) | $a_i$ (`mm`) |
| :-: | :--- | :-: | :-: | :-: | :-: |
| `1` | Base (`Q1`) | $q_1$ | $+90^\circ$ | $l_1 = 132.0$ | $w_1 = 4.75$ |
| `2` | Hombro (`Q2`) | $q_2$ | $0^\circ$ | $w_2 = -27.0$ | $l_2 = 304.3$ |
| `3` | Codo (`Q3`) | $q_3$ | $0^\circ$ | $w_3 = -30.0$ | $l_3 = 218.0$ |
| `4` | Muñeca + Electroimán (`Q4`) | $q_4$ | $0^\circ$ | $w_4 = -3.0$ | $l_4 = 103.0 + 60.0 = 163.0$ |

```python
# Cinemática inversa 4-DOF manteniendo inclinación Phi = t2 + t3 + t4 respecto al suelo
def pos2Angle_relative(self, x, y, z, phi_val, elbowUp=True):
    W = self.w2 + self.w3 + self.w4
    r_xy_sq = (x * x) + (y * y)
    if r_xy_sq < (W * W):
        return False, 0.0, 0.0, 0.0, 0.0

    # Ángulo de base Q1 compensando el desplazamiento lateral W
    raiz_w = math.sqrt(r_xy_sq - (W * W))
    t1 = math.atan2(y, x) + math.atan2(W, raiz_w)

    # Desacople de la muñeca al centro de la articulación (Rj, zj)
    zRel = z - self.l1
    R = (x * math.cos(t1)) + (y * math.sin(t1)) - self.w1
    phi_rad = math.radians(phi_val)
    Rj = R - self.l4 * math.cos(phi_rad)
    zj = zRel - self.l4 * math.sin(phi_rad)

    # Ley de cosenos para hombro (Q2) y codo (Q3) con verificación de alcance |D| <= 1
    D = ((Rj**2) + (zj**2) - (self.l2**2) - (self.l3**2)) / (2.0 * self.l2 * self.l3)
    if abs(D) > 1.0:
        return False, 0.0, 0.0, 0.0, 0.0
    ...
```

### 3.2 Filtro de Kalman 1D y Control en Cascada ([`controlmanager.py`](../brazo_esp32s3/controlmanager.py))
1. **Estimación de estado sin ruido (`updateVelocityKalman`):** filtro escalar de 2 estados (`posición`, `velocidad`) desarrollado con variables escalares para evitar asignaciones de memoria y pausas del *Garbage Collector*.
2. **Arquitectura en cascada multi-frecuencia (`CascadeControl`):**
   * **Lazo externo (`100 Hz`, cada `10 ms`):** interpola trayectorias quínticas (`evaluateProfile` perfil `'i'`) en espacio articular (`MA`), lineal (`ML`/`MLJ`), circular (`MC`/`MCJ`) o punto a punto (`MJ`), generando la referencia de velocidad `q_dot_ref` y aplicando paredes virtuales (`applyVirtualWalls`).
   * **Lazo interno (`400 Hz`, cada `2.5 ms`):** ejecuta el controlador PI trapezoidal de velocidad + *feedforward* + compensación gravitacional (`computeGravityPWM`) + compensación de fricción estática/Coulomb tipo **Stribeck** (`VelocityLoop`), traduciendo la salida a PWM (`0..100 %`) y sentido (`'A'`/`'H'`).

```python
# Lazo externo (100 Hz) e interno (400 Hz) no bloqueantes en microsegundos
diff_pos = utime.ticks_diff(t_now, self.last_time_pos)
if diff_pos >= self._dt_pos_us:  # 10 000 us -> 100 Hz
    dt_real = diff_pos / 1000000.0
    if self.traj_space in ('C', 'D'):
        status = status and self.PositionLoop(dt_real)
    elif self.traj_space in ('Q', 'L', 'O'):
        status = status and self.AngleLoop(dt_real)
    self.applyVirtualWalls(dt_real)
    self.last_time_pos = t_now

diff_vel = utime.ticks_diff(t_now, self.last_time_vel)
if diff_vel >= self._dt_vel_us:  # 2 500 us -> 400 Hz
    status = status and self.VelocityLoop(diff_vel / 1000000.0)
    self.last_time_vel = t_now
```

### 3.3 Abstracción de Hardware y Consola ([`systemconfig.py`](../brazo_esp32s3/systemconfig.py), [`menumanager.py`](../brazo_esp32s3/menumanager.py))
* `SystemConfig` encapsula el periférico `PCNT` (`Encoder`), los canales PWM de `20 kHz`, lectura de corriente con `ADS1115`, voltaje de fuente y respaldo automático cada `5 s` en `NVS`.
* `MenuManager` usa `select.poll()` sobre `sys.stdin` para interpretar comandos sin bloquear el lazo de `100 Hz` y supervisa sobrecorrientes cada `50 ms` (`revisarColisiones`).

#### Protocolo de comandos compartido (`MenuManager` ↔ `CommandBridge`)

| Comando | Parámetros | Acción en el brazo |
| :--- | :--- | :--- |
| **`S`** | — | Parada de emergencia inmediata de los 4 ejes |
| **`Z1`..`Z4`** | — | Fija el cero mecánico actual de la articulación `1..4` en `NVS` |
| **`H`** / **`HZ`** | `vel` (`°/s`) | Mueve a **Home Operativo** (`[-90, 90, -90, 90]`) o **Home Cero** (`[0, 0, 0, 0]`) |
| **`MA`** | `q1 q2 q3 q4 vel` | Movimiento articular con trayectoria quíntica (`°` y `°/s`) |
| **`MJ`** | `x y z vel phi` | Movimiento punto a punto por cinemática inversa (`mm`, `mm/s`, `°`) |
| **`ML`** | `x y z vel phi` | Trayectoria rectilínea interpolada en espacio cartesiano |
| **`E1`** / **`E0`** | — | Activa o desactiva el electroimán (`GPIO 2`) |
| **`HELP`** | — | Muestra la lista completa de comandos y diagnóstico en Serial |

> **Nota sobre módulos de extensión en `brazo_esp32s3/`:** los archivos `wifimanager.py`, `menucontroller.py`, `menuview.py` y `st7789.py` se mantienen como base modular para futuras ampliaciones (servidor HTTP `/datos` y `/cmd` o pantalla local), sin afectar la operación por consola Serial ni el mando portátil.

---

## 4. Código del Teach Pendant (`mando_esp32/`)

### 4.1 Arranque y Configuración Desacoplada ([`main.py`](../mando_esp32/main.py), [`mando_config.py`](../mando_esp32/mando_config.py))
* `mando_config.py` centraliza todos los pines verificados (`SPI2`, `ADC1`, teclado `ZRX-543`), la calibración visual (`MADCTL = 0xA0`, `INVOFF`, `RGB`) y la inversión física de ejes (`J1_INV_X = True`, `J1_INV_Y = True`).
* `main.py` invoca `mando_main.main()` automáticamente desde la flash al energizar la `ESP-WROOM-32`.

### 4.2 Driver TFT Optimizado y Renderizado Diferencial ([`mando_main.py`](../mando_esp32/mando_main.py))
* **`MandoTFT`:** realiza una pausa de `150 ms` en el encendido en frío antes de `SWRESET` (porque `RESET` está fijo a `3.3V`), envía rectángulos en bloques de filas, agrupa píxeles consecutivos por tramos horizontales/verticales en `line()` y usa rectángulos en cruz para `fill_circle()` de los nodos del brazo (reduciendo las escrituras SPI de la vista cartesiana a `~228` por paso).
* **`MandoView`:** mantiene firmas en caché (`_cart_arm_sig`, `_cart_vals_sig`, `_ang_q_sig`, etc.) para repintar únicamente lo que cambia en cada ciclo, evitando parpadeo y priorizando cabecera/toasts antes que el diagrama.

```python
# Filtrado de entradas: pulsación simple con antirrebote (35 ms) y doble umbral de joystick
class DualJoystickInput:
    DEAD_LOW, DEAD_HIGH = 1450, 2650   # Zona muerta central amplia para evitar deriva
    FAST_LOW, FAST_HIGH = 450, 3650    # Segundo nivel de velocidad al llevar al extremo

    def read(self):
        rx1, ry1 = read_adc_avg(self.j1_x_adc), read_adc_avg(self.j1_y_adc)
        rx2, ry2 = read_adc_avg(self.j2_x_adc), read_adc_avg(self.j2_y_adc)
        # Compensación por montaje físico a 180° del Joystick 1
        self.j1_x = (4095 - rx1) if J1_INV_X else rx1
        self.j1_y = (4095 - ry1) if J1_INV_Y else ry1
        self.j2_x = (4095 - rx2) if J2_INV_X else rx2
        self.j2_y = (4095 - ry2) if J2_INV_Y else ry2
```

* **`MandoApp` y `CommandBridge`:** orquesta la máquina de estados (`MAIN_MENU`, `CALIBRATE`, `ANGULAR`, `CARTESIAN`), maneja las escalas de velocidad **`x1, x2, x5, x10`**, alterna con `SW2` el modo de muñeca **`PHI ↔ Q4`**, valida **cinemática inversa + límites articulares** antes de aceptar un paso cartesiano y emite comandos con formato `Reto 3` por un transporte desacoplado:

```python
# Validación IK previa en Interfaz 3 (Cartesiano) antes de actualizar pantalla o emitir MJ
if self.phi_mode:
    cand_phi = max(-90.0, min(90.0, self.phi_deg + dw * step_deg))
    ok, t1, t2, t3, t4 = self.kin.pos2Angle_relative(
        cand_xyz[0], cand_xyz[1], cand_xyz[2], cand_phi, elbowUp=True
    )
    cand_q = [t1, t2, t3, t4]
else:
    cand_q4 = self._clamp_joint(3, self.q_deg[3] + dw * step_deg)
    ok, t1, t2, t3 = self.kin.pos2Angle_abs(
        cand_xyz[0], cand_xyz[1], cand_xyz[2], cand_q4, elbowUp=True
    )
    cand_q = [t1, t2, t3, cand_q4]
    cand_phi = t2 + t3 + cand_q4

if not ok or not self._angles_within_limits(cand_q):
    self.ik_ok = False
    return
```

---

## 5. Resumen Ejecutivo Listo para Diapositivas

* **Lámina 1 — Arquitectura Dual ESP32:** `ESP32-S3` ejecuta el control crítico (`100 Hz / 400 Hz`, `PCNT`, `Kalman`, `NVS`); `ESP-WROOM-32` ejecuta el Teach Pendant HMI (`320×240`, `2× Joysticks`, `5 botones`) desacoplado vía `CommandBridge`.
* **Lámina 2 — Librerías MicroPython:** uso exclusivo de módulos nativos (`machine`, `esp32.NVS`, `framebuf`, `uselect`, `utime`, `math`) + álgebra matricial y Kalman escalar escritos en Python puro sin `ulab` para garantizar estabilidad en RAM.
* **Lámina 3 — Cinemática y Control del Brazo:** cinemática DH + inversa analítica (`pos2Angle_relative`/`abs`) + `DLS` + control en cascada con compensación de gravedad y fricción de Stribeck + paredes virtuales y paro por corriente.
* **Lámina 4 — Lógica del Teach Pendant:** máquina de 4 estados (`Menú`, `Calibración`, `Angular`, `Cartesiano` con diagrama 2D + radar `Q1`), validación previa de IK, velocidades `x1/x2/x5/x10` y renderizado diferencial SPI sin parpadeo.
