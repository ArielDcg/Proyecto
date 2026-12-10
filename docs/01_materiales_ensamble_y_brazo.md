# Materiales, Ensamble Mecánico y Guía del Brazo (`ESP32-S3`)

Guía consolidada de construcción, lista de materiales (BOM), ensamble mecánico y puesta en marcha eléctrica/software del manipulador robótico **Strelet I (4-DOF)** controlado en **MicroPython**.

| Modelo CAD de referencia | Prototipo físico ensamblado |
| :---: | :---: |
| ![Modelo CAD Brazo Strelet I](./img/brazo_cad.jpg) | ![Prototipo físico Brazo Strelet I](./img/brazo_real.jpg) |

---

## 1. Lista de Materiales Consolidada (BOM en COP)

> **Notas de presupuesto:** Los costos están expresados en pesos colombianos (COP) de referencia. Si se utiliza una fuente de laboratorio (`12 V ≥ 4 A`), se prescinde de la fuente dedicada (`$30.000`). El electroimán de `12 V` (`$25.000`) depende de la herramienta final seleccionada. *(Los elementos de sujeción/tornillería se omiten en este listado).*

| Subsistema | Productos | Envíos ref. | Total estimado |
| :--- | :---: | :---: | :---: |
| **Brazo Robótico** (estructura, actuadores y control) | `$539.113` | `$42.000` | **`$581.113`** *(+ sensado/relé según lab.)* |
| **Teach Pendant** (interfaz portátil HMI) | `$151.268` | `$7.000` | **`$158.268`** |
| **Total Referencial del Proyecto** | **`$690.381`** | **`$49.000`** | **`$739.381`** |

### 1.1 Subsistema Brazo Robótico

| Componente | Cant. | Unitario | Envío | Subtotal | Especificaciones técnicas |
| :--- | :---: | :---: | :---: | :---: | :--- |
| Motor `JGY370` con encoder (`6 RPM`, `12 V`) | `3` | `$56.000` | `—` | `$168.000` | Ejes `M1` (base), `M3` (codo) y `M4` (muñeca). |
| Motor `555 31ZY` con encoder (`7 RPM`, `12 V`) | `1` | `$70.697` | `$42.000` | `$112.697` | Eje `M2` (hombro); torque superior a `50 kg·cm`. |
| Plato giratorio *Lazy Susan* `7,2 cm` | `1` | `$24.000` | `—` | `$24.000` | Rodamiento plano de giro para la base (`Q1`). |
| Filamento `PLA` `1 kg` | `1` | `$75.000` | `—` | `$75.000` | Manufactura aditiva de las 6 piezas estructurales. |
| Brida *D-Shaft* `6 mm` | `4` | `$4.205` | `—` | `$16.820` | Acoples de ejes en motores `JGY370`. |
| Brida *D-Shaft* `8 mm` | `1` | `$4.596` | `—` | `$4.596` | Acople de mayor diámetro para motor `555 31ZY`. |
| Driver Puente H PWM `1.5 A` (con salida `IS`) | `3` | `$15.000` | `—` | `$45.000` | Control bidireccional a `20 kHz` para motores `JGY370`. |
| Driver Puente H PWM `3 A` (con salida `IS`) | `1` | `$30.000` | `—` | `$30.000` | Etapa de potencia obligatoria (`> 1.5 A`) para `555 31ZY`. |
| Microcontrolador `ESP32-S3 DevKitC` | `1` | `$40.000` | `—` | `$40.000` | Nodo de control (`PCNT 4x`, `PWM 20 kHz`, `I2C`, `NVS`). |
| Fuente `12 V 5 A` *(o fuente de lab. `≥ 4 A`)* | `1` | `$30.000` | `—` | `$30.000` | Absorbe picos de arranque simultáneo de motores. |
| Electroimán `12 V` + módulo relé | `1` | `$25.000` | `—` | `$25.000` | Efector final (TCP) conmutado por `GPIO 2`. |
| Cable `AWG 22` (`1 m`) | `10` | `$1.000` | `—` | `$10.000` | Alimentación de potencia (`≥ 1.5 A`); separar de señales. |
| Módulo ADC `ADS1115` (`I2C 0x48`) + divisor resistivo | `1` | *Ref. lab.* | `—` | *Ref. lab.* | Lectura de corriente (`IS` en `A0..A3`) y voltaje `12 V` (`GPIO 10`). |

### 1.2 Subsistema Teach Pendant (`ESP-WROOM-32`)

| Componente | Cant. | Unitario | Envío | Subtotal | Especificaciones técnicas |
| :--- | :---: | :---: | :---: | :---: | :--- |
| Microcontrolador `ESP-WROOM-32` (`30 pines`, USB-C) | `1` | `$25.000` | `—` | `$25.000` | Controlador HMI local y emisor de comandos (`CommandBridge`). |
| Pantalla TFT `2.8"` SPI `240×320` (`TPM408-2.8`) | `1` | `$31.268` | `—` | `$31.268` | Operada en `SPI(2)` a `20 MHz`, orientación horizontal (`320×240`). |
| Joystick analógico `HW-504` | `2` | `$7.000` | `—` | `$14.000` | Alimentados a `3.3 V` sobre canales `ADC1` (`D32–D35`) + `SW`. |
| Teclado de membrana `5 botones` (`ZRX-543`) | `1` | `$6.000` | `$7.000` | `$13.000` | Arreglo común a `GND` (`Pin.PULL_UP`): `B1` (`STOP`) a `B5` (`OK/Vel`). |
| Filamento `PLA` `1 kg` | `1` | `$75.000` | `—` | `$75.000` | Carcasa ergonómica del controlador portátil. |

<details>
<summary>Enlaces de referencia de compra (proveedores consultados)</summary>

* Plato Giratorio *Lazy Susan* `7,2 cm` (MercadoLibre): https://www.mercadolibre.com.co/rodamiento-placa-giratoria-lazy-susan-3-pulgadas-72cm-plato/up/MCOU2401543655
* Referencia AliExpress #1: https://es.aliexpress.com/item/1005007835741639.html
* Referencia AliExpress #2: https://es.aliexpress.com/item/1005002405341045.html
* Referencia AliExpress #3: https://es.aliexpress.com/item/1005010624499243.html
* Referencia AliExpress #4: https://es.aliexpress.com/item/1005005772748733.html
* Referencia AliExpress #5: https://es.aliexpress.com/item/4001245277339.html
* Referencia AliExpress #6: https://es.aliexpress.com/item/1005009761383945.html

</details>

---

## 2. Manual de Ensamble Mecánico — Brazo Robótico Strelet I

### Piezas principales del ensamble
* **Actuadores y transmisión:** `3×` Motor `JGY370`, `1×` Motor `555 31ZY`, `1×` Plato giratorio *Lazy Susan* `7,2 cm`, `4×` Brida *D-Shaft* `6 mm`, `1×` Brida *D-Shaft* `8 mm`.
* **Piezas impresas en 3D (archivos en [`cad/`](../cad/)):**
  * Estructura: [`01_base.stl`](../cad/01_base.stl), [`02_soporte_hombro.stl`](../cad/02_soporte_hombro.stl), [`03_articulacion_hombro.stl`](../cad/03_articulacion_hombro.stl), [`04_extensor_hombro.stl`](../cad/04_extensor_hombro.stl), [`05_articulacion_codo.stl`](../cad/05_articulacion_codo.stl) y [`06_articulacion_muneca.stl`](../cad/06_articulacion_muneca.stl).
  * Herramientas TCP: [`07_tool_calibracion.stl`](../cad/07_tool_calibracion.stl) y [`08_tool_electroiman.stl`](../cad/08_tool_electroiman.stl).

### Paso 1 — Ensamble de Base
1. **Fijación del motor de base:** Atornille un motor `JGY370` en la pieza **Soporte Base** siguiendo exactamente la orientación de la figura.

![Figura 1. Ubicación del motor JGY370 en el Soporte Base](./img/ensamble_01.png)

### Paso 2 — Ensamble Soporte Hombro
1. **Instalación y orientación de la brida de `6 mm`:** Una la pieza **Soporte Hombro** con la brida *D-Shaft* de `6 mm`. Oriente la brida de modo que el orificio lateral para el prisionero quede dirigido hacia el frente para su ajuste posterior, verificando que ningún tornillo sobresalga.

| Fijación inicial en Soporte Hombro | Orientación hacia el ducto frontal |
| :---: | :---: |
| ![Figura 2. Fijación inicial de la brida](./img/ensamble_02.png) | ![Figura 3. Orientación correcta de la brida inferior](./img/ensamble_03.png) |

2. **Montaje del motor `555 31ZY`:** Instale el motor principal dentro del **Soporte Hombro** utilizando los orificios laterales dispuestos en el soporte.
3. **Fijación del plato giratorio (*Lazy Susan*):** Coloque el plato alineado con la base del Soporte Hombro; las tuercas deben quedar orientadas hacia arriba y las cabezas de los tornillos hacia el interior para evitar colisiones al girar.

| Montaje del motor 555 31ZY | Posicionamiento del plato giratorio |
| :---: | :---: |
| ![Figura 4. Instalación del motor 555 31ZY](./img/ensamble_04.png) | ![Figura 5. Posicionamiento del plato giratorio](./img/ensamble_05.png) |

4. **Acoplamiento sobre la base y alineación de prisioneros:** Gire gradualmente la plataforma para fijar el plato sobre la base. En **todas las bridas** del ensamble, alinee el prisionero directamente sobre la cara plana del eje del motor. Ajuste la brida base a través del ducto frontal (si el eje no está alineado, energice brevemente el motor para girarlo; no intente girarlo a mano).

| Acceso a fijación sobre la base | Alineación con cara plana del eje | Ducto frontal de ajuste |
| :---: | :---: | :---: |
| ![Figura 6. Giro para acceso a orificios](./img/ensamble_06.png) | ![Figura 7. Alineación del prisionero](./img/ensamble_07.png) | ![Figura 8. Ducto frontal de acceso](./img/ensamble_08.png) |

### Paso 3 — Ensamble Articulación Hombro
1. **Subensamble del brazo y extensor:** Una su brida correspondiente, el motor `JGY370`, la pieza **Articulación Hombro** y el **Extensor Hombro** (para dar la longitud nominal del eslabón).

| Vista isométrica del conjunto hombro | Vista frontal del conjunto hombro |
| :---: | :---: |
| ![Figura 9. Vista isométrica conjunto hombro](./img/ensamble_09.png) | ![Figura 10. Vista frontal conjunto hombro](./img/ensamble_10.png) |

2. **Acople al motor del Soporte Hombro:** Coloque la brida en la posición más cómoda del brazo y acóplela al eje del `555 31ZY` manteniendo libre el acceso para apretar el prisionero.

| Detalle de brida en el hombro | Acceso al prisionero sobre Soporte Hombro |
| :---: | :---: |
| ![Figura 11. Detalle de montaje en el hombro](./img/ensamble_11.png) | ![Figura 12. Posición de acople y acceso](./img/ensamble_12.png) |

### Paso 4 — Ensamble Articulación Codo y Muñeca
1. **Subensamble Codo:** Fije el motor `JGY370` en la parte posterior de la **Articulación Codo** y asegure su brida en el extremo opuesto.

| Vista isométrica de Articulación Codo | Vista frontal | Fijación posterior del motor |
| :---: | :---: | :---: |
| ![Figura 13. Vista isométrica Codo](./img/ensamble_13.png) | ![Figura 14. Vista frontal Codo](./img/ensamble_14.png) | ![Figura 15. Fijación posterior del motor](./img/ensamble_15.png) |

2. **Instalación final de la Muñeca:** Acople la pieza **Articulación Muñeca** al extremo de la **Articulación Codo** y monte la herramienta final (electroimán `12 V`) en la punta.

![Figura 16. Ensamble final de la Articulación Muñeca](./img/ensamble_16.png)

### 2.1 Dimensiones entre Ejes y Tabla Denavit–Hartenberg (DH)

Parámetros geométricos implementados en [`brazo_esp32s3/main.py`](../brazo_esp32s3/main.py) y [`brazo_esp32s3/kinematic.py`](../brazo_esp32s3/kinematic.py) (`getDH(theta, alpha, d, a)`):

| Eje `i` | Articulación | $\theta_i$ (variable) | $\alpha_i$ (giro en `X`) | $d_i$ (desplazamiento en `Z`) | $a_i$ (longitud en `X`) | Límites articulares |
| :-: | :--- | :-: | :-: | :-: | :-: | :-: |
| `1` | **Base (`Q1`)** | $q_1$ | $+90^\circ$ ($\pi/2$) | $l_1 = 132.0\text{ mm}$ (`116 + 16`) | $w_1 = 4.75\text{ mm}$ | `-175° .. +175°` |
| `2` | **Hombro (`Q2`)** | $q_2$ | $0^\circ$ | $w_2 = -27.0\text{ mm}$ | $l_2 = 304.3\text{ mm}$ | `-3° .. +135°` |
| `3` | **Codo (`Q3`)** | $q_3$ | $0^\circ$ | $w_3 = -30.0\text{ mm}$ | $l_3 = 218.0\text{ mm}$ | `-160° .. +160°` |
| `4` | **Muñeca + TCP (`Q4`)** | $q_4$ | $0^\circ$ | $w_4 = -3.0\text{ mm}$ | $l_4 = 163.0\text{ mm}$* | `-100° .. +100°` |

*\*Valor con electroimán activo (`typeDimensionsConfig = 3`: muñeca `103.0 mm` + herramienta `60.0 mm`). Configuraciones alternativas en `main.py`: sin herramienta `103.0 mm` (`0`), punta de calibración `+24.0 mm` (`1`), gripper `+120.0 mm` (`2`). Desplazamiento lateral total: `W = w2 + w3 + w4 = -60.0 mm`.*

---

## 3. Esquemático Eléctrico y Puesta en Marcha (`ESP32-S3`)

![Esquemático eléctrico del controlador ESP32-S3 del brazo](./esquematico_brazo_esp32s3.svg)

### 3.1 Mapeo de pines en [`brazo_esp32s3/main.py`](../brazo_esp32s3/main.py)

| Canal / Función | Articulación | `LPWM` | `RPWM` | `Encoder A` | `Encoder B` | Notas |
| :--- | :--- | :-: | :-: | :-: | :-: | :--- |
| **`M1` (Motor Base)** | `Q1` | `GPIO 7` | `GPIO 6` | `GPIO 14` | `GPIO 13` | `IS1 → A0` (`ADS1115`) |
| **`M2` (Motor Hombro)** | `Q2` | `GPIO 5` | `GPIO 4` | `GPIO 12` | `GPIO 11` | `IS2 → A1` (`ADS1115`) |
| **`M3` (Motor Codo)** | `Q3` | `GPIO 16` | `GPIO 15` | `GPIO 47` | `GPIO 48` | `IS3 → A2` (`ADS1115`) |
| **`M4` (Motor Muñeca)** | `Q4` | `GPIO 18` | `GPIO 17` | `GPIO 19` | `GPIO 20` | `IS4 → A3` (`ADS1115`) |
| **Bus `I2C` (`ADS1115`)** | Sensado corriente | `SDA: GPIO 8` | `SCL: GPIO 9` | — | — | Dirección `0x48` (`400 kHz`), `VDD = 3.3 V` |
| **Voltaje Fuente (`ADC1`)** | Supervisión `12 V` | `GPIO 10` | — | — | — | Divisor resistivo (`factor = 7.66`, **sin `3V3`**) |
| **Electroimán (`TCP`)** | Efector final | `GPIO 2` | — | — | — | Salida digital hacia módulo relé `12 V` |

> **Precauciones eléctricas esenciales:**
> * La `ESP32-S3` se alimenta por **`USB-C (5 V)`** compartiendo **`GND` común** con la fuente de potencia de `12 V`.
> * Respetar los pines reservados para **`PSRAM Octal` (`GPIO 33–38`)** y *strapping* (`GPIO 0, 3, 45, 46`, `GPIO 41`).
> * *(Respaldo alternativo de pines disponible en [`CodigoOriginalArduino/referencia_pines_esp32s3.md`](../CodigoOriginalArduino/referencia_pines_esp32s3.md)).*

### 3.2 Carga en Thonny y verificación inicial
1. Conectar la `ESP32-S3 DevKitC` por USB e instalar el firmware de **MicroPython para ESP32-S3**.
2. Desde **Thonny (`View → Files`)**, subir a la raíz `/` de la placa los módulos del controlador en `brazo_esp32s3/`:
   * Núcleo obligatorio: `main.py`, `systemconfig.py`, `kinematic.py`, `controlmanager.py`, `menumanager.py`.
   * Opcional para sensado I2C: driver `ads1x15.py` (si está conectado el `ADS1115`).
3. Al reiniciar la tarjeta (`EN/Reset`), la consola Serial a `115200 bauds` mostrará `SISTEMA INICIADO: Kalman | NVS | Anti-Colisión`.
4. Verificar comandos básicos antes de operar trayectorias largas: `HELP` (lista de comandos), `Z1..Z4` (fijar cero tras calibrar), `H 25.0` (Home operativo), `E1`/`E0` (electroimán) y `S` (parada inmediata).
