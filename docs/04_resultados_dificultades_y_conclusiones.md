# Resultados, Dificultades Encontradas y Conclusiones

Documento de cierre técnico y evaluación académica del proyecto **Brazo Robótico Manipulador 4-DOF y Teach Pendant HMI** en **MicroPython**, preparado para la entrega final de la asignatura de Microcontroladores.

---

## 1. Resultados Obtenidos

### 1.1 Controlador del Brazo (`ESP32-S3`)
* **Control en cascada multi-frecuencia:** ejecución determinista del lazo de posición/trayectoria a **`100 Hz`** (`10 ms`) y del lazo interno de velocidad a **`400 Hz`** (`2.5 ms`) sobre PWM a **`20 kHz`**, con filtro de Kalman 1D escalar y compensación de gravedad y fricción (Stribeck).
* **Consistencia cinemática verificada (FK ↔ IK):** las poses de prueba de referencia (`Home Cero [0,0,0,0] → (690.05, 60.0, 132.0) mm` y `Home Operativo [-90,90,-90,90] → (60.0, -222.75, 599.3) mm`) presentan coherencia exacta entre la cinemática directa (`angle2Pos`) y la inversa (`pos2Angle_relative`).
* **Seguridad y persistencia:** paredes virtuales en los límites articulares, supervisión de sobrecorriente cada `50 ms` vía `ADS1115` y guardado automático de posiciones de encoders en `NVS` cada `5 s` y al detener motores.

### 1.2 Teach Pendant Portátil (`ESP-WROOM-32`, sin Wi-Fi)
* **Validación completa de hardware (`11/11`):** mediante [`test_mando.py`](../mando_esp32/test_mando.py) se verificaron los 4 ejes analógicos en `ADC1`, los 2 pulsadores `SW1`/`SW2`, los 5 botones del teclado `ZRX-543` y el barrido de color de la pantalla TFT `320×240`.
* **Operación autónoma desde flash:** al incluir `/main.py` en la memoria flash y un retardo de estabilización de `150 ms` antes de `SWRESET`, el mando arranca directamente en el Menú Principal al conectarlo por USB sin requerir intervención desde PC.
* **Tres interfaces HMI funcionales con puente de comandos (`CommandBridge`):**
  * **Calibración:** ajuste fino por articulación y emisión de `Z1..Z4`, `HZ 25.0` y `H 25.0`.
  * **Movimiento Angular:** control simultáneo de `Q1..Q4` en escalas **`x1, x2, x5, x10`** (`0.5°–5.0°` por ciclo), centrado `Q4=0°` (`SW2`) y cálculo TCP en tiempo real (`40` escrituras SPI por actualización).
  * **Movimiento Cartesiano:** control en `(X, Y, Z)` + alternancia `PHI ↔ Q4` (`SW2`), validación previa de cinemática inversa (`IK: EN RANGO` / `IK: FUERA LIM!`) y diagrama cinemático 2D en vivo + radar cenital `Q1`, optimizado a **`228` escrituras SPI por paso** (`84` al cambiar velocidad).

---

## 2. Principales Dificultades Encontradas y Soluciones Implementadas

| # | Dificultad encontrada | Causa raíz identificada | Solución implementada |
| :-: | :--- | :--- | :--- |
| 1 | **Restricciones eléctricas de pines en `ESP-WROOM-32`** | El pin `D12` (*strapping* `MTDI`) impide el arranque si tiene *pull-up*; `D34/D35` son solo entrada sin *pull-up* interno; y `ADC2` falla al coexistir con Wi-Fi. | Se dejó `D12` libre, se reubicaron los ejes analógicos exclusivamente en `ADC1` (`D32–D35`) alimentados a `3.3V`, y los pulsadores `SW` en `D25`/`D26` con `Pin.PULL_UP`. |
| 2 | **Colores incorrectos y pantalla rotada `180°`** | El panel `TPM408-2.8` requería orden `RGB` sin inversión (`INVOFF`) y orientación `0xA0`, distinto al perfil `ST7789` (`BGR + INVON`) usado previamente en la `ESP32-S3`. | Se incorporó un selector cíclico en `test_mando.py` para los 4 modos (`INVOFF/INVON × RGB/BGR`) y se fijó el perfil calibrado **`M0:OFF+RGB`** con `MADCTL = 0xA0` en `mando_config.py`. |
| 3 | **Pantalla en blanco tras desconectar y reconectar USB** | Ejecutar desde Thonny (`F5`) corre el código solo en RAM; además, al estar `RESET` puenteado a `3.3V`, la TFT requiere tiempo de estabilización en frío. | Se creó `mando_esp32/main.py` en la memoria flash para auto-arranque y se añadió un retardo de `150 ms` con `CS` en alto previo al `SWRESET`. |
| 4 | **Lentitud de refresco y corte de banners en Interfaz 3** | El redibujo píxel a píxel del diagrama 2D generaba miles de transacciones SPI por cuadro, bloqueando la respuesta y ocultando el banner de velocidad. | Se agruparon píxeles por tramos horizontales/verticales en `line()`, se usaron bloques de filas en `fill_rect()`, se implementó caché por sub-región y se priorizó cabecera/toasts antes del diagrama, añadiendo además velocidad `x10`. |
| 5 | **Joystick izquierdo clavado en `4095` / oscilando y ejes invertidos** | Medición con multímetro (`3.26 V` fijo en `VRx` y `0.03 V` en `VRy`) descartó la ESP32 y ubicó un fallo físico en el módulo `HW-504` izquierdo; adicionalmente, su montaje mecánico quedó rotado `180°`. | Se reemplazó el módulo defectuoso por una unidad de repuesto y se compensó la orientación física por software (`4095 - raw` mediante `J1_INV_X = True`, `J1_INV_Y = True`). |
| 6 | **Mapeo real del teclado `ZRX-543` y falsas activaciones** | El orden físico de pines del cable plano difería del supuesto inicial (`B1` rojo y `B5` verde invertidos, `B3` y `B4` cruzados) y la doble pulsación resultó incómoda. | Se reasignaron los GPIO en software sin recablear (`B1=D17`, `B2=D27`, `B3=D16`, `B4=D14`, `B5=D13`) y se adoptó exclusivamente pulsación simple (`35 ms` de antirrebote) aprovechando los 5 botones. |
| 7 | **Ausencia de `ulab`/`numpy` en MicroPython estándar** | El firmware base de MicroPython para ESP32 no incluye álgebra matricial nativa y crear listas dentro de lazos de `400 Hz` dispara el *Garbage Collector*. | Se implementaron `mat_mul`, `mat_inv` y `dls_solve` en Python puro (`kinematic.py`) y un filtro de Kalman escalar sin asignaciones dinámicas en `controlmanager.py`. |
| 8 | **Daño de motor/encoder por conexión errónea de pines y `12 V`** | Aunque los encoders integran resistencias *pull-up* para protección básica, estas no soportan un contacto accidental con la línea de `12 V` ni cortocircuitos entre pines, lo que daña el sensor y la etapa de control. | Se instauró un protocolo previo de verificación de continuidad, polaridad y mapa de pines con multímetro antes de energizar los `12 V`, manteniendo separado el cableado de potencia (`AWG 22`) de las líneas lógicas (`3.3 V`). |

---

## 3. Conclusiones

1. **Separación de responsabilidades exitosa:** desacoplar el control de motores en tiempo real (`ESP32-S3`) de la interfaz gráfica y lectura de periféricos (`ESP-WROOM-32`) evita que las transferencias SPI de la pantalla `320×240` degraden la frecuencia de muestreo de los lazos de control (`100 Hz / 400 Hz`).
2. **Validación cinemática local en el mando:** ejecutar la cinemática directa e inversa directamente en la `ESP-WROOM-32` permite comprobar trayectorias, detectar singularidades o límites articulares (`IK: FUERA LIM!`) y visualizar el movimiento en 2D incluso sin tener conectado físicamente el brazo robótico.
3. **Importancia de la caracterización hardware previa:** contar con un programa de prueba dedicado (`test_mando.py`) y verificar señales con multímetro antes de programar la aplicación final redujo el tiempo de depuración al separar claramente fallas físicas (módulo joystick, pines `strapping`, inversión de ejes) de errores de software.
4. **Eficiencia en MicroPython sobre sistemas embebidos:** aunque Python es interpretado, técnicas como agrupación de transacciones SPI, caché diferencial en pantalla y álgebra escalar sin creación de objetos permiten alcanzar interfaces fluidas y lazos de control de cientos de Hz en un microcontrolador de bajo costo.

---

## 4. Recomendaciones y Viabilidad como Práctica Académica Futura

### Viabilidad académica
El proyecto es **altamente viable** como práctica avanzada o proyecto final de Microcontroladores si se divide en **4 hitos escalonados**:
* **Hito 1 (2 semanas):** lectura de periféricos HMI (`ADC1`, `SPI`, `PULL_UP`) con script de autodiagnóstico obligatorio (`test_mando.py`) y pruebas de drivers/encoders en banco.
* **Hito 2 (2 semanas):** manufactura aditiva, ensamble mecánico del brazo 4-DOF (*Strelet I*), alineación de bridas y verificación eléctrica de motores y encoders antes de energizar `12 V`.
* **Hito 3 (2 semanas):** modelado cinemático (`DH` + `IK`) e interfaz gráfica local del Teach Pendant con diagrama 2D.
* **Hito 4 (2 semanas):** control en lazo cerrado de los 4 ejes (`Kalman` + `P–PI`), supervisión por corriente (`ADS1115`) y enlace de comandos entre tarjetas (Serial o Wi-Fi).

### Recomendaciones técnicas para quien reproduzca el proyecto
1. **Testear pines y aislar la línea de `12 V` antes de conectar motores y encoders:** comprobar continuidad y polaridad con multímetro antes de energizar la etapa de potencia; las resistencias *pull-up* de los encoders solo brindan protección básica y un corto o contacto con `12 V` daña el sensor y el controlador.
2. **Respetar estrictamente el mapa eléctrico:** alimentar joysticks y lógica de encoders a `3.3V`, usar solo canales `ADC1` (`GPIO 32–39`) en el mando, dejar libre `GPIO 12` (`ESP-WROOM-32`) y respetar `GPIO 33–38` (`PSRAM Octal` en `ESP32-S3`).
3. **Validar hardware antes de integrar lógica:** correr primero `test_mando.py` y comprobar voltajes de `VRx`/`VRy` (`0 ↔ 3.3 V`, centro `~1.65 V`) con multímetro antes de ensamblar la carcasa definitiva.
4. **Mantener un puente de comandos desacoplado (`CommandBridge`):** permite probar y calificar primero toda la lógica HMI por Serial y luego agregar Wi-Fi (`HTTP` o `ESP-NOW`) sustituyendo únicamente la función de transporte.
5. **Subir siempre `main.py` a flash:** documentar desde el inicio la diferencia entre ejecutar en RAM (`F5` en Thonny) y guardar el arranque autónomo en `/` de la memoria flash de cada microcontrolador.

### Propuestas de extensión para estudiantes que deseen ir más allá
1. **Enlace inalámbrico directo (`CommandBridge` ↔ `WifiManager` / `ESP-NOW`):** reemplazar la salida Serial de `CommandBridge` por peticiones HTTP (`/cmd`, `/datos`) o paquetes `ESP-NOW` hacia la `ESP32-S3` para operar el brazo sin cables y mostrar telemetría real en el mando.
2. **Lazo cerrado de corriente/torque (`ADS1115`):** aprovechar las 4 lecturas de corriente `IS` en `A0..A3` para implementar estimación de carga o detección suave de contacto además del corte de emergencia.
3. **Habilitación del panel táctil en `TPM408-2.8`:** conectar los pines `T_*` libres del módulo TFT en `ESP-WROOM-32` para complementar los botones físicos con selección táctil de presets o puntos guardados.
4. **Control cartesiano continuo por Jacobiano (`DLS`):** aprovechar `dls_solve` ya implementado en [`kinematic.py`](../brazo_esp32s3/kinematic.py) para comandar velocidades cartesianas continuas desde los joysticks cerca de singularidades.
