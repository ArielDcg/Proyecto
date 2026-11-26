import utime
import math

from systemconfig import SystemConfig
from kinematic import Kinematic
from controlmanager import ControlManager

# =================================================================
# 1. DEFINICIÓN DE PINES (ESP32-S3)
# =================================================================
analogInputPin = [10]
PWMLeftPin     = [7, 5, 16, 18]
PWMRightPin    = [6, 4, 15, 17]
i2cPin         = [8, 9]
QEncoderAPin   = [14, 12, 47, 19]
QEncoderBPin   = [13, 11, 48, 20]

digitalOutputPin = [2]

# --- Pines HMI adicionales (ESP32-S3 DevKitC, sin conflicto con motores/encoders/I2C) ---
# Pantalla TFT ST7789 (SPI2 @ 40 MHz, orientacion horizontal MADCTL=0xA0)
TFT_SPI_ID   = 2
TFT_BAUDRATE = 40000000
TFT_SCK      = 40
TFT_MOSI     = 41
TFT_MISO     = -1
TFT_CS       = 42
TFT_DC       = 39
TFT_RST      = 38
TFT_WIDTH    = 320
TFT_HEIGHT   = 240
TFT_MADCTL   = 0xA0

# Navegacion fisica: 2 entradas dedicadas OK/Back + botonera 5 ejes (UP, DOWN, LEFT, RIGHT, MODE)
# Nota: GPIO 35-37 pueden no estar disponibles en variantes con PSRAM Octal; SystemConfig los protege.
PIN_OK         = 1
PIN_BACK       = 21
KEYPAD_PINS    = [3, 0, 35, 36, 37]
KEYPAD_COL_PIN = -1

# Configuracion Wi-Fi STA y servidor HTTP embebido
WIFI_SSID     = "holabro"
WIFI_PASSWORD = "12345678"
WIFI_PORT     = 80

# =================================================================
# 2. PARÁMETROS FÍSICOS GENERALES
# =================================================================
PWM_FREQ = 20000

l1, l2, l3, l4 = (116.0 + 16), 304.3, 218.0, 103.0
w1, w2, w3, w4 = 4.75, -27.0, -30.0, -3.0

INVERTIR_MOTOR   = [False, True, True, False] #[True, False, False, True]
INVERTIR_ENCODER = [True, False, True, False] #[False, True, False, True]

# Límite de corriente para parada por colisión
LIMITES_CORRIENTE = [1.0, 3.0, 1.0, 1.0]

RELACION_CAJA_M1  = 1154.0
RELACION_CAJA_M24 = 1000.0
ENCODER_31ZY_FACTOR = 5.0
ENCODER_JGY370_FACTOR = 11.0

PPR = [
    ENCODER_JGY370_FACTOR * 4.0 * RELACION_CAJA_M24, # Índice 0: Base (Motor físico 2)
    ENCODER_31ZY_FACTOR * 4.0 * RELACION_CAJA_M1,    # Índice 1: Hombro (Motor físico 1)
    ENCODER_JGY370_FACTOR * 4.0 * RELACION_CAJA_M24, # Índice 2: Codo
    ENCODER_JGY370_FACTOR * 4.0 * RELACION_CAJA_M24  # Índice 3: Muñeca
]

# Selección de herramienta activa
# 0 = Sin herramienta, 1 = Tool Calibracion, 2 = Gripper, 3 = Electroiman
typeDimensionsConfig = 3

# =================================================================
# 3. SETUP Y LOOP
# =================================================================

def setup():
    utime.sleep_ms(1000)

    # Iniciar Framework Base
    sistema = SystemConfig(
        dimAnalog=len(analogInputPin), pinAnalog=analogInputPin,
        dimPWMLeft=len(PWMLeftPin), pinPWMLeft=PWMLeftPin,
        dimPWMRight=len(PWMRightPin), pinPWMRight=PWMRightPin,
        dimI2C=len(i2cPin), pinI2C=i2cPin,
        dimQEncA=len(QEncoderAPin), pinQEncA=QEncoderAPin,
        dimQEncB=len(QEncoderBPin), pinQEncB=QEncoderBPin,
        bauds=115200,
        dimDigOut=len(digitalOutputPin), pinDigOut=digitalOutputPin
    )

    sistema.setInvMotor(INVERTIR_MOTOR)
    sistema.setEncoderParams(INVERTIR_ENCODER, PPR)
    sistema.setPWMParams(PWM_FREQ)

    # Configuración del TCP según la herramienta
    lengthTool = 0.0
    wTool = 0.0

    if typeDimensionsConfig == 1:
        lengthTool = 24.0
    elif typeDimensionsConfig == 2:
        lengthTool = 120.0
    elif typeDimensionsConfig == 3:
        lengthTool = 60.0

    cinBrazo = Kinematic(l1, l2, l3, w1, w2, w3, l4 + lengthTool, w4 + wTool)
    sistema.setPowerParams(analogInputPin[0], 7.66)
    sistema.setTFTParams(
        sck=TFT_SCK, mosi=TFT_MOSI, cs=TFT_CS, dc=TFT_DC, rst=TFT_RST,
        miso=TFT_MISO, spi_id=TFT_SPI_ID, baudrate=TFT_BAUDRATE,
        width=TFT_WIDTH, height=TFT_HEIGHT, madctl=TFT_MADCTL
    )
    sistema.setHMIButtons(
        ok_pin=PIN_OK, back_pin=PIN_BACK,
        keypad_pins=KEYPAD_PINS, keypad_col_pin=KEYPAD_COL_PIN,
        debounce_ms=60, long_press_ms=650
    )
    sistema.start()

    # Inicializar Control
    robotControl = ControlManager(cinBrazo, sistema)
    robotControl.loadAllGains()
    
    # Inicializar menú serial si el módulo existe
    menu = None
    try:
        from menumanager import MenuManager
    except ImportError:
        MenuManager = None
        print("[-] menumanager.py no presente. Continuando en ejecución directa.")

    if MenuManager is not None:
        menu = MenuManager(robotControl, sistema, LIMITES_CORRIENTE)
        menu.joinSensors(robotControl.sensor_q, robotControl.sensor_q_dot, 
                         robotControl.sensor_i_meas, robotControl.sensor_v_fuente)
        # Reutilizar la instancia Pin creada en SystemConfig para mantener sincronia Serial/HMI/Web
        menu.pinElevador = digitalOutputPin[0]
        menu._pinElevadorObj = sistema.getDigitalOutPin(0)
        print("[+] MenuManager cargado. Escribe HELP para ver los comandos.")

    robotControl.updateSensors(0.01)

    # Inicializar capa HMI grafica (ST7789) + Wi-Fi + Controlador MVC
    menuCtrl = None
    try:
        from menuview import MenuView
        from wifimanager import WifiManager
        from menucontroller import MenuController

        wifi = WifiManager(WIFI_SSID, WIFI_PASSWORD, port=WIFI_PORT)
        view = MenuView(sistema.tft)
        menuCtrl = MenuController(robotControl, cinBrazo, sistema, view, wifi=wifi, pin_elevador_idx=0)
        print("[+] HMI grafica + Wi-Fi inicializados.")
    except Exception as exc:
        print(f"[-] HMI grafica no cargada ({exc}). Solo consola serial.")
    
    print("==================================================")
    print("  SISTEMA INICIADO: Kalman | NVS | Anti-Colisión  ")
    print("==================================================")
    
    return sistema, robotControl, menu, menuCtrl


def loop(sistema, robotControl, menu, menuCtrl=None):
    last_sensor_time = utime.ticks_us()

    while True:
        now = utime.ticks_us()
        diff_us = utime.ticks_diff(now, last_sensor_time)
        dt = diff_us / 1000000.0  # dt en segundos

        # 1. Ciclo Crítico de Adquisición y Estimación (100Hz)
        if dt >= 0.01:
            last_sensor_time = now
            robotControl.updateSensors(dt)

        # --- AQUÍ SE EJECUTA EL CEREBRO DEL CONTROL ---
        robotControl.CascadeControl()

        # 2. Procesos Asíncronos: Consola Serial + HMI ST7789/Botones/Wi-Fi
        if menu is not None:
            menu.run()
        if menuCtrl is not None:
            menuCtrl.update()

        # 3. Guardado Periódico de NVS en memoria flash persistente (cada 5 seg)
        sistema.savePositionsPeriodically(5000)


# =================================================================
# ENTRY POINT PRINCIPAL DE MICROPYTHON
# =================================================================
if __name__ == '__main__':
    _sistema, _robotControl, _menu, _menuCtrl = setup()
    loop(_sistema, _robotControl, _menu, _menuCtrl)
