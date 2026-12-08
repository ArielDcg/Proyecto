"""Configuracion verificada de hardware para el mando (ESP-WROOM-32).

Parametros probados y confirmados en hardware real mediante test_mando.py.
"""

# =====================================================================
# PLACA
# =====================================================================
BOARD = "ESP-WROOM-32 (30 pines, USB-C)"

# =====================================================================
# PANTALLA TFT 2.8" 240x320 SPI (TPM408-2.8 / ILI9341-ST7789)
# Nota: VCC, RESET y LED estan puenteados fisicamente a 3.3V (sin pin RST).
# =====================================================================
TFT_SPI_ID    = 2
TFT_BAUDRATE  = 20000000
TFT_POLARITY  = 0          # SPI Mode 0 (pol=0, pha=0)
TFT_PHASE     = 0
TFT_SCK       = 18         # D18
TFT_MOSI      = 23         # D23
TFT_MISO      = -1         # No conectado (D19 libre como fallback si lo exige el port)
TFT_DC        = 2          # D2
TFT_CS        = 5          # D5
TFT_RST       = -1         # Puenteado a 3.3V (reset por SWRESET 0x01)
TFT_WIDTH     = 320        # Orientacion horizontal (Landscape)
TFT_HEIGHT    = 240
TFT_MADCTL    = 0xA0       # Horizontal al derecho + orden RGB (sin bit BGR 0x08)
TFT_INVON     = False      # INVOFF (0x20) -> Modo M0:OFF+RGB
TFT_BGR       = False

# =====================================================================
# JOYSTICKS HW-504 (alimentados a 3.3V, ejes en ADC1 compatibles con Wi-Fi)
# =====================================================================
# Joystick 1 (Izquierdo) - montado rotado 180 deg
J1_VRX        = 32         # D32 (ADC1_CH4)
J1_VRY        = 33         # D33 (ADC1_CH5)
J1_SW         = 25         # D25 (INPUT_PULLUP, activo en LOW)
J1_INV_X      = True       # 4095 - raw
J1_INV_Y      = True       # 4095 - raw

# Joystick 2 (Derecho)
J2_VRX        = 34         # D34 (ADC1_CH6, solo entrada)
J2_VRY        = 35         # D35 (ADC1_CH7, solo entrada)
J2_SW         = 26         # D26 (INPUT_PULLUP, activo en LOW)
J2_INV_X      = False
J2_INV_Y      = False

# Parametros ADC (12 bits: 0..4095)
ADC_ATTEN     = 3          # ADC.ATTN_11DB (0..3.3V)
ADC_LOW_TH    = 900
ADC_HIGH_TH   = 3100

# =====================================================================
# TECLADITO DE MEMBRANA 5 BOTONES (ZRX-543, comun a GND, INPUT_PULLUP)
# Orden fisico de arriba hacia abajo: Rojo -> 3 Amarillos -> Verde
# =====================================================================
KEY_B1_ROJO   = 17         # D17 (Rojo, arriba)
KEY_B2_AMA1   = 27         # D27 (Amarillo 1, junto al rojo)
KEY_B3_AMA2   = 16         # D16 (Amarillo 2, centro)
KEY_B4_AMA3   = 14         # D14 (Amarillo 3, junto al verde)
KEY_B5_VERDE  = 13         # D13 (Verde, abajo)

KEYPAD_PINS   = (KEY_B1_ROJO, KEY_B2_AMA1, KEY_B3_AMA2, KEY_B4_AMA3, KEY_B5_VERDE)
KEYPAD_NAMES  = ("B1_ROJO", "B2_AMA1", "B3_AMA2", "B4_AMA3", "B5_VERDE")
DEBOUNCE_MS   = 35

# =====================================================================
# PINES LIBRES / RESERVADOS (REFERENCIA)
# =====================================================================
# I2C libre      : SDA=D21, SCL=D22
# ADC1 libres    : VP=GPIO36, VN=GPIO39
# GPIOs libres   : D4, D15, D19
# NO USAR        : D12 (strapping MTDI, bloquea boot con PULL_UP), TX0(1), RX0(3)
