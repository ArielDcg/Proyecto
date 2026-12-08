"""Programa de prueba integral para el mando en ESP-WROOM-32.

Verifica pantalla TFT 2.8" (ILI9341/ST7789, 320x240, CS en D5), los 2
joysticks HW-504 (ejes ADC1 y pulsadores SW) y el teclado de membrana de
5 botones (ZRX-543) tanto en pantalla como por consola serial.
"""

import sys
import utime
import framebuf
import ustruct as struct
from machine import Pin, ADC, SPI
from micropython import const

try:
    import uselect as select
except ImportError:
    import select


# =====================================================================
# 1. MAPEO DE PINES (ESP-WROOM-32)
# =====================================================================
PIN_TFT_SCK  = 18   # D18
PIN_TFT_MOSI = 23   # D23
PIN_TFT_DC   = 2    # D2
PIN_TFT_CS   = 5    # D5
PIN_TFT_MISO = 19   # Fallback solo si el firmware exige MISO en SPI(2)

# Joystick 1 (Izquierdo) - montado rotado 180 deg (X e Y invertidos)
PIN_J1_VRX = 32     # D32 (ADC1)
PIN_J1_VRY = 33     # D33 (ADC1)
PIN_J1_SW  = 25     # D25
J1_INV_X   = True
J1_INV_Y   = True

# Joystick 2 (Derecho)
PIN_J2_VRX = 34     # D34 (ADC1)
PIN_J2_VRY = 35     # D35 (ADC1)
PIN_J2_SW  = 26     # D26
J2_INV_X   = False
J2_INV_Y   = False

# Teclado membrana 5 botones (comun a GND, activo en LOW)
# Orden fisico de arriba hacia abajo: Rojo -> 3 Amarillos -> Verde
KEYPAD_DEFS = (
    ('B1', 'ROJO', 17, (255, 0, 0)),      # D17 (Rojo)
    ('B2', 'AMA1', 27, (255, 255, 0)),    # D27 (Amarillo 1, junto al rojo)
    ('B3', 'AMA2', 16, (255, 255, 0)),    # D16 (Amarillo 2, centro)
    ('B4', 'AMA3', 14, (255, 255, 0)),    # D14 (Amarillo 3, junto al verde)
    ('B5', 'VERD', 13, (0, 255, 0)),      # D13 (Verde)
)

# Umbrales ADC (12 bits: 0..4095)
ADC_LOW_TH  = 900
ADC_HIGH_TH = 3100
ADC_STICK_MIN_WARN = 100
ADC_STICK_MAX_WARN = 3995

DEBOUNCE_MS = 35
HOLD_COMBO_MS = 500
TELEMETRY_MS = 1000
LOOP_PERIOD_MS = 30

# =====================================================================
# 2. DRIVER GRAFICO LIGERO (COMPATIBLE ILI9341 / ST7789)
# =====================================================================
CMD_SWRESET = const(0x01)
CMD_SLPOUT  = const(0x11)
CMD_NORON   = const(0x13)
CMD_INVOFF  = const(0x20)
CMD_INVON   = const(0x21)
CMD_DISPON  = const(0x29)
CMD_CASET   = const(0x2A)
CMD_RASET   = const(0x2B)
CMD_RAMWR   = const(0x2C)
CMD_MADCTL  = const(0x36)
CMD_COLMOD  = const(0x3A)


def color565(r, g, b):
    """Convierte RGB888 a RGB565."""
    return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)


NEGRO      = color565(0, 0, 0)
FONDO      = color565(18, 22, 30)
TARJETA    = color565(30, 36, 48)
BORDE      = color565(90, 110, 140)
BLANCO     = color565(255, 255, 255)
GRIS       = color565(130, 140, 155)
ROJO       = color565(255, 0, 0)
VERDE      = color565(0, 255, 0)
AZUL       = color565(0, 0, 255)
AMARILLO   = color565(255, 255, 0)
CIAN       = color565(0, 255, 255)
NARANJA    = color565(255, 140, 0)

# 4 combinaciones completas: (nombre_corto, invon, bgr)
COLOR_MODES = (
    ("M0:OFF+RGB", False, False),
    ("M1:OFF+BGR", False, True),
    ("M2:ON+RGB",  True,  False),
    ("M3:ON+BGR",  True,  True),
)


class TFTDisplay:
    """Driver SPI minimalista 320x240 con framebuf y ajuste dinamico de modo."""

    def __init__(self, spi, dc, cs, width=320, height=240):
        self.spi = spi
        self.dc = dc
        self.cs = cs
        self.width = int(width)
        self.height = int(height)
        self.madctl_base = 0xA0  # 0xA0 (horizontal correcto) <-> 0x60 (180 deg)
        self.color_mode_idx = 0  # Inicia en M0:OFF+RGB; cicla M0..M3 con B1+B5 o 'm'
        self.invon = COLOR_MODES[0][1]
        self.bgr = COLOR_MODES[0][2]
        self.spi_mode3 = False   # False=(0,0) | True=(1,1) alternable con 'p'
        self._init_panel()

    def set_color_mode(self, idx):
        self.color_mode_idx = int(idx) % len(COLOR_MODES)
        _, self.invon, self.bgr = COLOR_MODES[self.color_mode_idx]
        self.apply_mode()
        return COLOR_MODES[self.color_mode_idx][0]

    def color_mode_label(self):
        return COLOR_MODES[self.color_mode_idx][0]

    def reinit_spi(self, mode3):
        self.spi_mode3 = bool(mode3)
        self.spi = create_spi(mode3=self.spi_mode3)
        self._init_panel()

    def write_cmd(self, cmd):
        if self.cs:
            self.cs.off()
        self.dc.off()
        self.spi.write(bytearray([cmd]))
        if self.cs:
            self.cs.on()

    def write_data(self, data):
        if self.cs:
            self.cs.off()
        self.dc.on()
        self.spi.write(data)
        if self.cs:
            self.cs.on()

    def _init_panel(self):
        self.write_cmd(CMD_SWRESET)
        utime.sleep_ms(150)
        self.write_cmd(CMD_SLPOUT)
        utime.sleep_ms(150)
        self.write_cmd(CMD_COLMOD)
        self.write_data(bytearray([0x55]))
        utime.sleep_ms(10)
        self.apply_mode()
        self.write_cmd(CMD_NORON)
        utime.sleep_ms(10)
        self.write_cmd(CMD_DISPON)
        utime.sleep_ms(120)

    def apply_mode(self):
        """Aplica orientacion (MADCTL), orden BGR/RGB e inversion de color."""
        madctl = (self.madctl_base | 0x08) if self.bgr else (self.madctl_base & ~0x08)
        self.write_cmd(CMD_MADCTL)
        self.write_data(bytearray([madctl & 0xFF]))
        self.write_cmd(CMD_INVON if self.invon else CMD_INVOFF)

    def set_window(self, x0, y0, x1, y1):
        self.write_cmd(CMD_CASET)
        self.write_data(struct.pack(">HH", x0, x1))
        self.write_cmd(CMD_RASET)
        self.write_data(struct.pack(">HH", y0, y1))
        self.write_cmd(CMD_RAMWR)

    def fill(self, color):
        self.fill_rect(0, 0, self.width, self.height, color)

    def fill_rect(self, x, y, w, h, color):
        x = int(x)
        y = int(y)
        w = int(w)
        h = int(h)
        if w <= 0 or h <= 0 or x >= self.width or y >= self.height:
            return
        if x < 0:
            w += x
            x = 0
        if y < 0:
            h += y
            y = 0
        w = min(w, self.width - x)
        h = min(h, self.height - y)
        if w <= 0 or h <= 0:
            return
        self.set_window(x, y, x + w - 1, y + h - 1)
        pixel = struct.pack(">H", color)
        row = pixel * w
        if self.cs:
            self.cs.off()
        self.dc.on()
        for _ in range(h):
            self.spi.write(row)
        if self.cs:
            self.cs.on()

    def hline(self, x, y, w, color):
        self.fill_rect(x, y, w, 1, color)

    def vline(self, x, y, h, color):
        self.fill_rect(x, y, 1, h, color)

    def draw_rect(self, x, y, w, h, color):
        if w <= 0 or h <= 0:
            return
        self.hline(x, y, w, color)
        self.hline(x, y + h - 1, w, color)
        self.vline(x, y, h, color)
        self.vline(x + w - 1, y, h, color)

    def fill_circle(self, x0, y0, r, color):
        x0 = int(x0)
        y0 = int(y0)
        r = int(r)
        if r < 0:
            return
        self.vline(x0, y0 - r, 2 * r + 1, color)
        f = 1 - r
        ddf_x = 1
        ddf_y = -2 * r
        x = 0
        y = r
        while x < y:
            if f >= 0:
                y -= 1
                ddf_y += 2
                f += ddf_y
            x += 1
            ddf_x += 2
            f += ddf_x
            self.vline(x0 + x, y0 - y, 2 * y + 1, color)
            self.vline(x0 - x, y0 - y, 2 * y + 1, color)
            self.vline(x0 + y, y0 - x, 2 * x + 1, color)
            self.vline(x0 - y, y0 - x, 2 * x + 1, color)

    def text(self, string, x, y, color, bg_color=FONDO):
        x = int(x)
        y = int(y)
        if not string or x < 0 or y < 0 or x >= self.width or y >= self.height:
            return
        max_chars = (self.width - x) // 8
        if max_chars <= 0 or y + 8 > self.height:
            return
        string = string[:max_chars]
        w = len(string) * 8
        h = 8
        # Swap a big-endian para enviar directo a GRAM del controlador TFT
        fg = ((color & 0xFF) << 8) | (color >> 8)
        bg = ((bg_color & 0xFF) << 8) | (bg_color >> 8)
        buf = bytearray(w * h * 2)
        fb = framebuf.FrameBuffer(buf, w, h, framebuf.RGB565)
        fb.fill(bg)
        fb.text(string, 0, 0, fg)
        self.set_window(x, y, x + w - 1, y + h - 1)
        if self.cs:
            self.cs.off()
        self.dc.on()
        self.spi.write(buf)
        if self.cs:
            self.cs.on()


# =====================================================================
# 3. UTILIDADES DE HARDWARE (SPI, ADC, PULSADORES Y SERIAL)
# =====================================================================
def create_spi(mode3=False):
    """Inicializa SPI(2) en D18/D23 con fallback si el port exige MISO."""
    pol = 1 if mode3 else 0
    pha = 1 if mode3 else 0
    try:
        return SPI(
            2,
            baudrate=20000000,
            polarity=pol,
            phase=pha,
            sck=Pin(PIN_TFT_SCK),
            mosi=Pin(PIN_TFT_MOSI),
        )
    except TypeError:
        return SPI(
            2,
            baudrate=20000000,
            polarity=pol,
            phase=pha,
            sck=Pin(PIN_TFT_SCK),
            mosi=Pin(PIN_TFT_MOSI),
            miso=Pin(PIN_TFT_MISO),
        )


def make_adc(gpio):
    """Configura entrada ADC1 a rango completo 0..3.3V (12 bits) sin pull interno."""
    try:
        pin = Pin(gpio, Pin.IN, None)
    except Exception:
        pin = Pin(gpio)
    adc = ADC(pin)
    adc.atten(ADC.ATTN_11DB)
    try:
        adc.width(ADC.WIDTH_12BIT)
    except Exception:
        pass
    return adc


def read_adc_avg(adc, samples=4):
    """Promedia muestras para reducir ruido del ADC sin bloquear."""
    total = 0
    for _ in range(samples):
        if hasattr(adc, 'read'):
            total += adc.read()
        else:
            total += adc.read_u16() >> 4
    val = total // samples
    if val < 0:
        return 0
    if val > 4095:
        return 4095
    return val


class DebouncedButton:
    """Entrada digital con pull-up interno, antirrebote y contador."""

    def __init__(self, code, label, gpio, color):
        self.code = code
        self.label = label
        self.gpio = int(gpio)
        self.color = color
        self.pin = Pin(self.gpio, Pin.IN, Pin.PULL_UP)
        now = utime.ticks_ms()
        self.raw = (self.pin.value() == 0)
        self.stable = self.raw
        self.last_chg = now
        self.press_t = now
        self.clicks = 0
        self.tested = self.stable

    def update(self, now):
        """Actualiza estado y retorna 'PRESSED', 'RELEASED' o None."""
        cur = (self.pin.value() == 0)
        if cur != self.raw:
            self.raw = cur
            self.last_chg = now
        if utime.ticks_diff(now, self.last_chg) >= DEBOUNCE_MS and cur != self.stable:
            self.stable = cur
            if cur:
                self.press_t = now
                self.clicks += 1
                self.tested = True
                return 'PRESSED'
            return 'RELEASED'
        return None


class JoystickState:
    """Estado, lectura suavizada y cobertura de recorrido para un HW-504."""

    def __init__(self, name, gpio_x, gpio_y, btn_sw, inv_x=False, inv_y=False):
        self.name = name
        self.gpio_x = int(gpio_x)
        self.gpio_y = int(gpio_y)
        self.inv_x = bool(inv_x)
        self.inv_y = bool(inv_y)
        self.adc_x = make_adc(self.gpio_x)
        self.adc_y = make_adc(self.gpio_y)
        self.sw = btn_sw
        raw_x = read_adc_avg(self.adc_x)
        raw_y = read_adc_avg(self.adc_y)
        self.x = (4095 - raw_x) if self.inv_x else raw_x
        self.y = (4095 - raw_y) if self.inv_y else raw_y
        self.x_min_seen = self.x < ADC_LOW_TH
        self.x_max_seen = self.x > ADC_HIGH_TH
        self.y_min_seen = self.y < ADC_LOW_TH
        self.y_max_seen = self.y > ADC_HIGH_TH
        self.prev_dot = None
        self.prev_dot_color = None
        self.last_text_sig = None

    def read(self):
        raw_x = read_adc_avg(self.adc_x)
        raw_y = read_adc_avg(self.adc_y)
        self.x = (4095 - raw_x) if self.inv_x else raw_x
        self.y = (4095 - raw_y) if self.inv_y else raw_y
        if self.x < ADC_LOW_TH:
            self.x_min_seen = True
        elif self.x > ADC_HIGH_TH:
            self.x_max_seen = True
        if self.y < ADC_LOW_TH:
            self.y_min_seen = True
        elif self.y > ADC_HIGH_TH:
            self.y_max_seen = True

    def x_ok(self):
        return self.x_min_seen and self.x_max_seen

    def y_ok(self):
        return self.y_min_seen and self.y_max_seen

    def dir_char(self):
        dx = '<' if self.x < ADC_LOW_TH else ('>' if self.x > ADC_HIGH_TH else '-')
        dy = '^' if self.y < ADC_LOW_TH else ('v' if self.y > ADC_HIGH_TH else '-')
        if dx == '-' and dy == '-':
            return 'C'
        return dx if dy == '-' else (dy if dx == '-' else dx + dy)

    def reset_stats(self):
        self.x_min_seen = False
        self.x_max_seen = False
        self.y_min_seen = False
        self.y_max_seen = False
        self.sw.clicks = 0
        self.sw.tested = self.sw.stable
        self.last_text_sig = None


# =====================================================================
# 4. PRUEBAS VISUALES EN PANTALLA (320x240)
# =====================================================================
JOY_BOX_XS = (18, 122)
JOY_BOX_Y  = 44
JOY_BOX_S  = 72
DOT_R      = 4

KEY_CARDS_X = 217
KEY_CARDS_W = 94
KEY_CARDS_H = 28
KEY_CARDS_Y0 = 44
KEY_CARDS_DY = 33


def run_color_test(tft):
    """Pinta franjas de colores en toda el area 320x240 para validar display."""
    bars = (
        ("ROJO",     ROJO,     BLANCO),
        ("VERDE",    VERDE,    NEGRO),
        ("AZUL",     AZUL,     BLANCO),
        ("AMARILLO", AMARILLO, NEGRO),
        ("BLANCO",   BLANCO,   NEGRO),
    )
    bar_w = tft.width // len(bars)
    for idx, (name, bg, fg) in enumerate(bars):
        x = idx * bar_w
        w = (tft.width - x) if idx == len(bars) - 1 else bar_w
        tft.fill_rect(x, 0, w, 208, bg)
        tx = x + max(2, (w - len(name) * 8) // 2)
        tft.text(name, tx, 98, fg, bg)
    tft.fill_rect(0, 208, tft.width, 32, NEGRO)
    tft.draw_rect(0, 0, tft.width, tft.height, BLANCO)
    tft.text("TEST {} SPI{}".format(
        tft.color_mode_label(), 3 if tft.spi_mode3 else 0
    ), 16, 220, BLANCO, NEGRO)


def draw_crosshair(tft, bx, by, size):
    cx = bx + size // 2
    cy = by + size // 2
    tft.hline(bx + 2, cy, size - 4, BORDE)
    tft.vline(cx, by + 2, size - 4, BORDE)


def draw_dashboard_frame(tft, joys, keypad):
    """Dibuja el marco estatico de las 3 columnas, cabecera y pie."""
    tft.fill(FONDO)

    # Cabecera (y=0..23)
    tft.fill_rect(0, 0, 320, 24, TARJETA)
    tft.hline(0, 24, 320, NARANJA)
    tft.text("TEST MANDO {}".format(tft.color_mode_label()), 6, 8, BLANCO, TARJETA)
    for idx, col in enumerate((ROJO, VERDE, AZUL, BLANCO)):
        sx = 258 + idx * 14
        tft.fill_rect(sx, 6, 10, 12, col)
        tft.draw_rect(sx, 6, 10, 12, BORDE)

    # Columnas Joystick 1 y 2
    col_specs = ((4, "JOY 1 IZQ"), (108, "JOY 2 DER"))
    for idx, (cx, title) in enumerate(col_specs):
        tft.fill_rect(cx, 27, 100, 187, TARJETA)
        tft.draw_rect(cx, 27, 100, 187, BORDE)
        tft.text(title, cx + 14, 32, CIAN, TARJETA)
        bx = JOY_BOX_XS[idx]
        tft.fill_rect(bx, JOY_BOX_Y, JOY_BOX_S, JOY_BOX_S, NEGRO)
        tft.draw_rect(bx, JOY_BOX_Y, JOY_BOX_S, JOY_BOX_S, BORDE)
        draw_crosshair(tft, bx, JOY_BOX_Y, JOY_BOX_S)
        joys[idx].prev_dot = None
        joys[idx].last_text_sig = None

    # Columna 3: Teclado 5 botones
    tft.fill_rect(212, 27, 104, 187, TARJETA)
    tft.draw_rect(212, 27, 104, 187, BORDE)
    tft.text("TECLADO 5B", 224, 32, CIAN, TARJETA)
    for idx, btn in enumerate(keypad):
        draw_key_card(tft, idx, btn)

    # Pie (y=216..239)
    tft.hline(0, 215, 320, NARANJA)
    tft.fill_rect(0, 216, 320, 24, TARJETA)


def update_joystick_widget(tft, idx, joy):
    """Actualiza solo el punto movil y las lineas de texto que cambiaron."""
    bx = JOY_BOX_XS[idx]
    by = JOY_BOX_Y
    margin = DOT_R + 2
    usable = JOY_BOX_S - 2 * margin
    dx = bx + margin + int((joy.x * usable) // 4095)
    dy = by + margin + int((joy.y * usable) // 4095)
    dot_col = AMARILLO if joy.sw.stable else CIAN

    if joy.prev_dot != (dx, dy) or joy.prev_dot_color != dot_col:
        if joy.prev_dot is not None:
            ox, oy = joy.prev_dot
            tft.fill_rect(ox - DOT_R, oy - DOT_R, DOT_R * 2 + 1, DOT_R * 2 + 1, NEGRO)
            draw_crosshair(tft, bx, by, JOY_BOX_S)
        tft.fill_circle(dx, dy, DOT_R, dot_col)
        joy.prev_dot = (dx, dy)
        joy.prev_dot_color = dot_col

    sig = (
        joy.x,
        joy.y,
        joy.sw.stable,
        joy.sw.clicks,
        joy.x_ok(),
        joy.y_ok(),
        joy.sw.tested,
    )
    if sig == joy.last_text_sig:
        return
    joy.last_text_sig = sig

    tx = 10 if idx == 0 else 114
    d_str = joy.dir_char()
    tft.text("X{}:{:4d} {:<2}".format(joy.gpio_x, joy.x, d_str[0]), tx, 122, BLANCO, TARJETA)
    tft.text("Y{}:{:4d} {:<2}".format(joy.gpio_y, joy.y, d_str[-1]), tx, 134, BLANCO, TARJETA)

    sw_bg = VERDE if joy.sw.stable else FONDO
    sw_fg = NEGRO if joy.sw.stable else GRIS
    tft.fill_rect(tx - 2, 148, 92, 14, sw_bg)
    tft.draw_rect(tx - 2, 148, 92, 14, VERDE if joy.sw.stable else BORDE)
    tft.text("SW{}: {:<3}".format(joy.sw.gpio, "ON" if joy.sw.stable else "OFF"), tx + 2, 151, sw_fg, sw_bg)

    tft.text("Clicks:{:<3}".format(joy.sw.clicks), tx, 168, AMARILLO, TARJETA)
    chk = "X:{} Y:{} S:{}".format(
        "+" if joy.x_ok() else ".",
        "+" if joy.y_ok() else ".",
        "+" if joy.sw.tested else ".",
    )
    all_joy_ok = joy.x_ok() and joy.y_ok() and joy.sw.tested
    tft.text(chk, tx, 184, VERDE if all_joy_ok else GRIS, TARJETA)
    tft.text("Mueve + clic", tx - 2, 198, GRIS, TARJETA)


def draw_key_card(tft, idx, btn):
    """Dibuja una tarjeta individual del teclado de 5 botones."""
    y = KEY_CARDS_Y0 + idx * KEY_CARDS_DY
    bg = btn.color if btn.stable else FONDO
    fg = NEGRO if btn.stable else BLANCO
    tft.fill_rect(KEY_CARDS_X, y, KEY_CARDS_W, KEY_CARDS_H, bg)
    tft.draw_rect(KEY_CARDS_X, y, KEY_CARDS_W, KEY_CARDS_H, btn.color)
    tft.text("{} D{:<2}".format(btn.code, btn.gpio), KEY_CARDS_X + 5, y + 4, fg, bg)
    cnt_txt = "[{:d}]".format(btn.clicks)
    if btn.tested and not btn.stable:
        cnt_txt += "*"
    tft.text(cnt_txt, KEY_CARDS_X + 5, y + 16, fg if btn.stable else GRIS, bg)


def compute_progress(joys, keypad):
    done = 0
    for joy in joys:
        done += int(joy.x_ok()) + int(joy.y_ok()) + int(joy.sw.tested)
    for btn in keypad:
        done += int(btn.tested)
    return done, 11


def update_footer(tft, msg, done, total):
    all_ok = (done >= total)
    bg = VERDE if all_ok else TARJETA
    fg = NEGRO if all_ok else BLANCO
    tft.fill_rect(0, 216, 320, 24, bg)
    status = "11/11 TODO PROBADO OK!" if all_ok else msg
    tft.text("{:<28} {:2d}/{:2d}".format(status[:28], done, total), 6, 224, fg, bg)


# =====================================================================
# 5. DIAGNOSTICO INICIAL Y CONSOLA SERIAL NO BLOQUEANTE
# =====================================================================
def print_pin_help():
    print("\n=== TEST MANDO ESP-WROOM-32 ===")
    print("TFT : SCK=D18, MOSI=D23, DC=D2, CS=D5 (RESET/LED=3V3)")
    print("JOY1: VRx=D32, VRy=D33, SW=D25")
    print("JOY2: VRx=D34, VRy=D35, SW=D26")
    print("KEYS: B1(Rojo)=D17, B2(Ama1)=D27, B3(Ama2)=D16, B4(Ama3)=D14, B5(Verde)=D13")
    print("Comandos Serial: [m] ciclar 4 modos color (M0..M3) | [p] SPI Mode 0/3 | [r] rotar 180 | [t] test color | [z] reset | [h] ayuda")
    print("Atajos fisicos (0.5s): SW1+SW2 rotar | B1+B5 ciclar los 4 modos de color (M0..M3)\n")


def run_startup_electrical_check(joys, keypad):
    print("--- Chequeo electrico inicial ---")
    for joy in joys:
        print("  {} -> X(D{}): {} | Y(D{}): {} | SW(D{}): {}".format(
            joy.name, joy.gpio_x, joy.x, joy.gpio_y, joy.y,
            joy.sw.gpio, "LOW(pulsado)" if joy.sw.stable else "HIGH(libre)"
        ))
        if joy.x < ADC_STICK_MIN_WARN or joy.x > ADC_STICK_MAX_WARN:
            print("  [!] Aviso: {} VRx(D{}) en extremo ({}). Revisa 3V3/GND/cable.".format(
                joy.name, joy.gpio_x, joy.x))
        if joy.y < ADC_STICK_MIN_WARN or joy.y > ADC_STICK_MAX_WARN:
            print("  [!] Aviso: {} VRy(D{}) en extremo ({}). Revisa 3V3/GND/cable.".format(
                joy.name, joy.gpio_y, joy.y))
        if joy.sw.stable:
            print("  [!] Aviso: {} SW(D{}) inicia en LOW sin pulsar.".format(joy.name, joy.sw.gpio))

    for btn in keypad:
        if btn.stable:
            print("  [!] Aviso: {} {}(D{}) inicia en LOW sin pulsar.".format(
                btn.code, btn.label, btn.gpio))
    print("---------------------------------")


def setup_hardware():
    spi = create_spi()
    tft = TFTDisplay(
        spi,
        dc=Pin(PIN_TFT_DC, Pin.OUT, value=0),
        cs=Pin(PIN_TFT_CS, Pin.OUT, value=1),
        width=320,
        height=240,
    )
    sw1 = DebouncedButton('SW1', 'J1_SW', PIN_J1_SW, AMARILLO)
    sw2 = DebouncedButton('SW2', 'J2_SW', PIN_J2_SW, AMARILLO)
    joys = (
        JoystickState('JOY1', PIN_J1_VRX, PIN_J1_VRY, sw1, inv_x=J1_INV_X, inv_y=J1_INV_Y),
        JoystickState('JOY2', PIN_J2_VRX, PIN_J2_VRY, sw2, inv_x=J2_INV_X, inv_y=J2_INV_Y),
    )
    keypad = tuple(
        DebouncedButton(code, label, gpio, color565(*rgb))
        for code, label, gpio, rgb in KEYPAD_DEFS
    )
    return tft, joys, keypad


def poll_serial_command(poller):
    if poller is None:
        return None
    events = poller.poll(0)
    if not events:
        return None
    ch = sys.stdin.read(1)
    if not ch:
        return None
    ch = ch.strip().lower()
    return ch if ch else None


def main():
    tft, joys, keypad = setup_hardware()
    print_pin_help()
    run_startup_electrical_check(joys, keypad)

    run_color_test(tft)
    utime.sleep_ms(1400)
    draw_dashboard_frame(tft, joys, keypad)

    poller = None
    try:
        poller = select.poll()
        poller.register(sys.stdin, select.POLLIN)
    except Exception:
        poller = None

    last_msg = "Mueve ejes y pulsa 7 btns"
    last_footer_sig = None
    last_telemetry_ms = utime.ticks_ms()
    combo_rot_t0 = None
    combo_rot_done = False
    combo_inv_t0 = None
    combo_inv_done = False
    celebrated = False

    while True:
        now = utime.ticks_ms()
        event_happened = False

        # 1. Leer joysticks + SW
        for idx, joy in enumerate(joys):
            joy.read()
            ev = joy.sw.update(now)
            if ev == 'PRESSED':
                last_msg = "J{} SW(D{}) clic #{}".format(idx + 1, joy.sw.gpio, joy.sw.clicks)
                print("[EVENTO] J{} SW (D{}) PRESIONADO (clicks={})".format(
                    idx + 1, joy.sw.gpio, joy.sw.clicks))
                event_happened = True
            update_joystick_widget(tft, idx, joy)

        # 2. Leer teclado de 5 botones
        for idx, btn in enumerate(keypad):
            ev = btn.update(now)
            if ev is not None:
                draw_key_card(tft, idx, btn)
                if ev == 'PRESSED':
                    last_msg = "{} {}(D{}) clic #{}".format(btn.code, btn.label, btn.gpio, btn.clicks)
                    print("[EVENTO] {} {} (D{}) PRESIONADO (clicks={})".format(
                        btn.code, btn.label, btn.gpio, btn.clicks))
                event_happened = True

        # 3. Atajos fisicos sostenidos (500 ms) para ajustar pantalla sin PC
        if joys[0].sw.stable and joys[1].sw.stable:
            if combo_rot_t0 is None:
                combo_rot_t0 = now
            elif not combo_rot_done and utime.ticks_diff(now, combo_rot_t0) >= HOLD_COMBO_MS:
                tft.madctl_base = 0xA0 if tft.madctl_base == 0x60 else 0x60
                tft.apply_mode()
                draw_dashboard_frame(tft, joys, keypad)
                last_msg = "Rotacion -> 0x{:02X}".format(tft.madctl_base)
                last_footer_sig = None
                combo_rot_done = True
                print("[AJUSTE] Rotacion pantalla: 0x{:02X}".format(tft.madctl_base))
        else:
            combo_rot_t0 = None
            combo_rot_done = False

        if keypad[0].stable and keypad[4].stable:
            if combo_inv_t0 is None:
                combo_inv_t0 = now
            elif not combo_inv_done and utime.ticks_diff(now, combo_inv_t0) >= HOLD_COMBO_MS:
                lbl = tft.set_color_mode(tft.color_mode_idx + 1)
                draw_dashboard_frame(tft, joys, keypad)
                last_msg = "Color -> {}".format(lbl)
                last_footer_sig = None
                combo_inv_done = True
                madctl = (tft.madctl_base | 0x08) if tft.bgr else (tft.madctl_base & ~0x08)
                print("[AJUSTE] Modo color {} (MADCTL=0x{:02X}, INVON={})".format(lbl, madctl, tft.invon))
        else:
            combo_inv_t0 = None
            combo_inv_done = False

        # 4. Comandos por consola Serial
        cmd = poll_serial_command(poller)
        if cmd == 'r':
            tft.madctl_base = 0xA0 if tft.madctl_base == 0x60 else 0x60
            tft.apply_mode()
            draw_dashboard_frame(tft, joys, keypad)
            last_msg = "Rotacion -> 0x{:02X}".format(tft.madctl_base)
            last_footer_sig = None
            print("[CMD] Rotacion -> 0x{:02X}".format(tft.madctl_base))
        elif cmd == 'm':
            lbl = tft.set_color_mode(tft.color_mode_idx + 1)
            draw_dashboard_frame(tft, joys, keypad)
            last_msg = "Color -> {}".format(lbl)
            last_footer_sig = None
            madctl = (tft.madctl_base | 0x08) if tft.bgr else (tft.madctl_base & ~0x08)
            print("[CMD] Modo color {} (MADCTL=0x{:02X}, INVON={})".format(lbl, madctl, tft.invon))
        elif cmd == 'p':
            tft.reinit_spi(not tft.spi_mode3)
            draw_dashboard_frame(tft, joys, keypad)
            last_msg = "SPI Mode -> {}".format(3 if tft.spi_mode3 else 0)
            last_footer_sig = None
            print("[CMD] SPI Mode ->", "3 (pol=1,pha=1)" if tft.spi_mode3 else "0 (pol=0,pha=0)")
        elif cmd == 'i':
            tft.invon = not tft.invon
            tft.color_mode_idx = (2 if tft.invon else 0) + (1 if tft.bgr else 0)
            tft.apply_mode()
            draw_dashboard_frame(tft, joys, keypad)
            last_msg = "Color -> {}".format(tft.color_mode_label())
            last_footer_sig = None
            print("[CMD] Modo color ->", tft.color_mode_label())
        elif cmd == 'c':
            tft.bgr = not tft.bgr
            tft.color_mode_idx = (2 if tft.invon else 0) + (1 if tft.bgr else 0)
            tft.apply_mode()
            draw_dashboard_frame(tft, joys, keypad)
            last_msg = "Color -> {}".format(tft.color_mode_label())
            last_footer_sig = None
            print("[CMD] Modo color ->", tft.color_mode_label())
        elif cmd == 't':
            run_color_test(tft)
            utime.sleep_ms(1400)
            draw_dashboard_frame(tft, joys, keypad)
            last_footer_sig = None
        elif cmd == 'z':
            for joy in joys:
                joy.reset_stats()
            for idx, btn in enumerate(keypad):
                btn.clicks = 0
                btn.tested = btn.stable
                draw_key_card(tft, idx, btn)
            celebrated = False
            last_msg = "Contadores reiniciados"
            last_footer_sig = None
            print("[CMD] Contadores y checklist reiniciados (0/11).")
        elif cmd == 'h':
            print_pin_help()

        # 5. Actualizar barra inferior y checklist 11/11
        done, total = compute_progress(joys, keypad)
        footer_sig = (last_msg, done, total)
        if event_happened or footer_sig != last_footer_sig:
            update_footer(tft, last_msg, done, total)
            last_footer_sig = footer_sig
        if done >= total and not celebrated:
            celebrated = True
            print("[OK] CHECKLIST 11/11 COMPLETADO: Pantalla, 2 Joysticks, 2 SW y 5 Botones verificados.")

        # 6. Telemetria periodica por consola (cada 1 s)
        if utime.ticks_diff(now, last_telemetry_ms) >= TELEMETRY_MS:
            last_telemetry_ms = now
            btns_str = "".join("1" if b.stable else "0" for b in keypad)
            print("J1(X32={:4d},Y33={:4d},SW={}) | J2(X34={:4d},Y35={:4d},SW={}) | K[B1..B5]={} | {}/{}".format(
                joys[0].x, joys[0].y, 1 if joys[0].sw.stable else 0,
                joys[1].x, joys[1].y, 1 if joys[1].sw.stable else 0,
                btns_str, done, total
            ))

        utime.sleep_ms(LOOP_PERIOD_MS)


if __name__ == '__main__':
    main()
