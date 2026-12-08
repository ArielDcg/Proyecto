"""Interfaz HMI local para el mando ESP-WROOM-32 del brazo 4-DOF (sin Wi-Fi).

Incluye Menu Principal y 3 interfaces operativas:
  1. Calibracion (ceros M1..M4, cero global, Home Cero y Home Operativo)
  2. Movimiento Angular (Q1..Q4 con 2 joysticks)
  3. Movimiento Cartesiano (X, Y, Z, Phi/Q4 con diagrama cinematico 2D en vivo)

Recicla configuracion de mando_config.py y cinematica de kinematic.py, con
fallback embebido para poder ejecutarse directo con F5 desde Thonny.
"""

import math
import utime
import framebuf
import ustruct as struct
from machine import Pin, ADC, SPI
from micropython import const

try:
    import mando_config as cfg
except ImportError:
    cfg = None

try:
    from kinematic import Kinematic
except ImportError:
    Kinematic = None


# =====================================================================
# 1. CONFIGURACION DE HARDWARE (DESDE mando_config.py CON FALLBACK)
# =====================================================================
TFT_SPI_ID   = getattr(cfg, 'TFT_SPI_ID', 2)
TFT_BAUDRATE = getattr(cfg, 'TFT_BAUDRATE', 20000000)
TFT_POLARITY = getattr(cfg, 'TFT_POLARITY', 0)
TFT_PHASE    = getattr(cfg, 'TFT_PHASE', 0)
TFT_SCK      = getattr(cfg, 'TFT_SCK', 18)
TFT_MOSI     = getattr(cfg, 'TFT_MOSI', 23)
TFT_DC       = getattr(cfg, 'TFT_DC', 2)
TFT_CS       = getattr(cfg, 'TFT_CS', 5)
TFT_MISO_FB  = 19
TFT_WIDTH    = getattr(cfg, 'TFT_WIDTH', 320)
TFT_HEIGHT   = getattr(cfg, 'TFT_HEIGHT', 240)
TFT_MADCTL   = getattr(cfg, 'TFT_MADCTL', 0xA0)
TFT_INVON    = getattr(cfg, 'TFT_INVON', False)

J1_VRX   = getattr(cfg, 'J1_VRX', 32)
J1_VRY   = getattr(cfg, 'J1_VRY', 33)
J1_SW    = getattr(cfg, 'J1_SW', 25)
J1_INV_X = getattr(cfg, 'J1_INV_X', True)
J1_INV_Y = getattr(cfg, 'J1_INV_Y', True)

J2_VRX   = getattr(cfg, 'J2_VRX', 34)
J2_VRY   = getattr(cfg, 'J2_VRY', 35)
J2_SW    = getattr(cfg, 'J2_SW', 26)
J2_INV_X = getattr(cfg, 'J2_INV_X', False)
J2_INV_Y = getattr(cfg, 'J2_INV_Y', False)

KEY_B1_ROJO  = getattr(cfg, 'KEY_B1_ROJO', 17)
KEY_B2_AMA1  = getattr(cfg, 'KEY_B2_AMA1', 27)
KEY_B3_AMA2  = getattr(cfg, 'KEY_B3_AMA2', 16)
KEY_B4_AMA3  = getattr(cfg, 'KEY_B4_AMA3', 14)
KEY_B5_VERDE = getattr(cfg, 'KEY_B5_VERDE', 13)
DEBOUNCE_MS  = getattr(cfg, 'DEBOUNCE_MS', 35)

# Parametros fisicos del brazo 4-DOF (identicos a main.py / Reto 3)
ARM_L1, ARM_L2, ARM_L3, ARM_L4 = 132.0, 304.3, 218.0, 103.0 + 60.0
ARM_W1, ARM_W2, ARM_W3, ARM_W4 = 4.75, -27.0, -30.0, -3.0

MIN_DEG = (-175.0, -3.0, -160.0, -100.0)
MAX_DEG = (175.0, 135.0, 160.0, 100.0)
HOME_OP_DEG   = (-90.0, 90.0, -90.0, 90.0)
HOME_ZERO_DEG = (0.0, 0.0, 0.0, 0.0)

MULTS = (1, 2, 5, 10)


# =====================================================================
# 2. FALLBACK CINEMATICO (POR SI SE EJECUTA SOLO mando_main.py EN THONNY)
# =====================================================================
if Kinematic is None:
    def _mat_mul(A, B):
        rows_A = len(A)
        cols_A = len(A[0])
        cols_B = len(B[0])
        C = [[0.0] * cols_B for _ in range(rows_A)]
        for i in range(rows_A):
            for k in range(cols_A):
                aik = A[i][k]
                if aik != 0.0:
                    for j in range(cols_B):
                        C[i][j] += aik * B[k][j]
        return C

    class Kinematic:
        """Cinematica directa e inversa 4-DOF equivalente a kinematic.py."""

        def __init__(self, l1, l2, l3, w1, w2, w3, l4, w4):
            self.l1, self.l2, self.l3, self.l4 = float(l1), float(l2), float(l3), float(l4)
            self.w1, self.w2, self.w3, self.w4 = float(w1), float(w2), float(w3), float(w4)

        def pos2Angle_abs(self, x, y, z, theta4_in=0.0, elbowUp=True):
            W = self.w2 + self.w3 + self.w4
            r_xy_sq = (x * x) + (y * y)
            if r_xy_sq < (W * W):
                return False, 0.0, 0.0, 0.0
            raiz_w = math.sqrt(r_xy_sq - (W * W))
            t1 = math.atan2(y, x) + math.atan2(W, raiz_w)
            zRel = z - self.l1
            R = (x * math.cos(t1)) + (y * math.sin(t1)) - self.w1
            theta4_rad = math.radians(theta4_in)
            L_virt = math.sqrt((self.l3 ** 2) + (self.l4 ** 2) + (2.0 * self.l3 * self.l4 * math.cos(theta4_rad)))
            D = ((R ** 2) + (zRel ** 2) - (self.l2 ** 2) - (L_virt ** 2)) / (2.0 * self.l2 * L_virt)
            if abs(D) > 1.0:
                return False, 0.0, 0.0, 0.0
            elbowSign = -1.0 if elbowUp else 1.0
            gamma = math.atan2(elbowSign * math.sqrt(1.0 - (D * D)), D)
            beta = math.atan2(self.l4 * math.sin(theta4_rad), self.l3 + self.l4 * math.cos(theta4_rad))
            t3 = gamma - beta
            t2 = math.atan2(zRel, R) - math.atan2(L_virt * math.sin(gamma), self.l2 + L_virt * math.cos(gamma))
            return True, math.degrees(t1), math.degrees(t2), math.degrees(t3)

        def pos2Angle_relative(self, x, y, z, phi_val, elbowUp=True):
            W = self.w2 + self.w3 + self.w4
            r_xy_sq = (x * x) + (y * y)
            if r_xy_sq < (W * W):
                return False, 0.0, 0.0, 0.0, 0.0
            raiz_w = math.sqrt(r_xy_sq - (W * W))
            t1 = math.atan2(y, x) + math.atan2(W, raiz_w)
            zRel = z - self.l1
            R = (x * math.cos(t1)) + (y * math.sin(t1)) - self.w1
            phi_rad = math.radians(phi_val)
            Rj = R - self.l4 * math.cos(phi_rad)
            zj = zRel - self.l4 * math.sin(phi_rad)
            D = ((Rj ** 2) + (zj ** 2) - (self.l2 ** 2) - (self.l3 ** 2)) / (2.0 * self.l2 * self.l3)
            if abs(D) > 1.0:
                return False, 0.0, 0.0, 0.0, 0.0
            elbowSign = -1.0 if elbowUp else 1.0
            t3 = math.atan2(elbowSign * math.sqrt(1.0 - (D * D)), D)
            t2 = math.atan2(zj, Rj) - math.atan2(self.l3 * math.sin(t3), self.l2 + self.l3 * math.cos(t3))
            t4_rad = phi_rad - (t2 + t3)
            th4_deg = math.degrees(math.atan2(math.sin(t4_rad), math.cos(t4_rad)))
            return True, math.degrees(t1), math.degrees(t2), math.degrees(t3), th4_deg

        def getDH(self, theta, alpha, d, a):
            ct, st = math.cos(theta), math.sin(theta)
            ca, sa = math.cos(alpha), math.sin(alpha)
            return [
                [ct, -ca * st, sa * st, a * ct],
                [st, ca * ct, -sa * ct, a * st],
                [0.0, sa, ca, d],
                [0.0, 0.0, 0.0, 1.0],
            ]

        def angle2Pos(self, theta1, theta2, theta3, theta4_val):
            t1, t2, t3, t4 = map(math.radians, (theta1, theta2, theta3, theta4_val))
            m1 = self.getDH(t1, math.pi / 2.0, self.l1, self.w1)
            m2 = self.getDH(t2, 0.0, self.w2, self.l2)
            m3 = self.getDH(t3, 0.0, self.w3, self.l3)
            m4 = self.getDH(t4, 0.0, self.w4, self.l4)
            return _mat_mul(_mat_mul(_mat_mul(m1, m2), m3), m4)


# =====================================================================
# 3. DRIVER TFT 320x240 (CALIBRADO EN MODO M0:OFF+RGB, CS=D5)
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
    """Convierte RGB888 a RGB565 estandar (modo M0:OFF+RGB)."""
    return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)


NEGRO      = color565(0, 0, 0)
FONDO      = color565(20, 24, 34)
PANEL      = color565(32, 38, 52)
GRIS       = color565(56, 64, 80)
GRIS_CLARO = color565(135, 145, 165)
BLANCO     = color565(255, 255, 255)
ROJO       = color565(235, 45, 45)
VERDE      = color565(35, 200, 80)
AZUL       = color565(45, 130, 255)
AMARILLO   = color565(250, 210, 25)
CIAN       = color565(35, 220, 235)
NARANJA    = color565(255, 140, 20)


class MandoTFT:
    """Driver SPI ligero con primitivas geometricas y framebuf RGB565."""

    def __init__(self, spi, dc, cs, width=TFT_WIDTH, height=TFT_HEIGHT):
        self.spi = spi
        self.dc = dc
        self.cs = cs
        self.width = int(width)
        self.height = int(height)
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
        # Espera de estabilizacion en encendido en frio (RESET esta puenteado a 3.3V)
        if self.cs:
            self.cs.on()
        utime.sleep_ms(150)
        self.write_cmd(CMD_SWRESET)
        utime.sleep_ms(150)
        self.write_cmd(CMD_SLPOUT)
        utime.sleep_ms(150)
        self.write_cmd(CMD_COLMOD)
        self.write_data(bytearray([0x55]))
        utime.sleep_ms(10)
        self.write_cmd(CMD_MADCTL)
        self.write_data(bytearray([TFT_MADCTL & 0xFF]))
        self.write_cmd(CMD_INVON if TFT_INVON else CMD_INVOFF)
        self.write_cmd(CMD_NORON)
        utime.sleep_ms(10)
        self.write_cmd(CMD_DISPON)
        utime.sleep_ms(120)

    def set_window(self, x0, y0, x1, y1):
        self.write_cmd(CMD_CASET)
        self.write_data(struct.pack(">HH", x0, x1))
        self.write_cmd(CMD_RASET)
        self.write_data(struct.pack(">HH", y0, y1))
        self.write_cmd(CMD_RAMWR)

    def fill(self, color):
        self.fill_rect(0, 0, self.width, self.height, color)

    def fill_rect(self, x, y, w, h, color):
        x, y, w, h = int(x), int(y), int(w), int(h)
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
        px = struct.pack(">H", color)
        chunk_h = min(h, max(1, 512 // w))
        chunk = px * (w * chunk_h)
        if self.cs:
            self.cs.off()
        self.dc.on()
        rem = h
        while rem >= chunk_h:
            self.spi.write(chunk)
            rem -= chunk_h
        if rem > 0:
            self.spi.write(px * (w * rem))
        if self.cs:
            self.cs.on()

    def pixel(self, x, y, color):
        x, y = int(x), int(y)
        if x < 0 or x >= self.width or y < 0 or y >= self.height:
            return
        self.set_window(x, y, x, y)
        if self.cs:
            self.cs.off()
        self.dc.on()
        self.spi.write(struct.pack(">H", color))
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

    def line(self, x0, y0, x1, y1, color, thickness=1):
        """Segmento rapido por tramos horizontales/verticales (Bresenham agrupado)."""
        x0, y0 = int(round(x0)), int(round(y0))
        x1, y1 = int(round(x1)), int(round(y1))
        thickness = max(1, int(thickness))
        half = thickness // 2
        if y0 == y1:
            self.fill_rect(min(x0, x1), y0 - half, abs(x1 - x0) + 1, thickness, color)
            return
        if x0 == x1:
            self.fill_rect(x0 - half, min(y0, y1), thickness, abs(y1 - y0) + 1, color)
            return

        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1

        if dx >= dy:
            # Agrupar pixeles consecutivos sobre la misma fila Y -> pocos fill_rect
            err = dx - dy
            run_x = x0
            cur_y = y0
            while True:
                if x0 == x1 and y0 == y1:
                    self.fill_rect(min(run_x, x0), cur_y - half, abs(x0 - run_x) + 1, thickness, color)
                    break
                e2 = 2 * err
                nx, ny = x0, y0
                if e2 > -dy:
                    err -= dy
                    nx += sx
                if e2 < dx:
                    err += dx
                    ny += sy
                if ny != cur_y:
                    self.fill_rect(min(run_x, x0), cur_y - half, abs(x0 - run_x) + 1, thickness, color)
                    run_x = nx
                    cur_y = ny
                x0, y0 = nx, ny
        else:
            # Agrupar pixeles consecutivos sobre la misma columna X -> pocos fill_rect
            err = dy - dx
            cur_x = x0
            run_y = y0
            while True:
                if x0 == x1 and y0 == y1:
                    self.fill_rect(cur_x - half, min(run_y, y0), thickness, abs(y0 - run_y) + 1, color)
                    break
                e2 = 2 * err
                nx, ny = x0, y0
                if e2 > -dx:
                    err -= dx
                    ny += sy
                if e2 < dy:
                    err += dy
                    nx += sx
                if nx != cur_x:
                    self.fill_rect(cur_x - half, min(run_y, y0), thickness, abs(y0 - run_y) + 1, color)
                    cur_x = nx
                    run_y = ny
                x0, y0 = nx, ny

    def draw_circle(self, x0, y0, r, color):
        x0, y0, r = int(x0), int(y0), int(r)
        if r < 0:
            return
        f, ddf_x, ddf_y = 1 - r, 1, -2 * r
        x, y = 0, r
        self.pixel(x0, y0 + r, color)
        self.pixel(x0, y0 - r, color)
        self.pixel(x0 + r, y0, color)
        self.pixel(x0 - r, y0, color)
        while x < y:
            if f >= 0:
                y -= 1
                ddf_y += 2
                f += ddf_y
            x += 1
            ddf_x += 2
            f += ddf_x
            self.pixel(x0 + x, y0 + y, color)
            self.pixel(x0 - x, y0 + y, color)
            self.pixel(x0 + x, y0 - y, color)
            self.pixel(x0 - x, y0 - y, color)
            self.pixel(x0 + y, y0 + x, color)
            self.pixel(x0 - y, y0 + x, color)
            self.pixel(x0 + y, y0 - x, color)
            self.pixel(x0 - y, y0 - x, color)

    def fill_circle(self, x0, y0, r, color):
        x0, y0, r = int(x0), int(y0), int(r)
        if r < 0:
            return
        if r <= 1:
            self.fill_rect(x0 - r, y0 - r, 2 * r + 1, 2 * r + 1, color)
            return
        if r <= 4:
            # Cruz de 2 rectangulos: aspecto circular con 9x menos transacciones SPI
            self.fill_rect(x0 - r + 1, y0 - r, 2 * r - 1, 2 * r + 1, color)
            self.fill_rect(x0 - r, y0 - r + 1, 2 * r + 1, 2 * r - 1, color)
            return
        self.vline(x0, y0 - r, 2 * r + 1, color)
        f, ddf_x, ddf_y = 1 - r, 1, -2 * r
        x, y = 0, r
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
        x, y = int(x), int(y)
        if not string or x < 0 or y < 0 or x >= self.width or y >= self.height:
            return
        max_chars = (self.width - x) // 8
        if max_chars <= 0 or y + 8 > self.height:
            return
        string = string[:max_chars]
        w, h = len(string) * 8, 8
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
# 4. ENTRADAS FISICAS (2 JOYSTICKS + 5 BOTONES, SOLO PULSACION SIMPLE)
# =====================================================================
def create_spi():
    try:
        return SPI(
            TFT_SPI_ID, baudrate=TFT_BAUDRATE, polarity=TFT_POLARITY, phase=TFT_PHASE,
            sck=Pin(TFT_SCK), mosi=Pin(TFT_MOSI),
        )
    except TypeError:
        return SPI(
            TFT_SPI_ID, baudrate=TFT_BAUDRATE, polarity=TFT_POLARITY, phase=TFT_PHASE,
            sck=Pin(TFT_SCK), mosi=Pin(TFT_MOSI), miso=Pin(TFT_MISO_FB),
        )


def make_adc(gpio):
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
    total = 0
    for _ in range(samples):
        if hasattr(adc, 'read'):
            total += adc.read()
        else:
            total += adc.read_u16() >> 4
    val = total // samples
    return 0 if val < 0 else (4095 if val > 4095 else val)


class ButtonInput:
    """Boton con pull-up y antirrebote de flanco unico (sin doble clic)."""

    def __init__(self, name, gpio):
        self.name = name
        self.pin = Pin(int(gpio), Pin.IN, Pin.PULL_UP)
        now = utime.ticks_ms()
        self.raw = (self.pin.value() == 0)
        self.stable = self.raw
        self.last_chg = now

    def poll_pressed(self, now):
        cur = (self.pin.value() == 0)
        if cur != self.raw:
            self.raw = cur
            self.last_chg = now
        if utime.ticks_diff(now, self.last_chg) >= DEBOUNCE_MS and cur != self.stable:
            self.stable = cur
            return cur
        return False


class DualJoystickInput:
    """Lectura de 2 joysticks HW-504 con zona muerta y 2 niveles de velocidad."""

    DEAD_LOW   = 1450
    DEAD_HIGH  = 2650
    FAST_LOW   = 450
    FAST_HIGH  = 3650

    def __init__(self):
        self.j1_x_adc = make_adc(J1_VRX)
        self.j1_y_adc = make_adc(J1_VRY)
        self.j2_x_adc = make_adc(J2_VRX)
        self.j2_y_adc = make_adc(J2_VRY)
        self.j1_x = 2048
        self.j1_y = 2048
        self.j2_x = 2048
        self.j2_y = 2048
        self._nav_last_ms = 0

    def read(self):
        rx1, ry1 = read_adc_avg(self.j1_x_adc), read_adc_avg(self.j1_y_adc)
        rx2, ry2 = read_adc_avg(self.j2_x_adc), read_adc_avg(self.j2_y_adc)
        self.j1_x = (4095 - rx1) if J1_INV_X else rx1
        self.j1_y = (4095 - ry1) if J1_INV_Y else ry1
        self.j2_x = (4095 - rx2) if J2_INV_X else rx2
        self.j2_y = (4095 - ry2) if J2_INV_Y else ry2

    @classmethod
    def level_x(cls, val):
        """Izquierda (-1/-2) | Centro (0) | Derecha (+1/+2)."""
        if val > cls.FAST_HIGH:
            return 2
        if val > cls.DEAD_HIGH:
            return 1
        if val < cls.FAST_LOW:
            return -2
        if val < cls.DEAD_LOW:
            return -1
        return 0

    @classmethod
    def level_y_up_pos(cls, val):
        """Arriba (+1/+2) | Centro (0) | Abajo (-1/-2)."""
        if val < cls.FAST_LOW:
            return 2
        if val < cls.DEAD_LOW:
            return 1
        if val > cls.FAST_HIGH:
            return -2
        if val > cls.DEAD_HIGH:
            return -1
        return 0

    def nav_step_y(self, now, period_ms=220):
        """Navegacion vertical para menus (-1=Arriba, +1=Abajo, 0=Quieto)."""
        d1 = self.level_y_up_pos(self.j1_y)
        d2 = self.level_y_up_pos(self.j2_y)
        d = d1 if d1 != 0 else d2
        if d == 0:
            self._nav_last_ms = 0
            return 0
        if self._nav_last_ms == 0 or utime.ticks_diff(now, self._nav_last_ms) >= period_ms:
            self._nav_last_ms = now
            return -1 if d > 0 else 1
        return 0


# =====================================================================
# 5. PUENTE DESACOPLADO DE COMANDOS ESTILO Reto 3 (SIN WI-FI AUN)
# =====================================================================
class CommandBridge:
    """Emite comandos compatibles con Reto 3 (Serial ahora, Wi-Fi despues)."""

    def __init__(self, transport=None):
        self._transport = transport
        self.last_cmd = "-"

    def set_transport(self, callback=None):
        self._transport = callback

    def emit(self, cmd_str):
        self.last_cmd = cmd_str
        print("[CMD] " + cmd_str)
        if self._transport is not None:
            self._transport(cmd_str)


# =====================================================================
# 6. VISTAS GRAFICAS 320x240 (MENU + 3 INTERFACES, CERO PARPADEO)
# =====================================================================
class MandoView:
    """Renderiza Menu Principal, Calibracion, Mov. Angular y Mov. Cartesiano."""

    MAIN_ITEMS = (
        "1. Calibracion (Ceros / Home)",
        "2. Movimiento Angular (Q1-Q4)",
        "3. Movimiento Cartesiano (XYZ)",
    )

    CAL_ITEMS = (
        "1. Cero M1 Base      [Z1]",
        "2. Cero M2 Hombro    [Z2]",
        "3. Cero M3 Codo      [Z3]",
        "4. Cero M4 Muneca    [Z4]",
        "5. Cero Global M1-4  [Z*]",
        "6. Home Cero (0 deg) [HZ]",
        "7. Home Operativo    [H]",
    )

    def __init__(self, tft, kin):
        self.tft = tft
        self.kin = kin
        self._last_screen = None
        self._hdr_title = None
        self._hdr_mult = None
        self._hdr_iman = None
        self._last_footer_sig = None
        self._menu_cursor = None
        self._menu_pose_sig = None
        self._cal_cursor = None
        self._cal_q_sig = None
        self._cal_status_sig = None
        self._ang_q_sig = [None, None, None, None]
        self._ang_step_sig = None
        self._ang_tcp_sig = None
        self._cart_arm_sig = None
        self._cart_ik_sig = None
        self._cart_step_sig = None
        self._cart_mode_sig = None
        self._cart_vals_sig = [None, None, None, None]
        self._cart_q_sig = None
        self._prev_arm_pts = None
        self._prev_q1_pt = None

    def clear_body(self):
        self.tft.fill_rect(0, 25, 320, 190, FONDO)

    def draw_header(self, title, mult, iman_on, force=False):
        iman_on = bool(iman_on)
        if force or self._hdr_title is None:
            self.tft.fill_rect(0, 0, 320, 24, PANEL)
            self.tft.hline(0, 24, 320, NARANJA)
            self._hdr_title = None
            self._hdr_mult = None
            self._hdr_iman = None

        if title != self._hdr_title:
            self._hdr_title = title
            self.tft.text("{:<24}".format(title[:24]), 6, 8, BLANCO, PANEL)

        if mult != self._hdr_mult:
            self._hdr_mult = mult
            self.tft.fill_rect(206, 4, 34, 16, AZUL)
            self.tft.draw_rect(206, 4, 34, 16, BLANCO)
            mtxt = "x{:d}".format(mult)
            mx = 206 + (34 - len(mtxt) * 8) // 2
            self.tft.text(mtxt, mx, 8, BLANCO, AZUL)

        if iman_on != self._hdr_iman:
            self._hdr_iman = iman_on
            im_bg = VERDE if iman_on else GRIS
            im_fg = NEGRO if iman_on else BLANCO
            self.tft.fill_rect(244, 4, 72, 16, im_bg)
            self.tft.draw_rect(244, 4, 72, 16, BLANCO if iman_on else GRIS_CLARO)
            self.tft.text("IMAN:ON " if iman_on else "IMAN:OFF", 248, 8, im_fg, im_bg)

    def draw_footer(self, text, color=BLANCO, bg=PANEL, force=False):
        sig = (text, color, bg)
        if not force and sig == self._last_footer_sig:
            return
        self._last_footer_sig = sig
        self.tft.hline(0, 215, 320, NARANJA)
        self.tft.fill_rect(0, 216, 320, 24, bg)
        self.tft.text(text[:38], 6, 224, color, bg)

    def _draw_row_btn(self, x, y, w, h, text, selected):
        bg = NARANJA if selected else PANEL
        fg = NEGRO if selected else BLANCO
        border = BLANCO if selected else GRIS_CLARO
        self.tft.fill_rect(x, y, w, h, bg)
        self.tft.draw_rect(x, y, w, h, border)
        pref = "> " if selected else "  "
        max_c = max(1, (w - 10) // 8)
        self.tft.text((pref + text)[:max_c], x + 5, y + (h - 8) // 2, fg, bg)

    # -----------------------------------------------------------------
    # MENU PRINCIPAL
    # -----------------------------------------------------------------
    def draw_main_menu(self, cursor, q_deg, xyz, force=False):
        full = force or (self._last_screen != 'MAIN')
        if full:
            self._last_screen = 'MAIN'
            self._menu_cursor = None
            self._menu_pose_sig = None
            self.clear_body()
            self.tft.text("SELECCIONA INTERFAZ (SIN WI-FI)", 10, 32, AMARILLO, FONDO)
            for idx, item in enumerate(self.MAIN_ITEMS):
                self._draw_row_btn(10, 48 + idx * 36, 300, 30, item, idx == cursor)
            self._menu_cursor = cursor
            self.tft.fill_rect(10, 160, 300, 50, NEGRO)
            self.tft.draw_rect(10, 160, 300, 50, GRIS_CLARO)
            self.tft.text("B1:STOP B2:HOME B3:IMAN B5:OK", 16, 196, AMARILLO, NEGRO)
        elif cursor != self._menu_cursor:
            prev = self._menu_cursor
            self._menu_cursor = cursor
            if prev is not None:
                self._draw_row_btn(10, 48 + prev * 36, 300, 30, self.MAIN_ITEMS[prev], False)
            self._draw_row_btn(10, 48 + cursor * 36, 300, 30, self.MAIN_ITEMS[cursor], True)

        pose_sig = (tuple(round(v, 1) for v in q_deg), tuple(round(v, 1) for v in xyz))
        if full or pose_sig != self._menu_pose_sig:
            self._menu_pose_sig = pose_sig
            self.tft.text("Q:{:6.1f},{:5.1f},{:6.1f},{:5.1f}   ".format(*q_deg)[:35], 16, 167, CIAN, NEGRO)
            self.tft.text("XYZ:{:6.1f},{:6.1f},{:6.1f}        ".format(*xyz)[:35], 16, 181, BLANCO, NEGRO)

    # -----------------------------------------------------------------
    # INTERFAZ 1: CALIBRACION
    # -----------------------------------------------------------------
    def draw_calibrate(self, q_deg, cursor, status_msg, force=False):
        full = force or (self._last_screen != 'CAL')
        if full:
            self._last_screen = 'CAL'
            self._cal_cursor = None
            self._cal_q_sig = None
            self._cal_status_sig = None
            self.clear_body()
            self.tft.text("CALIBRACION DE CEROS Y HOME", 10, 30, AMARILLO, FONDO)
            self.tft.fill_rect(8, 42, 304, 34, NEGRO)
            self.tft.draw_rect(8, 42, 304, 34, GRIS_CLARO)
            self.tft.fill_rect(8, 188, 304, 22, NEGRO)
            self.tft.draw_rect(8, 188, 304, 22, NARANJA)

        # Lectura 2x2 de los 4 ejes (actualizacion en sitio, sin borrar recuadro)
        q_sig = (tuple(round(v, 1) for v in q_deg), cursor if cursor < 4 else -1)
        if full or q_sig != self._cal_q_sig:
            self._cal_q_sig = q_sig
            coords = ((12, 46), (164, 46), (12, 60), (164, 60))
            for i in range(4):
                sel = (cursor == i)
                col = NARANJA if sel else (CIAN if i < 2 else BLANCO)
                mark = ">" if sel else " "
                self.tft.text("{}M{}:{:6.1f} deg ".format(mark, i + 1, q_deg[i]),
                              coords[i][0], coords[i][1], col, NEGRO)

        # Lista desplazable (solo redibuja cuando cambia el cursor)
        if full or cursor != self._cal_cursor:
            self._cal_cursor = cursor
            start = max(0, min(cursor - 2, len(self.CAL_ITEMS) - 5))
            for row in range(5):
                idx = start + row
                self._draw_row_btn(8, 80 + row * 21, 304, 19, self.CAL_ITEMS[idx], idx == cursor)

        # Barra de estado (texto rellenado con espacios, sin borrar caja)
        if full or status_msg != self._cal_status_sig:
            self._cal_status_sig = status_msg
            self.tft.text("{:<36}".format(status_msg[:36]), 12, 195, VERDE, NEGRO)

    # -----------------------------------------------------------------
    # INTERFAZ 2: MOVIMIENTO ANGULAR
    # -----------------------------------------------------------------
    def draw_angular(self, q_deg, xyz, phi_deg, step_deg, force=False):
        specs = (
            ("Q1 Bas", "J2 Arriba/Abajo"),
            ("Q2 Hom", "J1 Arriba/Abajo"),
            ("Q3 Cod", "J1 Izq/Der"),
            ("Q4 Mun", "J2 Izq/Der"),
        )
        bar_x, bar_w = 148, 156
        full = force or (self._last_screen != 'ANG')
        if full:
            self._last_screen = 'ANG'
            self._ang_q_sig = [None, None, None, None]
            self._ang_step_sig = None
            self._ang_tcp_sig = None
            self.clear_body()
            self.tft.text("MOV. ANGULAR", 10, 30, AMARILLO, FONDO)
            for i in range(4):
                y = 43 + i * 33
                self.tft.fill_rect(8, y, 304, 29, NEGRO)
                self.tft.draw_rect(8, y, 304, 29, GRIS_CLARO)
                self.tft.text(specs[i][1], 12, y + 17, GRIS_CLARO, NEGRO)
            self.tft.fill_rect(8, 178, 304, 32, PANEL)
            self.tft.draw_rect(8, 178, 304, 32, AZUL)

        step_r = round(step_deg, 1)
        if full or step_r != self._ang_step_sig:
            self._ang_step_sig = step_r
            self.tft.text("Paso:{:4.1f}g/ciclo".format(step_r), 184, 30, CIAN, FONDO)

        # Solo redibuja cada articulacion que cambio, sin borrar toda la tarjeta
        for i in range(4):
            q_r = round(q_deg[i], 1)
            if not full and q_r == self._ang_q_sig[i]:
                continue
            self._ang_q_sig[i] = q_r
            y = 43 + i * 33
            self.tft.text("{}:{:6.1f}g ".format(specs[i][0], q_deg[i]), 12, y + 4, BLANCO, NEGRO)

            mn, mx = MIN_DEG[i], MAX_DEG[i]
            frac = max(0.0, min(1.0, (q_deg[i] - mn) / (mx - mn)))
            fill_w = int(round(frac * bar_w))
            if fill_w > 0:
                self.tft.fill_rect(bar_x, y + 6, fill_w, 16, VERDE)
            if fill_w < bar_w:
                self.tft.fill_rect(bar_x + fill_w, y + 6, bar_w - fill_w, 16, GRIS)
            z_x = bar_x + int(round(((0.0 - mn) / (mx - mn)) * (bar_w - 1)))
            self.tft.vline(z_x, y + 4, 20, AMARILLO)

        tcp_sig = (round(xyz[0], 1), round(xyz[1], 1), round(xyz[2], 1), round(phi_deg, 1))
        if full or tcp_sig != self._ang_tcp_sig:
            self._ang_tcp_sig = tcp_sig
            self.tft.text("TCP X:{:6.1f} Y:{:6.1f} Z:{:6.1f} ".format(xyz[0], xyz[1], xyz[2])[:36],
                          14, 184, CIAN, PANEL)
            self.tft.text("Phi:{:6.1f}g  |  SW2: Q4=0g      ".format(phi_deg)[:36],
                          14, 197, AMARILLO, PANEL)

    # -----------------------------------------------------------------
    # INTERFAZ 3: MOVIMIENTO CARTESIANO + DIAGRAMA 2D VIVO
    # -----------------------------------------------------------------
    def _compute_arm_2d_points(self, q_deg):
        t2 = math.radians(q_deg[1])
        t3 = math.radians(q_deg[2])
        t4 = math.radians(q_deg[3])
        r0, z0 = self.kin.w1, self.kin.l1
        r1 = r0 + self.kin.l2 * math.cos(t2)
        z1 = z0 + self.kin.l2 * math.sin(t2)
        a23 = t2 + t3
        r2 = r1 + self.kin.l3 * math.cos(a23)
        z2 = z1 + self.kin.l3 * math.sin(a23)
        a234 = a23 + t4
        r3 = r2 + self.kin.l4 * math.cos(a234)
        z3 = z2 + self.kin.l4 * math.sin(a234)
        return ((r0, z0), (r1, z1), (r2, z2), (r3, z3))

    def _to_canvas(self, r_mm, z_mm):
        scale = 0.165
        px = int(round(58 + r_mm * scale))
        py = int(round(176 - z_mm * scale))
        px = max(14, min(178, px))
        py = max(40, min(191, py))
        return (px, py)

    def draw_cartesian(self, q_deg, xyz, phi_deg, phi_mode, ik_ok, iman_on, step_mm, force=False):
        full = force or (self._last_screen != 'CART')
        axis_tags = ("J1Y", "J1X", "J2Y", "J2X")
        if full:
            self._last_screen = 'CART'
            self._cart_arm_sig = None
            self._cart_ik_sig = None
            self._cart_step_sig = None
            self._cart_mode_sig = None
            self._cart_vals_sig = [None, None, None, None]
            self._cart_q_sig = None
            self._prev_arm_pts = None
            self._prev_q1_pt = None
            self.clear_body()

            # Marco izquierdo: diagrama 2D + radar Q1 (estatico, una sola vez)
            self.tft.fill_rect(6, 28, 180, 184, NEGRO)
            self.tft.draw_rect(6, 28, 180, 184, CIAN)
            self.tft.text("DIAGRAMA BRAZO", 12, 32, CIAN, NEGRO)
            self.tft.draw_circle(162, 54, 16, GRIS_CLARO)
            self.tft.text("Q1", 154, 73, GRIS_CLARO, NEGRO)
            self.tft.hline(12, 176, 168, GRIS_CLARO)
            self.tft.fill_rect(48, 176, 20, 12, GRIS)

            # Marcos derechos estaticos (nunca se vuelven a borrar)
            for idx in range(4):
                y = 43 + idx * 31
                self.tft.fill_rect(190, y, 124, 27, PANEL)
                self.tft.draw_rect(190, y, 124, 27, GRIS_CLARO)
                self.tft.text("Eje: {}".format(axis_tags[idx]), 193, y + 16, CIAN, PANEL)
            self.tft.fill_rect(190, 169, 124, 43, NEGRO)
            self.tft.draw_rect(190, 169, 124, 43, GRIS_CLARO)

        # 1. Paso mm (independiente del diagrama -> <1 ms al cambiar velocidad)
        step_r = round(step_mm, 1)
        if full or step_r != self._cart_step_sig:
            self._cart_step_sig = step_r
            self.tft.text("OBJ ({:2.0f}mm/paso)".format(step_r), 190, 30, AMARILLO, FONDO)

        # 2. Modo muneca PHI / Q4 (SW2)
        if full or bool(phi_mode) != self._cart_mode_sig:
            self._cart_mode_sig = bool(phi_mode)
            self.tft.draw_rect(190, 43 + 3 * 31, 124, 27, AMARILLO if phi_mode else CIAN)
            self.tft.text("SW2:MODO {}".format("PHI" if phi_mode else "Q4 "), 194, 199,
                          AMARILLO if phi_mode else CIAN, NEGRO)
            self._cart_vals_sig[3] = None

        # 3. Estado IK
        if full or bool(ik_ok) != self._cart_ik_sig:
            self._cart_ik_sig = bool(ik_ok)
            ik_txt = "IK: EN RANGO  " if ik_ok else "IK: FUERA LIM!"
            self.tft.text(ik_txt, 14, 198, VERDE if ik_ok else ROJO, NEGRO)

        # 4. Valores numericos de las 4 tarjetas derechas (solo las que cambian)
        w_lbl = "PHI" if phi_mode else "Q4 "
        w_val = phi_deg if phi_mode else q_deg[3]
        val_lines = (
            "X :{:6.1f}mm ".format(xyz[0]),
            "Y :{:6.1f}mm ".format(xyz[1]),
            "Z :{:6.1f}mm ".format(xyz[2]),
            "{}:{:5.1f}deg".format(w_lbl, w_val),
        )
        for idx in range(4):
            if full or val_lines[idx] != self._cart_vals_sig[idx]:
                self._cart_vals_sig[idx] = val_lines[idx]
                y = 43 + idx * 31
                self.tft.text(val_lines[idx][:14], 193, y + 4, BLANCO, PANEL)

        # 5. Resumen articular Q1..Q4
        q_int = (int(round(q_deg[0])), int(round(q_deg[1])), int(round(q_deg[2])), int(round(q_deg[3])))
        if full or q_int != self._cart_q_sig:
            self._cart_q_sig = q_int
            self.tft.text("Q1:{:4d} Q2:{:4d}".format(q_int[0], q_int[1]), 194, 174, BLANCO, NEGRO)
            self.tft.text("Q3:{:4d} Q4:{:4d}".format(q_int[2], q_int[3]), 194, 186, BLANCO, NEGRO)

        # 6. Diagrama 2D + aguja Q1 (solo si cambio en pixeles o estado del iman)
        pts_px = tuple(self._to_canvas(r, z) for (r, z) in self._compute_arm_2d_points(q_deg))
        q1_rad = math.radians(q_deg[0])
        q1_pt = (int(round(162 + 13 * math.sin(q1_rad))), int(round(54 - 13 * math.cos(q1_rad))))
        arm_sig = (pts_px, q1_pt, bool(iman_on))
        if not full and arm_sig == self._cart_arm_sig:
            return
        self._cart_arm_sig = arm_sig

        if self._prev_arm_pts is not None:
            pts = self._prev_arm_pts
            self.tft.line(58, 176, pts[0][0], pts[0][1], NEGRO, thickness=2)
            for idx in range(3):
                self.tft.line(pts[idx][0], pts[idx][1], pts[idx + 1][0], pts[idx + 1][1], NEGRO, thickness=3)
                self.tft.fill_rect(pts[idx][0] - 4, pts[idx][1] - 4, 9, 9, NEGRO)
            self.tft.fill_rect(pts[3][0] - 4, pts[3][1] - 4, 9, 9, NEGRO)
        if self._prev_q1_pt is not None and self._prev_q1_pt != q1_pt:
            self.tft.line(162, 54, self._prev_q1_pt[0], self._prev_q1_pt[1], NEGRO, thickness=1)
            self.tft.fill_rect(self._prev_q1_pt[0] - 2, self._prev_q1_pt[1] - 2, 5, 5, NEGRO)

        self.tft.hline(12, 176, 168, GRIS_CLARO)
        self.tft.fill_rect(48, 176, 20, 12, GRIS)

        self.tft.line(58, 176, pts_px[0][0], pts_px[0][1], AMARILLO, thickness=2)
        link_cols = (CIAN, NARANJA, VERDE)
        for idx in range(3):
            self.tft.line(pts_px[idx][0], pts_px[idx][1], pts_px[idx + 1][0], pts_px[idx + 1][1],
                          link_cols[idx], thickness=3)
        for idx in range(3):
            self.tft.fill_circle(pts_px[idx][0], pts_px[idx][1], 3, BLANCO)
        self.tft.fill_circle(pts_px[3][0], pts_px[3][1], 4, VERDE if iman_on else ROJO)
        self._prev_arm_pts = pts_px

        if self._prev_q1_pt != q1_pt or full:
            self.tft.line(162, 54, q1_pt[0], q1_pt[1], AMARILLO, thickness=1)
            self.tft.fill_circle(q1_pt[0], q1_pt[1], 2, AMARILLO)
            self._prev_q1_pt = q1_pt


# =====================================================================
# 7. CONTROLADOR DEL MANDO (SIN WI-FI)
# =====================================================================
class MandoApp:
    """Maquina de estados del mando: Menu + 3 interfaces + puente de comandos."""

    MAIN_MENU = 'MAIN_MENU'
    CALIBRATE = 'CALIBRATE'
    ANGULAR   = 'ANGULAR'
    CARTESIAN = 'CARTESIAN'

    def __init__(self, tft, kin, bridge):
        self.tft = tft
        self.kin = kin
        self.bridge = bridge
        self.view = MandoView(tft, kin)

        self.joys = DualJoystickInput()
        self.btn_b1 = ButtonInput('B1', KEY_B1_ROJO)
        self.btn_b2 = ButtonInput('B2', KEY_B2_AMA1)
        self.btn_b3 = ButtonInput('B3', KEY_B3_AMA2)
        self.btn_b4 = ButtonInput('B4', KEY_B4_AMA3)
        self.btn_b5 = ButtonInput('B5', KEY_B5_VERDE)
        self.btn_sw1 = ButtonInput('SW1', J1_SW)
        self.btn_sw2 = ButtonInput('SW2', J2_SW)

        self.state = self.MAIN_MENU
        self.main_cursor = 0
        self.cal_cursor = 0
        self.cal_status = "B5(Verde): Ejecutar | J1X: Ajustar"

        self.mult_idx = 0
        self.iman_on = False
        self.phi_mode = True
        self.ik_ok = True

        self.q_deg = list(HOME_OP_DEG)
        self.xyz = [0.0, 0.0, 0.0]
        self.phi_deg = 90.0
        self._sync_fk()

        self._last_jog_ms = 0
        self._toast_text = None
        self._toast_color = BLANCO
        self._toast_bg = PANEL
        self._toast_until = 0
        self._force_redraw = True

    def _mult(self):
        return MULTS[self.mult_idx]

    def _show_toast(self, text, color=BLANCO, bg=PANEL, duration_ms=1200):
        self._toast_text = text
        self._toast_color = color
        self._toast_bg = bg
        self._toast_until = utime.ticks_add(utime.ticks_ms(), duration_ms)

    def _sync_fk(self):
        T = self.kin.angle2Pos(*self.q_deg)
        self.xyz = [T[0][3], T[1][3], T[2][3]]
        self.phi_deg = self.q_deg[1] + self.q_deg[2] + self.q_deg[3]

    def _angles_within_limits(self, q_list):
        for i in range(4):
            if q_list[i] < MIN_DEG[i] or q_list[i] > MAX_DEG[i]:
                return False
        return True

    def _clamp_joint(self, idx, val):
        return max(MIN_DEG[idx], min(MAX_DEG[idx], val))

    # -----------------------------------------------------------------
    # ACCIONES GLOBALES (PULSACION SIMPLE)
    # -----------------------------------------------------------------
    def _do_stop(self):
        self.bridge.emit("S")
        self._show_toast("STOP DE EMERGENCIA [S]", BLANCO, ROJO, 1400)

    def _do_home(self):
        self.q_deg = list(HOME_OP_DEG)
        self._sync_fk()
        self.ik_ok = True
        self.bridge.emit("H 25.0")
        self._show_toast("HOME OPERATIVO [H 25.0]", NEGRO, VERDE, 1200)

    def _do_toggle_iman(self):
        self.iman_on = not self.iman_on
        cmd = "E1" if self.iman_on else "E0"
        self.bridge.emit(cmd)
        self._show_toast("ELECTROIMAN {} [{}]".format("ON" if self.iman_on else "OFF", cmd),
                         NEGRO if self.iman_on else BLANCO,
                         VERDE if self.iman_on else GRIS, 1000)

    def _do_cycle_mult(self):
        self.mult_idx = (self.mult_idx + 1) % len(MULTS)
        self._show_toast("VELOCIDAD x{}".format(self._mult()), NEGRO, AMARILLO, 1200)

    def _set_state(self, new_state):
        if new_state == self.state:
            return
        self.state = new_state
        self._force_redraw = True
        self.ik_ok = True
        if new_state == self.CARTESIAN:
            self._sync_fk()

    # -----------------------------------------------------------------
    # ACCIONES DE CALIBRACION
    # -----------------------------------------------------------------
    def _exec_calibrate(self):
        idx = self.cal_cursor
        if 0 <= idx <= 3:
            self.q_deg[idx] = 0.0
            self._sync_fk()
            cmd = "Z{}".format(idx + 1)
            self.bridge.emit(cmd)
            self.cal_status = "Cero fijado en M{} [{}]".format(idx + 1, cmd)
            self._show_toast(self.cal_status, NEGRO, VERDE, 1100)
        elif idx == 4:
            self.q_deg = list(HOME_ZERO_DEG)
            self._sync_fk()
            for j in range(4):
                self.bridge.emit("Z{}".format(j + 1))
            self.cal_status = "Cero Global M1-M4 [Z1..Z4]"
            self._show_toast(self.cal_status, NEGRO, VERDE, 1100)
        elif idx == 5:
            self.q_deg = list(HOME_ZERO_DEG)
            self._sync_fk()
            self.bridge.emit("HZ 25.0")
            self.cal_status = "Moviendo a Home Cero [HZ]"
            self._show_toast("HOME CERO [HZ 25.0]", NEGRO, CIAN, 1100)
        elif idx == 6:
            self._do_home()
            self.cal_status = "Home Operativo [-90,90,-90,90]"

    # -----------------------------------------------------------------
    # PASO DE JOGGING ANGULAR Y CARTESIANO (60 ms)
    # -----------------------------------------------------------------
    def _step_calibrate_joint(self, now):
        if self.cal_cursor > 3 or utime.ticks_diff(now, self._last_jog_ms) < 60:
            return
        dx1 = self.joys.level_x(self.joys.j1_x)
        dx2 = self.joys.level_x(self.joys.j2_x)
        dx = dx1 if dx1 != 0 else dx2
        if dx == 0:
            return
        self._last_jog_ms = now
        idx = self.cal_cursor
        step = 0.5 * dx * self._mult()
        cand = self._clamp_joint(idx, self.q_deg[idx] + step)
        if cand != self.q_deg[idx]:
            self.q_deg[idx] = cand
            self._sync_fk()
            vel = 15.0 * self._mult()
            self.bridge.emit("MA {:.1f} {:.1f} {:.1f} {:.1f} {:.1f}".format(
                self.q_deg[0], self.q_deg[1], self.q_deg[2], self.q_deg[3], vel))
            self.cal_status = "Ajuste M{}: {:.1f} deg".format(idx + 1, cand)

    def _step_angular(self, now):
        if utime.ticks_diff(now, self._last_jog_ms) < 60:
            return
        dq1 = self.joys.level_y_up_pos(self.joys.j2_y)
        dq2 = self.joys.level_y_up_pos(self.joys.j1_y)
        dq3 = self.joys.level_x(self.joys.j1_x)
        dq4 = self.joys.level_x(self.joys.j2_x)
        if dq1 == 0 and dq2 == 0 and dq3 == 0 and dq4 == 0:
            return
        self._last_jog_ms = now
        step_base = 0.5 * self._mult()
        deltas = (dq1 * step_base, dq2 * step_base, dq3 * step_base, dq4 * step_base)
        changed = False
        for i in range(4):
            if deltas[i] != 0.0:
                cand = self._clamp_joint(i, self.q_deg[i] + deltas[i])
                if cand != self.q_deg[i]:
                    self.q_deg[i] = cand
                    changed = True
        if changed:
            self._sync_fk()
            vel = 15.0 * self._mult()
            self.bridge.emit("MA {:.1f} {:.1f} {:.1f} {:.1f} {:.1f}".format(
                self.q_deg[0], self.q_deg[1], self.q_deg[2], self.q_deg[3], vel))

    def _step_cartesian(self, now):
        if utime.ticks_diff(now, self._last_jog_ms) < 60:
            return
        dx = self.joys.level_y_up_pos(self.joys.j1_y)
        dy = self.joys.level_x(self.joys.j1_x)
        dz = self.joys.level_y_up_pos(self.joys.j2_y)
        dw = self.joys.level_x(self.joys.j2_x)
        if dx == 0 and dy == 0 and dz == 0 and dw == 0:
            return
        self._last_jog_ms = now

        step_mm = 1.0 * self._mult()
        step_deg = 0.5 * self._mult()
        cand_xyz = [
            self.xyz[0] + dx * step_mm,
            self.xyz[1] + dy * step_mm,
            self.xyz[2] + dz * step_mm,
        ]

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

        self.ik_ok = True
        self.xyz = cand_xyz
        self.q_deg = cand_q
        self.phi_deg = cand_phi
        vel = 25.0 * self._mult()
        self.bridge.emit("MJ {:.1f} {:.1f} {:.1f} {:.1f} {:.1f}".format(
            self.xyz[0], self.xyz[1], self.xyz[2], vel, self.phi_deg))

    # -----------------------------------------------------------------
    # CICLO PRINCIPAL NO BLOQUEANTE
    # -----------------------------------------------------------------
    def step(self):
        now = utime.ticks_ms()
        self.joys.read()

        # 1. Botones globales (pulsacion simple)
        if self.btn_b1.poll_pressed(now):
            self._do_stop()
        if self.btn_b2.poll_pressed(now):
            self._do_home()
        if self.btn_b3.poll_pressed(now):
            self._do_toggle_iman()

        b4 = self.btn_b4.poll_pressed(now)
        b5 = self.btn_b5.poll_pressed(now)
        sw1 = self.btn_sw1.poll_pressed(now)
        sw2 = self.btn_sw2.poll_pressed(now)

        # 2. Logica por estado
        if self.state == self.MAIN_MENU:
            nav = self.joys.nav_step_y(now)
            if nav != 0:
                self.main_cursor = (self.main_cursor + nav) % 3
            if b5 or sw1:
                targets = (self.CALIBRATE, self.ANGULAR, self.CARTESIAN)
                self._set_state(targets[self.main_cursor])
            elif sw2:
                self._do_cycle_mult()

        elif self.state == self.CALIBRATE:
            if b4:
                self._set_state(self.MAIN_MENU)
            else:
                nav = self.joys.nav_step_y(now)
                if nav != 0:
                    self.cal_cursor = (self.cal_cursor + nav) % len(MandoView.CAL_ITEMS)
                if b5:
                    self._exec_calibrate()
                if sw1 or sw2:
                    self._do_cycle_mult()
                self._step_calibrate_joint(now)

        elif self.state == self.ANGULAR:
            if b4:
                self._set_state(self.MAIN_MENU)
            else:
                if b5 or sw1:
                    self._do_cycle_mult()
                if sw2:
                    self.q_deg[3] = 0.0
                    self._sync_fk()
                    self.bridge.emit("MA {:.1f} {:.1f} {:.1f} {:.1f} {:.1f}".format(
                        self.q_deg[0], self.q_deg[1], self.q_deg[2], self.q_deg[3], 20.0))
                    self._show_toast("Q4 CENTRADA A 0.0 deg", NEGRO, CIAN, 900)
                self._step_angular(now)

        elif self.state == self.CARTESIAN:
            if b4:
                self._set_state(self.MAIN_MENU)
            else:
                if b5 or sw1:
                    self._do_cycle_mult()
                if sw2:
                    self.phi_mode = not self.phi_mode
                    msg = "SW2: PHI (incl. fija al suelo)" if self.phi_mode else "SW2: Q4 (muneca directa)"
                    self._show_toast(msg, NEGRO, AMARILLO if self.phi_mode else CIAN, 1200)
                self._step_cartesian(now)

        # 3. Renderizado de pantalla
        self._render(now)

    def _render(self, now):
        force = self._force_redraw
        self._force_redraw = False

        titles = {
            self.MAIN_MENU: "MENU PRINCIPAL",
            self.CALIBRATE: "1. CALIBRACION",
            self.ANGULAR:   "2. MOV ANGULAR",
            self.CARTESIAN: "3. MOV CARTESIANO",
        }
        hints = {
            self.MAIN_MENU: "J1^v:Elegir  B5:Entrar  B1:STOP",
            self.CALIBRATE: "B5:Ejecutar B4:Menu B2:Home B1:STOP",
            self.ANGULAR:   "B5/SW1:Vel B4:Menu B3:Iman B1:STOP",
            self.CARTESIAN: "B5/SW1:Vel SW2:Phi/Q4 B4:Menu B1:STOP",
        }

        # Pintar cabecera y pie (toasts) PRIMERO para respuesta visual inmediata
        self.view.draw_header(titles[self.state], self._mult(), self.iman_on, force=force)
        if self._toast_text is not None and utime.ticks_diff(self._toast_until, now) > 0:
            self.view.draw_footer(self._toast_text, self._toast_color, self._toast_bg, force=force)
        else:
            self._toast_text = None
            self.view.draw_footer(hints[self.state], BLANCO, PANEL, force=force)

        if self.state == self.MAIN_MENU:
            self.view.draw_main_menu(self.main_cursor, self.q_deg, self.xyz, force=force)
        elif self.state == self.CALIBRATE:
            self.view.draw_calibrate(self.q_deg, self.cal_cursor, self.cal_status, force=force)
        elif self.state == self.ANGULAR:
            self.view.draw_angular(self.q_deg, self.xyz, self.phi_deg, 0.5 * self._mult(), force=force)
        else:
            self.view.draw_cartesian(
                self.q_deg, self.xyz, self.phi_deg, self.phi_mode,
                self.ik_ok, self.iman_on, 1.0 * self._mult(), force=force
            )


def setup():
    spi = create_spi()
    tft = MandoTFT(
        spi,
        dc=Pin(TFT_DC, Pin.OUT, value=0),
        cs=Pin(TFT_CS, Pin.OUT, value=1),
        width=TFT_WIDTH,
        height=TFT_HEIGHT,
    )
    kin = Kinematic(ARM_L1, ARM_L2, ARM_L3, ARM_W1, ARM_W2, ARM_W3, ARM_L4, ARM_W4)
    bridge = CommandBridge()
    app = MandoApp(tft, kin, bridge)
    print("[+] Mando ESP-WROOM-32 iniciado (3 interfaces, sin Wi-Fi).")
    print("[+] Botones: B1(Rojo)=STOP | B2=HOME | B3=IMAN | B4=ATRAS | B5(Verde)=OK/VEL")
    return app


def main():
    app = setup()
    while True:
        app.step()
        utime.sleep_ms(20)


if __name__ == '__main__':
    main()
