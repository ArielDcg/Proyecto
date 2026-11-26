try:
    import utime as time
except ImportError:
    import time

try:
    import ustruct as struct
except ImportError:
    import struct

try:
    from micropython import const
except ImportError:
    def const(x):
        return x

import framebuf

ST77XX_SWRESET = const(0x01)
ST77XX_SLPOUT  = const(0x11)
ST77XX_NORON   = const(0x13)
ST77XX_INVOFF  = const(0x20)
ST77XX_INVON   = const(0x21)
ST77XX_DISPON  = const(0x29)
ST77XX_CASET   = const(0x2A)
ST77XX_RASET   = const(0x2B)
ST77XX_RAMWR   = const(0x2C)
ST77XX_COLMOD  = const(0x3A)
ST7789_MADCTL  = const(0x36)


def color565(r, g, b):
    """Convierte componentes de color (8 bits) a formato RGB565."""
    return ((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3)


class ST7789:
    """Driver SPI para pantalla TFT ST7789 compatible con ESP32-S3 y framebuf."""

    _ROTATION_MADCTL = (0x00, 0x60, 0xC0, 0xA0)

    def __init__(self, spi, width, height, reset, dc, cs=None, rotation=0):
        self.spi = spi
        self.width = int(width)
        self.height = int(height)
        self.reset = reset
        self.dc = dc
        self.cs = cs
        self.init(rotation)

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

    def set_madctl(self, madctl=0xA0):
        """Configura el registro MADCTL (orientacion y orden de color)."""
        self.write_cmd(ST7789_MADCTL)
        self.write_data(bytearray([madctl & 0xFF]))

    def init(self, rotation=0):
        """Secuencia de inicializacion de hardware del controlador ST7789."""
        if self.reset:
            self.reset.on()
            time.sleep_ms(50)
            self.reset.off()
            time.sleep_ms(50)
            self.reset.on()
            time.sleep_ms(150)

        self.write_cmd(ST77XX_SWRESET)
        time.sleep_ms(150)
        self.write_cmd(ST77XX_SLPOUT)
        time.sleep_ms(255)
        self.write_cmd(ST77XX_COLMOD)
        self.write_data(bytearray([0x55]))
        time.sleep_ms(10)

        madctl = self._ROTATION_MADCTL[rotation % 4] if isinstance(rotation, int) else 0x00
        self.set_madctl(madctl)

        self.write_cmd(ST77XX_INVON)
        time.sleep_ms(10)
        self.write_cmd(ST77XX_NORON)
        time.sleep_ms(10)
        self.write_cmd(ST77XX_DISPON)
        time.sleep_ms(255)

    def set_window(self, x0, y0, x1, y1):
        col_offset = 0
        row_offset = 80 if self.height == 240 and self.width == 240 else 0

        self.write_cmd(ST77XX_CASET)
        self.write_data(struct.pack(">HH", x0 + col_offset, x1 + col_offset))
        self.write_cmd(ST77XX_RASET)
        self.write_data(struct.pack(">HH", y0 + row_offset, y1 + row_offset))
        self.write_cmd(ST77XX_RAMWR)

    def fill(self, color):
        self.set_window(0, 0, self.width - 1, self.height - 1)
        pixel = struct.pack(">H", color)
        chunk = pixel * 64
        num_pixels = self.width * self.height
        if self.cs:
            self.cs.off()
        self.dc.on()
        for _ in range(num_pixels // 64):
            self.spi.write(chunk)
        rest = num_pixels % 64
        if rest:
            self.spi.write(pixel * rest)
        if self.cs:
            self.cs.on()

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
        if w <= 0 or h <= 0:
            return
        w = min(w, self.width - x)
        h = min(h, self.height - y)
        self.set_window(x, y, x + w - 1, y + h - 1)
        pixel = struct.pack(">H", color)
        chunk = pixel * w
        if self.cs:
            self.cs.off()
        self.dc.on()
        for _ in range(h):
            self.spi.write(chunk)
        if self.cs:
            self.cs.on()

    def pixel(self, x, y, color):
        x = int(x)
        y = int(y)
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

    def line(self, x0, y0, x1, y1, color, thickness=1):
        """Dibuja un segmento con algoritmo de Bresenham entero y grosor configurable."""
        x0 = int(round(x0))
        y0 = int(round(y0))
        x1 = int(round(x1))
        y1 = int(round(y1))
        thickness = max(1, int(thickness))

        if thickness == 1:
            if y0 == y1:
                self.hline(min(x0, x1), y0, abs(x1 - x0) + 1, color)
                return
            if x0 == x1:
                self.vline(x0, min(y0, y1), abs(y1 - y0) + 1, color)
                return

        dx = abs(x1 - x0)
        dy = -abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx + dy
        half = thickness // 2

        while True:
            if thickness == 1:
                self.pixel(x0, y0, color)
            else:
                self.fill_rect(x0 - half, y0 - half, thickness, thickness, color)
            if x0 == x1 and y0 == y1:
                break
            e2 = 2 * err
            if e2 >= dy:
                err += dy
                x0 += sx
            if e2 <= dx:
                err += dx
                y0 += sy

    def draw_rect(self, x, y, w, h, color):
        """Dibuja solo el borde de un rectangulo (resaltados)."""
        if w <= 0 or h <= 0:
            return
        self.hline(x, y, w, color)
        self.hline(x, y + h - 1, w, color)
        self.vline(x, y, h, color)
        self.vline(x + w - 1, y, h, color)

    def draw_circle(self, x0, y0, r, color):
        """Dibuja el borde de un circulo (Algoritmo de Bresenham)."""
        x0 = int(x0)
        y0 = int(y0)
        r = int(r)
        if r < 0:
            return
        f = 1 - r
        ddf_x = 1
        ddf_y = -2 * r
        x = 0
        y = r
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
        """Dibuja un circulo relleno."""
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

    def text(self, string, x, y, color, bg_color=0x0000):
        """Escribe texto utilizando framebuf para maxima velocidad."""
        x = int(x)
        y = int(y)
        if x < 0 or y < 0 or x >= self.width or y >= self.height or not string:
            return
        max_chars = (self.width - x) // 8
        if max_chars <= 0:
            return
        string = string[:max_chars]

        w = len(string) * 8
        h = 8
        if y + h > self.height:
            return

        # Intercambio de bytes (Endianness) para acelerar el envio por SPI
        color_swapped = (color >> 8) | ((color & 0xFF) << 8)
        bg_swapped = (bg_color >> 8) | ((bg_color & 0xFF) << 8)

        buf = bytearray(w * h * 2)
        fb = framebuf.FrameBuffer(buf, w, h, framebuf.RGB565)
        fb.fill(bg_swapped)
        fb.text(string, 0, 0, color_swapped)

        self.set_window(x, y, x + w - 1, y + h - 1)
        if self.cs:
            self.cs.off()
        self.dc.on()
        self.spi.write(buf)
        if self.cs:
            self.cs.on()

    def window(self, x, y, w, h, title, bg_color, border_color, text_color):
        """Crea un elemento UI de ventana con barra de titulo."""
        self.fill_rect(x, y, w, h, bg_color)
        self.draw_rect(x, y, w, h, border_color)
        self.hline(x, y + 12, w, border_color)
        self.fill_rect(x + 1, y + 1, w - 2, 11, border_color)
        self.text(title, x + 4, y + 3, text_color, border_color)
