import math
from st7789 import color565


# =================================================================
# PALETA BGR COMPATIBLE CON ST7789 (INVON + MADCTL=0xA0)
# Conserva la misma calibracion cromatica verificada en Final.py
# =================================================================
NEGRO      = color565(0, 0, 0)
BLANCO     = color565(255, 255, 255)
GRIS       = color565(50, 50, 50)
GRIS_OSC   = color565(26, 26, 26)
GRIS_CLARO = color565(135, 135, 135)
NARANJA    = color565(0, 140, 255)
ROJO       = color565(0, 0, 200)
ROJO_RED   = color565(0, 0, 255)
VERDE      = color565(0, 130, 0)
VERDE_RED  = color565(0, 180, 0)
AMARILLO   = color565(0, 215, 255)
AZUL       = color565(255, 0, 0)
CIAN       = color565(235, 210, 0)


class MenuView:
    """
    Vista grafica sobre ST7789 (320x240 landscape) inspirada en MenuView C++
    y en las zonas fijas sin parpadeo de Final.py.
    """

    MAIN_OPTIONS = (
        "1. Modo Calibracion",
        "2. Modo Jogging (ABB)",
        "3. Modo Control Wi-Fi",
        "4. Estado Red Wi-Fi",
    )

    JOG_OPTIONS = (
        "1. Control Angular (Q1-Q4)",
        "2. Control Posicion (XYZ)",
        "3. Ir a Home Operativo (H)",
    )

    CAL_ITEMS = (
        "Cero M1 (Base)",
        "Cero M2 (Hombro)",
        "Cero M3 (Codo)",
        "Cero M4 (Muneca)",
        "Fijar Cero Global",
        "Ir a Home Cero (HZ)",
        "Auto-Calibracion (Stub)",
    )

    def __init__(self, tft):
        self.tft = tft
        self._last_screen = None
        self._last_wifi_sig = None
        self._last_cursor = -1
        self._last_cal_cursor = -1
        self._prev_arm_pts = None
        self._prev_q1_pt = None
        self._footer_text = ""

    def clear_data_zone(self):
        """Limpia unicamente la zona de contenido sin tocar cabecera ni pie."""
        if not self.tft:
            return
        self.tft.fill_rect(0, 28, 320, 191, GRIS_OSC)

    def init_chrome(self, title="BRAZO 4-DOF ESP32-S3", wifi_ok=False, ip_str="SIN RED", v_fuente=0.0):
        """Dibuja el marco fijo inicial siguiendo el estilo window() de Final.py."""
        if not self.tft:
            return
        self.tft.fill(GRIS_OSC)
        self.tft.window(0, 0, 320, 26, title, GRIS, NARANJA, BLANCO)
        self.tft.hline(0, 27, 320, NARANJA)
        self.tft.hline(0, 219, 320, NARANJA)
        self.tft.fill_rect(0, 220, 320, 20, GRIS)
        self._last_wifi_sig = None
        self.update_header_status(wifi_ok, ip_str, v_fuente)

    def update_header_status(self, wifi_ok, ip_str, v_fuente):
        """Actualiza estado Wi-Fi y voltaje en la franja superior sin parpadeo."""
        if not self.tft:
            return
        sig = (bool(wifi_ok), str(ip_str), round(float(v_fuente), 1))
        if sig == self._last_wifi_sig:
            return
        self._last_wifi_sig = sig
        self.tft.fill_rect(1, 13, 318, 12, GRIS)
        if wifi_ok:
            badge = "WiFi OK: " + str(ip_str)[:15]
            col = VERDE_RED
        else:
            badge = "WiFi: SIN CONEXION"
            col = ROJO_RED
        self.tft.text(badge, 6, 15, col, GRIS)
        vtxt = "V:{:4.1f}V".format(v_fuente)
        self.tft.text(vtxt, 250, 15, AMARILLO, GRIS)

    def set_footer(self, hint):
        if not self.tft or hint == self._footer_text:
            return
        self._footer_text = hint
        self.tft.fill_rect(0, 220, 320, 20, GRIS)
        self.tft.text(hint[:38], 6, 226, BLANCO, GRIS)

    def _draw_button_row(self, x, y, w, h, label, selected, badge=None, badge_color=VERDE_RED):
        bg = NARANJA if selected else GRIS
        fg = NEGRO if selected else BLANCO
        border = BLANCO if selected else GRIS_CLARO
        self.tft.fill_rect(x, y, w, h, bg)
        self.tft.draw_rect(x, y, w, h, border)
        prefix = "> " if selected else "  "
        self.tft.text(prefix + label[:27], x + 6, y + (h - 8) // 2, fg, bg)
        if badge:
            bx = x + w - len(badge) * 8 - 8
            self.tft.text(badge, bx, y + (h - 8) // 2, badge_color if not selected else NEGRO, bg)

    # =================================================================
    # 1. MENU PRINCIPAL
    # =================================================================
    def draw_main_menu(self, cursor, wifi_ok, ip_str, wifi_ctrl_on=False, iman_on=False, force=False):
        if not self.tft:
            return
        screen_id = "MAIN"
        full = force or (self._last_screen != screen_id)
        if full:
            self._last_screen = screen_id
            self._last_cursor = -1
            self.clear_data_zone()
            self.tft.text("MENU PRINCIPAL", 10, 34, AMARILLO, GRIS_OSC)
            self.set_footer("OK:Entrar  ^v:Mover  MODE:Stop")

        if full or self._last_cursor != cursor:
            self._last_cursor = cursor
            for i, opt in enumerate(self.MAIN_OPTIONS):
                y = 50 + i * 32
                badge = None
                bcol = GRIS_CLARO
                if i == 2:
                    badge = "ON" if wifi_ctrl_on else "OFF"
                    bcol = VERDE_RED if wifi_ctrl_on else GRIS_CLARO
                elif i == 3:
                    badge = "OK" if wifi_ok else "NO"
                    bcol = VERDE_RED if wifi_ok else ROJO_RED
                self._draw_button_row(10, y, 300, 26, opt, i == cursor, badge, bcol)

        # Franja inferior de resumen rapido dentro de zona de datos
        self.tft.fill_rect(10, 184, 300, 28, NEGRO)
        self.tft.draw_rect(10, 184, 300, 28, GRIS_CLARO)
        red_txt = ("Red:" + ip_str[:14]) if wifi_ok else "Red: Desconectado"
        self.tft.text(red_txt, 16, 190, VERDE_RED if wifi_ok else ROJO_RED, NEGRO)
        tool_txt = "Iman:" + ("ON " if iman_on else "OFF")
        self.tft.text(tool_txt, 224, 190, AMARILLO if iman_on else GRIS_CLARO, NEGRO)
        self.tft.text("Use OK/BACK o teclado 5-btn", 16, 201, CIAN, NEGRO)

    # =================================================================
    # 2. SUBMENU JOGGING MANUAL (ABB)
    # =================================================================
    def draw_jog_submenu(self, cursor, force=False):
        if not self.tft:
            return
        screen_id = "JOG_SUB"
        full = force or (self._last_screen != screen_id)
        if full:
            self._last_screen = screen_id
            self._last_cursor = -1
            self.clear_data_zone()
            self.tft.text("MODO MANUAL / TEACH PENDANT", 10, 36, AMARILLO, GRIS_OSC)
            self.tft.text("Seleccione espacio de control:", 10, 50, CIAN, GRIS_OSC)
            self.set_footer("OK:Elegir  BACK:Menu  ^v:Sub/Baj")

        if full or self._last_cursor != cursor:
            self._last_cursor = cursor
            for i, opt in enumerate(self.JOG_OPTIONS):
                self._draw_button_row(10, 70 + i * 36, 300, 28, opt, i == cursor)

        self.tft.fill_rect(10, 184, 300, 28, NEGRO)
        self.tft.draw_rect(10, 184, 300, 28, GRIS_CLARO)
        self.tft.text("Angular: ejes Q1..Q4 directos", 16, 190, BLANCO, NEGRO)
        self.tft.text("Posicion: TCP X,Y,Z,Phi + Diag", 16, 201, BLANCO, NEGRO)

    # =================================================================
    # 3. MODO JOGGING ANGULAR
    # =================================================================
    def draw_jog_angular(self, q_deg, currents, min_deg, max_deg, selected_row, step_deg, iman_on, force=False):
        if not self.tft:
            return
        screen_id = "JOG_ANG"
        full = force or (self._last_screen != screen_id)
        if full:
            self._last_screen = screen_id
            self.clear_data_zone()
            self.tft.text("JOG ANGULAR  Paso:{:.0f}deg".format(step_deg), 8, 32, AMARILLO, GRIS_OSC)
            self.set_footer("<>:Mover  OK:Sig/Iman  BACK:Atras")

        labels = ("Q1 Bas", "Q2 Hom", "Q3 Cod", "Q4 Mun")
        for i in range(4):
            y = 46 + i * 33
            sel = (i == selected_row)
            border = NARANJA if sel else GRIS_CLARO
            self.tft.fill_rect(8, y, 304, 28, NEGRO)
            self.tft.draw_rect(8, y, 304, 28, border)

            # Barra proporcional [-min, +max]
            mn = min_deg[i]
            mx = max_deg[i]
            frac = 0.5 if mx <= mn else max(0.0, min(1.0, (q_deg[i] - mn) / (mx - mn)))
            bar_w = int(frac * 116)
            self.tft.fill_rect(128, y + 6, 118, 16, GRIS)
            bar_col = NARANJA if sel else VERDE
            if bar_w > 0:
                self.tft.fill_rect(128, y + 6, bar_w, 16, bar_col)

            prefix = ">" if sel else " "
            self.tft.text("{}{}:{:6.1f}g".format(prefix, labels[i], q_deg[i]), 12, y + 10,
                          AMARILLO if sel else BLANCO, NEGRO)
            self.tft.text("{:4.2f}A".format(currents[i]), 254, y + 10, CIAN, NEGRO)

        # Fila 4: Electroiman y Home rapido
        y_im = 182
        sel_im = (selected_row == 4)
        self.tft.fill_rect(8, y_im, 304, 30, NEGRO)
        self.tft.draw_rect(8, y_im, 304, 30, NARANJA if sel_im else GRIS_CLARO)
        pref = ">" if sel_im else " "
        st_txt = "ACTIVO (ON)" if iman_on else "APAGADO (OFF)"
        st_col = VERDE_RED if iman_on else ROJO_RED
        self.tft.text("{}Electroiman:".format(pref), 14, y_im + 11, AMARILLO if sel_im else BLANCO, NEGRO)
        self.tft.text(st_txt, 140, y_im + 11, st_col, NEGRO)

    # =================================================================
    # 4. MODO POSICION + DIAGRAMA CINEMATICO VIVO DEL BRAZO
    # =================================================================
    def _compute_arm_2d_points(self, kin, q_deg):
        """Proyecta el brazo 4-DOF al plano radial (r, z) en mm y devuelve 4 nodos."""
        t2 = math.radians(q_deg[1])
        t3 = math.radians(q_deg[2])
        t4 = math.radians(q_deg[3])

        r0, z0 = kin.w1, kin.l1
        r1 = r0 + kin.l2 * math.cos(t2)
        z1 = z0 + kin.l2 * math.sin(t2)
        a23 = t2 + t3
        r2 = r1 + kin.l3 * math.cos(a23)
        z2 = z1 + kin.l3 * math.sin(a23)
        a234 = a23 + t4
        r3 = r2 + kin.l4 * math.cos(a234)
        z3 = z2 + kin.l4 * math.sin(a234)
        return ((r0, z0), (r1, z1), (r2, z2), (r3, z3))

    def _to_canvas(self, r_mm, z_mm):
        # Caja diagrama: x=[8..184], y=[34..214], origen base en (58, 178)
        scale = 0.165
        px = int(round(58 + r_mm * scale))
        py = int(round(178 - z_mm * scale))
        px = max(12, min(180, px))
        py = max(38, min(208, py))
        return (px, py)

    def draw_position_mode(self, kin, q_deg, target_xyz, phi_deg, selected_row, step_mm, ik_ok, iman_on, force=False):
        if not self.tft:
            return
        screen_id = "JOG_POS"
        full = force or (self._last_screen != screen_id)
        if full:
            self._last_screen = screen_id
            self._prev_arm_pts = None
            self._prev_q1_pt = None
            self.clear_data_zone()
            # Marco del diagrama a la izquierda (dibujado PRIMERO antes del panel de ejes)
            self.tft.fill_rect(6, 32, 180, 182, NEGRO)
            self.tft.draw_rect(6, 32, 180, 182, CIAN)
            self.tft.text("DIAGRAMA BRAZO", 12, 36, CIAN, NEGRO)
            # Radar cenital Q1 en esquina sup. derecha del diagrama
            self.tft.draw_circle(162, 56, 16, GRIS_CLARO)
            self.tft.text("Q1", 154, 75, GRIS_CLARO, NEGRO)
            # Eje de suelo y pedestal base
            self.tft.hline(12, 178, 168, GRIS_CLARO)
            self.tft.fill_rect(48, 178, 20, 12, GRIS)
            self.set_footer("<>:Eje  OK:Sig/Iman  BACK:Atras")

        # Borrar SOLO la pose anterior del brazo para evitar parpadeo
        if self._prev_arm_pts is not None:
            pts = self._prev_arm_pts
            self.tft.line(58, 178, pts[0][0], pts[0][1], NEGRO, thickness=2)
            for idx in range(3):
                self.tft.line(pts[idx][0], pts[idx][1], pts[idx + 1][0], pts[idx + 1][1], NEGRO, thickness=3)
                self.tft.fill_circle(pts[idx][0], pts[idx][1], 4, NEGRO)
            self.tft.fill_circle(pts[3][0], pts[3][1], 4, NEGRO)
        if self._prev_q1_pt is not None:
            self.tft.line(162, 56, self._prev_q1_pt[0], self._prev_q1_pt[1], NEGRO, thickness=1)
            self.tft.fill_circle(self._prev_q1_pt[0], self._prev_q1_pt[1], 2, NEGRO)

        # Redibujar suelo por si algun eslabon cruzo la linea
        self.tft.hline(12, 178, 168, GRIS_CLARO)
        self.tft.draw_circle(162, 56, 16, GRIS_CLARO)

        # Calcular y dibujar pose actual en diagrama
        pts_mm = self._compute_arm_2d_points(kin, q_deg)
        pts_px = [self._to_canvas(r, z) for (r, z) in pts_mm]
        self.tft.line(58, 178, pts_px[0][0], pts_px[0][1], AMARILLO, thickness=2)
        link_colors = (CIAN, NARANJA, VERDE_RED)
        for idx in range(3):
            self.tft.line(pts_px[idx][0], pts_px[idx][1], pts_px[idx + 1][0], pts_px[idx + 1][1],
                          link_colors[idx], thickness=3)
        for idx in range(3):
            self.tft.fill_circle(pts_px[idx][0], pts_px[idx][1], 3, BLANCO)
        tcp_col = VERDE_RED if iman_on else ROJO_RED
        self.tft.fill_circle(pts_px[3][0], pts_px[3][1], 4, tcp_col)
        self._prev_arm_pts = pts_px

        # Aguja radar de Q1
        q1_rad = math.radians(q_deg[0])
        qx = int(round(162 + 13 * math.sin(q1_rad)))
        qy = int(round(56 - 13 * math.cos(q1_rad)))
        self.tft.line(162, 56, qx, qy, AMARILLO, thickness=1)
        self.tft.fill_circle(qx, qy, 2, AMARILLO)
        self._prev_q1_pt = (qx, qy)

        # Estado IK debajo del diagrama
        ik_txt = "IK: EN RANGO  " if ik_ok else "IK: FUERA LIM!"
        self.tft.text(ik_txt, 14, 198, VERDE_RED if ik_ok else ROJO_RED, NEGRO)

        # Panel derecho: Coordenadas editables
        rows = (
            ("X(mm)", "{:6.1f}".format(target_xyz[0])),
            ("Y(mm)", "{:6.1f}".format(target_xyz[1])),
            ("Z(mm)", "{:6.1f}".format(target_xyz[2])),
            ("Phi  ", "{:5.1f}g".format(phi_deg)),
            ("Iman ", "ON   " if iman_on else "OFF  "),
        )
        self.tft.text("OBJETIVO ({:.0f}mm)".format(step_mm), 192, 33, AMARILLO, GRIS_OSC)
        for i, (lbl, val) in enumerate(rows):
            y = 48 + i * 32
            sel = (i == selected_row)
            bg = NARANJA if sel else GRIS
            fg = NEGRO if sel else BLANCO
            self.tft.fill_rect(192, y, 122, 26, bg)
            self.tft.draw_rect(192, y, 122, 26, BLANCO if sel else GRIS_CLARO)
            pref = ">" if sel else " "
            self.tft.text("{}{}:{}".format(pref, lbl, val), 195, y + 9, fg, bg)

    # =================================================================
    # 5. MODO CALIBRACION (CEROS Y STUB PREPARADO)
    # =================================================================
    def draw_calibrate_mode(self, q_deg, ticks, cursor, status_msg, force=False):
        if not self.tft:
            return
        screen_id = "CAL"
        full = force or (self._last_screen != screen_id)
        if full:
            self._last_screen = screen_id
            self._last_cal_cursor = -1
            self.clear_data_zone()
            self.tft.text("MODO CALIBRACION (CEROS)", 10, 32, AMARILLO, GRIS_OSC)
            self.set_footer("OK:Ejecutar  ^v:Elegir  BACK:Salir")

        # Lectura en vivo de los 4 encoders (2x2 compacto arriba)
        self.tft.fill_rect(8, 44, 304, 36, NEGRO)
        self.tft.draw_rect(8, 44, 304, 36, GRIS_CLARO)
        self.tft.text("M1:{:5.1f}g ({:d})".format(q_deg[0], int(ticks[0]))[:18], 12, 49, CIAN, NEGRO)
        self.tft.text("M2:{:5.1f}g ({:d})".format(q_deg[1], int(ticks[1]))[:18], 164, 49, CIAN, NEGRO)
        self.tft.text("M3:{:5.1f}g ({:d})".format(q_deg[2], int(ticks[2]))[:18], 12, 63, BLANCO, NEGRO)
        self.tft.text("M4:{:5.1f}g ({:d})".format(q_deg[3], int(ticks[3]))[:18], 164, 63, BLANCO, NEGRO)

        # Ventana deslizable de 5 filas visibles
        start = max(0, min(cursor - 2, len(self.CAL_ITEMS) - 5))
        for row_idx in range(5):
            idx = start + row_idx
            y = 84 + row_idx * 22
            self._draw_button_row(8, y, 304, 20, self.CAL_ITEMS[idx], idx == cursor)

        # Barra de estado de calibracion
        self.tft.fill_rect(8, 196, 304, 18, NEGRO)
        self.tft.draw_rect(8, 196, 304, 18, NARANJA)
        self.tft.text(status_msg[:36], 12, 201, VERDE_RED, NEGRO)

    # =================================================================
    # 6. MODO CONTROL WI-FI
    # =================================================================
    def draw_wifi_control_mode(self, wifi_ok, ip_str, q_deg, xyz, iman_on, last_cmd, force=False):
        if not self.tft:
            return
        screen_id = "WIFI_CTRL"
        full = force or (self._last_screen != screen_id)
        if full:
            self._last_screen = screen_id
            self.clear_data_zone()
            self.tft.text("MODO CONTROL REMOTO WI-FI", 10, 32, AMARILLO, GRIS_OSC)
            self.set_footer("BACK:Desactivar Web y Volver")

        self.tft.fill_rect(10, 46, 300, 34, NEGRO)
        self.tft.draw_rect(10, 46, 300, 34, VERDE_RED if wifi_ok else ROJO_RED)
        if wifi_ok:
            self.tft.text("SERVIDOR ACTIVO", 16, 51, VERDE_RED, NEGRO)
            self.tft.text("URL: http://" + str(ip_str), 16, 65, CIAN, NEGRO)
        else:
            self.tft.text("SIN RED WI-FI", 16, 51, ROJO_RED, NEGRO)
            self.tft.text("Conecte Wi-Fi para control web", 16, 65, AMARILLO, NEGRO)

        self.tft.fill_rect(10, 86, 300, 88, NEGRO)
        self.tft.draw_rect(10, 86, 300, 88, GRIS_CLARO)
        self.tft.text("Q1:{:5.1f}  Q2:{:5.1f}".format(q_deg[0], q_deg[1]), 16, 94, BLANCO, NEGRO)
        self.tft.text("Q3:{:5.1f}  Q4:{:5.1f}".format(q_deg[2], q_deg[3]), 16, 110, BLANCO, NEGRO)
        self.tft.text("X:{:5.1f} Y:{:5.1f} Z:{:5.1f}".format(xyz[0], xyz[1], xyz[2]), 16, 130, CIAN, NEGRO)
        self.tft.text("Iman: " + ("ON " if iman_on else "OFF"), 16, 150, AMARILLO, NEGRO)

        self.tft.fill_rect(10, 180, 300, 30, NEGRO)
        self.tft.draw_rect(10, 180, 300, 30, NARANJA)
        self.tft.text("Cmd web: " + str(last_cmd)[:27], 16, 191, VERDE_RED, NEGRO)

    # =================================================================
    # 7. ESTADO DETALLADO DE RED WI-FI
    # =================================================================
    def draw_wifi_info(self, status_dict, wifi_ctrl_on, force=False):
        if not self.tft:
            return
        screen_id = "WIFI_INFO"
        full = force or (self._last_screen != screen_id)
        if full:
            self._last_screen = screen_id
            self.clear_data_zone()
            self.tft.text("ESTADO DE CONEXION WI-FI", 10, 34, AMARILLO, GRIS_OSC)
            self.set_footer("OK:Reconectar  BACK:Menu")

        connected = bool(status_dict.get('connected', False))
        state = status_dict.get('state', 'IDLE')
        ssid = status_dict.get('ssid', '')
        ip = status_dict.get('ip', 'SIN RED')
        port = status_dict.get('port', 80)

        self.tft.fill_rect(10, 52, 300, 152, NEGRO)
        self.tft.draw_rect(10, 52, 300, 152, VERDE_RED if connected else ROJO_RED)
        self.tft.text("Estado: " + ("CONECTADO" if connected else state), 18, 64,
                      VERDE_RED if connected else ROJO_RED, NEGRO)
        self.tft.text("SSID  : " + str(ssid)[:24], 18, 86, BLANCO, NEGRO)
        self.tft.text("IP    : " + str(ip)[:24], 18, 108, CIAN, NEGRO)
        self.tft.text("Puerto: HTTP/" + str(port), 18, 130, BLANCO, NEGRO)
        self.tft.text("Web   : " + ("HABILITADA" if wifi_ctrl_on else "SOLO LECTURA"), 18, 152,
                      VERDE_RED if wifi_ctrl_on else AMARILLO, NEGRO)
        self.tft.text("[OK] Forzar reconexion STA", 18, 180, NARANJA, NEGRO)
