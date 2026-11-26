import math
import utime


class MenuController:
    """
    Controlador MVC no bloqueante de la HMI del brazo 4-DOF (equivalente Python a MenuController C++).
    Orquesta navegacion fisica (OK/Back + keypad 5 botones), vista ST7789, Wi-Fi y ControlManager.
    """

    MAIN_MENU    = 'MAIN_MENU'
    JOG_SUBMENU  = 'JOG_SUBMENU'
    JOG_ANGULAR  = 'JOG_ANGULAR'
    JOG_POSITION = 'JOG_POSITION'
    CALIBRATE    = 'CALIBRATE'
    WIFI_CONTROL = 'WIFI_CONTROL'
    WIFI_INFO    = 'WIFI_INFO'

    def __init__(self, robot_control, kinematic, sistema, view, wifi=None, pin_elevador_idx=0):
        self._control = robot_control
        self._kin = kinematic
        self._sys = sistema
        self._view = view
        self._wifi = wifi
        self._pin_elev_idx = pin_elevador_idx

        self.state = self.MAIN_MENU
        self._main_cursor = 0
        self._jog_sub_cursor = 0
        self._jog_row = 0
        self._cal_cursor = 0

        self._step_deg = 5.0
        self._step_mm = 5.0
        self._jog_ang_speed = 25.0
        self._jog_pos_speed = 35.0

        self._pos_target_xyz = [0.0, 0.0, 0.0]
        self._pos_target_phi = 0.0
        self._pos_ik_ok = True

        self._cal_status = "Listo: elija articulacion"
        self._cal_stub_active = False
        self._cal_stub_phase = 0
        self._cal_stub_t0 = 0

        self._dirty_ui = True
        self._force_redraw = True
        self._last_tft_ms = 0
        self._tft_period_ms = 180

        if self._wifi is not None:
            self._wifi.set_callbacks(self.build_telemetry_snapshot, self.handle_web_command)

        if self._view is not None:
            wstatus = self._wifi.get_status() if self._wifi else {'connected': False, 'ip': 'SIN RED'}
            self._view.init_chrome(
                title="BRAZO 4-DOF ESP32-S3",
                wifi_ok=wstatus['connected'],
                ip_str=wstatus['ip'],
                v_fuente=self._control.sensor_v_fuente,
            )

    # =================================================================
    # HELPERS DE ESTADO DEL BRAZO Y HERRAMIENTA
    # =================================================================
    def _get_q_deg(self):
        return [math.degrees(self._control.sensor_q[i]) for i in range(4)]

    def _get_current_xyz_phi(self):
        q_deg = self._get_q_deg()
        T = self._kin.angle2Pos(q_deg[0], q_deg[1], q_deg[2], q_deg[3])
        xyz = [T[0][3], T[1][3], T[2][3]]
        phi = q_deg[1] + q_deg[2] + q_deg[3]
        return xyz, phi

    def _set_state(self, new_state):
        if new_state == self.state:
            return
        # Deshabilitar control remoto Web al salir del modo Wi-Fi
        if self._wifi is not None:
            self._wifi.set_control_enabled(new_state == self.WIFI_CONTROL)
        self.state = new_state
        self._dirty_ui = True
        self._force_redraw = True

    def _toggle_iman(self, explicit=None):
        current = self._sys.getDigitalOut(self._pin_elev_idx)
        new_val = (not current) if explicit is None else bool(explicit)
        self._sys.setDigitalOut(self._pin_elev_idx, new_val)
        self._dirty_ui = True
        return new_val

    def _sync_pos_target_from_robot(self):
        xyz, phi = self._get_current_xyz_phi()
        self._pos_target_xyz = xyz
        self._pos_target_phi = phi
        self._pos_ik_ok = True

    def _step_angular(self, joint_idx, direction):
        q_target = list(self._control.sensor_q)
        delta_rad = math.radians(self._step_deg * float(direction))
        cand = q_target[joint_idx] + delta_rad
        mn = self._control._min_angles[joint_idx]
        mx = self._control._max_angles[joint_idx]
        cand = max(mn, min(mx, cand))
        q_target[joint_idx] = cand
        ok = self._control.movA(q_target[0], q_target[1], q_target[2], q_target[3], self._jog_ang_speed)
        self._dirty_ui = True
        return ok

    def _step_cartesian(self, axis_idx, direction):
        """Calcula objetivo (X,Y,Z,Phi), valida IK + limites y envia movJ."""
        cand_xyz = list(self._pos_target_xyz)
        cand_phi = self._pos_target_phi
        if axis_idx in (0, 1, 2):
            cand_xyz[axis_idx] += self._step_mm * float(direction)
        elif axis_idx == 3:
            cand_phi += self._step_deg * float(direction)
        else:
            return False

        ok_ik, t1, t2, t3, t4 = self._kin.pos2Angle_relative(
            cand_xyz[0], cand_xyz[1], cand_xyz[2], cand_phi, elbowUp=True
        )
        if not ok_ik:
            self._pos_ik_ok = False
            self._dirty_ui = True
            return False

        rads = (math.radians(t1), math.radians(t2), math.radians(t3), math.radians(t4))
        for i in range(4):
            if rads[i] < self._control._min_angles[i] or rads[i] > self._control._max_angles[i]:
                self._pos_ik_ok = False
                self._dirty_ui = True
                return False

        moved = self._control.movJ(
            cand_xyz[0], cand_xyz[1], cand_xyz[2],
            self._jog_pos_speed, phi_val=cand_phi, elbowUp=True
        )
        if moved:
            self._pos_target_xyz = cand_xyz
            self._pos_target_phi = cand_phi
            self._pos_ik_ok = True
        else:
            self._pos_ik_ok = False
        self._dirty_ui = True
        return moved

    # =================================================================
    # RUTINA NO BLOQUEANTE DE CALIBRACION (CEROS + STUB EXTENSIBLE)
    # =================================================================
    def _zero_joint(self, idx):
        self._sys.zeroEncoder(idx)
        self._control.syncJointZero(idx)
        self._cal_status = "Cero fijado en M{}".format(idx + 1)
        self._dirty_ui = True

    def _zero_all(self):
        for i in range(4):
            self._sys.zeroEncoder(i)
        self._control.syncJointZero(None)
        self._cal_status = "Cero Global (M1-M4) OK"
        self._dirty_ui = True

    def _start_calibration_stub(self):
        self._cal_stub_active = True
        self._cal_stub_phase = 1
        self._cal_stub_t0 = utime.ticks_ms()
        self._cal_status = "Stub Cal: fase 1/2..."
        self._dirty_ui = True

    def _update_calibration_stub(self, now):
        if not self._cal_stub_active:
            return
        elapsed = utime.ticks_diff(now, self._cal_stub_t0)
        if self._cal_stub_phase == 1 and elapsed >= 350:
            self._control.stopRobot()
            self._cal_stub_phase = 2
            self._cal_stub_t0 = now
            self._cal_status = "Stub Cal: listo (ampl.)"
            self._dirty_ui = True
        elif self._cal_stub_phase == 2 and elapsed >= 700:
            self._cal_stub_active = False
            self._cal_stub_phase = 0

    def _execute_cal_item(self, idx):
        if 0 <= idx <= 3:
            self._zero_joint(idx)
        elif idx == 4:
            self._zero_all()
        elif idx == 5:
            self._control.homZ(25.0)
            self._cal_status = "Moviendo a Home Cero..."
            self._dirty_ui = True
        elif idx == 6:
            self._start_calibration_stub()

    # =================================================================
    # MANEJO DE EVENTOS FISICOS (OK / BACK + KEYPAD 5 BOTONES)
    # =================================================================
    def handle_event(self, ev):
        if ev == 'MODE':
            self._control.stopRobot()
            self._cal_stub_active = False
            self._dirty_ui = True
            return

        if ev == 'BACK_LONG':
            self._control.stopRobot()
            self._cal_stub_active = False
            self._set_state(self.MAIN_MENU)
            return

        if self.state == self.MAIN_MENU:
            if ev == 'UP':
                self._main_cursor = (self._main_cursor - 1) % 4
                self._dirty_ui = True
            elif ev in ('DOWN', 'OK_LONG'):
                self._main_cursor = (self._main_cursor + 1) % 4
                self._dirty_ui = True
            elif ev == 'OK':
                if self._main_cursor == 0:
                    self._set_state(self.CALIBRATE)
                elif self._main_cursor == 1:
                    self._set_state(self.JOG_SUBMENU)
                elif self._main_cursor == 2:
                    self._set_state(self.WIFI_CONTROL)
                elif self._main_cursor == 3:
                    self._set_state(self.WIFI_INFO)
            elif ev == 'BACK':
                self._control.stopRobot()
                self._dirty_ui = True

        elif self.state == self.JOG_SUBMENU:
            if ev == 'UP':
                self._jog_sub_cursor = (self._jog_sub_cursor - 1) % 3
                self._dirty_ui = True
            elif ev in ('DOWN', 'OK_LONG'):
                self._jog_sub_cursor = (self._jog_sub_cursor + 1) % 3
                self._dirty_ui = True
            elif ev == 'OK':
                if self._jog_sub_cursor == 0:
                    self._jog_row = 0
                    self._set_state(self.JOG_ANGULAR)
                elif self._jog_sub_cursor == 1:
                    self._jog_row = 0
                    self._sync_pos_target_from_robot()
                    self._set_state(self.JOG_POSITION)
                elif self._jog_sub_cursor == 2:
                    self._control.hom(25.0)
                    self._dirty_ui = True
            elif ev == 'BACK':
                self._set_state(self.MAIN_MENU)

        elif self.state == self.JOG_ANGULAR:
            if ev == 'UP':
                self._jog_row = (self._jog_row - 1) % 5
                self._dirty_ui = True
            elif ev == 'DOWN':
                self._jog_row = (self._jog_row + 1) % 5
                self._dirty_ui = True
            elif ev == 'LEFT':
                if self._jog_row < 4:
                    self._step_angular(self._jog_row, -1)
                else:
                    self._toggle_iman(False)
            elif ev == 'RIGHT':
                if self._jog_row < 4:
                    self._step_angular(self._jog_row, 1)
                else:
                    self._toggle_iman(True)
            elif ev == 'OK':
                if self._jog_row == 4:
                    self._toggle_iman()
                else:
                    self._jog_row = (self._jog_row + 1) % 5
                    self._dirty_ui = True
            elif ev == 'OK_LONG':
                self._step_deg = 10.0 if self._step_deg == 5.0 else 5.0
                self._dirty_ui = True
            elif ev == 'BACK':
                self._set_state(self.JOG_SUBMENU)

        elif self.state == self.JOG_POSITION:
            if ev == 'UP':
                self._jog_row = (self._jog_row - 1) % 5
                self._dirty_ui = True
            elif ev == 'DOWN':
                self._jog_row = (self._jog_row + 1) % 5
                self._dirty_ui = True
            elif ev == 'LEFT':
                if self._jog_row < 4:
                    self._step_cartesian(self._jog_row, -1)
                else:
                    self._toggle_iman(False)
            elif ev == 'RIGHT':
                if self._jog_row < 4:
                    self._step_cartesian(self._jog_row, 1)
                else:
                    self._toggle_iman(True)
            elif ev == 'OK':
                if self._jog_row == 4:
                    self._toggle_iman()
                else:
                    self._jog_row = (self._jog_row + 1) % 5
                    self._dirty_ui = True
            elif ev == 'OK_LONG':
                self._step_mm = 10.0 if self._step_mm == 5.0 else 5.0
                self._dirty_ui = True
            elif ev == 'BACK':
                self._set_state(self.JOG_SUBMENU)

        elif self.state == self.CALIBRATE:
            if ev == 'UP':
                self._cal_cursor = (self._cal_cursor - 1) % 7
                self._dirty_ui = True
            elif ev in ('DOWN', 'OK_LONG'):
                self._cal_cursor = (self._cal_cursor + 1) % 7
                self._dirty_ui = True
            elif ev == 'OK':
                self._execute_cal_item(self._cal_cursor)
            elif ev == 'BACK':
                self._set_state(self.MAIN_MENU)

        elif self.state == self.WIFI_CONTROL:
            if ev == 'OK':
                self._toggle_iman()
            elif ev == 'BACK':
                self._set_state(self.MAIN_MENU)

        elif self.state == self.WIFI_INFO:
            if ev == 'OK' and self._wifi is not None:
                self._wifi.start_connect()
                self._dirty_ui = True
            elif ev == 'BACK':
                self._set_state(self.MAIN_MENU)

    # =================================================================
    # INTERFAZ TELEMETRIA Y COMANDOS HTTP PARA WIFIMANAGER
    # =================================================================
    def build_telemetry_snapshot(self):
        q_deg = self._get_q_deg()
        xyz, phi = self._get_current_xyz_phi()
        wstatus = self._wifi.get_status() if self._wifi else {'connected': False, 'ip': 'SIN RED', 'last_cmd': '-'}
        return {
            'wifi_ok': wstatus['connected'],
            'ip': wstatus['ip'],
            'wifi_ctrl': bool(self._wifi and self._wifi.wifi_control_enabled),
            'modo': self.state,
            'v_fuente': round(float(self._control.sensor_v_fuente), 2),
            'iman': self._sys.getDigitalOut(self._pin_elev_idx),
            'q_deg': [round(v, 2) for v in q_deg],
            'i_meas': [round(float(v), 2) for v in self._control.sensor_i_meas],
            'xyz': [round(v, 1) for v in xyz],
            'phi': round(phi, 1),
            'ik_ok': self._pos_ik_ok,
            'last_cmd': wstatus.get('last_cmd', '-'),
        }

    def handle_web_command(self, params):
        act = params.get('act', '')
        if act == 'stop':
            self._control.stopRobot()
            self._dirty_ui = True
            return True, "Robot detenido"

        if act == 'home':
            ok = self._control.hom(25.0)
            self._dirty_ui = True
            return bool(ok), "Home iniciado" if ok else "Error en Home"

        if act == 'iman':
            val = params.get('val', 'toggle')
            if val in ('1', 'on', 'true'):
                st = self._toggle_iman(True)
            elif val in ('0', 'off', 'false'):
                st = self._toggle_iman(False)
            else:
                st = self._toggle_iman(None)
            return True, "Iman ON" if st else "Iman OFF"

        if act == 'jog_q':
            try:
                axis = int(params.get('axis', -1))
                d = int(params.get('dir', 0))
            except ValueError:
                return False, "Parametros invalidos"
            if axis < 0 or axis > 3 or d not in (-1, 1):
                return False, "Eje o direccion invalida"
            ok = self._step_angular(axis, d)
            return bool(ok), "Jog Q{} OK".format(axis + 1) if ok else "Limite alcanzado"

        if act == 'jog_xyz':
            try:
                axis = int(params.get('axis', -1))
                d = int(params.get('dir', 0))
            except ValueError:
                return False, "Parametros invalidos"
            if axis < 0 or axis > 3 or d not in (-1, 1):
                return False, "Eje o direccion invalida"
            self._sync_pos_target_from_robot()
            ok = self._step_cartesian(axis, d)
            return bool(ok), "Jog XYZ OK" if ok else "Fuera de rango IK"

        if act == 'zero':
            ax = params.get('axis', 'all')
            if ax == 'all':
                self._zero_all()
                return True, "Cero global OK"
            try:
                idx = int(ax)
            except ValueError:
                return False, "Eje invalido"
            if 0 <= idx <= 3:
                self._zero_joint(idx)
                return True, "Cero M{} OK".format(idx + 1)
            return False, "Indice fuera de rango"

        return False, "Comando desconocido"

    # =================================================================
    # ACTUALIZACION PRINCIPAL NO BLOQUEANTE (LLAMADA EN loop())
    # =================================================================
    def update(self):
        now = utime.ticks_ms()

        # 1. Eventos fisicos antirrebote
        for ev in self._sys.pollHMIButtons():
            self.handle_event(ev)

        # 2. Paso no bloqueante de stub de calibracion (si activo)
        self._update_calibration_stub(now)

        # 3. Maquina de estados Wi-Fi STA + servidor HTTP no bloqueante
        if self._wifi is not None:
            self._wifi.update()

        # 4. Refresco desacoplado de TFT ST7789 (180 ms o ante eventos)
        if self._view is not None and (
            self._dirty_ui or utime.ticks_diff(now, self._last_tft_ms) >= self._tft_period_ms
        ):
            self._last_tft_ms = now
            force = self._force_redraw
            self._dirty_ui = False
            self._force_redraw = False
            self._render_current_screen(force=force)

    def _render_current_screen(self, force=False):
        wstatus = self._wifi.get_status() if self._wifi else {
            'connected': False, 'state': 'OFF', 'ssid': '', 'ip': 'SIN RED', 'port': 80, 'last_cmd': '-'
        }
        self._view.update_header_status(
            wstatus['connected'], wstatus['ip'], self._control.sensor_v_fuente
        )
        iman_on = self._sys.getDigitalOut(self._pin_elev_idx)

        if self.state == self.MAIN_MENU:
            ctrl_on = bool(self._wifi and self._wifi.wifi_control_enabled)
            self._view.draw_main_menu(self._main_cursor, wstatus['connected'], wstatus['ip'], ctrl_on, iman_on, force=force)
        elif self.state == self.JOG_SUBMENU:
            self._view.draw_jog_submenu(self._jog_sub_cursor, force=force)
        elif self.state == self.JOG_ANGULAR:
            q_deg = self._get_q_deg()
            min_deg = [math.degrees(v) for v in self._control._min_angles]
            max_deg = [math.degrees(v) for v in self._control._max_angles]
            self._view.draw_jog_angular(
                q_deg, self._control.sensor_i_meas, min_deg, max_deg,
                self._jog_row, self._step_deg, iman_on, force=force
            )
        elif self.state == self.JOG_POSITION:
            q_deg = self._get_q_deg()
            self._view.draw_position_mode(
                self._kin, q_deg, self._pos_target_xyz, self._pos_target_phi,
                self._jog_row, self._step_mm, self._pos_ik_ok, iman_on, force=force
            )
        elif self.state == self.CALIBRATE:
            q_deg = self._get_q_deg()
            ticks = [self._sys.getEncoderTicks(i) for i in range(4)]
            self._view.draw_calibrate_mode(q_deg, ticks, self._cal_cursor, self._cal_status, force=force)
        elif self.state == self.WIFI_CONTROL:
            q_deg = self._get_q_deg()
            xyz, _ = self._get_current_xyz_phi()
            self._view.draw_wifi_control_mode(
                wstatus['connected'], wstatus['ip'], q_deg, xyz, iman_on,
                wstatus.get('last_cmd', '-'), force=force
            )
        elif self.state == self.WIFI_INFO:
            ctrl_on = bool(self._wifi and self._wifi.wifi_control_enabled)
            self._view.draw_wifi_info(wstatus, ctrl_on, force=force)
