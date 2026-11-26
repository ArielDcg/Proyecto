import sys
import math
import utime
from machine import Pin

try:
    import uselect as select
except ImportError:
    import select


RAD2DEG = 180.0 / math.pi
DEG2RAD = math.pi / 180.0


class MenuManager:
    """
    Menú por consola serial (Thonny Shell / monitor serie) para el brazo 4-DOF.
    Traducción a MicroPython de MenuManager.cpp / MenuManager.h.

    La lectura de comandos es NO bloqueante: se usa select.poll() sobre sys.stdin
    y se acumulan caracteres en un buffer hasta recibir un salto de línea, para
    no frenar los lazos de control mientras el usuario escribe.
    """

    def __init__(self, robotControl, sistema, limites):
        self._robotControl = robotControl
        self._sistema = sistema
        self.limites_corriente = limites

        # Referencias a los sensores (se inyectan con joinSensors)
        self.sensor_q = None
        self.sensor_q_dot = None
        self.sensor_i_meas = None

        # Control de tiempos
        self.telemetriaActiva = True
        self.ultimaTelemetria = 0
        self.ultimaRevisionColision = 0

        # Datalogger
        self.modoLogActivo = 0
        self.inicioLog = 0
        self.ultimoMuestreoLog = 0
        self.duracionLog = 0

        # Pin del relé / elevador
        self.pinElevador = None
        self._pinElevadorObj = None

        # Lectura serial no bloqueante
        self._buffer = ""
        self._poll = select.poll()
        self._poll.register(sys.stdin, select.POLLIN)

    # =================================================================
    # CONFIGURACIÓN
    # =================================================================
    def joinSensors(self, q, q_dot, i_meas, v_fuente=None):
        # Las listas se pasan por referencia en Python, así que se actualizan solas.
        # v_fuente es un float (inmutable): se ignora y se lee directamente
        # desde robotControl.sensor_v_fuente para obtener siempre el valor actual.
        self.sensor_q = q
        self.sensor_q_dot = q_dot
        self.sensor_i_meas = i_meas

    def setPinElevador(self, pin):
        self.pinElevador = pin
        self._pinElevadorObj = Pin(pin, Pin.OUT, value=0)

    # =================================================================
    # TELEMETRÍA
    # =================================================================
    def imprimirTelemetria(self):
        msActual = utime.ticks_ms()
        if self.telemetriaActiva and utime.ticks_diff(msActual, self.ultimaTelemetria) >= 500:
            self.ultimaTelemetria = msActual

            v = self._robotControl.sensor_v_fuente
            print("\n[FUENTE: {:.1f}V]".format(v))

            for i in range(4):
                print("M{} -> Angulo: {:7.2f}° | Vel: {:7.3f} | Corr: {:4.2f}A".format(
                    i + 1, self.sensor_q[i] * RAD2DEG, self.sensor_q_dot[i], self.sensor_i_meas[i]))

    # =================================================================
    # PROTECCIÓN POR SOBRECORRIENTE
    # =================================================================
    def revisarColisiones(self):
        msActual = utime.ticks_ms()
        if utime.ticks_diff(msActual, self.ultimaRevisionColision) >= 50:
            self.ultimaRevisionColision = msActual
            for i in range(4):
                if self.sensor_i_meas[i] > self.limites_corriente[i]:
                    self._robotControl.setMotor(i, 0, 'S')  # También guarda en NVS
                    print("\n[!] ALARMA DE COLISIÓN M{} [!] Corriente: {:.2f}A. Motor bloqueado por seguridad.".format(
                        i + 1, self.sensor_i_meas[i]))

    # =================================================================
    # LECTURA SERIAL NO BLOQUEANTE
    # =================================================================
    def _leerLinea(self):
        """Devuelve una línea completa si ya llegó, o None si aún no."""
        while self._poll.poll(0):
            ch = sys.stdin.read(1)
            if not ch:
                break
            if ch == '\n' or ch == '\r':
                if self._buffer:
                    linea = self._buffer
                    self._buffer = ""
                    return linea
                continue
            self._buffer += ch
            if len(self._buffer) > 128:  # Protección contra basura en el puerto
                self._buffer = ""
        return None

    @staticmethod
    def _floats(tokens):
        return [float(t) for t in tokens]

    # =================================================================
    # INTÉRPRETE DE COMANDOS
    # =================================================================
    def procesarComandosSeriales(self):
        linea = self._leerLinea()
        if linea is None:
            return

        cmd = linea.strip().upper()
        if not cmd:
            return

        try:
            self._ejecutarComando(cmd)
        except (ValueError, IndexError):
            print("[-] Comando mal formado:", cmd)

    def _ejecutarComando(self, cmd):
        rc = self._robotControl
        tokens = cmd.split()
        head = tokens[0]
        args = tokens[1:]

        # ==========================================
        # SISTEMA Y DEBUG
        # ==========================================
        if cmd == "S":
            for i in range(4):
                rc.setMotor(i, 0, 'S')
            print("\n[!!!] PARADA DE EMERGENCIA EJECUTADA Y POSICIÓN GUARDADA [!!!]")

        elif cmd == "P":
            self.telemetriaActiva = not self.telemetriaActiva
            print(">> Telemetria:", "ON" if self.telemetriaActiva else "OFF")

        elif cmd == "D":
            print("\n--- MODO DEBUG ANALÓGICO ---")
            for i in range(4):
                print("Canal {} (Motor {}) Corriente actual: {:.4f} A".format(i, i + 1, self.sensor_i_meas[i]))

        elif cmd in ("HELP", "?"):
            self.imprimirAyuda()

        # ==========================================
        # HARDWARE ADICIONAL
        # ==========================================
        elif cmd in ("E1", "EH"):
            if self._pinElevadorObj is not None:
                self._pinElevadorObj.value(1)
                print(">> Elevador/Relé: ACTIVADO")

        elif cmd in ("E0", "ED"):
            if self._pinElevadorObj is not None:
                self._pinElevadorObj.value(0)
                print(">> Elevador/Relé: DESACTIVADO")

        elif cmd[0] == "Z" and len(cmd) == 2:
            mid = ord(cmd[1]) - ord('1')
            if 0 <= mid <= 3:
                self._sistema.zeroEncoder(mid)
                print(">> Cero (Offset) establecido para M{}".format(mid + 1))

        elif cmd[0] == "R" and len(cmd) == 3:
            mid = ord(cmd[1]) - ord('1')
            estado = cmd[2] == '1'
            if 0 <= mid <= 3:
                if hasattr(self._sistema, "writeExpanderPin"):
                    self._sistema.writeExpanderPin(mid, not estado)
                    print(">> Relay {} -> {}".format(mid + 1, "ON" if estado else "OFF"))
                else:
                    print("[-] SystemConfig no tiene expansor de pines (writeExpanderPin).")

        # ==========================================
        # MOTORES MANUALES
        # ==========================================
        # Temporizado: T<id><H|A><pwm>,<ms>   ej: T1H30,500
        elif cmd[0] == "T" and ',' in cmd:
            mid = ord(cmd[1]) - ord('1')
            dr = cmd[2]
            comma = cmd.index(',')
            if 0 <= mid <= 3 and dr in ('H', 'A'):
                pwm = float(cmd[3:comma])
                ms = int(cmd[comma + 1:])
                rc.movMPWMT(mid, pwm, dr, ms)
                print(">> Motor temporizado: M{} -> Dir: {} | PWM: {:.1f} | ms: {}".format(mid + 1, dr, pwm, ms))

        # Continuo: <id><H|A|S>[pwm]   ej: 2H25 / 2S
        elif len(cmd) >= 2 and '1' <= cmd[0] <= '4':
            mid = ord(cmd[0]) - ord('1')
            dr = cmd[1]
            pwm = float(cmd[2:]) if len(cmd) > 2 else 0.0
            if dr in ('H', 'A', 'S'):
                rc.movMPWM(mid, pwm, dr)
                print(">> Motor manual: M{} -> Dir: {} | PWM: {:.1f}".format(mid + 1, dr, pwm))

        # ==========================================
        # LÍNEA, CÍRCULO, ARTICULAR (IK Y DLS)
        # ==========================================
        elif head == "MLJ":
            v = self._floats(args)
            if len(v) == 4:
                ok = rc.movLJc(v[0], v[1], v[2], v[3])
                print(">> MovLJc (Auto): X={:.1f}, Y={:.1f}, Z={:.1f}, Vel={:.1f}".format(*v))
            elif len(v) == 5:
                ok = rc.movLJc(v[0], v[1], v[2], v[3], v[4] * DEG2RAD)
                print(">> MovLJc (Phi): X={:.1f}, Y={:.1f}, Z={:.1f}, Vel={:.1f}, Phi={:.1f}°".format(*v))
            else:
                ok = None
                print("[-] Uso: MLJ x y z vel [phi]")
            self._reportar(ok)

        elif head == "ML":
            v = self._floats(args)
            if len(v) == 4:
                ok = rc.movL(v[0], v[1], v[2], v[3])
                print(">> MovL (IK Auto): X={:.1f}, Y={:.1f}, Z={:.1f}, Vel={:.1f}".format(*v))
            elif len(v) == 5:
                ok = rc.movL(v[0], v[1], v[2], v[3], v[4] * DEG2RAD)
                print(">> MovL (IK Phi): X={:.1f}, Y={:.1f}, Z={:.1f}, Vel={:.1f}, Phi={:.1f}°".format(*v))
            else:
                ok = None
                print("[-] Uso: ML x y z vel [phi]")
            self._reportar(ok)

        elif head == "MJ":
            v = self._floats(args)
            if len(v) == 4:
                ok = rc.movJ(v[0], v[1], v[2], v[3])
                print(">> MovJ (Auto): X={:.1f}, Y={:.1f}, Z={:.1f}, Vel={:.1f}".format(*v))
            elif len(v) == 5:
                # movJ en controlmanager.py recibe phi en GRADOS
                ok = rc.movJ(v[0], v[1], v[2], v[3], v[4])
                print(">> MovJ (Phi): X={:.1f}, Y={:.1f}, Z={:.1f}, Vel={:.1f}, Phi={:.1f}°".format(*v))
            else:
                ok = None
                print("[-] Uso: MJ x y z vel [phi]")
            self._reportar(ok)

        elif head == "MC":
            v = self._floats(args)
            if len(v) == 7:
                ok = rc.movC(*v)
                print(">> MovC (IK): Via({:.1f}, {:.1f}, {:.1f}) Fin({:.1f}, {:.1f}, {:.1f}) V={:.1f}".format(*v))
            elif len(v) == 8:
                ok = rc.movC(v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7] * DEG2RAD)
                print(">> MovC (IK Phi): Via({:.1f},{:.1f},{:.1f}) Fin({:.1f},{:.1f},{:.1f}) V={:.1f} Phi={:.1f}°".format(*v))
            else:
                ok = None
                print("[-] Uso: MC xv yv zv xf yf zf vel [phi]")
            self._reportar(ok)

        elif head == "MCJ":
            v = self._floats(args)
            if len(v) == 7:
                ok = rc.movCJc(*v)
                print(">> MovCJc (DLS): Via({:.1f}, {:.1f}, {:.1f}) Fin({:.1f}, {:.1f}, {:.1f}) V={:.1f}".format(*v))
            elif len(v) == 8:
                ok = rc.movCJc(v[0], v[1], v[2], v[3], v[4], v[5], v[6], v[7] * DEG2RAD)
                print(">> MovCJc (DLS Phi): Via({:.1f},{:.1f},{:.1f}) Fin({:.1f},{:.1f},{:.1f}) V={:.1f} Phi={:.1f}°".format(*v))
            else:
                ok = None
                print("[-] Uso: MCJ xv yv zv xf yf zf vel [phi]")
            self._reportar(ok)

        elif head == "MA":
            v = self._floats(args)
            if len(v) == 5:
                ok = rc.movA(v[0] * DEG2RAD, v[1] * DEG2RAD, v[2] * DEG2RAD, v[3] * DEG2RAD, v[4])
                print(">> Ejecutando MoveA: Q1={:.1f}°, Q2={:.1f}°, Q3={:.1f}°, Q4={:.1f}°, Vel={:.1f} °/s".format(*v))
                self._reportar(ok)
            else:
                print("[-] Uso: MA q1 q2 q3 q4 vel")

        elif head == "MZJ":
            v = self._floats(args)
            if len(v) == 3:
                ok = rc.movZJc(v[0], v[1], v[2] * DEG2RAD)
                print(">> MovZJc (DLS): Z={:.1f}, Vel={:.1f}, Phi={:.1f}°".format(*v))
                self._reportar(ok)
            else:
                print("[-] Uso: MZJ z vel phi")

        elif head == "MZ":
            v = self._floats(args)
            if len(v) == 3:
                ok = rc.movZ(v[0], v[1], v[2] * DEG2RAD)
                print(">> MovZ (IK): Z={:.1f}, Vel={:.1f}, Phi={:.1f}°".format(*v))
                self._reportar(ok)
            else:
                print("[-] Uso: MZ z vel phi")

        # ==========================================
        # HOME
        # ==========================================
        elif head in ("HZ", "HOMZ"):
            vel = float(args[0]) if args else 30.0
            ok = rc.homZ(vel)
            print(">> Ejecutando HomZ: Q={{0, 0, 0, 0}}, Vel={:.1f} °/s".format(vel))
            self._reportar(ok)

        elif head in ("H", "HOM"):
            vel = float(args[0]) if args else 30.0
            ok = rc.hom(vel)
            print(">> Ejecutando Hom: Q={{-90, 90, -90, 90}}, Vel={:.1f} °/s".format(vel))
            self._reportar(ok)

        # ==========================================
        # SINTONIZACIÓN Y GANANCIAS
        # ==========================================
        elif cmd == "TUNE":
            self.telemetriaActiva = False  # Evita mezclar mensajes en consola
            print("\n=================================================")
            print(" [!] COMANDO TUNE RECIBIDO")
            print(" [!] TELEMETRIA PAUSADA PARA EVITAR COLISIONES")
            print("=================================================\n")
            rc.startAutoTune()

        elif head == "SETGAIN":
            if len(args) == 5:
                mid = int(args[0])
                kp, ki, fup, fdown = self._floats(args[1:])
                if 1 <= mid <= 4:
                    rc.setGains(mid - 1, kp, ki, fup, fdown)
                    print(">> Ganancias M{} actualizadas: Kp={:.2f}, Ki={:.2f}, F_Up={:.1f}, F_Dn={:.1f}".format(
                        mid, kp, ki, fup, fdown))
            else:
                print("[-] Error sintaxis. Uso: SETGAIN <M1-4> <Kp> <Ki> <F_up> <F_down>")

        elif cmd == "GETGAINS":
            rc.printGains()

        # ==========================================
        # DATALOGGER (OSCILOSCOPIO)
        # ==========================================
        elif head == "LOG":
            if len(args) == 2:
                tipo = int(args[0])
                tiempo = int(args[1])
                if 1 <= tipo <= 3:
                    self.modoLogActivo = tipo
                    self.duracionLog = tiempo
                    self.inicioLog = utime.ticks_ms()
                    self.ultimoMuestreoLog = self.inicioLog
                    self.telemetriaActiva = False

                    print("\n--- INICIANDO DATALOGGER ---")
                    if tipo == 1:
                        print("Tiempo(ms),Q1(deg),Q2(deg),Q3(deg),Q4(deg)")
                    elif tipo == 2:
                        print("Tiempo(ms),V1(rad_s),V2(rad_s),V3(rad_s),V4(rad_s)")
                    else:
                        print("Tiempo(ms),I1(A),I2(A),I3(A),I4(A)")
            else:
                print("[-] Uso: LOG <1=Pos_Angular, 2=Velocidad, 3=Corriente> <tiempo_ms>")

        else:
            print("[-] Comando desconocido:", cmd, "(escribe HELP)")

    def _reportar(self, ok):
        if ok is False:
            print("[-] Movimiento rechazado: punto fuera de alcance o límite articular.")

    # =================================================================
    # DATALOGGER A 100 Hz
    # =================================================================
    def ejecutarLogDinamico(self):
        if self.modoLogActivo == 0:
            return

        t_actual = utime.ticks_ms()
        t_trans = utime.ticks_diff(t_actual, self.inicioLog)

        if utime.ticks_diff(t_actual, self.ultimoMuestreoLog) >= 10:
            self.ultimoMuestreoLog = t_actual
            if self.modoLogActivo == 1:
                q = self.sensor_q
                print("{},{:.2f},{:.2f},{:.2f},{:.2f}".format(
                    t_trans, q[0] * RAD2DEG, q[1] * RAD2DEG, q[2] * RAD2DEG, q[3] * RAD2DEG))
            elif self.modoLogActivo == 2:
                v = self.sensor_q_dot
                print("{},{:.3f},{:.3f},{:.3f},{:.3f}".format(t_trans, v[0], v[1], v[2], v[3]))
            elif self.modoLogActivo == 3:
                c = self.sensor_i_meas
                print("{},{:.3f},{:.3f},{:.3f},{:.3f}".format(t_trans, c[0], c[1], c[2], c[3]))

        if t_trans >= self.duracionLog:
            self.modoLogActivo = 0
            self.telemetriaActiva = True
            print("--- FIN DEL REGISTRO. Copia los datos para graficar ---")

    # =================================================================
    # AYUDA
    # =================================================================
    def imprimirAyuda(self):
        print("""
================== COMANDOS ==================
 S                 Parada de emergencia
 P                 Pausar/activar telemetria
 D                 Debug de corrientes
 E1 / E0           Elevador/rele ON / OFF
 Z<1-4>            Poner a cero encoder (ej: Z2)
 <1-4><H|A|S>[pwm] Motor manual (ej: 2H25, 2S)
 T<1-4><H|A><pwm>,<ms>  Motor temporizado (ej: T1H30,500)
 MA q1 q2 q3 q4 vel     Articular (grados, °/s)
 MJ x y z vel [phi]     IK punto a punto
 ML x y z vel [phi]     Linea (IK)
 MLJ x y z vel [phi]    Linea (Jacobiano DLS)
 MC xv yv zv xf yf zf vel [phi]   Circulo (IK)
 MCJ xv yv zv xf yf zf vel [phi]  Circulo (DLS)
 MZ z vel phi / MZJ z vel phi     Mover solo en Z
 H [vel] / HZ [vel]     Home / Home cero
 TUNE                   Auto-sintonia
 SETGAIN id kp ki fup fdown
 GETGAINS
 LOG <1|2|3> <ms>       Datalogger CSV
==============================================""")

    # =================================================================
    # CICLO PRINCIPAL DEL MENÚ
    # =================================================================
    def run(self):
        self.revisarColisiones()
        self.procesarComandosSeriales()

        if self.modoLogActivo == 0:
            self.imprimirTelemetria()

        self.ejecutarLogDinamico()
