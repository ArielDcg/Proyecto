import struct
import math
from machine import Pin, PWM, I2C, ADC, SPI, Encoder as HWEncoder
import esp32
import utime

# Direcciones I2C simplificadas
ADS1115_ADDR = 0x48

# Intentamos importar la librería del ADC (debe estar en el sistema de archivos del ESP32 si se usa)
try:
    from ads1x15 import ADS1115
    ADC_AVAILABLE = True
except ImportError:
    ADC_AVAILABLE = False


class Encoder:
    """
    Decodificador de Cuadratura por Hardware usando el periférico PCNT del ESP32-S3
    (machine.Encoder con cuadratura 4x, equivalente a ESP32Encoder::attachFullQuad).
    """
    _next_unit = 0

    def __init__(self, pinA, pinB, unit_id=None):
        if unit_id is None:
            unit_id = Encoder._next_unit
            Encoder._next_unit = (Encoder._next_unit + 1) % 4

        self.pinA = Pin(pinA, Pin.IN, Pin.PULL_UP)
        self.pinB = Pin(pinB, Pin.IN, Pin.PULL_UP)
        self._enc = HWEncoder(unit_id, self.pinA, self.pinB, phases=4, filter_ns=1000)
        self._offset = 0

    def get_count(self):
        return self._enc.value() + self._offset

    def set_count(self, val):
        self._offset = int(val) - self._enc.value()


class SystemConfig:
    def __init__(self, dimAnalog, pinAnalog, dimPWMLeft, pinPWMLeft, dimPWMRight, pinPWMRight,
                 dimI2C, pinI2C, dimQEncA, pinQEncA, dimQEncB, pinQEncB,
                 bauds=115200, dimSPI=0, pinSPI=None, dimCS=0, pinCS=None,
                 dimDigIn=0, pinDigIn=None, dimDigOut=0, pinDigOut=None):
        
        # Mapeo de pines (Listas o Tuplas de enteros)
        self._dimAnalog = dimAnalog; self._pinAnalog = pinAnalog or []
        self._dimPWMLeft = dimPWMLeft; self._pinPWMLeft = pinPWMLeft or []
        self._dimPWMRight = dimPWMRight; self._pinPWMRight = pinPWMRight or []
        self._dimI2C = dimI2C; self._pinI2C = pinI2C or []
        self._dimQEncA = dimQEncA; self._pinQEncA = pinQEncA or []
        self._dimQEncB = dimQEncB; self._pinQEncB = pinQEncB or []
        
        self._dimDigIn = dimDigIn; self._pinDigIn = pinDigIn or []
        self._dimDigOut = dimDigOut; self._pinDigOut = pinDigOut or []

        self._numEncoders = min(self._dimQEncA, 4)

        # Configuraciones externas de Hardware
        self._invMotor = []
        self._invEncoder = []
        self._ppr = []

        # Parámetros PWM
        self._pwmFreq = 20000

        # Parámetros ADC
        self._ads = None
        self._offsetsIS = []
        self._factor31ZY = 20.0
        self._factorJGY = 13.6

        # Parámetros Fuente
        self._pinVFuente = -1
        self._fFuente = 7.66
        self._adc_fuente = None

        # Instancias y Memoria
        self._encoders = []
        self._pwm_left_objs = []
        self._pwm_right_objs = []
        
        # esp32.NVS reemplaza a Preferences.h
        self._preferencias = esp32.NVS("robot")
        self._lastSavedEncoders = [0] * 4
        self._lastSaveTime = 0

        # Estados
        self._SerialStatus = True 
        self._ADSStatus = False
        self._I2CStatus = False
        
        self.i2c = None

        # HMI: Pantalla ST7789 y botonera fisica (ESP32-S3)
        self.tft = None
        self._spi = None
        self._tft_cfg = None
        self._dig_out_objs = []
        self._hmi_pin_cfg = None
        self._ok_pin = None
        self._back_pin = None
        self._keypad_col_pin = None
        self._keypad_objs = []
        self._btn_debounce_ms = 60
        self._long_press_ms = 650
        self._repeat_delay_ms = 350
        self._repeat_rate_ms = 140
        self._btn_state = {}

    def start(self):
        print("[+] System: MicroPython Init")

        # 1. Configuración I2C y ADC
        if self._dimI2C >= 2 and len(self._pinI2C) >= 2:
            self.i2c = I2C(0, scl=Pin(self._pinI2C[1]), sda=Pin(self._pinI2C[0]), freq=400000)
            self._I2CStatus = True
            
            # Escanear I2C para ver si existe el ADS1115
            devices = self.i2c.scan()
            if ADS1115_ADDR in devices and ADC_AVAILABLE:
                self._ads = ADS1115(self.i2c, address=ADS1115_ADDR)
                print("[+] ADS1115 (ADC) Detectado y Conectado OK.")
                self._ADSStatus = True
            else:
                print("[-] Info: ADS1115 no detectado o falta ads1x15.py.")
                self._ADSStatus = False

        # 2. Configuración de Encoders (Hardware PCNT) e Inyección NVS
        for i in range(self._numEncoders):
            enc = Encoder(self._pinQEncA[i], self._pinQEncB[i], unit_id=i)
            
            # Recuperar posición de NVS (manejo de error si la llave no existe)
            try:
                savedPos = self._preferencias.get_i32(f"E_{i}")
            except OSError:
                savedPos = 0
                
            enc.set_count(savedPos)
            self._encoders.append(enc)
            self._lastSavedEncoders[i] = savedPos
            
        print("[+] Encoders configurados y recuperados de NVS.")

        # 3. Configuración GPIO y PWM
        for pin in self._pinAnalog:
            Pin(pin, Pin.IN)
        for pin in self._pinDigIn:
            Pin(pin, Pin.IN, Pin.PULL_UP)
        self._dig_out_objs = []
        for pin in self._pinDigOut:
            self._dig_out_objs.append(Pin(pin, Pin.OUT, value=0))

        for pin in self._pinPWMLeft:
            p = PWM(Pin(pin), freq=self._pwmFreq, duty_u16=0)
            self._pwm_left_objs.append(p)
            
        for pin in self._pinPWMRight:
            p = PWM(Pin(pin), freq=self._pwmFreq, duty_u16=0)
            self._pwm_right_objs.append(p)

        if self._pinVFuente >= 0:
            self._adc_fuente = ADC(Pin(self._pinVFuente))
            self._adc_fuente.atten(ADC.ATTN_11DB) # Rango de 0 a ~3.3V

        # 4. Inicializacion segura de botonera HMI (OK/Back + matriz/keypad 5 botones)
        self._initHMIButtons()

        # 5. Inicializacion segura de TFT ST7789 por SPI
        if self._tft_cfg is not None:
            self._initTFT()

        print("[+] Pines PWM y GPIO configurados.")
        return True

    def _safe_pin(self, gpio, mode, pull=None, value=None):
        if gpio is None or gpio < 0:
            return None
        try:
            if pull is not None:
                return Pin(gpio, mode, pull)
            if value is not None:
                return Pin(gpio, mode, value=value)
            return Pin(gpio, mode)
        except Exception as exc:
            print(f"[-] Aviso GPIO {gpio} no disponible en esta placa: {exc}")
            return None

    def _initHMIButtons(self):
        cfg = self._hmi_pin_cfg
        if not cfg:
            return
        self._btn_state = {}
        self._keypad_objs = []
        now = utime.ticks_ms()

        def init_state(is_ok_back):
            return {
                'raw': False,
                'stable': False,
                'last_chg': now,
                'press_t': now,
                'long_sent': False,
                'last_rep': now,
                'is_ok_back': is_ok_back,
            }

        self._ok_pin = self._safe_pin(cfg['ok'], Pin.IN, Pin.PULL_UP)
        if self._ok_pin is not None:
            self._btn_state['OK'] = init_state(True)

        self._back_pin = self._safe_pin(cfg['back'], Pin.IN, Pin.PULL_UP)
        if self._back_pin is not None:
            self._btn_state['BACK'] = init_state(True)

        if cfg['col'] >= 0:
            self._keypad_col_pin = self._safe_pin(cfg['col'], Pin.OUT, value=0)

        names = ('UP', 'DOWN', 'LEFT', 'RIGHT', 'MODE')
        for idx, gpio in enumerate(cfg['keypad'][:5]):
            btn_name = names[idx]
            pin_obj = self._safe_pin(gpio, Pin.IN, Pin.PULL_UP)
            if pin_obj is not None:
                self._keypad_objs.append((btn_name, pin_obj))
                self._btn_state[btn_name] = init_state(False)

    def _initTFT(self):
        cfg = self._tft_cfg
        try:
            from st7789 import ST7789
            spi_kwargs = {
                'baudrate': cfg['baudrate'],
                'polarity': 1,
                'phase': 1,
                'sck': Pin(cfg['sck']),
                'mosi': Pin(cfg['mosi']),
            }
            if cfg['miso'] >= 0:
                spi_kwargs['miso'] = Pin(cfg['miso'])
            self._spi = SPI(cfg['spi_id'], **spi_kwargs)
            cs_pin = Pin(cfg['cs'], Pin.OUT, value=1) if cfg['cs'] >= 0 else None
            dc_pin = Pin(cfg['dc'], Pin.OUT, value=0)
            rst_pin = Pin(cfg['rst'], Pin.OUT, value=1) if cfg['rst'] >= 0 else None
            self.tft = ST7789(
                self._spi,
                cfg['width'],
                cfg['height'],
                reset=rst_pin,
                dc=dc_pin,
                cs=cs_pin,
                rotation=3,
            )
            self.tft.set_madctl(cfg['madctl'])
            print("[+] Pantalla ST7789 inicializada (SPI{}, {}x{}).".format(
                cfg['spi_id'], cfg['width'], cfg['height']))
        except Exception as exc:
            self.tft = None
            print(f"[-] Aviso: ST7789 no inicializada: {exc}")

    def pollHMIButtons(self):
        """Lectura no bloqueante con antirrebote (OK/BACK + keypad 5 botones)."""
        if not self._btn_state:
            return []
        if self._keypad_col_pin is not None:
            self._keypad_col_pin.value(0)

        now = utime.ticks_ms()
        events = []

        inputs = []
        if self._ok_pin is not None:
            inputs.append(('OK', self._ok_pin))
        if self._back_pin is not None:
            inputs.append(('BACK', self._back_pin))
        for btn_name, pin_obj in self._keypad_objs:
            inputs.append((btn_name, pin_obj))

        for name, pin_obj in inputs:
            st = self._btn_state[name]
            pressed = (pin_obj.value() == 0)
            if pressed != st['raw']:
                st['raw'] = pressed
                st['last_chg'] = now

            if utime.ticks_diff(now, st['last_chg']) >= self._btn_debounce_ms:
                if pressed != st['stable']:
                    st['stable'] = pressed
                    if pressed:
                        st['press_t'] = now
                        st['last_rep'] = now
                        st['long_sent'] = False
                        if not st['is_ok_back']:
                            events.append(name)
                    else:
                        if st['is_ok_back'] and not st['long_sent']:
                            events.append(name)
                elif pressed:
                    if st['is_ok_back']:
                        if not st['long_sent'] and utime.ticks_diff(now, st['press_t']) >= self._long_press_ms:
                            st['long_sent'] = True
                            events.append(name + '_LONG')
                    elif name in ('UP', 'DOWN', 'LEFT', 'RIGHT'):
                        if (utime.ticks_diff(now, st['press_t']) >= self._repeat_delay_ms and
                                utime.ticks_diff(now, st['last_rep']) >= self._repeat_rate_ms):
                            st['last_rep'] = now
                            events.append(name)
        return events

    def setDigitalOut(self, idx, state):
        if 0 <= idx < len(self._dig_out_objs):
            self._dig_out_objs[idx].value(1 if state else 0)

    def getDigitalOut(self, idx):
        if 0 <= idx < len(self._dig_out_objs):
            return bool(self._dig_out_objs[idx].value())
        return False

    def getDigitalOutPin(self, idx):
        if 0 <= idx < len(self._dig_out_objs):
            return self._dig_out_objs[idx]
        return None

    # =================================================================
    # MÉTODOS DE LECTURA DE ENCODERS
    # =================================================================

    def getEncoderTicks(self, id):
        if id < 0 or id >= self._numEncoders:
            return 0
        return self._encoders[id].get_count()

    def getAngle(self, id):
        if id < 0 or id >= self._numEncoders:
            return 0.0
            
        ticks = self._encoders[id].get_count()
        ppr_val = self._ppr[id] if (self._ppr and self._ppr[id] > 0) else 1.0
        angle_rad = (ticks / ppr_val) * 2.0 * math.pi
        
        if self._invEncoder and self._invEncoder[id]:
            angle_rad = -angle_rad
            
        return angle_rad

    def zeroEncoder(self, id):
        if id < 0 or id >= self._numEncoders:
            return
            
        self._encoders[id].set_count(0)
        self._preferencias.set_i32(f"O_{id}", 0)
        self._preferencias.set_i32(f"E_{id}", 0)
        self._preferencias.commit()
        self._lastSavedEncoders[id] = 0

    def savePositionsPeriodically(self, interval_ms):
        current_time = utime.ticks_ms()
        if utime.ticks_diff(current_time, self._lastSaveTime) >= interval_ms:
            self._lastSaveTime = current_time
            changed = False
            for i in range(self._numEncoders):
                currentCount = self._encoders[i].get_count()
                if currentCount != self._lastSavedEncoders[i]:
                    self._preferencias.set_i32(f"E_{i}", currentCount)
                    self._lastSavedEncoders[i] = currentCount
                    changed = True
            
            if changed:
                self._preferencias.commit()

    # =================================================================
    # MÉTODOS I2C
    # =================================================================

    def I2CScan(self):
        """Retorna una lista con las direcciones I2C encontradas (sin ulab)"""
        if not self.i2c:
            return []
        return list(self.i2c.scan())

    def getCurrent(self, id):
        if not self._ADSStatus or not self._ads:
            return 0.00
            
        physical_adc = id
        if id == 0: physical_adc = 1
        elif id == 1: physical_adc = 0

        if not self._offsetsIS or self._offsetsIS[physical_adc] <= 0.0:
            return 0.00
            
        vMedido = self._ads.read(rate=4, channel1=physical_adc) * 0.0001875
        vSinRuido = vMedido - self._offsetsIS[physical_adc]
        
        if vSinRuido < 0.03:
            return 0.00

        factor = self._factor31ZY if physical_adc == 0 else self._factorJGY
        corriente = vSinRuido * factor

        return 0.00 if corriente < 0.05 else corriente

    # =================================================================
    # MOTORES
    # =================================================================

    def applyMotor(self, id, porcentaje, dr):
        if id < 0 or id >= self._dimPWMLeft or id >= self._dimPWMRight:
            return

        porcentaje = max(0.0, min(100.0, float(porcentaje)))
        valPWM = int((porcentaje / 100.0) * 65535)

        if self._invMotor and self._invMotor[id]:
            pwm_izq = self._pwm_right_objs[id]
            pwm_der = self._pwm_left_objs[id]
        else:
            pwm_izq = self._pwm_left_objs[id]
            pwm_der = self._pwm_right_objs[id]

        if porcentaje == 0.0 or dr == 'S':
            pwm_izq.duty_u16(0)
            pwm_der.duty_u16(0)
            
            currentCount = self._encoders[id].get_count()
            if currentCount != self._lastSavedEncoders[id]:
                self._preferencias.set_i32(f"E_{id}", currentCount)
                self._preferencias.commit()
                self._lastSavedEncoders[id] = currentCount
                
        elif dr in ('H', 'R'):
            pwm_izq.duty_u16(0)
            pwm_der.duty_u16(valPWM)
        elif dr in ('A', 'L'):
            pwm_der.duty_u16(0)
            pwm_izq.duty_u16(valPWM)

    # =================================================================
    # FUENTE
    # =================================================================

    def getSourceVoltage(self):
        if self._pinVFuente < 0 or not self._adc_fuente:
            return 0.0
        val_adc = self._adc_fuente.read()
        return ((val_adc / 4095.0) * 3.3) * self._fFuente

    # =================================================================
    # GANANCIAS EN NVS
    # =================================================================
    
    def saveGains(self, id, kp, ki, fup, fdown):
        base = f"G{id}_"
        
        def save_float(key, value):
            buf = struct.pack('f', value)
            self._preferencias.set_blob(key, buf)

        save_float(base + "P", kp)
        save_float(base + "I", ki)
        save_float(base + "U", fup)
        save_float(base + "D", fdown)
        self._preferencias.commit()

    def loadGains(self, id, kp_def, ki_def, fup_def, fdown_def):
        base = f"G{id}_"
        buf = bytearray(4)

        def read_float(key, default):
            try:
                self._preferencias.get_blob(key, buf)
                return struct.unpack('f', buf)[0]
            except OSError:
                return default

        kp = read_float(base + "P", kp_def)
        ki = read_float(base + "I", ki_def)
        fup = read_float(base + "U", fup_def)
        fdown = read_float(base + "D", fdown_def)
        
        return kp, ki, fup, fdown

    # =================================================================
    # INYECCIÓN DE PARÁMETROS
    # =================================================================
    def setInvMotor(self, invMotorConfig):
        self._invMotor = invMotorConfig

    def setEncoderParams(self, invEncConfig, pprConfig):
        self._invEncoder = invEncConfig
        self._ppr = pprConfig

    def setPWMParams(self, freq):
        self._pwmFreq = freq

    def setADCParams(self, offsetsIS, factor31, factorJgy):
        self._offsetsIS = offsetsIS
        self._factor31ZY = factor31
        self._factorJGY = factorJgy

    def setPowerParams(self, pin, factor):
        self._pinVFuente = pin
        self._fFuente = factor

    def setTFTParams(self, sck, mosi, cs, dc, rst, miso=-1, spi_id=2, baudrate=40000000, width=320, height=240, madctl=0xA0):
        self._tft_cfg = {
            'spi_id': int(spi_id),
            'baudrate': int(baudrate),
            'sck': int(sck),
            'mosi': int(mosi),
            'miso': int(miso),
            'cs': int(cs),
            'dc': int(dc),
            'rst': int(rst),
            'width': int(width),
            'height': int(height),
            'madctl': int(madctl),
        }

    def setHMIButtons(self, ok_pin=-1, back_pin=-1, keypad_pins=None, keypad_col_pin=-1, debounce_ms=60, long_press_ms=650):
        self._hmi_pin_cfg = {
            'ok': int(ok_pin),
            'back': int(back_pin),
            'keypad': list(keypad_pins) if keypad_pins else [],
            'col': int(keypad_col_pin),
        }
        self._btn_debounce_ms = int(debounce_ms)
        self._long_press_ms = int(long_press_ms)
