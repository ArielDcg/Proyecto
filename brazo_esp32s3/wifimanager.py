try:
    import ujson as json
except ImportError:
    import json

try:
    import usocket as socket
except ImportError:
    import socket

import network
import utime


def _url_decode(txt):
    out = []
    i = 0
    n = len(txt)
    while i < n:
        ch = txt[i]
        if ch == '+':
            out.append(' ')
            i += 1
        elif ch == '%' and i + 2 < n:
            try:
                out.append(chr(int(txt[i + 1:i + 3], 16)))
                i += 3
                continue
            except ValueError:
                pass
            out.append(ch)
            i += 1
        else:
            out.append(ch)
            i += 1
    return ''.join(out)


def _parse_query(path):
    params = {}
    if '?' not in path:
        return path, params
    route, qs = path.split('?', 1)
    for pair in qs.split('&'):
        if not pair:
            continue
        if '=' in pair:
            k, v = pair.split('=', 1)
            params[_url_decode(k)] = _url_decode(v)
        else:
            params[_url_decode(pair)] = ''
    return route, params


class WifiManager:
    """
    Gestor Wi-Fi STA y servidor HTTP 100% no bloqueante para ESP32-S3.
    Sustituye los bucles con time.sleep() y conn.settimeout() de Final.py.
    """

    def __init__(self, ssid="", password="", port=80, connect_timeout_ms=10000, auto_connect=True):
        self.ssid = ssid or ""
        self.password = password or ""
        self.port = int(port)
        self.connect_timeout_ms = int(connect_timeout_ms)

        self.state = 'IDLE'
        self.connected = False
        self.ip_local = 'SIN RED'
        self.wifi_control_enabled = False
        self.last_cmd = 'Ninguno'

        self._wlan = None
        self._srv = None
        self._clients = []  # lista de [conn, t_inicio_ms, buffer_bytes]
        self._connect_start_ms = 0
        self._telemetry_cb = None
        self._command_cb = None

        if auto_connect and self.ssid:
            self.start_connect()

    def set_callbacks(self, telemetry_cb, command_cb):
        self._telemetry_cb = telemetry_cb
        self._command_cb = command_cb

    def set_control_enabled(self, enabled):
        self.wifi_control_enabled = bool(enabled)

    def start_connect(self):
        """Inicia conexion Wi-Fi STA sin bloquear el lazo principal."""
        if not self.ssid:
            self.state = 'IDLE'
            self.connected = False
            self.ip_local = 'SIN SSID'
            return
        try:
            if self._wlan is None:
                self._wlan = network.WLAN(network.STA_IF)
            self._wlan.active(True)
            if not self._wlan.isconnected():
                self._wlan.connect(self.ssid, self.password)
                self.state = 'CONNECTING'
                self.connected = False
                self.ip_local = 'CONECTANDO...'
                self._connect_start_ms = utime.ticks_ms()
            else:
                self.ip_local = self._wlan.ifconfig()[0]
                self.connected = True
                self.state = 'CONNECTED'
                self._ensure_server()
        except Exception as exc:
            self.state = 'ERROR'
            self.connected = False
            self.ip_local = 'ERR WIFI'
            print(f"[-] Error iniciando Wi-Fi STA: {exc}")

    def _ensure_server(self):
        if self._srv is not None:
            return
        try:
            srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            srv.bind(('0.0.0.0', self.port))
            srv.listen(4)
            srv.setblocking(False)
            self._srv = srv
            print("[+] Servidor HTTP no bloqueante activo en http://{}:{}/".format(
                self.ip_local, self.port))
        except Exception as exc:
            self._srv = None
            print(f"[-] No se pudo abrir servidor HTTP: {exc}")

    def get_status(self):
        return {
            'connected': self.connected,
            'state': self.state,
            'ssid': self.ssid,
            'ip': self.ip_local,
            'port': self.port,
            'ctrl_enabled': self.wifi_control_enabled,
            'last_cmd': self.last_cmd,
        }

    def update(self):
        """Sondea estado STA y atiende clientes HTTP de forma no bloqueante."""
        now = utime.ticks_ms()
        if self._wlan is not None:
            try:
                if self._wlan.isconnected():
                    ip = self._wlan.ifconfig()[0]
                    if not self.connected:
                        print(f"[+] Wi-Fi conectado | IP: {ip}")
                    self.ip_local = ip
                    self.connected = True
                    self.state = 'CONNECTED'
                    self._ensure_server()
                else:
                    self.connected = False
                    if self.state == 'CONNECTING':
                        if utime.ticks_diff(now, self._connect_start_ms) >= self.connect_timeout_ms:
                            self.state = 'ERROR'
                            self.ip_local = 'SIN RED'
                    elif self.state == 'CONNECTED':
                        self.state = 'IDLE'
                        self.ip_local = 'SIN RED'
            except Exception:
                self.connected = False

        if self._srv is not None:
            for _ in range(2):
                try:
                    conn, _addr = self._srv.accept()
                    conn.setblocking(False)
                    self._clients.append([conn, now, b""])
                except OSError:
                    break

        self._poll_clients(now)

    def _poll_clients(self, now):
        if not self._clients:
            return
        remaining = []
        for entry in self._clients:
            conn, t0, buf = entry
            done = False
            try:
                chunk = conn.recv(1024)
                if chunk:
                    buf += chunk
                    entry[2] = buf
                elif chunk == b"":
                    # Cliente cerro o envio completo si ya hay cabecera
                    if buf:
                        self._dispatch_request(conn, buf)
                    done = True
            except OSError:
                # EAGAIN / sin bytes nuevos todavia
                pass

            if not done and (b"\r\n\r\n" in buf or b"\n\n" in buf or (len(buf) > 0 and b"\n" in buf)):
                self._dispatch_request(conn, buf)
                done = True

            if not done and utime.ticks_diff(now, t0) >= 350:
                done = True

            if done:
                try:
                    conn.close()
                except Exception:
                    pass
            else:
                remaining.append(entry)
        self._clients = remaining

    def _send_all(self, conn, payload):
        view = memoryview(payload)
        sent = 0
        total = len(payload)
        attempts = 0
        while sent < total and attempts < 32:
            attempts += 1
            try:
                n = conn.send(view[sent:sent + 1024])
                if n is None or n == 0:
                    break
                sent += n
            except OSError:
                break

    def _send_json(self, conn, status_line, obj):
        body = json.dumps(obj)
        resp = (
            status_line + "\r\n"
            "Content-Type: application/json\r\n"
            "Access-Control-Allow-Origin: *\r\n"
            "Connection: close\r\n\r\n" + body
        ).encode('utf-8')
        self._send_all(conn, resp)

    def _dispatch_request(self, conn, raw_bytes):
        req_text = raw_bytes.decode('utf-8', 'ignore')
        first_line = req_text.split('\r\n', 1)[0].split('\n', 1)[0]
        parts = first_line.split(' ')
        raw_path = parts[1] if len(parts) >= 2 else '/'
        route, params = _parse_query(raw_path)

        if route == '/datos':
            data = self._telemetry_cb() if self._telemetry_cb else {'wifi_ok': self.connected}
            self._send_json(conn, "HTTP/1.1 200 OK", data)
            return

        if route == '/cmd':
            act = params.get('act', '')
            if not act:
                self._send_json(conn, "HTTP/1.1 400 Bad Request", {'ok': False, 'err': 'Falta act'})
                return
            # La parada de emergencia siempre esta permitida en cualquier modo
            if act != 'stop' and not self.wifi_control_enabled:
                self._send_json(conn, "HTTP/1.1 403 Forbidden", {
                    'ok': False,
                    'err': 'Active Modo Control Wi-Fi en el menu local'
                })
                return
            if self._command_cb is None:
                self._send_json(conn, "HTTP/1.1 500 Internal Server Error", {'ok': False, 'err': 'Sin manejador'})
                return
            ok, msg = self._command_cb(params)
            self.last_cmd = act + (" OK" if ok else " ERR")
            status = "HTTP/1.1 200 OK" if ok else "HTTP/1.1 400 Bad Request"
            self._send_json(conn, status, {'ok': bool(ok), 'msg': msg})
            return

        html = self._build_html()
        hdr = "HTTP/1.1 200 OK\r\nContent-Type: text/html; charset=utf-8\r\nConnection: close\r\n\r\n"
        self._send_all(conn, (hdr + html).encode('utf-8'))

    def _build_html(self):
        return (
            "<!DOCTYPE html><html><head><meta charset='UTF-8'>"
            "<meta name='viewport' content='width=device-width,initial-scale=1'>"
            "<title>Brazo 4-DOF ESP32-S3</title>"
            "<style>"
            "body{font-family:Segoe UI,sans-serif;background:linear-gradient(135deg,#ff9900,#ff4500);margin:0;padding:16px;color:#222;}"
            "h2{color:#fff;text-align:center;margin:4px 0 14px;text-shadow:1px 1px 3px rgba(0,0,0,.3);}"
            ".grid{display:flex;gap:14px;flex-wrap:wrap;justify-content:center;max-width:920px;margin:auto;}"
            ".card{background:rgba(255,255,255,.96);border-radius:14px;padding:16px;box-shadow:0 8px 18px rgba(0,0,0,.2);flex:1;min-width:270px;}"
            ".card h3{color:#e65100;margin-top:0;border-bottom:2px solid #ff9800;padding-bottom:6px;}"
            ".row{display:flex;justify-content:space-between;align-items:center;margin:6px 0;gap:6px;}"
            "button{padding:7px 12px;border:none;border-radius:8px;background:#ff6d00;color:#fff;font-weight:bold;cursor:pointer;}"
            "button.sec{background:#455a64;}button.ok{background:#2e7d32;}button.stop{background:#c62828;width:100%;padding:12px;font-size:1.05em;margin-top:8px;}"
            ".badge{display:inline-block;padding:4px 10px;border-radius:12px;color:#fff;font-weight:bold;font-size:.85em;}"
            "</style></head><body>"
            "<h2>Panel Brazo Robotico 4-DOF (ESP32-S3)</h2>"
            "<div class='grid'>"
            "<div class='card'><h3>Estado y Telemetria</h3>"
            "<p>Modo: <strong id='modo'>--</strong> | Control Web: <span id='wctrl' class='badge'>--</span></p>"
            "<p>Fuente: <strong id='vf'>0.0</strong> V | Electroiman: <strong id='iman'>OFF</strong></p>"
            "<p>TCP (mm): X=<strong id='x'>0</strong> Y=<strong id='y'>0</strong> Z=<strong id='z'>0</strong> | Phi=<strong id='phi'>0</strong>&deg;</p>"
            "<p>Articulaciones (&deg;): <strong id='qs'>0, 0, 0, 0</strong></p>"
            "<p>Ultimo cmd: <strong id='lcmd'>--</strong></p>"
            "<div class='row'><button class='sec' onclick=\"cmd('act=home')\">Home (H)</button>"
            "<button class='ok' onclick=\"cmd('act=iman&val=toggle')\">Electroiman ON/OFF</button></div>"
            "<button class='stop' onclick=\"cmd('act=stop')\">PARADA DE EMERGENCIA (STOP)</button>"
            "</div>"
            "<div class='card'><h3>Jogging Remoto</h3>"
            "<div class='row'><span>Q1 Base</span><div><button onclick=\"cmd('act=jog_q&axis=0&dir=-1')\">-</button> <button onclick=\"cmd('act=jog_q&axis=0&dir=1')\">+</button></div></div>"
            "<div class='row'><span>Q2 Hombro</span><div><button onclick=\"cmd('act=jog_q&axis=1&dir=-1')\">-</button> <button onclick=\"cmd('act=jog_q&axis=1&dir=1')\">+</button></div></div>"
            "<div class='row'><span>Q3 Codo</span><div><button onclick=\"cmd('act=jog_q&axis=2&dir=-1')\">-</button> <button onclick=\"cmd('act=jog_q&axis=2&dir=1')\">+</button></div></div>"
            "<div class='row'><span>Q4 Muneca</span><div><button onclick=\"cmd('act=jog_q&axis=3&dir=-1')\">-</button> <button onclick=\"cmd('act=jog_q&axis=3&dir=1')\">+</button></div></div>"
            "<hr>"
            "<div class='row'><span>Eje X</span><div><button onclick=\"cmd('act=jog_xyz&axis=0&dir=-1')\">-</button> <button onclick=\"cmd('act=jog_xyz&axis=0&dir=1')\">+</button></div></div>"
            "<div class='row'><span>Eje Y</span><div><button onclick=\"cmd('act=jog_xyz&axis=1&dir=-1')\">-</button> <button onclick=\"cmd('act=jog_xyz&axis=1&dir=1')\">+</button></div></div>"
            "<div class='row'><span>Eje Z</span><div><button onclick=\"cmd('act=jog_xyz&axis=2&dir=-1')\">-</button> <button onclick=\"cmd('act=jog_xyz&axis=2&dir=1')\">+</button></div></div>"
            "</div></div>"
            "<script>"
            "function act(){fetch('/datos').then(r=>r.json()).then(d=>{"
            "document.getElementById('modo').innerText=d.modo;"
            "const b=document.getElementById('wctrl');b.innerText=d.wifi_ctrl?'ACTIVO':'SOLO LECTURA';b.style.background=d.wifi_ctrl?'#2e7d32':'#757575';"
            "document.getElementById('vf').innerText=d.v_fuente.toFixed(1);"
            "document.getElementById('iman').innerText=d.iman?'ON':'OFF';"
            "document.getElementById('x').innerText=d.xyz[0].toFixed(1);"
            "document.getElementById('y').innerText=d.xyz[1].toFixed(1);"
            "document.getElementById('z').innerText=d.xyz[2].toFixed(1);"
            "document.getElementById('phi').innerText=d.phi.toFixed(1);"
            "document.getElementById('qs').innerText=d.q_deg.map(v=>v.toFixed(1)).join(', ');"
            "document.getElementById('lcmd').innerText=d.last_cmd;"
            "}).catch(()=>{});}"
            "function cmd(q){fetch('/cmd?'+q).then(r=>r.json()).then(r=>{if(!r.ok)alert(r.err||r.msg);act();});}"
            "act();setInterval(act,500);"
            "</script></body></html>"
        )
