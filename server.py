"""
server.py — S14 MFD WebSocket Server + HTTP Log Server
Broadcasts sensor data at 20Hz over localhost WebSocket.
Also serves log files over HTTP for the phone log viewer.

Run: python server.py
Then open index.html in a browser.

On Pi: starts automatically via openbox autostart
"""

import asyncio
import json
import math
import os
import time
import glob
import websockets
from http.server import HTTPServer, BaseHTTPRequestHandler
import threading

# ── DATA SOURCE ───────────────────────────────────────────────────────────────
# Switch from simulator to live CAN by changing USE_CAN to True
# Requires: CANable 2.0 connected, DTM4 plug wired to Haltech front port
#           CAN enabled in NSP at 1Mbit/s
USE_CAN = False

if USE_CAN:
    try:
        from can_reader import CANReader
        # Auto-detect platform: Windows uses COM port (slcan), Linux uses SocketCAN
        import platform
        ch = 'COM12' if platform.system() == 'Windows' else 'can0'
        sim = CANReader(channel=ch, bitrate=1000000)
        print("CAN reader active — waiting for Haltech frames")
    except Exception as e:
        print(f"CAN reader failed ({e}) — falling back to simulator")
        from simulator import Simulator
        sim = Simulator()
else:
    from simulator import Simulator
    sim = Simulator()
    print("Simulator active")

BASE    = os.path.dirname(os.path.abspath(__file__))
HOST    = 'localhost'
PORT    = 8765
HZ      = 20

# Config saved to /boot/firmware so it persists across overlayfs reboots
# Falls back to local directory on non-Pi (Windows dev)
if os.path.exists('/boot/firmware'):
    CONFIG = '/boot/firmware/s14mfd_config.json'
else:
    CONFIG = os.path.join(BASE, 'mfd_config.json')

# ─── DEFAULT CONFIG ───────────────────────────────────────────────────────────

DEFAULT_CONFIG = {
    "car":      {"name": "S14 KOUKI", "engine": "SR20DET"},
    "theme":    "gold",
    "boost_psi": True,
    "mode":     "GAUGES",
    "shift_stages": [
        {"rpm": 5500, "colour": "#00b400"},
        {"rpm": 6000, "colour": "#00c800"},
        {"rpm": 6500, "colour": "#00dc00"},
        {"rpm": 7000, "colour": "#dcc800"},
        {"rpm": 7200, "colour": "#dcaa00"},
        {"rpm": 7400, "colour": "#dc5000"},
        {"rpm": 7600, "colour": "#dc1400"},
        {"rpm": 7800, "colour": "#ff0000"},
    ],
    "gauges": [
        {"ch": "rpm",   "cx_pct": 30, "cy_pct": 52, "r_pct": 28},
        {"ch": "speed", "cx_pct": 70, "cy_pct": 52, "r_pct": 28},
    ],
    "gear": {"x": 400, "y": 360, "sz": 80, "visible": True},
    "sensors_enabled": {
        "rpm": True, "boost": True, "coolant": True, "oil_t": True,
        "oil_p": True, "iat": True, "voltage": True, "afr": True,
        "target_afr": True, "fuel_p": True, "tps": True, "knock": True
    },
    "sensor_warns": {
        "rpm":     {"value": 7000, "dir": "high"},
        "boost":   {"value": 1.35, "dir": "high"},
        "coolant": {"value": 105,  "dir": "high"},
        "oil_t":   {"value": 120,  "dir": "high"},
        "oil_p":   {"value": 150,  "dir": "low"},
        "iat":     {"value": 65,   "dir": "high"},
        "voltage": {"value": 11.5, "dir": "low"},
        "knock":   {"value": 0.2,  "dir": "high"},
    },
    "graph_channels": ["rpm", "boost", "coolant"],
    "gauge_ranges": {},
}

# ─── STATE ────────────────────────────────────────────────────────────────────

clients  = set()
cfg      = {}
peak     = {}

def load_config():
    global cfg
    if os.path.exists(CONFIG):
        try:
            with open(CONFIG) as f:
                cfg = json.load(f)
            for k, v in DEFAULT_CONFIG.items():
                if k not in cfg:
                    cfg[k] = v
        except Exception as e:
            print(f"Config load error: {e}")
            cfg = dict(DEFAULT_CONFIG)
    else:
        cfg = dict(DEFAULT_CONFIG)

def save_config():
    try:
        with open(CONFIG, 'w') as f:
            json.dump(cfg, f, indent=2)
    except Exception as e:
        print(f"Config save error: {e}")

load_config()

# ─── DATA BROADCAST ───────────────────────────────────────────────────────────

async def broadcast_loop():
    global peak, clients
    t0 = time.time()
    while True:
        await asyncio.sleep(1 / HZ)
        if not clients:
            sim.update(1 / HZ)
            continue

        sim.update(1 / HZ)
        data = sim.data()

        t = time.time()
        data['target_afr'] = 14.2 + math.sin(t * 0.1) * 0.3

        for ch, val in data.items():
            if ch not in peak or val > peak[ch]:
                peak[ch] = val

        warns = {}
        for ch, wcfg in cfg.get('sensor_warns', {}).items():
            v = data.get(ch, 0)
            w = wcfg.get('value')
            d = wcfg.get('dir', 'high')
            if w is not None:
                warns[ch] = (v >= w) if d == 'high' else (v <= w)

        msg = json.dumps({
            'type':  'data',
            'data':  data,
            'peak':  peak,
            'warns': warns,
            'time':  round(t - t0, 2),
        })

        dead = set()
        for ws in clients:
            try:
                await ws.send(msg)
            except Exception:
                dead.add(ws)
        clients -= dead

# ─── CONFIG HANDLER ───────────────────────────────────────────────────────────

async def handle_message(ws, raw):
    global peak
    try:
        msg = json.loads(raw)
    except Exception:
        return

    mtype = msg.get('type')

    if mtype == 'save_config':
        update = msg.get('config', {})
        cfg.update(update)
        save_config()
        await ws.send(json.dumps({'type': 'config_saved'}))

    elif mtype == 'get_config':
        await ws.send(json.dumps({'type': 'config', 'config': cfg}))

    elif mtype == 'reset_peaks':
        peak = {}
        await ws.send(json.dumps({'type': 'peaks_reset'}))

# ─── WS HANDLER ───────────────────────────────────────────────────────────────

async def handler(ws):
    clients.add(ws)
    print(f"Client connected ({len(clients)} total)")
    await ws.send(json.dumps({'type': 'config', 'config': cfg}))
    try:
        async for msg in ws:
            await handle_message(ws, msg)
    except Exception:
        pass
    finally:
        clients.discard(ws)
        print(f"Client disconnected ({len(clients)} total)")

# ─── HTTP LOG SERVER ──────────────────────────────────────────────────────────

class LogHTTPHandler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args): pass

    def send_cors(self):
        self.send_header('Access-Control-Allow-Origin', '*')
        self.send_header('Access-Control-Allow-Methods', 'GET')

    def do_GET(self):
        path = self.path.split('?')[0]

        if path == '/' or path == '/index.html':
            self._serve_file(os.path.join(BASE, 'log_viewer.html'), 'text/html')

        elif path == '/logs':
            files = sorted(glob.glob(os.path.join(BASE, 'log_*.csv')), reverse=True)
            result = []
            for f in files[:20]:
                stat = os.stat(f)
                rows = sum(1 for _ in open(f)) - 1
                size = f"{stat.st_size/1024:.0f} KB"
                mtime = time.strftime('%d %b %H:%M', time.localtime(stat.st_mtime))
                result.append({'name': os.path.basename(f), 'date': mtime,
                                'size': size, 'rows': rows})
            self._send_json(result)

        elif path.startswith('/log/'):
            name = os.path.basename(path[5:])
            fpath = os.path.join(BASE, name)
            if os.path.exists(fpath) and name.startswith('log_') and name.endswith('.csv'):
                self._serve_file(fpath, 'text/csv')
            else:
                self.send_error(404)
        else:
            self.send_error(404)

    def _send_json(self, data):
        body = json.dumps(data).encode()
        self.send_response(200)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', len(body))
        self.send_cors()
        self.end_headers()
        self.wfile.write(body)

    def _serve_file(self, path, mime):
        try:
            with open(path, 'rb') as f:
                body = f.read()
            self.send_response(200)
            self.send_header('Content-Type', mime)
            self.send_header('Content-Length', len(body))
            self.send_cors()
            self.end_headers()
            self.wfile.write(body)
        except FileNotFoundError:
            self.send_error(404)

# ─── MAIN ─────────────────────────────────────────────────────────────────────

async def main():
    http = HTTPServer(('0.0.0.0', 8080), LogHTTPHandler)
    t = threading.Thread(target=http.serve_forever, daemon=True)
    t.start()
    print(f"Log server on http://0.0.0.0:8080")

    print(f"S14 MFD WebSocket server on ws://{HOST}:{PORT}")
    async with websockets.serve(handler, HOST, PORT):
        await broadcast_loop()

if __name__ == '__main__':
    asyncio.run(main())
