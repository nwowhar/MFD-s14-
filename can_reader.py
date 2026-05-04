"""
can_reader.py — Haltech Elite 1500 CAN V2 Decoder
CANable 2.0 USB → SocketCAN → python-can

━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
SETUP CHECKLIST (do once in NSP before first use):
  1. NSP → CAN → CAN 1 → Enable
  2. Baud rate: 1000 kbps (1 Mbit/s)
  3. Stream: CAN Stream 1 → Enable all standard channels
  4. Port: Front DTM4 connector (pins 3=CAN H, 4=CAN L)
  5. Save and apply to ECU

WIRING (DTM4 → CANable screw terminals):
  DTM4 Pin 1 → 12V (optional, we use Pi USB-C power)
  DTM4 Pin 2 → Ground
  DTM4 Pin 3 → CAN H (CANable CAN H terminal)
  DTM4 Pin 4 → CAN L (CANable CAN L terminal)

Pi setup (run once):
  sudo ip link set can0 down
  sudo ip link set can0 up type can bitrate 1000000
  sudo ip link set can0 up
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

HALTECH CAN V2 PACKET MAP
All packets are 8 bytes, little-endian, 11-bit standard IDs.
Broadcast rate: ~100Hz for most channels.

Offset notation: byte offset from start of data payload.
Scaling: raw_value / divisor = engineering_unit

ID    Offset  Bytes  Type   Divisor  Unit      Channel
────  ──────  ─────  ─────  ───────  ────────  ───────
0x360   0      2     u16    1        RPM       rpm
0x360   2      2     u16    10       %         tps (throttle)
0x360   4      2     u16    10       kPa abs   iap (inlet absolute pressure)
0x360   6      2     u16    10       kPa abs   map (manifold absolute pressure)

0x361   0      2     s16    10       °C        coolant temp
0x361   2      2     s16    10       °C        iat (inlet air temp)
0x361   4      2     s16    10       °C        fuel temp (not used)
0x361   6      2     s16    10       °C        oil temp (s14 doesn't use this — see 0x363)

0x362   0      2     u16    1        °C        EGT 1 (not used on SR20)
0x362   2      2     u16    1        °C        EGT 2 (not used on SR20)
0x362   4      2     u16    1000     λ         lambda 1 (wideband)
0x362   6      2     u16    1000     λ         lambda 2 (not used)

0x363   0      2     u16    100      V         battery voltage
0x363   2      2     u16    10       kPa       oil pressure
0x363   4      2     u16    10       kPa       fuel pressure
0x363   6      2     s16    10       °C        oil temp

0x364   0      2     u16    1000     λ         target lambda
0x364   2      2     s16    10       °         ignition advance
0x364   4      1     u8     1        %         ethanol content
0x364   5      1     u8     1        %         flex fuel correction (not used)

0x365   0      1     u8     1        gear      gear (0=neutral)
0x365   1      2     u16    10       km/h      vehicle speed
0x365   3      2     s16    10       kPa       boost pressure GAUGE (not absolute)
                                               NOTE: this is kPa gauge, divide by 100 for bar

0x368   0      2     u16    1000     —         knock level ch1 (0.0–1.0 scale)
0x368   2      2     u16    1000     —         knock level ch2
0x368   4      2     s16    10       kPa       boost target

━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
VALIDATION CHECKLIST (compare dash vs NSP at idle):
  Channel      Expected at idle          Watch for
  ─────────    ─────────────────         ─────────────────────
  RPM          700–900                   If 7000-9000: divisor wrong (÷10 needed)
  TPS          0–2%                      If 0-0.2: divisor wrong (÷0.1 needed)
  Coolant      70–90°C (warmed up)       If 700-900: divisor wrong (÷10 needed)
  IAT          ambient air temp          Should match outside temp roughly
  Oil Pres     250–400 kPa at idle       If 25-40: ÷10 scaling issue
  Fuel Pres    ~300 kPa (stock reg)      If 3000: ÷10 scaling issue
  Lambda       ~1.0 (closed loop idle)   If 1000: ÷1000 needed
  Voltage      13.8–14.4V charging       If 138-144: ÷10 needed
  Boost        ~-85 kPa at idle vac      Display as bar: -0.85 bar
  Gear         0 (neutral) or 1          Should match what you're in
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

BOOST NOTE:
  0x365 offset 3 gives boost as kPa GAUGE (negative = vacuum).
  At idle: ~-85 kPa (85 kPa vacuum)
  Under boost: positive kPa e.g. 100 kPa = 1 bar = ~14.5 psi
  Dashboard converts to bar by dividing by 100, to psi by ×14.5038/100

LAMBDA NOTE:
  Raw value 1000 = lambda 1.000 (stoich)
  Raw value 900  = lambda 0.900 (rich)
  Raw value 1100 = lambda 1.100 (lean)
  AFR = lambda × 14.7 (for petrol)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
"""

import struct
import threading
import time
import os

try:
    import can
    CAN_AVAILABLE = True
except ImportError:
    CAN_AVAILABLE = False
    print("WARNING: python-can not installed.")
    print("Run: pip3 install python-can --break-system-packages")

# ─── DEBUG MODE ───────────────────────────────────────────────────────────────
# Set to True to print raw vs decoded values — useful for validation at the car
DEBUG = os.environ.get('CAN_DEBUG', '0') == '1'

# Only print these IDs in debug mode (None = print all)
DEBUG_IDS = None  # e.g. {0x360, 0x363} to only show those packets


def debug_print(msg_id, raw_bytes, decoded):
    if not DEBUG:
        return
    if DEBUG_IDS and msg_id not in DEBUG_IDS:
        return
    raw_hex = ' '.join(f'{b:02X}' for b in raw_bytes)
    vals = ' '.join(f'{k}={v:.3f}' for k, v in decoded.items())
    print(f"  0x{msg_id:03X} [{raw_hex}] → {vals}")


# ─── PACKET DECODERS ──────────────────────────────────────────────────────────

def decode_0x360(data):
    """RPM, Throttle Position, MAP — all big-endian"""
    rpm = struct.unpack_from('>H', data, 0)[0]
    tps = struct.unpack_from('>H', data, 2)[0] / 10.0
    out = {'rpm': float(rpm), 'tps': tps}
    debug_print(0x360, data, out)
    return out


def decode_0x361(data):
    """Coolant temp in bytes 0-1 (Kelvin × 10). IAT/oil temp in 0x363."""
    coolant_k = struct.unpack_from('>H', data, 0)[0]
    coolant = (coolant_k - 2731) / 10.0
    out = {'coolant': coolant}
    debug_print(0x361, data, out)
    return out


def decode_0x362(data):
    """Lambda in bytes 0-1 (raw / 14 ≈ lambda value at iC-7 protocol)"""
    lam_raw = struct.unpack_from('>H', data, 0)[0]
    # iC-7 lambda format appears to be raw/14 based on NSP comparison
    # NSP showed lambda 0.92 when raw was 13 → 13/14.13 = 0.92
    lam = lam_raw / 14.0
    afr = round(lam * 14.7, 3)
    out = {'lambda': round(lam, 3), 'afr': afr}
    debug_print(0x362, data, out)
    return out


def decode_0x363(data):
    """Battery voltage, oil pressure, fuel pressure — big-endian"""
    voltage = struct.unpack_from('>H', data, 0)[0] / 100.0
    oil_p   = struct.unpack_from('>H', data, 2)[0] / 10.0
    fuel_p  = struct.unpack_from('>H', data, 4)[0] / 10.0
    oil_t_k = struct.unpack_from('>H', data, 6)[0]
    oil_t   = (oil_t_k - 2731) / 10.0
    out = {'voltage': voltage, 'oil_p': oil_p, 'fuel_p': fuel_p, 'oil_t': oil_t}
    debug_print(0x363, data, out)
    return out


def decode_0x364(data):
    """Target lambda, ignition advance, ethanol — big-endian"""
    tgt_lam = struct.unpack_from('>H', data, 0)[0] / 1000.0
    ethanol = data[4] if len(data) > 4 else 0
    out = {
        'target_afr': round(tgt_lam * 14.7, 3),
        'ethanol': float(ethanol),
    }
    debug_print(0x364, data, out)
    return out


def decode_0x365(data):
    """Gear, vehicle speed, boost pressure — big-endian"""
    gear  = data[0] if len(data) > 0 else 0
    speed = struct.unpack_from('>H', data, 1)[0] / 10.0 if len(data) > 2 else 0.0
    # Boost: signed kPa gauge
    boost_kpa = struct.unpack_from('>h', data, 3)[0] / 10.0 if len(data) > 4 else 0.0
    boost_bar = boost_kpa / 100.0
    out = {'gear': float(gear), 'speed': speed, 'boost': boost_bar}
    debug_print(0x365, data, out)
    return out


def decode_0x368(data):
    """Knock level, boost target — big-endian"""
    knock = struct.unpack_from('>H', data, 0)[0] / 1000.0
    out = {'knock': min(knock, 1.0)}
    debug_print(0x368, data, out)
    return out


DECODERS = {
    0x360: decode_0x360,
    0x361: decode_0x361,
    0x362: decode_0x362,
    0x363: decode_0x363,
    0x364: decode_0x364,
    0x365: decode_0x365,
    0x368: decode_0x368,
}


# ─── CAN READER CLASS ─────────────────────────────────────────────────────────

class CANReader:
    """
    Drop-in replacement for Simulator.
    Exposes same .update(dt) and .data() interface.

    Usage in server.py:
        from can_reader import CANReader
        sim = CANReader()

    Debug mode (prints raw vs decoded at terminal):
        CAN_DEBUG=1 python3 server.py
    """

    # Default values shown while waiting for first CAN frames
    DEFAULTS = {
        'rpm':        0.0,
        'tps':        0.0,
        'boost':     -0.85,   # idle vacuum ~-85kPa → -0.85 bar
        'coolant':   80.0,
        'oil_p':    350.0,
        'oil_t':     85.0,
        'iat':       35.0,
        'lambda':     1.0,
        'afr':       14.7,
        'target_afr':14.7,
        'fuel_p':   300.0,
        'voltage':   12.0,
        'speed':      0.0,
        'gear':       0.0,
        'knock':      0.0,
        'ethanol':    0.0,
        'odo':        0.0,
    }

    def __init__(self, channel=None, bitrate=1000000):
        self._state   = dict(self.DEFAULTS)
        self._lock    = threading.Lock()
        self._running = False
        self._thread  = None
        self._bitrate = bitrate
        self._last_rx = time.time()
        self._connected = False
        self._frame_count = 0

        # Auto-detect platform: Windows uses slcan over COM port,
        # Linux uses SocketCAN
        import sys, platform
        self._is_windows = platform.system() == 'Windows'
        if self._is_windows:
            # Auto-find CANable COM port if not specified
            self._channel = channel or self._find_canable_port()
            self._bustype = 'slcan'
        else:
            self._channel = channel or 'can0'
            self._bustype = 'socketcan'

        if CAN_AVAILABLE:
            if not self._is_windows:
                self._bring_up_interface()
            self._start_reader()
        else:
            print("CAN unavailable — using default values")

    def _find_canable_port(self):
        """Find CANable COM port on Windows by enumerating serial ports."""
        try:
            from serial.tools import list_ports
            for p in list_ports.comports():
                desc = (p.description or '').lower()
                manuf = (p.manufacturer or '').lower()
                if 'canable' in desc or 'canable' in manuf or 'usb serial' in desc:
                    print(f"✓ Found CANable on {p.device} ({p.description})")
                    return p.device
            # Fallback — first available USB serial device
            ports = list(list_ports.comports())
            if ports:
                print(f"⚠ No CANable found, using first port: {ports[0].device}")
                return ports[0].device
        except ImportError:
            print("⚠ pyserial not installed — pip install pyserial")
        return 'COM12'  # Last-resort default matching your setup

    def _bring_up_interface(self):
        """Bring up SocketCAN interface via ip link (Linux only)."""
        import subprocess
        try:
            subprocess.run(['sudo', 'ip', 'link', 'set', self._channel, 'down'],
                           capture_output=True, timeout=3)
            r = subprocess.run(
                ['sudo', 'ip', 'link', 'set', self._channel, 'up',
                 'type', 'can', 'bitrate', str(self._bitrate)],
                capture_output=True, timeout=3
            )
            subprocess.run(['sudo', 'ip', 'link', 'set', self._channel, 'up'],
                           capture_output=True, timeout=3)
            if r.returncode == 0:
                print(f"✓ CAN interface {self._channel} up at {self._bitrate//1000}kbps")
            else:
                err = r.stderr.decode().strip()
                print(f"✗ CAN interface setup failed: {err}")
                print("  Check: is CANable plugged in? Run 'ip link' to verify can0 exists")
        except Exception as e:
            print(f"✗ CAN interface error: {e}")

    def _start_reader(self):
        self._running = True
        self._thread  = threading.Thread(target=self._reader_loop, daemon=True)
        self._thread.start()

    def _reader_loop(self):
        """Background thread — reads CAN frames and decodes them."""
        try:
            kwargs = {'channel': self._channel, 'bustype': self._bustype}
            if self._bustype == 'slcan':
                kwargs['bitrate'] = self._bitrate
            bus = can.interface.Bus(**kwargs)
            self._connected = True
            print(f"✓ CAN bus open ({self._bustype}) — waiting for Haltech frames on {self._channel}")
            if DEBUG:
                print("  DEBUG MODE ON — printing raw + decoded for each packet")
        except Exception as e:
            print(f"✗ CAN bus open failed: {e}")
            if self._is_windows:
                print(f"  Check: CANable on {self._channel}? Try Device Manager")
            else:
                print("  Check: sudo ip link show can0")
            self._connected = False
            return

        while self._running:
            try:
                msg = bus.recv(timeout=1.0)
                if msg is None:
                    # Timeout — no frames for 1s
                    if self._connected and self._frame_count > 0:
                        elapsed = time.time() - self._last_rx
                        if elapsed > 3.0:
                            print(f"⚠ No CAN frames for {elapsed:.0f}s — is engine running?")
                    continue

                decoder = DECODERS.get(msg.arbitration_id)
                if decoder:
                    try:
                        decoded = decoder(msg.data)
                        self._last_rx = time.time()
                        self._frame_count += 1
                        with self._lock:
                            self._state.update(decoded)
                        # Print first frame confirmation
                        if self._frame_count == 1:
                            print(f"✓ First CAN frame received (0x{msg.arbitration_id:03X}) — live data active")
                    except Exception as e:
                        print(f"  Decode error 0x{msg.arbitration_id:03X}: {e}")
                else:
                    # Log unknown CAN IDs in debug mode so we can find missing channels
                    if DEBUG:
                        if not hasattr(self, '_seen_unknown'):
                            self._seen_unknown = set()
                        if msg.arbitration_id not in self._seen_unknown:
                            self._seen_unknown.add(msg.arbitration_id)
                            hex_data = ' '.join(f'{b:02X}' for b in msg.data)
                            print(f"  UNKNOWN 0x{msg.arbitration_id:03X} [{hex_data}]")

            except can.CanError as e:
                print(f"  CAN bus error: {e}")
                time.sleep(0.5)
            except Exception as e:
                print(f"  Reader error: {e}")
                time.sleep(0.5)

    def update(self, dt):
        """Called by server at 20Hz. Updates odometer."""
        with self._lock:
            self._state['odo'] += self._state['speed'] / 3600.0 * dt

    def data(self):
        """Return snapshot of current state."""
        with self._lock:
            return dict(self._state)

    def is_live(self):
        """True if receiving frames within last 2 seconds."""
        return self._connected and (time.time() - self._last_rx < 2.0)

    def stop(self):
        self._running = False
        if self._thread:
            self._thread.join(timeout=2.0)

    def status(self):
        """Human-readable status string for debugging."""
        if not CAN_AVAILABLE:
            return "python-can not installed"
        if not self._connected:
            return "CAN bus not open"
        if self._frame_count == 0:
            return "connected, waiting for frames"
        age = time.time() - self._last_rx
        return f"live — {self._frame_count} frames, last {age:.1f}s ago"


# ─── STANDALONE CALIBRATION TOOL ──────────────────────────────────────────────
# Run directly: python3 can_reader.py
# Shows a live table of all decoded values — compare with NSP

if __name__ == '__main__':
    import sys, os

    os.environ['CAN_DEBUG'] = '0'  # Don't flood with debug in calibration mode

    print("=" * 60)
    print("S14 MFD — CAN Calibration Tool")
    print("Compare these values against NSP to verify scaling")
    print("Press Ctrl+C to exit")
    print("=" * 60)

    reader = CANReader(channel='can0', bitrate=1000000)
    time.sleep(1)

    try:
        while True:
            d = reader.data()
            os.system('clear')
            print(f"{'S14 MFD CAN Calibration':^60}")
            print(f"{'Status: ' + reader.status():^60}")
            print("─" * 60)
            print(f"{'Channel':<18} {'Value':<15} {'Unit':<12} {'Check against NSP'}")
            print("─" * 60)
            rows = [
                ('RPM',         d['rpm'],        '',       'Engine RPM'),
                ('Throttle',    d['tps'],        '%',      'TPS %'),
                ('Boost',       d['boost'],      'bar',    'Boost pressure'),
                ('Boost (psi)', d['boost']*14.5038,'psi', ''),
                ('Coolant',     d['coolant'],    '°C',     'Coolant temp'),
                ('IAT',         d['iat'],        '°C',     'Inlet air temp'),
                ('Oil Temp',    d['oil_t'],      '°C',     'Oil temp'),
                ('Oil Press',   d['oil_p'],      'kPa',    'Oil pressure'),
                ('Fuel Press',  d['fuel_p'],     'kPa',    'Fuel pressure'),
                ('Lambda',      d['lambda'],     'λ',      'Lambda 1'),
                ('AFR',         d['afr'],        '',       'AFR actual'),
                ('Target AFR',  d['target_afr'], '',       'Target AFR'),
                ('Voltage',     d['voltage'],    'V',      'Battery voltage'),
                ('Speed',       d['speed'],      'km/h',   'Vehicle speed'),
                ('Gear',        d['gear'],       '',       'Gear'),
                ('Knock',       d['knock'],      '',       'Knock level'),
                ('Ethanol',     d['ethanol'],    '%',      'Ethanol content'),
            ]
            for name, val, unit, note in rows:
                print(f"  {name:<16} {val:<12.3f} {unit:<10} {note}")
            print("─" * 60)
            print("If a value is 10x or 100x off vs NSP, update the divisor")
            print("in the matching decode_0x... function in can_reader.py")
            time.sleep(0.25)

    except KeyboardInterrupt:
        print("\nExiting.")
        reader.stop()
