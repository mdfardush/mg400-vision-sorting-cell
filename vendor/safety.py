"""Zone settings, LiDAR pause with delayed restart, and the Pico LED/buzzer."""
import json
import math
from pathlib import Path
import runpy
import threading
import time

from lidar_monitor import DANGER, SAFE, UNKNOWN, WARNING, validate_zones
from zones import DANGER_RADIUS_M, WARNING_RADIUS_M, circle_boundary

RESTART_DELAY = 3.0
DANGER_RANGE, WARNING_RANGE = (0.2, 3.0), (0.3, 6.0)
FILE = Path(__file__).with_name('safety.json')
ZONE_FILE = Path(__file__).with_name('zones.py')
RULES = ('lidar_slow', 'lidar_stop', 'sensor_slow', 'sensor_stop')
DEFAULTS = dict(danger=DANGER_RADIUS_M, warning=WARNING_RADIUS_M, shape=None,
                ip='192.168.1.6', camera='0', cameras=['0'], lidar_port='', pico_port='',
                sensor_on=False, sensor_danger_cm=20, sensor_warning_cm=50,
                lidar_slow=True, lidar_stop=True, sensor_slow=True, sensor_stop=True, slow_percent=65)
LEVEL = {SAFE: 0, WARNING: 1, DANGER: 2}


def action(level, slow, stop):
    """What a zone level asks of robot and buzzer: 0 nothing, 1 slow and beep, 2 stop and alarm."""
    if level == 2 and stop:
        return 2
    return 1 if level and slow else 0


# Runs on the Pico: LED Button on GP16, ultrasonic ranger on GP18, passive buzzer on GP20.
PICO_SETUP = '''
from machine import Pin, PWM, Timer
led = PWM(Pin(16)); led.freq(1000); led.duty_u16(0)
buz = PWM(Pin(20)); buz.duty_u16(0)
mode = 0
n = 0
def beat(t):
    global n
    n += 1
    if mode == 2:
        buz.freq(2600 if n % 2 else 1800); buz.duty_u16(32768)
    elif mode == 1 and n % 8 == 0:
        buz.freq(1200); buz.duty_u16(6553)
    else:
        buz.duty_u16(0)
timer = Timer()
timer.init(period=125, callback=beat)
from machine import time_pulse_us
from time import sleep_us
sig = Pin(18, Pin.IN)
def read_cm():
    sig.init(Pin.OUT, value=0); sleep_us(2); sig.value(1); sleep_us(12); sig.value(0)
    sig.init(Pin.IN)
    t = time_pulse_us(sig, 1, 30000)
    return t * 0.017 if t > 0 else t
'''


def clamp(danger, warning):
    danger = min(max(danger, DANGER_RANGE[0]), DANGER_RANGE[1])
    warning = min(max(warning, danger + 0.1), WARNING_RANGE[1])
    return round(danger, 2), round(warning, 2)


def load_settings():
    data = dict(DEFAULTS)
    try:
        saved = json.loads(FILE.read_text(encoding='utf-8'))
        data.update({k: type(v)(saved[k]) for k, v in DEFAULTS.items() if k in saved and k != 'shape'})
        if saved.get('shape'):
            validate_zones(saved['shape'])
            data['shape'] = saved['shape']
    except (OSError, ValueError, TypeError, AttributeError):
        pass
    if not all(math.isfinite(data[k]) for k in ('danger', 'warning')):
        data.update(danger=DANGER_RADIUS_M, warning=WARNING_RADIUS_M)
    data['danger'], data['warning'] = clamp(data['danger'], data['warning'])
    return data


def save_settings(data):
    try:
        FILE.write_text(json.dumps(data, indent=2), encoding='utf-8')
    except OSError:
        pass


def boundaries(settings):
    if settings['shape']:
        return validate_zones(settings['shape'])
    return validate_zones((circle_boundary(settings['danger']), circle_boundary(settings['warning'])))


def shape_from_file():
    zones = validate_zones(runpy.run_path(str(ZONE_FILE))['define_zones']())
    return [[list(point) for point in polygon] for polygon in zones]


def lidar_level(monitor):
    """Level reader that also catches a Danger scan arriving between two polls."""
    last = [monitor.read()[1]]

    def read():
        scan, interruption = monitor.read()
        new, last[0] = interruption is not last[0], interruption
        if scan.state == UNKNOWN or (new and interruption.state == UNKNOWN):
            raise RuntimeError('LiDAR data lost: ' + (scan.detail or interruption.detail or 'no scan'))
        return 2 if new else LEVEL[scan.state]
    return read


class Supervisor(threading.Thread):
    """Slow the robot in a yellow zone, pause it in a red zone and restart after it clears.

    Runs off the UI thread so a popup or a slow camera frame cannot delay it.
    sources is a list of (read_level, slow_ticked, stop_ticked).
    """

    def __init__(self, robot, sources, slow=0.65, delay=RESTART_DELAY):
        super().__init__(daemon=True)
        self.robot, self.sources, self.slow, self.delay = robot, sources, slow, delay
        self.done = threading.Event()
        self.level = 0
        self.clear_since = self.remaining = None   # remaining: seconds left before restart
        self.failed = ''

    def step(self):
        level = max([action(read(), slow, stop) for read, slow, stop in self.sources], default=0)
        self.level = level
        self.robot.set_scale(self.slow if level else 1.0)
        if level == 2:
            self.clear_since = self.remaining = None
            if not self.robot.held.is_set():
                self.robot.pause()
        elif self.robot.held.is_set():
            self.clear_since = self.clear_since or time.monotonic()
            self.remaining = self.delay - (time.monotonic() - self.clear_since)
            if self.remaining <= 0 and not self.done.is_set():
                self.robot.resume()
                self.clear_since = self.remaining = None

    def run(self):
        while not self.done.wait(.02):
            try:
                self.step()
            except Exception as error:
                # Anything unconfirmed falls back to a full stop.
                try:
                    self.robot.stop()
                except Exception as stop_error:
                    error = f'{error} Stop also failed: {stop_error}. Use the E-stop.'
                self.failed = str(error)
                return


class PicoIndicator(threading.Thread):
    """LED, buzzer and straight-line distance sensor on the Pico."""

    def __init__(self, port):
        super().__init__(daemon=True)
        self.port, self.led, self.monitor = port, False, None
        self.done = threading.Event()
        self.state = 'connecting'
        self.sensor_on, self.rules = False, (True, True, True, True)
        self.danger_cm, self.warning_cm = 20, 50
        self.zone, self.distance, self.stamp, self.clear = SAFE, None, 0, 0

    def measure(self, raw):
        if raw == -2:  # no pulse at all: sensor missing, so let the reading go stale
            return
        self.distance = raw if raw > 0 else None
        self.stamp = time.monotonic()
        near = self.distance
        zone = DANGER if near is not None and near < self.danger_cm else (
            WARNING if near is not None and near < self.warning_cm else SAFE)
        if LEVEL[zone] >= LEVEL[self.zone]:
            self.zone, self.clear = zone, 0
        else:  # one missed echo must not clear a detection
            self.clear += 1
            if self.clear >= 3:
                self.zone, self.clear = zone, 0

    def read_sensor(self):
        if not self.is_alive() or time.monotonic() - self.stamp > 1:
            raise RuntimeError('Distance sensor is not responding. Check D18 and the Pico connection.')
        return self.zone

    def sound(self):
        lidar_slow, lidar_stop, sensor_slow, sensor_stop = self.rules
        sound, monitor = 0, self.monitor
        if monitor and not monitor.stop_event.is_set():
            sound = action(LEVEL.get(monitor.read()[0].state, 0), lidar_slow, lidar_stop)
        if self.sensor_on:
            sound = max(sound, action(LEVEL[self.zone], sensor_slow, sensor_stop))
        return sound

    def run(self):
        pico = None
        try:
            from belay import Device
            pico = Device(self.port, auto_sync_time=False)
            pico(PICO_SETUP)
            self.state = 'connected'
            sent, sent_at = None, 0
            while not self.done.wait(.05):
                # record=False: Belay otherwise keeps every command in memory.
                if self.sensor_on:
                    self.measure(pico('read_cm()', record=False))
                else:
                    self.zone, self.stamp = SAFE, 0
                want = (65535 if self.led else 0, self.sound())
                if want != sent or time.monotonic() - sent_at > 1:
                    pico(f'led.duty_u16({want[0]})\nmode = {want[1]}', record=False)
                    sent, sent_at = want, time.monotonic()
        except Exception as error:
            self.state = f'error: {error}'
        finally:
            if pico is not None:
                for close in (lambda: pico('timer.deinit()\nbuz.duty_u16(0)\nled.duty_u16(0)', record=False), pico.close):
                    try:
                        close()
                    except Exception:
                        pass
            if self.done.is_set():
                self.state = 'off'
