"""Extras for patrol_web.py: obstacle stop, battery monitor, live-map position.
Runs in background threads and talks to the broker with its own MQTT client."""
import json, os, threading, time
import paho.mqtt.client as mqtt

# ---------- settings ----------
STOP_CM, CLEAR_CM = 20.0, 30.0       # stop below 20 cm, drive again above 30 cm
BATT_FULL, BATT_EMPTY, BATT_LOW = 8.4, 6.4, 6.9   # volts, 2 x 18650
BATT_SCALE = None                    # None = auto from the board's PCB version
SEGMENT_GUESS = 8.0                  # seconds between zones before it has learned
TOPIC = "robot"

# ---------- MQTT ----------
cli = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id="robot-extras")
cli.connect_async("localhost", 1883)
cli.loop_start()
def pub(sub, data, retain=False):
    cli.publish(f"{TOPIC}/{sub}", json.dumps(data), qos=0, retain=retain)

# ---------- obstacle guard ----------
class ObstacleGuard(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        from ultrasonic import Ultrasonic
        self.sensor = Ultrasonic()
        self.blocked, self.distance, self.enabled = False, None, True
        self.blocked_since, self.blocked_total = None, 0.0
        self.on_change = None               # called with True/False
        self.paused_until = time.time() + 6.0   # warm-up: head centres at start
        self.close_count = 0
    def run(self):
        last_pub = 0
        while True:
            vals = []
            for _ in range(3):
                try:
                    d = self.sensor.get_distance()
                    if d and d > 0: vals.append(d)
                except Exception:
                    pass
                time.sleep(0.03)
            if time.time() < self.paused_until:
                if self.blocked:
                    self.blocked = False; self.blocked_since = None
                    pub("obstacle", {"blocked": False, "distance": None}, True)
                time.sleep(0.1); continue
            if vals:
                self.distance = sorted(vals)[len(vals)//2]   # median of 3
                was = self.blocked
                self.close_count = self.close_count + 1 if self.distance < STOP_CM else 0
                if self.enabled and self.close_count >= 3: self.blocked = True
                elif self.distance > CLEAR_CM or not self.enabled: self.blocked = False
                if self.blocked != was:
                    now = time.time()
                    if self.blocked: self.blocked_since = now
                    else:
                        self.blocked_total += now - (self.blocked_since or now); self.blocked_since = None
                    print("OBSTACLE" if self.blocked else "path clear", round(self.distance, 1), "cm")
                    if self.on_change:
                        try: self.on_change(self.blocked)
                        except Exception as e: print("obstacle callback:", e)
                    pub("obstacle", {"blocked": self.blocked, "distance": round(self.distance, 1)}, True)
                elif time.time() - last_pub > 1.0:
                    pub("obstacle", {"blocked": self.blocked, "distance": round(self.distance, 1)}, True)
                    last_pub = time.time()
            time.sleep(0.05)

# ---------- battery monitor ----------
class BatteryMonitor(threading.Thread):
    def __init__(self):
        super().__init__(daemon=True)
        from adc import ADC
        self.adc = ADC()
        self.scale = BATT_SCALE or (3 if getattr(self.adc, "pcb_version", 1) == 1 else 2)
        self.samples, self.low = [], False
        self.busy = lambda: False           # set to "is the head scanning?"
    def run(self):
        time.sleep(10)                      # let the servos settle first
        while True:
            if self.busy():
                time.sleep(1); continue
            try:
                v = self.adc.read_adc(2) * self.scale
                self.samples = (self.samples + [v])[-4:]           # ~1 min average
                avg = sum(self.samples) / len(self.samples)
                pct = max(0, min(100, round((avg - BATT_EMPTY) / (BATT_FULL - BATT_EMPTY) * 100)))
                if not self.low and avg < BATT_LOW: self.low = True
                elif self.low and avg > BATT_LOW + 0.2: self.low = False
                pub("battery", {"voltage": round(avg, 2), "percent": pct, "low": self.low}, True)
            except Exception as e:
                print("battery read failed:", e)
            time.sleep(15)

# ---------- position tracker (for the live map) ----------
class Tracker(threading.Thread):
    def __init__(self, zones, guard):
        super().__init__(daemon=True)
        self.zones, self.guard = list(zones), guard
        self.state, self.at = "idle", None
        self.frm = self.zones[-1]
        self.left_at, self.blocked_at_leave = None, 0.0
        self.learned = {}                       # (from, to) -> seconds
        self.last_drive = 0.0
    def drove(self, moving):
        if not moving: return
        now = time.time()
        if now - self.last_drive > 3 and self.state != "scanning":   # (re)started
            self.state, self.left_at, self.blocked_at_leave = "driving", now, self.guard.blocked_total
        self.last_drive = now
    def arrived(self, zone):
        if self.state == "scanning" and self.at == zone: return   # rescan
        if self.left_at and self.frm in self.zones:
            t = time.time() - self.left_at - (self.guard.blocked_total - self.blocked_at_leave)
            if 1.0 < t < 120: self.learned[(self.frm, zone)] = t
        self.state, self.at = "scanning", zone
        self.guard.paused_until = time.time() + 3600     # head moves: ignore sensor
    def left(self, zone):
        self.state, self.frm, self.at = "driving", zone, None
        self.guard.paused_until = time.time() + 1.0      # let the head settle level
        self.left_at, self.blocked_at_leave = time.time(), self.guard.blocked_total
    def next_zone(self):
        i = self.zones.index(self.frm) if self.frm in self.zones else -1
        return self.zones[(i + 1) % len(self.zones)]
    def snapshot(self):
        to = self.next_zone(); prog = 0.0; state = self.state
        if state == "driving":
            if time.time() - self.last_drive > 3 and not self.guard.blocked: state = "idle"
            if self.left_at:
                el = time.time() - self.left_at - (self.guard.blocked_total - self.blocked_at_leave)
                if self.guard.blocked_since: el -= time.time() - self.guard.blocked_since
                prog = min(0.95, max(0, el / self.learned.get((self.frm, to), SEGMENT_GUESS)))
        if self.guard.blocked and state == "driving": state = "blocked"
        return {"zones": self.zones, "state": state, "from": self.frm, "to": to,
                "zone": self.at, "progress": round(prog, 3)}
    def run(self):
        while True:
            pub("position", self.snapshot())
            time.sleep(0.5)

class _NoGuard:                     # stands in when the obstacle stop is switched off
    blocked, blocked_total, blocked_since, distance, on_change, paused_until = False, 0.0, None, None, None, 0.0

def start(zones):
    off = os.environ.get("EXTRAS_OFF", "").lower()
    if "obstacle" in off: guard = _NoGuard()
    else: guard = ObstacleGuard(); guard.start()
    tracker = Tracker(zones, guard)
    if "battery" not in off:
        try:
            bm = BatteryMonitor(); bm.busy = lambda: tracker.state == "scanning"; bm.start()
        except Exception as e: print("battery monitor off:", e)
    if "map" not in off: tracker.start()
    print("extras running, switched off:", off or "nothing")
    return guard, tracker
