import sys, time
sys.path.append("/home/shahriar/Freenove_4WD_Smart_Car_Kit_for_Raspberry_Pi/Code/Server")
from motor import Ordinary_Car
from infrared import Infrared

# ---------------- Tuning ----------------
BASE      = 750     # forward speed when centred
KP        = 400
KD        = 35
SLOWDOWN  = 0.15
MAX_PWM   = 2200    # limit any wheel command
DIRECTION = -1      # motors on this car are reversed
CORNER_SIDE = "left"    # corner direction on your loop (used if lost while centred)
LOST_TIMEOUT = 3.0      # stop if line not found for this long (s)
# ----------------------------------------

# sensor value -> error (negative = line is on the LEFT, positive = RIGHT)
ERROR = {4: -2, 6: -1, 2: 0, 3: 1, 1: 2}

car = Ordinary_Car()
ir = Infrared()

def clamp(x):
    return max(-MAX_PWM, min(MAX_PWM, int(x)))

def go(l, r):
    l, r = clamp(l) * DIRECTION, clamp(r) * DIRECTION
    car.set_motor_model(l, l, r, r)   # left_front, left_rear, right_front, right_rear

print("PD line following. Starting in 3 seconds... (Ctrl+C to stop)")
time.sleep(3)

err = 0.0
last_err = 0.0
last_change = time.time()
rate = 0.0               # how fast the error is changing (error units per second)
last_side = CORNER_SIDE
lost_since = None
last_print = ""
try:
    while True:
        now = time.time()
        v = ir.read_all_infrared()

        if v in ERROR:
            err = ERROR[v]
            lost_since = None
            if err < 0:
                last_side = "left"
            elif err > 0:
                last_side = "right"
        elif v in (5, 7):
            pass                        # all black: keep the previous error
        else:                           # 0: line lost
            if lost_since is None:
                lost_since = now
            if now - lost_since > LOST_TIMEOUT:
                go(0, 0); print("Line not found - stopped"); break
            err = -3 if last_side == "left" else 3

        # D term: rate of change of the error, measured between changes
        if err != last_err:
            dt = max(now - last_change, 0.15)            # ignore very fast flickers
            rate = max(-6.0, min(6.0, (err - last_err) / dt))   # cap the D term
            last_err, last_change = err, now
        elif now - last_change > 0.3:
            rate = 0.0                  # error stable for a while -> no damping needed

        steer = KP * err + KD * rate
        base = BASE * max(0.0, 1.0 - SLOWDOWN * abs(err))
        go(base + steer, base - steer)  # err > 0 (line right) -> left wheels faster -> turn right

        msg = f"sensor={v}  err={err:+.0f}  steer={steer:+.0f}"
        if msg != last_print:
            print(msg); last_print = msg
        time.sleep(0.01)
except KeyboardInterrupt:
    pass
finally:
    car.set_motor_model(0, 0, 0, 0)
    car.close()
    ir.close()
    print("Stopped")
