s = open("patrol_web.py").read()
anchor = "_guard.on_change = _obstacle_changed\n"
if "_keep_head_level" in s:
    print("head fix already added - nothing changed")
elif anchor not in s:
    print("could not find the extras hook - nothing changed")
else:
    add = '''def _keep_head_level():
    # every 2 s, outside scans, put the head back to straight ahead
    while True:
        time.sleep(2)
        if _tracker.state != "scanning":
            try:
                servo.set_servo_pwm('0', 90); servo.set_servo_pwm('1', TILT_ANGLE)
            except Exception as e:
                print("head level:", e)
threading.Thread(target=_keep_head_level, daemon=True).start()
'''
    s = s.replace(anchor, anchor + add)
    open("patrol_web.py", "w").write(s)
    print("fixed: the head is put back to level every 2 seconds outside scans")
