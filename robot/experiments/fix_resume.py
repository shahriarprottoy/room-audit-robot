s = open("patrol_web.py").read()
old = """        elif time.time() - _tracker.last_drive < 0.5 and _is_moving(a, k):
            _raw_drive(*a, **k)                                          # carry on"""
if old not in s:
    print("resume code not found - nothing changed")
else:
    s = s.replace(old, "        # path clear: no motor command here, the patrol loop drives on by itself")
    open("patrol_web.py", "w").write(s)
    print("fixed: the robot can no longer start moving by itself after an obstacle")
