"""Adds the extras hook to patrol_web.py and the extras script to the dashboard.
Run once from ~/room-audit-robot/robot. Makes backups first."""
import re, shutil, sys
P, D = "patrol_web.py", "static/dashboard.html"
src = open(P).read()
if "import extras" in src:
    sys.exit("patrol_web.py already has the extras hook - nothing changed")
for name in ("def mecanum_drive", "def do_scan", "def control_loop", "ZONES"):
    if name not in src:
        sys.exit(f"could not find '{name}' in {P} - nothing changed")
HOOK = '''
# ---------- extras: obstacle stop, battery monitor, live map ----------
import extras
_guard, _tracker = extras.start(ZONES)
_drive_lock = threading.Lock()
_last_cmd = [(), {}]
_raw_drive = mecanum_drive
def _is_moving(a, k):
    return any(isinstance(x, (int, float)) and abs(x) > 1e-6 for x in list(a) + list(k.values()))
def mecanum_drive(*a, **k):
    moving = _is_moving(a, k)
    _tracker.drove(moving)
    with _drive_lock:
        _last_cmd[0], _last_cmd[1] = a, k
        if moving and _guard.blocked:
            return _raw_drive(*[0 for _ in a], **{n: 0 for n in k})
        return _raw_drive(*a, **k)
def _obstacle_changed(blocked):
    a, k = _last_cmd
    if not a and not k: return
    with _drive_lock:
        if blocked:  _raw_drive(*[0 for _ in a], **{n: 0 for n in k})   # stop right away
        elif time.time() - _tracker.last_drive < 0.5 and _is_moving(a, k):
            _raw_drive(*a, **k)                                          # carry on
_guard.on_change = _obstacle_changed
_raw_scan = do_scan
def do_scan(zone, *a, **k):
    _tracker.arrived(zone)
    try:
        return _raw_scan(zone, *a, **k)
    finally:
        _tracker.left(zone)
# ----------------------------------------------------------------------

'''
shutil.copy(P, "patrol_web_before_extras.py")
i = src.index("def control_loop")
if "import threading" not in src[:i] and "\nimport threading" not in src:
    HOOK = "import threading\n" + HOOK
if "import time" not in src:
    HOOK = "import time\n" + HOOK
open(P, "w").write(src[:i] + HOOK.lstrip("\n") + src[i:])
print("patrol_web.py: hook added (backup: patrol_web_before_extras.py)")
calls = len(re.findall(r"mecanum_drive\(", src[i:]))
print("  mecanum_drive calls after the hook:", calls)

html = open(D).read()
if "extras.js" in html:
    print("dashboard already loads extras.js")
else:
    m = re.search(r'src="([^"]*)mqtt\.min\.js"', html)
    prefix = m.group(1) if m else "/static/"
    shutil.copy(D, "static/dashboard_before_extras.html")
    tag = f'<script src="{prefix}extras.js"></script>\n'
    html = html.replace("</body>", tag + "</body>") if "</body>" in html else html + tag
    open(D, "w").write(html)
    print(f"dashboard: added {tag.strip()}  (backup: static/dashboard_before_extras.html)")
