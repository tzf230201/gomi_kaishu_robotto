"""
Klien teleop keyboard via WiFi -> cobot_bridge.py.

Jalankan cobot_bridge.py di PC yang colok USB ke robot, lalu jalankan klien ini
di perangkat MANA SAJA pada WiFi yang sama:

    python wifi_teleop_client.py 192.168.1.50
    (ganti dengan IP yang ditampilkan cobot_bridge saat start)

Tanpa argumen -> pakai 127.0.0.1 (uji di PC yang sama).

KONTROL (identik mycobot_ros):
  w/s X+/-  a/d Y+/-  x/z Z+/-   u/j RX  i/k RY  o/l RZ
  g/h gripper   1 init   2 home   +/- step   [space] STOP   q keluar
"""
import sys
import json
import time
import queue
import threading
import urllib.request
import msvcrt
from cartesian_trajectory import DEFAULT_DT, minimum_jerk_cartesian_path

BASE = sys.argv[1] if len(sys.argv) > 1 else "127.0.0.1"
if not BASE.startswith("http"):
    BASE = f"http://{BASE}:8765"

SPEED = 50
MODEL = 1
COORD_LIMITS = {
    "x": (-281.45, 281.45), "y": (-281.45, 281.45), "z": (-70, 412.67),
    "rx": (-180, 180), "ry": (-180, 180), "rz": (-180, 180),
}
COORD_NAMES = ["x", "y", "z", "rx", "ry", "rz"]
INIT_POSE = [0, 0, 0, 0, 0, 0]
HOME_POSE = [0, 8, -127, 40, 0, 0]
CART = {
    "w": (0, +1), "s": (0, -1), "a": (1, +1), "d": (1, -1),
    "x": (2, +1), "z": (2, -1), "u": (3, +1), "j": (3, -1),
    "i": (4, +1), "k": (4, -1), "o": (5, +1), "l": (5, -1),
}

lock = threading.Lock()
target = None
dirty = False
cmd_q = queue.Queue()
running = True


def http(method, path, payload=None, timeout=2.0):
    url = BASE + path
    data = json.dumps(payload).encode() if payload is not None else None
    req = urllib.request.Request(url, data=data, method=method,
                                 headers={"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read().decode())


def clamp(coords):
    out = []
    for name, val in zip(COORD_NAMES, coords):
        lo, hi = COORD_LIMITS[name]
        out.append(round(max(lo, min(hi, val)), 2))
    return out


# ---------------- NODE 1: keyboard (producer) ----------------
def keyboard_thread():
    global target, dirty, running
    change_percent = 5
    while running:
        if not msvcrt.kbhit():
            time.sleep(0.005)
            continue
        ch = msvcrt.getch().decode("latin-1").lower()
        if ch == "q":
            running = False
            return
        elif ch == " ":
            cmd_q.put(("stop",))
        elif ch == "1":
            cmd_q.put(("init",))
        elif ch == "2":
            cmd_q.put(("home",))
        elif ch in ("+", "="):
            change_percent = min(20, change_percent + 1); print(f"step={change_percent}%")
        elif ch in ("-", "_"):
            change_percent = max(1, change_percent - 1); print(f"step={change_percent}%")
        elif ch == "g":
            cmd_q.put(("grip", 0))
        elif ch == "h":
            cmd_q.put(("grip", 1))
        elif ch in CART:
            idx, sign = CART[ch]
            delta = (180 * change_percent / 100.0 if idx >= 3
                     else 250 * change_percent / 100.0) * sign
            with lock:
                if target is not None:
                    target[idx] += delta
                    target[:] = clamp(target)
                    dirty = True


# ---------------- NODE 2: driver via WiFi (consumer) ----------------
def driver_thread():
    global target, dirty, running
    TICK = DEFAULT_DT
    current_cmd = list(target)
    active_path = None
    while running:
        try:
            while True:
                cmd = cmd_q.get_nowait()
                try:
                    if cmd[0] == "stop":
                        active_path = None
                        http("POST", "/stop")
                        st = http("GET", "/status")
                        c = st.get("coords")
                        if isinstance(c, list) and len(c) == 6:
                            with lock:
                                target[:] = clamp(c)
                                current_cmd = list(target)
                        print("STOP!")
                    elif cmd[0] == "init":
                        active_path = None
                        http("POST", "/angles", {"angles": INIT_POSE, "speed": SPEED})
                        time.sleep(0.4)
                        st = http("GET", "/status"); c = st.get("coords")
                        if isinstance(c, list) and len(c) == 6:
                            with lock:
                                target[:] = clamp(c)
                                current_cmd = list(target)
                        print("-> INIT")
                    elif cmd[0] == "home":
                        active_path = None
                        http("POST", "/angles", {"angles": HOME_POSE, "speed": SPEED})
                        time.sleep(0.4)
                        st = http("GET", "/status"); c = st.get("coords")
                        if isinstance(c, list) and len(c) == 6:
                            with lock:
                                target[:] = clamp(c)
                                current_cmd = list(target)
                        print("-> HOME")
                    elif cmd[0] == "grip":
                        http("POST", "/gripper", {"flag": cmd[1], "speed": 50})
                        print("gripper", "BUKA" if cmd[1] == 0 else "TUTUP")
                except Exception as e:
                    print("cmd err:", e)
        except queue.Empty:
            pass

        snap = None
        with lock:
            if dirty and target is not None:
                snap = list(target); dirty = False
        if snap is not None:
            active_path = iter(minimum_jerk_cartesian_path(current_cmd, snap, dt=TICK))

        if active_path is not None:
            try:
                point = clamp(next(active_path))
            except StopIteration:
                active_path = None
            except Exception as e:
                active_path = None
                print("trajectory err:", e)
            else:
                try:
                    http(
                        "POST",
                        "/coords",
                        {"coords": point, "speed": SPEED, "model": MODEL, "realtime": True},
                    )
                    current_cmd = point
                except Exception as e:
                    print("coords err:", e)
        time.sleep(TICK)


def main():
    global target
    print(f"Menghubungkan ke bridge: {BASE} ...")
    try:
        st = http("GET", "/status", timeout=4.0)
    except Exception as e:
        print("Gagal konek ke bridge:", e)
        print("Pastikan cobot_bridge.py jalan di PC robot & IP/port benar, WiFi sama.")
        sys.exit(1)

    c = st.get("coords")
    if not (isinstance(c, list) and len(c) == 6):
        print("Bridge konek, tapi robot belum merespons. Cek mode Transponder. status:", st)
        sys.exit(1)

    target = clamp(c)
    print(f"Terhubung! coords awal = {target}")
    print("Kontrol minimum-jerk Cartesian aktif. 'q' untuk keluar.\n")

    t = threading.Thread(target=driver_thread, daemon=True)
    t.start()
    keyboard_thread()
    t.join(timeout=1.0)
    print("Selesai.")


if __name__ == "__main__":
    main()
