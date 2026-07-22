"""
Teleop myCobot 280 M5 - arsitektur 2 'node' (2 thread), gaya mycobot_ros.

  [keyboard thread]  --target di memori-->  [robot/driver thread]  --serial-->  robot
   (baca tombol cepat,                        (tulis serial lambat,
    TIDAK sentuh serial)                       ambil nilai TERBARU)

Pemisahan ini menghilangkan delay: serial yang lambat tidak lagi memblokir
pembacaan keyboard. Setara dengan node teleop + node driver di ROS,
tapi komunikasi antar-thread lewat shared state + queue (bukan topic).

Jalankan di terminal interaktif:  python teleop_node.py
Syarat: layar M5Stack base di mode 'Transponder'.

KONTROL (identik mycobot_ros):
  w/s X+/-   a/d Y+/-   x/z Z+/-
  u/j RX     i/k RY     o/l RZ
  g/h gripper buka/tutup
  1 init   2 home   3 simpan home
  +/- besar langkah (1-20%)   [space] STOP   q keluar
"""
import sys
import time
import queue
import threading
import msvcrt
from pymycobot import MyCobot280, MyCobot280Socket
from cartesian_trajectory import DEFAULT_DT, minimum_jerk_cartesian_path

PORT = "COM6"
BAUD = 115200
WIFI_PORT = 9000   # port default WLAN Server di robot

SPEED = 50
MODEL = 1
COORD_LIMITS = {
    "x": (-281.45, 281.45), "y": (-281.45, 281.45), "z": (-70, 412.67),
    "rx": (-180, 180), "ry": (-180, 180), "rz": (-180, 180),
}
COORD_NAMES = ["x", "y", "z", "rx", "ry", "rz"]
INIT_POSE = [0, 0, 0, 0, 0, 0]
DEFAULT_HOME = [0, 8, -127, 40, 0, 0]

CART = {
    "w": (0, +1), "s": (0, -1), "a": (1, +1), "d": (1, -1),
    "x": (2, +1), "z": (2, -1), "u": (3, +1), "j": (3, -1),
    "i": (4, +1), "k": (4, -1), "o": (5, +1), "l": (5, -1),
}

# ---------- shared state antar dua thread ----------
lock = threading.Lock()
target = None        # koordinat tujuan terbaru (di-update keyboard thread)
dirty = False        # True kalau target berubah & belum dikirim
cmd_q = queue.Queue()  # perintah one-shot: ('init',) ('home',) ('save',) ('grip',0/1) ('stop',)
running = True


def clamp(coords):
    out = []
    for name, val in zip(COORD_NAMES, coords):
        lo, hi = COORD_LIMITS[name]
        out.append(round(max(lo, min(hi, val)), 2))
    return out


# ======================= NODE 1: keyboard (producer) =======================
def keyboard_thread():
    global target, dirty, running
    change_percent = 5

    def change_len():
        return 250 * change_percent / 100.0

    def change_angle():
        return 180 * change_percent / 100.0

    while running:
        if not msvcrt.kbhit():
            time.sleep(0.005)   # poll keyboard ~200 Hz, ringan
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
        elif ch == "3":
            cmd_q.put(("save",))
        elif ch in ("+", "="):
            change_percent = min(20, change_percent + 1)
            print(f"step = {change_percent}%")
        elif ch in ("-", "_"):
            change_percent = max(1, change_percent - 1)
            print(f"step = {change_percent}%")
        elif ch == "g":
            cmd_q.put(("grip", 0))
        elif ch == "h":
            cmd_q.put(("grip", 1))
        elif ch in CART:
            idx, sign = CART[ch]
            delta = (change_angle() if idx >= 3 else change_len()) * sign
            with lock:
                if target is not None:
                    target[idx] += delta
                    target[:] = clamp(target)
                    dirty = True


# ======================= NODE 2: robot/driver (consumer) ===================
def robot_thread(mc, home_holder):
    global target, dirty, running
    TICK = DEFAULT_DT   # ~25 Hz kirim ke robot
    current_cmd = list(target)
    active_path = None
    while running:
        # 1) jalankan perintah one-shot lebih dulu (semua akses serial di sini)
        try:
            while True:
                cmd = cmd_q.get_nowait()
                kind = cmd[0]
                if kind == "stop":
                    active_path = None
                    mc.stop()
                    with lock:
                        c = mc.get_coords()
                        if isinstance(c, list) and len(c) == 6:
                            target[:] = clamp(c)
                            current_cmd = list(target)
                    print("STOP!")
                elif kind == "init":
                    active_path = None
                    mc.send_angles(INIT_POSE, SPEED)
                    time.sleep(0.3)
                    with lock:
                        c = mc.get_coords()
                        if isinstance(c, list) and len(c) == 6:
                            target[:] = clamp(c)
                            current_cmd = list(target)
                    print("-> INIT")
                elif kind == "home":
                    active_path = None
                    mc.send_angles(home_holder[0], SPEED)
                    time.sleep(0.3)
                    with lock:
                        c = mc.get_coords()
                        if isinstance(c, list) and len(c) == 6:
                            target[:] = clamp(c)
                            current_cmd = list(target)
                    print(f"-> HOME {home_holder[0]}")
                elif kind == "save":
                    a = mc.get_angles()
                    if isinstance(a, list) and len(a) == 6:
                        home_holder[0] = [round(v, 2) for v in a]
                        print(f"HOME disimpan: {home_holder[0]}")
                elif kind == "grip":
                    try:
                        mc.set_gripper_state(cmd[1], 50)
                        print("gripper", "BUKA" if cmd[1] == 0 else "TUTUP")
                    except Exception as e:
                        print("gripper err:", e)
        except queue.Empty:
            pass

        # 2) rencanakan ulang target TERBARU dengan minimum-jerk (latest-wins)
        snap = None
        with lock:
            if dirty and target is not None:
                snap = list(target)
                dirty = False
        if snap is not None:
            active_path = iter(minimum_jerk_cartesian_path(current_cmd, snap, dt=TICK))

        # 3) kirim satu setpoint trajectory per tick; XYZ tetap pada garis lurus
        if active_path is not None:
            try:
                point = clamp(next(active_path))
            except StopIteration:
                active_path = None
            else:
                try:
                    mc.send_coords(point, SPEED, MODEL)
                    current_cmd = point
                except Exception as e:
                    active_path = None
                    with lock:
                        target[:] = list(current_cmd)
                        dirty = False
                    print("coords err:", e)

        time.sleep(TICK)


def main():
    global target

    # Pilih koneksi: argumen IP -> WiFi (WLAN Server), tanpa argumen -> USB COM6.
    #   python teleop_node.py                 -> USB di COM6
    #   python teleop_node.py 192.168.43.5    -> WiFi ke robot di IP itu
    if len(sys.argv) > 1:
        ip = sys.argv[1]
        print(f"Mode WiFi: connect ke {ip}:{WIFI_PORT} (pastikan layar robot 'WIFI Connected')")
        mc = MyCobot280Socket(ip, WIFI_PORT)
        mode_hint = "WLAN Server (WiFi)"
    else:
        print(f"Mode USB: buka {PORT} @ {BAUD}")
        mc = MyCobot280(PORT, BAUD, timeout=0.3)
        mode_hint = "Transponder (USB)"
    time.sleep(2)

    print(f"Menunggu robot siap (mode {mode_hint})...")
    start = None
    for _ in range(40):
        v = mc.get_system_version()
        c = mc.get_coords()
        if v not in (-1, None) and isinstance(c, list) and len(c) == 6:
            start = clamp(c)
            print(f"  Robot siap! versi={v}")
            break
        time.sleep(0.4)
    if start is None:
        print("Robot tidak merespons. USB: cek mode Transponder. WiFi: cek 'WIFI Connected' & IP benar.")
        sys.exit(1)

    target = start
    home_holder = [list(DEFAULT_HOME)]

    print("\nDua node aktif: keyboard + driver minimum-jerk Cartesian. 'q' untuk keluar.\n")

    t_robot = threading.Thread(target=robot_thread, args=(mc, home_holder), daemon=True)
    t_robot.start()
    keyboard_thread()   # jalan di main thread (msvcrt butuh konsol utama)

    t_robot.join(timeout=1.0)
    print("Selesai.")


if __name__ == "__main__":
    main()
