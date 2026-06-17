"""
Teleop keyboard myCobot 280 M5 - KONTROL CARTESIAN (gaya mycobot_ros).
Diadaptasi dari elephantrobotics/mycobot_ros teleop_keyboard.py
ke pemanggilan pymycobot langsung (tanpa ROS).

Jalankan di terminal interaktif:  python teleop_keyboard.py
Syarat: layar M5Stack base di mode 'Transponder'.

Bedanya dengan versi sendi: ini menggerakkan UJUNG GRIPPER di ruang X/Y/Z
(translasi) + roll/pitch/yaw (rotasi). Jauh lebih mulus & intuitif.

KONTROL (sama persis dengan mycobot_ros):
  w / s : X +/-        (maju / mundur)
  a / d : Y +/-        (kiri / kanan)
  x / z : Z +/-        (naik / turun)
  u / j : RX +/-       (roll)
  i / k : RY +/-       (pitch)
  o / l : RZ +/-       (yaw)
  g / h : gripper buka / tutup
  1     : pose init   [0,0,0,0,0,0]
  2     : pose home   [0,8,-127,40,0,0]
  3     : simpan pose saat ini sebagai home
  + / - : besar langkah (1%..20%)
  [space]: STOP (rem darurat)
  q     : keluar
"""
import sys
import time
import msvcrt
from pymycobot import MyCobot280

PORT = "COM5"
BAUD = 115200

# --- konstanta dari mycobot_ros teleop_keyboard.py ---
SPEED = 50
MODEL = 1  # 1 = gerak linear (interpolasi mulus)
COORD_LIMITS = {
    "x": (-281.45, 281.45),
    "y": (-281.45, 281.45),
    "z": (-70, 420.67),
    "rx": (-180, 180),
    "ry": (-180, 180),
    "rz": (-180, 180),
}
INIT_POSE = [0, 0, 0, 0, 0, 0]
DEFAULT_HOME = [0, 8, -127, 40, 0, 0]
COORD_NAMES = ["x", "y", "z", "rx", "ry", "rz"]


def wait_ready(mc, tries=40):
    print("Menunggu robot siap (pastikan layar di mode Transponder)...")
    for _ in range(tries):
        v = mc.get_system_version()
        c = mc.get_coords()
        if v not in (-1, None) and isinstance(c, list) and len(c) == 6:
            print(f"  Robot siap! versi={v}")
            return c
        time.sleep(0.4)
    return None


def clamp_coords(coords):
    out = []
    for name, val in zip(COORD_NAMES, coords):
        lo, hi = COORD_LIMITS[name]
        out.append(round(max(lo, min(hi, val)), 2))
    return out


def main():
    mc = MyCobot280(PORT, BAUD, timeout=0.3)
    time.sleep(2)

    coords = wait_ready(mc)
    if coords is None:
        print("Robot tidak merespons. Masuk mode Transponder di layar base, lalu ulangi.")
        sys.exit(1)

    record = clamp_coords(coords)
    home_pose = list(DEFAULT_HOME)
    change_percent = 5  # 1..20

    def change_len():
        return 250 * change_percent / 100.0   # mm per tekan (translasi)

    def change_angle():
        return 180 * change_percent / 100.0   # derajat per tekan (rotasi)

    # peta tombol translasi/rotasi: (index coord, arah)
    cart = {
        "w": (0, +1), "s": (0, -1),   # X
        "a": (1, +1), "d": (1, -1),   # Y
        "x": (2, +1), "z": (2, -1),   # Z
        "u": (3, +1), "j": (3, -1),   # RX
        "i": (4, +1), "k": (4, -1),   # RY
        "o": (5, +1), "l": (5, -1),   # RZ
    }

    def show():
        print(f"  step={change_percent}%  coords={record}")

    print("\nSiap! Kontrol Cartesian aktif. 'q' untuk keluar.\n")
    show()

    TICK = 0.06  # laju kontrol ~16 Hz; cukup mulus & anti-backlog

    while True:
        # --- 1) KURAS semua tombol yang menumpuk pada tick ini ---
        axis_dir = {}      # idx -> arah; hanya 1 langkah/sumbu per tick
        quit_now = False
        while msvcrt.kbhit():
            ch = msvcrt.getch().decode("latin-1").lower()

            if ch == "q":
                quit_now = True
                break
            elif ch == " ":
                mc.stop()
                record = clamp_coords(mc.get_coords() or record)
                axis_dir.clear()
                print("STOP! (rem darurat)")
            elif ch == "1":
                mc.send_angles(INIT_POSE, SPEED)
                time.sleep(0.3)
                record = clamp_coords(mc.get_coords() or record)
                axis_dir.clear()
                print("-> pose INIT")
            elif ch == "2":
                mc.send_angles(home_pose, SPEED)
                time.sleep(0.3)
                record = clamp_coords(mc.get_coords() or record)
                axis_dir.clear()
                print(f"-> pose HOME {home_pose}")
            elif ch == "3":
                a = mc.get_angles()
                if isinstance(a, list) and len(a) == 6:
                    home_pose = [round(v, 2) for v in a]
                    print(f"HOME disimpan: {home_pose}")
            elif ch in ("+", "="):
                change_percent = min(20, change_percent + 1)
                print(f"step = {change_percent}%")
            elif ch in ("-", "_"):
                change_percent = max(1, change_percent - 1)
                print(f"step = {change_percent}%")
            elif ch == "g":
                try:
                    mc.set_gripper_state(0, 50)  # 0 = buka
                    print("gripper BUKA")
                except Exception as e:
                    print("gripper err:", e)
            elif ch == "h":
                try:
                    mc.set_gripper_state(1, 50)  # 1 = tutup
                    print("gripper TUTUP")
                except Exception as e:
                    print("gripper err:", e)
            elif ch in cart:
                idx, sign = cart[ch]
                axis_dir[idx] = sign   # arah terbaru menang; 1 langkah/tick

        if quit_now:
            print("\nKeluar.")
            break

        # --- 2) Terapkan SATU langkah/sumbu aktif, kirim send_coords SEKALI ---
        if axis_dir:
            for idx, sign in axis_dir.items():
                delta = (change_angle() if idx >= 3 else change_len()) * sign
                record[idx] += delta
            record = clamp_coords(record)
            mc.send_coords(record, SPEED, MODEL)

        time.sleep(TICK)


if __name__ == "__main__":
    main()
