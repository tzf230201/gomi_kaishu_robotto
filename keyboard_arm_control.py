"""
Kontrol lengan myCobot 280 M5 pakai KEYBOARD (Windows).
Jalankan di terminal interaktif:  python keyboard_arm_control.py

Syarat: layar M5Stack base di mode 'Transponder'.

KONTROL:
  Sendi 1 : a / z   (+/-)
  Sendi 2 : s / x
  Sendi 3 : d / c
  Sendi 4 : f / v
  Sendi 5 : g / b
  Sendi 6 : h / n
  [space] : STOP (rem darurat)
  [0]     : kembali ke HOME (semua 0 derajat)
  [+]/[-] : naik / turun kecepatan
  [k]     : ganti besar langkah (step) 1 -> 3 -> 5 -> 10 derajat
  [l]     : LED random
  [esc]   : keluar
"""
import sys
import time
import random
import msvcrt
from pymycobot import MyCobot280

PORT = "COM6"
BAUD = 115200

# id sendi (1-6) untuk tiap pasang tombol (tambah, kurang)
KEYMAP = {
    b"a": (1, +1), b"z": (1, -1),
    b"s": (2, +1), b"x": (2, -1),
    b"d": (3, +1), b"c": (3, -1),
    b"f": (4, +1), b"v": (4, -1),
    b"g": (5, +1), b"b": (5, -1),
    b"h": (6, +1), b"n": (6, -1),
}

# batas aman sudut per sendi (derajat) untuk myCobot 280
LIMITS = [(-168, 168), (-135, 135), (-150, 150), (-145, 145), (-165, 165), (-180, 180)]

STEPS = [1, 3, 5, 10]


def wait_ready(mc, tries=40):
    print("Menunggu robot siap (pastikan layar di mode Transponder)...")
    for i in range(tries):
        v = mc.get_system_version()
        a = mc.get_angles()
        if v not in (-1, None) and isinstance(a, list) and len(a) == 6:
            print(f"  Robot siap! versi={v}")
            return a
        time.sleep(0.4)
    return None


def clamp(joint_idx, value):
    lo, hi = LIMITS[joint_idx]
    return max(lo, min(hi, value))


def main():
    mc = MyCobot280(PORT, BAUD, timeout=0.3)
    time.sleep(2)

    angles = wait_ready(mc)
    if angles is None:
        print("Robot tidak merespons. Cek mode Transponder di layar base, lalu coba lagi.")
        sys.exit(1)

    target = [round(float(x), 2) for x in angles]
    speed = 40
    step_i = 1  # mulai dari STEPS[1] = 3 derajat

    print("\nSiap! Tekan tombol kontrol (lihat daftar di atas). ESC untuk keluar.\n")
    print(f"  Step={STEPS[step_i]}deg  Speed={speed}  Target={target}")

    while True:
        if not msvcrt.kbhit():
            time.sleep(0.02)
            continue
        ch = msvcrt.getch()

        if ch == b"\x1b":  # ESC
            print("\nKeluar.")
            break

        if ch == b" ":
            mc.stop()
            print("STOP! (rem darurat)")
            target = [round(float(x), 2) for x in (mc.get_angles() or target)]
            continue

        if ch == b"0":
            target = [0, 0, 0, 0, 0, 0]
            mc.send_angles(target, speed)
            print(f"-> HOME  speed={speed}")
            continue

        if ch in (b"+", b"="):
            speed = min(100, speed + 10)
            print(f"speed = {speed}")
            continue
        if ch in (b"-", b"_"):
            speed = max(10, speed - 10)
            print(f"speed = {speed}")
            continue

        if ch == b"k":
            step_i = (step_i + 1) % len(STEPS)
            print(f"step = {STEPS[step_i]} derajat")
            continue

        if ch == b"l":
            mc.set_color(random.randint(0, 255), random.randint(0, 255), random.randint(0, 255))
            print("LED random")
            continue

        if ch in KEYMAP:
            joint, sign = KEYMAP[ch]
            idx = joint - 1
            target[idx] = round(clamp(idx, target[idx] + sign * STEPS[step_i]), 2)
            mc.send_angles(target, speed)
            print(f"-> sendi {joint} {'+' if sign>0 else '-'}  target={target}")
            continue

        # tombol lain diabaikan


if __name__ == "__main__":
    main()
