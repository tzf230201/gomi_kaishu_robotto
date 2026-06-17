"""
Test koneksi myCobot 280 M5 - versi dengan retry & diagnosa.
"""
import time
from pymycobot import MyCobot280

PORT = "COM5"

for baud in (115200, 1000000):
    print(f"\n===== Coba baudrate {baud} =====")
    try:
        mc = MyCobot280(PORT, baud)
    except Exception as e:
        print("  Gagal buka port:", e)
        continue
    time.sleep(3)  # beri waktu controller boot

    ok = False
    for i in range(8):
        v = mc.get_system_version()
        a = mc.get_angles()
        print(f"  percobaan {i+1}: versi={v}  angles={a}")
        if v not in (-1, None) or (isinstance(a, list)):
            ok = True
            break
        time.sleep(0.8)

    if ok:
        print("  >>> ROBOT MERESPONS! Koneksi berhasil.")
        mc.set_color(0, 255, 0)
        break
    else:
        print("  >>> Tidak ada respons di baudrate ini.")
