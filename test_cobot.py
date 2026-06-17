"""
Test koneksi myCobot 280 M5 di COM5.
Jalankan: python test_cobot.py
"""
import time
from pymycobot import MyCobot280

PORT = "COM5"
BAUD = 115200

print(f"Menghubungkan ke {PORT} @ {BAUD} ...")
mc = MyCobot280(PORT, BAUD)
time.sleep(2)  # beri waktu serial settle

# 1. Cek firmware version (kalau ini balas, koneksi & firmware OK)
print("Versi sistem :", mc.get_system_version())

# 2. Baca sudut tiap sendi (derajat)
print("Sudut sendi  :", mc.get_angles())

# 3. Baca koordinat ujung (x,y,z,rx,ry,rz)
print("Koordinat    :", mc.get_coords())

# 4. Nyalakan LED hijau di atom head sebagai tanda hidup
mc.set_color(0, 255, 0)
print("LED diset hijau. Jika menyala, koneksi 100% berhasil!")
