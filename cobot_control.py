"""
Kontrol dasar myCobot 280 M5 di COM5.
Syarat: layar base HARUS di mode 'Transponder'.
Jalankan: python cobot_control.py
"""
import time
from pymycobot import MyCobot280

mc = MyCobot280("COM5", 115200)
time.sleep(2)

# --- Baca status ---
print("Versi   :", mc.get_system_version())
print("Sudut   :", mc.get_angles())
print("Koord   :", mc.get_coords())

# --- Gerak ke posisi 'home' (semua sendi 0 derajat), kecepatan 40 ---
print("\nMenggerakkan ke posisi home...")
mc.send_angles([0, 0, 0, 0, 0, 0], 40)
time.sleep(4)

# --- Gerakkan sendi 1 (base) ke 90 derajat ---
print("Menggerakkan sendi 1 ke 90 derajat...")
mc.send_angle(1, 90, 40)   # (id sendi 1-6, sudut, kecepatan)
time.sleep(3)

# --- Kembali ke home ---
mc.send_angles([0, 0, 0, 0, 0, 0], 40)
time.sleep(4)

# --- Lepas torsi (robot bisa digerakkan tangan) ---
# mc.release_all_servos()

print("\nSelesai.")
