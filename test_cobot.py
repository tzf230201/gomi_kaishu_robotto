"""
Test koneksi myCobot 280 M5 di COM6.
Jalankan: python test_cobot.py
"""
import time
from pymycobot import MyCobot280

PORT = "COM6"
BAUD = 115200

SPEED = 50  # kecepatan gerak robot (0-100)
DELAY_MOVE = 3.0  # delay tiap gerakan (detik)
DELAY_GRIPPER = 1.0  # delay tiap buka/tutup gripper (detik)
GRIPPER_OPEN = 0  # buka gripper
GRIPPER_CLOSE = 1  # tutup gripper

def gripper_open():
    mc.set_gripper_state(GRIPPER_OPEN, SPEED)
    time.sleep(DELAY_GRIPPER)

def gripper_close():
    mc.set_gripper_state(GRIPPER_CLOSE, SPEED)
    time.sleep(DELAY_GRIPPER)

def origin():
    mc.send_angles([0, 0, 0, 0, 0, 0], SPEED)
    time.sleep(DELAY_MOVE)


def front_pose():
    mc.send_coords([200, 0, -40, 0, 180, 0], SPEED)
    time.sleep(DELAY_MOVE)

def back_pose():
    mc.send_coords([-140, 0, 250, 0, 180, 0], SPEED)
    time.sleep(DELAY_MOVE)

print(f"Menghubungkan ke {PORT} @ {BAUD} ...")
mc = MyCobot280(PORT, BAUD)
time.sleep(1)  # beri waktu serial settle

# 1. Cek firmware version (kalau ini balas, koneksi & firmware OK)
print("Versi sistem :", mc.get_system_version())

# 2. Baca sudut tiap sendi (derajat)
print("Sudut sendi  :", mc.get_angles())

# 3. Baca koordinat ujung (x,y,z,rx,ry,rz)
print("Koordinat    :", mc.get_coords())

# 4. Nyalakan LED hijau di atom head sebagai tanda hidup
mc.set_color(0, 255, 0)
print("LED diset hijau. Jika menyala, koneksi 100% berhasil!")

mc.send_angles([0, 0, 0, 0, 0, 0], SPEED)  # set semua sudut ke 0 derajat
time.sleep(DELAY_MOVE)
gripper_open()  # buka gripper
time.sleep(DELAY_GRIPPER)
front_pose()  # pindah ke posisi depan
gripper_close()  # tutup gripper
time.sleep(DELAY_GRIPPER)
mc.send_angles([0, 0, 0, 0, 0, 0], SPEED)  # set semua sudut ke 0 derajat
time.sleep(DELAY_MOVE)
back_pose()  # pindah ke posisi belakang
time.sleep(DELAY_MOVE)
gripper_open()  # buka gripper
time.sleep(DELAY_GRIPPER)
mc.send_angles([0, 0, 0, 0, 0, 0], SPEED)  # set semua sudut ke 0 derajat
time.sleep(DELAY_MOVE)