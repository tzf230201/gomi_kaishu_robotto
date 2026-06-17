"""Cek cepat koneksi WiFi ke robot via MyCobot280Socket."""
import time
from pymycobot import MyCobot280Socket

IP = "192.168.137.140"
PORT = 9000

print(f"Connect ke {IP}:{PORT} ...")
mc = MyCobot280Socket(IP, PORT)
time.sleep(1)

print("Versi sistem :", mc.get_system_version())
print("Sudut sendi  :", mc.get_angles())
print("Koordinat    :", mc.get_coords())
mc.set_color(0, 255, 0)
print("LED diset hijau. Kalau menyala -> WiFi 100% jalan!")
