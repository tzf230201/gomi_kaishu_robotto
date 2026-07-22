import time
from pymycobot import MyCobot280

mc = MyCobot280("COM6", 115200)
time.sleep(2)

# --- Tunggu sampai robot BENAR-BENAR siap merespons ---
print("Menunggu robot siap...")
ready = False
for i in range(30):
    v = mc.get_system_version()
    if v not in (-1, None):
        print(f"  Robot siap! versi={v} (setelah {i+1} percobaan)")
        ready = True
        break
    time.sleep(0.5)

if not ready:
    print("  Robot tetap tidak merespons. Cek apakah layar masih di mode Transponder.")
    raise SystemExit

# --- Sekarang baru kirim warna (robot sudah pasti mendengar) ---
colors = [
    ("MERAH",  (255, 0, 0)),
    ("HIJAU",  (0, 255, 0)),
    ("BIRU",   (0, 0, 255)),
    ("PUTIH",  (255, 255, 255)),
]

for name, (r, g, b) in colors:
    mc.set_color(r, g, b)
    print(f"-> set {name} ({r},{g},{b})")
    time.sleep(2)

print("\nSelesai. Warna mana yang muncul?")
