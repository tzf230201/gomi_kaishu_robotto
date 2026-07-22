"""
Buka port TANPA memicu reset ESP32 (DTR/RTS ditahan rendah),
lalu kirim perintah get-version & set-color via protokol mentah.
"""
import serial, time

ser = serial.Serial()
ser.port = "COM6"
ser.baudrate = 115200
ser.timeout = 1
# Kunci: jangan biarkan DTR/RTS toggle -> mencegah auto-reset M5Stack
ser.dtr = False
ser.rts = False
ser.open()
print("Port dibuka tanpa reset. Tunggu sebentar...")
time.sleep(1)
ser.reset_input_buffer()

def send(frame, label):
    ser.write(bytes(frame))
    time.sleep(0.3)
    n = ser.in_waiting
    data = ser.read(n if n else 32)
    print(f"  {label}: {data.hex() if data else '(kosong)'}")
    return data

# get_system_version  -> cmd 0x00
for i in range(5):
    d = send([0xFE, 0xFE, 0x02, 0x00, 0xFA], f"versi (coba {i+1})")
    if d:
        break
    time.sleep(0.5)

# set_color(255,0,0) MERAH -> cmd 0x6A r g b
send([0xFE, 0xFE, 0x05, 0x6A, 255, 0, 0, 0xFA], "set MERAH")
time.sleep(2)
send([0xFE, 0xFE, 0x05, 0x6A, 0, 255, 0, 0xFA], "set HIJAU")
time.sleep(2)

ser.close()
print("Selesai.")
