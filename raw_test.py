"""
Tes mentah: kirim perintah get-version ke robot, lihat byte balasan.
"""
import serial, time

ser = serial.Serial("COM6", 115200, timeout=2)
time.sleep(2)
ser.reset_input_buffer()

# Frame protokol myCobot: 0xFE 0xFE len cmd footer(0xFA)
# cmd 0x00 = get_system_version
frame = bytes([0xFE, 0xFE, 0x02, 0x00, 0xFA])
print("Kirim:", frame.hex())
ser.write(frame)
time.sleep(0.5)

n = ser.in_waiting
data = ser.read(n if n else 64)
print(f"Diterima {len(data)} byte:", data.hex() if data else "(KOSONG - robot diam)")
ser.close()
