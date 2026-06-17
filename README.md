# Gomi Kaishuu Robotto — myCobot 280 M5

Kontrol lengan kolaboratif **myCobot 280 M5** (Elephant Robotics) via **USB** maupun **WiFi**, lengkap dengan teleop keyboard berbasis **inverse kinematics** (kontrol Cartesian).

<p align="center">
  <img src="image.png" alt="myCobot 280 M5 terpasang di meja lab" width="420">
</p>
<p align="center"><em>myCobot 280 M5 — setup di lab</em></p>

---

## Daftar Isi
1. [Persiapan](#1-persiapan)
2. [Struktur File](#2-struktur-file)
3. [Koneksi via USB](#3-koneksi-via-usb)
4. [Koneksi via WiFi](#4-koneksi-via-wifi)
5. [Cara Kontrol: Forward vs Inverse Kinematics](#5-cara-kontrol-forward-vs-inverse-kinematics)
6. [Teleop Keyboard](#6-teleop-keyboard)
7. [Troubleshooting](#7-troubleshooting)
8. [Keselamatan](#8-keselamatan)

---

## 1. Persiapan

**Software:**
```powershell
pip install pymycobot --upgrade
```
- `pymycobot` (teruji di **4.0.4**) + `pyserial` (otomatis ikut)
- Python 3.8+ di Windows (script keyboard pakai `msvcrt`, khusus Windows)

**Firmware robot** (flash via aplikasi **myStudio**, sekali saja):
| Controller | Lokasi | Firmware |
|---|---|---|
| **Basic** | M5Stack di base (layar besar) | `minirobot` / `Transponder` |
| **Atom** | M5Atom di kepala lengan | `AtomMain` (factory) |

> Firmware `minirobot` menyediakan **menu** di layar dengan opsi **Transponder** (USB) dan **WLAN Server** (WiFi).

---

## 2. Struktur File

| File | Fungsi |
|---|---|
| **`teleop_node.py`** ⭐ | Teleop keyboard Cartesian (IK), arsitektur 2-thread. **USB atau WiFi.** Skrip utama. |
| `teleop_keyboard.py` | Teleop Cartesian (IK) versi loop tunggal (USB). |
| `keyboard_arm_control.py` | Teleop **per-sendi** (forward kinematics), versi sederhana (USB). |
| `cobot_bridge.py` | Server HTTP — driver robot yang bisa diakses banyak klien via WiFi. |
| `wifi_teleop_client.py` | Klien keyboard yang kirim perintah ke `cobot_bridge.py` lewat WiFi. |
| `cobot_control.py` | Demo gerak dasar (home, gerak sendi). |
| `wifi_ping.py` | Tes cepat koneksi WiFi (`MyCobot280Socket`). |
| `test_cobot.py` / `test_cobot2.py` | Tes koneksi USB (dasar / dengan retry). |
| `test_cobot_com5.py` | Diagnostik lengkap (raw serial + pymycobot, argumen `--port --baud --led`). |
| `poll_cobot_com5.py` | Polling sampai robot merespons. |
| `raw_test.py` / `no_reset_test.py` | Tes serial mentah / buka port tanpa reset ESP32. |
| `led_test.py` | Siklus warna LED dengan loop pemanasan. |

---

## 3. Koneksi via USB

Robot M5 dikontrol via **USB Type-C** (chip CH9102 → muncul sebagai `COMx`, mis. **COM5**).

**Langkah:**
1. Colok USB + **adaptor daya DC** (USB saja tidak cukup untuk menggerakkan sendi).
2. Di layar M5Stack base, pakai tombol fisik → pilih & **masuk** ke mode **"Transponder"**.
   Layar harus menampilkan **"Transponder"** (bukan menu).
3. Cek port:
   ```powershell
   python -c "import serial.tools.list_ports as p; [print(x.device, x.description) for x in p.comports()]"
   ```
4. Tes koneksi:
   ```powershell
   python test_cobot2.py
   ```
   Berhasil bila keluar versi (mis. `7.3`) dan list 6 sudut sendi.

**Kode minimal (USB):**
```python
from pymycobot import MyCobot280
import time
mc = MyCobot280("COM5", 115200)
time.sleep(2)
print(mc.get_angles())
```

> ⚠️ **Wajib loop pemanasan.** Setelah buka port, M5Stack sempat reboot; perintah pertama sering balas `-1`. Ulang `get_angles()` beberapa kali sampai dapat list valid sebelum mengirim gerakan. Semua skrip di sini sudah melakukannya.

---

## 4. Koneksi via WiFi

Base M5Stack (ESP32) punya WiFi sendiri — **tanpa kabel, tanpa masalah reset**. Lebih stabil dari USB.

**Langkah:**
1. **Buat hotspot 2.4 GHz** (HP atau Windows Mobile Hotspot) dengan kredensial default robot:
   - SSID: **`MyCobotWiFi2.4G`**
   - Password: **`mycobot123`**
   > Untuk pakai router sendiri, set SSID/password router ke firmware lewat utilitas **UartAssist** dulu.
2. Di layar M5Stack base → tombol fisik → pilih **"WLAN Server"** → masuk.
3. Tunggu layar berubah jadi **"WIFI Connected"** dan menampilkan **IP** + **Port** (default **9000**).
   Contoh: `192.168.137.140 : 9000`.
4. Tes koneksi (edit IP di dalam `wifi_ping.py` bila perlu):
   ```powershell
   python wifi_ping.py
   ```

**Kode minimal (WiFi):**
```python
from pymycobot import MyCobot280Socket
mc = MyCobot280Socket("192.168.137.140", 9000)   # IP dari layar robot
print(mc.get_angles())
```

> API `MyCobot280Socket` **identik** dengan `MyCobot280` — semua perintah di bawah berlaku sama untuk USB maupun WiFi.

---

## 5. Cara Kontrol: Forward vs Inverse Kinematics

myCobot punya **dua cara** memerintah gerakan. Firmware robot yang menghitung kinematikanya secara internal.

### a) Forward / Joint control — `send_angles`
Kamu tentukan **6 sudut sendi** langsung (derajat). Tidak ada solusi IK; sendi langsung ke nilai itu.
```python
mc.send_angles([0, 0, 0, 0, 0, 0], 50)   # ([j1..j6 derajat], kecepatan 0-100)
print(mc.get_angles())                    # baca sudut sendi sekarang
```

### b) Inverse Kinematics / Cartesian control — `send_coords` ⭐
Kamu tentukan **posisi & orientasi ujung gripper** di ruang 3D. **Firmware menyelesaikan inverse kinematics** untuk menghitung sudut tiap sendi.

```python
# coords = [x, y, z, rx, ry, rz]
#   x,y,z  : posisi ujung (mm) relatif ke base robot
#   rx,ry,rz : orientasi (derajat, sudut Euler)
mc.send_coords([200, 0, 200, 0, 0, 0], 50, 1)
#               ^coords                  ^spd ^mode
print(mc.get_coords())   # baca pose Cartesian sekarang (forward kinematics)
```

**Argumen `mode` (cara interpolasi lintasan IK):**
| mode | Arti | Kapan dipakai |
|---|---|---|
| `0` | **Angular** — interpolasi di ruang-sendi | Gerak cepat, lintasan ujung melengkung |
| `1` | **Linear** — ujung bergerak **garis lurus** di ruang Cartesian | Gerak presisi/halus (dipakai teleop) |

**Sistem koordinat & batas kerja (myCobot 280):**
| Sumbu | Rentang aman |
|---|---|
| x | −281.45 … 281.45 mm |
| y | −281.45 … 281.45 mm |
| z | −70 … 420.67 mm |
| rx, ry, rz | −180 … 180° |

> Jika target **di luar jangkauan**, IK tidak punya solusi (`unsolvable`) → lengan diam/menolak. Geser target lebih dekat atau ubah orientasi.

**Gripper:**
```python
mc.set_gripper_state(0, 50)   # 0 = buka, 1 = tutup ; (flag, kecepatan)
```

### Contoh IK lengkap (pick sederhana)
```python
import time
from pymycobot import MyCobot280Socket
mc = MyCobot280Socket("192.168.137.140", 9000)

mc.send_coords([200, 0, 250, 180, 0, 0], 50, 1); time.sleep(3)  # di atas objek
mc.send_coords([200, 0, 120, 180, 0, 0], 30, 1); time.sleep(3)  # turun (IK garis lurus)
mc.set_gripper_state(1, 50);                       time.sleep(2)  # jepit
mc.send_coords([200, 0, 250, 180, 0, 0], 50, 1); time.sleep(3)  # angkat
```

---

## 6. Teleop Keyboard

Kontrol real-time pakai keyboard. **`teleop_node.py`** adalah yang utama — kontrol **Cartesian (IK)**, arsitektur 2-thread (keyboard responsif, anti-lag), dan bisa **USB atau WiFi**.

**Jalankan:**
```powershell
# Mode USB (butuh layar di Transponder)
python teleop_node.py

# Mode WiFi (butuh layar di WLAN Server / "WIFI Connected")
python teleop_node.py 192.168.137.140
```

**Peta tombol (mengikuti `mycobot_ros` resmi):**
| Tombol | Aksi | | Tombol | Aksi |
|---|---|---|---|---|
| `w` / `s` | X +/− | | `g` / `h` | gripper buka/tutup |
| `a` / `d` | Y +/− | | `1` | pose init `[0,0,0,0,0,0]` |
| `x` / `z` | Z +/− | | `2` | pose home `[0,8,-127,40,0,0]` |
| `u` / `j` | roll (RX) | | `3` | simpan pose sekarang sbg home |
| `i` / `k` | pitch (RY) | | `+` / `-` | besar langkah 1–20% |
| `o` / `l` | yaw (RZ) | | `space` | STOP darurat / `q` keluar |

> Semua gerakan teleop memakai `send_coords` → **murni inverse kinematics**.

**Arsitektur (mirip node ROS):**
```
[thread keyboard]  --target di memori-->  [thread driver]  --serial/WiFi-->  robot
 (baca tombol cepat,                       (kirim send_coords,
  tak sentuh I/O)                           "latest-wins", anti-backlog)
```

### Alternatif: kontrol via HTTP bridge (multi-klien)
Untuk kontrol dari banyak perangkat/browser, jalankan driver sebagai server:
```powershell
python cobot_bridge.py                      # di PC yang colok USB ke robot
python wifi_teleop_client.py 192.168.x.x    # di perangkat lain pada WiFi sama
```
Endpoint: `GET /status`, `POST /coords`, `POST /angles`, `POST /gripper`, `POST /color`, `POST /jog`, `POST /stop`.

---

## 7. Troubleshooting

| Gejala | Penyebab & solusi |
|---|---|
| Semua perintah balas `-1` (USB) | Layar **belum di mode Transponder**. Masuk Transponder via tombol fisik. |
| `-1` lalu sukses setelah beberapa coba | Normal — M5Stack reboot saat port dibuka. **Pakai loop pemanasan** (sudah ada di semua skrip). |
| `PermissionError: Access is denied` di COMx | Port dipakai program lain (myStudio / skrip lain). Tutup dulu. |
| Robot diam saat geser di teleop | Target Cartesian **di luar jangkauan IK** (`unsolvable`). Tekan `1` reset, atau geser arah lain. |
| Teleop terasa nge-lag | Pakai `teleop_node.py` (2-thread, anti-backlog), bukan versi loop tunggal. Kecilkan step (`-`). |
| WiFi tak konek | Hotspot harus **2.4 GHz**, SSID/pass persis `MyCobotWiFi2.4G` / `mycobot123`. Cek IP di layar. |
| Klien WiFi tak jangkau bridge | Buka firewall port 8765: `New-NetFirewallRule -DisplayName "cobot 8765" -Direction Inbound -Action Allow -Protocol TCP -LocalPort 8765` (Run as Admin). |

---

## 8. Keselamatan

- **Pasang adaptor daya** dan letakkan robot kokoh sebelum menggerakkan.
- **Bersihkan area kerja** — lengan bergerak fisik saat tombol ditekan.
- Tombol **`space` = rem darurat** di semua teleop.
- Mulai dengan **step kecil & kecepatan rendah** saat menguji gerakan baru.
- Batas sudut/koordinat sudah dipasang di skrip agar tidak over-travel, tapi tetap awasi gerakannya.

---

### Referensi
- [pymycobot (GitHub)](https://github.com/elephantrobotics/pymycobot)
- [Elephant Robotics — TCP/IP Control](https://docs.elephantrobotics.com/docs/gitbook-en/7-ApplicationBasePython/7.6_TCPIP.html)
- [mycobot_ros — teleop_keyboard.py](https://github.com/elephantrobotics/mycobot_ros)
- [Support myCobot 280 M5](https://www.elephantrobotics.com/en/support-280-m5-en/)
