import argparse
import time

import serial
from serial.tools import list_ports

from pymycobot import MyCobot280


GET_ANGLES_FRAME = bytes.fromhex("fe fe 02 20 fa")
SET_COLOR_FRAMES = [
    ("red", bytes.fromhex("fe fe 05 6a ff 00 00 fa")),
    ("green", bytes.fromhex("fe fe 05 6a 00 ff 00 fa")),
    ("blue", bytes.fromhex("fe fe 05 6a 00 00 ff fa")),
]


def list_serial_ports() -> None:
    print("Serial ports:")
    ports = list(list_ports.comports())
    if not ports:
        print("  No serial ports found")
        return

    for port in ports:
        print(f"  {port.device}: {port.description} [{port.hwid}]")


def raw_serial_test(port: str, baud: int, led: bool) -> None:
    print(f"\nRaw serial test on {port} @ {baud}")
    with serial.Serial() as ser:
        ser.port = port
        ser.baudrate = baud
        ser.timeout = 0.5
        ser.write_timeout = 0.5
        ser.dtr = False
        ser.rts = False
        ser.open()

        print(f"  opened: dtr={ser.dtr} rts={ser.rts}")
        time.sleep(2.0)
        ser.reset_input_buffer()

        for attempt in range(1, 4):
            ser.write(GET_ANGLES_FRAME)
            ser.flush()
            time.sleep(0.5)
            data = ser.read(128)
            print(f"  get_angles attempt {attempt}: {len(data)} bytes {data.hex(' ')}")

        if led:
            print("  LED color write test")
            for name, frame in SET_COLOR_FRAMES:
                ser.write(frame)
                ser.flush()
                time.sleep(0.6)
                data = ser.read(128)
                print(f"    {name}: response {len(data)} bytes {data.hex(' ')}")


def pymycobot_test(port: str, baud: int, led: bool) -> None:
    print(f"\npymycobot test on {port} @ {baud}")
    mc = MyCobot280(port, baud, timeout=0.3, debug=True)
    time.sleep(1.0)

    calls = [
        ("is_controller_connected", mc.is_controller_connected),
        ("is_power_on", mc.is_power_on),
        ("get_angles", mc.get_angles),
        ("get_coords", mc.get_coords),
    ]

    for name, fn in calls:
        try:
            print(f"  {name}: {fn()!r}")
        except Exception as exc:
            print(f"  {name}: ERROR {type(exc).__name__}: {exc}")
        time.sleep(0.2)

    if led:
        for name, color in [
            ("red", (255, 0, 0)),
            ("green", (0, 255, 0)),
            ("blue", (0, 0, 255)),
        ]:
            try:
                print(f"  set_color {name}: {mc.set_color(*color)!r}")
            except Exception as exc:
                print(f"  set_color {name}: ERROR {type(exc).__name__}: {exc}")
            time.sleep(0.8)

    try:
        mc._serial_port.close()
    except Exception:
        pass


def main() -> None:
    parser = argparse.ArgumentParser(description="Safe myCobot 280 M5 serial test")
    parser.add_argument("--port", default="COM6")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--led", action="store_true", help="also try safe RGB LED writes")
    args = parser.parse_args()

    list_serial_ports()
    raw_serial_test(args.port, args.baud, args.led)
    pymycobot_test(args.port, args.baud, args.led)


if __name__ == "__main__":
    main()
