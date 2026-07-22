import argparse
import time

from pymycobot import MyCobot280


def main() -> None:
    parser = argparse.ArgumentParser(description="Poll myCobot 280 M5 connection")
    parser.add_argument("--port", default="COM6")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--seconds", type=int, default=60)
    args = parser.parse_args()

    mc = MyCobot280(args.port, args.baud, timeout=0.2)
    deadline = time.time() + args.seconds
    attempt = 0

    while time.time() < deadline:
        attempt += 1
        try:
            angles = mc.get_angles()
        except Exception as exc:
            angles = f"ERROR {type(exc).__name__}: {exc}"

        print(f"{attempt:03d}: {angles!r}", flush=True)

        if isinstance(angles, list) and len(angles) == 6:
            print("CONNECTED", flush=True)
            return

        time.sleep(1.0)

    print("No valid response received.", flush=True)


if __name__ == "__main__":
    main()
