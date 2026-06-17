import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, urlparse

from pymycobot import MyCobot280


PORT = "COM5"
BAUD = 115200
HOST = "0.0.0.0"   # dengarkan di SEMUA interface -> bisa diakses lewat WiFi
HTTP_PORT = 8765

MAX_JOG_DEGREES = 5.0
DEFAULT_SPEED = 20


class CobotBridge:
    def __init__(self, port: str, baud: int) -> None:
        self.lock = threading.Lock()
        self.mc = MyCobot280(port, baud, timeout=0.3)
        self.last_angles = None
        self.last_error = None

    def call(self, name: str, *args):
        with self.lock:
            fn = getattr(self.mc, name)
            return fn(*args)

    def status(self):
        result = {
            "connected": False,
            "angles": None,
            "coords": None,
            "power": None,
            "error": None,
        }

        try:
            angles = self.call("get_angles")
            result["angles"] = angles
            result["connected"] = isinstance(angles, list) and len(angles) == 6
            if result["connected"]:
                self.last_angles = angles
        except Exception as exc:
            result["error"] = f"{type(exc).__name__}: {exc}"

        try:
            result["coords"] = self.call("get_coords")
        except Exception as exc:
            result["coords"] = f"ERROR {type(exc).__name__}: {exc}"

        try:
            result["power"] = self.call("is_power_on")
        except Exception as exc:
            result["power"] = f"ERROR {type(exc).__name__}: {exc}"

        self.last_error = result["error"]
        return result

    def set_color(self, r: int, g: int, b: int):
        return self.call("set_color", r, g, b)

    def send_coords(self, coords, speed: int, model: int):
        if not isinstance(coords, (list, tuple)) or len(coords) != 6:
            raise ValueError("coords must be 6 numbers [x,y,z,rx,ry,rz]")
        if speed < 1 or speed > 100:
            raise ValueError("speed must be 1..100")
        return self.call("send_coords", [float(v) for v in coords], speed, model)

    def send_angles(self, angles, speed: int):
        if not isinstance(angles, (list, tuple)) or len(angles) != 6:
            raise ValueError("angles must be 6 numbers")
        if speed < 1 or speed > 100:
            raise ValueError("speed must be 1..100")
        return self.call("send_angles", [float(v) for v in angles], speed)

    def set_gripper_state(self, flag: int, speed: int):
        return self.call("set_gripper_state", flag, speed)

    def jog_joint(self, joint: int, delta: float, speed: int):
        if joint < 1 or joint > 6:
            raise ValueError("joint must be 1..6")
        if abs(delta) > MAX_JOG_DEGREES:
            raise ValueError(f"delta must be within +/-{MAX_JOG_DEGREES} degrees")
        if speed < 1 or speed > 50:
            raise ValueError("speed must be 1..50")

        angles = self.call("get_angles")
        if not isinstance(angles, list) or len(angles) != 6:
            raise RuntimeError(f"cannot read current angles: {angles!r}")

        target = [float(value) for value in angles]
        target[joint - 1] += delta
        response = self.call("send_angles", target, speed)
        self.last_angles = target
        return {"from": angles, "to": target, "response": response}

    def stop(self):
        return self.call("stop")


bridge = CobotBridge(PORT, BAUD)


class Handler(BaseHTTPRequestHandler):
    def _send_json(self, status: int, payload) -> None:
        data = json.dumps(payload, indent=2).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _read_json(self):
        length = int(self.headers.get("Content-Length", "0"))
        if length <= 0:
            return {}
        raw = self.rfile.read(length)
        return json.loads(raw.decode("utf-8"))

    def do_GET(self) -> None:
        path = urlparse(self.path).path
        if path == "/status":
            self._send_json(200, bridge.status())
            return

        self._send_json(
            404,
            {
                "error": "unknown endpoint",
                "endpoints": [
                    "GET /status",
                    "POST /color {r,g,b}",
                    "POST /jog {joint,delta,speed}",
                    "POST /stop",
                ],
            },
        )

    def do_POST(self) -> None:
        path = urlparse(self.path).path
        try:
            payload = self._read_json()

            if path == "/color":
                r = int(payload["r"])
                g = int(payload["g"])
                b = int(payload["b"])
                response = bridge.set_color(r, g, b)
                self._send_json(200, {"response": response})
                return

            if path == "/jog":
                joint = int(payload["joint"])
                delta = float(payload["delta"])
                speed = int(payload.get("speed", DEFAULT_SPEED))
                self._send_json(200, bridge.jog_joint(joint, delta, speed))
                return

            if path == "/coords":
                coords = payload["coords"]
                speed = int(payload.get("speed", 50))
                model = int(payload.get("model", 1))
                response = bridge.send_coords(coords, speed, model)
                self._send_json(200, {"response": response})
                return

            if path == "/angles":
                angles = payload["angles"]
                speed = int(payload.get("speed", 50))
                response = bridge.send_angles(angles, speed)
                self._send_json(200, {"response": response})
                return

            if path == "/gripper":
                flag = int(payload["flag"])      # 0=buka, 1=tutup
                speed = int(payload.get("speed", 50))
                response = bridge.set_gripper_state(flag, speed)
                self._send_json(200, {"response": response})
                return

            if path == "/stop":
                response = bridge.stop()
                self._send_json(200, {"response": response})
                return

            self._send_json(404, {"error": "unknown endpoint"})
        except Exception as exc:
            self._send_json(400, {"error": f"{type(exc).__name__}: {exc}"})

    def log_message(self, fmt: str, *args) -> None:
        print(f"{self.address_string()} - {fmt % args}", flush=True)


def _lan_ip() -> str:
    import socket
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        s.connect(("8.8.8.8", 80))   # tidak benar2 mengirim; cuma cari IP keluar
        return s.getsockname()[0]
    except Exception:
        return "127.0.0.1"
    finally:
        s.close()


def main() -> None:
    print(f"Opened {PORT} @ {BAUD}.", flush=True)
    print("Pastikan layar M5Stack base di mode Transponder.", flush=True)
    ip = _lan_ip()
    print(f"Bridge mendengarkan di http://{HOST}:{HTTP_PORT}", flush=True)
    print(f">> Dari perangkat lain di WiFi yang sama, pakai:  http://{ip}:{HTTP_PORT}", flush=True)
    server = ThreadingHTTPServer((HOST, HTTP_PORT), Handler)
    server.serve_forever()


if __name__ == "__main__":
    main()
