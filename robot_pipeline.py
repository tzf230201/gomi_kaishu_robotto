"""Single-owner robot I/O pipeline for realtime monitoring and control."""
from __future__ import annotations

import math
import queue
import threading
import time
from dataclasses import dataclass, field
from typing import Any

from pymycobot import MyCobot280, MyCobot280Socket


COORD_LIMITS = {
    "x": (-281.45, 281.45),
    "y": (-281.45, 281.45),
    "z": (-70.0, 412.67),
    "rx": (-180.0, 180.0),
    "ry": (-180.0, 180.0),
    "rz": (-180.0, 180.0),
}
COORD_NAMES = ["x", "y", "z", "rx", "ry", "rz"]
JOINT_LIMITS = [
    (-168.0, 168.0),
    (-135.0, 135.0),
    (-150.0, 150.0),
    (-145.0, 145.0),
    (-155.0, 160.0),
    (-180.0, 180.0),
]

MAX_JOG_DEGREES = 5.0
DEFAULT_SPEED = 50
DEFAULT_MODEL = 1
DEFAULT_CONTROL_HZ = 50.0
DEFAULT_POLL_HZ = 20.0
DEFAULT_ACTIVE_POLL_HZ = 5.0
CONTROL_ACTIVE_GRACE = 0.25
FRESH_MODE_INTERPOLATION = 0
FRESH_MODE_LATEST = 1
CMD_VEL_TIMEOUT = 0.25
CMD_VEL_MAX_LINEAR = 150.0
CMD_VEL_MAX_ANGULAR = 120.0
CMD_VEL_LINEAR_ACCEL = 600.0
CMD_VEL_ANGULAR_ACCEL = 360.0
CMD_VEL_FIRMWARE_SPEED = 80
CMD_VEL_POSE_MAX_AGE = 30.0


@dataclass
class RobotConnection:
    mode: str = "usb"
    port: str = "COM6"
    baud: int = 115200
    ip: str = "192.168.8.163"
    netport: int = 9000


@dataclass
class PipelineAction:
    name: str
    payload: dict[str, Any] = field(default_factory=dict)
    event: threading.Event = field(default_factory=threading.Event)
    result: Any = None
    error: str | None = None


def _clamp_coords_precise(coords):
    out = []
    for name, value in zip(COORD_NAMES, coords):
        lo, hi = COORD_LIMITS[name]
        out.append(max(lo, min(hi, float(value))))
    radius = math.hypot(out[0], out[1])
    xy_limit = COORD_LIMITS["x"][1]
    if radius > xy_limit:
        scale = xy_limit / radius
        out[0] *= scale
        out[1] *= scale
    return out


def clamp_coords(coords):
    return [round(value, 2) for value in _clamp_coords_precise(coords)]


def _valid_vector(value, size=6):
    return isinstance(value, list) and len(value) == size


class RobotPipeline:
    """Owns all pymycobot calls so readers and controllers never collide."""

    def __init__(
        self,
        connection: RobotConnection,
        poll_hz: float = DEFAULT_POLL_HZ,
        control_hz: float = DEFAULT_CONTROL_HZ,
        active_poll_hz: float = DEFAULT_ACTIVE_POLL_HZ,
        coords_every: int = 0,
    ) -> None:
        self.connection = connection
        self.poll_hz = max(0.0, float(poll_hz))
        self.control_hz = max(1.0, float(control_hz))
        self.active_poll_hz = max(0.0, float(active_poll_hz))
        self.coords_every = max(0, int(coords_every))
        self._polling_enabled = self.poll_hz > 0
        self._hz_window_start = time.monotonic()
        self._hz_window_count = 0
        self._control_hz_window_start = time.monotonic()
        self._control_hz_window_count = 0
        self._actions: queue.Queue[PipelineAction] = queue.Queue(maxsize=100)
        self._emergency_lock = threading.Lock()
        self._emergency_stop: PipelineAction | None = None
        self._motion_lock = threading.Lock()
        self._command_lock = threading.RLock()
        self._latest_motion: tuple[str, dict[str, Any]] | None = None
        self._last_motion_received = 0.0
        self._last_motion_sent = 0.0
        self._cmd_vel_lock = threading.Lock()
        self._cmd_vel_target = [0.0] * 6
        self._cmd_vel_actual = [0.0] * 6
        self._cmd_vel_pose: list[float] | None = None
        self._cmd_vel_last_received = 0.0
        self._cmd_vel_last_step = 0.0
        self._cmd_vel_active = False
        self._cmd_vel_timed_out = False
        self._firmware_fresh_mode: int | None = None
        self._force_coords_on_next_poll = False
        self._running = threading.Event()
        self._thread: threading.Thread | None = None
        self._state_lock = threading.RLock()
        self._state_changed = threading.Condition(self._state_lock)
        self._state: dict[str, Any] = {
            "connected": False,
            "ready": False,
            "mode": connection.mode,
            "endpoint": self._endpoint_label(),
            "angles": None,
            "coords": None,
            "target_angles": None,
            "target_coords": None,
            "power": None,
            "last_update": None,
            "last_angles_update": None,
            "last_coords_update": None,
            "coords_feedback_seq": 0,
            "last_control_coords_seq": 0,
            "seq": 0,
            "command_seq": 0,
            "pending_motion": False,
            "last_command": None,
            "last_command_error": None,
            "last_error": None,
            "io_error_count": 0,
            "missed_angle_polls": 0,
            "polling_enabled": self._polling_enabled,
            "poll_hz": self.poll_hz,
            "effective_poll_hz": self.poll_hz if self._polling_enabled else 0.0,
            "active_poll_hz": self.active_poll_hz,
            "coords_every": self.coords_every,
            "measured_hz": 0.0,
            "control_hz": self.control_hz,
            "measured_control_hz": 0.0,
            "control_latency_ms": None,
            "control_active": False,
            "feedback_suppressed": False,
            "fresh_mode": None,
            "dropped_motion_commands": 0,
            "cmd_vel_active": False,
            "cmd_vel_target": [0.0] * 6,
            "cmd_vel_actual": [0.0] * 6,
            "cmd_vel_pose": None,
            "cmd_vel_age_ms": None,
            "cmd_vel_timeout_ms": round(CMD_VEL_TIMEOUT * 1000),
            "cmd_vel_timed_out": False,
        }

    def _endpoint_label(self):
        if self.connection.mode == "wifi":
            return f"{self.connection.ip}:{self.connection.netport}"
        return f"{self.connection.port}@{self.connection.baud}"

    def start(self) -> None:
        if self._thread and self._thread.is_alive():
            return
        self._running.set()
        self._thread = threading.Thread(target=self._run, name="robot-pipeline", daemon=True)
        self._thread.start()

    def stop(self) -> None:
        self._running.clear()
        self.clear_motion()
        self.enqueue_action("stop", wait=False)
        if self._thread:
            self._thread.join(timeout=2.0)

    def snapshot(self) -> dict[str, Any]:
        with self._state_lock:
            return dict(self._state)

    def wait_snapshot(self, after_seq: int, timeout: float = 2.0) -> dict[str, Any]:
        deadline = time.monotonic() + timeout
        with self._state_changed:
            while self._state["seq"] <= after_seq:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                self._state_changed.wait(remaining)
            return dict(self._state)

    def set_polling(self, enabled: bool) -> dict[str, Any]:
        self._polling_enabled = bool(enabled) and self.poll_hz > 0
        if self._polling_enabled:
            self._hz_window_start = time.monotonic()
            self._hz_window_count = 0
            self._update_state(
                polling_enabled=True,
                effective_poll_hz=self.poll_hz,
                measured_hz=0.0,
            )
        else:
            self._update_state(
                polling_enabled=False,
                effective_poll_hz=0.0,
                measured_hz=0.0,
                feedback_suppressed=False,
            )
        return {"accepted": True, "polling_enabled": self._polling_enabled}

    def set_cmd_vel(self, linear, angular, frame: str = "base") -> dict[str, Any]:
        with self._command_lock:
            return self._set_cmd_vel_locked(linear, angular, frame)

    def _set_cmd_vel_locked(self, linear, angular, frame: str) -> dict[str, Any]:
        frame = str(frame).lower()
        if frame != "base":
            raise ValueError("cmd_vel frame must be 'base'")
        linear_values = self._limit_vector_norm(
            self._coerce_velocity_vector(linear, "linear"),
            CMD_VEL_MAX_LINEAR,
        )
        angular_values = self._limit_vector_norm(
            self._coerce_velocity_vector(angular, "angular"),
            CMD_VEL_MAX_ANGULAR,
        )
        target = linear_values + angular_values
        now = time.monotonic()
        requested_motion = any(abs(value) > 1e-6 for value in target)

        with self._state_lock:
            measured_coords = self._state.get("coords")
            connected = self._state.get("connected") is True
            ready = self._state.get("ready") is True
            last_control_update = float(self._state.get("last_control_update") or 0.0)
            last_coords_update = float(self._state.get("last_coords_update") or 0.0)
            coords_feedback_seq = int(self._state.get("coords_feedback_seq") or 0)
            last_control_coords_seq = int(
                self._state.get("last_control_coords_seq") or 0
            )
            measured_coords_fresh = (
                connected
                and ready
                and _valid_vector(measured_coords)
                and last_coords_update >= last_control_update
                and time.time() - last_coords_update <= CMD_VEL_POSE_MAX_AGE
                and coords_feedback_seq > last_control_coords_seq
            )
        with self._cmd_vel_lock:
            was_active = self._cmd_vel_active or any(
                abs(value) > 1e-6 for value in self._cmd_vel_actual
            )
            if not requested_motion and not was_active:
                return {
                    "accepted": True,
                    "cmd_vel_active": False,
                    "velocity": [0.0] * 6,
                    "watchdog_ms": round(CMD_VEL_TIMEOUT * 1000),
                }
            starting_session = requested_motion and not was_active
            if starting_session and not measured_coords_fresh:
                return {
                    "accepted": False,
                    "error": "Wait for fresh Cartesian feedback before starting cmd_vel",
                }
            if starting_session:
                self._cmd_vel_pose = [float(value) for value in measured_coords]
            self._cmd_vel_target = target
            self._cmd_vel_last_received = now
            self._cmd_vel_timed_out = False
            self._cmd_vel_active = requested_motion or any(
                abs(value) > 1e-3 for value in self._cmd_vel_actual
            )
            active = self._cmd_vel_active
            pose = list(self._cmd_vel_pose) if self._cmd_vel_pose is not None else None

        with self._motion_lock:
            self._latest_motion = None
            self._last_motion_received = now

        if starting_session:
            self._control_hz_window_start = now
            self._control_hz_window_count = 0

        self._update_state(
            pending_motion=False,
            control_active=active,
            cmd_vel_active=active,
            cmd_vel_target=[round(value, 2) for value in target],
            cmd_vel_pose=pose,
            cmd_vel_age_ms=0.0,
            cmd_vel_timed_out=False,
        )
        return {
            "accepted": True,
            "cmd_vel_active": active,
            "velocity": [round(value, 2) for value in target],
            "frame": frame,
            "watchdog_ms": round(CMD_VEL_TIMEOUT * 1000),
        }

    def _cancel_cmd_vel(self, reset_pose: bool = True) -> None:
        with self._cmd_vel_lock:
            was_active = self._cmd_vel_active or any(
                abs(value) > 1e-6 for value in self._cmd_vel_actual
            )
            self._cmd_vel_target = [0.0] * 6
            self._cmd_vel_actual = [0.0] * 6
            self._cmd_vel_active = False
            self._cmd_vel_timed_out = False
            self._cmd_vel_last_received = 0.0
            self._cmd_vel_last_step = 0.0
            if reset_pose:
                self._cmd_vel_pose = None
            pose = list(self._cmd_vel_pose) if self._cmd_vel_pose is not None else None
        if was_active:
            self._update_state(
                cmd_vel_active=False,
                cmd_vel_target=[0.0] * 6,
                cmd_vel_actual=[0.0] * 6,
                cmd_vel_pose=pose,
                cmd_vel_age_ms=None,
                cmd_vel_timed_out=False,
            )

    def set_motion(self, kind: str, payload: dict[str, Any]) -> dict[str, Any]:
        with self._command_lock:
            return self._set_motion_locked(kind, payload)

    def _set_motion_locked(self, kind: str, payload: dict[str, Any]) -> dict[str, Any]:
        self._cancel_cmd_vel()
        now = time.monotonic()
        with self._motion_lock:
            command_seq = self._next_command_seq_locked()
            payload = dict(payload)
            payload["seq"] = command_seq
            payload["_queued_at"] = now
            replaced_pending = self._latest_motion is not None
            was_idle = now - self._last_motion_received >= CONTROL_ACTIVE_GRACE
            self._latest_motion = (kind, payload)
            self._last_motion_received = now

        if was_idle:
            self._control_hz_window_start = now
            self._control_hz_window_count = 0

        dropped = None
        if replaced_pending:
            with self._state_lock:
                dropped = self._state.get("dropped_motion_commands", 0) + 1
        self._update_state(
            pending_motion=True,
            control_active=True,
            **({"dropped_motion_commands": dropped} if dropped is not None else {}),
            last_command={
                "seq": command_seq,
                "name": kind,
                "payload": self._public_payload(payload),
            },
        )
        return {"accepted": True, "queued": "latest", "seq": command_seq}

    def clear_motion(self, reset_activity: bool = False) -> None:
        with self._motion_lock:
            self._latest_motion = None
            if reset_activity:
                self._last_motion_received = 0.0
        self._update_state(pending_motion=False)

    def enqueue_action(
        self,
        name: str,
        payload: dict[str, Any] | None = None,
        wait: bool = True,
        timeout: float = 3.0,
    ) -> dict[str, Any]:
        action = PipelineAction(name=name, payload=payload or {})
        if name == "stop":
            self._cancel_cmd_vel()
            self.clear_motion(reset_activity=True)
            with self._emergency_lock:
                previous_stop = self._emergency_stop
                self._emergency_stop = action
            if previous_stop is not None:
                previous_stop.result = "superseded by newer stop"
                previous_stop.event.set()
        else:
            try:
                self._actions.put(action, timeout=0.2)
            except queue.Full:
                return {"accepted": False, "error": "command queue full"}

        if not wait:
            return {"accepted": True, "queued": "action"}

        if not action.event.wait(timeout):
            return {"accepted": True, "queued": "action", "warning": "execution still pending"}
        if action.error:
            return {"accepted": False, "error": action.error}
        return {"accepted": True, "response": action.result}

    def send_coords(
        self,
        coords,
        speed=DEFAULT_SPEED,
        model=DEFAULT_MODEL,
        realtime: bool = False,
    ):
        coords = self._coerce_coords(coords)
        speed = self._coerce_speed(speed)
        model = int(model)
        if model not in (0, 1):
            raise ValueError("model must be 0 or 1")
        return self.set_motion(
            "coords",
            {
                "coords": coords,
                "speed": speed,
                "model": model,
                "realtime": bool(realtime),
            },
        )

    def send_angles(self, angles, speed=DEFAULT_SPEED, realtime: bool = False):
        angles = self._coerce_angles(angles)
        speed = self._coerce_speed(speed)
        return self.set_motion(
            "angles",
            {"angles": angles, "speed": speed, "realtime": bool(realtime)},
        )

    def jog_joint(self, joint: int, delta: float, speed: int):
        self._cancel_cmd_vel()
        joint = int(joint)
        delta = float(delta)
        speed = self._coerce_speed(speed, max_speed=50)
        if joint < 1 or joint > 6:
            raise ValueError("joint must be 1..6")
        if abs(delta) > MAX_JOG_DEGREES:
            raise ValueError(f"delta must be within +/-{MAX_JOG_DEGREES} degrees")
        return self.enqueue_action(
            "jog",
            {"joint": joint, "delta": delta, "speed": speed},
            wait=True,
        )

    def _next_command_seq_locked(self) -> int:
        with self._state_lock:
            self._state["command_seq"] += 1
            return self._state["command_seq"]

    def _connect(self):
        if self.connection.mode == "wifi":
            return MyCobot280Socket(self.connection.ip, self.connection.netport)
        return MyCobot280(self.connection.port, self.connection.baud, timeout=0.3)

    def _run(self) -> None:
        mc = None
        poll_count = 0
        control_interval = 1.0 / self.control_hz
        next_control = time.monotonic()
        next_poll = time.monotonic()
        last_effective_poll_hz: float | None = None
        last_control_active = False
        while self._running.is_set():
            if mc is None:
                try:
                    mc = self._connect()
                    time.sleep(2.0)
                    self._firmware_fresh_mode = None
                    self._force_coords_on_next_poll = True
                    self._ensure_fresh_mode(mc, FRESH_MODE_LATEST)
                    now = time.monotonic()
                    next_control = now
                    next_poll = now
                    last_effective_poll_hz = None
                    last_control_active = False
                    self._update_state(
                        connected=True,
                        ready=False,
                        last_error=None,
                        endpoint=self._endpoint_label(),
                        coords=None,
                        last_coords_update=None,
                    )
                except Exception as exc:
                    mc = None
                    self._record_error(exc)
                    time.sleep(1.0)
                    continue

            try:
                self._drain_actions(mc)

                now = time.monotonic()
                control_started = now
                if now >= next_control:
                    motion_sent = False
                    if self._cmd_vel_is_active():
                        motion_sent = self._execute_cmd_vel_step(mc, now, control_interval)
                    if not motion_sent:
                        motion_sent = self._execute_latest_motion(mc)
                    if motion_sent:
                        now = time.monotonic()
                        self._last_motion_sent = now
                        # Fixed-start scheduling: account for SDK I/O time without
                        # replaying missed ticks or adding it again to the period.
                        next_control = max(control_started + control_interval, now)

                control_active = self._is_control_active(now)
                if last_control_active and not control_active:
                    self._force_coords_on_next_poll = True
                last_control_active = control_active
                effective_poll_hz = self._effective_poll_hz(control_active)
                if effective_poll_hz != last_effective_poll_hz:
                    last_effective_poll_hz = effective_poll_hz
                    self._hz_window_start = now
                    self._hz_window_count = 0
                    next_poll = now + (1.0 / effective_poll_hz if effective_poll_hz > 0 else 0.0)
                    self._update_state(
                        control_active=control_active,
                        effective_poll_hz=effective_poll_hz,
                        feedback_suppressed=(
                            self._polling_enabled and control_active and effective_poll_hz <= 0
                        ),
                        measured_hz=0.0,
                        **({"measured_control_hz": 0.0} if not control_active else {}),
                    )

                if (
                    effective_poll_hz > 0
                    and now >= next_poll
                    and not self._has_pending_motion()
                ):
                    poll_started = now
                    poll_count += 1
                    force_coords = self._force_coords_on_next_poll
                    self._poll_robot(mc, poll_count, force_coords=force_coords)
                    if force_coords:
                        self._force_coords_on_next_poll = False
                    now = time.monotonic()
                    next_poll = max(poll_started + (1.0 / effective_poll_hz), now)

                time.sleep(0.001)
            except Exception as exc:
                self._record_error(exc)
                mc = None
                self._firmware_fresh_mode = None
                self._force_coords_on_next_poll = False
                self._cancel_cmd_vel()
                self.clear_motion()
                time.sleep(0.5)

    def _drain_actions(self, mc) -> None:
        with self._emergency_lock:
            emergency_stop = self._emergency_stop
            self._emergency_stop = None
        if emergency_stop is not None:
            self._execute_action(mc, emergency_stop)
            return

        # Run at most one non-emergency action per cycle so gripper/LED work
        # cannot monopolize the serial owner and starve motion updates.
        for _ in range(1):
            try:
                action = self._actions.get_nowait()
            except queue.Empty:
                return

            self._execute_action(mc, action)

    def _execute_action(self, mc, action: PipelineAction) -> None:
        try:
            if action.name == "stop":
                self._cancel_cmd_vel()
                self.clear_motion(reset_activity=True)
                action.result = mc.stop()
                # Drop any target that arrived while the blocking stop command
                # was in flight; a later, explicit input may start motion again.
                self._cancel_cmd_vel()
                self.clear_motion(reset_activity=True)
            elif action.name == "color":
                action.result = mc.set_color(
                    int(action.payload["r"]),
                    int(action.payload["g"]),
                    int(action.payload["b"]),
                )
            elif action.name == "gripper":
                action.result = mc.set_gripper_state(
                    int(action.payload["flag"]),
                    self._coerce_speed(action.payload.get("speed", 50)),
                )
            elif action.name == "jog":
                action.result = self._execute_jog(mc, action.payload)
            elif action.name == "refresh":
                action.result = self._poll_robot(mc, force_coords=True)
            else:
                raise ValueError(f"unknown action: {action.name}")

            self._update_state(last_command={"name": action.name, "payload": action.payload})
        except Exception as exc:
            action.error = f"{type(exc).__name__}: {exc}"
            self._record_error(exc)
        finally:
            action.event.set()

    def _execute_latest_motion(self, mc) -> bool:
        with self._motion_lock:
            motion = self._latest_motion
            self._latest_motion = None

        if motion is None:
            return False

        kind, payload = motion
        return self._execute_motion(mc, kind, payload)

    def _execute_cmd_vel_step(self, mc, now: float, default_dt: float) -> bool:
        stop_reason = None
        stop_error = None
        with self._cmd_vel_lock:
            if not self._cmd_vel_active:
                return False

            age = max(0.0, now - self._cmd_vel_last_received)
            timed_out = age > CMD_VEL_TIMEOUT
            if timed_out:
                self._cmd_vel_active = False
                self._cmd_vel_target = [0.0] * 6
                self._cmd_vel_actual = [0.0] * 6
                self._cmd_vel_pose = None
                self._cmd_vel_last_step = 0.0
                self._cmd_vel_timed_out = True
                self._force_coords_on_next_poll = True
                stop_reason = "cmd_vel_watchdog_stop"
            else:
                desired = list(self._cmd_vel_target)
                dt = (
                    default_dt
                    if self._cmd_vel_last_step <= 0
                    else now - self._cmd_vel_last_step
                )
                dt_cap = max(0.001, default_dt * 2.0)
                dt = max(0.001, min(dt_cap, dt))
                self._cmd_vel_last_step = now
                linear = self._slew_vector(
                    self._cmd_vel_actual[:3],
                    desired[:3],
                    CMD_VEL_LINEAR_ACCEL * dt,
                )
                angular = self._slew_vector(
                    self._cmd_vel_actual[3:],
                    desired[3:],
                    CMD_VEL_ANGULAR_ACCEL * dt,
                )
                actual = linear + angular
                actual = [0.0 if abs(value) < 1e-3 else value for value in actual]
                self._cmd_vel_actual = actual
                self._cmd_vel_timed_out = False

                if not any(abs(value) > 1e-6 for value in actual):
                    self._cmd_vel_active = False
                    self._cmd_vel_target = [0.0] * 6
                    self._cmd_vel_pose = None
                    self._cmd_vel_last_step = 0.0
                    self._force_coords_on_next_poll = True
                    stop_reason = "cmd_vel_zero_stop"
                elif self._cmd_vel_pose is None:
                    self._cmd_vel_active = False
                    self._cmd_vel_target = [0.0] * 6
                    self._cmd_vel_actual = [0.0] * 6
                    self._cmd_vel_last_step = 0.0
                    self._force_coords_on_next_poll = True
                    stop_reason = "cmd_vel_pose_stop"
                    stop_error = "cmd_vel stopped because Cartesian pose is unavailable"
                else:
                    self._cmd_vel_pose, actual = self._integrate_cmd_vel_pose(
                        self._cmd_vel_pose,
                        actual,
                        dt,
                    )
                    self._cmd_vel_actual = actual
                    pose = clamp_coords(self._cmd_vel_pose)

        if stop_reason is not None:
            response = mc.stop()
            with self._state_lock:
                coords_feedback_seq = int(self._state.get("coords_feedback_seq") or 0)
            self._update_state(
                control_active=False,
                cmd_vel_active=False,
                cmd_vel_target=[0.0] * 6,
                cmd_vel_actual=[0.0] * 6,
                cmd_vel_pose=None,
                cmd_vel_age_ms=round(age * 1000.0, 1),
                cmd_vel_timed_out=timed_out,
                last_control_update=time.time(),
                last_control_coords_seq=coords_feedback_seq,
                last_command={"name": stop_reason, "response": response},
                last_command_error=(
                    stop_error
                    or ("robot returned -1 for stop command" if response == -1 else None)
                ),
            )
            return True

        command_seq = self._next_command_seq_locked()
        payload = {
            "coords": pose,
            "speed": CMD_VEL_FIRMWARE_SPEED,
            "model": DEFAULT_MODEL,
            "realtime": True,
            "source": "cmd_vel",
            "seq": command_seq,
            "_queued_at": now,
        }
        self._update_state(
            cmd_vel_active=True,
            cmd_vel_actual=[round(value, 2) for value in actual],
            cmd_vel_pose=pose,
            cmd_vel_age_ms=round(age * 1000.0, 1),
            cmd_vel_timed_out=timed_out,
        )
        return self._execute_motion(mc, "coords", payload)

    @staticmethod
    def _integrate_cmd_vel_pose(
        pose: list[float],
        velocity: list[float],
        dt: float,
    ) -> tuple[list[float], list[float]]:
        velocity = list(velocity)
        candidate = [pose[index] + velocity[index] * dt for index in range(6)]

        xy_limit = COORD_LIMITS["x"][1]
        if math.hypot(candidate[0], candidate[1]) > xy_limit:
            radius = math.hypot(pose[0], pose[1])
            if radius > 1e-9:
                radial_speed = (pose[0] * velocity[0] + pose[1] * velocity[1]) / radius
                if radial_speed > 0:
                    velocity[0] -= radial_speed * pose[0] / radius
                    velocity[1] -= radial_speed * pose[1] / radius

        for index, name in enumerate(COORD_NAMES[2:], start=2):
            lo, hi = COORD_LIMITS[name]
            proposed = pose[index] + velocity[index] * dt
            if proposed < lo or proposed > hi:
                velocity[index] = 0.0

        candidate = [pose[index] + velocity[index] * dt for index in range(6)]
        return _clamp_coords_precise(candidate), velocity

    def _execute_motion(self, mc, kind: str, payload: dict[str, Any]) -> bool:
        realtime = bool(payload.get("realtime", False))
        self._ensure_fresh_mode(
            mc,
            FRESH_MODE_LATEST if realtime else FRESH_MODE_INTERPOLATION,
        )
        now = time.time()
        queued_at = float(payload.get("_queued_at", time.monotonic()))
        control_latency_ms = round(max(0.0, time.monotonic() - queued_at) * 1000.0, 1)
        state_updates = {
            "last_command": {
                "seq": payload.get("seq"),
                "name": kind,
                "payload": self._public_payload(payload),
                "response": None,
            },
            "control_latency_ms": control_latency_ms,
            "last_control_update": now,
        }
        with self._state_lock:
            state_updates["last_control_coords_seq"] = int(
                self._state.get("coords_feedback_seq") or 0
            )
        if kind == "coords":
            response = mc.send_coords(payload["coords"], payload["speed"], payload["model"])
            state_updates["target_coords"] = payload["coords"]
        elif kind == "angles":
            response = mc.send_angles(payload["angles"], payload["speed"])
            state_updates["target_angles"] = payload["angles"]
        else:
            raise ValueError(f"unknown motion command: {kind}")

        with self._motion_lock:
            state_updates["pending_motion"] = self._latest_motion is not None

        self._control_hz_window_count += 1
        elapsed = time.monotonic() - self._control_hz_window_start
        if elapsed >= 1.0:
            state_updates["measured_control_hz"] = round(
                self._control_hz_window_count / elapsed,
                1,
            )
            self._control_hz_window_start = time.monotonic()
            self._control_hz_window_count = 0

        state_updates["last_command"]["response"] = response
        state_updates["last_command_error"] = (
            "robot returned -1 for motion command" if response == -1 else None
        )
        self._update_state(**state_updates)
        return True

    def _execute_jog(self, mc, payload: dict[str, Any]):
        joint = int(payload["joint"])
        delta = float(payload["delta"])
        speed = self._coerce_speed(payload.get("speed", 20), max_speed=50)
        with self._state_lock:
            cached_angles = self._state.get("angles")

        if not _valid_vector(cached_angles):
            cached_angles = mc.get_angles()
        if not _valid_vector(cached_angles):
            raise RuntimeError(f"cannot read current angles: {cached_angles!r}")

        target = [float(value) for value in cached_angles]
        target[joint - 1] = round(target[joint - 1] + delta, 2)
        target = self._coerce_angles(target)
        self._ensure_fresh_mode(mc, FRESH_MODE_LATEST)
        response = mc.send_angles(target, speed)
        return {"from": cached_angles, "to": target, "response": response}

    def _poll_robot(self, mc, poll_count: int = 0, force_coords: bool = False):
        now = time.time()
        angles = mc.get_angles()
        updates = {
            "last_update": now,
            "last_error": None,
        }
        self._hz_window_count += 1
        elapsed = time.monotonic() - self._hz_window_start
        if elapsed >= 1.0:
            updates["measured_hz"] = round(self._hz_window_count / elapsed, 1)
            self._hz_window_start = time.monotonic()
            self._hz_window_count = 0
        if _valid_vector(angles):
            updates["angles"] = [round(float(v), 2) for v in angles]
            updates["last_angles_update"] = now
            updates["ready"] = True
            updates["connected"] = True
            updates["missed_angle_polls"] = 0
        else:
            with self._state_lock:
                missed = self._state.get("missed_angle_polls", 0) + 1
            updates["missed_angle_polls"] = missed
            if missed >= 3:
                updates["ready"] = False

        with self._state_lock:
            needs_initial_coords = self._state.get("coords") is None

        should_poll_coords = (
            force_coords
            or needs_initial_coords
            or (self.coords_every > 0 and poll_count % self.coords_every == 0)
        )
        if should_poll_coords:
            coords = mc.get_coords()
            if _valid_vector(coords):
                with self._state_lock:
                    coords_feedback_seq = int(
                        self._state.get("coords_feedback_seq") or 0
                    ) + 1
                updates["coords"] = clamp_coords(coords)
                updates["last_coords_update"] = now
                updates["coords_feedback_seq"] = coords_feedback_seq

        if self.coords_every > 0 and poll_count % max(1, self.coords_every * 2) == 0:
            try:
                updates["power"] = mc.is_power_on()
            except Exception:
                pass

        self._update_state(**updates)
        return self.snapshot()

    def _has_pending_motion(self) -> bool:
        with self._motion_lock:
            return self._latest_motion is not None

    def _cmd_vel_is_active(self) -> bool:
        with self._cmd_vel_lock:
            return self._cmd_vel_active

    def _is_control_active(self, now: float | None = None) -> bool:
        now = time.monotonic() if now is None else now
        if self._cmd_vel_is_active():
            return True
        with self._motion_lock:
            last_motion_received = self._last_motion_received
        return now - last_motion_received < CONTROL_ACTIVE_GRACE

    def _effective_poll_hz(self, control_active: bool) -> float:
        if not self._polling_enabled:
            return 0.0
        return self.active_poll_hz if control_active else self.poll_hz

    def _ensure_fresh_mode(self, mc, mode: int) -> None:
        mode = int(mode)
        if self._firmware_fresh_mode == mode:
            return
        response = mc.set_fresh_mode(mode)
        self._firmware_fresh_mode = mode
        if not isinstance(response, (type(None), bool, int, float, str, list, dict)):
            response = repr(response)
        self._update_state(fresh_mode=mode, fresh_mode_response=response)

    @staticmethod
    def _public_payload(payload: dict[str, Any]) -> dict[str, Any]:
        return {key: value for key, value in payload.items() if not key.startswith("_")}

    def _record_error(self, exc: Exception) -> None:
        with self._state_lock:
            count = self._state.get("io_error_count", 0) + 1
        self._update_state(
            connected=False,
            ready=False,
            last_error=f"{type(exc).__name__}: {exc}",
            io_error_count=count,
        )

    def _update_state(self, **updates) -> None:
        with self._state_changed:
            self._state.update(updates)
            self._state["seq"] += 1
            self._state_changed.notify_all()

    def _coerce_six_numbers(self, value, label: str):
        if not isinstance(value, (list, tuple)) or len(value) != 6:
            raise ValueError(f"{label} must contain 6 numbers")
        return [round(float(v), 2) for v in value]

    def _coerce_coords(self, value):
        return clamp_coords(self._coerce_six_numbers(value, "coords"))

    def _coerce_angles(self, value):
        angles = self._coerce_six_numbers(value, "angles")
        return [
            round(max(lo, min(hi, angle)), 2)
            for angle, (lo, hi) in zip(angles, JOINT_LIMITS)
        ]

    @staticmethod
    def _coerce_velocity_vector(value, label: str) -> list[float]:
        keys = ("x", "y", "z") if label == "linear" else ("rx", "ry", "rz")
        if isinstance(value, dict):
            values = [value.get(key, 0.0) for key in keys]
        elif isinstance(value, (list, tuple)) and len(value) == 3:
            values = list(value)
        else:
            raise ValueError(f"{label} velocity must be a 3-value list or object")
        result = [float(item) for item in values]
        if not all(math.isfinite(item) for item in result):
            raise ValueError(f"{label} velocity must contain finite numbers")
        return result

    @staticmethod
    def _limit_vector_norm(values: list[float], limit: float) -> list[float]:
        magnitude = math.sqrt(sum(value * value for value in values))
        if magnitude <= limit or magnitude <= 1e-12:
            return values
        scale = limit / magnitude
        return [value * scale for value in values]

    @staticmethod
    def _slew_vector(
        current: list[float],
        desired: list[float],
        max_delta: float,
    ) -> list[float]:
        delta = [goal - value for value, goal in zip(current, desired)]
        magnitude = math.sqrt(sum(value * value for value in delta))
        if magnitude <= max_delta or magnitude <= 1e-12:
            return list(desired)
        scale = max_delta / magnitude
        return [value + change * scale for value, change in zip(current, delta)]

    def _coerce_speed(self, value, max_speed=100):
        speed = int(value)
        if speed < 1 or speed > max_speed:
            raise ValueError(f"speed must be 1..{max_speed}")
        return speed
