import argparse
import json
import socket
import sys
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import urlparse

from robot_pipeline import (
    DEFAULT_ACTIVE_POLL_HZ,
    DEFAULT_CONTROL_HZ,
    DEFAULT_POLL_HZ,
    DEFAULT_SPEED,
    RobotConnection,
    RobotPipeline,
)


HOST = "0.0.0.0"
HTTP_PORT = 8765
INIT_POSE = [0, 0, 0, 0, 0, 0]
HOME_POSE = [0, 8, -127, 40, 0, 0]


DASHBOARD_HTML = """<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>myCobot Realtime Monitor</title>
  <style>
    :root { color-scheme: light; font-family: Segoe UI, Arial, sans-serif; }
    body { margin: 0; background: #f5f6f8; color: #161a1d; touch-action: manipulation; }
    header { height: 56px; display: flex; align-items: center; justify-content: space-between; padding: 0 20px; background: #20242a; color: white; }
    main { display: grid; grid-template-columns: 1fr 1.05fr; gap: 16px; padding: 16px; max-width: 1240px; margin: 0 auto; }
    section { background: white; border: 1px solid #d8dde3; border-radius: 8px; padding: 14px; }
    h1 { font-size: 18px; margin: 0; font-weight: 650; }
    h2 { font-size: 15px; margin: 0 0 12px; }
    .status { display: flex; gap: 10px; align-items: center; font-size: 14px; }
    .dot { width: 10px; height: 10px; border-radius: 50%; background: #9aa1aa; }
    .dot.ready { background: #188a42; }
    .dot.error { background: #c0392b; }
    .grid { display: grid; grid-template-columns: 72px 1fr 76px; gap: 8px; align-items: center; margin: 8px 0; }
    .label { font-variant-numeric: tabular-nums; color: #4b5563; }
    .value { text-align: right; font-variant-numeric: tabular-nums; }
    .bar { height: 10px; background: #e8ebef; border-radius: 999px; overflow: hidden; }
    .fill { height: 100%; width: 50%; background: #2c7be5; }
    .coords { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; }
    .metric { background: #f7f9fb; border: 1px solid #e0e5eb; border-radius: 6px; padding: 10px; }
    .metric span { display: block; color: #5b6470; font-size: 12px; }
    .metric strong { display: block; margin-top: 4px; font-size: 18px; font-variant-numeric: tabular-nums; }
    .controls { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; margin-bottom: 14px; }
    .pose-controls { grid-template-columns: repeat(6, 1fr); }
    .mode-tabs { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; margin: 8px 0 14px; }
    .mode-tabs button.active { background: #1f6feb; border-color: #1f6feb; color: white; }
    .mode-panel { display: none; }
    .mode-panel.active { display: block; }
    .axis-controls { display: grid; gap: 8px; margin-top: 12px; }
    .axis-row { display: grid; grid-template-columns: 56px 1fr 1fr; gap: 8px; align-items: center; }
    .axis-row .label { font-weight: 650; }
    .ik-target { display: grid; gap: 10px; margin: 0 0 14px; }
    .ik-grid { display: grid; grid-template-columns: repeat(3, 1fr); gap: 8px; }
    .ik-field { display: grid; gap: 4px; }
    .ik-field label { color: #4b5563; font-size: 12px; font-weight: 650; }
    .ik-field input { height: 34px; border: 1px solid #c5ccd4; border-radius: 6px; padding: 0 8px; font: inherit; font-variant-numeric: tabular-nums; }
    .ik-actions { display: grid; grid-template-columns: 1fr 1fr 1fr; gap: 8px; }
    .ik-actions select { height: 38px; border: 1px solid #c5ccd4; border-radius: 6px; padding: 0 8px; font: inherit; background: white; }
    .ik-status { min-height: 18px; color: #5b6470; font-size: 12px; font-variant-numeric: tabular-nums; }
    .cmd-vel-note { margin: 0 0 12px; padding: 10px; border-radius: 6px; background: #eef6ff; color: #24415f; font-size: 12px; line-height: 1.45; }
    .coordinate-picker { display: grid; grid-template-columns: 1fr 76px; gap: 12px; align-items: stretch; }
    .xy-pad { position: relative; aspect-ratio: 1; min-height: 220px; border: 1px solid #c5ccd4; border-radius: 8px; background:
      linear-gradient(#d8dee6 1px, transparent 1px),
      linear-gradient(90deg, #d8dee6 1px, transparent 1px),
      #f8fafc; background-size: 25% 25%; overflow: hidden; touch-action: none; user-select: none; }
    .xy-workspace { position: absolute; inset: 8%; border: 2px solid #2c7be5; border-radius: 50%; background: rgba(44, 123, 229, 0.06); }
    .xy-axis-x, .xy-axis-y { position: absolute; background: #9aa6b2; opacity: 0.9; }
    .xy-axis-x { left: 5%; right: 5%; top: 50%; height: 1px; }
    .xy-axis-y { top: 5%; bottom: 5%; left: 50%; width: 1px; }
    .xy-dot { position: absolute; width: 16px; height: 16px; margin: -8px 0 0 -8px; border-radius: 50%; background: #ba1a1a; box-shadow: 0 0 0 4px rgba(186, 26, 26, 0.14); pointer-events: none; }
    .xy-readout { position: absolute; left: 10px; bottom: 8px; font-size: 12px; color: #4b5563; font-variant-numeric: tabular-nums; background: rgba(255,255,255,0.82); padding: 3px 6px; border-radius: 4px; }
    .z-picker { display: grid; grid-template-rows: auto 1fr auto; justify-items: center; gap: 8px; color: #4b5563; font-size: 12px; }
    .z-picker input[type=range] { writing-mode: vertical-lr; direction: rtl; width: 34px; min-height: 220px; }
    button { height: 38px; border: 1px solid #c5ccd4; border-radius: 6px; background: #fff; color: #171b20; font-weight: 600; cursor: pointer; }
    button:hover { background: #f0f4f8; }
    button.danger { background: #ba1a1a; border-color: #ba1a1a; color: white; }
    button.primary { background: #1f6feb; border-color: #1f6feb; color: white; }
    .joysticks { display: grid; grid-template-columns: 1fr 1fr; gap: 12px; }
    .joy-wrap { display: grid; justify-items: center; gap: 8px; }
    .joy-title { display: flex; justify-content: space-between; width: 100%; color: #4b5563; font-size: 13px; }
    .joy { position: relative; width: min(230px, 38vw); aspect-ratio: 1; border-radius: 50%; background: #eef2f6; border: 1px solid #cfd6de; box-shadow: inset 0 0 0 2px #fff; touch-action: none; user-select: none; }
    .joy::before, .joy::after { content: ""; position: absolute; background: #c7d0da; }
    .joy::before { left: 50%; top: 8%; width: 1px; height: 84%; }
    .joy::after { left: 8%; top: 50%; width: 84%; height: 1px; }
    .knob { position: absolute; left: 50%; top: 50%; width: 58px; height: 58px; margin: -29px 0 0 -29px; border-radius: 50%; background: #1f6feb; box-shadow: 0 8px 18px rgba(31, 111, 235, 0.24); pointer-events: none; }
    .sliders { display: grid; grid-template-columns: repeat(3, 1fr); gap: 12px; margin: 12px 0 14px; }
    .slider label { display: flex; justify-content: space-between; color: #4b5563; font-size: 13px; }
    input[type=range] { width: 100%; }
    pre { min-height: 92px; margin: 0; padding: 10px; background: #111827; color: #d1d5db; border-radius: 6px; overflow: auto; font-size: 12px; }
    @media (max-width: 860px) { main { grid-template-columns: 1fr; padding: 10px; } header { padding: 0 12px; } .joysticks { grid-template-columns: 1fr; } .joy { width: min(260px, 72vw); } .controls, .pose-controls, .sliders { grid-template-columns: 1fr 1fr; } }
  </style>
</head>
<body>
  <header>
    <h1>myCobot Realtime Monitor</h1>
    <div class="status"><span id="dot" class="dot"></span><span id="status">connecting</span></div>
  </header>
  <main>
    <section>
      <h2>Joint Angles</h2>
      <div id="joints"></div>
      <h2 style="margin-top:16px">Cartesian Pose</h2>
      <div id="coords" class="coords"></div>
      <h2 style="margin-top:16px">State</h2>
      <pre id="raw">{}</pre>
    </section>
    <section>
      <h2>Robot Control</h2>
      <div class="controls pose-controls">
        <button class="danger" onclick="stopRobot()">STOP</button>
        <button class="primary" onclick="setPose('/home')">HOME</button>
        <button class="primary" onclick="setPose('/init')">INIT</button>
        <button onclick="post('/gripper', {flag:0,speed:50})">Open</button>
        <button onclick="post('/gripper', {flag:1,speed:50})">Close</button>
        <button id="pollingBtn" onclick="togglePolling()">Control Only</button>
      </div>
      <div class="mode-tabs">
        <button id="jointModeBtn" class="active" onclick="setMode('joint')">Joint</button>
        <button id="ikModeBtn" onclick="setMode('ik')">IK</button>
        <button id="velocityModeBtn" onclick="setMode('velocity')">CMD Vel</button>
      </div>
      <div class="sliders">
        <div class="slider">
          <label><span>Linear</span><span><b id="linearValue">30</b> mm/s</span></label>
          <input id="linearRate" type="range" min="5" max="150" value="30">
        </div>
        <div class="slider">
          <label><span>Rotate</span><span><b id="rotateValue">20</b> deg/s</span></label>
          <input id="rotateRate" type="range" min="5" max="120" value="20">
        </div>
        <div class="slider">
          <label><span>Joint</span><span><b id="jointValue">25</b> deg/s</span></label>
          <input id="jointRate" type="range" min="2" max="80" value="25">
        </div>
      </div>
      <div id="jointPanel" class="mode-panel active">
        <div id="jointAxisControls" class="axis-controls"></div>
      </div>
      <div id="ikPanel" class="mode-panel">
        <div class="ik-target">
          <div class="coordinate-picker">
            <div id="xyPad" class="xy-pad">
              <div class="xy-workspace"></div>
              <div class="xy-axis-x"></div>
              <div class="xy-axis-y"></div>
              <div id="xyDot" class="xy-dot"></div>
              <div id="xyReadout" class="xy-readout">X 0.0 / Y 0.0</div>
            </div>
            <div class="z-picker">
              <span>412.7</span>
              <input id="zSlider" type="range" min="-70" max="412.67" step="0.1" value="120">
              <span>-70.0</span>
            </div>
          </div>
          <div class="ik-grid">
            <div class="ik-field"><label for="ikX">X</label><input id="ikX" type="number" step="0.1"></div>
            <div class="ik-field"><label for="ikY">Y</label><input id="ikY" type="number" step="0.1"></div>
            <div class="ik-field"><label for="ikZ">Z</label><input id="ikZ" type="number" step="0.1"></div>
            <div class="ik-field"><label for="ikRX">RX</label><input id="ikRX" type="number" step="0.1"></div>
            <div class="ik-field"><label for="ikRY">RY</label><input id="ikRY" type="number" step="0.1"></div>
            <div class="ik-field"><label for="ikRZ">RZ</label><input id="ikRZ" type="number" step="0.1"></div>
          </div>
          <div class="ik-actions">
            <select id="ikPathMode">
              <option value="1">Linear</option>
              <option value="0">Angular</option>
            </select>
            <button class="primary" onclick="sendIkTarget()">GO IK</button>
            <button onclick="loadIkInputs()">LOAD</button>
          </div>
          <div id="ikStatus" class="ik-status"></div>
        </div>
        <div class="joysticks">
          <div class="joy-wrap">
            <div class="joy-title"><span>X/Y</span><span id="xyText">0.00, 0.00</span></div>
            <div id="xyJoy" class="joy"><div class="knob"></div></div>
          </div>
          <div class="joy-wrap">
            <div class="joy-title"><span>Z/Yaw</span><span id="zrText">0.00, 0.00</span></div>
            <div id="zrJoy" class="joy"><div class="knob"></div></div>
          </div>
        </div>
        <div id="coordAxisControls" class="axis-controls"></div>
      </div>
      <div id="velocityPanel" class="mode-panel">
        <div class="cmd-vel-note">
          Velocity base-frame (XYZ mm/s, rotasi deg/s) diintegrasikan di pipeline.
          Lepaskan joystick untuk berhenti halus; watchdog melakukan hard-stop jika heartbeat
          terputus selama 250 ms.
        </div>
        <div class="joysticks">
          <div class="joy-wrap">
            <div class="joy-title"><span>Vx/Vy</span><span id="velXYText">0.00, 0.00</span></div>
            <div id="velXYJoy" class="joy"><div class="knob"></div></div>
          </div>
          <div class="joy-wrap">
            <div class="joy-title"><span>Vz/Wz</span><span id="velZRText">0.00, 0.00</span></div>
            <div id="velZRJoy" class="joy"><div class="knob"></div></div>
          </div>
        </div>
        <div id="velocityAxisControls" class="axis-controls"></div>
        <div class="controls" style="margin-top:12px">
          <button class="danger" onclick="zeroCmdVel()">ZERO VELOCITY</button>
          <div id="cmdVelStatus" class="ik-status" style="grid-column:span 2;align-self:center">idle</div>
        </div>
      </div>
    </section>
  </main>
  <script>
    // Sample input at 50 Hz. The backend keeps only the newest target and sends
    // it on a fixed-rate serial schedule, so browser/network jitter cannot build
    // a stale command queue in the robot.
    const CONTROL_HZ = 50;
    const DISPLAY_HZ = 20;
    const VELOCITY_TAU = 0.10;
    const STOP_VELOCITY_TAU = 0.06;
    const VELOCITY_EPSILON = 0.02;
    const jointMin = [-168, -135, -150, -145, -155, -180];
    const jointMax = [168, 135, 150, 145, 160, 180];
    const coordMin = [-281.45, -281.45, -70, -180, -180, -180];
    const coordMax = [281.45, 281.45, 412.67, 180, 180, 180];
    const xyReach = 281.45;
    const coordNames = ['x', 'y', 'z', 'rx', 'ry', 'rz'];
    const ikInputIds = ['ikX', 'ikY', 'ikZ', 'ikRX', 'ikRY', 'ikRZ'];
    const jointsEl = document.getElementById('joints');
    const coordsEl = document.getElementById('coords');
    const xy = {x: 0, y: 0};
    const zr = {x: 0, y: 0};
    const velXY = {x: 0, y: 0};
    const velZR = {x: 0, y: 0};
    const jointNudge = [0, 0, 0, 0, 0, 0];
    const coordNudge = [0, 0, 0, 0, 0, 0];
    const velocityNudge = [0, 0, 0, 0, 0, 0];
    const jointVelocity = [0, 0, 0, 0, 0, 0];
    const coordVelocity = [0, 0, 0, 0, 0, 0];
    const homePose = [0, 8, -127, 40, 0, 0];
    const initPose = [0, 0, 0, 0, 0, 0];
    let activeMode = 'joint';
    let latestState = null;
    let targetCoords = null;
    let targetAngles = null;
    let commandInFlight = false;
    let cmdVelWasActive = false;
    let cmdVelReady = false;
    let pollingEnabled = true;
    let ikInputsInitialized = false;
    let lastTick = performance.now();

    function fmt(v) { return Number.isFinite(v) ? v.toFixed(2) : '-'; }
    function clamp(v, i) { return Math.max(coordMin[i], Math.min(coordMax[i], v)); }
    function clampJoint(v, i) { return Math.max(jointMin[i], Math.min(jointMax[i], v)); }
    function slew(current, desired, dt) {
      const tau = Math.abs(desired) > Math.abs(current) ? VELOCITY_TAU : STOP_VELOCITY_TAU;
      const alpha = 1 - Math.exp(-dt / tau);
      const value = current + (desired - current) * alpha;
      return Math.abs(value) < VELOCITY_EPSILON && desired === 0 ? 0 : value;
    }
    function resetVelocities() {
      jointVelocity.fill(0);
      coordVelocity.fill(0);
    }
    function clampXY(x, y) {
      x = clamp(x, 0);
      y = clamp(y, 1);
      const radius = Math.hypot(x, y);
      if (radius > xyReach) {
        const scale = xyReach / radius;
        x *= scale;
        y *= scale;
      }
      return [Number(x.toFixed(2)), Number(y.toFixed(2))];
    }
    function validateIkWorkspace(coords) {
      if (!Array.isArray(coords) || coords.length !== 6) return 'invalid target';
      const radius = Math.hypot(coords[0], coords[1]);
      if (radius > xyReach + 0.01) return `XY outside ${xyReach.toFixed(2)} mm`;
      for (let i = 0; i < 6; i++) {
        if (coords[i] < coordMin[i] || coords[i] > coordMax[i]) return `${coordNames[i].toUpperCase()} outside limit`;
      }
      return '';
    }
    function updateCoordinatePicker(coords) {
      if (!Array.isArray(coords) || coords.length !== 6) return;
      const pad = document.getElementById('xyPad');
      const dot = document.getElementById('xyDot');
      const readout = document.getElementById('xyReadout');
      const zSlider = document.getElementById('zSlider');
      const xNorm = coords[0] / xyReach;
      const yNorm = coords[1] / xyReach;
      dot.style.left = `${50 + xNorm * 42}%`;
      dot.style.top = `${50 - yNorm * 42}%`;
      readout.textContent = `X ${coords[0].toFixed(1)} / Y ${coords[1].toFixed(1)}`;
      zSlider.value = coords[2];
      const msg = validateIkWorkspace(coords);
      document.getElementById('ikStatus').textContent = msg || `Z ${coords[2].toFixed(1)}`;
    }
    function setIkInputs(coords) {
      if (!Array.isArray(coords) || coords.length !== 6) return;
      coords.forEach((value, i) => {
        const input = document.getElementById(ikInputIds[i]);
        if (input) input.value = fmt(Number(value));
      });
      updateCoordinatePicker(coords.map(Number));
    }
    function readIkInputs() {
      const values = ikInputIds.map((id, i) => {
        const value = Number(document.getElementById(id).value);
        if (!Number.isFinite(value)) throw new Error(`${coordNames[i].toUpperCase()} invalid`);
        return Number(clamp(value, i).toFixed(2));
      });
      const xy = clampXY(values[0], values[1]);
      values[0] = xy[0];
      values[1] = xy[1];
      setIkInputs(values);
      return values;
    }
    function post(path, body = {}) {
      return fetch(path, { method: 'POST', headers: {'Content-Type':'application/json'}, body: JSON.stringify(body) });
    }
    function jog(joint, delta) { post('/jog', {joint, delta, speed:20}); }
    function resetCmdVelInputs() {
      velXY.x = velXY.y = velZR.x = velZR.y = 0;
      velocityNudge.fill(0);
      cmdVelWasActive = false;
      resetKnobs();
    }
    function zeroCmdVel() {
      resetCmdVelInputs();
      post('/cmd_vel', {
        linear: {x: 0, y: 0, z: 0},
        angular: {rx: 0, ry: 0, rz: 0},
      });
    }
    function refreshCmdVelPose() {
      cmdVelReady = false;
      document.getElementById('cmdVelStatus').textContent = 'refreshing Cartesian pose...';
      return post('/refresh')
        .then(response => response.json())
        .then(data => {
          const state = data && data.response;
          cmdVelReady = Boolean(data.accepted && state && Array.isArray(state.coords));
          document.getElementById('cmdVelStatus').textContent = cmdVelReady
            ? 'ready | base frame'
            : (data.error || data.warning || 'Cartesian pose belum siap');
          return cmdVelReady;
        })
        .catch(error => {
          cmdVelReady = false;
          document.getElementById('cmdVelStatus').textContent = error.message;
          return false;
        });
    }
    function setMode(mode) {
      if (activeMode === 'velocity' && mode !== 'velocity') zeroCmdVel();
      activeMode = mode;
      commandInFlight = false;
      jointNudge.fill(0);
      coordNudge.fill(0);
      resetVelocities();
      xy.x = xy.y = zr.x = zr.y = 0;
      if (mode !== 'velocity') resetCmdVelInputs();
      resetKnobs();
      document.getElementById('jointModeBtn').classList.toggle('active', mode === 'joint');
      document.getElementById('ikModeBtn').classList.toggle('active', mode === 'ik');
      document.getElementById('velocityModeBtn').classList.toggle('active', mode === 'velocity');
      document.getElementById('jointPanel').classList.toggle('active', mode === 'joint');
      document.getElementById('ikPanel').classList.toggle('active', mode === 'ik');
      document.getElementById('velocityPanel').classList.toggle('active', mode === 'velocity');
      if (latestState && Array.isArray(latestState.angles)) targetAngles = [...latestState.angles];
      if (latestState && Array.isArray(latestState.coords)) targetCoords = [...latestState.coords];
      if (mode === 'ik' && !ikInputsInitialized) loadIkInputs();
      if (mode === 'velocity') {
        refreshCmdVelPose();
      } else {
        cmdVelReady = false;
      }
    }
    function setPose(path) {
      xy.x = xy.y = zr.x = zr.y = 0;
      jointNudge.fill(0);
      coordNudge.fill(0);
      resetCmdVelInputs();
      resetVelocities();
      commandInFlight = false;
      resetKnobs();
      targetAngles = path === '/home' ? [...homePose] : [...initPose];
      targetCoords = null;
      post(path, {speed: 50});
    }
    function loadIkInputs() {
      const coords = targetCoords || (latestState && latestState.coords);
      setIkInputs(coords);
      ikInputsInitialized = Array.isArray(coords);
      document.getElementById('ikStatus').textContent = coords ? 'loaded' : 'no coords';
    }
    function sendIkTarget() {
      let coords;
      try {
        coords = readIkInputs();
      } catch (error) {
        document.getElementById('ikStatus').textContent = error.message;
        return;
      }
      const workspaceError = validateIkWorkspace(coords);
      if (workspaceError) {
        document.getElementById('ikStatus').textContent = workspaceError;
        return;
      }
      targetCoords = [...coords];
      ikInputsInitialized = true;
      const model = Number(document.getElementById('ikPathMode').value);
      coordNudge.fill(0);
      xy.x = xy.y = zr.x = zr.y = 0;
      resetCmdVelInputs();
      resetVelocities();
      resetKnobs();
      commandInFlight = true;
      post('/coords', {coords, speed: 50, model, realtime: false})
        .then(r => r.json())
        .then(data => {
          document.getElementById('ikStatus').textContent = data.accepted ? `sent ${data.seq ?? ''}` : (data.error || 'rejected');
        })
        .catch(error => { document.getElementById('ikStatus').textContent = error.message; })
        .finally(() => { commandInFlight = false; });
    }
    function togglePolling() {
      post('/polling', {enabled: !pollingEnabled})
        .then(r => r.json())
        .then(data => { pollingEnabled = data.polling_enabled === true; updatePollingButton(); })
        .catch(() => {});
    }
    function updatePollingButton() {
      const button = document.getElementById('pollingBtn');
      button.textContent = pollingEnabled ? 'Control Only' : 'Monitor On';
      button.classList.toggle('primary', !pollingEnabled);
    }
    function stopRobot() {
      xy.x = xy.y = zr.x = zr.y = 0;
      jointNudge.fill(0);
      coordNudge.fill(0);
      resetCmdVelInputs();
      resetVelocities();
      resetKnobs();
      targetCoords = latestState && Array.isArray(latestState.coords) ? [...latestState.coords] : null;
      targetAngles = latestState && Array.isArray(latestState.angles) ? [...latestState.angles] : null;
      post('/stop');
    }
    function deadmanStop() {
      const inputActive = jointNudge.some(v => v !== 0) ||
        coordNudge.some(v => v !== 0) ||
        jointVelocity.some(v => Math.abs(v) >= VELOCITY_EPSILON) ||
        coordVelocity.some(v => Math.abs(v) >= VELOCITY_EPSILON) ||
        velocityNudge.some(v => v !== 0) || cmdVelWasActive ||
        Math.abs(xy.x) + Math.abs(xy.y) + Math.abs(zr.x) + Math.abs(zr.y) +
        Math.abs(velXY.x) + Math.abs(velXY.y) + Math.abs(velZR.x) + Math.abs(velZR.y) > 0.03;
      if (inputActive) stopRobot();
    }
    window.addEventListener('blur', deadmanStop);
    document.addEventListener('visibilitychange', () => {
      if (document.hidden) deadmanStop();
    });
    function bindRate(id, valueId) {
      const el = document.getElementById(id);
      const value = document.getElementById(valueId);
      el.addEventListener('input', () => value.textContent = el.value);
    }
    bindRate('linearRate', 'linearValue');
    bindRate('rotateRate', 'rotateValue');
    bindRate('jointRate', 'jointValue');

    function updateIkFromInputs() {
      const values = ikInputIds.map((id, i) => {
        const raw = Number(document.getElementById(id).value);
        return Number.isFinite(raw) ? clamp(raw, i) : 0;
      });
      const xy = clampXY(values[0], values[1]);
      values[0] = xy[0];
      values[1] = xy[1];
      targetCoords = values;
      updateCoordinatePicker(values);
    }

    for (const id of ikInputIds) {
      document.getElementById(id).addEventListener('input', updateIkFromInputs);
    }

    document.getElementById('zSlider').addEventListener('input', event => {
      const coords = targetCoords || (latestState && latestState.coords) || [0, 0, 120, 0, 0, 0];
      coords[2] = clamp(Number(event.target.value), 2);
      targetCoords = coords;
      setIkInputs(coords);
      ikInputsInitialized = true;
    });

    function bindXYPad() {
      const pad = document.getElementById('xyPad');
      let active = false;
      function update(event) {
        const rect = pad.getBoundingClientRect();
        const nx = ((event.clientX - rect.left) / rect.width - 0.5) / 0.42;
        const ny = (0.5 - (event.clientY - rect.top) / rect.height) / 0.42;
        const xy = clampXY(nx * xyReach, ny * xyReach);
        const coords = targetCoords || (latestState && latestState.coords) || [0, 0, 120, 0, 0, 0];
        coords[0] = xy[0];
        coords[1] = xy[1];
        targetCoords = coords;
        setIkInputs(coords);
        ikInputsInitialized = true;
      }
      pad.addEventListener('pointerdown', event => {
        active = true;
        pad.setPointerCapture(event.pointerId);
        update(event);
      });
      pad.addEventListener('pointermove', event => { if (active) update(event); });
      pad.addEventListener('pointerup', () => { active = false; });
      pad.addEventListener('pointercancel', () => { active = false; });
    }
    bindXYPad();

    function holdButton(button, on, off) {
      button.addEventListener('pointerdown', event => {
        button.setPointerCapture(event.pointerId);
        on();
      });
      button.addEventListener('pointerup', off);
      button.addEventListener('pointercancel', off);
      button.addEventListener('pointerleave', off);
      button.addEventListener('lostpointercapture', off);
    }

    function makeAxisRows(containerId, labels, values, unit) {
      const container = document.getElementById(containerId);
      container.innerHTML = labels.map((label, i) =>
        `<div class="axis-row"><div class="label">${label}</div><button data-i="${i}" data-sign="-1">-</button><button data-i="${i}" data-sign="1">+</button></div>`
      ).join('');
      for (const button of container.querySelectorAll('button')) {
        const i = Number(button.dataset.i);
        const sign = Number(button.dataset.sign);
        holdButton(button, () => { values[i] = sign; }, () => { values[i] = 0; });
      }
    }
    makeAxisRows('jointAxisControls', ['J1', 'J2', 'J3', 'J4', 'J5', 'J6'], jointNudge, 'deg');
    makeAxisRows('coordAxisControls', coordNames.map(n => n.toUpperCase()), coordNudge, '');
    makeAxisRows('velocityAxisControls', ['Vx', 'Vy', 'Vz', 'Wx', 'Wy', 'Wz'], velocityNudge, '');

    function bindJoystick(id, vector, textId) {
      const el = document.getElementById(id);
      const knob = el.querySelector('.knob');
      const text = document.getElementById(textId);
      let active = false;
      function update(event) {
        const rect = el.getBoundingClientRect();
        const radius = rect.width / 2;
        const cx = rect.left + radius;
        const cy = rect.top + radius;
        let dx = (event.clientX - cx) / radius;
        let dy = (event.clientY - cy) / radius;
        const mag = Math.hypot(dx, dy);
        if (mag > 1) { dx /= mag; dy /= mag; }
        vector.x = dx;
        vector.y = -dy;
        knob.style.transform = `translate(${dx * radius * 0.62}px, ${dy * radius * 0.62}px)`;
        text.textContent = `${vector.x.toFixed(2)}, ${vector.y.toFixed(2)}`;
      }
      function release() {
        active = false;
        vector.x = 0;
        vector.y = 0;
        knob.style.transform = 'translate(0, 0)';
        text.textContent = '0.00, 0.00';
      }
      el.addEventListener('pointerdown', event => {
        active = true;
        el.setPointerCapture(event.pointerId);
        update(event);
      });
      el.addEventListener('pointermove', event => { if (active) update(event); });
      el.addEventListener('pointerup', release);
      el.addEventListener('pointercancel', release);
      el.addEventListener('lostpointercapture', release);
    }
    bindJoystick('xyJoy', xy, 'xyText');
    bindJoystick('zrJoy', zr, 'zrText');
    bindJoystick('velXYJoy', velXY, 'velXYText');
    bindJoystick('velZRJoy', velZR, 'velZRText');

    function resetKnobs() {
      for (const knob of document.querySelectorAll('.knob')) knob.style.transform = 'translate(0, 0)';
      document.getElementById('xyText').textContent = '0.00, 0.00';
      document.getElementById('zrText').textContent = '0.00, 0.00';
      document.getElementById('velXYText').textContent = '0.00, 0.00';
      document.getElementById('velZRText').textContent = '0.00, 0.00';
    }

    function controlTick() {
      const now = performance.now();
      const dt = Math.min(0.08, (now - lastTick) / 1000);
      lastTick = now;
      if (commandInFlight || !latestState || latestState.ready !== true) return;

      if (activeMode === 'velocity') {
        if (!cmdVelReady) return;
        const linearRate = Number(document.getElementById('linearRate').value);
        const rotateRate = Number(document.getElementById('rotateRate').value);
        const linearInput = [
          velXY.y + velocityNudge[0],
          -velXY.x + velocityNudge[1],
          velZR.y + velocityNudge[2],
        ];
        const linearMagnitude = Math.hypot(...linearInput);
        if (linearMagnitude > 1) {
          for (let i = 0; i < 3; i++) linearInput[i] /= linearMagnitude;
        }
        const angularInput = [
          velocityNudge[3],
          velocityNudge[4],
          velZR.x + velocityNudge[5],
        ];
        const angularMagnitude = Math.hypot(...angularInput);
        if (angularMagnitude > 1) {
          for (let i = 0; i < 3; i++) angularInput[i] /= angularMagnitude;
        }
        const active = linearInput.some(v => Math.abs(v) > 0.02) ||
          angularInput.some(v => Math.abs(v) > 0.02);
        if (!active && !cmdVelWasActive) return;

        const body = {
          linear: {
            x: Number((linearInput[0] * linearRate).toFixed(2)),
            y: Number((linearInput[1] * linearRate).toFixed(2)),
            z: Number((linearInput[2] * linearRate).toFixed(2)),
          },
          angular: {
            rx: Number((angularInput[0] * rotateRate).toFixed(2)),
            ry: Number((angularInput[1] * rotateRate).toFixed(2)),
            rz: Number((angularInput[2] * rotateRate).toFixed(2)),
          },
          frame: 'base',
        };
        cmdVelWasActive = active;
        commandInFlight = true;
        post('/cmd_vel', body)
          .then(response => response.json())
          .then(data => {
            if (!data.accepted) {
              cmdVelReady = false;
              document.getElementById('cmdVelStatus').textContent = data.error || 'rejected';
              if ((data.error || '').includes('fresh Cartesian')) refreshCmdVelPose();
            }
          })
          .catch(error => { document.getElementById('cmdVelStatus').textContent = error.message; })
          .finally(() => { commandInFlight = false; });
        return;
      }

      if (activeMode === 'joint') {
        const rate = Number(document.getElementById('jointRate').value);
        for (let i = 0; i < 6; i++) {
          jointVelocity[i] = slew(jointVelocity[i], jointNudge[i] * rate, dt);
        }
        const moving = jointVelocity.some(v => Math.abs(v) >= VELOCITY_EPSILON);
        if (!moving) return;
        if (!targetAngles && Array.isArray(latestState.angles)) targetAngles = [...latestState.angles];
        if (!targetAngles) return;
        for (let i = 0; i < 6; i++) {
          targetAngles[i] = clampJoint(targetAngles[i] + jointVelocity[i] * dt, i);
        }
        commandInFlight = true;
        post('/angles', {
          angles: targetAngles.map(v => Number(v.toFixed(2))),
          speed: 50,
          realtime: true,
        })
          .catch(() => {})
          .finally(() => { commandInFlight = false; });
        return;
      }

      const linear = Number(document.getElementById('linearRate').value);
      const rotate = Number(document.getElementById('rotateRate').value);
      const linearInput = [
        xy.y + coordNudge[0],
        -xy.x + coordNudge[1],
        zr.y + coordNudge[2],
      ];
      const linearMagnitude = Math.hypot(...linearInput);
      if (linearMagnitude > 1) {
        for (let i = 0; i < 3; i++) linearInput[i] /= linearMagnitude;
      }
      const rotateInput = [
        coordNudge[3],
        coordNudge[4],
        zr.x + coordNudge[5],
      ].map(v => Math.max(-1, Math.min(1, v)));
      for (let i = 0; i < 3; i++) {
        coordVelocity[i] = slew(coordVelocity[i], linearInput[i] * linear, dt);
        coordVelocity[i + 3] = slew(coordVelocity[i + 3], rotateInput[i] * rotate, dt);
      }
      const moving = coordVelocity.some(v => Math.abs(v) >= VELOCITY_EPSILON);
      if (!moving) return;
      if (!targetCoords && Array.isArray(latestState.coords)) targetCoords = [...latestState.coords];
      if (!targetCoords) return;
      for (let i = 0; i < 6; i++) {
        targetCoords[i] = clamp(targetCoords[i] + coordVelocity[i] * dt, i);
      }
      commandInFlight = true;
      post('/coords', {
        coords: targetCoords.map(v => Number(v.toFixed(2))),
        speed: 50,
        model: 1,
        realtime: true,
      })
        .catch(() => {})
        .finally(() => { commandInFlight = false; });
    }
    setInterval(controlTick, 1000 / CONTROL_HZ);

    function render(state) {
      latestState = state;
      const jointActive = jointNudge.some(v => v !== 0) ||
        jointVelocity.some(v => Math.abs(v) >= VELOCITY_EPSILON);
      const ikActive = Math.abs(xy.x) + Math.abs(xy.y) + Math.abs(zr.x) + Math.abs(zr.y) +
        coordNudge.reduce((sum, v) => sum + Math.abs(v), 0) > 0.03 ||
        coordVelocity.some(v => Math.abs(v) >= VELOCITY_EPSILON);
      const measuredAnglesFresh = Number(state.last_angles_update || 0) >= Number(state.last_control_update || 0);
      const measuredCoordsFresh = Number(state.last_coords_update || 0) >= Number(state.last_control_update || 0);
      if (!state.control_active && !jointActive && measuredAnglesFresh && Array.isArray(state.angles)) {
        targetAngles = [...state.angles];
      }
      if (!state.control_active && !ikActive && measuredCoordsFresh && Array.isArray(state.coords)) {
        targetCoords = [...state.coords];
      }
      if (!ikInputsInitialized && Array.isArray(state.coords)) {
        setIkInputs(state.coords);
        ikInputsInitialized = true;
      }
      const ready = state.ready === true;
      pollingEnabled = state.polling_enabled !== false;
      updatePollingButton();
      const dot = document.getElementById('dot');
      dot.className = 'dot ' + (ready ? 'ready' : (state.last_error ? 'error' : ''));
      const feedbackHz = Number(state.measured_hz || 0).toFixed(1);
      const controlHz = Number(state.measured_control_hz || 0).toFixed(1);
      let modeText = pollingEnabled ? ` feedback ${feedbackHz} Hz` : ' control only';
      if (state.control_active) {
        const feedbackText = state.feedback_suppressed ? 'feedback paused' : `feedback ${feedbackHz} Hz`;
        modeText = ` control ${controlHz} Hz / ${feedbackText}`;
      }
      document.getElementById('status').textContent = ready ? `${state.endpoint}${modeText}` : (state.last_error || 'waiting');
      const cmdVelStatus = document.getElementById('cmdVelStatus');
      if (cmdVelStatus) {
        const actual = Array.isArray(state.cmd_vel_actual) ? state.cmd_vel_actual : [0, 0, 0, 0, 0, 0];
        const age = Number.isFinite(Number(state.cmd_vel_age_ms)) ? `${Number(state.cmd_vel_age_ms).toFixed(0)} ms` : '-';
        const flag = activeMode === 'velocity' && !cmdVelReady
          ? 'refreshing pose'
          : (state.cmd_vel_timed_out ? 'WATCHDOG' : (state.cmd_vel_active ? 'active' : 'idle'));
        cmdVelStatus.textContent = `${flag} | [${actual.map(v => Number(v).toFixed(1)).join(', ')}] | age ${age}`;
      }

      const angles = Array.isArray(state.angles) ? state.angles : [null, null, null, null, null, null];
      jointsEl.innerHTML = angles.map((angle, i) => {
        const value = Number(angle);
        const pct = Number.isFinite(value) ? Math.max(0, Math.min(100, (value - jointMin[i]) / (jointMax[i] - jointMin[i]) * 100)) : 0;
        return `<div class="grid"><div class="label">J${i + 1}</div><div class="bar"><div class="fill" style="width:${pct}%"></div></div><div class="value">${fmt(value)} deg</div></div>`;
      }).join('');

      const coords = Array.isArray(state.coords) ? state.coords : [null, null, null, null, null, null];
      coordsEl.innerHTML = coords.map((value, i) => `<div class="metric"><span>${coordNames[i]}</span><strong>${fmt(Number(value))}</strong></div>`).join('');
      document.getElementById('raw').textContent = JSON.stringify(state, null, 2);
    }

    let pendingRender = null;
    let renderScheduled = false;
    const es = new EventSource('/stream');
    es.onmessage = (event) => {
      const state = JSON.parse(event.data);
      latestState = state;
      pendingRender = state;
      if (renderScheduled) return;
      renderScheduled = true;
      setTimeout(() => {
        renderScheduled = false;
        if (pendingRender) render(pendingRender);
        pendingRender = null;
      }, 1000 / DISPLAY_HZ);
    };
    es.onerror = () => { document.getElementById('status').textContent = 'stream reconnecting'; };
  </script>
</body>
</html>
"""


pipeline: RobotPipeline | None = None


class QuietThreadingHTTPServer(ThreadingHTTPServer):
    def handle_error(self, request, client_address) -> None:
        exc = sys.exc_info()[1]
        if isinstance(exc, (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError)):
            return
        super().handle_error(request, client_address)


class Handler(BaseHTTPRequestHandler):
    def _send_json(self, status: int, payload) -> None:
        data = json.dumps(payload, indent=2).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _send_html(self, html: str) -> None:
        data = html.encode("utf-8")
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _read_json(self):
        length = int(self.headers.get("Content-Length", "0"))
        if length <= 0:
            return {}
        raw = self.rfile.read(length)
        return json.loads(raw.decode("utf-8"))

    def _pipeline(self) -> RobotPipeline:
        if pipeline is None:
            raise RuntimeError("pipeline not initialized")
        return pipeline

    def do_OPTIONS(self) -> None:
        self.send_response(204)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET,POST,OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.end_headers()

    def do_GET(self) -> None:
        path = urlparse(self.path).path
        try:
            if path in ("/", "/monitor"):
                self._send_html(DASHBOARD_HTML)
                return

            if path == "/status":
                self._send_json(200, self._pipeline().snapshot())
                return

            if path == "/joints":
                state = self._pipeline().snapshot()
                self._send_json(
                    200,
                    {
                        "angles": state.get("angles"),
                        "last_angles_update": state.get("last_angles_update"),
                        "ready": state.get("ready"),
                        "poll_hz": state.get("poll_hz"),
                        "measured_hz": state.get("measured_hz"),
                        "seq": state.get("seq"),
                    },
                )
                return

            if path == "/stream":
                self._send_stream()
                return

            if path == "/endpoints":
                self._send_json(200, endpoints())
                return

            self._send_json(404, {"error": "unknown endpoint", "endpoints": endpoints()})
        except Exception as exc:
            self._send_json(500, {"error": f"{type(exc).__name__}: {exc}"})

    def do_POST(self) -> None:
        path = urlparse(self.path).path
        try:
            payload = self._read_json()
            pipe = self._pipeline()

            if path == "/cmd_vel":
                response = pipe.set_cmd_vel(
                    payload.get("linear", [0, 0, 0]),
                    payload.get("angular", [0, 0, 0]),
                    payload.get("frame", "base"),
                )
                self._send_json(200 if response.get("accepted") else 409, response)
                return

            if path == "/coords":
                response = pipe.send_coords(
                    payload["coords"],
                    int(payload.get("speed", DEFAULT_SPEED)),
                    int(payload.get("model", 1)),
                    bool(payload.get("realtime", False)),
                )
                self._send_json(200, response)
                return

            if path == "/angles":
                response = pipe.send_angles(
                    payload["angles"],
                    int(payload.get("speed", DEFAULT_SPEED)),
                    bool(payload.get("realtime", False)),
                )
                self._send_json(200, response)
                return

            if path == "/init":
                response = pipe.send_angles(INIT_POSE, int(payload.get("speed", DEFAULT_SPEED)))
                self._send_json(200, response)
                return

            if path == "/home":
                response = pipe.send_angles(HOME_POSE, int(payload.get("speed", DEFAULT_SPEED)))
                self._send_json(200, response)
                return

            if path == "/jog":
                response = pipe.jog_joint(
                    int(payload["joint"]),
                    float(payload["delta"]),
                    int(payload.get("speed", 20)),
                )
                self._send_json(200, response)
                return

            if path == "/gripper":
                response = pipe.enqueue_action(
                    "gripper",
                    {"flag": int(payload["flag"]), "speed": int(payload.get("speed", 50))},
                    wait=True,
                )
                self._send_json(200, response)
                return

            if path == "/color":
                response = pipe.enqueue_action(
                    "color",
                    {"r": int(payload["r"]), "g": int(payload["g"]), "b": int(payload["b"])},
                    wait=True,
                )
                self._send_json(200, response)
                return

            if path == "/stop":
                response = pipe.enqueue_action("stop", wait=True, timeout=1.0)
                self._send_json(200, response)
                return

            if path == "/refresh":
                response = pipe.enqueue_action("refresh", wait=True, timeout=2.0)
                self._send_json(200, response)
                return

            if path == "/polling":
                response = pipe.set_polling(bool(payload.get("enabled", True)))
                self._send_json(200, response)
                return

            self._send_json(404, {"error": "unknown endpoint", "endpoints": endpoints()})
        except Exception as exc:
            self._send_json(400, {"error": f"{type(exc).__name__}: {exc}"})

    def _send_stream(self) -> None:
        pipe = self._pipeline()
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("Connection", "keep-alive")
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()

        last_seq = -1
        while True:
            state = pipe.wait_snapshot(last_seq, timeout=2.0)
            seq = state.get("seq", last_seq)
            try:
                if seq == last_seq:
                    self.wfile.write(b": heartbeat\n\n")
                else:
                    data = json.dumps(state).encode("utf-8")
                    self.wfile.write(b"data: " + data + b"\n\n")
                    last_seq = seq
                self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                return

    def log_message(self, fmt: str, *args) -> None:
        if self.path.startswith(("/cmd_vel", "/coords", "/angles", "/status", "/joints", "/stream")):
            return
        print(f"{self.address_string()} - {fmt % args}", flush=True)


def endpoints():
    return {
        "monitor": "GET / or /monitor",
        "status_cache": "GET /status",
        "joint_cache": "GET /joints",
        "realtime_stream": "GET /stream (Server-Sent Events)",
        "cartesian_velocity": "POST /cmd_vel {linear:{x,y,z}, angular:{rx,ry,rz}, frame:'base'}",
        "cartesian_control": "POST /coords {coords, speed, model, realtime?}",
        "joint_control": "POST /angles {angles, speed, realtime?}",
        "initial_position": "POST /init {speed}",
        "home_position": "POST /home {speed}",
        "joint_jog": "POST /jog {joint, delta, speed}",
        "gripper": "POST /gripper {flag, speed}",
        "led": "POST /color {r, g, b}",
        "stop": "POST /stop",
        "refresh_now": "POST /refresh",
        "polling": "POST /polling {enabled}",
    }


def _lan_ip() -> str:
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    try:
        sock.connect(("8.8.8.8", 80))
        return sock.getsockname()[0]
    except Exception:
        return "127.0.0.1"
    finally:
        sock.close()


def parse_args():
    parser = argparse.ArgumentParser(description="Realtime myCobot monitor/control pipeline")
    parser.add_argument("--mode", choices=["usb", "wifi"], default="usb")
    parser.add_argument("--port", default="COM6")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--ip", default="192.168.8.163")
    parser.add_argument("--netport", type=int, default=9000)
    parser.add_argument("--host", default=HOST)
    parser.add_argument("--http-port", type=int, default=HTTP_PORT)
    parser.add_argument("--poll-hz", type=float, default=DEFAULT_POLL_HZ)
    parser.add_argument("--control-hz", type=float, default=DEFAULT_CONTROL_HZ)
    parser.add_argument("--active-poll-hz", type=float, default=DEFAULT_ACTIVE_POLL_HZ)
    parser.add_argument("--coords-every", type=int, default=0)
    return parser.parse_args()


def main() -> None:
    global pipeline
    args = parse_args()
    try:
        server = QuietThreadingHTTPServer((args.host, args.http_port), Handler)
    except OSError as exc:
        print(f"HTTP port {args.http_port} tidak bisa dipakai: {exc}", flush=True)
        print("Kemungkinan cobot_bridge.py sudah jalan. Buka dashboard yang sudah aktif, atau pakai --http-port lain.", flush=True)
        return

    server.daemon_threads = True
    connection = RobotConnection(
        mode=args.mode,
        port=args.port,
        baud=args.baud,
        ip=args.ip,
        netport=args.netport,
    )
    pipeline = RobotPipeline(
        connection,
        poll_hz=args.poll_hz,
        control_hz=args.control_hz,
        active_poll_hz=args.active_poll_hz,
        coords_every=args.coords_every,
    )
    pipeline.start()

    ip = _lan_ip()
    print("Realtime robot pipeline aktif.", flush=True)
    print(f"Robot endpoint: {pipeline.snapshot()['endpoint']} ({args.mode})", flush=True)
    print(f"HTTP API       : http://{args.host}:{args.http_port}", flush=True)
    print(f"Monitor browser: http://{ip}:{args.http_port}/monitor", flush=True)
    print("Semua program harus lewat HTTP API ini agar I/O robot tidak bentrok.", flush=True)

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        pipeline.stop()
        server.server_close()


if __name__ == "__main__":
    main()
