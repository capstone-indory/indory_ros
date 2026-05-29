#!/usr/bin/env python3
import argparse
import json
import math
import os
import signal
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from typing import Any


SCRIPT_DIR = Path(__file__).resolve().parent
sys.path.insert(0, str(SCRIPT_DIR))

from pi_rosbridge_client import SimpleWebSocket  # noqa: E402


DEFAULT_CMD_TOPICS = ["/cmd_vel", "/xlerobot/cmd_vel"]
DEFAULT_ODOM_TOPICS = ["/odom", "/xlerobot/odom"]
DEFAULT_SCAN_TOPICS = ["/scan", "/xlerobot/scan"]

INDEX_HTML = """<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1">
  <title>Indoory Robot View</title>
  <style>
    :root {
      color-scheme: dark;
      --bg: #111417;
      --panel: #191f24;
      --panel-2: #20272d;
      --text: #ecf2f4;
      --muted: #96a4ab;
      --line: #344049;
      --good: #4bd18a;
      --warn: #f4c95d;
      --bad: #ff6b6b;
      --cyan: #5ed6e8;
      --pink: #ff8ab3;
    }
    * { box-sizing: border-box; }
    body {
      margin: 0;
      font-family: Inter, ui-sans-serif, system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
      background: var(--bg);
      color: var(--text);
    }
    main {
      width: min(1180px, calc(100vw - 28px));
      margin: 0 auto;
      padding: 18px 0 22px;
    }
    header {
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 16px;
      margin-bottom: 14px;
    }
    h1 {
      font-size: 22px;
      margin: 0;
      font-weight: 760;
    }
    .sub {
      margin-top: 4px;
      color: var(--muted);
      font-size: 13px;
    }
    .badge {
      display: inline-flex;
      align-items: center;
      min-height: 30px;
      padding: 5px 10px;
      border: 1px solid var(--line);
      border-radius: 6px;
      background: var(--panel);
      color: var(--muted);
      font-size: 13px;
      white-space: nowrap;
    }
    .badge.good { color: var(--good); }
    .badge.warn { color: var(--warn); }
    .badge.bad { color: var(--bad); }
    .grid {
      display: grid;
      grid-template-columns: 1.35fr 0.9fr;
      gap: 14px;
      align-items: stretch;
    }
    .panel {
      background: var(--panel);
      border: 1px solid var(--line);
      border-radius: 8px;
      min-width: 0;
    }
    .panel h2 {
      font-size: 14px;
      line-height: 20px;
      margin: 0;
      padding: 12px 13px;
      border-bottom: 1px solid var(--line);
      color: #d9e3e7;
      font-weight: 720;
    }
    .body { padding: 12px; }
    .metrics {
      display: grid;
      grid-template-columns: repeat(3, minmax(0, 1fr));
      gap: 10px;
    }
    .metric {
      background: var(--panel-2);
      border: 1px solid var(--line);
      border-radius: 7px;
      padding: 10px;
      min-width: 0;
    }
    .label {
      color: var(--muted);
      font-size: 12px;
      line-height: 16px;
      overflow-wrap: anywhere;
    }
    .value {
      margin-top: 6px;
      font-variant-numeric: tabular-nums;
      font-size: 22px;
      line-height: 28px;
      font-weight: 760;
      overflow-wrap: anywhere;
    }
    .unit {
      color: var(--muted);
      font-size: 12px;
      margin-left: 4px;
      font-weight: 560;
    }
    canvas {
      display: block;
      width: 100%;
      height: auto;
      background: #0c0f11;
      border: 1px solid var(--line);
      border-radius: 8px;
    }
    .stack {
      display: grid;
      gap: 14px;
    }
    .topic-list {
      display: grid;
      gap: 8px;
      font-size: 13px;
      color: var(--muted);
    }
    .topic {
      display: flex;
      align-items: center;
      justify-content: space-between;
      gap: 10px;
      padding: 8px 10px;
      background: var(--panel-2);
      border: 1px solid var(--line);
      border-radius: 7px;
      min-width: 0;
    }
    .topic code {
      color: #dbe6ea;
      overflow-wrap: anywhere;
      font-size: 12px;
    }
    .age {
      font-variant-numeric: tabular-nums;
      white-space: nowrap;
    }
    .mono {
      font-family: ui-monospace, SFMono-Regular, Menlo, Consolas, monospace;
      font-size: 12px;
    }
    .control-strip {
      display: grid;
      grid-template-columns: 1fr 1fr;
      gap: 10px;
      margin-bottom: 12px;
    }
    .slider-label {
      display: grid;
      grid-template-columns: auto minmax(80px, 1fr) 42px;
      align-items: center;
      gap: 8px;
      color: var(--muted);
      font-size: 12px;
      min-width: 0;
    }
    input[type="range"] {
      width: 100%;
      accent-color: var(--cyan);
    }
    .teleop-layout {
      display: grid;
      grid-template-columns: 152px 1fr;
      gap: 12px;
      align-items: center;
    }
    .joystick-pad {
      position: relative;
      width: 152px;
      height: 152px;
      border-radius: 8px;
      border: 1px solid var(--line);
      background:
        linear-gradient(90deg, transparent 49%, #344049 49%, #344049 51%, transparent 51%),
        linear-gradient(0deg, transparent 49%, #344049 49%, #344049 51%, transparent 51%),
        #0c0f11;
      touch-action: none;
      user-select: none;
    }
    .joystick-knob {
      position: absolute;
      left: 50%;
      top: 50%;
      width: 36px;
      height: 36px;
      transform: translate(-50%, -50%);
      border-radius: 50%;
      background: var(--cyan);
      box-shadow: 0 0 0 5px rgba(94, 214, 232, 0.18);
      pointer-events: none;
    }
    .teleop-buttons {
      display: grid;
      grid-template-columns: repeat(3, minmax(0, 1fr));
      gap: 8px;
    }
    button {
      min-height: 40px;
      border: 1px solid var(--line);
      border-radius: 7px;
      background: var(--panel-2);
      color: var(--text);
      font-weight: 760;
      font-size: 13px;
      cursor: pointer;
      user-select: none;
    }
    button:active,
    button.active {
      border-color: var(--cyan);
      background: #18323a;
      color: #fff;
    }
    .stop-button {
      color: #fff;
      background: #7a2630;
      border-color: #a84855;
    }
    .control-state {
      min-height: 18px;
      margin-top: 10px;
      color: var(--muted);
      overflow-wrap: anywhere;
    }
    @media (max-width: 860px) {
      main { width: min(100vw - 20px, 720px); }
      header { align-items: flex-start; flex-direction: column; }
      .grid { grid-template-columns: 1fr; }
      .metrics { grid-template-columns: repeat(2, minmax(0, 1fr)); }
    }
    @media (max-width: 520px) {
      .metrics { grid-template-columns: 1fr; }
      .control-strip { grid-template-columns: 1fr; }
      .teleop-layout { grid-template-columns: 1fr; }
      .joystick-pad { width: 100%; max-width: 220px; height: 180px; }
    }
  </style>
</head>
<body>
  <main>
    <header>
      <div>
        <h1>Indoory Robot View</h1>
        <div id="rosbridge" class="sub mono">rosbridge: waiting</div>
      </div>
      <div id="stateBadge" class="badge warn">Connecting</div>
    </header>

    <section class="grid">
      <div class="stack">
        <section class="panel">
          <h2>Odometry</h2>
          <div class="body">
            <canvas id="pathCanvas" width="760" height="440"></canvas>
          </div>
        </section>
        <section class="panel">
          <h2>Command</h2>
          <div class="body">
            <canvas id="cmdCanvas" width="760" height="210"></canvas>
          </div>
        </section>
      </div>

      <div class="stack">
        <section class="panel">
          <h2>Teleop</h2>
          <div class="body">
            <div class="control-strip">
              <label class="slider-label">Linear <input id="linearScale" type="range" min="0.03" max="0.30" step="0.01" value="0.12"><span id="linearScaleValue" class="mono">0.12</span></label>
              <label class="slider-label">Angular <input id="angularScale" type="range" min="0.10" max="1.57" step="0.01" value="0.60"><span id="angularScaleValue" class="mono">0.60</span></label>
            </div>
            <div class="teleop-layout">
              <div id="joystickPad" class="joystick-pad">
                <div id="joystickKnob" class="joystick-knob"></div>
              </div>
              <div class="teleop-buttons">
                <button class="drive-button" data-x="1" data-y="0" data-z="0">W</button>
                <button class="drive-button" data-x="0" data-y="-1" data-z="0">A</button>
                <button id="stopButton" class="stop-button">STOP</button>
                <button class="drive-button" data-x="0" data-y="1" data-z="0">D</button>
                <button class="drive-button" data-x="-1" data-y="0" data-z="0">S</button>
                <button class="drive-button" data-x="0" data-y="0" data-z="1">CCW</button>
                <button class="drive-button" data-x="0" data-y="0" data-z="-1">CW</button>
              </div>
            </div>
            <div id="controlState" class="mono control-state">idle</div>
          </div>
        </section>

        <section class="panel">
          <h2>Live Values</h2>
          <div class="body metrics">
            <div class="metric"><div class="label">linear x</div><div class="value"><span id="vx">0.000</span><span class="unit">m/s</span></div></div>
            <div class="metric"><div class="label">linear y</div><div class="value"><span id="vy">0.000</span><span class="unit">m/s</span></div></div>
            <div class="metric"><div class="label">angular z</div><div class="value"><span id="wz">0.000</span><span class="unit">rad/s</span></div></div>
            <div class="metric"><div class="label">pose x</div><div class="value"><span id="px">0.000</span><span class="unit">m</span></div></div>
            <div class="metric"><div class="label">pose y</div><div class="value"><span id="py">0.000</span><span class="unit">m</span></div></div>
            <div class="metric"><div class="label">yaw</div><div class="value"><span id="yaw">0.0</span><span class="unit">deg</span></div></div>
          </div>
        </section>

        <section class="panel">
          <h2>Topics</h2>
          <div class="body topic-list">
            <div class="topic"><code id="cmdTopic">cmd</code><span id="cmdAge" class="age">-</span></div>
            <div class="topic"><code id="odomTopic">odom</code><span id="odomAge" class="age">-</span></div>
            <div class="topic"><code id="scanTopic">scan</code><span id="scanAge" class="age">-</span></div>
          </div>
        </section>

        <section class="panel">
          <h2>Laser Scan</h2>
          <div class="body">
            <canvas id="scanCanvas" width="460" height="360"></canvas>
          </div>
        </section>
      </div>
    </section>
  </main>

  <script>
    const pathCanvas = document.getElementById('pathCanvas');
    const cmdCanvas = document.getElementById('cmdCanvas');
    const scanCanvas = document.getElementById('scanCanvas');
    const pathCtx = pathCanvas.getContext('2d');
    const cmdCtx = cmdCanvas.getContext('2d');
    const scanCtx = scanCanvas.getContext('2d');
    const linearScale = q('linearScale');
    const angularScale = q('angularScale');
    const joystickPad = q('joystickPad');
    const joystickKnob = q('joystickKnob');
    const path = [];
    let last = {};
    let driveTimer = null;
    let activeButton = null;
    let joystickPointerId = null;

    function q(id) { return document.getElementById(id); }
    function fmt(v, n = 3) {
      if (typeof v !== 'number' || !Number.isFinite(v)) return '-';
      return v.toFixed(n);
    }
    function ageText(age) {
      if (typeof age !== 'number' || !Number.isFinite(age)) return '-';
      if (age < 1) return Math.round(age * 1000) + ' ms';
      return age.toFixed(1) + ' s';
    }
    function setBadge(ok, text) {
      const badge = q('stateBadge');
      badge.className = 'badge ' + (ok ? 'good' : 'bad');
      badge.textContent = text;
    }
    function yawFromQuat(qv) {
      if (!qv) return 0;
      const x = qv.x || 0, y = qv.y || 0, z = qv.z || 0, w = qv.w || 1;
      return Math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z));
    }
    function drawGrid(ctx, w, h) {
      ctx.clearRect(0, 0, w, h);
      ctx.fillStyle = '#0c0f11';
      ctx.fillRect(0, 0, w, h);
      ctx.strokeStyle = '#1f2930';
      ctx.lineWidth = 1;
      for (let x = 0; x <= w; x += 40) {
        ctx.beginPath(); ctx.moveTo(x, 0); ctx.lineTo(x, h); ctx.stroke();
      }
      for (let y = 0; y <= h; y += 40) {
        ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(w, y); ctx.stroke();
      }
    }
    function drawPath(odom) {
      const w = pathCanvas.width, h = pathCanvas.height;
      drawGrid(pathCtx, w, h);
      if (!odom) return;
      const pose = odom.pose && odom.pose.pose;
      if (!pose) return;
      const p = pose.position || {};
      const yaw = yawFromQuat(pose.orientation);
      if (typeof p.x === 'number' && typeof p.y === 'number') {
        const prev = path[path.length - 1];
        if (!prev || Math.hypot(prev.x - p.x, prev.y - p.y) > 0.002) {
          path.push({x: p.x, y: p.y, yaw});
          if (path.length > 900) path.shift();
        }
      }
      const xs = path.map(v => v.x);
      const ys = path.map(v => v.y);
      const minX = Math.min(-0.5, ...xs), maxX = Math.max(0.5, ...xs);
      const minY = Math.min(-0.5, ...ys), maxY = Math.max(0.5, ...ys);
      const span = Math.max(maxX - minX, maxY - minY, 1.0);
      const scale = Math.min(w, h) * 0.78 / span;
      const cx = w / 2 - ((minX + maxX) / 2) * scale;
      const cy = h / 2 + ((minY + maxY) / 2) * scale;
      function map(v) { return {x: cx + v.x * scale, y: cy - v.y * scale}; }
      pathCtx.strokeStyle = '#5ed6e8';
      pathCtx.lineWidth = 3;
      pathCtx.beginPath();
      path.forEach((v, i) => {
        const m = map(v);
        if (i === 0) pathCtx.moveTo(m.x, m.y);
        else pathCtx.lineTo(m.x, m.y);
      });
      pathCtx.stroke();
      const now = path[path.length - 1];
      if (now) {
        const m = map(now);
        pathCtx.fillStyle = '#ff8ab3';
        pathCtx.beginPath(); pathCtx.arc(m.x, m.y, 7, 0, Math.PI * 2); pathCtx.fill();
        pathCtx.strokeStyle = '#ff8ab3';
        pathCtx.lineWidth = 4;
        pathCtx.beginPath();
        pathCtx.moveTo(m.x, m.y);
        pathCtx.lineTo(m.x + Math.cos(now.yaw) * 28, m.y - Math.sin(now.yaw) * 28);
        pathCtx.stroke();
      }
    }
    function drawCommand(cmd) {
      const w = cmdCanvas.width, h = cmdCanvas.height;
      drawGrid(cmdCtx, w, h);
      const msg = cmd && cmd.msg ? cmd.msg : {};
      const lin = msg.linear || {};
      const ang = msg.angular || {};
      const x = Number(lin.x || 0);
      const y = Number(lin.y || 0);
      const z = Number(ang.z || 0);
      const cx = w * 0.25, cy = h * 0.5;
      const scale = 260;
      cmdCtx.strokeStyle = '#5ed6e8';
      cmdCtx.fillStyle = '#5ed6e8';
      cmdCtx.lineWidth = 5;
      cmdCtx.beginPath();
      cmdCtx.moveTo(cx, cy);
      cmdCtx.lineTo(cx + y * scale, cy - x * scale);
      cmdCtx.stroke();
      cmdCtx.beginPath();
      cmdCtx.arc(cx + y * scale, cy - x * scale, 7, 0, Math.PI * 2);
      cmdCtx.fill();
      cmdCtx.fillStyle = '#dbe6ea';
      cmdCtx.font = '18px ui-monospace, monospace';
      cmdCtx.fillText('x ' + fmt(x) + ' m/s', w * 0.50, 76);
      cmdCtx.fillText('y ' + fmt(y) + ' m/s', w * 0.50, 108);
      cmdCtx.fillText('z ' + fmt(z) + ' rad/s', w * 0.50, 140);
    }
    function drawScan(scan) {
      const w = scanCanvas.width, h = scanCanvas.height;
      drawGrid(scanCtx, w, h);
      const msg = scan && scan.msg ? scan.msg : null;
      const cx = w / 2, cy = h / 2;
      scanCtx.strokeStyle = '#344049';
      scanCtx.beginPath(); scanCtx.arc(cx, cy, Math.min(w, h) * 0.38, 0, Math.PI * 2); scanCtx.stroke();
      if (!msg || !Array.isArray(msg.ranges)) {
        scanCtx.fillStyle = '#96a4ab';
        scanCtx.font = '15px ui-sans-serif, system-ui';
        scanCtx.fillText('No scan yet', cx - 38, cy + 5);
        return;
      }
      const maxRange = msg.range_max || 12;
      const minRange = msg.range_min || 0.15;
      const scale = Math.min(w, h) * 0.40 / maxRange;
      scanCtx.fillStyle = '#4bd18a';
      msg.ranges.forEach((r, i) => {
        if (typeof r !== 'number' || r < minRange || r > maxRange) return;
        const a = (msg.angle_min || 0) + i * (msg.angle_increment || 0);
        const x = cx + Math.cos(a) * r * scale;
        const y = cy - Math.sin(a) * r * scale;
        scanCtx.fillRect(x, y, 2, 2);
      });
    }
    function update(data) {
      last = data;
      q('rosbridge').textContent = 'rosbridge: ' + data.rosbridge_url;
      setBadge(data.connected, data.connected ? 'Connected' : 'Disconnected');
      const cmd = data.latest_cmd || {};
      const odom = data.latest_odom || {};
      const msg = cmd.msg || {};
      const lin = msg.linear || {};
      const ang = msg.angular || {};
      const pose = odom.msg && odom.msg.pose && odom.msg.pose.pose;
      const twist = odom.msg && odom.msg.twist && odom.msg.twist.twist;
      const vel = twist || {linear: lin, angular: ang};
      q('vx').textContent = fmt((vel.linear || {}).x || 0);
      q('vy').textContent = fmt((vel.linear || {}).y || 0);
      q('wz').textContent = fmt((vel.angular || {}).z || 0);
      q('px').textContent = fmt(pose && pose.position ? pose.position.x || 0 : 0);
      q('py').textContent = fmt(pose && pose.position ? pose.position.y || 0 : 0);
      q('yaw').textContent = fmt(yawFromQuat(pose && pose.orientation) * 180 / Math.PI, 1);
      q('cmdTopic').textContent = cmd.topic || data.cmd_topics[0];
      q('odomTopic').textContent = odom.topic || data.odom_topics[0];
      q('scanTopic').textContent = (data.latest_scan && data.latest_scan.topic) || data.scan_topics[0];
      q('cmdAge').textContent = ageText(cmd.age_s);
      q('odomAge').textContent = ageText(odom.age_s);
      q('scanAge').textContent = ageText(data.latest_scan && data.latest_scan.age_s);
      drawPath(odom.msg);
      drawCommand(cmd);
      drawScan(data.latest_scan);
    }
    function updateScaleLabels() {
      q('linearScaleValue').textContent = Number(linearScale.value).toFixed(2);
      q('angularScaleValue').textContent = Number(angularScale.value).toFixed(2);
    }
    function setControlState(text, ok = true) {
      const state = q('controlState');
      state.textContent = text;
      state.style.color = ok ? '#96a4ab' : '#ff6b6b';
    }
    async function sendCmd(x, y, z) {
      try {
        const res = await fetch('/api/cmd_vel', {
          method: 'POST',
          headers: {'Content-Type': 'application/json'},
          body: JSON.stringify({x, y, z}),
          cache: 'no-store'
        });
        const body = await res.json();
        if (!body.ok) {
          setControlState(body.error || 'command failed', false);
          return false;
        }
        setControlState('cmd x=' + fmt(body.command.x) + ' y=' + fmt(body.command.y) + ' z=' + fmt(body.command.z));
        return true;
      } catch (err) {
        setControlState(String(err), false);
        return false;
      }
    }
    function scaledCommand(base) {
      return {
        x: Number(base.x || 0) * Number(linearScale.value),
        y: Number(base.y || 0) * Number(linearScale.value),
        z: Number(base.z || 0) * Number(angularScale.value)
      };
    }
    function startDriving(base, button) {
      stopDriving(false);
      activeButton = button || null;
      if (activeButton) activeButton.classList.add('active');
      const tick = () => {
        const cmd = scaledCommand(base);
        sendCmd(cmd.x, cmd.y, cmd.z);
      };
      tick();
      driveTimer = setInterval(tick, 100);
    }
    function stopDriving(sendStop = true) {
      if (driveTimer) clearInterval(driveTimer);
      driveTimer = null;
      if (activeButton) activeButton.classList.remove('active');
      activeButton = null;
      resetJoystick();
      if (sendStop) sendCmd(0, 0, 0);
    }
    function resetJoystick() {
      joystickKnob.style.left = '50%';
      joystickKnob.style.top = '50%';
    }
    function joystickCommand(event) {
      const rect = joystickPad.getBoundingClientRect();
      const cx = rect.left + rect.width / 2;
      const cy = rect.top + rect.height / 2;
      const radius = Math.max(24, Math.min(rect.width, rect.height) * 0.42);
      let dx = (event.clientX - cx) / radius;
      let dy = (event.clientY - cy) / radius;
      const mag = Math.hypot(dx, dy);
      if (mag > 1) {
        dx /= mag;
        dy /= mag;
      }
      joystickKnob.style.left = (50 + dx * 42) + '%';
      joystickKnob.style.top = (50 + dy * 42) + '%';
      return {x: -dy, y: dx, z: 0};
    }
    function startJoystick(event) {
      stopDriving(false);
      joystickPointerId = event.pointerId;
      joystickPad.setPointerCapture(joystickPointerId);
      const tickBase = {current: joystickCommand(event)};
      const tick = () => {
        const cmd = scaledCommand(tickBase.current);
        sendCmd(cmd.x, cmd.y, cmd.z);
      };
      driveTimer = setInterval(tick, 100);
      tick();
      joystickPad.onpointermove = (moveEvent) => {
        if (moveEvent.pointerId === joystickPointerId) {
          tickBase.current = joystickCommand(moveEvent);
        }
      };
    }
    function endJoystick() {
      joystickPointerId = null;
      joystickPad.onpointermove = null;
      stopDriving(true);
    }
    document.querySelectorAll('.drive-button').forEach((button) => {
      const base = {
        x: Number(button.dataset.x),
        y: Number(button.dataset.y),
        z: Number(button.dataset.z)
      };
      button.addEventListener('pointerdown', (event) => {
        event.preventDefault();
        button.setPointerCapture(event.pointerId);
        startDriving(base, button);
      });
      button.addEventListener('pointerup', () => stopDriving(true));
      button.addEventListener('pointercancel', () => stopDriving(true));
      button.addEventListener('lostpointercapture', () => stopDriving(true));
    });
    q('stopButton').addEventListener('click', () => stopDriving(true));
    joystickPad.addEventListener('pointerdown', (event) => {
      event.preventDefault();
      startJoystick(event);
    });
    joystickPad.addEventListener('pointerup', endJoystick);
    joystickPad.addEventListener('pointercancel', endJoystick);
    joystickPad.addEventListener('lostpointercapture', endJoystick);
    window.addEventListener('blur', () => stopDriving(true));
    document.addEventListener('visibilitychange', () => {
      if (document.hidden) stopDriving(true);
    });
    window.addEventListener('pagehide', () => {
      navigator.sendBeacon('/api/stop', new Blob(['{}'], {type: 'application/json'}));
    });
    linearScale.addEventListener('input', updateScaleLabels);
    angularScale.addEventListener('input', updateScaleLabels);
    updateScaleLabels();
    async function poll() {
      try {
        const res = await fetch('/api/status', {cache: 'no-store'});
        update(await res.json());
      } catch (err) {
        setBadge(false, 'Webview lost');
      } finally {
        setTimeout(poll, 180);
      }
    }
    poll();
  </script>
</body>
</html>
"""


def _csv(value: str | None, fallback: list[str]) -> list[str]:
    if not value:
        return fallback
    items = [item.strip() for item in value.split(",") if item.strip()]
    return items or fallback


def _now() -> float:
    return time.time()


def _with_age(entry: dict[str, Any] | None) -> dict[str, Any] | None:
    if not entry:
        return None
    copied = dict(entry)
    copied["age_s"] = max(0.0, _now() - float(copied.get("received_unix", _now())))
    return copied


def _clamp(value: float, limit: float) -> float:
    if limit <= 0.0:
        return value
    return max(-limit, min(limit, value))


class RosbridgeMonitor(threading.Thread):
    def __init__(
        self,
        rosbridge_url: str,
        cmd_topics: list[str],
        odom_topics: list[str],
        scan_topics: list[str],
        control_topic: str,
        max_linear_x: float,
        max_linear_y: float,
        max_angular_z: float,
        reconnect_s: float,
    ):
        super().__init__(name="rosbridge-monitor", daemon=True)
        self.rosbridge_url = rosbridge_url
        self.cmd_topics = cmd_topics
        self.odom_topics = odom_topics
        self.scan_topics = scan_topics
        self.control_topic = control_topic
        self.max_linear_x = max_linear_x
        self.max_linear_y = max_linear_y
        self.max_angular_z = max_angular_z
        self.reconnect_s = reconnect_s
        self.lock = threading.Lock()
        self.send_lock = threading.Lock()
        self.connected = False
        self.error = ""
        self.latest_by_topic: dict[str, dict[str, Any]] = {}
        self.stop_event = threading.Event()
        self.ws: SimpleWebSocket | None = None

    def snapshot(self) -> dict[str, Any]:
        with self.lock:
            latest = dict(self.latest_by_topic)
            connected = self.connected
            error = self.error
        latest_cmd = self._latest_for(self.cmd_topics, latest)
        latest_odom = self._latest_for(self.odom_topics, latest)
        latest_scan = self._latest_for(self.scan_topics, latest)
        return {
            "connected": connected,
            "error": error,
            "rosbridge_url": self.rosbridge_url,
            "cmd_topics": self.cmd_topics,
            "odom_topics": self.odom_topics,
            "scan_topics": self.scan_topics,
            "control_topic": self.control_topic,
            "control_limits": {
                "linear_x": self.max_linear_x,
                "linear_y": self.max_linear_y,
                "angular_z": self.max_angular_z,
            },
            "latest_cmd": _with_age(latest_cmd),
            "latest_odom": _with_age(latest_odom),
            "latest_scan": _with_age(latest_scan),
            "updated_unix": _now(),
        }

    def _latest_for(self, topics: list[str], latest: dict[str, dict[str, Any]]) -> dict[str, Any] | None:
        candidates = [latest[topic] for topic in topics if topic in latest]
        if not candidates:
            return None
        return max(candidates, key=lambda entry: float(entry.get("received_unix", 0.0)))

    def run(self) -> None:
        while not self.stop_event.is_set():
            try:
                ws = SimpleWebSocket(self.rosbridge_url, connect_timeout=4.0, read_timeout=4.0)
                ws.connect()
                with self.send_lock:
                    self.ws = ws
                self._set_state(True, "")
                self._setup_rosbridge()
                while not self.stop_event.is_set():
                    message = ws.recv_json(timeout=0.2)
                    if message is None:
                        continue
                    if message.get("op") != "publish":
                        continue
                    topic = message.get("topic")
                    if not isinstance(topic, str):
                        continue
                    with self.lock:
                        self.latest_by_topic[topic] = {
                            "topic": topic,
                            "msg": message.get("msg", {}),
                            "received_unix": _now(),
                        }
            except Exception as exc:
                self._set_state(False, str(exc))
                time.sleep(self.reconnect_s)
            finally:
                with self.send_lock:
                    ws_to_close = self.ws
                    self.ws = None
                if ws_to_close is not None:
                    try:
                        ws_to_close.close()
                    except Exception:
                        pass

    def publish_cmd_vel(self, x: float, y: float, z: float) -> dict[str, Any]:
        command = {
            "x": _clamp(float(x), self.max_linear_x),
            "y": _clamp(float(y), self.max_linear_y),
            "z": _clamp(float(z), self.max_angular_z),
        }
        msg = {
            "linear": {"x": command["x"], "y": command["y"], "z": 0.0},
            "angular": {"x": 0.0, "y": 0.0, "z": command["z"]},
        }
        payload = {"op": "publish", "topic": self.control_topic, "msg": msg}
        if not self._send_json(payload):
            return {"ok": False, "error": self.error or "rosbridge is not connected", "command": command}
        return {"ok": True, "command": command, "topic": self.control_topic}

    def _setup_rosbridge(self) -> None:
        self._send_json({"op": "advertise", "topic": self.control_topic, "type": "geometry_msgs/Twist"})
        for topic in self.cmd_topics:
            self._send_json({"op": "subscribe", "topic": topic, "type": "geometry_msgs/Twist", "throttle_rate": 30})
        for topic in self.odom_topics:
            self._send_json({"op": "subscribe", "topic": topic, "type": "nav_msgs/Odometry", "throttle_rate": 30})
        for topic in self.scan_topics:
            self._send_json({"op": "subscribe", "topic": topic, "type": "sensor_msgs/LaserScan", "throttle_rate": 100})

    def _send_json(self, payload: dict[str, Any]) -> bool:
        with self.send_lock:
            if self.ws is None:
                return False
            try:
                self.ws.send_json(payload)
                return True
            except Exception as exc:
                self.error = str(exc)
                self.connected = False
                return False

    def _set_state(self, connected: bool, error: str) -> None:
        with self.lock:
            self.connected = connected
            self.error = error


class RobotViewHandler(BaseHTTPRequestHandler):
    monitor: RosbridgeMonitor

    def do_GET(self) -> None:
        if self.path in {"/", "/index.html"}:
            self._send_bytes(INDEX_HTML.encode("utf-8"), "text/html; charset=utf-8")
            return
        if self.path == "/api/status":
            self._send_json(self.monitor.snapshot())
            return
        if self.path == "/healthz":
            self._send_bytes(b"ok\n", "text/plain; charset=utf-8")
            return
        self.send_error(404)

    def do_POST(self) -> None:
        if self.path == "/api/stop":
            self._send_json(self.monitor.publish_cmd_vel(0.0, 0.0, 0.0))
            return
        if self.path == "/api/cmd_vel":
            try:
                length = min(int(self.headers.get("Content-Length", "0")), 4096)
                body = self.rfile.read(length) if length > 0 else b"{}"
                payload = json.loads(body.decode("utf-8"))
                result = self.monitor.publish_cmd_vel(
                    float(payload.get("x", 0.0)),
                    float(payload.get("y", 0.0)),
                    float(payload.get("z", 0.0)),
                )
                self._send_json(result)
            except Exception as exc:
                self._send_json({"ok": False, "error": str(exc)})
            return
        self.send_error(404)

    def log_message(self, fmt: str, *args: Any) -> None:
        sys.stderr.write("[%s] %s\n" % (self.log_date_time_string(), fmt % args))

    def _send_json(self, payload: dict[str, Any]) -> None:
        self._send_bytes(json.dumps(payload, separators=(",", ":"), allow_nan=False).encode("utf-8"), "application/json")

    def _send_bytes(self, body: bytes, content_type: str) -> None:
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)


def main() -> None:
    parser = argparse.ArgumentParser(description="Web dashboard and teleop control for the Indoory Pi rosbridge stack.")
    parser.add_argument("--host", default="0.0.0.0")
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--rosbridge-url", default=os.environ.get("ROSBRIDGE_URL", "ws://127.0.0.1:9090"))
    parser.add_argument("--cmd-topics", default=os.environ.get("WEBVIEW_CMD_TOPICS"))
    parser.add_argument("--odom-topics", default=os.environ.get("WEBVIEW_ODOM_TOPICS"))
    parser.add_argument("--scan-topics", default=os.environ.get("WEBVIEW_SCAN_TOPICS"))
    parser.add_argument("--control-topic", default=os.environ.get("WEBVIEW_CONTROL_TOPIC", "/xlerobot/cmd_vel"))
    parser.add_argument("--max-linear-x", type=float, default=float(os.environ.get("WEBVIEW_MAX_LINEAR_X", "0.30")))
    parser.add_argument("--max-linear-y", type=float, default=float(os.environ.get("WEBVIEW_MAX_LINEAR_Y", "0.30")))
    parser.add_argument("--max-angular-z", type=float, default=float(os.environ.get("WEBVIEW_MAX_ANGULAR_Z", "1.57")))
    parser.add_argument("--reconnect-s", type=float, default=1.0)
    args = parser.parse_args()

    monitor = RosbridgeMonitor(
        args.rosbridge_url,
        _csv(args.cmd_topics, DEFAULT_CMD_TOPICS),
        _csv(args.odom_topics, DEFAULT_ODOM_TOPICS),
        _csv(args.scan_topics, DEFAULT_SCAN_TOPICS),
        args.control_topic,
        args.max_linear_x,
        args.max_linear_y,
        args.max_angular_z,
        args.reconnect_s,
    )
    monitor.start()

    RobotViewHandler.monitor = monitor
    server = ThreadingHTTPServer((args.host, args.port), RobotViewHandler)

    def shutdown(_signum: int, _frame: Any) -> None:
        monitor.stop_event.set()
        threading.Thread(target=server.shutdown, name="http-shutdown", daemon=True).start()

    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)

    host = socket.gethostname()
    print(f"Robot webview listening on http://{args.host}:{args.port} ({host})", flush=True)
    server.serve_forever()


if __name__ == "__main__":
    main()
