"""Dual-camera capture, MJPEG Read-Only web dashboard & UART1 health integration for RPi 4B.

Designed for headless Raspberry Pi OS Lite (minimal disk writes to protect MicroSD; OverlayFS removed).
Supports:
- Camera 1: Logitech C930e/C930c (USB UVC, AprilTag 35x35 mm & Eye-to-Hand 3D, still 1280x720)
- Camera 2: RPi V1.3 OV5647 (CSI-2 via `picamera2` or USB fallback via `--qr-source`)
- Non-crashing auto-reconnect every 3.0s when any camera is missing or drops frames
- Hardware UART1 health reporting (`0x11 MSG_VISION_HEALTH`) & web status dashboard
"""

from __future__ import annotations

import argparse
import glob
import http.server
import json
import os
import shutil
import signal
import socket
import socketserver
import subprocess
import sys
import threading
import time
import unicodedata
from dataclasses import asdict
from pathlib import Path
from typing import Any, Callable, Optional, Union
from urllib.parse import parse_qs, urlparse

import cv2
import numpy as np

from uart_health import (
    DEFAULT_CRUISE_SPEED_MM_S,
    DEFAULT_DIFF_RATIO_X1000,
    MAX_CRUISE_SPEED_MM_S,
    MAX_SAFE_PWM_PCT,
    CamStatus,
    FsmState,
    UartHealthReporter,
    VisionFlags,
    VisionHealthPayload,
)
from vision_config import (
    APRILTAG_DICT_NAME,
    CAM_MAIN_MIN_STABLE_FPS,
    CAM_MAX_CONSECUTIVE_FAILS,
    CAM_PORTRAIT_ROTATION,
    CAM_RECONNECT_INTERVAL_S,
    DISABLE_AUTO_EXPOSURE,
    DISABLE_AUTOFOCUS,
    FIXED_EXPOSURE_VALUE,
    FIXED_FOCUS_VALUE,
    FRUIT_PREVIEW_DOWNSCALE,
    PREVIEW_RESOLUTION,
    QR_CAMERA_ANALOGUE_GAIN,
    QR_CAMERA_EV,
    QR_CAMERA_EXPOSURE_US,
    STILL_RESOLUTION,
    STILL_STABILIZE_FRAMES,
    UART_BAUDRATE,
    UART_DEFAULT_PORT,
    UART_HEALTH_INTERVAL_S,
    VALID_ROTATIONS,
    rotate_frame,
)

# ==============================================================================
# CẤU HÌNH NHANH (Có thể ghi đè qua CLI flags)
# ==============================================================================
ENABLE_STREAM: bool = True
ENABLE_APRILTAG_PREVIEW: bool = True
ENABLE_CIRCLE_VERIFY_PREVIEW: bool = False
ENABLE_FRUIT_PREVIEW: bool = False
CAMERA_SOURCE: Union[int, str] = "auto"

FRAME_WIDTH: int = PREVIEW_RESOLUTION[0]
FRAME_HEIGHT: int = PREVIEW_RESOLUTION[1]
TARGET_FPS: int = 30

STILL_APRILTAG_WIDTH: int = STILL_RESOLUTION[0]
STILL_APRILTAG_HEIGHT: int = STILL_RESOLUTION[1]

STREAM_HOST: str = "0.0.0.0"
STREAM_PORT: int = 5000
JPEG_QUALITY: int = 75
CAPTURE_BUFFER_SIZE: int = 1


_INDEX_HTML = """<!DOCTYPE html>
<html lang="vi">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width, initial-scale=1.0">
  <title>Robot Harvester - Dual Vision Monitor (Read-Only)</title>
  <style>
    * { box-sizing: border-box; margin: 0; padding: 0; }
    body {
      background: #0b1120;
      color: #e2e8f0;
      font-family: system-ui, -apple-system, Segoe UI, sans-serif;
      min-height: 100vh;
      padding: 14px;
      display: flex;
      flex-direction: column;
      align-items: center;
      gap: 12px;
    }
    .topbar {
      width: 100%;
      max-width: 1280px;
      display: flex;
      flex-wrap: wrap;
      align-items: center;
      justify-content: space-between;
      gap: 8px;
      background: #111827;
      border: 1px solid #1e293b;
      border-radius: 10px;
      padding: 10px 14px;
    }
    .title { font-size: 1.05rem; font-weight: 700; color: #38bdf8; }
    .badges { display: flex; flex-wrap: wrap; gap: 8px; align-items: center; }
    .badge {
      font-size: 0.78rem;
      font-weight: 600;
      padding: 4px 10px;
      border-radius: 999px;
      border: 1px solid #334155;
      background: #0f172a;
      color: #cbd5e1;
    }
    .badge.ro { background: #1e293b; border-color: #38bdf8; color: #38bdf8; }
    .badge.ok { background: #052e16; border-color: #22c55e; color: #86efac; }
    .badge.warn { background: #422006; border-color: #f59e0b; color: #fde68a; }
    .badge.fail { background: #450a0a; border-color: #ef4444; color: #fca5a5; }
    .status-panel {
      width: 100%;
      max-width: 1280px;
      display: flex;
      flex-wrap: wrap;
      align-items: center;
      justify-content: space-between;
      gap: 10px;
      background: #111827;
      border: 1px solid #1e293b;
      border-radius: 10px;
      padding: 10px 14px;
    }
    .grid {
      width: 100%;
      max-width: 1280px;
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(340px, 1fr));
      gap: 12px;
    }
    .card {
      background: #020617;
      border: 1px solid #334155;
      border-radius: 10px;
      overflow: hidden;
      display: flex;
      flex-direction: column;
    }
    .card-head {
      padding: 8px 12px;
      background: #0f172a;
      border-bottom: 1px solid #1e293b;
      display: flex;
      justify-content: space-between;
      align-items: center;
      font-size: 0.88rem;
      font-weight: 600;
    }
    .card img { width: 100%; height: auto; display: block; object-fit: contain; background: #020617; }
    .panel-grid {
      width: 100%;
      max-width: 1280px;
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(360px, 1fr));
      gap: 12px;
    }
    .panel {
      background: #111827;
      border: 1px solid #1e293b;
      border-radius: 10px;
      padding: 12px 14px;
      display: flex;
      flex-direction: column;
      gap: 10px;
    }
    .panel-head {
      display: flex;
      flex-wrap: wrap;
      align-items: center;
      justify-content: space-between;
      gap: 8px;
      border-bottom: 1px solid #1e293b;
      padding-bottom: 8px;
      font-size: 0.92rem;
      font-weight: 700;
      color: #e2e8f0;
    }
    .lock-banner {
      display: none;
      background: #450a0a;
      border: 1px solid #ef4444;
      color: #fecaca;
      border-radius: 8px;
      padding: 8px 10px;
      font-size: 0.82rem;
      font-weight: 600;
    }
    .lock-banner.active { display: block; }
    .form-row {
      display: grid;
      grid-template-columns: repeat(3, minmax(100px, 1fr));
      gap: 8px;
    }
    .field { display: flex; flex-direction: column; gap: 4px; font-size: 0.78rem; color: #94a3b8; }
    .field input {
      background: #0f172a;
      border: 1px solid #334155;
      border-radius: 6px;
      color: #f8fafc;
      padding: 6px 8px;
      font-size: 0.9rem;
      font-weight: 600;
      width: 100%;
    }
    .field input:disabled { opacity: 0.5; cursor: not-allowed; }
    .btn-row { display: flex; flex-wrap: wrap; gap: 8px; }
    .btn {
      border: 1px solid #334155;
      background: #1e293b;
      color: #f8fafc;
      border-radius: 7px;
      padding: 7px 12px;
      font-size: 0.82rem;
      font-weight: 600;
      cursor: pointer;
    }
    .btn:hover:not(:disabled) { filter: brightness(1.15); }
    .btn:disabled { opacity: 0.42; cursor: not-allowed; }
    .btn-primary { background: #0369a1; border-color: #38bdf8; }
    .btn-go { background: #15803d; border-color: #22c55e; }
    .btn-warn { background: #b45309; border-color: #f59e0b; }
    .btn-estop { background: #b91c1c; border-color: #ef4444; color: #fff; }
    .status-strip {
      display: flex;
      flex-wrap: wrap;
      gap: 8px;
      align-items: center;
      font-size: 0.8rem;
      color: #cbd5e1;
    }
    .ctrl-msg {
      font-size: 0.8rem;
      color: #94a3b8;
      background: #0f172a;
      border: 1px solid #1e293b;
      border-radius: 6px;
      padding: 6px 8px;
      min-height: 30px;
    }
    .imu-layout {
      display: flex;
      flex-wrap: wrap;
      gap: 12px;
      align-items: stretch;
    }
    #imu-canvas {
      background: #020617;
      border: 1px solid #334155;
      border-radius: 8px;
      width: 100%;
      max-width: 360px;
      height: 250px;
      display: block;
    }
    .sensor-table {
      flex: 1 1 220px;
      border-collapse: collapse;
      font-size: 0.8rem;
    }
    .sensor-table td {
      padding: 5px 6px;
      border-bottom: 1px solid #1e293b;
      color: #cbd5e1;
    }
    .sensor-table td:first-child { color: #94a3b8; }
    .sensor-table td:last-child { text-align: right; font-family: Consolas, monospace; font-weight: 600; color: #f8fafc; }
    .meta { font-size: 0.82rem; color: #94a3b8; text-align: center; }
    a { color: #38bdf8; text-decoration: none; }
    a:hover { text-decoration: underline; }
    code { color: #e2e8f0; }
  </style>
</head>
<body>
  <div class="topbar">
    <div class="title">Robot Harvester &mdash; Dual Camera Live Monitor</div>
    <div class="badges">
      <span class="badge ro">READ-ONLY MONITOR</span>
      <span id="b-cam1" class="badge">CAM1: INIT</span>
      <span id="b-cam2" class="badge">CAM2: INIT</span>
      <span id="b-uart" class="badge">UART1: WAIT</span>
      <span id="b-ota" class="badge">ESP32 OTA: WAIT</span>
      <span id="b-match" class="badge ok">LA16-11: STANDBY</span>
      <span id="b-estop" class="badge ok">E-STOP: OK</span>
    </div>
  </div>

  <div class="status-panel">
    <div id="summary" style="font-size:0.86rem; color:#cbd5e1; line-height:1.6;">
      Đang tải trạng thái hệ thống...
    </div>
  </div>

  <div class="grid">
    <div class="card">
      <div class="card-head">
        <span>Camera 1</span>
        <span id="m-cam1" style="color:#94a3b8;">-- fps</span>
      </div>
      <img src="/video_feed" alt="Camera 1 Logitech C930e MJPEG">
    </div>
    <div class="card">
      <div class="card-head">
        <span>Camera 2</span>
        <span id="m-cam2" style="color:#94a3b8;">-- fps</span>
      </div>
      <img src="/video_feed_qr" alt="Camera 2 OV5647 QR MJPEG">
    </div>
  </div>

  <div class="panel-grid">
    <div class="panel">
      <div class="panel-head">
        <span>Điều khiển 2 Bánh sau &amp; An toàn (Chỉ mở ở STANDBY)</span>
        <span id="b-ctrl-lock" class="badge ok">STANDBY UNLOCKED</span>
      </div>
      <div id="match-lock-banner" class="lock-banner">
        TRẬN ĐẤU ĐANG CHẠY (LA16-11) &mdash; ĐÃ KHÓA TOÀN BỘ ĐIỀU KHIỂN WEB (HTTP 403) ĐỂ ĐẢM BẢO TỰ ĐỘNG 100%.
      </div>
      <div class="form-row">
        <label class="field">
          <span>Vận tốc (mm/s, 0..800)</span>
          <input id="cfg-speed" type="number" min="0" max="800" step="10" value="250" data-standby-ctrl="1">
        </label>
        <label class="field">
          <span>Max PWM (%, &lt;= 80)</span>
          <input id="cfg-pwm" type="number" min="0" max="80" step="1" value="80" data-standby-ctrl="1">
        </label>
        <label class="field">
          <span>Tỷ số vi sai cua 180&deg;</span>
          <input id="cfg-diff" type="number" min="1.000" max="3.000" step="0.005" value="1.520" data-standby-ctrl="1">
        </label>
      </div>
      <div class="btn-row">
        <button type="button" class="btn btn-primary" data-standby-ctrl="1" onclick="saveDriveConfig()">Lưu vận tốc</button>
        <button type="button" class="btn btn-go" data-standby-ctrl="1" onclick="sendDriveCmd('forward')">Chạy tiến</button>
        <button type="button" class="btn btn-warn" data-standby-ctrl="1" onclick="sendDriveCmd('reverse')">Chạy lùi</button>
        <button type="button" class="btn" data-standby-ctrl="1" onclick="sendDriveCmd('stop')">Dừng bánh</button>
        <button type="button" class="btn btn-estop" data-standby-ctrl="1" onclick="sendDriveCmd('soft_estop')">E-Stop mềm</button>
        <button type="button" class="btn" data-standby-ctrl="1" onclick="sendDriveCmd('clear_estop')">Mở khóa E-Stop</button>
        <button type="button" class="btn btn-primary" data-standby-ctrl="1" onclick="triggerGithubSync()">Đồng bộ GitHub</button>
      </div>
      <div class="status-strip">
        <span>Nút LA16-11 Start: <b id="ind-la16">STANDBY</b></span> &bull;
        <span>Trạng thái E-Stop: <b id="ind-estop">NORMAL</b></span> &bull;
        <span>Cấu hình lưu RPi: <b id="ind-cfg">250 mm/s | 80% | 1.520</b></span> &bull;
        <span>GitHub: <b id="ind-git">--</b></span>
      </div>
      <div id="ctrl-msg" class="ctrl-msg">Sẵn sàng hiệu chỉnh thông số bánh sau ở trạng thái STANDBY.</div>
    </div>

    <div class="panel">
      <div class="panel-head">
        <span>Tọa độ 3D Cảm biến MPU6050 &amp; Encoder 2 Bánh</span>
        <div class="badges">
          <span id="b-imu" class="badge warn">IMU: WAIT</span>
          <span id="b-curve" class="badge">THẲNG</span>
        </div>
      </div>
      <div class="imu-layout">
        <canvas id="imu-canvas" width="360" height="250"></canvas>
        <table class="sensor-table">
          <tr><td>Roll / Pitch / Yaw (&deg;)</td><td id="s-rpy">0.0 / 0.0 / 0.0</td></tr>
          <tr><td>Accel X / Y / Z (g)</td><td id="s-acc">0.000 / 0.000 / 0.000</td></tr>
          <tr><td>Gyro X / Y / Z (&deg;/s)</td><td id="s-gyr">0.0 / 0.0 / 0.0</td></tr>
          <tr><td>Encoder Trái (mm/s | mm)</td><td id="s-enc-l">0 | 0</td></tr>
          <tr><td>Encoder Phải (mm/s | mm)</td><td id="s-enc-r">0 | 0</td></tr>
          <tr><td>PWM / Mục tiêu</td><td id="s-pwm">0% / 0 mm/s</td></tr>
        </table>
      </div>
    </div>
  </div>

  <div class="meta">
    API Monitor &amp; Sensors:
    <a href="/api/status" target="_blank">/api/status</a> &bull;
    <a href="/api/sensors" target="_blank">/api/sensors</a> &bull;
    <a href="/api/targets" target="_blank">/api/targets</a> &bull;
    <a href="/api/apriltags" target="_blank">/api/apriltags</a> &bull;
    <a href="/api/qr" target="_blank">/api/qr</a> &bull;
    <a href="/api/system/git-status" target="_blank">/api/system/git-status</a> &bull;
    <a href="/api/system/network" target="_blank">/api/system/network</a> &bull;
    <a href="/snapshot_targets" target="_blank">/snapshot_targets</a> &bull;
    <a href="/snapshot_apriltag" target="_blank">/snapshot_apriltag</a> &bull;
    <a href="/snapshot_apriltag?format=jpg" target="_blank">Still 1280x720 JPG</a> &bull;
    <a href="/health" target="_blank">/health</a>
  </div>

  <script>
    let inputsDirty = false;
    let imuState = {
      curRoll: 0, curPitch: 0, curYaw: 0,
      tgtRoll: 0, tgtPitch: 0, tgtYaw: 0,
      imuOk: false, inCurve: false
    };
    ["cfg-speed", "cfg-pwm", "cfg-diff"].forEach(function(id) {
      const el = document.getElementById(id);
      if (el) {
        el.addEventListener("input", function() { inputsDirty = true; });
      }
    });

    function clsForStatus(s) {
      if (s === "OK") return "badge ok";
      if (s === "UNSTABLE" || s === "INIT") return "badge warn";
      return "badge fail";
    }

    function applySafetyLock(locked, matchElapsedS, estopLatched) {
      const ctrls = document.querySelectorAll("[data-standby-ctrl='1']");
      ctrls.forEach(function(el) { el.disabled = !!locked; });
      const banner = document.getElementById("match-lock-banner");
      const lockBadge = document.getElementById("b-ctrl-lock");
      const matchBadge = document.getElementById("b-match");
      const estopBadge = document.getElementById("b-estop");
      const indLa16 = document.getElementById("ind-la16");
      const indEstop = document.getElementById("ind-estop");

      if (locked) {
        banner.classList.add("active");
        lockBadge.className = "badge fail";
        lockBadge.textContent = "MATCH LOCKED (403)";
        matchBadge.className = "badge fail";
        matchBadge.textContent = "LA16-11: RUN " + (matchElapsedS || 0) + "s";
        indLa16.textContent = "RUNNING (" + (matchElapsedS || 0) + "s)";
      } else {
        banner.classList.remove("active");
        lockBadge.className = "badge ok";
        lockBadge.textContent = "STANDBY UNLOCKED";
        matchBadge.className = "badge ok";
        matchBadge.textContent = "LA16-11: STANDBY";
        indLa16.textContent = "STANDBY";
      }

      if (estopLatched) {
        estopBadge.className = "badge fail";
        estopBadge.textContent = "E-STOP: LATCHED";
        indEstop.textContent = "LATCHED";
      } else {
        estopBadge.className = "badge ok";
        estopBadge.textContent = "E-STOP: OK";
        indEstop.textContent = "NORMAL";
      }
    }

    async function saveDriveConfig() {
      const msgEl = document.getElementById("ctrl-msg");
      const speed = Number(document.getElementById("cfg-speed").value);
      const pwm = Number(document.getElementById("cfg-pwm").value);
      const diff = Number(document.getElementById("cfg-diff").value);
      try {
        const res = await fetch("/api/drive/config", {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({
            cruise_speed_mm_s: speed,
            max_pwm_pct: pwm,
            diff_ratio: diff
          })
        });
        const data = await res.json();
        if (!res.ok) {
          msgEl.textContent = "Lỗi (" + res.status + "): " + (data.error || "Không lưu được cấu hình.");
          return;
        }
        inputsDirty = false;
        const cfg = data.drive_config || {};
        document.getElementById("cfg-speed").value = cfg.cruise_speed_mm_s ?? speed;
        document.getElementById("cfg-pwm").value = cfg.max_pwm_pct ?? Math.min(80, pwm);
        document.getElementById("cfg-diff").value = Number(cfg.diff_ratio ?? diff).toFixed(3);
        msgEl.textContent = data.ack
          ? "Đã lưu & đồng bộ ACK xuống ESP32-S3."
          : (data.uart_sent ? "Đã lưu & gửi UART1 (chờ ACK ESP32)." : "Đã lưu cấu hình tại RPi (tự đồng bộ khi nối UART1).");
        pollSensors();
      } catch (e) {
        msgEl.textContent = "Lỗi gửi cấu hình: " + e;
      }
    }

    async function sendDriveCmd(action) {
      const msgEl = document.getElementById("ctrl-msg");
      const speed = Number(document.getElementById("cfg-speed").value);
      try {
        const res = await fetch("/api/drive/command", {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify({
            action: action,
            speed_mm_s: speed,
            use_imu_diff: true
          })
        });
        const data = await res.json();
        if (!res.ok) {
          msgEl.textContent = "Từ chối (" + res.status + "): " + (data.error || action);
          return;
        }
        msgEl.textContent = "Lệnh [" + action + "]: " + (
          data.ack ? "ESP32 ACK OK" : (data.uart_sent ? "Đã gửi UART1" : "UART1 chưa mở")
        );
        pollSensors();
      } catch (e) {
        msgEl.textContent = "Lỗi gửi lệnh [" + action + "]: " + e;
      }
    }

    function wrapAngleDelta(cur, tgt) {
      let d = (tgt - cur) % 360;
      if (d > 180) d -= 360;
      if (d < -180) d += 360;
      return d;
    }

    function rotateZYX(v, rDeg, pDeg, yDeg) {
      const rad = Math.PI / 180;
      const r = rDeg * rad, p = pDeg * rad, y = yDeg * rad;
      const cr = Math.cos(r), sr = Math.sin(r);
      const cp = Math.cos(p), sp = Math.sin(p);
      const cy = Math.cos(y), sy = Math.sin(y);
      const x0 = v[0], y0 = v[1], z0 = v[2];
      // Rx(roll)
      const y1 = y0 * cr - z0 * sr;
      const z1 = y0 * sr + z0 * cr;
      const x1 = x0;
      // Ry(pitch)
      const x2 = x1 * cp + z1 * sp;
      const z2 = -x1 * sp + z1 * cp;
      const y2 = y1;
      // Rz(yaw)
      const x3 = x2 * cy - y2 * sy;
      const y3 = x2 * sy + y2 * cy;
      const z3 = z2;
      return [x3, y3, z3];
    }

    function projectIso(pt, cx, cy, scale) {
      // Góc nhìn isometric nhẹ để thấy rõ cả 3 trục X/Y/Z
      const camYaw = -0.65;
      const camPitch = 0.48;
      const x1 = pt[0] * Math.cos(camYaw) - pt[1] * Math.sin(camYaw);
      const y1 = pt[0] * Math.sin(camYaw) + pt[1] * Math.cos(camYaw);
      const z1 = pt[2];
      const y2 = y1 * Math.cos(camPitch) - z1 * Math.sin(camPitch);
      const z2 = y1 * Math.sin(camPitch) + z1 * Math.cos(camPitch);
      const persp = 4.2 / (4.2 + y2 * 0.35);
      return [cx + x1 * scale * persp, cy - z2 * scale * persp, y2];
    }

    function renderImu3D() {
      const canvas = document.getElementById("imu-canvas");
      if (canvas && canvas.getContext) {
        const ctx = canvas.getContext("2d");
        const w = canvas.width, h = canvas.height;
        imuState.curRoll += (imuState.tgtRoll - imuState.curRoll) * 0.28;
        imuState.curPitch += (imuState.tgtPitch - imuState.curPitch) * 0.28;
        imuState.curYaw += wrapAngleDelta(imuState.curYaw, imuState.tgtYaw) * 0.28;

        ctx.clearRect(0, 0, w, h);
        const cx = w * 0.44, cy = h * 0.56, scale = 58;

        // Lưới sàn tham chiếu Z = -0.7
        ctx.strokeStyle = "#1e293b";
        ctx.lineWidth = 1;
        for (let g = -1.2; g <= 1.21; g += 0.6) {
          const a = projectIso([g, -1.2, -0.75], cx, cy, scale);
          const b = projectIso([g, 1.2, -0.75], cx, cy, scale);
          ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();
          const c = projectIso([-1.2, g, -0.75], cx, cy, scale);
          const d = projectIso([1.2, g, -0.75], cx, cy, scale);
          ctx.beginPath(); ctx.moveTo(c[0], c[1]); ctx.lineTo(d[0], d[1]); ctx.stroke();
        }

        // Khối 3D thân robot
        const r = imuState.curRoll, p = imuState.curPitch, y = imuState.curYaw;
        const bx = 0.72, by = 0.52, bz = 0.24;
        const corners = [
          [-bx, -by, -bz], [bx, -by, -bz], [bx, by, -bz], [-bx, by, -bz],
          [-bx, -by,  bz], [bx, -by,  bz], [bx, by,  bz], [-bx, by,  bz]
        ].map(function(pt) {
          return projectIso(rotateZYX(pt, r, p, y), cx, cy, scale);
        });
        const faces = [
          { idx: [0,1,2,3], col: "rgba(30,41,59,0.75)" },
          { idx: [4,5,6,7], col: imuState.imuOk ? "rgba(14,116,144,0.82)" : "rgba(71,85,105,0.65)" },
          { idx: [0,1,5,4], col: "rgba(15,23,42,0.78)" },
          { idx: [2,3,7,6], col: "rgba(51,65,85,0.78)" },
          { idx: [1,2,6,5], col: "rgba(2,132,199,0.72)" },
          { idx: [3,0,4,7], col: "rgba(30,41,59,0.72)" }
        ];
        faces.forEach(function(f) {
          f.depth = (corners[f.idx[0]][2] + corners[f.idx[1]][2] + corners[f.idx[2]][2] + corners[f.idx[3]][2]) / 4;
        });
        faces.sort(function(a, b) { return b.depth - a.depth; });
        faces.forEach(function(f) {
          ctx.beginPath();
          f.idx.forEach(function(vi, i) {
            if (i === 0) ctx.moveTo(corners[vi][0], corners[vi][1]);
            else ctx.lineTo(corners[vi][0], corners[vi][1]);
          });
          ctx.closePath();
          ctx.fillStyle = f.col;
          ctx.fill();
          ctx.strokeStyle = "#94a3b8";
          ctx.lineWidth = 1.2;
          ctx.stroke();
        });

        // Trục X (đỏ), Y (lục), Z (xanh dương) gắn thân MPU6050
        const o2 = projectIso([0, 0, 0], cx, cy, scale);
        const axes = [
          { vec: [1.35, 0, 0], col: "#ef4444", lbl: "X" },
          { vec: [0, 1.35, 0], col: "#22c55e", lbl: "Y" },
          { vec: [0, 0, 1.35], col: "#38bdf8", lbl: "Z" }
        ];
        axes.forEach(function(ax) {
          const tip = projectIso(rotateZYX(ax.vec, r, p, y), cx, cy, scale);
          ctx.strokeStyle = ax.col;
          ctx.lineWidth = 2.6;
          ctx.beginPath();
          ctx.moveTo(o2[0], o2[1]);
          ctx.lineTo(tip[0], tip[1]);
          ctx.stroke();
          ctx.fillStyle = ax.col;
          ctx.font = "bold 12px sans-serif";
          ctx.fillText(ax.lbl, tip[0] + 4, tip[1] - 4);
        });

        // La bàn Yaw góc phải trên
        const compX = w - 46, compY = 48, compR = 30;
        ctx.beginPath();
        ctx.arc(compX, compY, compR, 0, Math.PI * 2);
        ctx.fillStyle = "#0f172a";
        ctx.fill();
        ctx.strokeStyle = "#334155";
        ctx.lineWidth = 1.5;
        ctx.stroke();
        const yawRad = (-imuState.curYaw) * Math.PI / 180;
        const nx = compX + Math.sin(yawRad) * (compR - 6);
        const ny = compY - Math.cos(yawRad) * (compR - 6);
        ctx.beginPath();
        ctx.moveTo(compX, compY);
        ctx.lineTo(nx, ny);
        ctx.strokeStyle = "#f59e0b";
        ctx.lineWidth = 2.5;
        ctx.stroke();
        ctx.fillStyle = "#cbd5e1";
        ctx.font = "bold 10px monospace";
        ctx.textAlign = "center";
        ctx.fillText("YAW " + imuState.curYaw.toFixed(0) + "deg", compX, compY + compR + 14);
        ctx.textAlign = "left";
      }
      requestAnimationFrame(renderImu3D);
    }

    async function pollSensors() {
      if (document.hidden) return;
      try {
        const res = await fetch("/api/sensors", { cache: "no-store" });
        if (!res.ok) return;
        const s = await res.json();
        const saf = s.safety || {};
        const cfg = s.drive_config || {};
        const imu = s.imu_odom;

        applySafetyLock(Boolean(saf.match_active), saf.match_elapsed_s || 0, Boolean(saf.estop_latched));
        const bOta = document.getElementById("b-ota");
        if (bOta) {
          const net = s.esp_net || null;
          if (!net) {
            bOta.className = "badge";
            bOta.textContent = "ESP32 OTA: WAIT";
          } else if (net.ota_locked_match) {
            bOta.className = "badge fail";
            bOta.textContent = "ESP32 OTA: LOCKED (MATCH)";
          } else if (net.wifi_state_name === "OTA_IN_PROGRESS") {
            bOta.className = "badge warn";
            bOta.textContent = "ESP32 OTA: FLASHING...";
          } else if (net.ota_ready && net.ip) {
            bOta.className = "badge ok";
            const apTag = net.ap_rescue_active ? " AP" : "";
            bOta.textContent = "ESP32 OTA: " + net.ip + ":" + (net.ota_port || 3232) + apTag;
          } else if (net.wifi_state_name === "CONNECTING") {
            bOta.className = "badge warn";
            bOta.textContent = "ESP32 OTA: WIFI...";
          } else {
            bOta.className = "badge";
            bOta.textContent = "ESP32 OTA: WAIT";
          }
        }
        document.getElementById("ind-cfg").textContent =
          (cfg.cruise_speed_mm_s ?? 250) + " mm/s | " +
          (cfg.max_pwm_pct ?? 80) + "% | " +
          Number(cfg.diff_ratio ?? 1.52).toFixed(3);

        if (!inputsDirty) {
          document.getElementById("cfg-speed").value = cfg.cruise_speed_mm_s ?? 250;
          document.getElementById("cfg-pwm").value = cfg.max_pwm_pct ?? 80;
          document.getElementById("cfg-diff").value = Number(cfg.diff_ratio ?? 1.52).toFixed(3);
        }

        const bImu = document.getElementById("b-imu");
        const bCurve = document.getElementById("b-curve");
        if (imu) {
          imuState.tgtRoll = Number(imu.roll_deg || 0);
          imuState.tgtPitch = Number(imu.pitch_deg || 0);
          imuState.tgtYaw = Number(imu.yaw_deg || 0);
          imuState.imuOk = Boolean(imu.imu_ok);
          imuState.inCurve = Boolean(imu.in_curve_180);

          bImu.className = imu.imu_ok ? "badge ok" : "badge fail";
          bImu.textContent = imu.imu_ok ? "IMU: OK" : "IMU: ERR";
          bCurve.className = imu.in_curve_180 ? "badge warn" : "badge";
          bCurve.textContent = imu.in_curve_180 ? "CUA 180" : "THẲNG";

          document.getElementById("s-rpy").textContent =
            Number(imu.roll_deg).toFixed(1) + " / " +
            Number(imu.pitch_deg).toFixed(1) + " / " +
            Number(imu.yaw_deg).toFixed(1);
          document.getElementById("s-acc").textContent =
            Number(imu.ax_g).toFixed(3) + " / " +
            Number(imu.ay_g).toFixed(3) + " / " +
            Number(imu.az_g).toFixed(3);
          document.getElementById("s-gyr").textContent =
            Number(imu.gx_dps).toFixed(1) + " / " +
            Number(imu.gy_dps).toFixed(1) + " / " +
            Number(imu.gz_dps).toFixed(1);
          document.getElementById("s-enc-l").textContent =
            (imu.left_vel_mm_s ?? 0) + " | " + (imu.left_dist_mm ?? 0);
          document.getElementById("s-enc-r").textContent =
            (imu.right_vel_mm_s ?? 0) + " | " + (imu.right_dist_mm ?? 0);
          document.getElementById("s-pwm").textContent =
            (imu.pwm_pct ?? 0) + "% / " + (imu.target_speed_mm_s ?? 0) + " mm/s";
        } else {
          imuState.imuOk = false;
          bImu.className = "badge warn";
          bImu.textContent = "IMU: WAIT";
        }
      } catch (_e) {}
    }

    async function pollStatus() {
      try {
        const res = await fetch("/api/status", { cache: "no-store" });
        if (!res.ok) return;
        const d = await res.json();
        const c1 = d.cam_main || {};
        const c2 = d.cam_qr || {};
        const u = d.uart || {};
        const fq = d.frame_quality || c1.frame_quality || {};
        const b1 = document.getElementById("b-cam1");
        const b2 = document.getElementById("b-cam2");
        const bu = document.getElementById("b-uart");
        b1.className = clsForStatus(c1.status);
        b1.textContent = "CAM1: " + (c1.status || "INIT");
        b2.className = clsForStatus(c2.status);
        b2.textContent = "CAM2: " + (c2.status || "INIT");
        if (u.esp32_connected) {
          bu.className = "badge ok";
          bu.textContent = "UART1: ESP32 OK";
        } else if (u.port_open) {
          bu.className = "badge warn";
          bu.textContent = "UART1: WAIT ESP32";
        } else {
          bu.className = "badge fail";
          bu.textContent = "UART1: OFFLINE";
        }
        document.getElementById("m-cam1").textContent =
          (c1.fps ?? 0).toFixed(1) + " fps | Tags: " + (c1.tag_count ?? 0) +
          " | Targets: " + (d.targets_count ?? c1.targets_count ?? 0);
        document.getElementById("m-cam2").textContent =
          (c2.fps ?? 0).toFixed(1) + " fps | Luma: " +
          (c2.mean_luma != null ? Number(c2.mean_luma).toFixed(0) : "--") +
          " | Tree QR: " + (c2.qr_tree_id || "--");
        const qStatus = fq.status || "--";
        const qSharp = fq.laplacian_var != null ? Number(fq.laplacian_var).toFixed(0) : "--";
        document.getElementById("summary").innerHTML =
          "Uptime: <b>" + (d.uptime_s ?? 0) + "s</b> &bull; " +
          "UART TX/RX: <b>" + (u.tx_count ?? 0) + "/" + (u.rx_count ?? 0) + "</b> &bull; " +
          "QR text: <code>" + (c2.last_text || "--") + "</code><br>" +
          "Targets: <b>" + (d.targets_count ?? 0) + "</b> (Fused: <b>" + (d.fused_count ?? 0) +
          "</b>, FruitOnly: <b>" + (d.fruit_only_count ?? 0) + "</b>) &bull; " +
          "Quality: <b>" + qStatus + "</b> (Sharp: " + qSharp + ")";
      } catch (_e) {}
    }
    async function pollGitStatus() {
      const el = document.getElementById("ind-git");
      if (!el) return;
      try {
        const res = await fetch("/api/system/git-status", { cache: "no-store" });
        if (!res.ok) return;
        const g = await res.json();
        if (g.is_git_repo) {
          el.textContent = (g.branch || "main") + "@" + (g.commit_short || "?");
        } else {
          el.textContent = "Chưa gắn Git";
        }
      } catch (_e) {}
    }

    async function triggerGithubSync() {
      const msgEl = document.getElementById("ctrl-msg");
      msgEl.textContent = "Đang đồng bộ code từ GitHub...";
      try {
        const res = await fetch("/api/system/git-sync", {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: "{}"
        });
        const data = await res.json();
        if (!res.ok) {
          msgEl.textContent = "Đồng bộ bị từ chối (" + res.status + "): " + (data.error || data.message || "ERR");
          return;
        }
        msgEl.textContent = data.message || (data.updated ? "Đã cập nhật code từ GitHub." : "Code đã mới nhất.");
        pollGitStatus();
      } catch (e) {
        msgEl.textContent = "Lỗi đồng bộ GitHub: " + e;
      }
    }

    pollStatus();
    pollSensors();
    pollGitStatus();
    requestAnimationFrame(renderImu3D);
    setInterval(pollStatus, 1000);
    setInterval(pollSensors, 200);
    setInterval(pollGitStatus, 15000);
  </script>
</body>
</html>
""".encode("utf-8")

_CAP_LOCK = threading.Lock()
_TELEMETRY_LOCK = threading.Lock()
_LATEST_TELEMETRY: dict[str, Any] = {
    "fps": 0.0,
    "resolution": [0, 0],
    "rotation": CAM_PORTRAIT_ROTATION,
    "count": 0,
    "detections": [],
    "timestamp": 0.0,
}
_LATEST_TARGETS_TELEMETRY: dict[str, Any] = {
    "fps": 0.0,
    "resolution": [0, 0],
    "rotation": CAM_PORTRAIT_ROTATION,
    "count": 0,
    "fused_count": 0,
    "fruit_only_count": 0,
    "fruit_count": 0,
    "frame_quality": None,
    "targets": [],
    "timestamp": 0.0,
}


def evaluate_camera_health(
    opened: bool,
    consecutive_fails: int,
    ema_fps: float,
    min_stable_fps: float,
    max_consecutive_fails: int,
    started_at: float,
    grace_s: float = 3.0,
    now: Optional[float] = None,
) -> CamStatus:
    """Đánh giá trạng thái ổn định camera (`INIT`, `OK`, `UNSTABLE`, `FAIL`)."""
    cur = time.monotonic() if now is None else now
    if consecutive_fails >= max_consecutive_fails:
        return CamStatus.FAIL
    if not opened:
        if (cur - started_at) < grace_s and consecutive_fails == 0:
            return CamStatus.INIT
        return CamStatus.FAIL
    if consecutive_fails > 0:
        return CamStatus.UNSTABLE
    if ema_fps <= 0.0 and (cur - started_at) < grace_s:
        return CamStatus.INIT
    if ema_fps < min_stable_fps:
        return CamStatus.UNSTABLE
    return CamStatus.OK


def _to_ascii_hud(text: str) -> str:
    """Chuyển chuỗi tiếng Việt sang ASCII sạch cho `cv2.putText` (tránh lỗi `???`)."""
    replaced = str(text).replace("đ", "d").replace("Đ", "D")
    norm = unicodedata.normalize("NFKD", replaced)
    return norm.encode("ascii", "ignore").decode("ascii")


def make_status_placeholder_frame(
    title: str,
    detail: str,
    width: int = 640,
    height: int = 480,
) -> np.ndarray:
    """Tạo khung hình cảnh báo khi camera chưa kết nối hoặc bị rớt (không ghi đĩa)."""
    w = max(320, int(width))
    h = max(240, int(height))
    canvas = np.full((h, w, 3), (30, 20, 18), dtype=np.uint8)
    cv2.rectangle(canvas, (10, 10), (w - 11, h - 11), (0, 69, 255), 3)

    font = cv2.FONT_HERSHEY_SIMPLEX
    title_text = _to_ascii_hud(title)[:48]
    detail_text = _to_ascii_hud(detail)[:64]

    (tw, _), _ = cv2.getTextSize(title_text, font, 0.78, 2)
    tx = max(20, (w - tw) // 2)
    ty = max(60, h // 2 - 14)
    cv2.putText(canvas, title_text, (tx, ty), font, 0.78, (0, 0, 0), 4, cv2.LINE_AA)
    cv2.putText(canvas, title_text, (tx, ty), font, 0.78, (68, 68, 239), 2, cv2.LINE_AA)

    (dw, _), _ = cv2.getTextSize(detail_text, font, 0.5, 1)
    dx = max(20, (w - dw) // 2)
    dy = min(h - 40, ty + 36)
    cv2.putText(canvas, detail_text, (dx, dy), font, 0.5, (203, 213, 225), 1, cv2.LINE_AA)

    footer = "ROBOT HARVESTER | READ-ONLY MONITOR | AUTO-RECONNECT 3.0s"
    cv2.putText(canvas, footer, (16, h - 18), font, 0.44, (148, 163, 184), 1, cv2.LINE_AA)
    return canvas


def get_capture_backend() -> int:
    """Chọn backend OpenCV phù hợp hệ điều hành (V4L2 trên Linux/RPi, DSHOW trên Windows)."""
    if sys.platform.startswith("linux"):
        return cv2.CAP_V4L2
    if sys.platform.startswith("win"):
        return cv2.CAP_DSHOW
    return cv2.CAP_ANY


def _decode_fourcc(fourcc_val: float) -> str:
    """Decode numeric V4L2 FOURCC property into a 4-character string."""
    code = int(fourcc_val)
    if code <= 0:
        return "UNKNOWN"
    chars = [chr((code >> (8 * i)) & 0xFF) for i in range(4)]
    return "".join(c if 32 <= ord(c) < 127 else "?" for c in chars)


def _resolve_v4l2_device(source: Union[int, str]) -> Optional[str]:
    if not sys.platform.startswith("linux"):
        return None
    if isinstance(source, int):
        return f"/dev/video{source}"
    s = str(source)
    if s.isdigit():
        return f"/dev/video{s}"
    return s


_NON_USB_V4L2_KEYWORDS = (
    "unicam",
    "bcm2835",
    "rpi-hevc",
    "pispbe",
    "rp1-cfe",
    "csi",
)


def _is_non_usb_v4l2_device(dev_path: str) -> bool:
    """Trả về True nếu node V4L2 thuộc CSI/ISP/codec nội bộ thay vì Webcam USB."""
    if not sys.platform.startswith("linux"):
        return False
    real = os.path.realpath(dev_path)
    video_name = os.path.basename(real)
    name_file = f"/sys/class/video4linux/{video_name}/name"
    try:
        with open(name_file, "r", encoding="utf-8", errors="ignore") as f:
            dev_name = f.read().strip().lower()
    except OSError:
        return False
    return any(kw in dev_name for kw in _NON_USB_V4L2_KEYWORDS)


def resolve_usb_camera_source(source: Union[int, str]) -> Union[int, str]:
    """Tự động chọn node USB UVC (Logitech C930), tránh mở nhầm /dev/video0 của CSI unicam."""
    if not sys.platform.startswith("linux"):
        return 0 if str(source).lower() == "auto" else source

    is_auto = str(source).lower() == "auto"
    is_video0 = source in (0, "0", "/dev/video0")
    if not is_auto and (not is_video0 or not _is_non_usb_v4l2_device("/dev/video0")):
        return source

    # 1. Ưu tiên /dev/v4l/by-id/*-video-index0
    by_id_candidates = [
        p
        for p in sorted(glob.glob("/dev/v4l/by-id/*-video-index0"))
        if not _is_non_usb_v4l2_device(p)
    ]
    if by_id_candidates:
        preferred_kws = ("c930", "c93", "logitech", "046d")
        for p in by_id_candidates:
            low = p.lower()
            if any(kw in low for kw in preferred_kws):
                return p
        return by_id_candidates[0]

    # 2. Fallback duyệt /sys/class/video4linux/video* theo số thứ tự tăng dần
    video_nodes: list[tuple[int, str]] = []
    for sys_path in glob.glob("/sys/class/video4linux/video*"):
        base = os.path.basename(sys_path)
        suffix = base[len("video") :]
        if suffix.isdigit():
            video_nodes.append((int(suffix), f"/dev/video{suffix}"))
    for idx_num, dev_path in sorted(video_nodes, key=lambda item: item[0]):
        if _is_non_usb_v4l2_device(dev_path):
            continue
        index_file = f"/sys/class/video4linux/video{idx_num}/index"
        try:
            with open(index_file, "r", encoding="utf-8", errors="ignore") as f:
                if f.read().strip() != "0":
                    continue
        except OSError:
            pass
        return dev_path

    raise RuntimeError(
        "Không tìm thấy Webcam USB UVC (Logitech C930); tránh mở nhầm /dev/video0 (unicam CSI)."
    )


def _apply_v4l2_cli_controls(
    source: Union[int, str],
    disable_autofocus: bool,
    fixed_focus: int,
    disable_auto_exposure: bool,
    fixed_exposure: int,
) -> None:
    """Khóa focus và exposure bằng `v4l2-ctl` trên Raspberry Pi / Linux nếu khả dụng."""
    v4l2_bin = shutil.which("v4l2-ctl")
    dev = _resolve_v4l2_device(source)
    if not v4l2_bin or not dev:
        return

    ctrls: list[str] = []
    if disable_autofocus:
        ctrls.append("focus_automatic_continuous=0")
        ctrls.append(f"focus_absolute={int(fixed_focus)}")
    if disable_auto_exposure:
        ctrls.append("auto_exposure=1")  # V4L2_EXPOSURE_MANUAL = 1
        ctrls.append(f"exposure_time_absolute={int(fixed_exposure)}")
    if not ctrls:
        return

    subprocess.run(
        [v4l2_bin, "-d", dev, f"--set-ctrl={','.join(ctrls)}"],
        check=False,
        stdout=subprocess.DEVNULL,
        stderr=subprocess.DEVNULL,
    )


def _apply_camera_controls(
    cap: cv2.VideoCapture,
    source: Union[int, str],
    disable_autofocus: bool,
    fixed_focus: int,
    disable_auto_exposure: bool = DISABLE_AUTO_EXPOSURE,
    fixed_exposure: int = FIXED_EXPOSURE_VALUE,
) -> None:
    """Khóa autofocus và (tùy chọn) phơi sáng thủ công trên UVC camera."""
    if disable_autofocus:
        cap.set(cv2.CAP_PROP_AUTOFOCUS, 0)
        cap.set(cv2.CAP_PROP_FOCUS, float(fixed_focus))
    if disable_auto_exposure:
        # V4L2 dùng 1 = Manual Mode; DirectShow trên Windows dùng 0.25 / 0
        cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1.0 if sys.platform.startswith("linux") else 0.0)
        cap.set(cv2.CAP_PROP_EXPOSURE, float(fixed_exposure))
    _apply_v4l2_cli_controls(
        source=source,
        disable_autofocus=disable_autofocus,
        fixed_focus=fixed_focus,
        disable_auto_exposure=disable_auto_exposure,
        fixed_exposure=fixed_exposure,
    )


_ACTIVE_CAMERA_SOURCE: Optional[Union[int, str]] = None


def open_camera(
    source: Union[int, str] = CAMERA_SOURCE,
    width: int = FRAME_WIDTH,
    height: int = FRAME_HEIGHT,
    fps: int = TARGET_FPS,
    disable_autofocus: bool = DISABLE_AUTOFOCUS,
    fixed_focus: int = FIXED_FOCUS_VALUE,
    buffer_size: int = CAPTURE_BUFFER_SIZE,
    disable_auto_exposure: bool = DISABLE_AUTO_EXPOSURE,
    fixed_exposure: int = FIXED_EXPOSURE_VALUE,
) -> cv2.VideoCapture:
    """Open USB webcam via V4L2 (Linux) or DSHOW (Windows), configure MJPG & locks."""
    global _ACTIVE_CAMERA_SOURCE
    resolved_source = resolve_usb_camera_source(source)
    _ACTIVE_CAMERA_SOURCE = resolved_source
    backend = get_capture_backend()
    cap = cv2.VideoCapture(resolved_source, backend)
    if not cap.isOpened():
        cap.release()
        raise RuntimeError(
            f"Không thể mở camera '{resolved_source}' qua backend={backend}. "
            "Hãy kiểm tra kết nối USB và lệnh 'v4l2-ctl --list-devices'."
        )

    # Đặt FOURCC=MJPG TRƯỚC width/height/fps để tránh rơi về YUYV chậm trên V4L2
    cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(width))
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(height))
    cap.set(cv2.CAP_PROP_FPS, float(fps))
    cap.set(cv2.CAP_PROP_BUFFERSIZE, float(buffer_size))

    _apply_camera_controls(
        cap, resolved_source, disable_autofocus, fixed_focus, disable_auto_exposure, fixed_exposure
    )

    # Đọc bỏ 2 frame đầu để driver kích hoạt stream, sau đó áp lại control
    # (khắc phục firmware UVC Logitech đôi khi reset control khi VIDIOC_STREAMON).
    for _ in range(2):
        cap.read()
    _apply_camera_controls(
        cap, resolved_source, disable_autofocus, fixed_focus, disable_auto_exposure, fixed_exposure
    )

    actual_fourcc = _decode_fourcc(cap.get(cv2.CAP_PROP_FOURCC))
    actual_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    actual_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
    actual_fps = cap.get(cv2.CAP_PROP_FPS)
    actual_af = cap.get(cv2.CAP_PROP_AUTOFOCUS)
    actual_focus = cap.get(cv2.CAP_PROP_FOCUS)

    print(
        f"[CAMERA] source={resolved_source} | FOURCC={actual_fourcc} | "
        f"{actual_w}x{actual_h} @ {actual_fps:.1f} FPS | "
        f"autofocus={actual_af} | focus={actual_focus}",
        flush=True,
    )
    return cap


def capture_still_frames(
    cap: cv2.VideoCapture,
    num_frames: int = STILL_STABILIZE_FRAMES,
    width: int = STILL_APRILTAG_WIDTH,
    height: int = STILL_APRILTAG_HEIGHT,
    disable_autofocus: bool = DISABLE_AUTOFOCUS,
    fixed_focus: int = FIXED_FOCUS_VALUE,
    flush_frames: int = 3,
    restore_preview: bool = True,
    source: Union[int, str] = CAMERA_SOURCE,
    disable_auto_exposure: bool = DISABLE_AUTO_EXPOSURE,
    fixed_exposure: int = FIXED_EXPOSURE_VALUE,
) -> list[np.ndarray]:
    """Chụp chuỗi `num_frames` khung hình tĩnh (1280x720) an toàn đa luồng cho `VISION & IK`."""
    frames: list[np.ndarray] = []
    effective_source: Union[int, str] = source
    if isinstance(effective_source, str) and effective_source.strip().lower() == "auto":
        effective_source = (
            _ACTIVE_CAMERA_SOURCE
            if _ACTIVE_CAMERA_SOURCE is not None
            else resolve_usb_camera_source(effective_source)
        )
    with _CAP_LOCK:
        prev_w = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
        prev_h = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))
        need_switch = (prev_w != width) or (prev_h != height)

        if need_switch:
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(width))
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(height))
            _apply_camera_controls(
                cap, effective_source, disable_autofocus, fixed_focus, disable_auto_exposure, fixed_exposure
            )

        for _ in range(max(1, flush_frames)):
            cap.read()

        for _ in range(max(1, num_frames)):
            ok, frame = cap.read()
            if ok and frame is not None:
                frames.append(frame)

        if need_switch and restore_preview:
            cap.set(cv2.CAP_PROP_FRAME_WIDTH, float(prev_w))
            cap.set(cv2.CAP_PROP_FRAME_HEIGHT, float(prev_h))
            _apply_camera_controls(
                cap, effective_source, disable_autofocus, fixed_focus, disable_auto_exposure, fixed_exposure
            )

    return frames


def capture_still_for_apriltag(
    cap: cv2.VideoCapture,
    width: int = STILL_APRILTAG_WIDTH,
    height: int = STILL_APRILTAG_HEIGHT,
    disable_autofocus: bool = DISABLE_AUTOFOCUS,
    fixed_focus: int = FIXED_FOCUS_VALUE,
    flush_frames: int = 3,
    restore_preview: bool = True,
):
    """Chụp 1 frame tĩnh độ phân giải cao (1280x720) cho bước VISION & IK khi xe dừng."""
    frames = capture_still_frames(
        cap=cap,
        num_frames=1,
        width=width,
        height=height,
        disable_autofocus=disable_autofocus,
        fixed_focus=fixed_focus,
        flush_frames=flush_frames,
        restore_preview=restore_preview,
    )
    return frames[0] if frames else None


def capture_and_detect_still(
    cap: cv2.VideoCapture,
    detector=None,
    num_frames: int = STILL_STABILIZE_FRAMES,
    allowed_ids=None,
    width: int = STILL_APRILTAG_WIDTH,
    height: int = STILL_APRILTAG_HEIGHT,
):
    """Chụp tĩnh đa khung hình (1280x720) và giải mã AprilTag ổn định trung vị."""
    if detector is None:
        detector = _get_preview_detector()
    frames = capture_still_frames(cap=cap, num_frames=num_frames, width=width, height=height)
    if not frames:
        return [], None
    detections = detector.detect_multi_frame(
        frames,
        allowed_ids=allowed_ids,
        apply_portrait_rotation=True,
    )
    last_rotated = rotate_frame(frames[-1], detector.portrait_rotation)
    return detections, last_rotated


def capture_and_fuse_still(
    cap: cv2.VideoCapture,
    engine=None,
    num_frames: int = STILL_STABILIZE_FRAMES,
    allowed_ids=None,
    width: int = STILL_APRILTAG_WIDTH,
    height: int = STILL_APRILTAG_HEIGHT,
):
    """Chụp tĩnh đa khung hình (1280x720) và chạy VisionFusionEngine hợp nhất Tag + Trái."""
    from fruit_detector import analyze_frame_quality

    if engine is None:
        engine = _get_fusion_engine()
    frames = capture_still_frames(cap=cap, num_frames=num_frames, width=width, height=height)
    if not frames:
        return [], [], [], analyze_frame_quality(None), None
    targets, tag_dets, fruit_dets, fq = engine.detect_and_fuse_multi_frame(
        frames,
        allowed_ids=allowed_ids,
        apply_portrait_rotation=True,
    )
    last_rotated = rotate_frame(frames[-1], engine.tag_detector.portrait_rotation)
    return targets, tag_dets, fruit_dets, fq, last_rotated


_APRILTAG_DETECTOR = None
_FUSION_ENGINE = None
_FRUIT_DETECTOR = None
_LAST_FRAME_QUALITY = None


def _get_preview_detector(
    dict_name: str = APRILTAG_DICT_NAME,
    portrait_rotation: str = CAM_PORTRAIT_ROTATION,
):
    """Khởi tạo lazy AprilTagDetector cho luồng preview."""
    global _APRILTAG_DETECTOR
    if _APRILTAG_DETECTOR is None:
        from apriltag_detector import AprilTagDetector

        _APRILTAG_DETECTOR = AprilTagDetector(
            dict_name=dict_name,
            portrait_rotation=portrait_rotation,
        )
    return _APRILTAG_DETECTOR


def _get_fusion_engine(
    dict_name: str = APRILTAG_DICT_NAME,
    portrait_rotation: str = CAM_PORTRAIT_ROTATION,
    detector=None,
):
    """Khởi tạo lazy VisionFusionEngine cho luồng preview & snapshot_targets."""
    global _FUSION_ENGINE
    if detector is not None:
        from vision_fusion import VisionFusionEngine

        if _FUSION_ENGINE is not None and _FUSION_ENGINE.tag_detector is detector:
            return _FUSION_ENGINE
        return VisionFusionEngine(tag_detector=detector)

    if _FUSION_ENGINE is None:
        from vision_fusion import VisionFusionEngine

        tag_det = _get_preview_detector(dict_name=dict_name, portrait_rotation=portrait_rotation)
        _FUSION_ENGINE = VisionFusionEngine(tag_detector=tag_det)
    return _FUSION_ENGINE


def _get_fruit_detector(portrait_rotation: str = CAM_PORTRAIT_ROTATION):
    """Khởi tạo lazy FruitDetector khi tắt AprilTag nhưng vẫn bật nhận diện trái."""
    global _FRUIT_DETECTOR
    if _FRUIT_DETECTOR is None:
        from fruit_detector import FruitDetector

        _FRUIT_DETECTOR = FruitDetector(portrait_rotation=portrait_rotation)
    return _FRUIT_DETECTOR


def detection_to_dict(det) -> dict[str, Any]:
    """Chuyển AprilTagDetection thành dictionary tuần tự hóa JSON."""
    return {
        "tag_id": int(det.tag_id),
        "dict_name": det.dict_name,
        "fruit_origin": det.fruit_origin,
        "in_workspace": bool(det.in_workspace),
        "lift_reachable": bool(det.lift_reachable),
        "reproj_error_px": round(float(det.reproj_error_px), 3),
        "samples_used": int(det.samples_used),
        "distance_cam_mm": round(float(det.distance_cam_mm), 2),
        "radial_arm_xy_mm": round(float(det.radial_arm_xy_mm), 2),
        "tvec_cam_mm": [round(float(v), 2) for v in det.tvec_mm],
        "fruit_cam_mm": [round(float(v), 2) for v in det.fruit_cam_mm],
        "fruit_robot_mm": [round(float(v), 2) for v in det.fruit_robot_mm],
        "fruit_arm_mm": [round(float(v), 2) for v in det.fruit_arm_mm],
        "ik_angles_deg": (
            [round(float(v), 2) for v in det.ik_angles_deg]
            if det.ik_angles_deg is not None
            else None
        ),
    }


def _draw_text_with_outline(
    frame,
    text: str,
    origin: tuple[int, int],
    font_scale: float = 0.6,
    color: tuple[int, int, int] = (0, 255, 0),
    thickness: int = 2,
) -> None:
    """Draw readable text with a dark outline directly onto a BGR frame."""
    font = cv2.FONT_HERSHEY_SIMPLEX
    cv2.putText(frame, text, origin, font, font_scale, (0, 0, 0), thickness + 2, cv2.LINE_AA)
    cv2.putText(frame, text, origin, font, font_scale, color, thickness, cv2.LINE_AA)


def process_frame(
    frame,
    fps: float = 0.0,
    detector=None,
    portrait_rotation: Optional[str] = None,
    enable_apriltag: bool = ENABLE_APRILTAG_PREVIEW,
    enable_fruit: bool = ENABLE_FRUIT_PREVIEW,
    fusion_engine=None,
    fruit_scale: float = FRUIT_PREVIEW_DOWNSCALE,
    enable_circle_verify: bool = ENABLE_CIRCLE_VERIFY_PREVIEW,
    compute_quality: bool = True,
):
    """Xoay khung hình đúng hướng Portrait CAD, nhận diện AprilTag + Circle ROI (hoặc CIE Lab) và vẽ overlay."""
    global _LAST_FRAME_QUALITY
    if frame is None or frame.size == 0:
        return frame

    rot = portrait_rotation if portrait_rotation is not None else (
        fusion_engine.tag_detector.portrait_rotation
        if fusion_engine is not None
        else (detector.portrait_rotation if detector is not None else CAM_PORTRAIT_ROTATION)
    )
    work = rotate_frame(frame, rot)
    height, width = work.shape[:2]
    cx, cy = width // 2, height // 2

    from fruit_detector import analyze_frame_quality, draw_fruits
    from vision_fusion import (
        build_targets_from_tags_with_circle_verify,
        draw_tag_circle_overlay,
        frame_quality_to_dict,
        harvest_target_to_dict,
    )

    detections = []
    fruit_detections = []
    targets = []
    frame_quality = None

    try:
        if enable_apriltag and enable_fruit:
            eng = (
                fusion_engine
                if fusion_engine is not None
                else _get_fusion_engine(portrait_rotation=rot, detector=detector)
            )
            targets, detections, fruit_detections, frame_quality = eng.detect_and_fuse(
                work,
                apply_portrait_rotation=False,
                fruit_scale=fruit_scale,
            )
            _LAST_FRAME_QUALITY = frame_quality
            eng.draw_fused_overlay(
                work, targets, detections, fruit_detections, frame_quality, draw_quality_hud=False
            )
        elif enable_apriltag:
            if compute_quality or _LAST_FRAME_QUALITY is None:
                frame_quality = analyze_frame_quality(work)
                _LAST_FRAME_QUALITY = frame_quality
            else:
                frame_quality = _LAST_FRAME_QUALITY
            det_obj = detector if detector is not None else _get_preview_detector(portrait_rotation=rot)
            detections = det_obj.detect(work, apply_portrait_rotation=False)
            if detections:
                targets = build_targets_from_tags_with_circle_verify(
                    work,
                    detections,
                    det_obj,
                    enable_circle_verify=enable_circle_verify,
                )
                if enable_circle_verify:
                    draw_tag_circle_overlay(work, targets, detections, det_obj)
                else:
                    det_obj.draw_detections(work, detections, draw_axes=True)
        elif enable_fruit:
            frame_quality = analyze_frame_quality(work)
            _LAST_FRAME_QUALITY = frame_quality
            fdet = _get_fruit_detector(portrait_rotation=rot)
            fruit_detections = fdet.detect(
                work, apply_portrait_rotation=False, depth_scale=fruit_scale
            )
            if fruit_detections:
                draw_fruits(work, fruit_detections)
        else:
            if compute_quality or _LAST_FRAME_QUALITY is None:
                frame_quality = analyze_frame_quality(work)
                _LAST_FRAME_QUALITY = frame_quality
            else:
                frame_quality = _LAST_FRAME_QUALITY
    except Exception as exc:
        if frame_quality is None:
            frame_quality = analyze_frame_quality(work)
            _LAST_FRAME_QUALITY = frame_quality
        _draw_text_with_outline(
            work,
            _to_ascii_hud(f"VISION ERR: {exc}")[:60],
            (12, 56),
            font_scale=0.48,
            color=(0, 0, 255),
        )

    fq_dict = frame_quality_to_dict(frame_quality) if frame_quality is not None else None
    fused_count = sum(1 for t in targets if t.source == "fused")
    fruit_only_count = sum(1 for t in targets if t.source == "fruit_only")
    now_ts = time.time()

    with _TELEMETRY_LOCK:
        _LATEST_TELEMETRY.update(
            {
                "fps": round(float(fps), 2),
                "resolution": [int(width), int(height)],
                "rotation": rot,
                "count": len(detections),
                "detections": [detection_to_dict(d) for d in detections],
                "timestamp": now_ts,
            }
        )
        _LATEST_TARGETS_TELEMETRY.update(
            {
                "fps": round(float(fps), 2),
                "resolution": [int(width), int(height)],
                "rotation": rot,
                "count": len(targets),
                "fused_count": int(fused_count),
                "fruit_only_count": int(fruit_only_count),
                "fruit_count": len(fruit_detections),
                "frame_quality": fq_dict,
                "targets": [harvest_target_to_dict(t) for t in targets],
                "timestamp": now_ts,
            }
        )

    cross_len = 16
    cv2.line(work, (cx - cross_len, cy), (cx + cross_len, cy), (0, 255, 255), 1, cv2.LINE_AA)
    cv2.line(work, (cx, cy - cross_len), (cx, cy + cross_len), (0, 255, 255), 1, cv2.LINE_AA)
    cv2.circle(work, (cx, cy), 4, (0, 0, 255), 1, cv2.LINE_AA)

    _draw_text_with_outline(
        work,
        "Camera 1",
        (12, 28),
        font_scale=0.58,
        color=(0, 255, 0),
    )

    return work


class FrameBuffer:
    """Thread-safe container holding the latest JPEG-encoded frame for MJPEG clients."""

    def __init__(self) -> None:
        self._condition = threading.Condition()
        self._stop_event = threading.Event()
        self._jpeg_bytes: Optional[bytes] = None
        self._frame_id: int = 0
        self._client_count: int = 0

    @property
    def has_clients(self) -> bool:
        with self._condition:
            return self._client_count > 0

    @property
    def is_stopped(self) -> bool:
        return self._stop_event.is_set()

    def add_client(self) -> None:
        with self._condition:
            self._client_count += 1

    def remove_client(self) -> None:
        with self._condition:
            if self._client_count > 0:
                self._client_count -= 1

    def update(self, jpeg_bytes: bytes) -> None:
        with self._condition:
            self._jpeg_bytes = jpeg_bytes
            self._frame_id += 1
            self._condition.notify_all()

    def wait_for_frame(self, last_id: int, timeout: float = 1.0) -> tuple[int, Optional[bytes]]:
        with self._condition:
            self._condition.wait_for(
                lambda: self._stop_event.is_set() or self._frame_id != last_id,
                timeout=timeout,
            )
            if self._stop_event.is_set() or self._jpeg_bytes is None or self._frame_id == last_id:
                return last_id, None
            return self._frame_id, self._jpeg_bytes

    def stop(self) -> None:
        with self._condition:
            self._stop_event.set()
            self._condition.notify_all()


class ThreadedHTTPServer(socketserver.ThreadingMixIn, http.server.HTTPServer):
    """Multi-threaded HTTP server using daemon threads for concurrent browser viewers."""

    daemon_threads = True
    allow_reuse_address = True


class DualStackHTTPServer(ThreadedHTTPServer):
    """Dual-stack IPv6 + IPv4 HTTP server lắng nghe cả IPv4 và IPv6 link-local."""

    address_family = socket.AF_INET6

    def server_bind(self) -> None:
        try:
            self.socket.setsockopt(socket.IPPROTO_IPV6, socket.IPV6_V6ONLY, 0)
        except OSError:
            pass
        super().server_bind()


def _default_status_payload() -> dict[str, Any]:
    with _TELEMETRY_LOCK:
        ap = dict(_LATEST_TELEMETRY)
        tg = dict(_LATEST_TARGETS_TELEMETRY)
    health = VisionHealthPayload()
    return {
        "read_only": True,
        "uptime_s": 0,
        "frame_quality": tg.get("frame_quality"),
        "targets_count": int(tg.get("count", 0)),
        "fused_count": int(tg.get("fused_count", 0)),
        "fruit_only_count": int(tg.get("fruit_only_count", 0)),
        "cam_main": {
            "status": "INIT",
            "status_code": int(CamStatus.INIT),
            "fps": ap.get("fps", 0.0),
            "consecutive_fails": 0,
            "tag_count": ap.get("count", 0),
            "targets_count": int(tg.get("count", 0)),
            "fused_count": int(tg.get("fused_count", 0)),
            "fruit_only_count": int(tg.get("fruit_only_count", 0)),
            "frame_quality": tg.get("frame_quality"),
            "resolution": ap.get("resolution", [0, 0]),
            "rotation": ap.get("rotation", CAM_PORTRAIT_ROTATION),
            "source": str(CAMERA_SOURCE),
            "last_error": None,
        },
        "cam_qr": _default_qr_payload(),
        "uart": {
            "pyserial_available": False,
            "port": UART_DEFAULT_PORT,
            "baudrate": UART_BAUDRATE,
            "port_open": False,
            "esp32_connected": False,
            "uart_ever_connected": False,
            "tx_count": 0,
            "rx_count": 0,
            "esp_telemetry": None,
            "imu_odom": None,
            "drive_config": {
                "cruise_speed_mm_s": DEFAULT_CRUISE_SPEED_MM_S,
                "max_pwm_pct": MAX_SAFE_PWM_PCT,
                "diff_ratio_x1000": DEFAULT_DIFF_RATIO_X1000,
                "diff_ratio": round(DEFAULT_DIFF_RATIO_X1000 / 1000.0, 3),
            },
            "drive_config_synced": True,
            "last_error": None,
        },
        "vision_health": asdict(health),
    }


def _build_sensors_payload(
    uart_reporter: UartHealthReporter,
    state_provider: Optional[Callable[[], dict[str, Any]]] = None,
) -> dict[str, Any]:
    """Tổng hợp dữ liệu MPU6050/Encoder, ESP telemetry, drive_config & safety lockout."""
    uart_info = uart_reporter.get_status()
    ext_status = state_provider() if state_provider is not None else None
    ext_uart = (ext_status or {}).get("uart") or {}

    esp = uart_info.get("esp_telemetry")
    if esp is None:
        esp = ext_uart.get("esp_telemetry")
    imu = uart_info.get("imu_odom")
    if imu is None:
        imu = ext_uart.get("imu_odom") or (ext_status or {}).get("imu_odom")

    drive_cfg = uart_info.get("drive_config") or {
        "cruise_speed_mm_s": DEFAULT_CRUISE_SPEED_MM_S,
        "max_pwm_pct": MAX_SAFE_PWM_PCT,
        "diff_ratio_x1000": DEFAULT_DIFF_RATIO_X1000,
        "diff_ratio": round(DEFAULT_DIFF_RATIO_X1000 / 1000.0, 3),
    }

    esp_d = esp or {}
    imu_d = imu or {}
    ext_saf = (ext_status or {}).get("safety") or {}
    match_active = bool(esp_d.get("match_active", 0)) or bool(ext_saf.get("match_active", False))
    match_elapsed_s = int(esp_d.get("match_elapsed_s", ext_saf.get("match_elapsed_s", 0)))
    estop_latched = bool(imu_d.get("estop_latched", False)) or bool(ext_saf.get("estop_latched", False))

    return {
        "imu_odom": imu,
        "esp_telemetry": esp,
        "esp_net": uart_info.get("esp_net") or ((ext_status or {}).get("uart") or {}).get("esp_net"),
        "drive_config": drive_cfg,
        "safety": {
            "estop_latched": estop_latched,
            "match_active": match_active,
            "match_elapsed_s": match_elapsed_s,
            "drive_active": bool(imu_d.get("drive_active", False)),
            "in_curve_180": bool(imu_d.get("in_curve_180", False)),
            "imu_ok": bool(imu_d.get("imu_ok", False)),
            "controls_locked": match_active,
        },
        "uart": {
            "pyserial_available": bool(uart_info.get("pyserial_available", False)),
            "port": uart_info.get("port", UART_DEFAULT_PORT),
            "baudrate": int(uart_info.get("baudrate", UART_BAUDRATE)),
            "port_open": bool(uart_info.get("port_open", False)),
            "esp32_connected": bool(uart_info.get("esp32_connected", False)),
            "uart_ever_connected": bool(uart_info.get("uart_ever_connected", False)),
            "tx_count": int(uart_info.get("tx_count", 0)),
            "rx_count": int(uart_info.get("rx_count", 0)),
            "last_error": uart_info.get("last_error"),
            "drive_config_synced": bool(uart_info.get("drive_config_synced", True)),
        },
    }


def _default_qr_payload() -> dict[str, Any]:
    return {
        "status": "INIT",
        "status_code": int(CamStatus.INIT),
        "fps": 0.0,
        "mean_luma": 0.0,
        "exposure_mode": "auto",
        "consecutive_fails": 0,
        "qr_tree_id": 0,
        "last_text": None,
        "active_count": 0,
        "detections": [],
        "last_seen_age_s": None,
        "source": "auto",
        "backend": "none",
        "last_error": None,
    }


_GIT_SYNC_LOCK = threading.Lock()


def _default_repo_dir() -> Path:
    return Path(__file__).resolve().parents[1]


def get_git_repo_status(repo_dir: Optional[Path] = None) -> dict[str, Any]:
    """Đọc trạng thái Git hiện tại của repo trên Raspberry Pi (không crash nếu thiếu git)."""
    target_dir = Path(repo_dir) if repo_dir is not None else _default_repo_dir()
    base: dict[str, Any] = {
        "is_git_repo": False,
        "branch": None,
        "commit": None,
        "commit_short": None,
        "subject": None,
        "remote_url": None,
        "repo_dir": str(target_dir),
    }

    def _run_git(*args: str) -> Optional[str]:
        try:
            proc = subprocess.run(
                ["git", "-C", str(target_dir), *args],
                capture_output=True,
                text=True,
                timeout=3.0,
                check=False,
            )
            if proc.returncode == 0:
                return proc.stdout.strip()
        except (OSError, subprocess.SubprocessError):
            return None
        return None

    inside = _run_git("rev-parse", "--is-inside-work-tree")
    if inside != "true":
        return base

    commit = _run_git("rev-parse", "HEAD")
    branch = _run_git("rev-parse", "--abbrev-ref", "HEAD")
    subject = _run_git("log", "-1", "--pretty=%s")
    remote_url = _run_git("remote", "get-url", "origin")

    base.update(
        {
            "is_git_repo": True,
            "branch": branch or None,
            "commit": commit or None,
            "commit_short": commit[:7] if commit else None,
            "subject": subject or None,
            "remote_url": remote_url or None,
        }
    )
    return base


def _restart_systemd_service(service_name: str = "robot-vision.service") -> None:
    try:
        subprocess.run(
            ["sudo", "-n", "systemctl", "restart", service_name],
            capture_output=True,
            text=True,
            timeout=10.0,
            check=False,
        )
    except (OSError, subprocess.SubprocessError):
        pass


def run_github_sync(
    repo_dir: Optional[Path] = None,
    branch: Optional[str] = None,
    restart_service: bool = True,
    service_name: str = "robot-vision.service",
) -> dict[str, Any]:
    """Kéo code mới từ GitHub thông qua `vision_rpi/sync_github.sh` (đã khóa lock tránh chồng chéo)."""
    target_dir = Path(repo_dir) if repo_dir is not None else _default_repo_dir()
    sync_script = target_dir / "vision_rpi" / "sync_github.sh"

    if not _GIT_SYNC_LOCK.acquire(blocking=False):
        return {
            "ok": False,
            "http_status": 409,
            "updated": False,
            "error": "Đang có tiến trình đồng bộ GitHub khác chạy.",
        }

    try:
        if not sync_script.exists():
            return {
                "ok": False,
                "http_status": 500,
                "updated": False,
                "error": f"Không tìm thấy script {sync_script}.",
            }

        cmd = [
            "bash",
            str(sync_script),
            "--repo-dir",
            str(target_dir),
            "--service",
            service_name,
            "--no-restart",
            "--force-during-match",
        ]
        if branch:
            cmd.extend(["--branch", str(branch)])

        try:
            proc = subprocess.run(
                cmd,
                capture_output=True,
                text=True,
                timeout=45.0,
                check=False,
            )
        except (OSError, subprocess.SubprocessError) as exc:
            return {
                "ok": False,
                "http_status": 500,
                "updated": False,
                "error": f"Không thể chạy sync_github.sh: {exc}",
            }

        output = ((proc.stdout or "") + "\n" + (proc.stderr or "")).strip()
        if proc.returncode != 0:
            return {
                "ok": False,
                "http_status": 500,
                "updated": False,
                "returncode": int(proc.returncode),
                "error": output or f"sync_github.sh lỗi (mã {proc.returncode}).",
                "output": output,
                "git_status": get_git_repo_status(target_dir),
            }

        updated = "[GIT-SYNC] UPDATED " in output
        restarting = bool(updated and restart_service)
        if restarting:
            timer = threading.Timer(0.8, _restart_systemd_service, args=(service_name,))
            timer.daemon = True
            timer.start()

        msg = (
            f"Đã cập nhật code từ GitHub và đang khởi động lại {service_name}."
            if restarting
            else ("Đã cập nhật code từ GitHub." if updated else "Code trên RPi đã là bản mới nhất trên GitHub.")
        )
        return {
            "ok": True,
            "http_status": 200,
            "updated": updated,
            "restarting": restarting,
            "message": msg,
            "output": output,
            "git_status": get_git_repo_status(target_dir),
        }
    finally:
        _GIT_SYNC_LOCK.release()


def get_rpi_network_info() -> dict[str, Any]:
    """Lấy thông tin mạng hiện tại của RPi 4B (non-blocking, an toàn trên cả Linux/Windows)."""
    try:
        hostname = socket.gethostname() or "rpi-harvester"
    except OSError:
        hostname = "rpi-harvester"

    ipv4 = "127.0.0.1"
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
            sock.settimeout(0.2)
            sock.connect(("8.8.8.8", 80))
            candidate = sock.getsockname()[0]
            if candidate:
                ipv4 = candidate
    except OSError:
        pass

    ssid: Optional[str] = None
    if os.name == "posix":
        for cmd in (
            ["iwgetid", "-r"],
            ["nmcli", "-t", "-f", "active,ssid", "dev", "wifi"],
        ):
            try:
                proc = subprocess.run(
                    cmd,
                    capture_output=True,
                    text=True,
                    timeout=1.5,
                    check=False,
                )
                if proc.returncode == 0 and proc.stdout:
                    if cmd[0] == "iwgetid":
                        val = proc.stdout.strip()
                        if val:
                            ssid = val
                            break
                    else:
                        for line in proc.stdout.splitlines():
                            if line.startswith("yes:"):
                                val = line.split(":", 1)[1].strip()
                                if val:
                                    ssid = val
                                    break
                        if ssid:
                            break
            except (OSError, subprocess.SubprocessError):
                continue

    mdns = f"{hostname}.local" if not hostname.endswith(".local") else hostname
    return {
        "hostname": hostname,
        "mdns": mdns,
        "ipv4": ipv4,
        "ssid": ssid,
        "dashboard_url": f"http://{ipv4}:5000/" if ipv4 != "127.0.0.1" else f"http://{mdns}:5000/",
    }


def _build_network_payload(
    uart_reporter: UartHealthReporter,
    state_provider: Optional[Callable[[], dict[str, Any]]] = None,
    git_status_provider: Optional[Callable[[], dict[str, Any]]] = None,
) -> dict[str, Any]:
    """Tổng hợp thông tin mạng Read-Only cho RPi 4B, ESP32-S3 OTA & GitHub Sync."""
    uart_info = uart_reporter.get_status()
    esp_net = uart_info.get("esp_net")
    ext_status = state_provider() if state_provider is not None else None
    ext_saf = (ext_status or {}).get("safety") or {}
    esp_telem = uart_info.get("esp_telemetry") or {}
    match_active = bool(esp_telem.get("match_active", 0)) or bool(ext_saf.get("match_active", False))

    esp_ip = esp_net.get("ip") if isinstance(esp_net, dict) else None
    ota_locked = bool(esp_net.get("ota_locked_match", False)) if isinstance(esp_net, dict) else False
    ota_locked = ota_locked or match_active
    ota_port = int(esp_net.get("ota_port", 3232)) if isinstance(esp_net, dict) else 3232
    esp_mdns = "esp32-harvester.local"

    esp_block: dict[str, Any] = {
        "uart_connected": bool(uart_info.get("esp32_connected", False)),
        "mdns": esp_mdns,
        "ip": esp_ip,
        "ota_port": ota_port,
        "ota_ready": bool(esp_net.get("ota_ready", False)) if isinstance(esp_net, dict) else False,
        "ota_locked_match": ota_locked,
        "ota_auth_enabled": bool(esp_net.get("ota_auth_enabled", False)) if isinstance(esp_net, dict) else False,
        "ap_rescue_active": bool(esp_net.get("ap_rescue_active", False)) if isinstance(esp_net, dict) else False,
        "wifi_state": int(esp_net.get("wifi_state", 0)) if isinstance(esp_net, dict) else 0,
        "wifi_state_name": esp_net.get("wifi_state_name", "OFF") if isinstance(esp_net, dict) else "UNKNOWN",
        "rssi_dbm": int(esp_net.get("rssi_dbm", 0)) if isinstance(esp_net, dict) else 0,
        "wifi_profile_idx": int(esp_net.get("wifi_profile_idx", -1)) if isinstance(esp_net, dict) else -1,
        "recommended_upload_port": esp_ip if esp_ip else esp_mdns,
    }
    git_block = git_status_provider() if git_status_provider is not None else get_git_repo_status()
    return {
        "rpi": get_rpi_network_info(),
        "esp32": esp_block,
        "git": git_block,
    }


def _make_handler(
    frame_buffer: FrameBuffer,
    cap: Optional[cv2.VideoCapture] = None,
    detector=None,
    qr_buffer: Optional[FrameBuffer] = None,
    state_provider: Optional[Callable[[], dict[str, Any]]] = None,
    qr_provider: Optional[Callable[[], dict[str, Any]]] = None,
    cap_provider: Optional[Callable[[], Optional[cv2.VideoCapture]]] = None,
    fusion_engine=None,
    uart_reporter: Optional[UartHealthReporter] = None,
    sensors_provider: Optional[Callable[[], dict[str, Any]]] = None,
    git_status_provider: Optional[Callable[[], dict[str, Any]]] = None,
    git_sync_handler: Optional[Callable[[dict[str, Any]], dict[str, Any]]] = None,
    network_provider: Optional[Callable[[], dict[str, Any]]] = None,
) -> type[http.server.BaseHTTPRequestHandler]:
    """Build an HTTP request handler bound to dual FrameBuffers, Sensors, Drive & GitHub Sync API."""
    active_uart = uart_reporter if uart_reporter is not None else UartHealthReporter(port=UART_DEFAULT_PORT)

    class StreamRequestHandler(http.server.BaseHTTPRequestHandler):
        def _get_sensors(self) -> dict[str, Any]:
            if sensors_provider is not None:
                return sensors_provider()
            return _build_sensors_payload(active_uart, state_provider=state_provider)

        def _is_match_locked(self) -> bool:
            sensors = self._get_sensors()
            return bool((sensors.get("safety") or {}).get("match_active", False))

        def _read_json_body(self) -> Optional[dict[str, Any]]:
            try:
                raw_len = int(self.headers.get("Content-Length", "0"))
            except ValueError:
                self._serve_json(400, {"ok": False, "error": "Content-Length không hợp lệ."})
                return None
            if raw_len < 0 or raw_len > 65536:
                self._serve_json(400, {"ok": False, "error": "Kích thước body không hợp lệ."})
                return None
            if raw_len == 0:
                return {}
            raw = self.rfile.read(raw_len)
            try:
                parsed = json.loads(raw.decode("utf-8"))
            except Exception:
                self._serve_json(400, {"ok": False, "error": "JSON body không hợp lệ."})
                return None
            if not isinstance(parsed, dict):
                self._serve_json(400, {"ok": False, "error": "JSON body phải là object."})
                return None
            return parsed

        def do_GET(self) -> None:
            parsed = urlparse(self.path)
            path = parsed.path
            query = parse_qs(parsed.query)
            if path == "/":
                self._serve_index()
            elif path == "/video_feed":
                self._serve_mjpeg(frame_buffer)
            elif path == "/video_feed_qr":
                self._serve_mjpeg(qr_buffer if qr_buffer is not None else frame_buffer)
            elif path == "/health":
                self._serve_text(200, "ok")
            elif path == "/api/status":
                payload = state_provider() if state_provider is not None else _default_status_payload()
                self._serve_json(200, payload)
            elif path == "/api/sensors":
                self._serve_json(200, self._get_sensors())
            elif path == "/api/apriltags":
                with _TELEMETRY_LOCK:
                    payload = dict(_LATEST_TELEMETRY)
                self._serve_json(200, payload)
            elif path == "/api/targets":
                with _TELEMETRY_LOCK:
                    payload = dict(_LATEST_TARGETS_TELEMETRY)
                self._serve_json(200, payload)
            elif path == "/api/qr":
                payload = qr_provider() if qr_provider is not None else _default_qr_payload()
                self._serve_json(200, payload)
            elif path == "/api/system/git-status":
                payload = git_status_provider() if git_status_provider is not None else get_git_repo_status()
                self._serve_json(200, payload)
            elif path == "/api/system/network":
                payload = (
                    network_provider()
                    if network_provider is not None
                    else _build_network_payload(
                        active_uart,
                        state_provider=state_provider,
                        git_status_provider=git_status_provider,
                    )
                )
                self._serve_json(200, payload)
            elif path == "/snapshot_apriltag":
                self._serve_snapshot(query)
            elif path == "/snapshot_targets":
                self._serve_snapshot_targets(query)
            else:
                self.send_error(404, "Not Found")

        def do_POST(self) -> None:
            path = urlparse(self.path).path
            if path not in ("/api/drive/config", "/api/drive/command", "/api/system/git-sync"):
                self._serve_json(404, {"ok": False, "error": "Not Found"})
                return

            body = self._read_json_body()
            if body is None:
                return

            if self._is_match_locked():
                self._serve_json(
                    403,
                    {
                        "ok": False,
                        "error": "Đã khóa điều khiển web khi trận đấu đang chạy (match_active == 1).",
                        "match_active": True,
                    },
                )
                return

            if path == "/api/drive/config":
                self._handle_drive_config(body)
            elif path == "/api/drive/command":
                self._handle_drive_command(body)
            else:
                self._handle_git_sync(body)

        def _handle_git_sync(self, body: dict[str, Any]) -> None:
            if git_sync_handler is not None:
                res = git_sync_handler(body)
            else:
                branch = body.get("branch")
                restart = bool(body.get("restart_service", True))
                res = run_github_sync(
                    branch=str(branch).strip() if branch else None,
                    restart_service=restart,
                )
            status_code = int(res.get("http_status", 200 if res.get("ok", False) else 500))
            payload = {k: v for k, v in res.items() if k != "http_status"}
            self._serve_json(status_code, payload)

        def _handle_drive_config(self, body: dict[str, Any]) -> None:
            cur_cfg = active_uart.get_drive_config()
            try:
                if "cruise_speed_mm_s" in body and body["cruise_speed_mm_s"] is not None:
                    speed = float(body["cruise_speed_mm_s"])
                else:
                    speed = float(cur_cfg["cruise_speed_mm_s"])
                if not (0.0 <= speed <= float(MAX_CRUISE_SPEED_MM_S)):
                    self._serve_json(
                        400,
                        {
                            "ok": False,
                            "error": f"cruise_speed_mm_s phải nằm trong [0, {MAX_CRUISE_SPEED_MM_S}].",
                        },
                    )
                    return

                if "max_pwm_pct" in body and body["max_pwm_pct"] is not None:
                    pwm = float(body["max_pwm_pct"])
                else:
                    pwm = float(cur_cfg["max_pwm_pct"])
                if pwm < 0.0:
                    self._serve_json(400, {"ok": False, "error": "max_pwm_pct không được âm."})
                    return

                diff_x1000: Optional[int] = None
                diff_ratio: Optional[float] = None
                if "diff_ratio_x1000" in body and body["diff_ratio_x1000"] is not None:
                    val = float(body["diff_ratio_x1000"])
                    if not (500.0 <= val <= 5000.0):
                        self._serve_json(400, {"ok": False, "error": "diff_ratio_x1000 phải trong [500, 5000]."})
                        return
                    diff_x1000 = int(round(val))
                elif "diff_ratio" in body and body["diff_ratio"] is not None:
                    val = float(body["diff_ratio"])
                    if not (0.5 <= val <= 5.0):
                        self._serve_json(400, {"ok": False, "error": "diff_ratio phải trong [0.5, 5.0]."})
                        return
                    diff_ratio = val
            except (TypeError, ValueError):
                self._serve_json(400, {"ok": False, "error": "Tham số cấu hình phải là số hợp lệ."})
                return

            res = active_uart.set_drive_config(
                cruise_speed_mm_s=int(round(speed)),
                max_pwm_pct=min(MAX_SAFE_PWM_PCT, int(round(pwm))),
                diff_ratio_x1000=diff_x1000,
                diff_ratio=diff_ratio,
            )
            self._serve_json(200, res)

        def _handle_drive_command(self, body: dict[str, Any]) -> None:
            action = str(body.get("action", "")).strip().lower()
            valid_actions = ("forward", "reverse", "stop", "soft_estop", "clear_estop")
            if action not in valid_actions:
                self._serve_json(
                    400,
                    {
                        "ok": False,
                        "error": f"action phải là một trong {valid_actions}.",
                    },
                )
                return

            speed_mm_s: Optional[int] = None
            if "speed_mm_s" in body and body["speed_mm_s"] is not None:
                try:
                    sp = float(body["speed_mm_s"])
                except (TypeError, ValueError):
                    self._serve_json(400, {"ok": False, "error": "speed_mm_s không hợp lệ."})
                    return
                if abs(sp) > float(MAX_CRUISE_SPEED_MM_S):
                    self._serve_json(
                        400,
                        {"ok": False, "error": f"|speed_mm_s| phải <= {MAX_CRUISE_SPEED_MM_S}."},
                    )
                    return
                speed_mm_s = int(round(sp))

            max_dist_mm = 0
            if "max_dist_mm" in body and body["max_dist_mm"] is not None:
                try:
                    dist_v = int(round(float(body["max_dist_mm"])))
                except (TypeError, ValueError):
                    self._serve_json(400, {"ok": False, "error": "max_dist_mm không hợp lệ."})
                    return
                if not (0 <= dist_v <= 65535):
                    self._serve_json(400, {"ok": False, "error": "max_dist_mm phải trong [0, 65535]."})
                    return
                max_dist_mm = dist_v

            use_imu_diff = bool(body.get("use_imu_diff", True))
            res = active_uart.send_drive_action(
                action=action,
                speed_mm_s=speed_mm_s,
                max_dist_mm=max_dist_mm,
                use_imu_diff=use_imu_diff,
            )
            self._serve_json(200, res)

        def _serve_text(self, code: int, text: str) -> None:
            body = text.encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "text/plain; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _serve_json(self, code: int, payload: dict[str, Any]) -> None:
            body = json.dumps(payload, indent=2, ensure_ascii=False).encode("utf-8")
            self.send_response(code)
            self.send_header("Content-Type", "application/json; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)

        def _serve_index(self) -> None:
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(_INDEX_HTML)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(_INDEX_HTML)

        def _serve_snapshot(self, query: dict[str, list[str]]) -> None:
            active_cap = cap_provider() if cap_provider is not None else cap
            if active_cap is None:
                self._serve_json(503, {"error": "Camera 1 chưa sẵn sàng để chụp tĩnh."})
                return
            det_obj = detector if detector is not None else _get_preview_detector()
            try:
                num_frames = int(query.get("frames", [str(STILL_STABILIZE_FRAMES)])[0])
            except ValueError:
                self._serve_json(400, {"error": "Tham số 'frames' phải là số nguyên."})
                return
            detections, still_frame = capture_and_detect_still(
                cap=active_cap,
                detector=det_obj,
                num_frames=max(1, min(10, num_frames)),
            )
            if still_frame is None:
                self._serve_json(500, {"error": "Chụp khung hình tĩnh 1280x720 thất bại."})
                return

            fmt = query.get("format", ["json"])[0].lower()
            if fmt == "jpg":
                annotated = det_obj.draw_detections(still_frame.copy(), detections, draw_axes=True)
                ok_enc, encoded = cv2.imencode(
                    ".jpg", annotated, [int(cv2.IMWRITE_JPEG_QUALITY), int(JPEG_QUALITY)]
                )
                if not ok_enc:
                    self._serve_json(500, {"error": "Mã hóa JPEG thất bại."})
                    return
                raw = encoded.tobytes()
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)
                return

            h, w = still_frame.shape[:2]
            self._serve_json(
                200,
                {
                    "resolution": [w, h],
                    "rotation": det_obj.portrait_rotation,
                    "count": len(detections),
                    "detections": [detection_to_dict(d) for d in detections],
                },
            )

        def _serve_snapshot_targets(self, query: dict[str, list[str]]) -> None:
            from vision_fusion import frame_quality_to_dict, harvest_target_to_dict

            active_cap = cap_provider() if cap_provider is not None else cap
            if active_cap is None:
                self._serve_json(503, {"error": "Camera 1 chưa sẵn sàng để chụp tĩnh."})
                return
            eng = (
                fusion_engine
                if fusion_engine is not None
                else _get_fusion_engine(detector=detector)
            )
            try:
                num_frames = int(query.get("frames", [str(STILL_STABILIZE_FRAMES)])[0])
            except ValueError:
                self._serve_json(400, {"error": "Tham số 'frames' phải là số nguyên."})
                return
            targets, tag_dets, fruit_dets, fq, still_frame = capture_and_fuse_still(
                cap=active_cap,
                engine=eng,
                num_frames=max(1, min(10, num_frames)),
            )
            if still_frame is None:
                self._serve_json(500, {"error": "Chụp khung hình tĩnh 1280x720 thất bại."})
                return

            fmt = query.get("format", ["json"])[0].lower()
            if fmt == "jpg":
                annotated = eng.draw_fused_overlay(
                    still_frame.copy(), targets, tag_dets, fruit_dets, fq
                )
                ok_enc, encoded = cv2.imencode(
                    ".jpg", annotated, [int(cv2.IMWRITE_JPEG_QUALITY), int(JPEG_QUALITY)]
                )
                if not ok_enc:
                    self._serve_json(500, {"error": "Mã hóa JPEG thất bại."})
                    return
                raw = encoded.tobytes()
                self.send_response(200)
                self.send_header("Content-Type", "image/jpeg")
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(raw)))
                self.end_headers()
                self.wfile.write(raw)
                return

            h, w = still_frame.shape[:2]
            fused_cnt = sum(1 for t in targets if t.source == "fused")
            fruit_only_cnt = sum(1 for t in targets if t.source == "fruit_only")
            self._serve_json(
                200,
                {
                    "resolution": [w, h],
                    "rotation": eng.tag_detector.portrait_rotation,
                    "count": len(targets),
                    "fused_count": int(fused_cnt),
                    "fruit_only_count": int(fruit_only_cnt),
                    "fruit_count": len(fruit_dets),
                    "frame_quality": frame_quality_to_dict(fq),
                    "targets": [harvest_target_to_dict(t) for t in targets],
                },
            )

        def _serve_mjpeg(self, target_buffer: FrameBuffer) -> None:
            self.send_response(200)
            self.send_header("Age", "0")
            self.send_header("Cache-Control", "no-store, no-cache, must-revalidate, max-age=0")
            self.send_header("Pragma", "no-cache")
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
            self.end_headers()

            target_buffer.add_client()
            last_id = -1
            try:
                while not target_buffer.is_stopped:
                    last_id, jpeg_bytes = target_buffer.wait_for_frame(last_id, timeout=1.0)
                    if jpeg_bytes is None:
                        continue
                    header = (
                        b"--frame\r\n"
                        b"Content-Type: image/jpeg\r\n"
                        + f"Content-Length: {len(jpeg_bytes)}\r\n\r\n".encode("ascii")
                    )
                    self.wfile.write(header)
                    self.wfile.write(jpeg_bytes)
                    self.wfile.write(b"\r\n")
                    self.wfile.flush()
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                pass
            finally:
                target_buffer.remove_client()

        def log_message(self, format: str, *args) -> None:
            return

    return StreamRequestHandler


class MJPEGStreamServer:
    """Daemon-threaded dual-camera MJPEG & Read-Only HTTP server wrapper."""

    def __init__(
        self,
        host: str = STREAM_HOST,
        port: int = STREAM_PORT,
        cap: Optional[cv2.VideoCapture] = None,
        detector=None,
        qr_buffer: Optional[FrameBuffer] = None,
        state_provider: Optional[Callable[[], dict[str, Any]]] = None,
        qr_provider: Optional[Callable[[], dict[str, Any]]] = None,
        cap_provider: Optional[Callable[[], Optional[cv2.VideoCapture]]] = None,
        fusion_engine=None,
        uart_reporter: Optional[UartHealthReporter] = None,
        sensors_provider: Optional[Callable[[], dict[str, Any]]] = None,
        git_status_provider: Optional[Callable[[], dict[str, Any]]] = None,
        git_sync_handler: Optional[Callable[[dict[str, Any]], dict[str, Any]]] = None,
    ) -> None:
        self.host = host
        self.buffer = FrameBuffer()
        self.qr_buffer = qr_buffer if qr_buffer is not None else FrameBuffer()
        self.uart_reporter = (
            uart_reporter if uart_reporter is not None else UartHealthReporter(port=UART_DEFAULT_PORT)
        )
        handler = _make_handler(
            self.buffer,
            cap=cap,
            detector=detector,
            qr_buffer=self.qr_buffer,
            state_provider=state_provider,
            qr_provider=qr_provider,
            cap_provider=cap_provider,
            fusion_engine=fusion_engine,
            uart_reporter=self.uart_reporter,
            sensors_provider=sensors_provider,
            git_status_provider=git_status_provider,
            git_sync_handler=git_sync_handler,
        )
        if host in ("", "0.0.0.0", "::"):
            try:
                self._httpd = DualStackHTTPServer(("::", port), handler)
            except OSError:
                self._httpd = ThreadedHTTPServer((host, port), handler)
        else:
            self._httpd = ThreadedHTTPServer((host, port), handler)
        self.port = int(self._httpd.server_address[1])
        self._thread: Optional[threading.Thread] = None

    def start(self) -> None:
        if self._thread is not None and self._thread.is_alive():
            return
        self._thread = threading.Thread(
            target=self._httpd.serve_forever,
            name="mjpeg-http-server",
            daemon=True,
        )
        self._thread.start()
        print(
            f"[STREAM] Dashboard Read-Only tại http://{self.host}:{self.port}/ "
            f"(Cam1: /video_feed | Cam2: /video_feed_qr | Status: /api/status)",
            flush=True,
        )

    def stop(self) -> None:
        self.buffer.stop()
        if self.qr_buffer is not self.buffer:
            self.qr_buffer.stop()
        self._httpd.shutdown()
        self._httpd.server_close()
        if self._thread is not None:
            self._thread.join(timeout=2.0)


def _compute_vision_flags(
    c1: CamStatus,
    c2: CamStatus,
    stream_active: bool,
) -> int:
    flags = VisionFlags.STREAM_ACTIVE if stream_active else VisionFlags.NONE
    if c1 == CamStatus.FAIL:
        flags |= VisionFlags.CAM_MAIN_ERR
    elif c1 == CamStatus.UNSTABLE:
        flags |= VisionFlags.CAM_MAIN_UNSTABLE
    if c2 == CamStatus.FAIL:
        flags |= VisionFlags.CAM_QR_ERR
    elif c2 == CamStatus.UNSTABLE:
        flags |= VisionFlags.CAM_QR_UNSTABLE
    return int(flags)


def run(argv: Optional[list[str]] = None) -> int:
    """Chạy đồng thời Camera 1 (C930e), Camera 2 (OV5647 QR), UART1 Health & Read-Only Stream."""
    parser = argparse.ArgumentParser(description="Robot Harvester Dual-Camera Vision & UART1 Health")
    parser.add_argument("--source", default=str(CAMERA_SOURCE), help="Camera 1 ('auto', index, hoặc /dev/video*)")
    parser.add_argument("--qr-source", default="auto", help="Nguồn Camera 2 QR ('auto' cho OV5647 CSI hoặc index USB)")
    parser.add_argument("--qr-manual-exposure", action="store_true", help="Tắt Auto Exposure cho Camera 2 QR")
    parser.add_argument("--qr-exposure-us", type=int, default=QR_CAMERA_EXPOSURE_US, help="ExposureTime (us) khi bật --qr-manual-exposure")
    parser.add_argument("--qr-gain", type=float, default=QR_CAMERA_ANALOGUE_GAIN, help="AnalogueGain cho Camera 2 khi bật --qr-manual-exposure")
    parser.add_argument("--qr-ev", type=float, default=QR_CAMERA_EV, help="Bù sáng EV cho Auto Exposure Camera 2")
    parser.add_argument("--no-qr", action="store_true", help="Tắt Camera 2 đọc QR")
    parser.add_argument("--uart-port", default=UART_DEFAULT_PORT, help="Cổng UART1 tới ESP32-S3 (mặc định /dev/serial0)")
    parser.add_argument("--no-uart", action="store_true", help="Tắt luồng gửi trạng thái UART1")
    parser.add_argument("--dict", default=APRILTAG_DICT_NAME, help="Họ mã AprilTag (mặc định DICT_APRILTAG_36h11)")
    parser.add_argument("--rotation", default=CAM_PORTRAIT_ROTATION, choices=VALID_ROTATIONS, help="Góc xoay Portrait")
    parser.add_argument("--port", type=int, default=STREAM_PORT, help="Cổng HTTP stream (mặc định 5000)")
    parser.add_argument("--focus", type=int, default=FIXED_FOCUS_VALUE, help="Giá trị focus_absolute cố định")
    parser.add_argument("--disable-auto-exposure", action="store_true", help="Khóa auto-exposure")
    parser.add_argument("--exposure", type=int, default=FIXED_EXPOSURE_VALUE, help="Giá trị exposure_time_absolute")
    parser.add_argument("--no-stream", action="store_true", help="Không mở HTTP server")
    parser.add_argument("--no-apriltag", action="store_true", help="Tắt overlay nhận diện AprilTag trên preview")
    parser.add_argument("--enable-fruit", action="store_true", help="Bật phân đoạn màu trái CIE Lab dự phòng trên preview")
    parser.add_argument("--no-fruit", action="store_true", help="Tắt phân đoạn trái CIE Lab trên preview")
    parser.add_argument("--enable-circle-verify", action="store_true", help="Bật xác nhận hình tròn trên ROI cạnh AprilTag")
    parser.add_argument("--no-circle-verify", action="store_true", help="Tắt xác nhận hình tròn trên ROI cạnh AprilTag")
    args = parser.parse_args(argv)

    source: Union[int, str] = int(args.source) if str(args.source).isdigit() else args.source
    enable_stream = ENABLE_STREAM and not args.no_stream
    enable_apriltag = ENABLE_APRILTAG_PREVIEW and not args.no_apriltag
    enable_fruit = (ENABLE_FRUIT_PREVIEW or args.enable_fruit) and not args.no_fruit
    enable_circle_verify = (ENABLE_CIRCLE_VERIFY_PREVIEW or args.enable_circle_verify) and not args.no_circle_verify

    stop_event = threading.Event()

    def _handle_signal(_signum, _frame) -> None:
        stop_event.set()

    signal.signal(signal.SIGINT, _handle_signal)
    signal.signal(signal.SIGTERM, _handle_signal)

    started_at = time.monotonic()
    state_lock = threading.Lock()
    cam1_state: dict[str, Any] = {
        "cap": None,
        "status": CamStatus.INIT,
        "fps": 0.0,
        "mean_luma": 0.0,
        "exposure_mode": "auto",
        "consecutive_fails": 0,
        "last_error": None,
    }

    detector = (
        _get_preview_detector(dict_name=args.dict, portrait_rotation=args.rotation)
        if enable_apriltag
        else None
    )
    fusion_engine = (
        _get_fusion_engine(dict_name=args.dict, portrait_rotation=args.rotation, detector=detector)
        if (enable_apriltag and enable_fruit)
        else None
    )

    qr_buffer = FrameBuffer()
    uart_reporter: Optional[UartHealthReporter] = None
    qr_worker = None

    def _on_qr_status(_new_status: CamStatus) -> None:
        if uart_reporter is not None:
            uart_reporter.notify_state_change()

    if not args.no_qr:
        from qr_camera import QrCameraWorker

        qr_worker = QrCameraWorker(
            source=args.qr_source,
            exposure_us=args.qr_exposure_us,
            auto_exposure=not args.qr_manual_exposure,
            analogue_gain=args.qr_gain,
            ev=args.qr_ev,
            frame_buffer=qr_buffer,
            jpeg_quality=JPEG_QUALITY,
            on_status_change=_on_qr_status,
        )

    def _get_cam2_status_dict() -> dict[str, Any]:
        if qr_worker is not None:
            return qr_worker.get_status()
        return {
            "status": "FAIL",
            "status_code": int(CamStatus.FAIL),
            "fps": 0.0,
            "mean_luma": 0.0,
            "exposure_mode": "disabled",
            "consecutive_fails": 0,
            "qr_tree_id": 0,
            "last_text": None,
            "active_count": 0,
            "detections": [],
            "last_seen_age_s": None,
            "source": "disabled",
            "backend": "none",
            "last_error": "Camera 2 đã bị tắt qua --no-qr.",
        }

    def _build_vision_health() -> VisionHealthPayload:
        with state_lock:
            c1 = cam1_state["status"]
            fps1 = float(cam1_state["fps"])
        with _TELEMETRY_LOCK:
            tag_cnt = int(_LATEST_TELEMETRY.get("count", 0))
        qr_info = _get_cam2_status_dict()
        c2 = CamStatus(int(qr_info["status_code"]))
        fps2 = float(qr_info["fps"])
        qr_tree_id = int(qr_info.get("qr_tree_id", 0))
        flags = _compute_vision_flags(c1, c2, enable_stream)

        if c1 == CamStatus.FAIL or c2 == CamStatus.FAIL:
            fsm = FsmState.FAULT
        elif c1 == CamStatus.OK and c2 == CamStatus.OK:
            fsm = FsmState.READY
        else:
            fsm = FsmState.BOOT

        return VisionHealthPayload(
            cam_main_status=int(c1),
            cam_qr_status=int(c2),
            cam_main_fps_x10=min(65535, max(0, int(round(fps1 * 10.0)))),
            cam_qr_fps_x10=min(65535, max(0, int(round(fps2 * 10.0)))),
            tag_count=min(255, max(0, tag_cnt)),
            qr_tree_id=min(255, max(0, qr_tree_id)),
            fsm_state=int(fsm),
            vision_flags=flags,
            uptime_s=min(65535, max(0, int(time.monotonic() - started_at))),
        )

    def _build_full_status() -> dict[str, Any]:
        health = _build_vision_health()
        with state_lock:
            c1_status = cam1_state["status"]
            c1_fps = round(float(cam1_state["fps"]), 2)
            c1_fails = int(cam1_state["consecutive_fails"])
            c1_err = cam1_state["last_error"]
        with _TELEMETRY_LOCK:
            ap_info = dict(_LATEST_TELEMETRY)
            tg_info = dict(_LATEST_TARGETS_TELEMETRY)
        qr_info = _get_cam2_status_dict()

        if uart_reporter is not None:
            uart_info = uart_reporter.get_status()
        else:
            uart_info = {
                "pyserial_available": False,
                "port": args.uart_port,
                "baudrate": UART_BAUDRATE,
                "port_open": False,
                "esp32_connected": False,
                "uart_ever_connected": False,
                "tx_count": 0,
                "rx_count": 0,
                "esp_telemetry": None,
                "last_error": "UART1 đã bị tắt qua --no-uart.",
            }

        return {
            "read_only": True,
            "uptime_s": health.uptime_s,
            "frame_quality": tg_info.get("frame_quality"),
            "targets_count": int(tg_info.get("count", 0)),
            "fused_count": int(tg_info.get("fused_count", 0)),
            "fruit_only_count": int(tg_info.get("fruit_only_count", 0)),
            "cam_main": {
                "status": c1_status.name,
                "status_code": int(c1_status),
                "fps": c1_fps,
                "consecutive_fails": c1_fails,
                "tag_count": int(ap_info.get("count", 0)),
                "targets_count": int(tg_info.get("count", 0)),
                "fused_count": int(tg_info.get("fused_count", 0)),
                "fruit_only_count": int(tg_info.get("fruit_only_count", 0)),
                "frame_quality": tg_info.get("frame_quality"),
                "resolution": ap_info.get("resolution", [0, 0]),
                "rotation": args.rotation,
                "source": str(source),
                "last_error": c1_err,
            },
            "cam_qr": qr_info,
            "uart": uart_info,
            "vision_health": asdict(health),
        }

    if not args.no_uart:
        uart_reporter = UartHealthReporter(
            port=args.uart_port,
            baudrate=UART_BAUDRATE,
            health_provider=_build_vision_health,
            health_interval_s=UART_HEALTH_INTERVAL_S,
        )
        uart_reporter.start()

    if qr_worker is not None:
        qr_worker.start()

    server: Optional[MJPEGStreamServer] = None
    if enable_stream:
        server = MJPEGStreamServer(
            host=STREAM_HOST,
            port=args.port,
            detector=detector,
            qr_buffer=qr_buffer,
            state_provider=_build_full_status,
            qr_provider=_get_cam2_status_dict,
            cap_provider=lambda: cam1_state["cap"],
            fusion_engine=fusion_engine,
            uart_reporter=uart_reporter,
        )
        server.start()
    else:
        print("[STREAM] Đã tắt web server để tối ưu CPU/RAM.", flush=True)

    encode_params = [int(cv2.IMWRITE_JPEG_QUALITY), int(JPEG_QUALITY)]
    last_open_attempt = 0.0
    last_placeholder_push = 0.0
    last_warn_time = 0.0
    prev_time = time.monotonic()
    frame_idx = 0

    def _set_cam1_status(new_status: CamStatus) -> None:
        changed = False
        with state_lock:
            if new_status != cam1_state["status"]:
                cam1_state["status"] = new_status
                changed = True
        if changed and uart_reporter is not None:
            uart_reporter.notify_state_change()

    def _push_cam1_placeholder(detail: str) -> None:
        if server is None:
            return
        ph = make_status_placeholder_frame(
            title="CAM1 C930e: NOT DETECTED",
            detail=detail,
            width=FRAME_WIDTH,
            height=FRAME_HEIGHT,
        )
        ok_enc, encoded = cv2.imencode(".jpg", ph, encode_params)
        if ok_enc:
            server.buffer.update(encoded.tobytes())

    def _release_cam1() -> None:
        with state_lock:
            cap_obj = cam1_state["cap"]
            cam1_state["cap"] = None
        if cap_obj is not None:
            try:
                cap_obj.release()
            except Exception:
                pass

    try:
        while not stop_event.is_set():
            now = time.monotonic()
            cap_obj = cam1_state["cap"]

            if cap_obj is None:
                if (now - last_open_attempt) >= CAM_RECONNECT_INTERVAL_S or last_open_attempt == 0.0:
                    last_open_attempt = now
                    try:
                        new_cap = open_camera(
                            source=source,
                            fixed_focus=args.focus,
                            disable_auto_exposure=args.disable_auto_exposure,
                            fixed_exposure=args.exposure,
                        )
                        with state_lock:
                            cam1_state["cap"] = new_cap
                            cam1_state["consecutive_fails"] = 0
                            cam1_state["fps"] = 0.0
                            cam1_state["last_error"] = None
                        prev_time = time.monotonic()
                        cap_obj = new_cap
                    except Exception as exc:
                        with state_lock:
                            cam1_state["consecutive_fails"] += 1
                            cam1_state["last_error"] = str(exc)
                            fails = cam1_state["consecutive_fails"]
                        new_status = evaluate_camera_health(
                            opened=False,
                            consecutive_fails=fails,
                            ema_fps=0.0,
                            min_stable_fps=CAM_MAIN_MIN_STABLE_FPS,
                            max_consecutive_fails=CAM_MAX_CONSECUTIVE_FAILS,
                            started_at=started_at,
                            now=now,
                        )
                        _set_cam1_status(new_status)
                        if (now - last_warn_time) >= 3.0:
                            print(f"[CAM1] Chưa mở được camera ({exc}), thử lại sau 3.0s...", file=sys.stderr, flush=True)
                            last_warn_time = now

                if cap_obj is None:
                    if (now - last_placeholder_push) >= 0.5:
                        last_placeholder_push = now
                        _push_cam1_placeholder(cam1_state["last_error"] or "Đang chờ Logitech C930e...")
                    stop_event.wait(timeout=0.1)
                    continue

            with _CAP_LOCK:
                ok, frame = cap_obj.read()
            now = time.monotonic()

            if not ok or frame is None:
                with state_lock:
                    cam1_state["consecutive_fails"] += 1
                    fails = cam1_state["consecutive_fails"]
                    ema = float(cam1_state["fps"])
                    cam1_state["last_error"] = "Đọc khung hình C930e thất bại."
                new_status = evaluate_camera_health(
                    opened=True,
                    consecutive_fails=fails,
                    ema_fps=ema,
                    min_stable_fps=CAM_MAIN_MIN_STABLE_FPS,
                    max_consecutive_fails=CAM_MAX_CONSECUTIVE_FAILS,
                    started_at=started_at,
                    now=now,
                )
                _set_cam1_status(new_status)
                if fails >= CAM_MAX_CONSECUTIVE_FAILS:
                    _release_cam1()
                    _push_cam1_placeholder("Mất khung hình C930e quá 10 lần liên tiếp.")
                    print("[CAM1] Mất kết nối quá 10 lần, sẽ tự mở lại sau 3.0s...", file=sys.stderr, flush=True)
                else:
                    if (now - last_warn_time) >= 2.0:
                        print("[CANH BAO] Đọc khung hình thất bại từ Camera 1, đang thử lại...", file=sys.stderr, flush=True)
                        last_warn_time = now
                    stop_event.wait(timeout=0.05)
                continue

            dt = now - prev_time
            prev_time = now
            with state_lock:
                cam1_state["consecutive_fails"] = 0
                cam1_state["last_error"] = None
                if dt > 0:
                    inst_fps = 1.0 / dt
                    prev_ema = float(cam1_state["fps"])
                    cam1_state["fps"] = inst_fps if prev_ema == 0.0 else (0.9 * prev_ema + 0.1 * inst_fps)
                ema = float(cam1_state["fps"])

            new_status = evaluate_camera_health(
                opened=True,
                consecutive_fails=0,
                ema_fps=ema,
                min_stable_fps=CAM_MAIN_MIN_STABLE_FPS,
                max_consecutive_fails=CAM_MAX_CONSECUTIVE_FAILS,
                started_at=started_at,
                now=now,
            )
            _set_cam1_status(new_status)

            frame_idx += 1
            processed = process_frame(
                frame,
                fps=ema,
                detector=detector,
                portrait_rotation=args.rotation,
                enable_apriltag=enable_apriltag,
                enable_fruit=enable_fruit,
                fusion_engine=fusion_engine,
                fruit_scale=FRUIT_PREVIEW_DOWNSCALE,
                enable_circle_verify=enable_circle_verify,
                compute_quality=(frame_idx % 10 == 1),
            )

            if server is not None and server.buffer.has_clients:
                ok_enc, encoded = cv2.imencode(".jpg", processed, encode_params)
                if ok_enc:
                    server.buffer.update(encoded.tobytes())
    except KeyboardInterrupt:
        pass
    finally:
        _release_cam1()
        if qr_worker is not None:
            qr_worker.stop()
        if uart_reporter is not None:
            uart_reporter.stop()
        if server is not None:
            server.stop()
        print("[EXIT] Đã giải phóng 2 camera, UART1 và đóng stream server an toàn.", flush=True)

    return 0


if __name__ == "__main__":
    raise SystemExit(run())
