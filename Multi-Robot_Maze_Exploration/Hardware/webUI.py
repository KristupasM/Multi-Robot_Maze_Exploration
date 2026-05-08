from __future__ import annotations
import http.server
import json
import urllib.parse
from typing import Dict
from config import GRID_N, HTTP_HOST, HTTP_PORT, ROBOT_IDS

INDEX_HTML = r"""
<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8" />
  <meta name="viewport" content="width=device-width, initial-scale=1" />
  <title>Frontier Controller</title>
  <style>
    * { box-sizing: border-box; }
    body {
      margin: 0;
      font-family: sans-serif;
      background: white;
      color: #111;
    }
    .wrap {
      display: grid;
      grid-template-columns: 320px 1fr;
      gap: 16px;
      padding: 16px;
      min-height: 100vh;
    }
    .panel { padding: 8px 0; }
    .row { display: flex; gap: 10px; align-items: flex-end; margin-bottom: 10px; }
    .field { display: flex; flex-direction: column; gap: 3px; font-size: 13px; }
    .field label { font-size: 12px; color: #555; }
    input, select {
      border: 1px solid #bbb;
      border-radius: 4px;
      padding: 6px 8px;
      font: inherit;
      background: white;
      width: 70px;
    }
    select { width: 90px; }
    .robot-section { margin-bottom: 10px; }
    .robot-label { font-size: 13px; font-weight: bold; margin-bottom: 4px; }
    .actions { display: flex; gap: 8px; margin-top: 12px; }
    button {
      border: 1px solid #555;
      border-radius: 4px;
      padding: 8px 18px;
      font: inherit;
      font-size: 13px;
      background: #555;
      color: white;
      cursor: pointer;
    }
    button:hover { background: #444; }
    .inactive { opacity: 0.35; }
    .mapPanel { padding: 8px; }
    canvas {
      width: min(90vmin, 920px);
      height: min(90vmin, 920px);
      background: white;
      display: block;
    }
    #message { font-size: 12px; color: #555; margin-top: 8px; }
  </style>
</head>
<body>
  <div class="wrap">
    <div class="panel">
      <div class="row">
        <div class="field">
          <label>Robots</label>
          <select id="robotCount">
            <option value="1">1</option>
            <option value="2">2</option>
            <option value="3" selected>3</option>
          </select>
        </div>
        <div class="field">
          <label>Mode</label>
          <select id="runMode">
            <option value="step" selected>Step</option>
            <option value="continuous">Continuous</option>
          </select>
        </div>
        <div class="field">
          <label>Grid size</label>
          <input id="gridSize" type="number" value="16" min="2" max="64" />
        </div>
      </div>

      <div id="robotControls"></div>

      <div class="actions">
        <button id="startBtn">Start</button>
        <button id="stepBtn">Step</button>
        <button id="stopBtn">Stop</button>
      </div>
      <div id="message"></div>
    </div>

    <div class="mapPanel">
      <canvas id="mapCanvas" width="920" height="920"></canvas>
    </div>
  </div>

<script>
const ROBOT_IDS = [1,2,3];
const robotControls = document.getElementById('robotControls');
for (const rid of ROBOT_IDS) {
  const sec = document.createElement('div');
  sec.className = 'robot-section';
  sec.id = `card-${rid}`;
  sec.innerHTML = `
    <div class="robot-label">Robot ${rid}</div>
    <div class="row">
      <div class="field"><label>Row</label><input id="row-${rid}" type="number" value="0" min="0" /></div>
      <div class="field"><label>Col</label><input id="col-${rid}" type="number" value="0" min="0" /></div>
      <div class="field"><label>Heading</label>
        <select id="heading-${rid}">
          <option value="0">N</option>
          <option value="1">E</option>
          <option value="2">S</option>
          <option value="3">W</option>
        </select>
      </div>
    </div>
  `;
  robotControls.appendChild(sec);
}

const messageEl = document.getElementById('message');
const robotCountEl = document.getElementById('robotCount');
const canvas = document.getElementById('mapCanvas');
const ctx = canvas.getContext('2d');
let latest = null;

function updateRobotCountVisuals() {
  const count = Number(robotCountEl.value || 1);
  for (const rid of ROBOT_IDS) {
    const sec = document.getElementById(`card-${rid}`);
    if (!sec) continue;
    sec.classList.toggle('inactive', rid > count);
  }
}
robotCountEl.addEventListener('change', updateRobotCountVisuals);
updateRobotCountVisuals();

function postJson(path, payload) {
  return fetch(path, {
    method: 'POST',
    headers: {'Content-Type': 'application/json'},
    body: JSON.stringify(payload || {})
  }).then(r => r.json());
}

function robotColor(robotId, selfId=null) {
  if (String(robotId) === String(selfId)) return [255,92,92];
  const palette = [
    [92,160,255],
    [255,173,66],
    [156,115,255],
    [255,140,187],
  ];
  let sum = 0;
  for (const ch of String(robotId)) sum += ch.charCodeAt(0);
  return palette[sum % palette.length];
}

function pack(rgb) {
  return `rgb(${rgb[0]}, ${rgb[1]}, ${rgb[2]})`;
}

function lerpColor(a, b, t) {
  return [0,1,2].map(i => Math.round(a[i] + (b[i] - a[i]) * t));
}

function visitColor(visits, style) {
  const low = style?.visit_low || [230,245,255];
  const high = style?.visit_high || [122,207,255];
  const vmax = Math.max(1, style?.visit_max || 8);
  const t = Math.max(0, Math.min(1, visits / vmax));
  return pack(lerpColor(low, high, t));
}

function displayRow(rr, grid) {
  return Math.max(0, grid - 1 - rr);
}

function headingVector(h) {
  const m = {
    0: [0, -1],
    1: [1, 0],
    2: [0, 1],
    3: [-1, 0],
  };
  return m[(h|0) % 4] || [0, -1];
}

function edgeKey(rr, cc, side, grid) {
  const delta = {0:[1,0],1:[0,1],2:[-1,0],3:[0,-1]};
  const [dr, dc] = delta[side] || [0,0];
  let nr = rr + dr, nc = cc + dc;
  if (0 <= nr && nr < grid && 0 <= nc && nc < grid) {
    if ((nr < rr) || (nr === rr && nc < cc)) {
      return `${nr},${nc},${rr},${cc}`;
    }
    return `${rr},${cc},${nr},${nc}`;
  }
  return `${rr},${cc},edge,${side}`;
}

function wallSegmentCoords(rr, cc, side, offsetX, offsetY, cellPx, grid) {
  const x = offsetX + cc * cellPx;
  const y = offsetY + displayRow(rr, grid) * cellPx;
  const left = x, right = x + cellPx, top = y, bottom = y + cellPx;
  if (side === 0) return [left, top, right, top];
  if (side === 1) return [right, top, right, bottom];
  if (side === 2) return [left, bottom, right, bottom];
  if (side === 3) return [left, top, left, bottom];
  return null;
}

function drawWallSegment(x1, y1, x2, y2, thickness) {
  if (thickness <= 1 || (x1 === x2 && y1 === y2)) {
    ctx.beginPath();
    ctx.moveTo(x1, y1);
    ctx.lineTo(x2, y2);
    ctx.stroke();
    return;
  }
  const half = Math.max(0, Math.floor(thickness / 2));
  if (x1 === x2) {
    for (let dx = -half; dx <= half; dx++) {
      ctx.beginPath();
      ctx.moveTo(x1 + dx, y1);
      ctx.lineTo(x2 + dx, y2);
      ctx.stroke();
    }
  } else if (y1 === y2) {
    for (let dy = -half; dy <= half; dy++) {
      ctx.beginPath();
      ctx.moveTo(x1, y1 + dy);
      ctx.lineTo(x2, y2 + dy);
      ctx.stroke();
    }
  } else {
    ctx.beginPath();
    ctx.moveTo(x1, y1);
    ctx.lineTo(x2, y2);
    ctx.stroke();
  }
}

function drawMap(data) {
  latest = data;
  const cells = data.cells || [];
  const robots = data.robots || [];
  const grid = data.grid || 16;
  const width = canvas.width;
  const height = canvas.height;
  const cellPx = Math.max(1, Math.floor(Math.min(width, height) / grid));
  const gridPx = cellPx * grid;
  const offsetX = Math.max(0, Math.floor((width - gridPx) / 2));
  const offsetY = Math.max(0, Math.floor((height - gridPx) / 2));

  ctx.clearRect(0, 0, width, height);
  ctx.fillStyle = 'rgb(255,255,255)';
  ctx.fillRect(0, 0, width, height);

  for (let rr = 0; rr < Math.min(grid, cells.length); rr++) {
    const row = cells[rr];
    if (!Array.isArray(row)) continue;
    for (let cc = 0; cc < Math.min(grid, row.length); cc++) {
      const cell = row[cc] || {};
      if (!cell.visited) continue;
      ctx.fillStyle = visitColor(Number(cell.visits || 1), data.style);
      const x = offsetX + cc * cellPx;
      const y = offsetY + displayRow(rr, grid) * cellPx;
      ctx.fillRect(x, y, cellPx, cellPx);
    }
  }

  ctx.strokeStyle = 'rgb(205,205,205)';
  ctx.lineWidth = 1;
  for (let rr = 0; rr <= grid; rr++) {
    const y = offsetY + rr * cellPx;
    ctx.beginPath();
    ctx.moveTo(offsetX, y);
    ctx.lineTo(offsetX + gridPx, y);
    ctx.stroke();
  }
  for (let cc = 0; cc <= grid; cc++) {
    const x = offsetX + cc * cellPx;
    ctx.beginPath();
    ctx.moveTo(x, offsetY);
    ctx.lineTo(x, offsetY + gridPx);
    ctx.stroke();
  }

  const wallThickness = Math.max(1, Math.floor(cellPx / 10));

  ctx.strokeStyle = 'rgb(0,0,0)';
  ctx.lineWidth = Math.max(2, wallThickness);
  ctx.strokeRect(offsetX, offsetY, gridPx, gridPx);

  ctx.lineWidth = 1;
  const drawnEdges = new Set();
  for (let rr = 0; rr < Math.min(grid, cells.length); rr++) {
    const row = cells[rr];
    if (!Array.isArray(row)) continue;
    for (let cc = 0; cc < Math.min(grid, row.length); cc++) {
      const cell = row[cc] || {};
      const walls = cell.walls || [-1,-1,-1,-1];
      for (let side = 0; side < 4; side++) {
        if (walls[side] !== 1) continue;
        const key = edgeKey(rr, cc, side, grid);
        if (drawnEdges.has(key)) continue;
        drawnEdges.add(key);
        const seg = wallSegmentCoords(rr, cc, side, offsetX, offsetY, cellPx, grid);
        if (!seg) continue;
        drawWallSegment(seg[0], seg[1], seg[2], seg[3], wallThickness);
      }
    }
  }

  for (const meta of robots) {
    if (!meta.enabled || !meta.connected) continue;
    const cell = meta.cell || [0, 0];
    const rr = Number(cell[0]);
    const cc = Number(cell[1]);
    if (!(0 <= rr && rr < grid && 0 <= cc && cc < grid)) continue;
    const cx = offsetX + Math.round(cc * cellPx + cellPx * 0.5);
    const cy = offsetY + Math.round(displayRow(rr, grid) * cellPx + cellPx * 0.5);
    const size = Math.max(4, Math.round(cellPx * 0.42));
    const half = Math.floor(size / 2);
    const color = robotColor(meta.id);

    // Draw square body
    ctx.fillStyle = pack(color);
    ctx.fillRect(cx - half, cy - half, size, size);
    ctx.strokeStyle = 'rgb(25,25,25)';
    ctx.lineWidth = 1;
    ctx.strokeRect(cx - half, cy - half, size, size);

    // Draw small arrow inside the square pointing in heading direction
    const heading = Number(meta.heading || 0) % 4;
    const [dx, dy] = headingVector(heading);
    const angle = Math.atan2(dy, dx);
    const arrowLen = Math.max(2, Math.round(half * 0.8));
    const arrowWing = Math.max(1, Math.round(arrowLen * 0.45));

    ctx.save();
    ctx.translate(cx, cy);
    ctx.rotate(angle);
    ctx.beginPath();
    ctx.moveTo(arrowLen, 0);
    ctx.lineTo(-arrowLen * 0.5, -arrowWing);
    ctx.lineTo(-arrowLen * 0.5, arrowWing);
    ctx.closePath();
    ctx.fillStyle = pack(color);
    ctx.strokeStyle = 'rgb(20,20,20)';
    ctx.lineWidth = 1;
    ctx.fill();
    ctx.stroke();
    ctx.restore();
  }
}

async function refresh() {
  try {
    const r = await fetch('/api/status');
    const data = await r.json();
    drawMap(data);
  } catch (err) {
    messageEl.textContent = 'Refresh failed: ' + err;
  }
}

async function startRun() {
  const robotCount = Number(document.getElementById('robotCount').value || 1);
  const robots = ROBOT_IDS.map(id => ({
    id,
    row: Number(document.getElementById(`row-${id}`).value || 0),
    col: Number(document.getElementById(`col-${id}`).value || 0),
    heading: Number(document.getElementById(`heading-${id}`).value || 0),
  }));
  const grid = Number(document.getElementById('gridSize').value || 16);
  const mode = document.getElementById('runMode').value || 'step';
  const result = await postJson('/api/start', {grid, robot_count: robotCount, mode, robots});
  messageEl.textContent = result.ok ? `Controller started in ${mode} mode.` : ('Start failed: ' + (result.error || 'unknown error'));
  await refresh();
}

async function stopRun() {
  const result = await postJson('/api/stop', {});
  messageEl.textContent = result.ok ? 'Stopped.' : ('Stop failed: ' + (result.error || 'unknown error'));
  await refresh();
}

async function stepRun() {
  const result = await postJson('/api/step', {});
  messageEl.textContent = result.ok ? '' : ('Step failed: ' + (result.error || 'unknown error'));
  await refresh();
}

document.getElementById('startBtn').addEventListener('click', startRun);
document.getElementById('stopBtn').addEventListener('click', stopRun);
document.getElementById('stepBtn').addEventListener('click', stepRun);
setInterval(refresh, 250);
refresh();
</script>
</body>
</html>
"""


class ControllerHandler(http.server.BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        return

    def _sendJson(self, code: int, obj: Dict):
        body = json.dumps(obj).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Access-Control-Allow-Origin", "*")
        self.end_headers()
        self.wfile.write(body)

    def do_OPTIONS(self):
        self.send_response(204)
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")
        self.end_headers()

    def do_GET(self):
        parsed = urllib.parse.urlparse(self.path)
        if parsed.path in ("/", "/index.html"):
            body = INDEX_HTML.encode("utf-8")
            self.send_response(200)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        if parsed.path == "/api/status":
            self._sendJson(200, self.server.controller.snapshot())
            return
        self._sendJson(404, {"error": "not found"})

    def do_POST(self):
        parsed = urllib.parse.urlparse(self.path)
        length = int(self.headers.get("Content-Length", 0))
        raw = self.rfile.read(length) if length else b"{}"
        try:
            payload = json.loads(raw)
        except Exception:
            payload = {}

        if parsed.path == "/api/start":
            try:
                grid = int(payload.get("grid", GRID_N))
                if grid != self.server.controller.gridN:
                    self.server.controller.gridN = grid
                    self.server.controller.map = MazeMap(grid)
                start_cfg: Dict[int, Dict] = {}
                for entry in payload.get("robots", []):
                    rid = int(entry.get("id"))
                    if rid not in ROBOT_IDS:
                        continue
                    start_cfg[rid] = {
                        "row": int(entry.get("row", 0)),
                        "col": int(entry.get("col", 0)),
                        "heading": int(entry.get("heading", 0)) % 4,
                    }
                robot_count = int(payload.get("robot_count", 1))
                mode = str(payload.get("mode", "step")).lower()
                self.server.controller.resetRun(start_cfg, robot_count=robot_count, step_mode=(mode != "continuous"))
                self._sendJson(200, {"ok": True})
            except Exception as e:
                self._sendJson(400, {"ok": False, "error": str(e)})
            return

        if parsed.path == "/api/stop":
            self.server.controller.stopRun()
            self._sendJson(200, {"ok": True})
            return

        if parsed.path == "/api/step":
            self._sendJson(200, self.server.controller.allowOneStep())
            return

        self._sendJson(404, {"error": "not found"})


def httpServer(controller):
    srv = http.server.ThreadingHTTPServer((HTTP_HOST, HTTP_PORT), ControllerHandler)
    srv.controller = controller
    print(f"[HTTP] UI on http://localhost:{HTTP_PORT}")
    srv.serve_forever()
