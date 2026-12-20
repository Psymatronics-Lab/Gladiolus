"use strict";
// Gladiolus live view. Talks to live.py over one WebSocket:
//   binary: [1, cam, jpeg...] image | [2, channels, rate u16, int16 pcm...] audio |
//           [3, 0,0,0, n u32, xyz float32*3n, rgb u8*3n] SLAM map
//   text:   JSON {type: hello | status | pose | slam}

const $ = (id) => document.getElementById(id);
const WS_IMAGE = 1, WS_AUDIO = 2, WS_MAP = 3;

// ------------------------------------------------------------ 3D helpers ----
const vsub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const vadd = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const vscale = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const vdot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const vcross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const vnorm = (a) => { const n = Math.hypot(a[0], a[1], a[2]) || 1; return [a[0] / n, a[1] / n, a[2] / n]; };
const mulMV = (m, v) => [  // m: row-major 9 array
  m[0] * v[0] + m[1] * v[1] + m[2] * v[2],
  m[3] * v[0] + m[4] * v[1] + m[5] * v[2],
  m[6] * v[0] + m[7] * v[1] + m[8] * v[2]];
const mulMM = (a, b) => {
  const r = new Array(9);
  for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++)
    r[i * 3 + j] = a[i * 3] * b[j] + a[i * 3 + 1] * b[3 + j] + a[i * 3 + 2] * b[6 + j];
  return r;
};
const transpose = (m) => [m[0], m[3], m[6], m[1], m[4], m[7], m[2], m[5], m[8]];
function quatToMat(q) {
  let [w, x, y, z] = q; const n = Math.hypot(w, x, y, z) || 1; w /= n; x /= n; y /= n; z /= n;
  return [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
          2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
          2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)];
}

// Orbit camera around a target, z up. Drag = orbit, shift/right-drag = pan, wheel = zoom.
class View3D {
  constructor(canvas, { az = -2.2, el = 0.45, dist = 5, fov = 50 } = {}) {
    this.canvas = canvas;
    this.ctx = canvas.getContext("2d");
    this.home = { az, el, dist };
    this.az = az; this.el = el; this.dist = dist; this.target = [0, 0, 0];
    this.fov = fov * Math.PI / 180;
    this.dirty = true;
    this.userMoved = 0;
    this.userZoomed = false;
    let drag = null;
    canvas.addEventListener("contextmenu", (e) => e.preventDefault());
    canvas.addEventListener("pointerdown", (e) => {
      drag = { x: e.clientX, y: e.clientY, pan: e.shiftKey || e.button === 2 };
      canvas.setPointerCapture(e.pointerId); canvas.style.cursor = "grabbing";
    });
    canvas.addEventListener("pointerup", () => { drag = null; canvas.style.cursor = "grab"; });
    canvas.addEventListener("pointermove", (e) => {
      if (!drag) return;
      const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
      drag.x = e.clientX; drag.y = e.clientY;
      if (drag.pan) {
        const { r, u } = this.basis();
        const s = this.dist * 0.0015;
        this.target = vadd(this.target, vadd(vscale(r, -dx * s), vscale(u, dy * s)));
        this.userMoved = performance.now();
      } else {
        this.az -= dx * 0.008;
        this.el = Math.max(-1.5, Math.min(1.5, this.el + dy * 0.008));
      }
      this.dirty = true;
    });
    canvas.addEventListener("wheel", (e) => {
      e.preventDefault();
      this.dist = Math.max(0.05, this.dist * Math.exp(e.deltaY * 0.001));
      this.userZoomed = true;
      this.dirty = true;
    }, { passive: false });
    canvas.addEventListener("dblclick", () => this.reset());
  }
  reset() { Object.assign(this, this.home); this.target = [0, 0, 0]; this.userZoomed = false; this.dirty = true; }
  basis() {
    const ce = Math.cos(this.el);
    const back = [ce * Math.cos(this.az), ce * Math.sin(this.az), Math.sin(this.el)];
    const eye = vadd(this.target, vscale(back, this.dist));
    const f = vscale(back, -1);
    let r = vcross(f, [0, 0, 1]);
    if (Math.hypot(...r) < 1e-6) r = [1, 0, 0];
    r = vnorm(r);
    const u = vcross(r, f);
    return { eye, f, r, u };
  }
  begin() {
    const c = this.canvas, dpr = window.devicePixelRatio || 1;
    const w = Math.round(c.clientWidth * dpr), h = Math.round(c.clientHeight * dpr);
    if (c.width !== w || c.height !== h) { c.width = w; c.height = h; }
    this.W = w; this.H = h; this.dpr = dpr;
    this.focal = h / (2 * Math.tan(this.fov / 2));
    this.B = this.basis();
    this.ctx.setTransform(1, 0, 0, 1, 0, 0);
    this.ctx.fillStyle = "#0b0e12";
    this.ctx.fillRect(0, 0, w, h);
  }
  project(p) {  // -> [sx, sy, depth] or null when behind the eye
    const d = vsub(p, this.B.eye);
    const z = vdot(d, this.B.f);
    if (z < 0.01) return null;
    return [this.W / 2 + this.focal * vdot(d, this.B.r) / z, this.H / 2 - this.focal * vdot(d, this.B.u) / z, z];
  }
  line(a, b, color, width = 1, dash = null) {
    const pa = this.project(a), pb = this.project(b);
    if (!pa || !pb) return;
    const ctx = this.ctx;
    ctx.strokeStyle = color; ctx.lineWidth = width * this.dpr; ctx.setLineDash(dash ? dash.map((v) => v * this.dpr) : []);
    ctx.beginPath(); ctx.moveTo(pa[0], pa[1]); ctx.lineTo(pb[0], pb[1]); ctx.stroke();
  }
  polyline(pts, color, width = 1, dash = null) {
    const ctx = this.ctx;
    ctx.strokeStyle = color; ctx.lineWidth = width * this.dpr; ctx.setLineDash(dash ? dash.map((v) => v * this.dpr) : []);
    ctx.beginPath();
    let pen = false;
    for (const p of pts) {
      const s = this.project(p);
      if (!s) { pen = false; continue; }
      if (pen) ctx.lineTo(s[0], s[1]); else ctx.moveTo(s[0], s[1]);
      pen = true;
    }
    ctx.stroke(); ctx.setLineDash([]);
  }
  grid(z, step, n, color) {
    const cx = Math.round(this.target[0] / step) * step, cy = Math.round(this.target[1] / step) * step;
    for (let i = -n; i <= n; i++) {
      this.line([cx + i * step, cy - n * step, z], [cx + i * step, cy + n * step, z], color);
      this.line([cx - n * step, cy + i * step, z], [cx + n * step, cy + i * step, z], color);
    }
  }
}

// -------------------------------------------------------------- headset ----
// Body frame: x right, y forward, z up.
const HEAD = (() => {
  const v = [];
  const box = (x0, x1, y0, y1, z0, z1) => {
    const b = v.length;
    for (const x of [x0, x1]) for (const y of [y0, y1]) for (const z of [z0, z1]) v.push([x, y, z]);
    // vertex index = b + 4*ix + 2*iy + iz
    const q = (a, c, d, e) => [b + a, b + c, b + d, b + e];
    return [q(0, 1, 3, 2), q(4, 6, 7, 5), q(0, 4, 5, 1), q(2, 3, 7, 6), q(0, 2, 6, 4), q(1, 5, 7, 3)];
  };
  const faces = [];
  for (const f of box(-0.8, 0.8, -1.0, 1.0, -0.9, 0.9)) faces.push({ f, c: [120, 130, 145] });
  // ears: triangular prisms on top
  for (const s of [-1, 1]) {
    const b = v.length;
    v.push([s * 0.25, -0.25, 0.9], [s * 0.8, -0.25, 0.9], [s * 0.6, -0.25, 1.75],
           [s * 0.25, 0.25, 0.9], [s * 0.8, 0.25, 0.9], [s * 0.6, 0.25, 1.75]);
    faces.push({ f: [b, b + 1, b + 2], c: [235, 150, 170] }, { f: [b + 3, b + 5, b + 4], c: [235, 150, 170] },
               { f: [b, b + 2, b + 5, b + 3], c: [220, 140, 160] }, { f: [b + 1, b + 4, b + 5, b + 2], c: [220, 140, 160] });
  }
  // nose: a pyramid pointing forward (+y)
  const n = v.length;
  v.push([-0.25, 1.0, -0.15], [0.25, 1.0, -0.15], [0.25, 1.0, 0.25], [-0.25, 1.0, 0.25], [0, 1.6, 0.05]);
  faces.push({ f: [n, n + 1, n + 4], c: [90, 166, 240] }, { f: [n + 1, n + 2, n + 4], c: [90, 166, 240] },
             { f: [n + 2, n + 3, n + 4], c: [90, 166, 240] }, { f: [n + 3, n, n + 4], c: [90, 166, 240] });
  return { v, faces };
})();

function drawHeadset(view, R) {
  view.begin();
  view.grid(-1.8, 0.5, 6, "#1d232b");
  const L = 1.8;
  view.line([0, 0, -1.8], [L, 0, -1.8], "#a33", 2);
  view.line([0, 0, -1.8], [0, L, -1.8], "#3a3", 2);
  view.line([0, 0, -1.8], [0, 0, -1.8 + L], "#36c", 2);
  const verts = HEAD.v.map((p) => mulMV(R, p));
  const light = vnorm([0.4, -0.6, 0.8]);
  const polys = [];
  for (const { f, c } of HEAD.faces) {
    const ps = f.map((i) => verts[i]);
    const n = vnorm(vcross(vsub(ps[1], ps[0]), vsub(ps[2], ps[0])));
    const center = vscale(ps.reduce((a, b) => vadd(a, b), [0, 0, 0]), 1 / ps.length);
    if (vdot(n, vsub(view.B.eye, center)) <= 0) continue;  // back face
    const sp = ps.map((p) => view.project(p));
    if (sp.some((s) => !s)) continue;
    const shade = 0.45 + 0.55 * Math.max(0, vdot(n, light));
    polys.push({ sp, depth: vdot(vsub(center, view.B.eye), view.B.f), col: c.map((x) => Math.round(x * shade)) });
  }
  polys.sort((a, b) => b.depth - a.depth);
  const ctx = view.ctx;
  for (const p of polys) {
    ctx.fillStyle = `rgb(${p.col})`;
    ctx.strokeStyle = "rgba(0,0,0,.35)";
    ctx.lineWidth = view.dpr;
    ctx.beginPath();
    p.sp.forEach((s, i) => (i ? ctx.lineTo(s[0], s[1]) : ctx.moveTo(s[0], s[1])));
    ctx.closePath(); ctx.fill(); ctx.stroke();
  }
}

// ---------------------------------------------------------------- state ----
const state = {
  hello: null, pose: null, zeroR: null, slam: null, map: null,
  camFps: [[], []], imgSize: [[320, 240], [320, 240]],
};
const poseView = new View3D($("poseView"), { az: -2.0, el: 0.35, dist: 7 });
const slamView = new View3D($("slamView"), { az: -2.2, el: 0.6, dist: 6, fov: 55 });

// --------------------------------------------------------------- camera ----
async function showImage(cam, bytes) {
  const canvas = $(`cam${cam}`);
  if (!canvas) return;
  let bmp;
  try { bmp = await createImageBitmap(new Blob([bytes], { type: "image/jpeg" })); } catch { return; }
  if (canvas.width !== bmp.width || canvas.height !== bmp.height) {
    canvas.width = bmp.width; canvas.height = bmp.height;
  }
  state.imgSize[cam] = [bmp.width, bmp.height];
  const ctx = canvas.getContext("2d");
  ctx.drawImage(bmp, 0, 0);
  bmp.close();
  const s = state.slam;
  if (s && s.cam === cam && $("showFeats").checked && s.feats) {
    const sx = canvas.width / s.feats.w, sy = canvas.height / s.feats.h;
    for (const [u, v, k] of s.feats.pts) {
      ctx.fillStyle = k ? "#3fe08d" : "rgba(240,200,60,.8)";
      ctx.fillRect(u * sx - 1.5, v * sy - 1.5, 3, 3);
    }
  }
  const now = performance.now(), arr = state.camFps[cam];
  arr.push(now);
  while (arr.length && now - arr[0] > 2000) arr.shift();
  $(`fps${cam}`).textContent = `${(arr.length / 2).toFixed(1)} fps`;
}

// ---------------------------------------------------------------- audio ----
class AudioPlayer {
  constructor() { this.ctx = null; this.next = 0; }
  get on() { return this.ctx !== null; }
  async start() {
    this.ctx = new AudioContext();
    this.gain = this.ctx.createGain();
    this.gain.gain.value = parseFloat($("vol").value);
    this.gain.connect(this.ctx.destination);
    this.next = 0;
    await this.ctx.resume();
  }
  stop() { if (this.ctx) this.ctx.close(); this.ctx = null; }
  setVolume(v) { if (this.gain) this.gain.gain.value = v; }
  push(channels, rate, pcm) {
    const n = Math.floor(pcm.length / channels);
    const rms = new Array(channels).fill(0);
    for (let i = 0; i < n; i++) for (let c = 0; c < channels; c++) { const x = pcm[i * channels + c] / 32768; rms[c] += x * x; }
    const level = rms.map((v) => Math.sqrt(v / Math.max(n, 1)));
    $("meterL").style.width = `${Math.min(100, level[0] * 400)}%`;
    $("meterR").style.width = `${Math.min(100, (level[1] ?? level[0]) * 400)}%`;
    if (!this.ctx || n === 0) return;
    const buf = this.ctx.createBuffer(channels, n, rate);
    for (let c = 0; c < channels; c++) {
      const d = buf.getChannelData(c);
      for (let i = 0; i < n; i++) d[i] = pcm[i * channels + c] / 32768;
    }
    const src = this.ctx.createBufferSource();
    src.buffer = buf;
    src.connect(this.gain);
    const now = this.ctx.currentTime;
    if (this.next < now + 0.03 || this.next > now + 0.6) this.next = now + 0.15;  // (re)fill the jitter buffer
    src.start(this.next);
    this.next += n / rate;
    $("audioState").textContent = `${rate / 1000} kHz · buffer ${Math.round((this.next - now) * 1000)} ms`;
  }
}
const audio = new AudioPlayer();

// ----------------------------------------------------------------- pose ----
function onPose(p) {
  state.pose = p;
  const f = (v, d = 1) => (v === null || v === undefined ? "–" : v.toFixed(d));
  $("yaw").textContent = `${f(p.ypr[0])}°`;
  $("pitch").textContent = `${f(p.ypr[1])}°`;
  $("roll").textContent = `${f(p.ypr[2])}°`;
  const a = p.acc;
  $("accn").textContent = a.every((v) => v !== null) ? `${Math.hypot(...a).toFixed(2)} m/s²` : "–";
  $("gyro").textContent = p.gyro.every((v) => v !== null) ? `${Math.hypot(...p.gyro).toFixed(2)} rad/s` : "n/a (RVC)";
  poseView.dirty = true;
}

// ----------------------------------------------------------------- SLAM ----
function onSlam(s) {
  state.slam = s;
  const st = $("sState");
  st.textContent = s.state;
  st.style.color = s.state === "TRACKING" ? "var(--ok)" : (s.state === "LOST" || s.state === "ERROR") ? "var(--bad)" : "var(--warn)";
  $("sKf").textContent = s.keyframes;
  $("sPts").textContent = s.points;
  $("sInl").textContent = s.queued === undefined ? "–"
    : `${s.queued}/${s.target} keyframes${s.gpu_busy ? " · GPU busy" : ""}`;
  $("sSub").textContent = s.submaps === undefined ? "–" : `${s.submaps} · ${s.loops}`;
  $("sMs").textContent = s.submap_s ? `${s.submap_s} s` : "–";
  $("sResets").textContent = s.resets;
  const imu = s.imu || {};
  $("sImu").textContent = imu.status === "calibrated" ? `calibrated (fit ${imu.err_deg}°, ${imu.pairs} pairs)`
    : imu.status === "calibrating" ? `calibrating… (${imu.samples} keyframes; turn and nod the head)` : imu.status;
  if (s.error) $("sImu").textContent = s.error;
  $("slamCam").textContent = `· cam${s.cam}`;
  if ($("follow").checked && s.pose && performance.now() - slamView.userMoved > 3000) {
    slamView.target = slamView.target.map((t, i) => t + (s.pose.p[i] - t) * 0.3);
  }
  slamView.dirty = true;
}

function onMap(buf) {
  const dv = new DataView(buf);
  const n = dv.getUint32(4, true);
  state.map = { n, xyz: new Float32Array(buf, 8, 3 * n), rgb: new Uint8Array(buf, 8 + 12 * n, 3 * n) };
  // Map units are arbitrary, so fit the zoom to the map until the user zooms.
  if (!slamView.userZoomed && n > 20) {
    const d = [];
    const step = Math.max(1, Math.floor(n / 2000));
    for (let i = 0; i < n; i += step) {
      d.push(Math.hypot(state.map.xyz[3 * i] - slamView.target[0], state.map.xyz[3 * i + 1] - slamView.target[1],
                        state.map.xyz[3 * i + 2] - slamView.target[2]));
    }
    d.sort((a, b) => a - b);
    slamView.dist = Math.max(0.5, 2.2 * d[Math.floor(d.length * 0.8)]);
    slamView.home.dist = slamView.dist;
  }
  slamView.dirty = true;
}

function drawSlam() {
  const v = slamView, s = state.slam, m = state.map;
  v.begin();
  // grid at the median height of the map (≈ where the camera has been)
  let gz = 0;
  if (s && s.traj && s.traj.length) gz = s.traj[Math.floor(s.traj.length / 2)][2] - 1;
  const step = Math.pow(10, Math.round(Math.log10(v.dist / 8)));  // grid spacing to suit the zoom
  v.grid(gz, step, 10, "#1a2027");
  // map points straight into the pixel buffer
  if (m && m.n) {
    const ctx = v.ctx, img = ctx.getImageData(0, 0, v.W, v.H), px = img.data;
    const byHeight = $("colorHeight").checked;
    let zmin = Infinity, zmax = -Infinity;
    if (byHeight) for (let i = 0; i < m.n; i++) { const z = m.xyz[3 * i + 2]; if (z < zmin) zmin = z; if (z > zmax) zmax = z; }
    const size = v.dpr > 1.5 ? 2 : 1;
    for (let i = 0; i < m.n; i++) {
      const p = v.project([m.xyz[3 * i], m.xyz[3 * i + 1], m.xyz[3 * i + 2]]);
      if (!p) continue;
      const x = Math.round(p[0]), y = Math.round(p[1]);
      if (x < 0 || y < 0 || x >= v.W - size || y >= v.H - size) continue;
      let r = m.rgb[3 * i], g = m.rgb[3 * i + 1], b = m.rgb[3 * i + 2];
      if (byHeight) {
        const t = (m.xyz[3 * i + 2] - zmin) / Math.max(zmax - zmin, 1e-6);
        r = 60 + 195 * t; g = 120 + 80 * Math.sin(t * Math.PI); b = 255 - 195 * t;
      }
      for (let dy = 0; dy <= size; dy++) for (let dx = 0; dx <= size; dx++) {
        const o = ((y + dy) * v.W + x + dx) * 4;
        px[o] = r; px[o + 1] = g; px[o + 2] = b; px[o + 3] = 255;
      }
    }
    ctx.putImageData(img, 0, 0);
  }
  if (!s) return;
  if (s.traj && s.traj.length > 1) v.polyline(s.traj, "#3fb67d", 2);
  if (s.kfs) {
    v.ctx.fillStyle = "#5aa6f0";
    for (const k of s.kfs) { const p = v.project(k); if (p) v.ctx.fillRect(p[0] - 2 * v.dpr, p[1] - 2 * v.dpr, 4 * v.dpr, 4 * v.dpr); }
  }
  if (s.pred && s.pred.length > 1) v.polyline(s.pred, "#f0a040", 2, [6, 4]);
  if (s.pose) {
    // camera frustum: R's columns are the camera axes (x right, y down, z forward)
    const C = s.pose.p, R = s.pose.R, k = v.dist * 0.05;
    const corner = (x, y) => vadd(C, mulMV(R, [x * k, y * k * 0.75, k]));
    const cs = [corner(-0.6, -0.6), corner(0.6, -0.6), corner(0.6, 0.6), corner(-0.6, 0.6)];
    for (let i = 0; i < 4; i++) { v.line(C, cs[i], "#fff", 1.5); v.line(cs[i], cs[(i + 1) % 4], "#fff", 1.5); }
    v.line(cs[0], cs[1], "#e05c5c", 2.5);  // top edge of the image
  }
}

// ------------------------------------------------------------ websocket ----
let ws = null;
function connect() {
  ws = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/ws`);
  ws.binaryType = "arraybuffer";
  ws.onopen = () => {
    const c = $("conn"); c.textContent = "page connected"; c.className = "pill ok";
    if (audio.on) ws.send(JSON.stringify({ audio: true }));
  };
  ws.onclose = () => {
    const c = $("conn"); c.textContent = "page server offline – retrying"; c.className = "pill bad";
    setTimeout(connect, 2000);
  };
  ws.onmessage = (e) => {
    if (typeof e.data === "string") {
      const m = JSON.parse(e.data);
      if (m.type === "pose") onPose(m);
      else if (m.type === "slam") onSlam(m);
      else if (m.type === "status") onStatus(m);
      else if (m.type === "hello") state.hello = m;
      return;
    }
    const buf = e.data, u8 = new Uint8Array(buf);
    if (u8[0] === WS_IMAGE) showImage(u8[1], u8.subarray(2));
    else if (u8[0] === WS_AUDIO) {
      const rate = new DataView(buf).getUint16(2, true);
      audio.push(u8[1], rate, new Int16Array(buf, 4, (buf.byteLength - 4) >> 1));
    } else if (u8[0] === WS_MAP) onMap(buf);
  };
}

function onStatus(s) {
  const l = $("link");
  l.textContent = `link: ${s.link}`;
  l.className = "pill " + (s.link === "connected" || s.link === "replay" ? "ok" : s.link.startsWith("replay") ? "warn" : "bad");
  const r = s.rates;
  $("rates").textContent = `${s.source} · pose ${r.pose}/s · audio ${r.audio}/s · cam0 ${r.cam0}/s · cam1 ${r.cam1}/s`;
  const rec = $("rec");
  rec.hidden = !s.recording;
  if (s.recording) rec.title = s.recording;
}

// ------------------------------------------------------------- controls ----
$("audioBtn").onclick = async () => {
  const b = $("audioBtn");
  if (audio.on) {
    audio.stop();
    b.textContent = "▶ Play live audio"; b.classList.remove("on"); $("audioState").textContent = "";
    ws && ws.readyState === 1 && ws.send(JSON.stringify({ audio: false }));
  } else {
    await audio.start();
    b.textContent = "■ Stop audio"; b.classList.add("on");
    ws && ws.readyState === 1 && ws.send(JSON.stringify({ audio: true }));
  }
};
$("vol").oninput = (e) => audio.setVolume(parseFloat(e.target.value));
$("zero").onclick = () => {
  const b = $("zero");
  if (state.zeroR) { state.zeroR = null; b.classList.remove("on"); }
  else if (state.pose && state.pose.q.every((v) => v !== null)) { state.zeroR = quatToMat(state.pose.q); b.classList.add("on"); }
  poseView.dirty = true;
};
$("resetMap").onclick = () => ws && ws.readyState === 1 && ws.send(JSON.stringify({ cmd: "slam_reset" }));
$("topView").onclick = () => { slamView.el = 1.5; slamView.az = -Math.PI / 2; slamView.dirty = true; };
for (const id of ["colorHeight", "follow"]) $(id).onchange = () => { slamView.dirty = true; };

// -------------------------------------------------------------- drawing ----
function frame() {
  if (poseView.dirty) {
    poseView.dirty = false;
    let R = [1, 0, 0, 0, 1, 0, 0, 0, 1];
    const p = state.pose;
    if (p && p.q.every((v) => v !== null)) {
      R = quatToMat(p.q);
      if (state.zeroR) R = mulMM(transpose(state.zeroR), R);
    }
    drawHeadset(poseView, R);
  }
  if (slamView.dirty) { slamView.dirty = false; drawSlam(); }
  requestAnimationFrame(frame);
}
window.addEventListener("resize", () => { poseView.dirty = true; slamView.dirty = true; });
requestAnimationFrame(frame);
connect();
