"use strict";

const COLOR_HEX = { black: "#111111", brown: "#8b4513", red: "#e02020" };
const STATE_RU = { serviceable: "Исправен", worn: "Износ", defective: "Дефект" };
const STATE_LABEL = {
  idle: "ожидание", takeoff: "взлёт", scan: "обзор сверху", inspect: "осмотр опор",
  return: "возврат", landing: "посадка", done: "завершено", stopped: "остановлено",
  killed: "kill switch", error: "ошибка", offline: "нет связи",
};

const $ = (id) => document.getElementById(id);
const canvas = $("map");
const ctx = canvas.getContext("2d");

let world = null;      // {world, markers, marker_size, world_mtime}
let last = null;       // последний /api/state
let view = null;       // преобразование мир -> экран

// ---------------------------------------------------------------- сеть
async function getJSON(url) {
  const r = await fetch(url, { cache: "no-store" });
  return r.json();
}
async function post(cmd) {
  try {
    const r = await fetch("/api/" + cmd, { method: "POST" });
    const j = await r.json();
    if (!j.ok) showNotice("Команда «" + cmd + "» не выполнена: " + j.message);
    else hideNotice();
  } catch (e) {
    showNotice("Нет связи с веб-сервером: " + e);
  }
  poll();
}
function showNotice(t) { const n = $("notice"); n.textContent = t; n.classList.remove("hidden"); }
function hideNotice() { $("notice").classList.add("hidden"); }

$("btnStart").onclick = () => post("start");
$("btnStop").onclick = () => post("stop");
$("btnKill").onclick = () => post("kill");

async function loadWorld() {
  try { world = await getJSON("/api/world"); } catch (e) { /* повторим позже */ }
}

async function poll() {
  try {
    last = await getJSON("/api/state");
    render();
  } catch (e) {
    last = null;
    renderOffline();
  }
}

// ---------------------------------------------------------------- верхняя панель
function fmtTime(s) {
  s = Math.max(0, Math.round(s));
  return String(Math.floor(s / 60)).padStart(2, "0") + ":" + String(s % 60).padStart(2, "0");
}

function renderOffline() {
  const b = $("stateBadge");
  b.textContent = "нет связи"; b.className = "badge offline";
  $("stateMsg").textContent = "веб-сервер недоступен";
  for (const id of ["btnStart", "btnStop", "btnKill"]) $(id).disabled = true;
}

function renderHeader() {
  const st = last.status || {};
  const connected = last.connected;
  let state = connected ? (st.state || "idle") : "offline";
  const b = $("stateBadge");
  b.textContent = STATE_LABEL[state] || state;
  b.className = "badge " + state;
  $("stateMsg").textContent = connected ? (st.message || "") :
    "нода обследования (survey_node.py) не запущена или нет связи с ROS";
  $("elapsed").textContent = connected && st.elapsed ? "⏱ " + fmtTime(st.elapsed) : "";
  const running = !!st.running;
  $("btnStart").disabled = !connected || running;       // во время миссии «Старт» недоступен
  $("btnStop").disabled = !connected || !running;
  $("btnKill").disabled = !connected || !running;
  $("lastCmd").textContent = last.last_cmd ? "Последняя команда — " + last.last_cmd : "";
}

// ---------------------------------------------------------------- таблица
function towersFromRows(rows) {
  const by = {};
  for (const r of rows) {
    (by[r.tower_id] = by[r.tower_id] || { id: r.tower_id, x: r.x, y: r.y, ins: {} }).ins[r.number] = r;
  }
  return Object.values(by).sort((a, b) => a.id - b.id);
}

function renderTable() {
  const rows = (last.insulators || []).slice().sort((a, b) => a.tower_id - b.tower_id || a.number - b.number);
  const tb = document.querySelector("#insTable tbody");
  tb.innerHTML = "";
  let prev = null;
  for (const r of rows) {
    const tr = document.createElement("tr");
    if (r.tower_id !== prev) tr.className = "towerStart";
    const first = r.tower_id !== prev;
    prev = r.tower_id;
    tr.innerHTML =
      `<td>${first ? "Опора " + r.tower_id : ""}</td>` +
      `<td>${first ? r.x.toFixed(2) + "; " + r.y.toFixed(2) : ""}</td>` +
      `<td><b>${r.number}</b></td>` +
      `<td><span class="dotc" style="background:${COLOR_HEX[r.color] || "#999"}"></span>${colorRu(r.color)}</td>` +
      `<td><span class="pill ${r.state}">${r.state_ru || STATE_RU[r.state] || r.state}</span></td>`;
    tb.appendChild(tr);
  }
  $("emptyMsg").style.display = rows.length ? "none" : "block";
  document.getElementById("insTable").style.display = rows.length ? "table" : "none";
  const n = { serviceable: 0, worn: 0, defective: 0 };
  rows.forEach((r) => { if (n[r.state] !== undefined) n[r.state]++; });
  const towers = new Set(rows.map((r) => r.tower_id)).size;
  $("summary").textContent = `Опор: ${towers} · изоляторов: ${rows.length} · ` +
    `Исправен: ${n.serviceable} · Износ: ${n.worn} · Дефект: ${n.defective}`;
}
function colorRu(c) { return { black: "чёрный", brown: "коричневый", red: "красный" }[c] || c; }

// ---------------------------------------------------------------- карта
function computeView() {
  let x0 = -1, x1 = 13, y0 = -6, y1 = 6;
  if (world && world.markers && world.markers.length) {
    const xs = world.markers.map((m) => m.x), ys = world.markers.map((m) => m.y);
    x0 = Math.min(...xs) - 0.7; x1 = Math.max(...xs) + 0.7;
    y0 = Math.min(...ys) - 0.7; y1 = Math.max(...ys) + 0.7;
  }
  const W = canvas.width, H = canvas.height, pad = 8;
  const s = Math.min((W - 2 * pad) / (x1 - x0), (H - 2 * pad) / (y1 - y0));
  const ox = (W - s * (x1 - x0)) / 2, oy = (H - s * (y1 - y0)) / 2;
  view = {
    s,
    X: (x) => ox + (x - x0) * s,
    Y: (y) => H - oy - (y - y0) * s,    // ось Y вверх
  };
}

function drawMap() {
  computeView();
  const { s, X, Y } = view;
  ctx.clearRect(0, 0, canvas.width, canvas.height);
  ctx.fillStyle = "#fbfcfd";
  ctx.fillRect(0, 0, canvas.width, canvas.height);

  // --- карта ArUco
  if (world && world.markers) {
    const half = (world.marker_size || 0.36) / 2;
    ctx.lineWidth = 1;
    for (const m of world.markers) {
      ctx.fillStyle = "#dfe4ec";
      ctx.strokeStyle = "#b9c2d0";
      ctx.fillRect(X(m.x - half), Y(m.y + half), 2 * half * s, 2 * half * s);
      ctx.strokeRect(X(m.x - half), Y(m.y + half), 2 * half * s, 2 * half * s);
      if (s > 28) {
        ctx.fillStyle = "#7d8aa0";
        ctx.font = Math.max(8, Math.round(s * 0.14)) + "px sans-serif";
        ctx.textAlign = "center";
        ctx.textBaseline = "middle";
        ctx.fillText(String(m.id), X(m.x), Y(m.y));
      }
    }
  }

  // --- схема проводов из описания мира
  if (world && world.world) {
    ctx.save();
    ctx.setLineDash([6, 4]);
    ctx.strokeStyle = "#6a7c99";
    ctx.lineWidth = 1.6;
    for (const sp of world.world.spans || []) {
      for (const w of sp.wires) {
        ctx.beginPath();
        ctx.moveTo(X(w.start[0]), Y(w.start[1]));
        ctx.lineTo(X(w.end[0]), Y(w.end[1]));
        ctx.stroke();
      }
    }
    ctx.restore();
  }

  // --- оси и начало координат
  arrow(X(0), Y(0), X(1.2), Y(0), "#d32f2f", "X");
  arrow(X(0), Y(0), X(0), Y(1.2), "#2e7d32", "Y");
  ctx.fillStyle = "#222";
  ctx.beginPath(); ctx.arc(X(0), Y(0), 4, 0, 7); ctx.fill();
  ctx.font = "bold 12px sans-serif"; ctx.textAlign = "left"; ctx.textBaseline = "top";
  ctx.fillText("O (0, 0) — старт", X(0) + 7, Y(0) + 5);

  const st = last ? last.status || {} : {};

  // --- кандидаты опор (найдены сверху, ещё не осмотрены)
  for (const c of st.candidates || []) {
    ctx.strokeStyle = "#1565ff"; ctx.setLineDash([3, 3]); ctx.lineWidth = 1.5;
    ctx.beginPath(); ctx.arc(X(c.x), Y(c.y), 0.45 * s, 0, 7); ctx.stroke(); ctx.setLineDash([]);
  }
  // --- найденные «точки»
  for (const d of st.dots || []) {
    ctx.fillStyle = COLOR_HEX[d.color] || "#999";
    ctx.globalAlpha = 0.55;
    ctx.beginPath(); ctx.arc(X(d.x), Y(d.y), 0.05 * s, 0, 7); ctx.fill();
    ctx.globalAlpha = 1;
  }

  // --- обнаруженные опоры
  const rows = last ? last.insulators || [] : [];
  const byId = {};
  for (const t of st.towers || []) byId[t.id] = t;
  const fromRows = towersFromRows(rows);
  for (const t of fromRows) { byId[t.id] = Object.assign({}, byId[t.id] || {}, { id: t.id, x: t.x, y: t.y, ins: t.ins }); }
  for (const t of Object.values(byId)) drawTower(t);

  // --- траектория и дрон
  const tr = last ? last.trail || [] : [];
  if (tr.length > 1) {
    ctx.strokeStyle = "#ff7043"; ctx.lineWidth = 2; ctx.setLineDash([]);
    ctx.beginPath(); ctx.moveTo(X(tr[0][0]), Y(tr[0][1]));
    for (const p of tr) ctx.lineTo(X(p[0]), Y(p[1]));
    ctx.stroke();
  }
  if (st.drone) drawDrone(st.drone);
}

function arrow(x0, y0, x1, y1, color, label) {
  ctx.strokeStyle = color; ctx.fillStyle = color; ctx.lineWidth = 2.5;
  ctx.beginPath(); ctx.moveTo(x0, y0); ctx.lineTo(x1, y1); ctx.stroke();
  const a = Math.atan2(y1 - y0, x1 - x0);
  ctx.beginPath();
  ctx.moveTo(x1, y1);
  ctx.lineTo(x1 - 9 * Math.cos(a - 0.4), y1 - 9 * Math.sin(a - 0.4));
  ctx.lineTo(x1 - 9 * Math.cos(a + 0.4), y1 - 9 * Math.sin(a + 0.4));
  ctx.fill();
  ctx.font = "bold 13px sans-serif"; ctx.textAlign = "center"; ctx.textBaseline = "middle";
  ctx.fillText(label, x1 + 11 * Math.cos(a), y1 + 11 * Math.sin(a));
}

function drawTower(t) {
  const { s, X, Y } = view;
  const f = t.face || [1, 0];                // нормаль лицевой стороны (из статуса ноды)
  const a = [-f[1], f[0]];                   // ось траверсы (локальная Y опоры)
  const hw = 0.3;
  // корпус 0.6 x 0.6
  const corners = [[hw, hw], [-hw, hw], [-hw, -hw], [hw, -hw]].map(([lx, ly]) => [
    t.x + f[0] * lx + a[0] * ly, t.y + f[1] * lx + a[1] * ly]);
  ctx.beginPath();
  corners.forEach((c, i) => (i ? ctx.lineTo(X(c[0]), Y(c[1])) : ctx.moveTo(X(c[0]), Y(c[1]))));
  ctx.closePath();
  ctx.fillStyle = "#c9d1dc"; ctx.fill();
  ctx.strokeStyle = "#5b6678"; ctx.lineWidth = 1.5; ctx.stroke();
  // траверса
  ctx.strokeStyle = "#5b6678"; ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(X(t.x - a[0] * 0.6), Y(t.y - a[1] * 0.6));
  ctx.lineTo(X(t.x + a[0] * 0.6), Y(t.y + a[1] * 0.6));
  ctx.stroke();
  // лицевая сторона (табличка)
  ctx.strokeStyle = "#1565ff"; ctx.lineWidth = 5;
  ctx.beginPath();
  ctx.moveTo(X(t.x + f[0] * 0.34 + a[0] * 0.1), Y(t.y + f[1] * 0.34 + a[1] * 0.1));
  ctx.lineTo(X(t.x + f[0] * 0.34 - a[0] * 0.1), Y(t.y + f[1] * 0.34 - a[1] * 0.1));
  ctx.stroke();
  // изоляторы: верхний ярус (1,2) ближе к краю, нижний (4,3) — чуть к опоре
  const slots = { 1: [+1, 0.10], 2: [-1, 0.10], 3: [-1, -0.10], 4: [+1, -0.10] };
  for (const n of [1, 2, 3, 4]) {
    const [sg, off] = slots[n];
    const px = t.x + a[0] * 0.6 * sg + f[0] * off;
    const py = t.y + a[1] * 0.6 * sg + f[1] * off;
    const r = t.ins && t.ins[n];
    const rad = Math.max(8, 0.1 * s);
    ctx.beginPath(); ctx.arc(X(px), Y(py), rad, 0, 7);
    ctx.fillStyle = r ? COLOR_HEX[r.color] || "#999" : "#ffffff";
    ctx.fill();
    ctx.strokeStyle = "#fff"; ctx.lineWidth = 2; ctx.stroke();
    ctx.strokeStyle = "#333"; ctx.lineWidth = 1; ctx.stroke();
    ctx.fillStyle = r ? "#fff" : "#333";
    ctx.font = "bold " + Math.round(rad * 1.1) + "px sans-serif";
    ctx.textAlign = "center"; ctx.textBaseline = "middle";
    ctx.fillText(String(n), X(px), Y(py) + 1);
  }
  // подпись
  ctx.fillStyle = "#1c2430"; ctx.font = "bold 13px sans-serif"; ctx.textAlign = "left"; ctx.textBaseline = "bottom";
  ctx.fillText("Опора " + t.id, X(t.x) + 0.38 * s, Y(t.y) - 0.38 * s);
  ctx.font = "11px sans-serif";
  ctx.fillText("(" + t.x.toFixed(2) + "; " + t.y.toFixed(2) + ")", X(t.x) + 0.38 * s, Y(t.y) - 0.38 * s + 14);
}

function drawDrone(d) {
  const { s, X, Y } = view;
  const cx = X(d.x), cy = Y(d.y), a = -d.yaw;   // экранный угол (Y вниз)
  ctx.save();
  ctx.translate(cx, cy); ctx.rotate(a);
  ctx.fillStyle = "#ff5722"; ctx.strokeStyle = "#fff"; ctx.lineWidth = 2;
  ctx.beginPath(); ctx.moveTo(14, 0); ctx.lineTo(-9, 8); ctx.lineTo(-5, 0); ctx.lineTo(-9, -8); ctx.closePath();
  ctx.fill(); ctx.stroke();
  ctx.restore();
  ctx.fillStyle = "#222"; ctx.font = "11px sans-serif"; ctx.textAlign = "left"; ctx.textBaseline = "top";
  ctx.fillText("z=" + (d.z || 0).toFixed(1) + " м", cx + 12, cy + 8);
}

// ---------------------------------------------------------------- цикл
function render() {
  if (!last) return renderOffline();
  renderHeader();
  renderTable();
  drawMap();
}

loadWorld().then(() => { poll(); setInterval(poll, 500); setInterval(loadWorld, 5000); });
