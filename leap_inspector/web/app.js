"use strict";

const STATE_LABELS = {
  idle: "ожидание",
  starting: "запуск",
  waiting: "ожидание локализации",
  takeoff: "взлёт",
  survey: "обследование",
  return: "возврат",
  landing: "посадка",
  done: "готово",
  finished: "завершено",
  error: "ошибка",
};

const STATE_NAMES = {
  ok: "исправен",
  wear: "износ",
  defect: "дефект",
  unknown: "неизвестно",
};

const STATE_COLORS = {
  ok: "#39d98a",
  wear: "#f5c542",
  defect: "#ff5c5c",
  unknown: "#7f92a7",
};

const INSULATOR_COLORS = {
  black: "#1f2933",
  brown: "#8a4b24",
  red: "#d64545",
};

const COLOR_NAMES = {
  black: "чёрный",
  brown: "коричневый",
  red: "красный",
};

const ESCAPE_MAP = {
  "&": "&amp;",
  "<": "&lt;",
  ">": "&gt;",
  '"': "&quot;",
  "'": "&#39;",
};

const el = (id) => document.getElementById(id);
const escapeHtml = (value) =>
  String(value ?? "").replace(/[&<>"']/g, (character) => ESCAPE_MAP[character]);

let config = null;
let latest = null;
let cameraTopic = "front_camera";
let busy = false;
let logLines = [];

function setLog(text) {
  const time = new Date().toLocaleTimeString("ru-RU");
  const line = `[${time}] ${text}`;
  if (logLines[0] === line) {
    return;
  }
  logLines.unshift(line);
  logLines = logLines.slice(0, 6);
  el("log").textContent = logLines.join("\n");
}

function chipClass(state) {
  if (["starting", "takeoff", "survey", "return", "landing"].includes(state)) {
    return "chip-run";
  }
  if (["done", "finished"].includes(state)) {
    return "chip-ok";
  }
  if (state === "error") {
    return "chip-error";
  }
  return "chip-idle";
}

function stateName(state) {
  return STATE_NAMES[state] || STATE_NAMES.unknown;
}

async function loadConfig() {
  try {
    config = await (await fetch("/api/config")).json();
  } catch (error) {
    setLog(`Не удалось загрузить описание мира: ${error}`);
    config = null;
    return;
  }
  if (config.error) {
    setLog(config.error);
    el("map-empty").hidden = false;
  } else {
    el("map-empty").hidden = true;
  }
  if (config.map && config.layout) {
    const [xmin, ymin, xmax, ymax] = config.layout.bounds;
    el("map-info").textContent =
      `${(xmax - xmin).toFixed(0)} × ${(ymax - ymin).toFixed(0)} м · ` +
      `${config.map.markers.length} маркеров`;
  }
}

async function action(path, label) {
  if (busy) {
    return;
  }
  busy = true;
  updateButtons(latest);
  try {
    const response = await fetch(path, { method: "POST" });
    const data = await response.json();
    setLog(`${label}: ${data.message || (data.ok ? "готово" : "ошибка")}`);
  } catch (error) {
    setLog(`${label}: ошибка связи (${error})`);
  } finally {
    busy = false;
    await poll();
  }
}

function updateButtons(state) {
  const running = Boolean(state && state.running);
  el("btn-start").disabled = running || busy;
  el("btn-stop").disabled = !running || busy;
  el("btn-kill").disabled = !running || busy;
}

function update(state) {
  latest = state;
  const chip = el("state-chip");
  chip.textContent = STATE_LABELS[state.state] || state.state || "—";
  chip.className = `chip ${chipClass(state.state)}`;

  const drone = state.drone;
  const fcu = state.fcu || {};
  const fcuText = fcu.mode
    ? `${fcu.armed ? "armed" : "disarmed"}, ${fcu.mode}`
    : "";
  el("state-detail").textContent = drone
    ? `дрон: ${drone.x.toFixed(2)}, ${drone.y.toFixed(2)} · ${drone.z.toFixed(2)} м` +
      (fcuText ? ` · ${fcuText}` : "")
    : `нет локализации${fcuText ? ` · ${fcuText}` : ""}`;

  updateButtons(state);
  el("counters").textContent = `${state.insulators.length} / 12`;
  renderTable(state.insulators);
  renderMap(state);
}

function renderTable(rows) {
  const tbody = el("insulator-table").querySelector("tbody");
  if (!rows || rows.length === 0) {
    tbody.innerHTML =
      '<tr><td colspan="7" class="muted">Пока нет данных</td></tr>';
    return;
  }
  tbody.innerHTML = rows
    .map((row) => {
      const color = INSULATOR_COLORS[row.color] || "#7f92a7";
      const stateClass = `state-${STATE_NAMES[row.state] ? row.state : "unknown"}`;
      return `
        <tr>
          <td class="mono">${escapeHtml(row.tower_id)}</td>
          <td class="mono">${Number(row.x).toFixed(2)}</td>
          <td class="mono">${Number(row.y).toFixed(2)}</td>
          <td class="mono">${row.number}</td>
          <td><span class="dot" style="background:${color}"></span>${
            COLOR_NAMES[row.color] || escapeHtml(row.color)
          }</td>
          <td><span class="pill ${stateClass}">${stateName(row.state)}</span></td>
          <td class="mono">${Math.round((Number(row.confidence) || 0) * 100)}%</td>
        </tr>`;
    })
    .join("");
}

function renderMap(state) {
  const canvas = el("map");
  const context = canvas.getContext("2d");
  const width = canvas.width;
  const height = canvas.height;

  context.clearRect(0, 0, width, height);
  context.fillStyle = "#070b10";
  context.fillRect(0, 0, width, height);

  if (!config || !config.layout || !config.map) {
    el("map-empty").hidden = false;
    return;
  }
  el("map-empty").hidden = true;

  const [xmin, ymin, xmax, ymax] = config.layout.bounds;
  const pad = 52;
  const spanX = Math.max(0.001, xmax - xmin);
  const spanY = Math.max(0.001, ymax - ymin);
  const scale = Math.min((width - 2 * pad) / spanX, (height - 2 * pad) / spanY);
  const fieldWidth = spanX * scale;
  const fieldHeight = spanY * scale;
  const offsetX = (width - fieldWidth) / 2;
  const offsetY = (height - fieldHeight) / 2;

  const X = (x) => offsetX + (x - xmin) * scale;
  const Y = (y) => height - offsetY - (y - ymin) * scale;

  // Сетка 1 м.
  context.lineWidth = 1;
  context.strokeStyle = "rgba(96, 130, 168, 0.14)";
  for (let gridX = Math.ceil(xmin); gridX <= xmax; gridX += 1) {
    context.beginPath();
    context.moveTo(X(gridX), Y(ymin));
    context.lineTo(X(gridX), Y(ymax));
    context.stroke();
  }
  for (let gridY = Math.ceil(ymin); gridY <= ymax; gridY += 1) {
    context.beginPath();
    context.moveTo(X(xmin), Y(gridY));
    context.lineTo(X(xmax), Y(gridY));
    context.stroke();
  }

  // Рамка поля маркеров.
  context.strokeStyle = "rgba(76, 194, 255, 0.28)";
  context.strokeRect(offsetX, offsetY, fieldWidth, fieldHeight);

  // Оси координат.
  context.lineWidth = 1.2;
  context.strokeStyle = "rgba(255, 130, 130, 0.55)";
  if (ymin <= 0 && ymax >= 0) {
    context.beginPath();
    context.moveTo(X(xmin), Y(0));
    context.lineTo(X(xmax), Y(0));
    context.stroke();
  }
  if (xmin <= 0 && xmax >= 0) {
    context.beginPath();
    context.moveTo(X(0), Y(ymin));
    context.lineTo(X(0), Y(ymax));
    context.stroke();
  }

  // Маркеры ArUco.
  context.fillStyle = "rgba(88, 196, 255, 0.07)";
  context.strokeStyle = "rgba(88, 196, 255, 0.3)";
  context.lineWidth = 1;
  for (const marker of config.map.markers) {
    const px = X(marker.x);
    const py = Y(marker.y);
    context.fillRect(px - 4, py - 4, 8, 8);
    context.strokeRect(px - 4, py - 4, 8, 8);
  }

  // Провода.
  context.strokeStyle = "rgba(184, 204, 224, 0.55)";
  context.lineWidth = 1.4;
  for (const span of config.layout.spans) {
    for (const wire of span.wires) {
      context.beginPath();
      wire.points.forEach(([x, y], index) => {
        if (index === 0) {
          context.moveTo(X(x), Y(y));
        } else {
          context.lineTo(X(x), Y(y));
        }
      });
      context.stroke();
    }
  }

  // Точка старта.
  const startVisible =
    0 >= xmin && 0 <= xmax && 0 >= ymin && 0 <= ymax;
  if (startVisible) {
    context.strokeStyle = "#39d98a";
    context.lineWidth = 2;
    context.beginPath();
    context.arc(X(0), Y(0), 7, 0, Math.PI * 2);
    context.stroke();
    context.fillStyle = "#39d98a";
    context.font = "11px 'JetBrains Mono', monospace";
    context.textAlign = "left";
    context.fillText("старт", X(0) + 10, Y(0) + 16);
  }

  // Обнаруженные опоры и изоляторы.
  const towers = new Map();
  for (const row of state.insulators || []) {
    if (!towers.has(row.tower_id)) {
      towers.set(row.tower_id, { x: row.x, y: row.y, items: [] });
    }
    towers.get(row.tower_id).items.push(row);
  }

  context.font = "12px 'JetBrains Mono', monospace";
  for (const [towerId, tower] of towers) {
    const px = X(tower.x);
    const py = Y(tower.y);

    context.strokeStyle = "#6fd0ff";
    context.lineWidth = 1.8;
    context.beginPath();
    context.arc(px, py, 8, 0, Math.PI * 2);
    context.stroke();
    context.beginPath();
    context.moveTo(px - 13, py);
    context.lineTo(px - 8, py);
    context.moveTo(px + 8, py);
    context.lineTo(px + 13, py);
    context.moveTo(px, py - 13);
    context.lineTo(px, py - 8);
    context.moveTo(px, py + 8);
    context.lineTo(px, py + 13);
    context.stroke();

    context.fillStyle = "#cfe6f5";
    context.textAlign = "center";
    context.fillText(towerId, px, py - 18);

    const onRight = px < width * 0.72;
    const textX = onRight ? px + 18 : px - 18;
    const items = [...tower.items].sort((a, b) => a.number - b.number);
    let textY = py + 20;
    if (textY + items.length * 15 > height - 8) {
      textY = Math.max(24, py - 12 - items.length * 15);
    }

    context.textAlign = onRight ? "left" : "right";
    for (const item of items) {
      const color = STATE_COLORS[item.state] || STATE_COLORS.unknown;
      context.fillStyle = color;
      context.fillRect(onRight ? textX : textX - 8, textY - 8, 8, 8);
      context.fillStyle = "#9fb3c8";
      const label = `${item.number} · ${stateName(item.state)}`;
      context.fillText(label, onRight ? textX + 12 : textX - 12, textY);
      textY += 15;
    }
  }
  context.textAlign = "left";

  // Дрон.
  if (state.drone) {
    const px = X(state.drone.x);
    const py = Y(state.drone.y);
    context.save();
    context.translate(px, py);
    context.rotate(-state.drone.yaw);
    context.fillStyle = "#ffd166";
    context.beginPath();
    context.moveTo(12, 0);
    context.lineTo(-7, -7);
    context.lineTo(-3, 0);
    context.lineTo(-7, 7);
    context.closePath();
    context.fill();
    context.restore();
    context.strokeStyle = "rgba(255, 209, 102, 0.35)";
    context.lineWidth = 1.5;
    context.beginPath();
    context.arc(px, py, 16, 0, Math.PI * 2);
    context.stroke();
  }

  // Масштабная линейка.
  context.strokeStyle = "rgba(207, 230, 245, 0.7)";
  context.lineWidth = 2;
  context.beginPath();
  context.moveTo(20, height - 20);
  context.lineTo(20 + scale, height - 20);
  context.stroke();
  context.fillStyle = "rgba(207, 230, 245, 0.8)";
  context.font = "11px 'JetBrains Mono', monospace";
  context.textAlign = "left";
  context.fillText("1 м", 20, height - 26);
}

async function poll() {
  try {
    const state = await (await fetch("/api/state")).json();
    update(state);
  } catch (error) {
    setLog("Нет связи с веб-сервером");
  }
}

function updateCamera() {
  const image = el("camera-stream");
  const hint = el("camera-hint");
  image.onload = () => {
    image.style.display = "block";
    hint.hidden = true;
  };
  image.onerror = () => {
    image.style.display = "none";
    hint.hidden = false;
  };
  image.src =
    `http://${location.hostname}:8081/stream?topic=/${cameraTopic}/camera/image_raw` +
    `&t=${Date.now()}`;
}

el("btn-start").addEventListener("click", () => action("/api/start", "Старт"));
el("btn-stop").addEventListener("click", () => action("/api/stop", "Стоп"));
el("btn-kill").addEventListener("click", () => action("/api/kill", "Kill switch"));
el("camera-select").addEventListener("change", (event) => {
  cameraTopic = event.target.value;
  updateCamera();
});

async function init() {
  await loadConfig();
  updateCamera();
  await poll();
  setInterval(poll, 500);
  setInterval(loadConfig, 5000);
}

init();
