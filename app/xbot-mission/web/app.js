"use strict";

// The page is a deadman, not an authority. It requests mission arming, keeps
// the Pico's heartbeat alive only while visible, and releases on every input
// loss. The firmware still owns the arm gate and the command timeout.

const TICK_MS = 50;
const POLL_MS = 250;
const TREND_SECONDS = 60;

const el = (id) => document.getElementById(id);
const ui = {
  login: el("login"),
  loginForm: el("login-form"),
  loginError: el("login-error"),
  password: el("password"),
  app: el("app"),
  robotName: el("robot-name"),
  version: el("version"),
  stateChip: el("state-chip"),
  linkChip: el("link-chip"),
  telemetryChip: el("telemetry-chip"),
  armChip: el("arm-chip"),
  stop: el("stop"),
  logout: el("logout"),
  arm: el("arm"),
  disarm: el("disarm"),
  rejection: el("rejection"),
  lease: el("lease"),
  throttle: el("throttle"),
  steer: el("steer"),
  state: el("state"),
  battery: el("battery"),
  forward: el("forward"),
  faults: el("faults"),
  pitch: el("pitch"),
  roll: el("roll"),
  wheelR: el("wheel-r"),
  wheelL: el("wheel-l"),
  age: el("age"),
  authConsole: el("auth-console"),
  authRadio: el("auth-radio"),
  authMission: el("auth-mission"),
  stick: el("stick"),
  horizon: el("horizon"),
  trend: el("trend"),
  events: el("events"),
  interfaces: el("interfaces"),
  netList: el("net-list"),
  netScan: el("net-scan"),
  netRefresh: el("net-refresh"),
  netSsid: el("net-ssid"),
  netPassword: el("net-password"),
  netConnect: el("net-connect"),
  netStatus: el("net-status"),
};

let snapshot = null;
let loggedIn = false;
let controlActive = false;
let tickInFlight = false;
let pollTimer = null;
let tickTimer = null;
let networkTimer = null;
let lastTelemetryAt = null;
const history = [];
const stick = { x: 0, y: 0, pointer: null };
const keys = new Set();

// ---------------------------------------------------------------- transport

async function api(path, options = {}) {
  const response = await fetch(path, {
    credentials: "same-origin",
    headers: options.body ? { "Content-Type": "application/json" } : undefined,
    ...options,
  });
  if (response.status === 401) {
    showLogin("Session expired; sign in again.");
    throw new Error("unauthorized");
  }
  if (response.status === 204) return null;
  const text = await response.text();
  const body = text ? JSON.parse(text) : null;
  if (!response.ok) {
    throw new Error(body && body.error ? body.error : `request failed (${response.status})`);
  }
  return body;
}

async function boot() {
  bindEvents();
  try {
    snapshot = await api("/api/state");
    enterApp();
  } catch (error) {
    if (error.message !== "unauthorized") showLogin("");
  }
}

function enterApp() {
  loggedIn = true;
  ui.login.classList.add("hidden");
  ui.app.classList.remove("hidden");
  clearInterval(pollTimer);
  clearInterval(tickTimer);
  pollTimer = setInterval(poll, POLL_MS);
  tickTimer = setInterval(sendTick, TICK_MS);
  clearInterval(networkTimer);
  networkTimer = setInterval(() => {
    if (document.visibilityState === "visible") refreshInterfaces();
  }, 20000);
  refreshInterfaces();
  poll();
}

function showLogin(message) {
  loggedIn = false;
  controlActive = false;
  clearInterval(pollTimer);
  clearInterval(tickTimer);
  clearInterval(networkTimer);
  ui.app.classList.add("hidden");
  ui.login.classList.remove("hidden");
  ui.loginError.textContent = message || "";
  ui.password.value = "";
}

async function poll() {
  if (!loggedIn) return;
  try {
    snapshot = await api("/api/state");
    render();
  } catch (error) {
    if (error.message !== "unauthorized") {
      ui.linkChip.textContent = "SERVER LOST";
      ui.linkChip.className = "chip bad";
    }
  }
}

async function sendTick() {
  if (!loggedIn || !controlActive || document.visibilityState !== "visible") return;
  // A slow request must not stack ticks: each one refreshes the lease, so a
  // backlog would keep authority alive after the page stopped producing input.
  if (tickInFlight) return;
  tickInFlight = true;
  try {
    await api("/api/tick", {
      method: "POST",
      body: JSON.stringify({ throttle: stick.y, steer: stick.x }),
    });
  } catch (error) {
    if (error.message === "unauthorized") return;
    controlActive = false;
    setRejection(error.message);
  } finally {
    tickInFlight = false;
  }
}

// ------------------------------------------------------------------ actions

async function arm() {
  try {
    snapshot = await api("/api/arm", { method: "POST" });
    controlActive = true;
    setRejection("");
    render();
  } catch (error) {
    if (error.message === "unauthorized") return;
    controlActive = false;
    setRejection(error.message);
    await poll();
  }
}

async function disarm() {
  controlActive = false;
  resetStick();
  try {
    snapshot = await api("/api/disarm", { method: "POST" });
    render();
  } catch (error) {
    if (error.message !== "unauthorized") setRejection(error.message);
  }
}

async function stop() {
  controlActive = false;
  resetStick();
  try {
    snapshot = await api("/api/stop", { method: "POST" });
    render();
  } catch (error) {
    if (error.message !== "unauthorized") setRejection(error.message);
  }
}

// ---------------------------------------------------------------- rendering

function render() {
  if (!snapshot) return;
  const { server, link, telemetry, control, limits } = snapshot;
  ui.robotName.textContent = server.name;
  ui.version.textContent = "v" + server.version;

  const stale = !telemetry || telemetry.ageMs > limits.telemetryTimeoutMs;
  ui.state.textContent = telemetry ? telemetry.stateName : "--";
  ui.stateChip.textContent = telemetry ? telemetry.stateName : "NO TELEM";
  ui.stateChip.className = "chip " + stateClass(telemetry, stale);

  ui.linkChip.textContent = link.open ? "LINK OK" : "LINK DOWN";
  ui.linkChip.className = "chip " + (link.open ? "ok" : "bad");
  ui.telemetryChip.textContent = telemetry ? `${telemetry.ageMs} ms` : "NO TELEM";
  ui.telemetryChip.className = "chip " + (telemetry && !stale ? "ok" : "warn");

  const armed = control.armed || (telemetry && telemetry.authority.mission);
  const otherAuthority = telemetry
    ? [telemetry.authority.console ? "CONSOLE" : "", telemetry.authority.radio ? "RADIO" : ""]
        .filter(Boolean)
        .join("+")
    : "";
  ui.armChip.textContent = armed
    ? "MISSION ARMED"
    : otherAuthority
      ? `ARMED: ${otherAuthority}`
      : control.armRequested
        ? "ARMING…"
        : "DISARMED";
  ui.armChip.className =
    "chip " + (armed || otherAuthority ? "warn" : control.armRequested ? "warn" : "");

  if (telemetry) {
    ui.state.textContent = telemetry.stateName;
    ui.battery.textContent = telemetry.batteryV.toFixed(2) + " V";
    ui.battery.className = batteryClass(telemetry.batteryV, limits);
    ui.forward.textContent = telemetry.forwardSpeedMps.toFixed(2) + " m/s";
    ui.faults.textContent = String(telemetry.faults);
    ui.faults.className = telemetry.faults ? "bad-text" : "";
    ui.pitch.textContent = telemetry.pitchDeg.toFixed(2) + "°";
    ui.roll.textContent = telemetry.rollDeg.toFixed(2) + "°";
    ui.wheelR.textContent = telemetry.speedRRpm + " rpm";
    ui.wheelL.textContent = telemetry.speedLRpm + " rpm";
    ui.age.textContent = telemetry.ageMs + " ms old";
    ui.authConsole.className = "badge" + (telemetry.authority.console ? " on" : "");
    ui.authRadio.className = "badge" + (telemetry.authority.radio ? " on" : "");
    ui.authMission.className = "badge" + (telemetry.authority.mission ? " on" : "");
    if (telemetry.rejectionLabel && telemetry.rejection !== 0) {
      setRejection("ARM refused: " + telemetry.rejectionLabel);
    }
  } else {
    ui.state.textContent = "--";
    ui.battery.textContent = "--";
    ui.forward.textContent = "--";
    ui.faults.textContent = "--";
    ui.pitch.textContent = "--";
    ui.roll.textContent = "--";
    ui.wheelR.textContent = "--";
    ui.wheelL.textContent = "--";
    ui.age.textContent = "--";
    ui.authConsole.className = "badge";
    ui.authRadio.className = "badge";
    ui.authMission.className = "badge";
  }

  if (!control.armRequested && !armed) controlActive = false;
  ui.lease.textContent = control.armRequested
    ? `lease ${Math.max(0, Math.round(control.leaseMs))} ms`
    : "no lease";
  ui.lease.classList.toggle("muted", !control.armRequested);

  if (link.lastError) setRejection(link.lastError);
  else if (!control.armRequested && !telemetry) setRejection("");

  renderEvents();
  recordTrend(telemetry, stale);
  drawHorizon(telemetry);
  drawTrend();
  drawStick();
}

function stateClass(telemetry, stale) {
  if (!telemetry || stale) return "bad";
  switch (telemetry.state) {
    case 2:
      return "";
    case 3:
      return "ok";
    case 4:
      return "warn";
    case 5:
    case 7:
      return "bad";
    default:
      return "";
  }
}

function batteryClass(volts, limits) {
  if (volts <= limits.voltageStopV) return "bad-text";
  if (volts <= limits.voltageWarnV) return "warn-text";
  return "";
}

function setRejection(message) {
  if (!message) {
    ui.rejection.classList.add("hidden");
    ui.rejection.textContent = "";
    return;
  }
  ui.rejection.textContent = message;
  ui.rejection.classList.remove("hidden");
}

function renderEvents() {
  if (!snapshot || !snapshot.events) return;
  const fragment = document.createDocumentFragment();
  for (const event of snapshot.events) {
    const item = document.createElement("li");
    item.className = event.level;
    const at = document.createElement("span");
    at.className = "at";
    at.textContent = formatTime(event.atMs);
    const text = document.createElement("span");
    text.className = "text";
    text.textContent = event.text;
    item.append(at, text);
    fragment.append(item);
  }
  ui.events.replaceChildren(fragment);
}

function formatTime(ms) {
  const seconds = Math.floor(ms / 1000);
  const minutes = Math.floor(seconds / 60);
  return `${String(minutes % 100).padStart(2, "0")}:${String(seconds % 60).padStart(2, "0")}`;
}

// ------------------------------------------------------------------- trends

function recordTrend(telemetry, stale) {
  if (!telemetry || stale) return;
  const now = performance.now();
  if (lastTelemetryAt !== null && now - lastTelemetryAt < 200) return;
  lastTelemetryAt = now;
  history.push({
    t: now,
    pitch: telemetry.pitchDeg,
    roll: telemetry.rollDeg,
    battery: telemetry.batteryV,
  });
  const cutoff = now - TREND_SECONDS * 1000;
  while (history.length && history[0].t < cutoff) history.shift();
}

function drawTrend() {
  const canvas = ui.trend;
  const dpr = window.devicePixelRatio || 1;
  fitCanvas(canvas, dpr);
  const ctx = canvas.getContext("2d");
  // The bitmap is sized in device pixels; draw in CSS pixels so the artwork
  // matches the element box on every display scale.
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  const width = canvas.width / dpr;
  const height = canvas.height / dpr;
  ctx.clearRect(0, 0, width, height);
  ctx.strokeStyle = "#1c2836";
  ctx.lineWidth = 1;
  for (let i = 1; i < 4; i += 1) {
    const y = (height * i) / 4;
    ctx.beginPath();
    ctx.moveTo(0, y);
    ctx.lineTo(width, y);
    ctx.stroke();
  }
  if (history.length < 2) return;

  const now = performance.now();
  const start = now - TREND_SECONDS * 1000;
  const pitchMax = 10;
  const series = [
    { key: "pitch", color: "#3fb6ff", min: -pitchMax, max: pitchMax, scale: (v) => v },
    { key: "roll", color: "#ffb020", min: -pitchMax, max: pitchMax, scale: (v) => v },
    { key: "battery", color: "#35d07f", min: 30, max: 45, scale: (v) => v },
  ];
  for (const line of series) {
    ctx.beginPath();
    ctx.strokeStyle = line.color;
    ctx.lineWidth = 2;
    history.forEach((point, index) => {
      const x = ((point.t - start) / (TREND_SECONDS * 1000)) * width;
      const normal = (point[line.key] - line.min) / (line.max - line.min);
      const y = height - Math.min(1, Math.max(0, normal)) * height;
      if (index === 0) ctx.moveTo(x, y);
      else ctx.lineTo(x, y);
    });
    ctx.stroke();
  }
}

// ------------------------------------------------------------------ horizon

function drawHorizon(telemetry) {
  const canvas = ui.horizon;
  const dpr = window.devicePixelRatio || 1;
  fitCanvas(canvas, dpr);
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  const width = canvas.width / dpr;
  const height = canvas.height / dpr;
  ctx.clearRect(0, 0, width, height);
  const pitch = telemetry ? telemetry.pitchDeg : 0;
  const roll = telemetry ? telemetry.rollDeg : 0;

  ctx.save();
  ctx.translate(width / 2, height / 2);
  ctx.rotate((-roll * Math.PI) / 180);
  const offset = Math.max(-height, Math.min(height, pitch * 4));
  ctx.fillStyle = "#16324a";
  ctx.fillRect(-width, -height + offset, width * 2, height * 2);
  ctx.fillStyle = "#3a2a18";
  ctx.fillRect(-width, offset, width * 2, height * 2);
  ctx.strokeStyle = "#e6edf3";
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(-width, offset);
  ctx.lineTo(width, offset);
  ctx.stroke();
  ctx.restore();

  ctx.strokeStyle = "#ffb020";
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(width / 2 - 40, height / 2);
  ctx.lineTo(width / 2 - 12, height / 2);
  ctx.moveTo(width / 2 + 12, height / 2);
  ctx.lineTo(width / 2 + 40, height / 2);
  ctx.stroke();
  ctx.fillStyle = "#e6edf3";
  ctx.font = "12px ui-monospace, monospace";
  ctx.fillText(`pitch ${pitch.toFixed(1)}°`, 12, height - 12);
  ctx.fillText(`roll ${roll.toFixed(1)}°`, width - 96, height - 12);
}

function fitCanvas(canvas, dpr) {
  const width = canvas.clientWidth;
  const ratio = canvas.height / canvas.width;
  if (canvas.width !== Math.round(width * dpr)) {
    canvas.width = Math.round(width * dpr);
    canvas.height = Math.round(width * ratio * dpr);
  }
}

// ------------------------------------------------------------------- stick

function drawStick() {
  const canvas = ui.stick;
  const dpr = window.devicePixelRatio || 1;
  fitCanvas(canvas, dpr);
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  const width = canvas.width / dpr;
  const height = canvas.height / dpr;
  const radius = Math.min(width, height) / 2 - 22;
  const cx = width / 2;
  const cy = height / 2;
  ctx.clearRect(0, 0, width, height);

  ctx.strokeStyle = "#233040";
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.arc(cx, cy, radius, 0, Math.PI * 2);
  ctx.stroke();
  ctx.beginPath();
  ctx.arc(cx, cy, radius * 0.55, 0, Math.PI * 2);
  ctx.stroke();
  ctx.beginPath();
  ctx.moveTo(cx - radius, cy);
  ctx.lineTo(cx + radius, cy);
  ctx.moveTo(cx, cy - radius);
  ctx.lineTo(cx, cy + radius);
  ctx.stroke();

  const knobX = cx + stick.x * radius;
  const knobY = cy - stick.y * radius;
  const active = stick.x !== 0 || stick.y !== 0;
  ctx.fillStyle = active ? "#3fb6ff" : "#2a3a4c";
  ctx.beginPath();
  ctx.arc(knobX, knobY, 16, 0, Math.PI * 2);
  ctx.fill();
  ctx.strokeStyle = "#0b0f14";
  ctx.lineWidth = 3;
  ctx.stroke();

  ui.throttle.textContent = stick.y.toFixed(2);
  ui.steer.textContent = stick.x.toFixed(2);
}

function pointToStick(event) {
  const canvas = ui.stick;
  const rect = canvas.getBoundingClientRect();
  const radius = Math.min(rect.width, rect.height) / 2 - 22;
  const dx = event.clientX - rect.left - rect.width / 2;
  const dy = event.clientY - rect.top - rect.height / 2;
  let x = dx / radius;
  let y = -dy / radius;
  const length = Math.hypot(x, y);
  // Snap to centre inside the configured deadband, like the desktop console.
  // The service applies the same deadband before sending, so this only keeps
  // the knob from jumping on a near-centre press.
  const deadband = snapshot?.limits?.deadbandFraction ?? 0;
  if (length <= deadband) {
    x = 0;
    y = 0;
  } else if (length > 1) {
    x /= length;
    y /= length;
  }
  stick.x = roundAxis(x);
  stick.y = roundAxis(y);
}

function roundAxis(value) {
  return Math.round(value * 100) / 100;
}

function resetStick() {
  stick.x = 0;
  stick.y = 0;
  keys.clear();
  drawStick();
}

function keyboardAxes() {
  let x = 0;
  let y = 0;
  if (keys.has("a") || keys.has("arrowleft")) x -= 1;
  if (keys.has("d") || keys.has("arrowright")) x += 1;
  if (keys.has("w") || keys.has("arrowup")) y += 1;
  if (keys.has("s") || keys.has("arrowdown")) y -= 1;
  const length = Math.hypot(x, y);
  if (length > 1) {
    x /= length;
    y /= length;
  }
  stick.x = roundAxis(x);
  stick.y = roundAxis(y);
}

// ------------------------------------------------------------------ events

function bindEvents() {
  ui.loginForm.addEventListener("submit", async (event) => {
    event.preventDefault();
    ui.loginError.textContent = "";
    try {
      await api("/api/login", {
        method: "POST",
        body: JSON.stringify({ password: ui.password.value }),
      });
      ui.password.value = "";
      snapshot = await api("/api/state");
      enterApp();
    } catch (error) {
      ui.loginError.textContent =
        error.message === "unauthorized" ? "Invalid password" : error.message;
    }
  });

  ui.logout.addEventListener("click", async () => {
    try {
      await api("/api/logout", { method: "POST" });
    } catch (_) {
      // A lost session is already logged out.
    }
    showLogin("");
  });

  ui.arm.addEventListener("click", arm);
  ui.disarm.addEventListener("click", disarm);
  ui.stop.addEventListener("click", stop);

  const canvas = ui.stick;
  canvas.addEventListener("pointerdown", (event) => {
    canvas.setPointerCapture(event.pointerId);
    stick.pointer = event.pointerId;
    pointToStick(event);
    drawStick();
  });
  canvas.addEventListener("pointermove", (event) => {
    if (stick.pointer !== event.pointerId) return;
    pointToStick(event);
    drawStick();
  });
  const release = (event) => {
    if (stick.pointer !== event.pointerId) return;
    stick.pointer = null;
    stick.x = 0;
    stick.y = 0;
    drawStick();
  };
  canvas.addEventListener("pointerup", release);
  canvas.addEventListener("pointercancel", release);
  canvas.addEventListener("lostpointercapture", () => {
    stick.pointer = null;
    stick.x = 0;
    stick.y = 0;
    drawStick();
  });

  window.addEventListener("keydown", (event) => {
    if (event.target instanceof HTMLInputElement || event.target instanceof HTMLSelectElement) return;
    if (event.key === "Escape") {
      stop();
      return;
    }
    const key = event.key.toLowerCase();
    if (["w", "a", "s", "d", "arrowup", "arrowdown", "arrowleft", "arrowright"].includes(key)) {
      event.preventDefault();
      keys.add(key);
      keyboardAxes();
      drawStick();
    }
  });
  window.addEventListener("keyup", (event) => {
    const key = event.key.toLowerCase();
    if (keys.delete(key)) {
      keyboardAxes();
      drawStick();
    }
  });
  window.addEventListener("blur", () => {
    resetStick();
  });
  document.addEventListener("visibilitychange", () => {
    if (document.visibilityState !== "visible") resetStick();
  });

  ui.netRefresh.addEventListener("click", refreshInterfaces);
  ui.netScan.addEventListener("click", scanNetworks);
  ui.netConnect.addEventListener("click", connectNetwork);
  ui.netList.addEventListener("change", () => {
    if (ui.netList.value) ui.netSsid.value = ui.netList.value;
  });
}

// ----------------------------------------------------------------- network

async function refreshInterfaces() {
  if (!loggedIn) return;
  try {
    const data = await api("/api/network");
    const fragment = document.createDocumentFragment();
    for (const iface of data.interfaces || []) {
      const row = document.createElement("div");
      row.className = "iface";
      const name = document.createElement("b");
      name.textContent = iface.name;
      const address = document.createElement("span");
      address.className = "addr";
      address.textContent = [iface.state, iface.ipv4, iface.connection].filter(Boolean).join(" · ");
      const mac = document.createElement("span");
      mac.className = "addr";
      mac.textContent = iface.mac;
      row.append(name, address, mac);
      fragment.append(row);
    }
    if (!fragment.childNodes.length) {
      const empty = document.createElement("p");
      empty.className = "muted small";
      empty.textContent = data.error || "no NetworkManager interfaces";
      fragment.append(empty);
    }
    ui.interfaces.replaceChildren(fragment);
  } catch (error) {
    if (error.message !== "unauthorized") ui.netStatus.textContent = error.message;
  }
}

async function scanNetworks() {
  ui.netScan.disabled = true;
  ui.netStatus.textContent = "scanning…";
  try {
    const networks = await api("/api/network/scan", { method: "POST" });
    ui.netList.replaceChildren();
    const placeholder = document.createElement("option");
    placeholder.value = "";
    placeholder.textContent = networks.length ? "Select a network" : "No networks found";
    ui.netList.append(placeholder);
    for (const network of networks) {
      const option = document.createElement("option");
      option.value = network.ssid;
      option.textContent = `${network.ssid} · ${network.signal}% · ${network.security || "open"}`;
      ui.netList.append(option);
    }
    ui.netStatus.textContent = `${networks.length} network(s)`;
  } catch (error) {
    if (error.message !== "unauthorized") ui.netStatus.textContent = error.message;
  } finally {
    ui.netScan.disabled = false;
  }
}

async function connectNetwork() {
  const ssid = ui.netSsid.value.trim() || ui.netList.value;
  const password = ui.netPassword.value;
  if (!ssid) {
    ui.netStatus.textContent = "choose or type an SSID";
    return;
  }
  ui.netConnect.disabled = true;
  ui.netStatus.textContent = "connecting…";
  try {
    await api("/api/network/connect", {
      method: "POST",
      body: JSON.stringify({ ssid, password }),
    });
    ui.netStatus.textContent = `connected to ${ssid}`;
    ui.netPassword.value = "";
    await refreshInterfaces();
  } catch (error) {
    if (error.message !== "unauthorized") ui.netStatus.textContent = error.message;
  } finally {
    ui.netConnect.disabled = false;
  }
}

boot();
