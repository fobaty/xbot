"use strict";

// The page is a deadman, not an authority. It requests mission arming, keeps
// the Pico's heartbeat alive only while visible, and releases on every input
// loss. The firmware still owns the arm gate and the command timeout.

const TICK_MS = 50;
const POLL_MS = 250;
const TREND_SECONDS = 60;
// Falls back to the desktop console's value until the first snapshot arrives.
const DEFAULT_DEADBAND = 0.06;
// The Pico faults outside the configured tilt limit (about 12 degrees), so a
// 30-degree pitch window keeps the horizon motion readable without clipping
// the ladder against the bank scale on a phone-width canvas.
const HORIZON_RANGE_DEG = 30;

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
  compass: el("compass"),
  heading: el("heading"),
  detailLine: el("detail-line"),
  lastFault: el("last-fault"),
  trend: el("trend"),
  logList: el("log-list"),
  logStatus: el("log-status"),
  logLive: el("log-live"),
  logTelemetry: el("log-telemetry"),
  logClear: el("log-clear"),
  interfaces: el("interfaces"),
  netSummary: el("net-summary"),
  netList: el("net-list"),
  netScan: el("net-scan"),
  netSsid: el("net-ssid"),
  netPassword: el("net-password"),
  netConnect: el("net-connect"),
  netStatus: el("net-status"),
  settings: el("settings"),
  networkDialog: el("network-dialog"),
  clock: el("clock"),
};

let snapshot = null;
let loggedIn = false;
let controlActive = false;
let tickInFlight = false;
let pollTimer = null;
let tickTimer = null;
let clockTimer = null;
let networkTimer = null;
let logTimer = null;
let lastTelemetryAt = null;
let snapshotAt = 0;
let serverLost = false;
let logCursor = 0;
let logLive = true;
let logIncludeTelemetry = false;
const history = [];
const stick = { x: 0, y: 0, pointer: null };
const keys = new Set();

const LOG_POLL_MS = 500;
const LOG_DOM_LIMIT = 400;
// A stuck request must not hold the single in-flight slot forever: without
// this timeout one Wi-Fi stall would stop the arm heartbeat until reload.
const TICK_TIMEOUT_MS = 800;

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
  updateClock();
  clearInterval(clockTimer);
  clockTimer = setInterval(updateClock, 1000);
  try {
    setSnapshot(await api("/api/state"));
    enterApp();
  } catch (error) {
    if (error.message !== "unauthorized") showLogin("");
  }
}

function updateClock() {
  const now = new Date();
  const pad = (value) => String(value).padStart(2, "0");
  ui.clock.textContent = `${pad(now.getHours())}:${pad(now.getMinutes())}:${pad(now.getSeconds())}`;
  ui.clock.dateTime = now.toISOString();
  ui.clock.title = "Local system time: " + now.toLocaleString();
}

function enterApp() {
  loggedIn = true;
  ui.login.classList.add("hidden");
  ui.app.classList.remove("hidden");
  clearInterval(pollTimer);
  clearInterval(tickTimer);
  pollTimer = setInterval(poll, POLL_MS);
  tickTimer = setInterval(sendTick, TICK_MS);
  startLog();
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
  resetStick();
  clearInterval(pollTimer);
  clearInterval(tickTimer);
  clearInterval(networkTimer);
  clearInterval(logTimer);
  logTimer = null;
  ui.app.classList.add("hidden");
  ui.login.classList.remove("hidden");
  ui.loginError.textContent = message || "";
  ui.password.value = "";
}

function setSnapshot(next) {
  snapshot = next;
  snapshotAt = Date.now();
  serverLost = false;
}

async function poll() {
  if (!loggedIn) return;
  try {
    setSnapshot(await api("/api/state"));
    render();
  } catch (error) {
    if (error.message !== "unauthorized") {
      // Keep the last snapshot but let the page mark every field stale: the
      // server-calculated telemetry age stops updating when polls fail.
      serverLost = true;
      render();
    }
  }
}

async function sendTick() {
  if (!loggedIn || !controlActive || document.visibilityState !== "visible") return;
  // A slow request must not stack ticks: each one refreshes the lease, so a
  // backlog would keep authority alive after the page stopped producing input.
  if (tickInFlight) return;
  tickInFlight = true;
  const controller = new AbortController();
  const cutoff = setTimeout(() => controller.abort(), TICK_TIMEOUT_MS);
  try {
    await api("/api/tick", {
      method: "POST",
      body: JSON.stringify({ throttle: stick.y, steer: stick.x }),
      signal: controller.signal,
    });
  } catch (error) {
    if (error.message === "unauthorized") return;
    if (isTransportError(error)) {
      // A lost request is not an operator decision: keep the heartbeat loop
      // alive so the next tick can restore the lease when Wi-Fi returns.
      setRejection(
        "control link unstable: " +
          (error.name === "AbortError" ? `tick timed out after ${TICK_TIMEOUT_MS} ms` : error.message),
      );
    } else {
      controlActive = false;
      setRejection(error.message);
    }
  } finally {
    clearTimeout(cutoff);
    tickInFlight = false;
  }
}

function isTransportError(error) {
  return error instanceof TypeError || error.name === "AbortError";
}

// ------------------------------------------------------------------ actions

async function arm() {
  // A held stick must not become a live command the instant authority lands.
  resetStick();
  try {
    setSnapshot(await api("/api/arm", { method: "POST" }));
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
    setSnapshot(await api("/api/disarm", { method: "POST" }));
    render();
  } catch (error) {
    if (error.message !== "unauthorized") setRejection(error.message);
  }
}

async function stop() {
  controlActive = false;
  resetStick();
  try {
    setSnapshot(await api("/api/stop", { method: "POST" }));
    render();
  } catch (error) {
    if (error.message !== "unauthorized") setRejection(error.message);
  }
}

// ---------------------------------------------------------------- rendering

function render() {
  if (!snapshot) return;
  const { server, link, telemetry, detail, control, limits } = snapshot;
  ui.robotName.textContent = server.name;
  ui.version.textContent = "v" + server.version;

  const ageMs = telemetryAge(telemetry);
  const stale = !telemetry || ageMs > limits.telemetryTimeoutMs;
  ui.state.textContent = telemetry ? telemetry.stateName : "--";
  ui.stateChip.textContent = telemetry ? telemetry.stateName : "NO TELEM";
  ui.stateChip.className = "chip " + stateClass(telemetry, stale);

  ui.linkChip.textContent = serverLost
    ? "SERVER LOST"
    : link.open
      ? "LINK OK"
      : "LINK DOWN";
  ui.linkChip.className = "chip " + (serverLost || !link.open ? "bad" : "ok");
  ui.telemetryChip.textContent = telemetry ? `${ageMs} ms` : "NO TELEM";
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
    ui.age.textContent = ageMs + " ms old";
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

  const wasActive = controlActive;
  if (!control.armRequested && !armed) controlActive = false;
  if (wasActive && !controlActive) resetStick();
  ui.lease.textContent = control.armRequested
    ? `lease ${Math.max(0, Math.round(control.leaseMs))} ms`
    : "no lease";
  ui.lease.classList.toggle("muted", !control.armRequested);

  renderDetail(detail, stale);

  if (link.lastError) setRejection(link.lastError);
  else if (!control.armRequested && !telemetry) setRejection("");

  recordTrend(telemetry, stale);
  drawHorizon(telemetry, stale);
  drawCompass(detail, stale);
  drawTrend();
  drawStick();
}

function renderDetail(detail, telemetryStale) {
  const drift = snapshotDrift();
  const ageMs = detail ? snapshot.detailAgeMs + drift : 0;
  // The last fault is history, not a live sample: it stays readable when the
  // compass stream goes stale, which is exactly when it is needed.
  ui.lastFault.textContent = detail ? detail.lastFault || "none" : "--";
  // DETAIL is produced at 10 Hz; two telemetry windows without one means the
  // firmware is old or the frame is lost, so the values must not look live.
  const fresh = detail && !telemetryStale && ageMs <= snapshot.limits.telemetryTimeoutMs * 2;
  if (!fresh) {
    ui.heading.textContent = "--";
    ui.detailLine.textContent = "Pico detail: --";
    return;
  }
  const age = (value) => (value === null || value === undefined ? "absent" : `${value} ms`);
  ui.heading.textContent = `${Math.round(detail.headingDeg)}° ${detail.compassPoint}`;
  const gyro = [detail.gyroXDegS, detail.gyroYDegS, detail.gyroZDegS]
    .map((value) => value.toFixed(0))
    .join("/");
  const current = [detail.currentRA, detail.currentLA].map((value) => value.toFixed(1)).join("/");
  ui.detailLine.textContent =
    `gyro ${gyro} °/s · cur ${current} A · board ` +
    `${detail.boardTempC.toFixed(1)} °C${detail.charging ? " CHG" : ""} · ` +
    `imu ${age(detail.imuAgeMs)} · mb ${age(detail.mainboardAgeMs)}`;
}

function snapshotDrift() {
  return snapshotAt ? Math.max(0, Date.now() - snapshotAt) : 0;
}

function telemetryAge(telemetry) {
  if (!telemetry) return 0;
  // The server computes `ageMs` once per snapshot; a failed poll must not make
  // old data look fresh.
  return telemetry.ageMs + snapshotDrift();
}

function redrawCanvases() {
  if (!snapshot) return;
  const telemetry = snapshot.telemetry;
  const stale = !telemetry || telemetryAge(telemetry) > snapshot.limits.telemetryTimeoutMs;
  drawHorizon(telemetry, stale);
  drawCompass(snapshot.detail, stale);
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

// ------------------------------------------------------------------- live log

function startLog() {
  logCursor = 0;
  logIncludeTelemetry = ui.logTelemetry.checked;
  ui.logList.replaceChildren();
  ui.logStatus.textContent = "";
  clearInterval(logTimer);
  logTimer = setInterval(refreshLogs, LOG_POLL_MS);
  refreshLogs();
}

async function refreshLogs() {
  if (!loggedIn || !logLive || document.visibilityState !== "visible") return;
  try {
    const page = await api(
      `/api/log?after=${logCursor}&limit=200&telemetry=${logIncludeTelemetry ? 1 : 0}`,
    );
    if (page.lines.length) appendLogLines(page.lines);
    logCursor = page.last;
    // Keep a small hint that the stream is alive even when no event is due:
    // a quiet robot otherwise looks like a broken log.
    ui.logStatus.textContent = page.lines.length ? `${page.lines.length} new` : "live";
  } catch (error) {
    if (error.message !== "unauthorized") ui.logStatus.textContent = "stream lost";
  }
}

function appendLogLines(lines) {
  const atBottom =
    ui.logList.scrollTop + ui.logList.clientHeight >= ui.logList.scrollHeight - 24;
  const fragment = document.createDocumentFragment();
  for (const line of lines) {
    const item = document.createElement("li");
    item.className = "log";
    if (line.kind === "event") {
      item.classList.add(line.record.level || "info");
    } else {
      item.classList.add("telemetry");
    }
    const at = document.createElement("span");
    at.className = "at";
    at.textContent = formatClock(line.record.t);
    at.title = new Date(line.record.t).toLocaleString();
    const text = document.createElement("span");
    text.className = "text";
    text.textContent = describeRecord(line.record);
    item.append(at, text);
    fragment.append(item);
  }
  ui.logList.append(fragment);
  while (ui.logList.childElementCount > LOG_DOM_LIMIT) {
    ui.logList.firstElementChild.remove();
  }
  if (atBottom) ui.logList.scrollTop = ui.logList.scrollHeight;
}

function describeRecord(record) {
  if (record.kind === "telemetry") {
    const pitch = Number(record.pitch_deg ?? 0).toFixed(1);
    const roll = Number(record.roll_deg ?? 0).toFixed(1);
    const battery = Number(record.battery_v ?? 0).toFixed(1);
    const armed = record.armed ? "ARM" : "dis";
    return `TELEM ${record.state} p=${pitch}° r=${roll}° v=${battery} f=${record.faults} ${armed} rej=${record.rejection}`;
  }
  if (record.kind === "detail") {
    const heading = Number(record.heading_deg ?? 0).toFixed(1);
    const gyro = [record.gyro_x_deg_s, record.gyro_y_deg_s, record.gyro_z_deg_s]
      .map((value) => Number(value ?? 0).toFixed(0))
      .join("/");
    const current = [record.current_r_a, record.current_l_a]
      .map((value) => Number(value ?? 0).toFixed(1))
      .join("/");
    const imu = record.imu_age_ms === null ? "absent" : `${record.imu_age_ms} ms`;
    const mainboard =
      record.mainboard_age_ms === null ? "absent" : `${record.mainboard_age_ms} ms`;
    return (
      `DETAIL hdg=${heading}° ${record.compass} gyro=${gyro}°/s ` +
      `cur=${current}A board=${Number(record.board_temp_c ?? 0).toFixed(1)}°C ` +
      `imu=${imu} mb=${mainboard}` +
      (record.last_fault ? ` fault=${record.last_fault}` : "")
    );
  }
  return `${(record.level || "info").toUpperCase()} ${record.text}`;
}

function formatClock(ms) {
  const date = new Date(ms);
  const pad = (value) => String(value).padStart(2, "0");
  // The panel tails live data; the full local timestamp stays in the title.
  return `${pad(date.getHours())}:${pad(date.getMinutes())}:${pad(date.getSeconds())}`;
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

function drawCompass(detail, stale) {
  const frame = canvasFrame(ui.compass);
  if (!frame) return;
  const { ctx, width, height } = frame;
  const cx = width / 2;
  const cy = height / 2;
  const radius = Math.min(width, height) / 2 - 3;
  ctx.clearRect(0, 0, width, height);

  const fresh = detail && !stale;
  const heading = fresh ? detail.headingDeg : 0;

  ctx.fillStyle = "#0f151c";
  ctx.beginPath();
  ctx.arc(cx, cy, radius + 2, 0, Math.PI * 2);
  ctx.fill();
  ctx.strokeStyle = fresh ? "#233040" : "#1a2431";
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.arc(cx, cy, radius, 0, Math.PI * 2);
  ctx.stroke();

  ctx.save();
  ctx.translate(cx, cy);
  // Turn the rose opposite to the robot so the N mark keeps pointing north.
  ctx.rotate((-heading * Math.PI) / 180);
  for (let deg = 0; deg < 360; deg += 15) {
    const major = deg % 90 === 0;
    const mid = deg % 45 === 0;
    const inner = radius - (major ? 6 : mid ? 4 : 2.5);
    const angle = (deg * Math.PI) / 180;
    ctx.strokeStyle = fresh
      ? major
        ? "rgba(230, 237, 243, 0.7)"
        : "rgba(139, 155, 171, 0.4)"
      : "rgba(58, 71, 86, 0.7)";
    ctx.lineWidth = major ? 1.6 : 1;
    ctx.beginPath();
    ctx.moveTo(Math.sin(angle) * radius, -Math.cos(angle) * radius);
    ctx.lineTo(Math.sin(angle) * inner, -Math.cos(angle) * inner);
    ctx.stroke();
  }
  ctx.font = "bold 9px ui-monospace, monospace";
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  for (const [label, deg, color] of [
    ["N", 0, "#ff4d5e"],
    ["E", 90, "#8b9bab"],
    ["S", 180, "#8b9bab"],
    ["W", 270, "#8b9bab"],
  ]) {
    const angle = (deg * Math.PI) / 180;
    const at = radius - 12;
    ctx.fillStyle = fresh ? color : "#3a4756";
    ctx.fillText(label, Math.sin(angle) * at, -Math.cos(angle) * at);
  }
  ctx.fillStyle = fresh ? "#ff4d5e" : "#3a4756";
  ctx.beginPath();
  ctx.moveTo(0, -radius * 0.52);
  ctx.lineTo(3.5, 4);
  ctx.lineTo(-3.5, 4);
  ctx.closePath();
  ctx.fill();
  ctx.fillStyle = fresh ? "#8b9bab" : "#3a4756";
  ctx.beginPath();
  ctx.moveTo(0, radius * 0.52);
  ctx.lineTo(3.5, -4);
  ctx.lineTo(-3.5, -4);
  ctx.closePath();
  ctx.fill();
  ctx.restore();

  // Fixed lubber mark: the direction the robot is actually facing.
  ctx.strokeStyle = fresh ? "#ffb020" : "#3a4756";
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  ctx.moveTo(cx, cy - radius);
  ctx.lineTo(cx, cy - radius + 3);
  ctx.stroke();
}

function drawTrend() {
  const frame = canvasFrame(ui.trend);
  if (!frame) return;
  const { ctx, width, height } = frame;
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

function drawHorizon(telemetry, stale) {
  const frame = canvasFrame(ui.horizon);
  if (!frame) return;
  const { ctx, width, height } = frame;
  ctx.clearRect(0, 0, width, height);
  roundRect(ctx, 0, 0, width, height, 10);
  ctx.save();
  ctx.clip();

  if (!telemetry) {
    ctx.fillStyle = "#0a1016";
    ctx.fillRect(0, 0, width, height);
    centreLabel(ctx, "NO TELEMETRY", width / 2, height / 2, "#8b9bab");
    ctx.restore();
    return;
  }

  const pitch = clamp(telemetry.pitchDeg, -90, 90);
  const roll = telemetry.rollDeg;
  const limit = snapshot?.limits?.tiltLimitDeg ?? 12;
  const compact = height < 170;
  const cx = width / 2;
  const cy = height / 2;
  const ppd = Math.max((height / 2 - 10) / HORIZON_RANGE_DEG, 1);
  const big = Math.max(width, height) * 2;

  ctx.save();
  ctx.translate(cx, cy);
  // The robot leans forward for positive pitch, so the horizon rises there.
  // Roll is positive leaning left, which turns the world clockwise on screen.
  ctx.rotate((roll * Math.PI) / 180);
  const horizonY = -pitch * ppd;

  ctx.fillStyle = "#173a56";
  ctx.fillRect(-big, -big, big * 2, big + horizonY);
  ctx.fillStyle = "#3b2a18";
  ctx.fillRect(-big, horizonY, big * 2, big);

  const half = Math.min(width * 0.30, compact ? 130 : 96);
  const gap = Math.max(9, width * 0.04);
  ctx.font = "10px ui-monospace, monospace";
  ctx.textBaseline = "middle";
  for (let mark = -90; mark <= 90; mark += 10) {
    if (mark === 0) continue;
    const y = horizonY - mark * ppd;
    if (Math.abs(y) > height) continue;
    const major = mark % 20 === 0;
    ctx.strokeStyle = "rgba(230, 237, 243, 0.72)";
    ctx.lineWidth = major ? 1.6 : 1;
    ctx.beginPath();
    ctx.moveTo(-half, y);
    ctx.lineTo(-gap, y);
    ctx.moveTo(gap, y);
    ctx.lineTo(half, y);
    ctx.stroke();
    if (major && !compact) {
      ctx.fillStyle = "rgba(230, 237, 243, 0.86)";
      ctx.textAlign = "right";
      ctx.fillText(String(mark), -half - 5, y);
      ctx.textAlign = "left";
      ctx.fillText(String(mark), half + 5, y);
    }
  }

  // The firmware refuses to balance outside this tilt, so mark it on the ladder.
  ctx.strokeStyle = "rgba(255, 77, 94, 0.9)";
  ctx.lineWidth = 1.5;
  const cap = Math.max(10, width * 0.02);
  for (const mark of [-limit, limit]) {
    const y = horizonY - mark * ppd;
    if (Math.abs(y) > height) continue;
    ctx.beginPath();
    ctx.moveTo(-half - cap, y);
    ctx.lineTo(-half, y);
    ctx.moveTo(half, y);
    ctx.lineTo(half + cap, y);
    ctx.stroke();
  }

  ctx.strokeStyle = "#e6edf3";
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(-width * 0.47, horizonY);
  ctx.lineTo(width * 0.47, horizonY);
  ctx.stroke();
  ctx.restore();

  drawBankScale(ctx, cx, cy, width, height, roll);
  drawAircraft(ctx, cx, cy, width, height);

  const tilt = Math.max(Math.abs(pitch), Math.abs(roll));
  const nearLimit = tilt >= limit * 0.8;
  const valueColor = tilt >= limit ? "#ff4d5e" : nearLimit ? "#ffb020" : "rgba(230, 237, 243, 0.92)";
  ctx.fillStyle = valueColor;
  ctx.font = `${compact ? 10 : 11}px ui-monospace, monospace`;
  ctx.textBaseline = "top";
  ctx.textAlign = "left";
  ctx.fillText(compact ? `P ${signed(pitch, 1)}°` : `PITCH ${signed(pitch, 1)}°`, 8, compact ? 5 : 8);
  ctx.textAlign = "right";
  ctx.fillText(compact ? `R ${signed(roll, 1)}°` : `ROLL ${signed(roll, 1)}°`, width - 8, compact ? 5 : 8);
  ctx.textBaseline = "bottom";
  ctx.fillStyle = nearLimit ? valueColor : "rgba(139, 155, 171, 0.9)";
  ctx.textAlign = "left";
  ctx.fillText(
    compact ? `LIM ±${limit.toFixed(0)}°` : `LIMIT ±${limit.toFixed(0)}°`,
    8,
    height - (compact ? 5 : 8),
  );
  ctx.textAlign = "right";
  ctx.fillStyle = "rgba(139, 155, 171, 0.9)";
  ctx.fillText("IMU", width - 8, height - (compact ? 5 : 8));

  if (stale) {
    ctx.fillStyle = "rgba(11, 15, 20, 0.45)";
    ctx.fillRect(0, 0, width, height);
    const label = "STALE";
    ctx.font = "600 11px ui-monospace, monospace";
    const badgeWidth = ctx.measureText(label).width + 22;
    const badgeX = cx - badgeWidth / 2;
    const badgeY = height - 30;
    ctx.fillStyle = "#ff4d5e";
    roundRect(ctx, badgeX, badgeY, badgeWidth, 20, 6);
    ctx.fill();
    centreLabel(ctx, label, cx, badgeY + 10, "#1a0407");
  }
  ctx.restore();
}

function drawBankScale(ctx, cx, cy, width, height, roll) {
  const radius = Math.max(30, Math.min(width * 0.34, height / 2 - 16));
  const top = cy - radius;
  ctx.strokeStyle = "rgba(230, 237, 243, 0.55)";
  ctx.lineWidth = 1.5;
  ctx.beginPath();
  for (let step = 0; step <= 24; step += 1) {
    const angle = ((-60 + (120 * step) / 24) * Math.PI) / 180;
    const point = rotatePoint(cx, top, cx, cy, angle);
    if (step === 0) ctx.moveTo(point.x, point.y);
    else ctx.lineTo(point.x, point.y);
  }
  ctx.stroke();
  for (const tick of [-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60]) {
    const angle = (tick * Math.PI) / 180;
    const outer = rotatePoint(cx, top, cx, cy, angle);
    const inner = rotatePoint(cx, top + (tick % 30 === 0 ? 10 : 6), cx, cy, angle);
    ctx.strokeStyle = "rgba(230, 237, 243, 0.8)";
    ctx.lineWidth = tick === 0 ? 2 : 1.2;
    ctx.beginPath();
    ctx.moveTo(outer.x, outer.y);
    ctx.lineTo(inner.x, inner.y);
    ctx.stroke();
  }

  const tip = rotatePoint(cx, top - 2, cx, cy, (-roll * Math.PI) / 180);
  const left = rotatePoint(cx, top + 11, cx, cy, (-roll * Math.PI) / 180 - 0.05);
  const right = rotatePoint(cx, top + 11, cx, cy, (-roll * Math.PI) / 180 + 0.05);
  ctx.fillStyle = "#ffb020";
  ctx.beginPath();
  ctx.moveTo(tip.x, tip.y);
  ctx.lineTo(left.x, left.y);
  ctx.lineTo(right.x, right.y);
  ctx.closePath();
  ctx.fill();
}

function drawAircraft(ctx, cx, cy, width, height) {
  const wing = Math.min(width, height) * 0.15;
  ctx.strokeStyle = "#ffb020";
  ctx.lineWidth = 3;
  ctx.beginPath();
  ctx.moveTo(cx - wing, cy);
  ctx.lineTo(cx - wing * 0.28, cy);
  ctx.moveTo(cx + wing * 0.28, cy);
  ctx.lineTo(cx + wing, cy);
  ctx.stroke();
  ctx.fillStyle = "#ffb020";
  ctx.beginPath();
  ctx.arc(cx, cy, 3, 0, Math.PI * 2);
  ctx.fill();
}

function rotatePoint(x, y, cx, cy, angle) {
  const sin = Math.sin(angle);
  const cos = Math.cos(angle);
  const dx = x - cx;
  const dy = y - cy;
  return { x: cx + dx * cos - dy * sin, y: cy + dx * sin + dy * cos };
}

function centreLabel(ctx, text, x, y, color) {
  ctx.fillStyle = color;
  ctx.font = "600 13px ui-monospace, monospace";
  ctx.textAlign = "center";
  ctx.textBaseline = "middle";
  ctx.fillText(text, x, y);
}

function roundRect(ctx, x, y, width, height, radius) {
  ctx.beginPath();
  ctx.moveTo(x + radius, y);
  ctx.arcTo(x + width, y, x + width, y + height, radius);
  ctx.arcTo(x + width, y + height, x, y + height, radius);
  ctx.arcTo(x, y + height, x, y, radius);
  ctx.arcTo(x, y, x + width, y, radius);
  ctx.closePath();
}

// Sizes the bitmap in device pixels from the element's real CSS box and
// leaves the context scaled to CSS pixels. Painting and pointer mapping then
// share one coordinate system on every display scale.
function canvasFrame(canvas) {
  const rect = canvas.getBoundingClientRect();
  if (!(rect.width > 0) || !(rect.height > 0)) return null;
  const dpr = window.devicePixelRatio || 1;
  const bitmapWidth = Math.max(1, Math.round(rect.width * dpr));
  const bitmapHeight = Math.max(1, Math.round(rect.height * dpr));
  if (canvas.width !== bitmapWidth || canvas.height !== bitmapHeight) {
    canvas.width = bitmapWidth;
    canvas.height = bitmapHeight;
  }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  return { ctx, width: rect.width, height: rect.height };
}

// ------------------------------------------------------------------- stick

function drawStick() {
  const frame = canvasFrame(ui.stick);
  if (!frame) return;
  const { ctx, width, height } = frame;
  const radius = Math.min(width, height) * 0.40;
  const cx = width / 2;
  const cy = height / 2;
  const deadband = snapshot?.limits?.deadbandFraction ?? DEFAULT_DEADBAND;
  const magnitude = Math.hypot(stick.x, stick.y);
  const held = stick.pointer !== null && controlActive;
  const active = controlActive && magnitude > deadband;
  ctx.clearRect(0, 0, width, height);

  ctx.strokeStyle = held ? "#3fb6ff" : "#233040";
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.arc(cx, cy, radius, 0, Math.PI * 2);
  ctx.stroke();

  ctx.strokeStyle = "#1c2836";
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.arc(cx, cy, Math.max(3, radius * deadband), 0, Math.PI * 2);
  ctx.stroke();
  ctx.beginPath();
  ctx.moveTo(cx - radius, cy);
  ctx.lineTo(cx + radius, cy);
  ctx.moveTo(cx, cy - radius);
  ctx.lineTo(cx, cy + radius);
  ctx.stroke();

  ctx.fillStyle = "#8b9bab";
  ctx.font = "10px ui-monospace, monospace";
  ctx.textBaseline = "middle";
  ctx.textAlign = "center";
  ctx.fillText("FWD", cx, cy - radius - 14);
  ctx.fillText("REV", cx, cy + radius + 14);
  ctx.textAlign = "left";
  ctx.fillText("L", cx - radius - 14, cy);
  ctx.textAlign = "right";
  ctx.fillText("R", cx + radius + 14, cy);

  const knobX = cx + stick.x * radius;
  const knobY = cy - stick.y * radius;
  ctx.strokeStyle = active ? "#3fb6ff" : "#2a3a4c";
  ctx.lineWidth = 2;
  ctx.beginPath();
  ctx.moveTo(cx, cy);
  ctx.lineTo(knobX, knobY);
  ctx.stroke();

  const knobRadius = Math.max(9, Math.min(width, height) * 0.045);
  ctx.fillStyle = !controlActive ? "#1e2a36" : magnitude >= 0.85 ? "#ffb020" : active ? "#3fb6ff" : "#2a3a4c";
  ctx.beginPath();
  ctx.arc(knobX, knobY, knobRadius, 0, Math.PI * 2);
  ctx.fill();
  ctx.strokeStyle = "#0b0f14";
  ctx.lineWidth = 3;
  ctx.stroke();

  if (!controlActive) {
    ctx.fillStyle = "#8b9bab";
    ctx.font = "10px ui-monospace, monospace";
    ctx.textAlign = "center";
    ctx.fillText("ARM TO DRIVE", cx, cy + radius * 0.62);
  }

  ui.throttle.textContent = signed(stick.y, 2);
  ui.steer.textContent = signed(stick.x, 2);
  ui.throttle.className = magnitude >= 0.85 ? "warn-text" : "";
  ui.steer.className = magnitude >= 0.85 ? "warn-text" : "";
}

function pointToStick(event) {
  if (!controlActive) return;
  const rect = ui.stick.getBoundingClientRect();
  const radius = Math.min(rect.width, rect.height) * 0.40;
  if (!(radius > 0)) return;
  const dx = event.clientX - rect.left - rect.width / 2;
  const dy = event.clientY - rect.top - rect.height / 2;
  let x = dx / radius;
  let y = -dy / radius;
  const length = Math.hypot(x, y);
  // Snap to centre inside the configured deadband, like the desktop console.
  // The service applies the same deadband before sending, so this only keeps
  // the knob from jumping on a near-centre press.
  const deadband = snapshot?.limits?.deadbandFraction ?? DEFAULT_DEADBAND;
  if (!Number.isFinite(length) || length <= deadband) {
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

function clamp(value, min, max) {
  return Math.min(max, Math.max(min, value));
}

function signed(value, digits = 1) {
  return (value >= 0 ? "+" : "") + value.toFixed(digits);
}

function resetStick() {
  stick.x = 0;
  stick.y = 0;
  stick.pointer = null;
  keys.clear();
  drawStick();
}

function keyboardAxes() {
  if (!controlActive) {
    stick.x = 0;
    stick.y = 0;
    return;
  }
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
      setSnapshot(await api("/api/state"));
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

  ui.logLive.addEventListener("change", () => {
    logLive = ui.logLive.checked;
    if (logLive) refreshLogs();
  });
  ui.logTelemetry.addEventListener("change", () => {
    // Switching the 10 Hz rows changes the cursor space as well, so reload the
    // newest page instead of waiting for the next event.
    startLog();
  });
  ui.logClear.addEventListener("click", () => {
    ui.logList.replaceChildren();
  });

  const canvas = ui.stick;
  canvas.addEventListener("contextmenu", (event) => event.preventDefault());
  canvas.addEventListener("pointerdown", (event) => {
    if (event.pointerType === "mouse" && event.button !== 0) return;
    event.preventDefault();
    canvas.setPointerCapture(event.pointerId);
    stick.pointer = event.pointerId;
    pointToStick(event);
    drawStick();
  });
  canvas.addEventListener("pointermove", (event) => {
    if (stick.pointer !== event.pointerId) return;
    event.preventDefault();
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
  window.addEventListener("resize", redrawCanvases);
  document.addEventListener("visibilitychange", () => {
    if (document.visibilityState !== "visible") resetStick();
    else redrawCanvases();
  });

  ui.netScan.addEventListener("click", scanNetworks);
  ui.netConnect.addEventListener("click", connectNetwork);
  ui.settings.addEventListener("click", () => {
    refreshInterfaces();
    if (!ui.networkDialog.open) ui.networkDialog.showModal();
  });
  ui.networkDialog.addEventListener("click", (event) => {
    if (event.target !== ui.networkDialog) return;
    // Clicks inside the panel's padding must not dismiss it; only the
    // backdrop lies outside the dialog box.
    const box = ui.networkDialog.getBoundingClientRect();
    const outside =
      event.clientX < box.left ||
      event.clientX > box.right ||
      event.clientY < box.top ||
      event.clientY > box.bottom;
    if (outside) ui.networkDialog.close();
  });
  ui.netList.addEventListener("change", () => {
    if (ui.netList.value) ui.netSsid.value = ui.netList.value;
  });
}

// ----------------------------------------------------------------- network

async function refreshInterfaces() {
  if (!loggedIn) return;
  try {
    const data = await api("/api/network");
    const interfaces = data.interfaces || [];
    const wifiLabel = wifiSummary(data.wifi);
    const ethernet = interfaces.find((iface) => iface.name.startsWith("eth") && iface.ipv4);
    const summary = [
      wifiLabel,
      ethernet ? `Ethernet ${ethernet.ipv4}` : "",
    ].filter(Boolean);
    ui.netSummary.textContent = summary.length ? summary.join(" · ") : "no active network";
    ui.netSummary.className =
      "net-summary small " +
      (data.wifi && data.wifi.signal != null ? signalClass(data.wifi.signal) : "");

    const fragment = document.createDocumentFragment();
    for (const iface of interfaces) {
      const row = document.createElement("div");
      row.className = "iface";
      const name = document.createElement("b");
      name.textContent = iface.name;
      const address = document.createElement("span");
      address.className = "addr";
      const wifi = iface.name === "wlan0" ? wifiDetail(data.wifi) : "";
      address.textContent = [iface.state, iface.ipv4, wifi || iface.connection]
        .filter(Boolean)
        .join(" · ");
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

function wifiSummary(wifi) {
  if (!wifi) return "";
  const role = wifi.mode === "access-point" ? "access point" : "station";
  const parts = [`Wi-Fi ${role}`];
  if (wifi.ssid) parts.push(wifi.ssid);
  if (wifi.signal != null) parts.push(`${wifi.signal}% signal`);
  return parts.join(" · ");
}

function wifiDetail(wifi) {
  if (!wifi) return "";
  const parts = [wifi.mode === "access-point" ? "AP" : "station"];
  if (wifi.ssid) parts.push(wifi.ssid);
  if (wifi.signal != null) parts.push(`${wifi.signal}%`);
  return parts.join(" ");
}

function signalClass(signal) {
  if (signal >= 60) return "";
  return signal >= 35 ? "warn-text" : "bad-text";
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
