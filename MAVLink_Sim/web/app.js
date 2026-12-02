// Dual-link dashboard client. Polls /api/state (served by dashboard.py) four times a second
// and redraws the page; buttons POST to /api/control. No external libraries.
"use strict";

const POLL_MS = 250;
const CHART_WINDOW_S = 120;
const MAX_HISTORY = 2400;
const COLORS = {
  wifi: "#3b82f6", lora: "#f59e0b", alert: "#ef4444", ok: "#22c55e",
  grid: "#1e2a45", text: "#8b98b4", textStrong: "#e6ebf5", panel: "#0d1526",
};
const LINK_NAMES = { wifi: "Wi-Fi", lora: "LoRa" };

let history = [];
let lastIndex = 0;
let serverId = null;
let latest = null;
let lastEventsKey = "";
let fetchFailures = 0;
let flash = null; // {text, until} -- short-lived message from a button press

const $ = (id) => document.getElementById(id);

// ---------------------------------------------------------------- formatting
function fmtAge(s) {
  if (s === null || s === undefined) return "never";
  if (s < 1) return "just now";
  if (s < 60) return `${s.toFixed(1)} s ago`;
  return `${Math.floor(s / 60)} min ${Math.round(s % 60)} s ago`;
}
function fmtDuration(s) {
  if (s === null || s === undefined) return "";
  if (s < 60) return `${Math.round(s)} s`;
  const m = Math.floor(s / 60);
  return m < 60 ? `${m} min ${Math.round(s % 60)} s` : `${Math.floor(m / 60)} h ${m % 60} min`;
}
function fmtPct(x) { return x === null || x === undefined ? "—" : `${(x * 100).toFixed(x < 0.1 ? 1 : 0)}%`; }
function fmtRate(pps, Bps) {
  if (pps === undefined) return "—";
  const b = Bps >= 1000 ? `${(Bps / 1000).toFixed(1)} kB/s` : `${Bps} B/s`;
  return `${pps} pkt/s · ${b}`;
}
function fmtTime(epoch) {
  return new Date(epoch * 1000).toLocaleTimeString([], { hour12: false });
}
function setText(el, text) { if (el && el.textContent !== text) el.textContent = text; }
function setClass(el, base, extra) {
  const cls = extra ? `${base} ${extra}` : base;
  if (el.className !== cls) el.className = cls;
}

// ---------------------------------------------------------------- polling
async function poll() {
  try {
    const res = await fetch(`/api/state?since=${lastIndex}`, { cache: "no-store" });
    if (!res.ok) throw new Error(`HTTP ${res.status}`);
    const data = await res.json();
    fetchFailures = 0;
    if (data.server_id !== serverId) { // dashboard restarted: its sample counter restarted too
      serverId = data.server_id;
      if (lastIndex !== 0) { history = []; lastIndex = 0; lastEventsKey = ""; }
    }
    for (const s of data.history) history.push(s);
    if (data.history.length) lastIndex = data.history[data.history.length - 1].i;
    if (history.length > MAX_HISTORY) history = history.slice(-MAX_HISTORY);
    latest = data;
    if (data.gcs_ws_port) {
      $("gcsLink").href = `/gcs/?ws=ws://${location.hostname}:${data.gcs_ws_port}`;
    }
    render(data);
  } catch (err) {
    fetchFailures += 1;
    if (fetchFailures >= 3) showBanner("Dashboard server not reachable. Is run_demo.py still running?", "alert");
  } finally {
    setTimeout(poll, POLL_MS);
  }
}

async function control(body, label) {
  try {
    const res = await fetch("/api/control", {
      method: "POST", headers: { "Content-Type": "application/json" }, body: JSON.stringify(body),
    });
    const reply = await res.json().catch(() => ({}));
    if (!res.ok || !reply.ok) throw new Error(reply.error || `HTTP ${res.status}`);
    if (label) flash = { text: label, until: Date.now() + 2500, level: "info" };
  } catch (err) {
    flash = { text: `Control request failed: ${err.message}`, until: Date.now() + 4000, level: "alert" };
  }
  if (latest) render(latest);
}

// ---------------------------------------------------------------- banner + node badges
function showBanner(text, level) {
  const b = $("banner");
  if (!text) { b.hidden = true; return; }
  b.hidden = false;
  setText(b, text);
  setClass(b, "banner", level === "alert" ? "alert" : "");
}

function nodeBadge(el, state) { setClass(el, "node", state); }

function renderBanner(d) {
  const air = d.air, ground = d.ground;
  if (flash && Date.now() < flash.until) return showBanner(flash.text, flash.level);
  if (!air) return showBanner("Waiting for the air node (interface_manager.py) to report…", "warn");
  if (d.air_age > 3) return showBanner(`Air node stopped reporting ${fmtAge(d.air_age)}.`, "alert");
  if (air.state === "BOTH_DOWN") return showBanner("Both links are down: the vehicle is out of contact.", "alert");
  if (!ground) return showBanner("Waiting for the ground node (ground_node.py) to report…", "warn");
  if (d.ground_age > 3) return showBanner(`Ground node stopped reporting ${fmtAge(d.ground_age)}.`, "alert");
  if (!air.vehicle.connected) return showBanner("No flight controller connected to the air node yet (start mock_sitl.py or SITL).", "warn");
  showBanner(null);
}

// ---------------------------------------------------------------- main render
function render(d) {
  const air = d.air, ground = d.ground;
  const airFresh = air && d.air_age !== null && d.air_age < 3;
  const groundFresh = ground && d.ground_age !== null && d.ground_age < 3;

  nodeBadge($("nodeAir"), airFresh ? "on" : air ? "bad" : "");
  nodeBadge($("nodeGround"), groundFresh ? "on" : ground ? "bad" : "");
  const gcsHb = groundFresh ? ground.gcs.vehicle_hb_age : null;
  nodeBadge($("nodeGcs"), gcsHb === null ? (groundFresh ? "bad" : "") : gcsHb < 3 ? "on" : "bad");

  renderBanner(d);
  renderHero(air, airFresh, ground, groundFresh);
  for (const key of ["wifi", "lora"]) renderLink(key, air, airFresh, ground);
  renderGround(ground, groundFresh);
  renderCommand(air, ground);
  renderEvents(d.events);
  drawMap(air);
  drawChart(air);
}

function renderHero(air, airFresh, ground, groundFresh) {
  const hero = $("hero");
  if (!air) {
    setClass(hero, "card hero", "");
    return;
  }
  const down = air.state === "BOTH_DOWN" || !airFresh;
  setClass(hero, "card hero", down ? "down" : `on-${air.active}`);
  setText($("activeName"), down && air.state === "BOTH_DOWN" ? "No link" : LINK_NAMES[air.active]);
  const pill = $("statePill");
  setText(pill, air.state.replace("_", " "));
  setClass(pill, "pill", { OK: "ok", DEGRADED: "warn", BOTH_DOWN: "alert" }[air.state] || "");
  setText($("activeFor"), air.state === "WAITING" ? "" : `on ${LINK_NAMES[air.active]} for ${fmtDuration(air.active_for)}`);
  setText($("reason"), air.reason);
  const dist = air.vehicle.connected ? `${Math.round(air.vehicle.distance)} m` : "—";
  setText($("distance"), dist);
  setText($("switches"), String(air.switches));
  setText($("gcsHb"), groundFresh ? fmtAge(ground.gcs.vehicle_hb_age) : "—");
}

function renderLink(key, air, airFresh, ground) {
  const card = $(`link-${key}`);
  const f = (name) => card.querySelector(`[data-f="${name}"]`);
  if (!air) return;
  const L = air.links[key];
  const cfg = air.config;
  const isActive = air.active === key;
  let chip, chipCls;
  if (L.jammed) { chip = "JAMMED"; chipCls = "alert"; }
  else if (!L.alive) { chip = L.heard_age === null ? "NOT HEARD" : "DOWN"; chipCls = "alert"; }
  else if (isActive) { chip = "ACTIVE"; chipCls = key; }
  else { chip = "STANDBY"; chipCls = "ok"; }
  setText(f("chip"), chip);
  setClass(f("chip"), "chip", chipCls);
  setClass(card, `card link ${key}`, [isActive ? "is-active" : "", !L.alive && airFresh ? "is-down" : ""].join(" ").trim());

  setText(f("rssi"), L.jammed ? "jammed" : L.rssi.toFixed(1));
  // Bar scale: Wi-Fi -100..-30 dBm, LoRa -140..-40 dBm.
  const [lo, hi] = key === "wifi" ? [-100, -30] : [-140, -40];
  const frac = Math.max(0, Math.min(1, (L.rssi - lo) / (hi - lo)));
  const bar = f("rssiBar");
  bar.style.width = `${(frac * 100).toFixed(1)}%`;
  let barColor = COLORS.ok;
  if (key === "wifi") {
    if (L.rssi < cfg.rssi_threshold) barColor = COLORS.alert;
    else if (L.rssi < cfg.rssi_threshold + cfg.hysteresis) barColor = COLORS.lora;
    const mark = f("thrMark");
    mark.style.display = "block";
    mark.style.left = `${((cfg.rssi_threshold - lo) / (hi - lo) * 100).toFixed(1)}%`;
    mark.title = `switch threshold ${cfg.rssi_threshold} dBm`;
  } else if (L.model_loss > 0.3) {
    barColor = COLORS.alert;
  }
  if (L.jammed) barColor = COLORS.alert;
  bar.style.background = barColor;

  setText(f("measLoss"), L.meas_loss === null ? "—" : fmtPct(L.meas_loss));
  setText(f("modelLoss"), fmtPct(L.model_loss));
  setText(f("heard"), fmtAge(L.heard_age));
  setText(f("tx"), fmtRate(L.tx_pps, L.tx_Bps));
  setText(f("drops"), `${L.tx_drop_loss + L.rx_drop_loss} / ${L.tx_drop_bw}`);
  const g = ground && ground.links[key];
  setText(f("first"), g ? `${g.first_arrivals} pkts` : "—");

  if (L.utilization === null || L.utilization === undefined) {
    setText(f("utilText"), "—");
  } else {
    const cap = L.capacity_Bps >= 1e5 ? `${(L.capacity_Bps * 8 / 1e6).toFixed(0)} Mbit/s`
      : `${Math.round(L.capacity_Bps)} B/s`;
    setText(f("utilText"), `${fmtPct(L.utilization)} of ${cap}`);
    const ub = f("utilBar");
    ub.style.width = `${Math.min(100, L.utilization * 100).toFixed(1)}%`;
    ub.style.background = L.utilization > 0.85 ? COLORS.alert : L.utilization > 0.6 ? COLORS.lora : COLORS.ok;
  }

  const btn = f("jamBtn");
  setText(btn, `${L.jammed ? "Unjam" : "Jam"} ${LINK_NAMES[key]}`);
  setClass(btn, "btn jam", L.jammed ? "jammed" : "");
  btn.dataset.jammed = L.jammed ? "1" : "0";
}

function renderGround(ground, fresh) {
  const chip = $("gcsChip");
  if (!ground) { setText(chip, "—"); setClass(chip, "chip", ""); return; }
  const g = ground.gcs;
  if (g.vehicle_hb_age === null) { setText(chip, "WAITING"); setClass(chip, "chip", ""); }
  else if (g.vehicle_hb_age < 3 && fresh) { setText(chip, "RECEIVING"); setClass(chip, "chip", "ok"); }
  else { setText(chip, "LOST"); setClass(chip, "chip", "alert"); }
  setText($("gcsAddr"), `udp ${g.gcs_addr}`);
  setText($("gcsHb2"), fmtAge(g.vehicle_hb_age));
  setText($("gcsPos"), fmtAge(g.position_age));
  setText($("gcsRadio"), g.radio_link ? LINK_NAMES[g.radio_link] : "—");
  setText($("gcsUnique"), String(ground.dedup.unique));
  setText($("gcsDup"), String(ground.dedup.duplicates));
  setText($("gcsApp"), g.app_connected ? "yes (sending to the vehicle)" : "no");
}

function renderCommand(air, ground) {
  const chip = $("vehicleChip");
  if (air && air.vehicle.connected) {
    const armed = air.vehicle.armed;
    setText(chip, armed ? "ARMED" : "DISARMED");
    setClass(chip, "chip", armed ? "warn" : "ok");
    const v = air.vehicle;
    const parts = [v.mode, `${v.alt.toFixed(0)} m alt`];
    if (v.battery !== null) parts.push(`${v.battery.toFixed(1)} V`);
    setText($("vehicleInfo"), parts.join(" · "));
  } else {
    setText(chip, "NO FC");
    setClass(chip, "chip", "alert");
    setText($("vehicleInfo"), "flight controller not connected");
  }
  const ack = ground && ground.last_ack;
  setText($("lastAck"), ack ? `${ack.command} → ${ack.result} (via ${ack.via}, ${fmtAge(ack.age)})` : "none yet");
  if (air) {
    setText($("upFwd"), `${air.stats.uplink_forwarded} (${air.stats.uplink_commands} commands)`);
    setText($("upDup"), String(air.stats.uplink_duplicates));
    setText($("loraHz"), String(air.config.lora_hz));
    const t = $("throttleToggle");
    if (document.activeElement !== t) t.checked = air.lora_throttle;
  }
}

function renderEvents(events) {
  const key = events.length ? `${events.length}:${events[events.length - 1].t}:${events[events.length - 1].text}` : "";
  if (key === lastEventsKey) return;
  lastEventsKey = key;
  const list = $("events");
  list.textContent = "";
  if (!events.length) {
    const li = document.createElement("li");
    li.className = "empty";
    li.textContent = "No events yet.";
    list.appendChild(li);
  }
  for (let i = events.length - 1; i >= 0; i--) {
    const e = events[i];
    const li = document.createElement("li");
    li.className = `ev-${e.level || "info"}`;
    const time = document.createElement("time");
    time.textContent = fmtTime(e.t);
    const src = document.createElement("span");
    src.className = "src";
    src.textContent = e.source;
    const msg = document.createElement("span");
    msg.className = "msg";
    msg.textContent = e.text;
    li.append(time, src, msg);
    list.appendChild(li);
  }
  setText($("eventCount"), `${events.length} shown`);
}

// ---------------------------------------------------------------- canvases
function prepCanvas(canvas) {
  const dpr = window.devicePixelRatio || 1;
  const w = canvas.clientWidth, h = canvas.clientHeight;
  if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
    canvas.width = Math.round(w * dpr);
    canvas.height = Math.round(h * dpr);
  }
  const ctx = canvas.getContext("2d");
  ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
  ctx.clearRect(0, 0, w, h);
  return { ctx, w, h };
}

function niceStep(range) {
  const raw = range / 4;
  const p = Math.pow(10, Math.floor(Math.log10(raw)));
  for (const m of [1, 2, 2.5, 5, 10]) if (raw <= m * p) return m * p;
  return 10 * p;
}

function drawMap(air) {
  const { ctx, w, h } = prepCanvas($("mapCanvas"));
  const cx = w / 2, cy = h / 2;
  const switchR = air ? air.config.wifi_switch_range_m : 100;
  const recoverR = air ? air.config.wifi_recover_range_m : 56;
  setText($("ringLabel"), `Wi-Fi switch range ≈ ${switchR} m (return inside ${recoverR} m)`);

  let maxD = switchR * 1.3;
  for (const s of history) if (s.d !== null && s.d !== undefined) maxD = Math.max(maxD, s.d * 1.15);
  const scale = (Math.min(w, h) / 2 - 18) / maxD;

  // Distance grid
  ctx.font = "11px system-ui, sans-serif";
  const step = niceStep(maxD);
  for (let r = step; r <= maxD; r += step) {
    ctx.beginPath();
    ctx.arc(cx, cy, r * scale, 0, Math.PI * 2);
    ctx.strokeStyle = COLORS.grid;
    ctx.lineWidth = 1;
    ctx.setLineDash([]);
    ctx.stroke();
    ctx.fillStyle = COLORS.text;
    ctx.fillText(`${Math.round(r)} m`, cx + 4, cy - r * scale - 3);
  }
  ctx.beginPath();
  ctx.moveTo(cx, 8); ctx.lineTo(cx, h - 8); ctx.moveTo(8, cy); ctx.lineTo(w - 8, cy);
  ctx.strokeStyle = COLORS.grid;
  ctx.stroke();

  // Wi-Fi coverage: shaded disc to the switch range, dashed ring, dotted return ring
  ctx.beginPath();
  ctx.arc(cx, cy, switchR * scale, 0, Math.PI * 2);
  ctx.fillStyle = "rgba(59,130,246,0.07)";
  ctx.fill();
  ctx.setLineDash([6, 5]);
  ctx.strokeStyle = COLORS.wifi;
  ctx.lineWidth = 1.5;
  ctx.stroke();
  ctx.beginPath();
  ctx.arc(cx, cy, recoverR * scale, 0, Math.PI * 2);
  ctx.setLineDash([2, 4]);
  ctx.strokeStyle = "rgba(59,130,246,0.55)";
  ctx.lineWidth = 1;
  ctx.stroke();
  ctx.setLineDash([]);

  // Trail, coloured by the link that was active at the time
  ctx.lineWidth = 2.5;
  ctx.lineCap = "round";
  let prev = null;
  for (const s of history) {
    if (s.x === null || s.x === undefined) { prev = null; continue; }
    const p = { x: cx + s.x * scale, y: cy - s.y * scale };
    if (prev) {
      ctx.beginPath();
      ctx.moveTo(prev.x, prev.y);
      ctx.lineTo(p.x, p.y);
      ctx.strokeStyle = s.state === "BOTH_DOWN" ? COLORS.alert : COLORS[s.active] || COLORS.text;
      ctx.stroke();
    }
    prev = p;
  }

  // Home (ground station) marker
  ctx.fillStyle = COLORS.textStrong;
  ctx.fillRect(cx - 5, cy - 5, 10, 10);
  ctx.fillStyle = COLORS.text;
  ctx.fillText("GCS / home", cx + 8, cy + 14);

  // North marker
  ctx.fillStyle = COLORS.text;
  ctx.font = "bold 11px system-ui, sans-serif";
  ctx.fillText("N ↑", w - 30, 18);

  // Vehicle
  if (air && air.vehicle.connected) {
    const vx = cx + air.vehicle.x * scale, vy = cy - air.vehicle.y * scale;
    const color = air.state === "BOTH_DOWN" ? COLORS.alert : COLORS[air.active];
    ctx.beginPath();
    ctx.arc(vx, vy, 11, 0, Math.PI * 2);
    ctx.fillStyle = color + "33";
    ctx.fill();
    ctx.beginPath();
    ctx.arc(vx, vy, 5.5, 0, Math.PI * 2);
    ctx.fillStyle = color;
    ctx.fill();
    ctx.strokeStyle = COLORS.textStrong;
    ctx.lineWidth = 1.5;
    ctx.stroke();
    ctx.font = "12px system-ui, sans-serif";
    ctx.fillStyle = COLORS.textStrong;
    const label = `${Math.round(air.vehicle.distance)} m`;
    const lx = Math.min(vx + 12, w - ctx.measureText(label).width - 6);
    ctx.fillText(label, lx, vy - 10);
  } else {
    ctx.fillStyle = COLORS.text;
    ctx.font = "13px system-ui, sans-serif";
    ctx.textAlign = "center";
    ctx.fillText("Waiting for vehicle position…", cx, cy + 40);
    ctx.textAlign = "left";
  }
}

function drawChart(air) {
  const { ctx, w, h } = prepCanvas($("chartCanvas"));
  const pad = { l: 44, r: 12, t: 12, b: 24 };
  const pw = w - pad.l - pad.r, ph = h - pad.t - pad.b;
  const tEnd = history.length ? history[history.length - 1].t : Date.now() / 1000;
  const tStart = tEnd - CHART_WINDOW_S;
  const samples = history.filter((s) => s.t >= tStart);

  let yMin = -100, yMax = -30;
  for (const s of samples) {
    if (s.lr !== null && s.lr !== undefined) yMin = Math.min(yMin, Math.floor((s.lr - 5) / 10) * 10);
    if (s.wr !== null && s.wr !== undefined) yMax = Math.max(yMax, Math.ceil((s.wr + 5) / 10) * 10);
  }
  const X = (t) => pad.l + ((t - tStart) / CHART_WINDOW_S) * pw;
  const Y = (v) => pad.t + ((yMax - v) / (yMax - yMin)) * ph;

  // Active-link background bands
  for (let i = 0; i < samples.length; i++) {
    const s = samples[i];
    const x0 = X(s.t);
    const x1 = i + 1 < samples.length ? X(samples[i + 1].t) : X(tEnd);
    ctx.fillStyle = s.state === "BOTH_DOWN" ? "rgba(239,68,68,0.16)"
      : s.active === "lora" ? "rgba(245,158,11,0.10)" : "rgba(59,130,246,0.07)";
    ctx.fillRect(x0, pad.t, Math.max(1, x1 - x0 + 0.5), ph);
  }

  // Grid + axes labels
  ctx.font = "11px system-ui, sans-serif";
  ctx.fillStyle = COLORS.text;
  ctx.strokeStyle = COLORS.grid;
  ctx.lineWidth = 1;
  for (let v = yMax; v >= yMin; v -= 10) {
    ctx.beginPath();
    ctx.moveTo(pad.l, Y(v)); ctx.lineTo(w - pad.r, Y(v));
    ctx.stroke();
    ctx.fillText(`${v}`, 8, Y(v) + 4);
  }
  for (let ago = 0; ago <= CHART_WINDOW_S; ago += 30) {
    const x = X(tEnd - ago);
    ctx.fillText(ago === 0 ? "now" : `-${ago}s`, Math.min(x - 10, w - pad.r - 22), h - 7);
  }

  // Thresholds
  if (air) {
    const thr = air.config.rssi_threshold, rec = thr + air.config.hysteresis;
    ctx.setLineDash([6, 4]);
    ctx.strokeStyle = COLORS.alert;
    ctx.beginPath(); ctx.moveTo(pad.l, Y(thr)); ctx.lineTo(w - pad.r, Y(thr)); ctx.stroke();
    ctx.strokeStyle = "rgba(34,197,94,0.7)";
    ctx.beginPath(); ctx.moveTo(pad.l, Y(rec)); ctx.lineTo(w - pad.r, Y(rec)); ctx.stroke();
    ctx.setLineDash([]);
    const tag = (text, y, color) => {
      const tw = ctx.measureText(text).width + 10;
      ctx.fillStyle = "rgba(13,21,38,0.85)";
      ctx.fillRect(pad.l + 4, y - 8, tw, 16);
      ctx.fillStyle = color;
      ctx.fillText(text, pad.l + 9, y + 4);
    };
    tag(`leave Wi-Fi below ${thr} dBm`, Y(thr) + 10, "#f87171");
    tag(`return to Wi-Fi above ${rec} dBm`, Y(rec) - 10, "#4ade80");
  }

  // RSSI lines
  const line = (field, color) => {
    ctx.beginPath();
    let started = false;
    for (const s of samples) {
      const v = s[field];
      if (v === null || v === undefined) { started = false; continue; }
      if (!started) { ctx.moveTo(X(s.t), Y(v)); started = true; } else ctx.lineTo(X(s.t), Y(v));
    }
    ctx.strokeStyle = color;
    ctx.lineWidth = 2;
    ctx.stroke();
  };
  line("lr", COLORS.lora);
  line("wr", COLORS.wifi);

  ctx.fillStyle = COLORS.text;
  if (!samples.length) {
    ctx.textAlign = "center";
    ctx.font = "13px system-ui, sans-serif";
    ctx.fillText("Waiting for data…", pad.l + pw / 2, pad.t + ph / 2);
    ctx.textAlign = "left";
  }
}

// ---------------------------------------------------------------- controls
document.querySelectorAll(".btn.jam").forEach((btn) => {
  btn.addEventListener("click", () => {
    const link = btn.dataset.link;
    const jam = btn.dataset.jammed !== "1";
    control({ target: "air", action: "jam", link, value: jam },
      `${jam ? "Jamming" : "Un-jamming"} ${LINK_NAMES[link]}…`);
  });
});
$("btnArm").addEventListener("click", () =>
  control({ target: "ground", action: "command", command: "ARM" }, "ARM sent on both links…"));
$("btnDisarm").addEventListener("click", () =>
  control({ target: "ground", action: "command", command: "DISARM" }, "DISARM sent on both links…"));
$("throttleToggle").addEventListener("change", (e) => {
  control({ target: "air", action: "lora_throttle", value: e.target.checked },
    `LoRa telemetry limit ${e.target.checked ? "on" : "off"}`);
  e.target.blur();
});
window.addEventListener("resize", () => { if (latest) { drawMap(latest.air); drawChart(latest.air); } });

poll();
