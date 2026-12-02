// Dashboard client for telemetry_server.py's WebSocket feed.
// Connects to ws://<page-host>:8765 by default (override with ?ws=ws://host:port),
// renders typed {"type": "telemetry"|"ack"|"error"} messages, and sends
// ARM/DISARM/TAKEOFF/LAND/EMERGENCY_STOP:CONFIRM commands back.
// Served by index.html; no build step, load directly in a browser.
document.addEventListener("DOMContentLoaded", () => {

  // =======================
  // WEBSOCKET URL (configurable)
  // =======================
  // Override with ?ws=ws://host:port in the page URL. Defaults to the page's
  // own hostname on port 8765 rather than a hardcoded "localhost", so the
  // dashboard also works when served to another machine on the network.
  const WS_URL =
    new URLSearchParams(location.search).get("ws") ||
    `ws://${location.hostname || "127.0.0.1"}:8765`;

  const RADIO_NAMES = { wifi: "Wi-Fi", lora: "LoRa" };
  const RADIO_COLORS = { wifi: "#2563eb", lora: "#f59e0b" };

  const RECONNECT_MIN_MS = 500;
  const RECONNECT_MAX_MS = 10000;
  const EMERGENCY_CONFIRM_WINDOW_MS = 5000;

  // =======================
  // DOM ELEMENTS
  // =======================
  const roll = document.getElementById("roll");
  const pitch = document.getElementById("pitch");
  const yaw = document.getElementById("yaw");
  const throttle = document.getElementById("throttle");
  const voltage = document.getElementById("voltage");
  const commPath = document.getElementById("commPath");
  const lat = document.getElementById("lat");
  const lng = document.getElementById("lng");
  const logBox = document.getElementById("logBox");
  const video = document.getElementById("cameraFeed");
  const armStatus = document.getElementById("armStatus");
  const flightMode = document.getElementById("flightMode");
  const motorsEl = document.getElementById("motors");
  const staleBanner = document.getElementById("staleBanner");
  const cmdStatus = document.getElementById("cmdStatus");
  const hbDot = document.getElementById("hbDot");
  const hbLabel = document.getElementById("hbLabel");
  const wsDot = document.getElementById("wsDot");
  const emergencyBtn = document.getElementById("emergencyBtn");

  const m1 = document.getElementById("m1");
  const m2 = document.getElementById("m2");
  const m3 = document.getElementById("m3");
  const m4 = document.getElementById("m4");

  if (!logBox) return;

  logBox.innerHTML = "[SYSTEM] Log initialized<br>";

  function log(line) {
    logBox.innerHTML += `[${new Date().toLocaleTimeString()}] ${line}<br>`;
    logBox.scrollTop = logBox.scrollHeight;
  }

  // =======================
  // WEBSOCKET WITH RECONNECT + BACKOFF
  // =======================
  let ws = null;
  let reconnectDelay = RECONNECT_MIN_MS;

  function setWsStatus(connected) {
    if (wsDot) wsDot.style.background = connected ? "#2563eb" : "#dc2626";
    if (commPath) commPath.innerText = connected ? "WebSocket connected" : "WebSocket disconnected";
  }

  function connect() {
    ws = new WebSocket(WS_URL);

    ws.onopen = () => {
      reconnectDelay = RECONNECT_MIN_MS;
      setWsStatus(true);
      log("WebSocket connected");
    };

    ws.onclose = () => {
      setWsStatus(false);
      log(`WebSocket closed — retrying in ${Math.round(reconnectDelay / 1000)}s`);
      setTimeout(connect, reconnectDelay);
      reconnectDelay = Math.min(reconnectDelay * 2, RECONNECT_MAX_MS);
    };

    ws.onerror = () => {
      log("WebSocket error");
    };

    ws.onmessage = (event) => {
      let msg;
      try {
        msg = JSON.parse(event.data);
      } catch (e) {
        log("[WARN] received malformed message from server");
        return;
      }
      handleMessage(msg);
    };
  }

  function handleMessage(msg) {
    switch (msg.type) {
      case "telemetry":
        renderTelemetry(msg.data || {});
        break;
      case "ack":
        renderAck(msg.data || {});
        break;
      case "error":
        renderError(msg.data || {});
        break;
      default:
        log(`[WARN] unknown message type '${msg.type}'`);
    }
  }

  // =======================
  // MAP
  // =======================
  let map = L.map("map").setView([18.5204, 73.8567], 18);

  let mapLayer = L.tileLayer(
    "https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png",
    { maxZoom: 20 }
  ).addTo(map);

  let satLayer = L.tileLayer(
    "https://server.arcgisonline.com/ArcGIS/rest/services/World_Imagery/MapServer/tile/{z}/{y}/{x}",
    { maxZoom: 20 }
  );

  let marker = L.marker([18.5204, 73.8567]).addTo(map);
  let isSatellite = false;

  // =======================
  // TELEMETRY RENDERING
  // =======================
  let lastLogTime = 0;
  let lastRadio = null;
  const LOG_INTERVAL = 1000;

  function renderTelemetry(d) {
    if (d.roll !== undefined) roll.innerText = `${d.roll}°`;
    if (d.pitch !== undefined) pitch.innerText = `${d.pitch}°`;
    if (d.yaw !== undefined) yaw.innerText = `${d.yaw}°`;
    if (d.throttle !== undefined) throttle.innerText = `${d.throttle} PWM`;
    if (d.battery !== undefined) voltage.innerText = `${d.battery} V`;

    if (d.armed) {
      armStatus.innerText = "ARMED";
      armStatus.className = "status armed";
    } else {
      armStatus.innerText = "DISARMED";
      armStatus.className = "status disarmed";
    }

    if (d.mode) flightMode.innerText = d.mode;

    // Which physical link the data is arriving over. radio_link is only set when
    // telemetry comes through the dual-link system (MAVLink_Sim/interface_manager.py).
    if (d.radio_link) {
      commPath.innerText = `Radio: ${RADIO_NAMES[d.radio_link] || d.radio_link}`;
      wsDot.style.background = RADIO_COLORS[d.radio_link] || "#2563eb";
      if (lastRadio && lastRadio !== d.radio_link) {
        log(`[LINK] vehicle switched to ${RADIO_NAMES[d.radio_link] || d.radio_link}`);
      }
      lastRadio = d.radio_link;
    } else if (d.path) {
      commPath.innerText = `Connected via ${d.path}`;
      wsDot.style.background = "#2563eb";
    }

    if (d.motor_pwm) {
      m1.innerText = d.motor_pwm.m1;
      m2.innerText = d.motor_pwm.m2;
      m3.innerText = d.motor_pwm.m3;
      m4.innerText = d.motor_pwm.m4;

      const avgPwm = Math.round(
        (d.motor_pwm.m1 + d.motor_pwm.m2 + d.motor_pwm.m3 + d.motor_pwm.m4) / 4
      );
      const spinning = d.armed && avgPwm > 1050;

      if (!d.armed) {
        motorsEl.innerText = "Stopped";
        motorsEl.style.color = "#dc2626";
      } else if (spinning) {
        motorsEl.innerText = "Spinning";
        motorsEl.style.color = "#22c55e";
      } else {
        motorsEl.innerText = "Idle";
        motorsEl.style.color = "#f59e0b";
      }
    }

    if (d.lat !== null && d.lat !== undefined && d.lng !== null && d.lng !== undefined) {
      lat.innerText = d.lat.toFixed(6);
      lng.innerText = d.lng.toFixed(6);
      marker.setLatLng([d.lat, d.lng]);
      map.setView([d.lat, d.lng], map.getZoom(), { animate: false });
    }

    // ---------- Heartbeat / stale ----------
    if (d.heartbeat) {
      hbDot.style.background = "#22c55e";
      hbLabel.innerText = "Heartbeat OK";
    } else {
      hbDot.style.background = "#dc2626";
      hbLabel.innerText = "Heartbeat LOST";
    }

    if (d.stale) {
      staleBanner.classList.add("visible");
      document.body.classList.add("telemetry-stale");
    } else {
      staleBanner.classList.remove("visible");
      document.body.classList.remove("telemetry-stale");
    }

    const now = Date.now();
    if (now - lastLogTime > LOG_INTERVAL) {
      log(
        `Roll:${d.roll ?? "-"} Pitch:${d.pitch ?? "-"} Yaw:${d.yaw ?? "-"} ` +
        `M1:${d.motor_pwm?.m1 ?? "-"} M2:${d.motor_pwm?.m2 ?? "-"} ` +
        `M3:${d.motor_pwm?.m3 ?? "-"} M4:${d.motor_pwm?.m4 ?? "-"}` +
        (d.stale ? " [STALE]" : "")
      );
      lastLogTime = now;
    }
  }

  // =======================
  // ACK / ERROR RENDERING
  // =======================
  function renderAck(data) {
    const ok = !!data.ok;
    cmdStatus.innerText = `${data.command ?? "command"}: ${ok ? "OK" : "FAILED"} — ${data.message ?? data.result ?? ""}`;
    cmdStatus.className = `cmd-status ${ok ? "cmd-ok" : "cmd-fail"}`;
    log(`[ACK] ${data.command ?? "?"} -> ${ok ? "OK" : "FAILED"} (${data.message ?? data.result ?? ""})`);
  }

  function renderError(data) {
    cmdStatus.innerText = `Error: ${data.message ?? "unknown error"}`;
    cmdStatus.className = "cmd-status cmd-fail";
    log(`[ERROR] ${data.message ?? "unknown error"}`);
  }

  // =======================
  // MAP TOGGLE
  // =======================
  window.toggleMapMode = () => {
    if (isSatellite) {
      map.removeLayer(satLayer);
      map.addLayer(mapLayer);
    } else {
      map.removeLayer(mapLayer);
      map.addLayer(satLayer);
    }
    isSatellite = !isSatellite;
  };

  // =======================
  // CAMERA (local browser webcam, independent of the MAVLink server)
  // =======================
  let camStream = null;

  window.startCamera = async () => {
    if (camStream) return;
    camStream = await navigator.mediaDevices.getUserMedia({ video: true });
    video.srcObject = camStream;
    video.play();
  };

  window.stopCamera = () => {
    if (!camStream) return;
    camStream.getTracks().forEach(t => t.stop());
    camStream = null;
    video.srcObject = null;
  };

  window.toggleFullscreen = () => {
    if (!document.fullscreenElement) {
      video.requestFullscreen();
    } else {
      document.exitFullscreen();
    }
  };

  // =======================
  // COMMAND SENDER
  // =======================
  function sendCommand(cmd) {
    if (!ws || ws.readyState !== WebSocket.OPEN) {
      log("[WARN] WebSocket not ready — command not sent");
      return;
    }
    ws.send(JSON.stringify({ command: cmd }));
    log(`[CMD] ${cmd}`);
  }

  // =======================
  // BUTTON ACTIONS
  // =======================
  window.arm = () => sendCommand("ARM");
  window.disarm = () => sendCommand("DISARM");
  window.takeoff = () => sendCommand("TAKEOFF");
  window.land = () => sendCommand("LAND");

  // Two-step emergency stop: first click arms confirmation, second click
  // within EMERGENCY_CONFIRM_WINDOW_MS sends the actual confirmed command.
  let emergencyArmed = false;
  let emergencyTimer = null;

  window.emergencyClick = () => {
    if (!emergencyArmed) {
      emergencyArmed = true;
      emergencyBtn.innerText = "CONFIRM EMERGENCY STOP?";
      emergencyBtn.classList.add("armed");
      emergencyTimer = setTimeout(() => {
        emergencyArmed = false;
        emergencyBtn.innerText = "EMERGENCY STOP";
        emergencyBtn.classList.remove("armed");
      }, EMERGENCY_CONFIRM_WINDOW_MS);
      return;
    }

    clearTimeout(emergencyTimer);
    emergencyArmed = false;
    emergencyBtn.innerText = "EMERGENCY STOP";
    emergencyBtn.classList.remove("armed");
    sendCommand("EMERGENCY_STOP:CONFIRM");
  };

  connect();
});
