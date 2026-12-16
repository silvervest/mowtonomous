// Mower RC page. Hold-to-drive: the wheels only move while a finger is on the pad
// and heartbeats (every 100 ms) keep arriving at the IOTA. Lifting the finger,
// hiding the page or losing the connection stops the mower.
"use strict";

const HEARTBEAT_MS = 100;
const params = new URLSearchParams(location.search);
if (params.get("token")) {
  localStorage.setItem("mowerToken", params.get("token"));
  history.replaceState(null, "", location.pathname);   // keep the token out of the address bar
}
// Optional: only needed if the service has a token set in /etc/mower-rc.toml.
const token = localStorage.getItem("mowerToken") || "";

const $ = (id) => document.getElementById(id);
const pad = $("pad"), knob = $("knob");

let ws = null;
let hold = false, fwd = 0, turn = 0;
let cap = Number($("cap").value) / 100;

// ---- connection ----------------------------------------------------------
function connect() {
  const proto = location.protocol === "https:" ? "wss" : "ws";
  const q = token ? `?token=${encodeURIComponent(token)}` : "";
  ws = new WebSocket(`${proto}://${location.host}/ws${q}`);
  ws.onopen = () => setPill("conn", "connected", "ok");
  ws.onclose = () => {
    setPill("conn", "offline", "bad");
    setPill("ctrl", "—", "");
    setTimeout(connect, 1000);
  };
  ws.onmessage = (ev) => {
    const m = JSON.parse(ev.data);
    if (m.t === "tele") showTelemetry(m);
  };
}

function send(obj) {
  if (ws && ws.readyState === WebSocket.OPEN) ws.send(JSON.stringify(obj));
}

setInterval(() => send({ t: "hb", fwd, turn, hold, cap }), HEARTBEAT_MS);

function stopAll() {
  hold = false; fwd = 0; turn = 0;
  centreKnob();
  send({ t: "stop" });
}

document.addEventListener("visibilitychange", () => {
  if (document.hidden) { stopAll(); send({ t: "release" }); }
});
window.addEventListener("pagehide", () => { stopAll(); send({ t: "release" }); });

// ---- joystick ------------------------------------------------------------
let activePointer = null;

function updateFromPointer(e) {
  const r = pad.getBoundingClientRect();
  const radius = r.width / 2;
  let dx = (e.clientX - (r.left + radius)) / radius;
  let dy = (e.clientY - (r.top + radius)) / radius;
  const len = Math.hypot(dx, dy);
  if (len > 1) { dx /= len; dy /= len; }
  fwd = -dy;          // up = forward
  turn = -dx;         // left = positive turn
  const k = knob.offsetWidth / 2;
  knob.style.left = `${radius + dx * radius * 0.75 - k}px`;
  knob.style.top = `${radius + dy * radius * 0.75 - k}px`;
}

function centreKnob() {
  knob.style.left = "33%"; knob.style.top = "33%";
  pad.classList.remove("active");
}

pad.addEventListener("pointerdown", (e) => {
  if (activePointer !== null) return;
  activePointer = e.pointerId;
  pad.setPointerCapture(e.pointerId);
  hold = true;
  pad.classList.add("active");
  updateFromPointer(e);
});
pad.addEventListener("pointermove", (e) => {
  if (e.pointerId === activePointer) updateFromPointer(e);
});
for (const ev of ["pointerup", "pointercancel", "lostpointercapture"]) {
  pad.addEventListener(ev, (e) => {
    if (e.pointerId !== activePointer) return;
    activePointer = null;
    hold = false; fwd = 0; turn = 0;
    centreKnob();
    send({ t: "hb", fwd, turn, hold, cap });   // don't wait for the next tick
  });
}

$("stop").addEventListener("pointerdown", (e) => { e.preventDefault(); stopAll(); });for (const id of ["idle-brake", "idle-hold", "idle-free"]) {
  $(id).addEventListener("click", (e) => send({ t: "idle", mode: e.currentTarget.dataset.mode }));
}
$("cap").addEventListener("input", (e) => {
  cap = Number(e.target.value) / 100;
  $("capv").textContent = `${e.target.value}%`;
});

// ---- telemetry -----------------------------------------------------------
function setPill(id, text, cls) {
  const el = $(id);
  el.textContent = text;
  el.className = "pill" + (cls ? " " + cls : "");
}

function showTelemetry(m) {
  const ctrlText = { you: "you're driving", other: "another phone is driving", none: "no driver" };
  setPill("ctrl", ctrlText[m.control] || m.control,
          m.control === "you" ? (m.link_ok ? "ok" : "warn") : m.control === "other" ? "warn" : "");
  for (const mode of ["brake", "hold", "free"]) {
    $(`idle-${mode}`).classList.toggle("on", m.idle === mode);
  }
  let volts = null;
  for (const side of ["left", "right"]) {
    const w = m.wheels[side];
    const dl = document.querySelector(`#w-${side} dl`);
    const rows = [];
    if (!w.port_open) {
      rows.push(["status", "no port"]);
    } else if (!w.online || !w.tele) {
      rows.push(["status", "no reply"]);
    } else {
      const t = w.tele;
      volts = volts ?? t.volts;
      rows.push(["speed", `${t.mps.toFixed(2)} m/s`]);
      rows.push(["rpm", t.rpm.toFixed(1)]);
      rows.push(["current", `${t.amps.toFixed(2)} A`]);
      rows.push(["fault", t.fault, t.fault !== "none"]);
    }
    const actionText = { release: "freewheel", hold: "hold", brake: "brake" };
    rows.push(["command", actionText[w.action] || `${w.command.toFixed(2)} m/s`]);
    dl.innerHTML = rows.map(([k, v, bad]) =>
      `<dt>${k}</dt><dd${bad ? ' class="fault"' : ""}>${v}</dd>`).join("");
  }
  $("volts").textContent = volts === null ? "— V" : `${volts.toFixed(1)} V`;
}

connect();
