/*
 * MavScope dashboard logic.
 *
 * Three jobs, in order of importance:
 *
 *   1. Draw the artificial horizon from the latest ATTITUDE values.
 *   2. Put every other decoded value on screen, with `--` for anything the
 *      vehicle has not reported.
 *   3. Drive the Start/Stop controls, which call into Rust.
 *
 * There is no framework and no build step. Tauri is configured with
 * `withGlobalTauri: true`, which exposes the same API the `@tauri-apps/api`
 * package would provide as `window.__TAURI__`. That keeps the whole app a
 * `cargo build` away from running, with no node_modules to explain or audit.
 *
 * Data arrives as events, never by polling: Rust pushes one `SessionView` at a
 * time, and this file only ever renders the most recent one.
 */
"use strict";

const TELEMETRY_EVENT = "mavscope://telemetry";
const STOPPED_EVENT = "mavscope://stopped";

/** Shown wherever the vehicle has not reported a value. */
const DASH = "--";

const bridge = window.__TAURI__ ?? null;
const invoke = bridge?.core?.invoke ?? null;
const listen = bridge?.event?.listen ?? null;

const el = {};
for (const id of [
  "status",
  "status-text",
  "port",
  "listen",
  "stop",
  "horizon",
  "roll",
  "pitch",
  "yaw",
  "autopilot",
  "vehicle-type",
  "system-status",
  "mode",
  "armed",
  "position-source",
  "position-lat",
  "position-lon",
  "position-alt",
  "position-rel",
  "position-heading",
  "airspeed",
  "groundspeed",
  "climb",
  "throttle",
  "voltage",
  "current",
  "remaining",
  "fix",
  "satellites",
  "hdop",
  "datagrams",
  "frames",
  "crc-errors",
  "decode-errors",
  "unknown-id",
  "messages",
  "verify",
  "verify-item",
  "age",
  "alertbar",
  "alert-text",
]) {
  el[id] = document.getElementById(id);
}

const ctx = el.horizon.getContext("2d");

/** Whether the Rust side believes a receive loop is running. */
let running = false;

/** Wall-clock time of the last telemetry event, in milliseconds. */
let lastEventAt = 0;

/** The port the running receiver actually bound, for the status label. */
let activePort = null;

/** The attitude most recently drawn, so a window resize can repaint at once. */
let lastAttitude = null;

/** The most recent payload, kept so the ticking clock can re-render alerts. */
let lastView = null;

/* ------------------------------------------------------------------ */
/* formatting                                                          */
/* ------------------------------------------------------------------ */

/**
 * A fixed-point number, or `--` when the value is absent.
 *
 * `null` and `undefined` both mean "not reported", and neither may be rendered
 * as `0`: on a battery gauge those are opposite statements. `Number.isFinite`
 * also rejects `NaN` and `Infinity`, which would otherwise print as "NaN" and
 * look like a value.
 */
function num(value, digits = 1) {
  return typeof value === "number" && Number.isFinite(value)
    ? value.toFixed(digits)
    : DASH;
}

/** A fixed-point number with an explicit sign, for climb rate and pitch. */
function signed(value, digits = 1) {
  const text = num(value, digits);
  return text !== DASH && value > 0 ? `+${text}` : text;
}

/** A whole number, or `--`. */
function count(value) {
  return typeof value === "number" && Number.isFinite(value)
    ? String(Math.round(value))
    : DASH;
}

/** A value with a unit, or a bare `--`. */
function withUnit(value, digits, unit) {
  const text = num(value, digits);
  return text === DASH ? DASH : `${text} ${unit}`;
}

/* ------------------------------------------------------------------ */
/* rendering                                                           */
/* ------------------------------------------------------------------ */

/**
 * Put one payload on screen.
 *
 * Written as a straight projection: every field is copied, never derived, so
 * the window cannot show a number that the terminal's snapshot would disagree
 * with. The one deliberate exception is position, which prefers the fused
 * `GLOBAL_POSITION_INT` estimate and falls back to raw GPS coordinates - and
 * says which it used, because "12.97, 77.59" from a GPS receiver and from a
 * Kalman filter are not interchangeable.
 */
function render(view) {
  if (!view) {
    return;
  }
  lastView = view;

  const hb = view.heartbeat;
  el.autopilot.textContent = hb ? hb.autopilot : DASH;
  el["vehicle-type"].textContent = hb ? hb.vehicleType : DASH;
  el["system-status"].textContent = hb ? hb.systemStatus : DASH;
  el.mode.textContent = hb ? hb.mode : DASH;
  el.armed.textContent = hb ? (hb.armed ? "armed" : "disarmed") : DASH;
  el.armed.dataset.armed = hb && hb.armed ? "true" : "false";

  const att = view.attitude;
  el.roll.textContent = att ? `${signed(att.rollDeg)}°` : DASH;
  el.pitch.textContent = att ? `${signed(att.pitchDeg)}°` : DASH;
  el.yaw.textContent = att ? `${num(att.yawDeg)}°` : DASH;
  lastAttitude = att ?? null;
  drawHorizon(lastAttitude);

  const pos = view.position;
  const gps = view.gps;
  el["position-source"].textContent = pos ? "fused" : gps ? "gps raw" : DASH;
  el["position-lat"].textContent = num(pos ? pos.latDeg : gps ? gps.latDeg : null, 6);
  el["position-lon"].textContent = num(pos ? pos.lonDeg : gps ? gps.lonDeg : null, 6);
  el["position-alt"].textContent = withUnit(
    pos ? pos.altM : gps ? gps.altM : null,
    1,
    "m"
  );
  el["position-rel"].textContent = pos ? withUnit(pos.relativeAltM, 1, "m") : DASH;
  el["position-heading"].textContent = pos
    ? withUnit(pos.headingDeg, 1, "°")
    : DASH;

  const flight = view.flight;
  el.airspeed.textContent = flight ? withUnit(flight.airspeedMs, 1, "m/s") : DASH;
  el.groundspeed.textContent = flight
    ? withUnit(flight.groundspeedMs, 1, "m/s")
    : DASH;
  el.climb.textContent = flight ? `${signed(flight.climbMs)} m/s` : DASH;
  el.throttle.textContent = flight ? `${num(flight.throttlePct, 0)} %` : DASH;

  const battery = view.battery;
  el.voltage.textContent = battery ? withUnit(battery.voltageV, 1, "V") : DASH;
  el.current.textContent = battery ? withUnit(battery.currentA, 1, "A") : DASH;
  el.remaining.textContent = battery
    ? `${num(battery.remainingPct, 0)} %`
    : DASH;

  el.fix.textContent = gps ? gps.fix : DASH;
  el.satellites.textContent = gps ? count(gps.satellites) : DASH;
  el.hdop.textContent = gps ? num(gps.hdop, 1) : DASH;

  const link = view.link;
  el.datagrams.textContent = count(link.datagrams);
  el.frames.textContent = count(link.frames);
  el["crc-errors"].textContent = count(link.crcErrors);
  el["decode-errors"].textContent = count(link.decodeErrors);
  el["unknown-id"].textContent = count(link.unknownMsgid);

  const messages = view.messages;
  el.messages.textContent =
    messages.other > 0
      ? `${count(messages.tracked)} (+${count(messages.other)} other)`
      : count(messages.tracked);

  const verify = view.verify;
  el.verify.textContent =
    verify.mismatches > 0
      ? `${count(verify.mismatches)} BAD${verify.lastMismatch ? ` (${verify.lastMismatch})` : ""}`
      : `${count(verify.checks)} agreed`;
  el["verify-item"].dataset.state = verify.mismatches > 0 ? "bad" : "ok";
}

/**
 * Draw the attitude indicator.
 *
 * The canvas is a fixed-size bitmap stretched by CSS, so drawing at its
 * attribute size would blur on a HiDPI screen and on any window wider than
 * 380px. Instead the backing store is resized to the displayed size times the
 * device pixel ratio, and every coordinate below is expressed in CSS pixels
 * after a matching transform. `k` scales stroke widths and font sizes so the
 * instrument looks the same at 320px and at 520px.
 *
 * The instrument is a circle clipped once, and everything inside it is drawn in
 * a rotated, translated coordinate system: translate by the pitch (so the
 * horizon slides up when the nose goes down) and rotate by the roll. The
 * aircraft symbol and the roll pointer are then drawn *outside* that
 * transformation, because they are fixed to the airframe, not to the world.
 */
function drawHorizon(attitude) {
  const dpr = window.devicePixelRatio || 1;
  const cssSize = el.horizon.getBoundingClientRect().width;
  if (cssSize < 1) {
    return;
  }

  const pixels = Math.round(cssSize * dpr);
  if (el.horizon.width !== pixels || el.horizon.height !== pixels) {
    el.horizon.width = pixels;
    el.horizon.height = pixels;
  }

  // Everything below is in CSS pixels; the transform maps them onto the
  // higher-resolution backing store.
  const scale = pixels / cssSize;
  ctx.setTransform(scale, 0, 0, scale, 0, 0);

  const cx = cssSize / 2;
  const cy = cssSize / 2;
  const radius = cssSize / 2 - 12;

  const pitch = attitude ? attitude.pitchDeg : 0;
  const roll = attitude ? attitude.rollDeg : 0;

  // Scale for stroke widths and type: the instrument must look the same at
  // 320px and at 520px.
  const k = cssSize / 380;
  const pixelsPerDegree = 3.1 * k;

  ctx.clearRect(0, 0, cssSize, cssSize);

  ctx.beginPath();
  ctx.arc(cx, cy, radius, 0, Math.PI * 2);
  ctx.fillStyle = "#0d141c";
  ctx.fill();

  ctx.save();
  ctx.beginPath();
  ctx.arc(cx, cy, radius - 2, 0, Math.PI * 2);
  ctx.clip();

  // No attitude yet means no horizon to draw. Showing a level blue-and-brown
  // instrument with a "no data" caption would be a lie at a glance - it looks
  // exactly like a perfectly level aircraft - so the world is omitted entirely
  // and only the airframe symbol is drawn on an empty disc.
  if (attitude) {
    ctx.save();
    ctx.translate(cx, cy + pitch * pixelsPerDegree);
    ctx.rotate((-roll * Math.PI) / 180);

    // The world is drawn far larger than the instrument so no edge is ever
    // visible inside the clip, whatever the attitude.
    const span = radius * 4;
    ctx.fillStyle = "#17324e";
    ctx.fillRect(-span, -span, span * 2, span);
    ctx.fillStyle = "#3a2f21";
    ctx.fillRect(-span, 0, span * 2, span);

    ctx.strokeStyle = "rgba(232, 238, 245, 0.9)";
    ctx.lineWidth = 2 * k;
    ctx.beginPath();
    ctx.moveTo(-span, 0);
    ctx.lineTo(span, 0);
    ctx.stroke();

    // Pitch ladder: a line every 10 degrees, labelled every 20. A positive
    // pitch moves the horizon down, so the line for +10 degrees is 10 * ppd
    // pixels up.
    ctx.font = `${Math.round(12 * k)}px ui-monospace, monospace`;
    ctx.textBaseline = "middle";
    ctx.strokeStyle = "rgba(232, 238, 245, 0.5)";
    ctx.fillStyle = "rgba(232, 238, 245, 0.7)";
    ctx.lineWidth = 1.5 * k;
    for (let degrees = -60; degrees <= 60; degrees += 10) {
      if (degrees === 0) {
        continue;
      }
      const y = -degrees * pixelsPerDegree;
      const half = (degrees % 20 === 0 ? 50 : 26) * k;
      ctx.beginPath();
      ctx.moveTo(-half, y);
      ctx.lineTo(half, y);
      ctx.stroke();
      ctx.textAlign = "right";
      ctx.fillText(String(Math.abs(degrees)), -half - 8 * k, y);
      ctx.textAlign = "left";
      ctx.fillText(String(Math.abs(degrees)), half + 8 * k, y);
    }
    ctx.restore();
  }

  // Fixed roll scale on the bezel: marks at 0, 10, 20 and 60 degrees each side.
  ctx.strokeStyle = "rgba(232, 238, 245, 0.55)";
  ctx.lineWidth = 2 * k;
  for (const degrees of [0, 10, 20, 60]) {
    const sides = degrees === 0 ? [1] : [-1, 1];
    for (const side of sides) {
      const angle = ((-90 + side * degrees) * Math.PI) / 180;
      const outer = radius - 14 * k;
      const inner = outer - (degrees % 30 === 0 ? 16 : 9) * k;
      ctx.beginPath();
      ctx.moveTo(cx + Math.cos(angle) * outer, cy + Math.sin(angle) * outer);
      ctx.lineTo(cx + Math.cos(angle) * inner, cy + Math.sin(angle) * inner);
      ctx.stroke();
    }
  }

  // Roll pointer, riding the bezel at the current bank angle.
  const pointerAngle = ((-90 + roll) * Math.PI) / 180;
  ctx.save();
  ctx.translate(
    cx + Math.cos(pointerAngle) * (radius - 4 * k),
    cy + Math.sin(pointerAngle) * (radius - 4 * k)
  );
  ctx.rotate(pointerAngle + Math.PI / 2);
  ctx.fillStyle = "#ffcc4d";
  ctx.beginPath();
  ctx.moveTo(-7 * k, 0);
  ctx.lineTo(7 * k, 0);
  ctx.lineTo(0, 11 * k);
  ctx.closePath();
  ctx.fill();
  ctx.restore();

  // Aircraft symbol: fixed to the airframe, so drawn unrotated.
  ctx.strokeStyle = "#ffcc4d";
  ctx.lineWidth = 3 * k;
  ctx.lineCap = "round";
  ctx.beginPath();
  ctx.moveTo(cx - 62 * k, cy);
  ctx.lineTo(cx - 26 * k, cy);
  ctx.moveTo(cx + 26 * k, cy);
  ctx.lineTo(cx + 62 * k, cy);
  ctx.stroke();
  ctx.fillStyle = "#ffcc4d";
  ctx.beginPath();
  ctx.arc(cx, cy, 3.5 * k, 0, Math.PI * 2);
  ctx.fill();

  if (!attitude) {
    ctx.fillStyle = "rgba(127, 147, 168, 0.9)";
    ctx.font = `${Math.round(13 * k)}px system-ui, sans-serif`;
    ctx.textAlign = "center";
    ctx.fillText("no ATTITUDE yet", cx, cy + 40 * k);
    ctx.textAlign = "left";
  }

  ctx.restore();

  ctx.beginPath();
  ctx.arc(cx, cy, radius, 0, Math.PI * 2);
  ctx.strokeStyle = "#2a3a4d";
  ctx.lineWidth = 3 * k;
  ctx.stroke();
}

/* ------------------------------------------------------------------ */
/* link state                                                          */
/* ------------------------------------------------------------------ */

/**
 * Update the pill in the top bar.
 *
 * `kind` drives the colour through a data attribute, so the CSS owns the
 * appearance and this function only decides the meaning.
 */
function setStatus(kind, text) {
  el.status.dataset.kind = kind;
  el["status-text"].textContent = text;
}

/**
 * Render the alert strip from the last payload plus the ticking clock.
 *
 * Every rule except one is decided in Rust and arrives in `view.alerts`. Link
 * silence is the exception: it is about the *absence* of events, so when the
 * feed stops there is no new payload to carry the alert. The window owns a
 * clock that keeps running, so it applies the threshold Rust sent
 * (`linkSilenceMs`) to the age it already displays - one rule, one owner of
 * the number, no second threshold to drift.
 */
function renderAlerts(ageSeconds) {
  const alerts = lastView?.alerts ?? [];
  const lines = alerts.map((alert) => `${alert.label}: ${alert.detail}`);

  const linkSilence = (lastView?.linkSilenceMs ?? 3000) / 1000;
  const alreadyReported = alerts.some((alert) => alert.kind === "linkSilence");
  if (running && !alreadyReported && ageSeconds !== null && ageSeconds > linkSilence) {
    lines.push(`LINK SILENCE: no telemetry for ${ageSeconds.toFixed(0)} s`);
  }

  el["alert-text"].textContent = lines.length ? lines.join("  ·  ") : "none";
  el.alertbar.dataset.state = lines.length ? "bad" : "ok";
}

/**
 * Age of the newest telemetry event, in seconds, or `null` before the first.
 *
 * Computed from the wall clock rather than from an event field on purpose: when
 * the feed stops there are no further events, and this is what keeps counting.
 * A dashboard that freezes its own age display would show stale data as if it
 * were live - the exact failure a ground station must not have.
 */
function updateAge() {
  const age = lastEventAt ? (Date.now() - lastEventAt) / 1000 : null;
  el.age.textContent = age === null ? DASH : `${age.toFixed(1)} s`;
  renderAlerts(age);

  if (!running) {
    return;
  }
  if (age === null) {
    setStatus("idle", `listening · no data yet (udp ${activePort})`);
  } else if (age > 2) {
    setStatus("idle", `idle · no update for ${age.toFixed(0)} s`);
  } else {
    setStatus("live", `live · udp ${activePort}`);
  }
}

/* ------------------------------------------------------------------ */
/* commands                                                            */
/* ------------------------------------------------------------------ */

/** Bind the configured port and start receiving. */
async function start() {
  if (!invoke) {
    return;
  }

  const port = Number.parseInt(el.port.value, 10);
  if (!Number.isInteger(port) || port < 1 || port > 65535) {
    setStatus("error", "enter a port between 1 and 65535");
    return;
  }

  el.listen.disabled = true;
  el.stop.disabled = true;
  setStatus("idle", `binding udp ${port}`);

  try {
    await invoke("start", { port });
  } catch (err) {
    // The Rust side reports bind failures as command errors, which arrive here
    // as the error string. Showing it verbatim is more useful than a generic
    // "could not start": "address in use" tells the user exactly what to do.
    el.listen.disabled = false;
    setStatus("error", String(err));
    return;
  }

  running = true;
  lastEventAt = 0;
  lastView = null;
  activePort = port;
  el.stop.disabled = false;
  setStatus("idle", `listening · no data yet (udp ${port})`);
}

/** Stop the receiver. */
async function stop() {
  if (!invoke) {
    return;
  }
  el.stop.disabled = true;
  try {
    await invoke("stop");
  } catch (err) {
    setStatus("error", String(err));
    el.stop.disabled = false;
    return;
  }
  running = false;
  lastView = null;
  el.listen.disabled = false;
  setStatus("stopped", "not listening");
}

/* ------------------------------------------------------------------ */
/* wiring                                                              */
/* ------------------------------------------------------------------ */

document.getElementById("controls").addEventListener("submit", (event) => {
  event.preventDefault();
  start();
});

el.stop.addEventListener("click", () => {
  stop();
});

setInterval(updateAge, 250);

// A resize changes the canvas's displayed size, and therefore its backing store.
// Repainting from the last attitude keeps the instrument sharp immediately
// instead of waiting for the next datagram.
window.addEventListener("resize", () => {
  drawHorizon(lastAttitude);
});

if (!invoke || !listen) {
  // Opened outside the app (for example by double-clicking index.html). Say so
  // rather than pretending to listen: a dashboard that silently shows `--`
  // forever is indistinguishable from a broken link.
  setStatus("error", "not running inside the MavScope window");
  el.listen.disabled = true;
} else {
  listen(TELEMETRY_EVENT, (event) => {
    lastEventAt = Date.now();
    render(event.payload);
  });

  listen(STOPPED_EVENT, () => {
    // Covers both the Stop button and a receive loop that ended on its own.
    running = false;
    lastView = null;
    el.listen.disabled = false;
    el.stop.disabled = true;
    setStatus("stopped", "not listening");
  });

  drawHorizon(null);
  start();
}
