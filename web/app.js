// Video chapter jump buttons
const video = document.getElementById("demoVideo");
document.querySelectorAll("[data-seek]").forEach((btn) => {
  btn.addEventListener("click", () => {
    const t = parseFloat(btn.getAttribute("data-seek"));
    if (!Number.isNaN(t)) {
      video.currentTime = t;
      video.play().catch(() => {});
    }
  });
});

// Interactive green_go.py Vision + Arduino FSM Simulator
const offsetEl = document.getElementById("tapeOffset");
const curveEl = document.getElementById("tapeCurve");
const distEl = document.getElementById("obstacleDist");
const presentEl = document.getElementById("tapePresent");
const autoBtn = document.getElementById("autoDemoBtn");

const offsetOut = document.getElementById("offsetReadout");
const curveOut = document.getElementById("curveReadout");
const distOut = document.getElementById("distReadout");

const simErr = document.getElementById("simErr");
const simState = document.getElementById("simState");
const simSerial = document.getElementById("simSerial");
const simPwm = document.getElementById("simPwm");

const canvas = document.getElementById("hudCanvas");
const ctx = canvas.getContext("2d");

const W = 320, H = 240;
const OUT_TOL = 30, FORWARD_PWM = 150, STEER_GAIN = 0.12, PIVOT_PWM = 135, MIN_PWM = 130, STOP_CM = 20;

function clampPwm(v) {
  v = Math.max(-255, Math.min(255, Math.round(v)));
  if (v === 0) return 0;
  return Math.abs(v) >= MIN_PWM ? v : (v > 0 ? MIN_PWM : -MIN_PWM);
}

function updateSim() {
  const nearOff = parseInt(offsetEl.value, 10);
  const curve = parseInt(curveEl.value, 10);
  const dist = parseInt(distEl.value, 10);
  const visible = presentEl.checked;

  offsetOut.textContent = `${nearOff >= 0 ? "+" : ""}${nearOff} px`;
  curveOut.textContent = `${curve >= 0 ? "+" : ""}${curve} px`;
  distOut.textContent = `${dist} cm`;

  const nearCx = W / 2 + nearOff;
  const farCx = Math.max(20, Math.min(W - 20, nearCx + curve));
  const err = visible ? 0.6 * (nearCx - W / 2) + 0.4 * (farCx - W / 2) : 0;

  // Render Left (Camera Feed)
  ctx.fillStyle = "#d9dde2";
  ctx.fillRect(0, 0, W, H);
  ctx.fillStyle = "#0a0e14";
  ctx.fillRect(W, 0, W, H);

  if (visible) {
    // Draw tape on left camera feed
    ctx.strokeStyle = "#26c42d";
    ctx.lineWidth = 28;
    ctx.lineCap = "round";
    ctx.beginPath();
    ctx.moveTo(farCx, 0);
    ctx.lineTo(nearCx, H);
    ctx.stroke();

    // Draw binary HSV mask on right
    ctx.strokeStyle = "#ffffff";
    ctx.lineWidth = 28;
    ctx.beginPath();
    ctx.moveTo(W + farCx, 0);
    ctx.lineTo(W + nearCx, H);
    ctx.stroke();
  }

  // Band overlay guides (y=90, y=170, center x=160)
  ctx.strokeStyle = "rgba(0, 200, 255, 0.8)";
  ctx.lineWidth = 1;
  [90, 170, 239].forEach((y) => {
    ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(W, y); ctx.stroke();
  });
  ctx.strokeStyle = "rgba(255, 255, 0, 0.85)";
  ctx.beginPath(); ctx.moveTo(W / 2, 0); ctx.lineTo(W / 2, H); ctx.stroke();

  // Compute FSM State & Serial Packet
  let status, serialCmd, lPwm = 0, rPwm = 0, cls = "ok";
  if (dist < STOP_CM) {
    status = `OBSTACLE ${dist} cm - STOPPED`;
    serialCmd = "S";
    cls = "danger";
  } else if (!visible) {
    status = "NO GREEN - STOPPED";
    serialCmd = "S";
    cls = "danger";
  } else if (Math.abs(err) > OUT_TOL) {
    const d = err > 0 ? 1 : -1;
    const ms = Math.min(100, Math.round(35 + 0.8 * Math.abs(err)));
    lPwm = PIVOT_PWM * d;
    rPwm = -PIVOT_PWM * d;
    status = `NUDGE error=${err >= 0 ? "+" : ""}${Math.round(err)} ${d > 0 ? "right" : "left"}`;
    serialCmd = `M,${lPwm},${rPwm},${ms}`;
    cls = "warn";
  } else {
    const corr = STEER_GAIN * err;
    lPwm = clampPwm(FORWARD_PWM + corr);
    rPwm = clampPwm(FORWARD_PWM - corr);
    status = `ON TAPE - FORWARD error=${err >= 0 ? "+" : ""}${Math.round(err)}`;
    serialCmd = `M,${lPwm},${rPwm},200`;
    cls = "ok";
  }

  // HUD text overlay matching green_go.py
  ctx.font = "bold 12px monospace";
  ctx.fillStyle = "#00ff66";
  ctx.fillText(status, 8, 18);
  ctx.fillStyle = "#fde047";
  ctx.fillText(`err=${err >= 0 ? "+" : ""}${Math.round(err)}px  dist=${dist}cm`, 8, H - 10);

  simErr.textContent = `${err >= 0 ? "+" : ""}${err.toFixed(1)} px`;
  simState.textContent = status;
  simState.className = cls;
  simSerial.textContent = serialCmd;
  simPwm.textContent = `L: ${lPwm} | R: ${rPwm}`;
}

[offsetEl, curveEl, distEl, presentEl].forEach((el) => el.addEventListener("input", updateSim));

let sweepTimer = null;
autoBtn.addEventListener("click", () => {
  if (sweepTimer) {
    clearInterval(sweepTimer);
    sweepTimer = null;
    autoBtn.textContent = "Auto-Drive Sweep";
    return;
  }
  autoBtn.textContent = "Stop Sweep";
  let tick = 0;
  sweepTimer = setInterval(() => {
    tick += 0.08;
    offsetEl.value = Math.round(55 * Math.sin(tick));
    curveEl.value = Math.round(30 * Math.cos(tick * 1.3));
    distEl.value = tick % 12 > 9.5 ? 14 : 85;
    updateSim();
  }, 50);
});

updateSim();
