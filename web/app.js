// Video chapter jump buttons & audio toggle
const video = document.getElementById("demoVideo");
const unmuteBtn = document.getElementById("unmuteBtn");
if (unmuteBtn && video) {
  unmuteBtn.addEventListener("click", () => {
    video.muted = !video.muted;
    unmuteBtn.textContent = video.muted ? "🔊 Unmute Audio" : "🔇 Mute Audio";
    video.play().catch(() => {});
  });
}
document.querySelectorAll("[data-seek]").forEach((btn) => {
  btn.addEventListener("click", () => {
    const t = parseFloat(btn.getAttribute("data-seek"));
    if (!Number.isNaN(t)) {
      video.currentTime = t;
      video.play().catch(() => {});
    }
  });
});

// Real-World Scenario Presets
const PRESETS = {
  forward: { offset: 12, curve: 18, dist: 85, visible: true },
  drift: { offset: 72, curve: 35, dist: 85, visible: true },
  obstacle: { offset: 0, curve: 0, dist: 12, visible: true },
  lost: { offset: 0, curve: 0, dist: 85, visible: false },
};
document.querySelectorAll("[data-preset]").forEach((btn) => {
  btn.addEventListener("click", () => {
    const p = PRESETS[btn.getAttribute("data-preset")];
    if (!p) return;
    if (webcamStream) stopWebcam();
    if (sweepTimer) {
      clearInterval(sweepTimer);
      sweepTimer = null;
      autoBtn.textContent = "Auto-Drive Sweep";
    }
    fsmMode = "GO";
    offsetEl.value = p.offset;
    curveEl.value = p.curve;
    distEl.value = p.dist;
    presentEl.checked = p.visible;
    updateSyntheticSim();
  });
});

// Interactive green_go.py Vision + Arduino FSM Simulator (Synthetic + Real Laptop Webcam)
const offsetEl = document.getElementById("tapeOffset");
const curveEl = document.getElementById("tapeCurve");
const distEl = document.getElementById("obstacleDist");
const presentEl = document.getElementById("tapePresent");
const autoBtn = document.getElementById("autoDemoBtn");
const webcamBtn = document.getElementById("webcamBtn");
const webcamVideo = document.getElementById("webcamFeed");

const offsetOut = document.getElementById("offsetReadout");
const curveOut = document.getElementById("curveReadout");
const distOut = document.getElementById("distReadout");

const simErr = document.getElementById("simErr");
const simState = document.getElementById("simState");
const simSerial = document.getElementById("simSerial");
const simPwm = document.getElementById("simPwm");

const canvas = document.getElementById("hudCanvas");
const ctx = canvas.getContext("2d", { willReadFrequently: true });

const W = 320, H = 240;
const NEAR_TOP = 170, NEAR_BOT = 240, FAR_TOP = 90, FAR_BOT = 170;
const MIN_PIXELS = 300, BAND_MIN = 60;
const OUT_TOL = 30, IN_TOL = 15, FORWARD_PWM = 150, STEER_GAIN = 0.12, PIVOT_PWM = 135, MIN_PWM = 130, STOP_CM = 20;

let webcamStream = null;
let webcamRaf = null;
let sweepTimer = null;
let fsmMode = "GO";

function clampPwm(v) {
  v = Math.max(-255, Math.min(255, Math.round(v)));
  if (v === 0) return 0;
  return Math.abs(v) >= MIN_PWM ? v : (v > 0 ? MIN_PWM : -MIN_PWM);
}

function rgbToOpenCvHsv(r, g, b) {
  const rf = r / 255, gf = g / 255, bf = b / 255;
  const max = Math.max(rf, gf, bf), min = Math.min(rf, gf, bf);
  const d = max - min;
  let h = 0;
  if (d !== 0) {
    if (max === rf) h = 60 * (((gf - bf) / d) % 6);
    else if (max === gf) h = 60 * ((bf - rf) / d + 2);
    else h = 60 * ((rf - gf) / d + 4);
  }
  if (h < 0) h += 360;
  const s = max === 0 ? 0 : (d / max) * 255;
  const v = max * 255;
  return [h / 2, s, v]; // OpenCV H: 0..180, S: 0..255, V: 0..255
}

function bandCx(mask, top, bot) {
  let nz = 0;
  const colSums = new Uint16Array(W);
  for (let y = top; y < bot; y++) {
    const rowOff = y * W;
    for (let x = 0; x < W; x++) {
      if (mask[rowOff + x]) {
        nz++;
        colSums[x]++;
      }
    }
  }
  if (nz < BAND_MIN) return null;
  const thresh = (bot - top) * 0.3;
  const cols = [];
  for (let x = 0; x < W; x++) {
    if (colSums[x] > thresh) cols.push(x);
  }
  if (cols.length < 8) return null;
  return (cols[0] + cols[cols.length - 1]) / 2.0;
}

function applyFsmAndHud(found, err, dist) {
  ctx.strokeStyle = "rgba(0, 200, 255, 0.85)";
  ctx.lineWidth = 1;
  [FAR_TOP, NEAR_TOP, NEAR_BOT - 1].forEach((y) => {
    ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(W, y); ctx.stroke();
  });
  ctx.strokeStyle = "rgba(255, 255, 0, 0.85)";
  ctx.beginPath(); ctx.moveTo(W / 2, 0); ctx.lineTo(W / 2, H); ctx.stroke();

  let status, serialCmd, lPwm = 0, rPwm = 0, cls = "ok";
  if (dist < STOP_CM) {
    fsmMode = "GO";
    status = `OBSTACLE ${dist} cm - STOPPED`;
    serialCmd = "S";
    cls = "danger";
  } else if (!found) {
    fsmMode = "GO";
    status = "NO GREEN - STOPPED";
    serialCmd = "S";
    cls = "danger";
  } else if (fsmMode === "GO") {
    if (Math.abs(err) > OUT_TOL) {
      fsmMode = "RECENTRE";
      status = `OFF CENTRE error=${err >= 0 ? "+" : ""}${Math.round(err)} - STOP`;
      serialCmd = "S";
      cls = "warn";
    } else {
      const corr = STEER_GAIN * err;
      lPwm = clampPwm(FORWARD_PWM + corr);
      rPwm = clampPwm(FORWARD_PWM - corr);
      status = `ON TAPE - FORWARD error=${err >= 0 ? "+" : ""}${Math.round(err)}`;
      serialCmd = `M,${lPwm},${rPwm},200`;
      cls = "ok";
    }
  } else {
    if (Math.abs(err) <= IN_TOL) {
      fsmMode = "GO";
      const corr = STEER_GAIN * err;
      lPwm = clampPwm(FORWARD_PWM + corr);
      rPwm = clampPwm(FORWARD_PWM - corr);
      status = `CENTRED error=${err >= 0 ? "+" : ""}${Math.round(err)} - RESUMING`;
      serialCmd = `M,${lPwm},${rPwm},200`;
      cls = "ok";
    } else {
      const d = err > 0 ? 1 : -1;
      const ms = Math.min(100, Math.round(35 + 0.8 * Math.abs(err)));
      lPwm = PIVOT_PWM * d;
      rPwm = -PIVOT_PWM * d;
      status = `NUDGE error=${err >= 0 ? "+" : ""}${Math.round(err)} ${d > 0 ? "right" : "left"}`;
      serialCmd = `M,${lPwm},${rPwm},${ms}`;
      cls = "warn";
    }
  }

  ctx.fillStyle = "rgba(8, 12, 18, 0.72)";
  ctx.fillRect(0, 0, W, 26);
  ctx.fillRect(0, H - 26, W, 26);
  ctx.font = "bold 12px monospace";
  ctx.fillStyle = cls === "danger" ? "#f87171" : (cls === "warn" ? "#fbbf24" : "#00ff66");
  ctx.fillText(status, 8, 17);
  ctx.fillStyle = "#fde047";
  ctx.fillText(`err=${err >= 0 ? "+" : ""}${Math.round(err)}px  dist=${dist}cm`, 8, H - 9);

  simErr.textContent = `${err >= 0 ? "+" : ""}${err.toFixed(1)} px`;
  simState.textContent = status;
  simState.className = cls;
  simSerial.textContent = serialCmd;
  simPwm.textContent = `L: ${lPwm} | R: ${rPwm}`;
}

function updateSyntheticSim() {
  if (webcamStream) return;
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

  ctx.fillStyle = "#d9dde2";
  ctx.fillRect(0, 0, W, H);
  ctx.fillStyle = "#0a0e14";
  ctx.fillRect(W, 0, W, H);

  if (visible) {
    ctx.strokeStyle = "#26c42d";
    ctx.lineWidth = 28;
    ctx.lineCap = "round";
    ctx.beginPath();
    ctx.moveTo(farCx, 0);
    ctx.lineTo(nearCx, H);
    ctx.stroke();

    ctx.strokeStyle = "#ffffff";
    ctx.lineWidth = 28;
    ctx.beginPath();
    ctx.moveTo(W + farCx, 0);
    ctx.lineTo(W + nearCx, H);
    ctx.stroke();
  }

  applyFsmAndHud(visible, err, dist);
}

function processWebcamFrame() {
  if (!webcamStream) return;
  if (webcamVideo.readyState >= 2) {
    ctx.drawImage(webcamVideo, 0, 0, W, H);
    const camImg = ctx.getImageData(0, 0, W, H);
    const data = camImg.data;
    const maskImg = ctx.createImageData(W, H);
    const mOut = maskImg.data;
    const bin = new Uint8Array(W * H);

    let totalGreen = 0;
    for (let i = 0, p = 0; i < data.length; i += 4, p++) {
      const [h, s, v] = rgbToOpenCvHsv(data[i], data[i + 1], data[i + 2]);
      const isGreen = h >= 35 && h <= 95 && s >= 55 && v >= 45;
      if (isGreen) {
        bin[p] = 1;
        mOut[i] = 255; mOut[i + 1] = 255; mOut[i + 2] = 255; mOut[i + 3] = 255;
        if (p >= FAR_TOP * W && p < NEAR_BOT * W) totalGreen++;
      } else {
        mOut[i] = 10; mOut[i + 1] = 14; mOut[i + 2] = 20; mOut[i + 3] = 255;
      }
    }
    ctx.putImageData(maskImg, W, 0);

    let found = false, err = 0.0;
    if (totalGreen >= MIN_PIXELS) {
      let near = bandCx(bin, NEAR_TOP, NEAR_BOT);
      let far = bandCx(bin, FAR_TOP, FAR_BOT);
      if (near !== null || far !== null) {
        if (near === null) near = far;
        if (far === null) far = near;
        err = 0.6 * (near - W / 2) + 0.4 * (far - W / 2);
        found = true;
      }
    }
    const dist = parseInt(distEl.value, 10);
    distOut.textContent = `${dist} cm`;
    applyFsmAndHud(found, err, dist);
  }
  webcamRaf = requestAnimationFrame(processWebcamFrame);
}

function stopWebcam() {
  if (webcamRaf) cancelAnimationFrame(webcamRaf);
  webcamRaf = null;
  if (webcamStream) {
    webcamStream.getTracks().forEach((t) => t.stop());
    webcamStream = null;
  }
  webcamBtn.textContent = "Use Laptop Webcam";
  updateSyntheticSim();
}

webcamBtn.addEventListener("click", async () => {
  if (webcamStream) {
    stopWebcam();
    return;
  }
  if (sweepTimer) {
    clearInterval(sweepTimer);
    sweepTimer = null;
    autoBtn.textContent = "Auto-Drive Sweep";
  }
  if (!navigator.mediaDevices || !navigator.mediaDevices.getUserMedia) {
    alert("Webcam API requires HTTPS or localhost in a modern browser.");
    return;
  }
  try {
    webcamStream = await navigator.mediaDevices.getUserMedia({ video: { width: 320, height: 240 }, audio: false });
    webcamVideo.srcObject = webcamStream;
    await webcamVideo.play();
    webcamBtn.textContent = "Stop Webcam";
    processWebcamFrame();
  } catch (e) {
    alert("Could not access laptop webcam in browser: " + (e.message || e));
    stopWebcam();
  }
});

[offsetEl, curveEl, distEl, presentEl].forEach((el) => el.addEventListener("input", updateSyntheticSim));

autoBtn.addEventListener("click", () => {
  if (webcamStream) stopWebcam();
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
    updateSyntheticSim();
  }, 50);
});

updateSyntheticSim();
