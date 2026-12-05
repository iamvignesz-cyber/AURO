// Video chapter jump buttons & audio toggle
const video = document.getElementById("demoVideo");
const unmuteBtn = document.getElementById("unmuteBtn");
if (unmuteBtn && video) {
  unmuteBtn.addEventListener("click", () => {
    video.muted = !video.muted;
    unmuteBtn.setAttribute("aria-pressed", String(!video.muted));
    unmuteBtn.textContent = video.muted ? "🔊 Unmute Voice & Music" : "🔇 Mute Voice & Music";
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

// Client-Side Browser Simulator (mirrors pi/green_go.py & robot_slave.ino safety latch)
const offsetEl = document.getElementById("tapeOffset");
const curveEl = document.getElementById("tapeCurve");
const distEl = document.getElementById("obstacleDist");
const presentEl = document.getElementById("tapePresent");
const autoBtn = document.getElementById("autoDemoBtn");
const webcamBtn = document.getElementById("webcamBtn");
const resetFaultBtn = document.getElementById("resetFaultBtn");
const webcamVideo = document.getElementById("webcamFeed");
const webcamNotice = document.getElementById("webcamNotice");

function showNotice(msg) {
  if (!webcamNotice) return;
  if (!msg) {
    webcamNotice.textContent = "";
    webcamNotice.classList.add("is-hidden");
    return;
  }
  webcamNotice.textContent = msg;
  webcamNotice.classList.remove("is-hidden");
}

const offsetOut = document.getElementById("offsetReadout");
const curveOut = document.getElementById("curveReadout");
const distOut = document.getElementById("distReadout");

const simErr = document.getElementById("simErr");
const simConf = document.getElementById("simConf");
const simState = document.getElementById("simState");
const simFault = document.getElementById("simFault");
const simSerial = document.getElementById("simSerial");
const simPwm = document.getElementById("simPwm");

const canvas = document.getElementById("hudCanvas");
const ctx = canvas.getContext("2d", { willReadFrequently: true });

const W = 320, H = 240;
const NEAR_TOP = 170, NEAR_BOT = 240, FAR_TOP = 90, FAR_BOT = 170;
const MIN_PIXELS = 300, BAND_MIN = 80;
const OUT_TOL = 30, IN_TOL = 15, FORWARD_PWM = 150, MAX_PWM = 175, STEER_GAIN = 0.28, PIVOT_PWM = 135, MIN_PWM = 130, STOP_CM = 20;

let webcamStream = null;
let webcamRaf = null;
let sweepTimer = null;
let fsmMode = "GO";
let latchedFault = "OK";
let prevL = 0, prevR = 0;

function clampPwm(v) {
  v = Math.max(-MAX_PWM, Math.min(MAX_PWM, Math.round(v)));
  if (v === 0) return 0;
  return Math.abs(v) >= MIN_PWM ? v : (v > 0 ? MIN_PWM : -MIN_PWM);
}

function rampPwm(prev, target, maxStep = 40) {
  if (target === 0) return 0;
  if (prev !== 0 && (prev > 0) !== (target > 0)) return 0;
  const delta = target - prev;
  if (Math.abs(delta) <= maxStep) return clampPwm(target);
  return clampPwm(prev + (delta > 0 ? maxStep : -maxStep));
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
  return [h / 2, s, v];
}

// Connected-segment largest-run centroid per row band (mirrors connectedComponentsWithStats intent)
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
  if (nz < BAND_MIN) return [null, 0];
  const thresh = (bot - top) * 0.25;
  let bestStart = -1, bestEnd = -1, bestScore = 0;
  let curStart = -1, curScore = 0;
  for (let x = 0; x <= W; x++) {
    if (x < W && colSums[x] > thresh) {
      if (curStart === -1) curStart = x;
      curScore += colSums[x];
    } else if (curStart !== -1) {
      if (curScore > bestScore && (x - curStart) >= 6) {
        bestScore = curScore;
        bestStart = curStart;
        bestEnd = x - 1;
      }
      curStart = -1;
      curScore = 0;
    }
  }
  if (bestStart === -1) return [null, 0];
  return [(bestStart + bestEnd) / 2.0, bestScore];
}

function applyFsmAndHud(found, err, dist, conf) {
  ctx.strokeStyle = "rgba(0, 200, 255, 0.85)";
  ctx.lineWidth = 1;
  [FAR_TOP, NEAR_TOP, NEAR_BOT - 1].forEach((y) => {
    ctx.beginPath(); ctx.moveTo(0, y); ctx.lineTo(W, y); ctx.stroke();
  });
  ctx.strokeStyle = "rgba(255, 255, 0, 0.85)";
  ctx.beginPath(); ctx.moveTo(W / 2, 0); ctx.lineTo(W / 2, H); ctx.stroke();

  if (dist < STOP_CM) {
    latchedFault = "FAULT_OBSTACLE";
  }

  let status, serialCmd, cls = "ok";
  if (latchedFault !== "OK") {
    fsmMode = "GO";
    prevL = 0; prevR = 0;
    status = `LATCHED ${latchedFault} - RESET (R) REQUIRED`;
    serialCmd = "ERR,LATCHED," + latchedFault;
    cls = "danger";
  } else if (!found) {
    fsmMode = "GO";
    prevL = 0; prevR = 0;
    status = "NO GREEN - STOPPED";
    serialCmd = "S";
    cls = "danger";
  } else if (fsmMode === "GO") {
    if (Math.abs(err) > OUT_TOL) {
      fsmMode = "RECENTRE";
      prevL = 0; prevR = 0;
      status = `OFF CENTRE error=${err >= 0 ? "+" : ""}${Math.round(err)} - STOP`;
      serialCmd = "S";
      cls = "warn";
    } else {
      const corr = STEER_GAIN * err;
      prevL = rampPwm(prevL, FORWARD_PWM + corr);
      prevR = rampPwm(prevR, FORWARD_PWM - corr);
      status = `ON TAPE - FORWARD error=${err >= 0 ? "+" : ""}${Math.round(err)}`;
      serialCmd = `M,${prevL},${prevR},200`;
      cls = "ok";
    }
  } else {
    if (Math.abs(err) <= IN_TOL) {
      fsmMode = "GO";
      const corr = STEER_GAIN * err;
      prevL = rampPwm(prevL, FORWARD_PWM + corr);
      prevR = rampPwm(prevR, FORWARD_PWM - corr);
      status = `CENTRED error=${err >= 0 ? "+" : ""}${Math.round(err)} - RESUMING`;
      serialCmd = `M,${prevL},${prevR},200`;
      cls = "ok";
    } else {
      const d = err > 0 ? 1 : -1;
      const ms = Math.min(100, Math.round(35 + 0.8 * Math.abs(err)));
      prevL = PIVOT_PWM * d;
      prevR = -PIVOT_PWM * d;
      status = `NUDGE error=${err >= 0 ? "+" : ""}${Math.round(err)} ${d > 0 ? "right" : "left"}`;
      serialCmd = `M,${prevL},${prevR},${ms}`;
      cls = "warn";
    }
  }

  ctx.fillStyle = "rgba(8, 12, 18, 0.78)";
  ctx.fillRect(0, 0, W, 26);
  ctx.fillRect(0, H - 26, W, 26);
  ctx.font = "bold 11px monospace";
  ctx.fillStyle = cls === "danger" ? "#f87171" : (cls === "warn" ? "#fbbf24" : "#00ff66");
  ctx.fillText(status.slice(0, 44), 8, 17);
  ctx.fillStyle = "#fde047";
  ctx.fillText(`err=${err >= 0 ? "+" : ""}${Math.round(err)}px conf=${conf.toFixed(2)} d=${dist}cm`, 8, H - 9);

  const icon = cls === "danger" ? "⛔ " : (cls === "warn" ? "⚠ " : "✓ ");
  simErr.textContent = `${err >= 0 ? "+" : ""}${err.toFixed(1)} px`;
  simConf.textContent = conf.toFixed(2);
  simState.textContent = icon + status;
  simState.className = cls;
  simFault.textContent = latchedFault === "OK" ? "✓ OK" : `⛔ ${latchedFault}`;
  simFault.className = latchedFault === "OK" ? "ok" : "danger";
  simSerial.textContent = serialCmd;
  simPwm.textContent = `L: ${prevL} | R: ${prevR}`;
  offsetEl.setAttribute("aria-valuenow", offsetEl.value);
  curveEl.setAttribute("aria-valuenow", curveEl.value);
  distEl.setAttribute("aria-valuenow", distEl.value);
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

  applyFsmAndHud(visible, err, dist, visible ? 0.98 : 0.0);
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

    let found = false, err = 0.0, conf = 0.0;
    if (totalGreen >= MIN_PIXELS) {
      let [near, nearArea] = bandCx(bin, NEAR_TOP, NEAR_BOT);
      let [far, farArea] = bandCx(bin, FAR_TOP, FAR_BOT);
      if (near !== null || far !== null) {
        const both = near !== null && far !== null;
        if (near === null) near = far;
        if (far === null) far = near;
        err = 0.6 * (near - W / 2) + 0.4 * (far - W / 2);
        conf = Math.min(1.0, ((nearArea + farArea) / Math.max(1, totalGreen)) * (both ? 1.0 : 0.65));
        found = true;
      }
    }
    const dist = parseInt(distEl.value, 10);
    distOut.textContent = `${dist} cm`;
    applyFsmAndHud(found, err, dist, conf);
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
  webcamBtn.setAttribute("aria-pressed", "false");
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
    autoBtn.setAttribute("aria-pressed", "false");
    autoBtn.textContent = "Auto-Drive Sweep";
  }
  if (!navigator.mediaDevices || !navigator.mediaDevices.getUserMedia) {
    showNotice("Webcam API requires HTTPS or localhost in a modern browser.");
    return;
  }
  showNotice("");
  try {
    webcamStream = await navigator.mediaDevices.getUserMedia({ video: { width: 320, height: 240 }, audio: false });
    webcamVideo.srcObject = webcamStream;
    await webcamVideo.play();
    webcamBtn.setAttribute("aria-pressed", "true");
    webcamBtn.textContent = "Stop Webcam";
    processWebcamFrame();
  } catch (e) {
    showNotice("Could not access laptop webcam in browser: " + (e && e.message ? e.message : String(e)));
    stopWebcam();
  }
});

// Explicit fault reset mirroring Arduino 'R' command
resetFaultBtn.addEventListener("click", () => {
  const dist = parseInt(distEl.value, 10);
  if (dist >= STOP_CM) {
    latchedFault = "OK";
    fsmMode = "GO";
  }
  updateSyntheticSim();
});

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
      autoBtn.setAttribute("aria-pressed", "false");
      autoBtn.textContent = "Auto-Drive Sweep";
    }
    if (p.dist >= STOP_CM) latchedFault = "OK";
    fsmMode = "GO";
    offsetEl.value = p.offset;
    curveEl.value = p.curve;
    distEl.value = p.dist;
    presentEl.checked = p.visible;
    updateSyntheticSim();
  });
});

[offsetEl, curveEl, distEl, presentEl].forEach((el) => el.addEventListener("input", updateSyntheticSim));

autoBtn.addEventListener("click", () => {
  if (webcamStream) stopWebcam();
  if (sweepTimer) {
    clearInterval(sweepTimer);
    sweepTimer = null;
    autoBtn.setAttribute("aria-pressed", "false");
    autoBtn.textContent = "Auto-Drive Sweep";
    return;
  }
  latchedFault = "OK";
  autoBtn.setAttribute("aria-pressed", "true");
  autoBtn.textContent = "Stop Sweep";
  let tick = 0;
  sweepTimer = setInterval(() => {
    tick += 0.08;
    if (parseInt(distEl.value, 10) >= STOP_CM && latchedFault !== "OK") latchedFault = "OK";
    offsetEl.value = Math.round(55 * Math.sin(tick));
    curveEl.value = Math.round(30 * Math.cos(tick * 1.3));
    distEl.value = tick % 12 > 9.5 ? 14 : 85;
    updateSyntheticSim();
  }, 50);
});

updateSyntheticSim();
