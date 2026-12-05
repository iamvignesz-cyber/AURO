// Pure control logic shared by the browser simulator and the Node tests.
// Mirrors pi/robot/control.py; tests/fixtures/control_parity.json keeps the two in step.
"use strict";

(function (root) {
  const LIMITS = Object.freeze({
    OUT_TOL: 30, IN_TOL: 15, FORWARD_PWM: 150, MAX_PWM: 175, MIN_PWM: 130,
    PIVOT_PWM: 135, MAX_STEP: 40, STEER_GAIN: 0.28, STOP_CM: 20, CMD_MS: 200,
  });

  function clampPwm(value) {
    if (!Number.isFinite(value)) return 0;
    const v = Math.max(-LIMITS.MAX_PWM, Math.min(LIMITS.MAX_PWM, Math.round(value)));
    if (v === 0) return 0;
    return Math.abs(v) >= LIMITS.MIN_PWM ? v : Math.sign(v) * LIMITS.MIN_PWM;
  }

  function rampPwm(prev, target) {
    if (!Number.isFinite(target)) return 0;
    const goal = Math.round(target);
    if (goal === 0) return 0;
    if (prev !== 0 && (prev > 0) !== (goal > 0)) return 0;
    const delta = goal - prev;
    if (Math.abs(delta) <= LIMITS.MAX_STEP) return clampPwm(goal);
    return clampPwm(prev + Math.sign(delta) * LIMITS.MAX_STEP);
  }

  const signed = (v) => `${v >= 0 ? "+" : ""}${Math.round(v)}`;

  function initialState() {
    return { mode: "GO", fault: "OK", left: 0, right: 0 };
  }

  // One control step. Returns a new state plus what to show; never mutates its input.
  function step(state, input) {
    const fault = input.dist < LIMITS.STOP_CM ? "FAULT_OBSTACLE" : state.fault;
    const stopped = (mode, status, serial, level) =>
      ({ state: { mode, fault, left: 0, right: 0 }, status, serial, level });
    const drive = (status) => {
      const corr = LIMITS.STEER_GAIN * input.err;
      const left = rampPwm(state.left, LIMITS.FORWARD_PWM + corr);
      const right = rampPwm(state.right, LIMITS.FORWARD_PWM - corr);
      return {
        state: { mode: "GO", fault, left, right }, status,
        serial: `M,${left},${right},${LIMITS.CMD_MS}`, level: "ok",
      };
    };

    if (fault !== "OK") {
      return stopped("GO", `LATCHED ${fault} - RESET (R) REQUIRED`, "S", "danger");
    }
    if (!input.found) return stopped("GO", "NO GREEN - STOPPED", "S", "danger");
    if (state.mode === "GO") {
      if (Math.abs(input.err) > LIMITS.OUT_TOL) {
        return stopped("RECENTRE", `OFF CENTRE error=${signed(input.err)} - STOP`, "S", "warn");
      }
      return drive(`ON TAPE - FORWARD error=${signed(input.err)}`);
    }
    if (Math.abs(input.err) <= LIMITS.IN_TOL) return drive(`CENTRED error=${signed(input.err)} - RESUMING`);
    const dir = input.err > 0 ? 1 : -1;
    const ms = Math.floor(Math.min(100, 35 + 0.8 * Math.abs(input.err)));
    const pivot = dir * LIMITS.PIVOT_PWM;
    // The pulse expires before the next decision, so the ramp restarts from rest.
    return {
      state: { mode: "RECENTRE", fault, left: 0, right: 0 },
      status: `NUDGE error=${signed(input.err)} ${dir > 0 ? "right" : "left"}`,
      serial: `M,${rampPwm(0, pivot)},${rampPwm(0, -pivot)},${ms}`, level: "warn",
    };
  }

  // Explicit "R": clears the latch only when the path is clear.
  function resetFault(state, dist) {
    return dist >= LIMITS.STOP_CM ? initialState() : state;
  }

  const api = { LIMITS, clampPwm, rampPwm, initialState, step, resetFault };
  if (typeof module !== "undefined" && module.exports) module.exports = api;
  else root.SimCore = api;
})(typeof window !== "undefined" ? window : globalThis);
