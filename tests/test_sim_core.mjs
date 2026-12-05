// Browser-simulator logic tests (run: node --test tests/test_sim_core.mjs).
import assert from "node:assert/strict";
import { readFileSync } from "node:fs";
import { createRequire } from "node:module";
import test from "node:test";

const require = createRequire(import.meta.url);
const sim = require("../web/sim-core.js");
const vectors = JSON.parse(readFileSync(new URL("./fixtures/control_parity.json", import.meta.url), "utf8"));
const run = (state, err = 0, dist = 85, found = true) => sim.step(state, { err, dist, found });

test("PWM clamp and ramp match the Python controller", () => {
  for (const [value, expected] of vectors.clamp) assert.equal(sim.clampPwm(value), expected, `clamp ${value}`);
  for (const [prev, target, expected] of vectors.ramp) {
    assert.equal(sim.rampPwm(prev, target), expected, `ramp ${prev} -> ${target}`);
  }
  assert.equal(sim.clampPwm(NaN), 0);
  assert.equal(sim.rampPwm(0, Infinity), 0);
});

test("state machine transitions match the Python controller", () => {
  for (const c of vectors.fsm) {
    const out = run({ ...sim.initialState(), mode: c.mode }, c.err);
    assert.equal(out.state.mode, c.nextMode);
    assert.equal(out.status, c.status);
    if (c.ms !== null) assert.ok(out.serial.endsWith(`,${c.ms}`));
  }
});

test("obstacle latches until an explicit reset with a clear path", () => {
  let state = run(sim.initialState(), 0, 12).state;
  assert.equal(state.fault, "FAULT_OBSTACLE");
  state = run(state, 0, 90).state;
  assert.equal(state.fault, "FAULT_OBSTACLE");
  assert.equal(sim.resetFault(state, 12).fault, "FAULT_OBSTACLE");
  assert.equal(sim.resetFault(state, 20).fault, "OK");
});

test("lost line stops, and no wheel stalls after a pivot", () => {
  assert.equal(run(sim.initialState(), 0, 85, false).serial, "S");
  const pivot = run({ ...sim.initialState(), mode: "RECENTRE" }, 60);
  const resumed = run(run(pivot.state, 0).state, 0).state;
  assert.ok(resumed.left > 0 && resumed.right > 0);
});
