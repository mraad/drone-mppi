// node --test test.js   (run `npm run build` first so kernel.wasm.js exists)
const test = require('node:test');
const assert = require('node:assert');
const M = require('./mppi.js');
require('./kernel.wasm.js');
const wasm = M.makeWasmRollout(Buffer.from(globalThis.MPPI_WASM_B64, 'base64'));

// Fly a scenario closed-loop. Returns 'goal', 'crash' or 'timeout'.
function fly(env, lambda, rollout = M.rolloutJS, steps = 300) {
  const P = M.createPlanner(1), s = { ...env.start }, tr = M.packTrees(env.trees);
  for (let i = 0; i < steps; i++) {
    M.mppiStep(P, s, env, tr, { K: 1000, sigma: 5, lambda, rollout });
    M.applyAndShift(P, s);
    const out = M.outcome(s, env);
    if (out) return out;
  }
  return 'timeout';
}

test('low lambda: the best futures win, drone goes around the pillar', () => {
  assert.strictEqual(fly(M.deadAhead(), 1), 'goal');
});

test('tiny lambda: subtracting the min cost keeps weights finite (no 0/0 NaN)', () => {
  assert.strictEqual(fly(M.deadAhead(), 0.01), 'goal');
});

test('huge lambda: every future gets an equal vote, drone flies into the pillar', () => {
  assert.strictEqual(fly(M.deadAhead(), 1e5), 'crash');
});

test('middle lambda: safe futures split left/right, warm start breaks the tie, no crash', () => {
  const env = M.deadAhead(), P = M.createPlanner(1), s = { ...env.start }, tr = M.packTrees(env.trees);
  M.mppiStep(P, s, env, tr, { K: 1000, sigma: 5, lambda: 300, rollout: M.rolloutJS });
  let left = 0, right = 0;
  const n = M.T * 2;
  for (let k = 0; k < 1000; k++) {
    if (P.costs[k] >= M.HIT) continue;
    if (M.trace(s, P.V.subarray(k * n, k * n + n))[n + 1] < 10) left++; else right++;  // final y vs the pillar's y
  }
  assert.ok(left > 25 && right > 25, `both sides should have safe futures, got ${left}/${right}`);
  assert.notStrictEqual(fly(env, 300), 'crash');
});

test('low lambda also threads the forest', () => {
  assert.strictEqual(fly(M.forest(7), 1), 'goal');
});

test('WASM and JS give bit-identical costs and plans', () => {
  const env = M.forest(3), tr = M.packTrees(env.trees), s = { ...env.start, vx: 3, vy: 1 };
  const K = 2000, V = new Float64Array(K * M.T * 2), rand = M.rng(9);
  for (let i = 0; i < V.length; i++) V[i] = (rand() - 0.5) * 20;
  const a = new Float64Array(K), b = new Float64Array(K);
  M.rolloutJS(s, env.goal, tr, V, K, a);
  wasm(s, env.goal, tr, V, K, b);
  assert.deepStrictEqual(a, b);
  assert.ok(a.some((c) => c >= M.HIT), 'some samples should collide, or the test proves little');
  assert.strictEqual(fly(M.deadAhead(), 1, wasm), fly(M.deadAhead(), 1));
});
