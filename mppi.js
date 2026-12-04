// MPPI core, shared by index.html (classic <script>) and test.js (require). No DOM in here.
(function () {
  const W = 20, H = 20;          // world size, metres
  const DT = 0.05, T = 30;       // 30 steps x 0.05 s = 1.5 s horizon
  const DRONE_R = 0.3;
  const GOAL_R = 0.5;             // within this distance of the goal counts as reached
  const A_MAX = 10;              // m/s^2 acceleration clamp
  const HIT = 1000;              // cost per step spent inside a pillar or off the map
  const SMOOTH = 0.9;            // noise correlation between consecutive steps (0 = white)

  // Seeded PRNG (mulberry32) so runs and tests are repeatable.
  function rng(seed) {
    let a = seed >>> 0;
    return function () {
      a = (a + 0x6D2B79F5) >>> 0;
      let t = a;
      t = Math.imul(t ^ (t >>> 15), t | 1);
      t ^= t + Math.imul(t ^ (t >>> 7), t | 61);
      return ((t ^ (t >>> 14)) >>> 0) / 4294967296;
    };
  }
  // Box-Muller: two uniforms -> two standard normals; hand out the spare on the next call.
  function normals(rand) {
    let spare = null;
    return function () {
      if (spare !== null) { const z = spare; spare = null; return z; }
      const r = Math.sqrt(-2 * Math.log(1 - rand())), a = 2 * Math.PI * rand();
      spare = r * Math.sin(a);
      return r * Math.cos(a);
    };
  }

  // Scenarios. Trees are {x, y, r}.
  function deadAhead() {
    return {
      start: { x: 2, y: 10, vx: 12, vy: 0 },  // too fast to stop before the pillar (needs 7.2 m, has 6.5): swerve or crash
      goal: { x: 18, y: 10 },
      trees: [{ x: 10, y: 10, r: 1.2 }],
    };
  }
  function forest(seed) {
    const rand = rng(seed), trees = [];
    while (trees.length < 28) {
      const t = { x: 4 + rand() * 12, y: 1 + rand() * 18, r: 0.4 + rand() * 0.6 };
      if (trees.every((o) => Math.hypot(o.x - t.x, o.y - t.y) > o.r + t.r + 0.9)) trees.push(t);
    }
    return { start: { x: 1.5, y: 10, vx: 0, vy: 0 }, goal: { x: 18.5, y: 10 }, trees };
  }

  // Trees packed as cx, cy, rr where rr = (r + droneR)^2: the layout the WASM kernel reads.
  function packTrees(trees) {
    const a = new Float64Array(trees.length * 3);
    trees.forEach((t, i) => { a[i * 3] = t.x; a[i * 3 + 1] = t.y; a[i * 3 + 2] = (t.r + DRONE_R) ** 2; });
    return a;
  }

  // Roll out K control sequences V (K*T*2) from state s, write each total cost into costs[k].
  // Keep this op-for-op identical to kernel.wat.
  function rolloutJS(s, goal, tr, V, K, costs) {
    const n = tr.length;
    let p = 0;
    for (let k = 0; k < K; k++) {
      let x = s.x, y = s.y, vx = s.vx, vy = s.vy, c = 0;
      for (let t = 0; t < T; t++, p += 2) {
        vx = vx + V[p] * DT; vy = vy + V[p + 1] * DT;
        x = x + vx * DT; y = y + vy * DT;
        let dx = x - goal.x, dy = y - goal.y;
        c = c + Math.sqrt(dx * dx + dy * dy);
        for (let i = 0; i < n; i += 3) {
          dx = x - tr[i]; dy = y - tr[i + 1];
          if (dx * dx + dy * dy < tr[i + 2]) c = c + HIT;
        }
        if ((x < 0 || x > W) || (y < 0 || y > H)) c = c + HIT;
      }
      costs[k] = c;
    }
  }

  // WASM backend: same signature as rolloutJS. bytes = the assembled kernel.wat.
  function makeWasmRollout(bytes) {
    const inst = new WebAssembly.Instance(new WebAssembly.Module(bytes), {});
    const { mem, rollout } = inst.exports;
    const CTRL = 65536; // trees live at offset 0. shortcut: trees region holds at most 2730 trees, enough for click-to-add
    return function rolloutWasm(s, goal, tr, V, K, costs) {
      const costsOff = CTRL + K * T * 16;
      const need = costsOff + K * 8;
      if (need > mem.buffer.byteLength) mem.grow(Math.ceil((need - mem.buffer.byteLength) / 65536));
      const f = new Float64Array(mem.buffer);   // re-view every call: grow() detaches old views
      f.set(tr, 0);
      f.set(V.subarray(0, K * T * 2), CTRL / 8);
      rollout(K, T, tr.length / 3, CTRL, costsOff, s.x, s.y, s.vx, s.vy, goal.x, goal.y, DT, W, H, HIT);
      costs.set(f.subarray(costsOff / 8, costsOff / 8 + K));
    };
  }

  // A planner holds the current plan U (T*2 accelerations) and reusable buffers.
  function createPlanner(seed) {
    return { U: new Float64Array(T * 2), gauss: normals(rng(seed)), V: null, costs: null, w: null, K: 0 };
  }

  const clamp = (v) => (v > A_MAX ? A_MAX : v < -A_MAX ? -A_MAX : v);

  // One MPPI iteration. opts: {K, sigma, lambda, rollout}. Updates P.U, returns stats.
  function mppiStep(P, s, env, tr, opts) {
    const { K, sigma, lambda, rollout } = opts, U = P.U, n = T * 2;
    if (P.K !== K) { P.K = K; P.V = new Float64Array(K * n); P.costs = new Float64Array(K); P.w = new Float64Array(K); }
    const { V, costs, w } = P;

    // 1-2. Shake the plan K ways. V holds the clamped perturbed controls U + noise.
    // Noise is smooth in time (AR(1), still std sigma): white noise mostly cancels within one future and barely explores sideways.
    const t0 = performance.now(), gauss = P.gauss, a = SMOOTH, b = Math.sqrt(1 - a * a);
    for (let k = 0, p = 0; k < K; k++) {
      let ex = sigma * gauss(), ey = sigma * gauss();
      for (let j = 0; j < n; j += 2, p += 2) {
        V[p] = clamp(U[j] + ex); V[p + 1] = clamp(U[j + 1] + ey);
        ex = a * ex + b * sigma * gauss(); ey = a * ey + b * sigma * gauss();
      }
    }

    // 3-4. Roll each one through the model and score it.
    const t1 = performance.now();
    rollout(s, env.goal, tr, V, K, costs);
    const t2 = performance.now();

    // 5. Weights e^(-(c - cmin)/lambda). Subtracting cmin keeps the best weight at 1, so small lambda never underflows to 0/0.
    let cmin = Infinity, best = 0;
    for (let k = 0; k < K; k++) if (costs[k] < cmin) { cmin = costs[k]; best = k; }
    let sum = 0;
    for (let k = 0; k < K; k++) sum += (w[k] = Math.exp(-(costs[k] - cmin) / lambda));
    let sq = 0;
    for (let k = 0; k < K; k++) { w[k] /= sum; sq += w[k] * w[k]; }

    // 6. New plan = weighted average of the sampled controls (= U + weighted average of the noise).
    U.fill(0);
    for (let k = 0, p = 0; k < K; k++) {
      const wk = w[k];
      if (wk < 1e-12) { p += n; continue; }  // skip samples with no vote
      for (let j = 0; j < n; j++, p++) U[j] += wk * V[p];
    }
    return { cmin, best, ess: 1 / sq, noiseMs: t1 - t0, rolloutMs: t2 - t1, avgMs: performance.now() - t2 };
  }

  // 7. Fly the first step, then slide the plan forward one step and pad with zero.
  function applyAndShift(P, s) {
    step(s, P.U[0], P.U[1]);
    P.U.copyWithin(0, 2);
    P.U[T * 2 - 2] = P.U[T * 2 - 1] = 0;
  }

  function step(s, ax, ay) {
    s.vx = s.vx + ax * DT; s.vy = s.vy + ay * DT;
    s.x = s.x + s.vx * DT; s.y = s.y + s.vy * DT;
  }

  // Positions along a control sequence (for drawing). ctrl is any T*2 slice.
  function trace(s, ctrl) {
    const q = { ...s }, pts = new Float64Array(T * 2 + 2);
    pts[0] = q.x; pts[1] = q.y;
    for (let t = 0; t < T; t++) { step(q, ctrl[2 * t], ctrl[2 * t + 1]); pts[2 * t + 2] = q.x; pts[2 * t + 3] = q.y; }
    return pts;
  }

  function crashed(s, trees) {
    if (s.x < 0 || s.x > W || s.y < 0 || s.y > H) return true;
    return trees.some((t) => Math.hypot(s.x - t.x, s.y - t.y) < t.r + DRONE_R);
  }

  // Closed-loop result after a step: 'crash', 'goal' or null. Shared by the page and the tests.
  function outcome(s, env) {
    if (crashed(s, env.trees)) return 'crash';
    return Math.hypot(s.x - env.goal.x, s.y - env.goal.y) < GOAL_R ? 'goal' : null;
  }

  const api = { W, DT, T, DRONE_R, GOAL_R, HIT, rng, deadAhead, forest, packTrees, rolloutJS,
    makeWasmRollout, createPlanner, mppiStep, applyAndShift, trace, outcome };
  globalThis.MPPI = api;
  if (typeof module !== 'undefined') module.exports = api;
})();
