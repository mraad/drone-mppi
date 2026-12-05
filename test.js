// node --test test.js   (run `npm run build` first so kernel.wasm.js exists)
const test = require('node:test');
const assert = require('node:assert');
const M = require('./mppi.js');
require('./kernel.wasm.js');
const wasm = M.makeWasmRollout(Buffer.from(globalThis.MPPI_WASM_B64, 'base64'));

// Fly a scenario closed-loop. Returns 'goal', 'crash' or 'timeout'.
function fly(env, lambda, rollout = M.rolloutJS) {
  const P = M.createPlanner(1), s = { ...env.start }, tr = M.packTrees(env.trees);
  for (let i = 0; i < 300; i++) {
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

test('WASM preserves the last pillar when trees exceed one memory page', () => {
  const trees = Array(2730).fill({ x: 18, y: 18, r: 1 });
  trees.push({ x: 2, y: 2, r: 1 });
  const tr = M.packTrees(trees), s = { x: 2, y: 2, vx: 0, vy: 0 };
  const controls = new Float64Array(M.T * 2), costs = new Float64Array(1);
  for (const rollout of [M.rolloutJS, wasm]) {
    costs.fill(NaN);
    rollout(s, s, tr, controls, 1, costs);
    assert.strictEqual(costs[0], M.T * M.HIT);
  }
});

// Check geometry independently of the planner, including the full segment, not just its ends.
function assertClearSegment(a, b, trees, margin = M.ROUTE_MARGIN) {
  const pad = M.DRONE_R + margin, dx = b.x - a.x, dy = b.y - a.y, d2 = dx * dx + dy * dy;
  for (const p of [a, b]) {
    assert.ok(p.x >= pad && p.x <= M.W - pad && p.y >= pad && p.y <= M.W - pad);
  }
  for (const t of trees) {
    const u = d2 ? Math.max(0, Math.min(1, ((t.x - a.x) * dx + (t.y - a.y) * dy) / d2)) : 0;
    assert.ok(Math.hypot(a.x + u * dx - t.x, a.y + u * dy - t.y) > t.r + pad, 'segment must clear the inflated pillar');
  }
}

function assertRoute(route, start, goal, trees) {
  assert.ok(route && route.length >= 2, 'a route must exist');
  assert.deepStrictEqual(route[0], { x: start.x, y: start.y });
  assert.deepStrictEqual(route.at(-1), goal);
  for (let i = 1; i < route.length; i++) assertClearSegment(route[i - 1], route[i], trees);
}

test('A*: exact off-grid endpoints, direct routes, and coincident endpoints', () => {
  const start = { x: 1.63, y: 10.13 }, goal = { x: 18.32, y: 10.04 };
  assert.deepStrictEqual(M.findRoute(start, goal, []), [start, goal]);
  assert.deepStrictEqual(M.findRoute(start, start, []), [start, start]);
  const trees = M.deadAhead().trees;
  assertRoute(M.findRoute(start, goal, trees), start, goal, trees);
});

test('A*: deterministic detours and smoothing preserve swept clearance', () => {
  for (const env of [M.deadAhead(), M.forest(1), M.forest(7)]) {
    const before = JSON.stringify(env), route = M.findRoute(env.start, env.goal, env.trees);
    assertRoute(route, env.start, env.goal, env.trees);
    assert.ok(route.length > 2);
    assert.deepStrictEqual(M.findRoute(env.start, env.goal, env.trees), route);
    assert.strictEqual(JSON.stringify(env), before, 'search must not mutate the environment');
  }
  const trees = [{ x: 10, y: 10, r: 0.6 }];
  const a = { x: 9, y: 10.8 }, b = { x: 11, y: 10.8 };
  assert.ok(M.routeClear(a, a, trees) && M.routeClear(b, b, trees));
  assert.strictEqual(M.routeClear(a, b, trees), false, 'clear endpoints do not imply a clear edge');
});

test('A*: blocked endpoints, boundary clearance, and impassable walls return no route', () => {
  const env = M.deadAhead();
  assert.strictEqual(M.findRoute(env.start, { x: 10, y: 10 }, env.trees), null);
  assert.strictEqual(M.findRoute({ x: 10, y: 10 }, env.goal, env.trees), null);
  assert.strictEqual(M.findRoute({ x: 0.1, y: 10 }, env.goal, []), null);
  assert.strictEqual(M.findRoute(env.start, { x: NaN, y: 10 }, []), null);
  const wall = Array.from({ length: 20 }, (_, i) => ({ x: 10, y: i + 0.5, r: 0.4 }));
  assert.strictEqual(M.findRoute(env.start, env.goal, wall), null);
  assert.strictEqual(M.routeTarget(env.start, null, wall), null);
});

test('A*: targets advance to the real goal without shortcuts through pillars', () => {
  const env = M.deadAhead(), route = M.findRoute(env.start, env.goal, env.trees);
  const target = M.routeTarget(env.start, route, env.trees);
  assert.notDeepStrictEqual(target, env.goal);
  assertClearSegment(env.start, target, env.trees);
  assert.deepStrictEqual(M.routeTarget(route.at(-2), route, env.trees), env.goal);
  assert.strictEqual(M.routeTarget({ x: 10, y: 10 }, route, env.trees), null);
  assert.deepStrictEqual(M.packTrees(env.trees, 0), M.packTrees(env.trees));
  assert.strictEqual(M.packTrees(env.trees, M.ROUTE_MARGIN)[2], (1.2 + M.DRONE_R + M.ROUTE_MARGIN) ** 2);
});

test('A* + MPPI reaches the goal with identical JS/WASM plans and states', () => {
  for (const env of [M.deadAhead(), M.forest(1), M.forest(7)]) {
    for (const seed of [1, 42]) {
      const s = { ...env.start }, q = { ...env.start }, P = M.createPlanner(seed), Q = M.createPlanner(seed);
      const tr = M.packTrees(env.trees, M.ROUTE_MARGIN);
      let route = M.findRoute(s, env.goal, env.trees), result = null;
      // The page plans once before its first control step (also used for paused previews).
      for (let i = -1; i < 300; i++) {
        let goal = M.routeTarget(s, route, env.trees);
        if (!goal) { route = M.findRoute(s, env.goal, env.trees); goal = M.routeTarget(s, route, env.trees); }
        assert.ok(goal, 'guidance must retain or recover a route');
        const opts = { K: 1000, sigma: 5, lambda: 1 };
        M.mppiStep(P, s, { goal }, tr, { ...opts, rollout: M.rolloutJS });
        M.mppiStep(Q, q, { goal }, tr, { ...opts, rollout: wasm });
        assert.deepStrictEqual(P.costs, Q.costs);
        assert.deepStrictEqual(P.U, Q.U);
        if (i < 0) continue;
        const before = { ...s };
        M.applyAndShift(P, s); M.applyAndShift(Q, q);
        assert.deepStrictEqual(s, q);
        assertClearSegment(before, s, env.trees, 0);
        result = M.outcome(s, env);
        if (result) break;
      }
      assert.strictEqual(result, 'goal', `guided flight, planner seed ${seed}`);
    }
  }
});

// Exercise the real inline UI script without adding a browser dependency to npm test.
function page() {
  const fs = require('node:fs'), vm = require('node:vm');
  const html = fs.readFileSync(__dirname + '/index.html', 'utf8'), elements = {};
  for (const match of html.matchAll(/<[^>]+\bid="([^"]+)"[^>]*>/g)) {
    elements[match[1]] = {
      value: /\bvalue="([^"]*)"/.exec(match[0])?.[1] || '',
      checked: false, style: {}, textContent: '', listeners: {},
      addEventListener(type, handler) { this.listeners[type] = handler; },
    };
  }
  elements.scenario.value = 'dead'; elements.backend.value = 'js';
  elements.c.width = elements.c.height = 640;
  elements.c.getBoundingClientRect = () => ({ left: 0, top: 0 });
  elements.c.getContext = () => new Proxy({}, { get: (obj, key) => obj[key] || (() => {}) });
  const context = vm.createContext({
    MPPI: M, MPPI_WASM_B64: globalThis.MPPI_WASM_B64, performance, atob,
    document: { getElementById: (id) => elements[id] }, requestAnimationFrame() {},
  });
  const run = (code) => vm.runInContext(code, context);
  run(/<script>([\s\S]*?)<\/script>/.exec(html)[1]);
  return { elements, run };
}

test('UI: A* toggle, paused edits, blocked-route hold, and recovery', () => {
  const { elements: e, run } = page();
  const click = (x, y, shiftKey = false) => e.c.listeners.click({ clientX: x * 32, clientY: y * 32, shiftKey });
  assert.strictEqual(e.astar.checked, false);
  assert.strictEqual(run('route'), null);
  e.pause.onclick();
  e.astar.checked = true; e.astar.onchange();
  assert.ok(run('route.length') > 2);
  assert.ok(run('stats !== null && target !== null'));
  assert.match(e.routeStatus.textContent, /A\* ready/);
  assert.strictEqual(run('paused'), true);
  const state = run('JSON.stringify(s)');
  click(10, 10);  // remove pillar while paused
  assert.strictEqual(run('route.length'), 2);
  click(10, 10);  // restore pillar
  assert.ok(run('route.length') > 2);
  click(10, 10, true);  // goal inside the pillar
  run('draw(); control(); control();');
  assert.strictEqual(run('route'), null);
  assert.strictEqual(run('stats'), null);
  assert.strictEqual(run('JSON.stringify(s)'), state, 'no-route state must not advance the drone');
  assert.match(e.routeStatus.textContent, /No route.*goal is inside/);
  assert.match(e.stats.textContent, /waiting/);
  assert.strictEqual(e.essfill.style.width, '0%');
  click(18, 10, true);  // moving the goal restores guidance immediately
  assert.ok(run('route && stats'));
  e.backend.value = 'wasm'; e.backend.onchange();
  assert.ok(run('Number.isFinite(stats.cmin)'));
  e.reset.onclick();
  assert.strictEqual(run('JSON.stringify(s)'), state);
  e.astar.checked = false; e.astar.onchange();
  assert.strictEqual(run('route'), null);
  assert.strictEqual(run('target'), null);
  assert.ok(run('stats !== null'));
  assert.match(e.routeStatus.textContent, /Off/);
  assert.strictEqual(run('tr[2]'), (0.6 + M.DRONE_R) ** 2);
});

test('UI: scenario changes and new forests regenerate the A* route', () => {
  const { elements: e, run } = page();
  e.astar.checked = true; e.astar.onchange();
  e.scenario.value = 'forest'; e.scenario.onchange();
  assert.ok(run('route && stats'));
  const oldTrees = run('JSON.stringify(env.trees)');
  e.newForest.onclick();
  assert.notStrictEqual(run('JSON.stringify(env.trees)'), oldTrees);
  assert.strictEqual(run('JSON.stringify(route.at(-1))'), run('JSON.stringify(env.goal)'));
  e.samples.value = '2000'; e.samples.oninput();
  assert.strictEqual(run('P.K'), 2000);
  run('draw();');
});

test('UI: watching a stalled flight triggers a recovery route to the original goal', () => {
  const { elements: e, run } = page();
  e.watch.checked = true; e.watch.onchange();
  e.samples.value = '100';
  // Zero test noise and initial velocity keep the drone stationary.
  e.sigma.value = '0';
  run('s.vx = 0; P.U.fill(0); for (let i = 0; i < 59; i++) control();');
  assert.strictEqual(run('route'), null);
  assert.strictEqual(run('trail.length'), 120);
  run('control(); draw();');
  assert.match(e.routeStatus.textContent, /recovery route/);
  assert.ok(run('target && route.length > 2'));
  assert.strictEqual(run('JSON.stringify(route.at(-1))'), run('JSON.stringify(env.goal)'));
  e.reset.onclick();
  assert.strictEqual(run('route'), null);
  assert.strictEqual(run('trail.length'), 2);
});

test('dwell requires a full window, spatial confinement and insufficient goal progress', () => {
  const goal = { x: 10, y: 0 };
  const drift = Array.from({ length: 11 }, (_, i) => [i * 0.04, 0]).flat();
  assert.strictEqual(M.isDwelling(drift, goal, 1, 0.5, 0.5), false);
  assert.strictEqual(M.isDwelling(drift, goal, 0.5, 0.5, 0.25), false);
  assert.strictEqual(M.isDwelling(drift, goal, 0.5, 0.5, 0.5), true);
  const loop = Array.from({ length: 11 }, (_, i) => [0, i === 5 ? 1 : 0]).flat();
  assert.strictEqual(M.isDwelling(loop, goal, 0.5, 0.5, 0.25), false);
  assert.strictEqual(M.isDwelling(loop, goal, 0.5, 1, 0.25), true);
});

test('UI: Play retries a held search using the current map', () => {
  const { elements: e, run } = page();
  e.pause.onclick();
  run('env.goal = { x: 10, y: 10 };');
  e.astar.checked = true; e.astar.onchange();
  assert.strictEqual(run('route'), null);
  e.pause.onclick();
  assert.strictEqual(run('route'), null, 'a blocked goal must still hold');
  e.pause.onclick();
  run('env.goal = { x: 18, y: 10 };');
  e.pause.onclick();
  assert.ok(run('route && stats && !paused'));
  const before = run('s.x');
  run('frame(0); frame(50);');
  assert.ok(run('s.x') > before);
});
