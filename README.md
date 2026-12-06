# MPPI drone in a forest

A 2D overhead demo of **Model Predictive Path Integral (MPPI)** control. A point-mass drone flies through pillars to a goal. You set the temperature λ and watch how a thousand imagined futures turn into one plan.

It is plain JavaScript and runs from disk. No server and no build step are needed to run it.

**Live demo:** https://mraad.github.io/drone-mppi/  
**Documentation:** https://mraad.github.io/drone-mppi/docs/

## Run it

Open the live demo, or open `index.html` from a clone by double-clicking it. That's all.

To check the logic:

```sh
npm ci          # only needed for the WASM build tool (wabt)
npm run build   # kernel.wat -> kernel.wasm.js (already built; rerun only if you edit kernel.wat)
npm test        # MPPI behavior, A* routing, guided JS/WASM equivalence, and UI controls
```

## What you see

| On screen | Meaning |
|---|---|
| Quadcopter frame + short line | The drone, seen from above: a body, four arms and four rotors. The red nose faces the direction of flight. It is drawn at 2× the 0.3 m collision radius so it is easy to see. The line shows velocity. |
| Green discs | Pillars (trees) |
| Green ring | Goal |
| Faint grey lines | Sampled futures. Darker means a bigger weight (more vote) |
| Faint red lines | Red paths hit a pillar or leave the map. With A* enabled, they also include paths that enter a pillar’s 0.2 m clearance margin. |
| Orange line | The single cheapest future |
| Thick blue line | The new plan: the weighted average |
| Dashed purple line / purple dot | Optional A* route / current MPPI waypoint target |
| Red / green flash | Crash / goal reached. The drone then resets to the start |

Controls: optional A* route guidance (off by default), λ (log slider, 0.01 to 10⁷), samples K (100 to 20 000), noise σ, rollout backend (JS or WebAssembly), and how many futures to draw. Click to add or remove a pillar. Shift+click moves the goal.

The stats box shows the **effective sample size**, `ESS = 1 / Σ wₖ²`. It is the clearest single number for what λ does. ESS ≈ 1 means the best future wins. ESS ≈ K means every future gets an equal vote.

## Optional A* route guidance

Enable **A* route guidance** to plan a route **before** MPPI proceeds. The dashed purple line shows that route; the purple dot shows the current waypoint. MPPI targets the furthest waypoint it can see without crossing an inflated pillar, while arrival is still checked against the real goal.

Enable **Watch flight path and recover if stuck** to draw the last ten simulated seconds in teal. With immediate A* guidance off, the watcher checks a sliding window of flight positions. A* starts when every position stays within the dwell radius of their mean and net progress toward the goal falls below the selected minimum. The defaults are 3 simulated seconds, a 0.5 m radius, and 0.25 m minimum progress. The Stuck detection sliders are always visible, so you can set them before enabling the watcher. The drone follows the purple route to the original goal. Resetting or editing the map starts a new observation.

A* uses an eight-connected 0.25 m grid, a Euclidean heuristic, and deterministic tie breaking. Pillars are enlarged by the 0.3 m drone radius plus a 0.2 m tracking margin; the route stays at least 0.5 m inside the map. Every connection and smoothing shortcut is checked for swept clearance. MPPI uses the same extra pillar margin in this mode, on both JS and WASM backends. The rollout algorithm and packed memory layouts are unchanged.

Toggling guidance, resetting, selecting a scenario, planting/removing a pillar, or moving the goal recomputes the route before planning, even while paused. If MPPI drifts out of sight of all remaining waypoints, the route is recomputed from its current position. If the endpoints are blocked or the grid cannot find a route with clearance, the simulation holds its state and shows **No route with clearance**. If you pause a held flight and press **Play**, A* retries from the current position. If the search still fails, the status identifies a clearance problem at the drone or goal, or a failure to connect them on the grid. Remove nearby pillars or reset if the drone lacks clearance. Shift+click to move a blocked goal. Open a wider passage if the grid cannot connect the two.

**A* finds a geometric route, not a dynamically guaranteed flight.** High initial velocity, high λ, and insufficient sampling can still cause a crash. Grid resolution and clearance can also reject narrow passages. The original MPPI-only behavior and the λ measurements below use A* **off**. Tests cover guided flights through the pillar and forest seeds 1 and 7, with planner seeds 1 and 42 at λ = 1; they assert identical JS/WASM plans and states.

## The algorithm, step by step

Each step below maps to a numbered comment in `mppiStep` in `mppi.js`.

**Model.** The state is position and velocity `(x, y, vx, vy)`. The control is acceleration `(ax, ay)`, clamped to ±10 m/s². Semi-implicit Euler at `dt = 0.05 s`:

```
v ← v + a·dt
p ← p + v·dt
```

**1. A plan.** `U` holds 30 accelerations, which is 1.5 s at 0.05 s per step. It starts at zero.

**2. Shake it.** Draw K noise sequences `εₖ`, each with standard deviation σ per step and per axis. The noise is smooth in time: `εₜ = 0.9·εₜ₋₁ + √(1−0.9²)·σ·n`, with `n ~ N(0,1)`. With white noise, the random pushes inside one future mostly cancel. At 12 m/s, not one of 1000 white-noise futures missed the pillar. With smooth noise, about 10 % miss, split evenly between left and right. The page stores the perturbed controls `Vₖ = clamp(U + εₖ)` directly, so clamping stays consistent.

**3. Roll out.** Simulate each `Vₖ` from the current state through the model. This gives K futures.

**4. Cost.** For each future, sum over its 30 steps:
- the distance to the goal, a small cost every step;
- `HIT = 1000` for each step inside a pillar (inflated by the drone radius) or off the map.

The collision cost is large but finite. Futures that all crash still rank: the one that crashes later or for less time is cheaper.

**5. Weights.** `wₖ = exp(-(cₖ - c_min) / λ)`, then normalize so the weights sum to 1. Subtracting `c_min` changes nothing mathematically, because it cancels in the normalization. But it keeps the best weight at exactly 1. Without it, a small λ underflows every weight to 0, the sum becomes 0/0, and you get NaN. That is exactly the regime this demo wants to show.

**6. Average.** `U ← Σ wₖ Vₖ`. This equals `U + Σ wₖ εₖ`: the weighted average of the noise you tried, added to the old plan. Samples with weight below 1e-12 are skipped, which saves time at low λ.

**7. Receding horizon.** Fly only `U[0]` for one step. Shift the plan left by one step and pad the end with zero. The next iteration warm-starts from what is left of this plan.

**8. No gradients.** Nothing above needs a derivative of the model or the cost. The cost can be discontinuous (it jumps by 1000 at a pillar edge) and it still works. Every rollout is independent, so the work is embarrassingly parallel.

## Why λ matters: what the demo shows

Use the **Pillar dead ahead** scenario. The drone starts at 12 m/s, pointed straight at a pillar on the line to the goal. Stopping at 10 m/s² takes 7.2 m, but the pillar edge is only 6.5 m away. So the drone cannot brake. It must swerve left or right, or crash.

Measured with `K = 1000`, `σ = 5`, 5 seeds each (from `npm test` and a sweep script). One step is 0.05 s.

| λ | Result | Why |
|---|---|---|
| 0.01 to 1 | Goal in ~1.5 s, every seed | A few cheap futures hold almost all the weight (ESS of a few). The drone commits to one side at once. |
| 10 to 30 | Goal in 1.7 to 2.3 s | Softer, but still decisive. |
| 100 to 1 000 | Swerves, survives, does not reach the goal within 15 s | Crashing futures are voted out, but the goal term (a few units of cost per step) is small next to λ. Many safe futures get similar votes, so the goal pull averages away. |
| 3 000 | Crashes in 4 of 5 seeds | λ is now larger than a few collision steps (1000 each). Crashing futures start to get real votes. |
| ≥ 10 000 | **Crashes** at ~0.55 s, every seed | Every future gets nearly an equal vote, crashers included. The noise averages to ≈ 0 (its mean shrinks like σ/√K). The plan stays near zero, and the drone coasts straight in. |

λ only means something relative to cost differences. Here, one step of distance cost is about 1 to 15 units. One step in a pillar costs 1000. So "low" λ means below ~30, and "high" means above ~3000.

### Left versus right: what really happens

The story says: at high λ, half the safe futures go left and half go right, and their average flies into the pillar. The demo tests this, and the full story is more interesting.

- **Within one iteration it is true.** At λ = 300, about 50 safe futures pass left and about 50 pass right. Their sideways pushes mostly cancel, so the new blue plan points much straighter than either group. You can see this on screen: two fans of grey lines, and a blue line between them.
- **Across iterations, warm-starting breaks the tie.** The split is never exactly 50/50. The plan moves a little toward the bigger side. Step 7 keeps that plan, so the next 1000 samples are centered a little to that side, and more of them pass that way. The imbalance grows each step. With ~10 iterations before impact, it wins in time. In 5 seeds at λ = 100 to 1000 the drone never crashed (a test asserts this at λ = 300).
- **The crash you see at high λ comes from votes for crashing futures**, not only from left and right cancelling. Once λ is bigger than a few collision steps, futures that hit the pillar get almost the same vote as safe ones. Then the average is close to "do nothing".

So the practical rule holds: a low λ commits to the best future at once. A medium λ wastes time on a mushy average, and is only rescued by warm-starting. A high λ flies into the pillar.

## WebAssembly: the experiment

`kernel.wat` is the hot loop (rollout + cost) written by hand in WebAssembly text. `build-wasm.js` assembles it with the `wabt` npm package. It writes the 376-byte binary into `kernel.wasm.js` as base64, inside a classic `<script>`. That is how it loads from `file://`: browsers block `fetch()` of a `.wasm` file and ES modules on `file://`, but a plain script tag works.

JS still generates the noise and does the weighting. It copies the controls into WASM memory and calls `rollout(...)` once per iteration.

The kernel mirrors `rolloutJS` op for op in f64, using only `+ − × √` and `<`. Those are exactly rounded in both, so the costs match **bit for bit**. The test asserts this on 2000 random sequences through a 28-tree forest. It also asserts that a full closed-loop flight gives the same result with either backend.

Measured in Node 26 (V8, the same engine as Chrome), 28 trees, M-series Mac:

| K | Rollout, JS | Rollout, WASM | Full iteration (JS backend) |
|---|---|---|---|
| 1 000 | 0.81 ms | 0.42 ms | 2.4 ms |
| 5 000 | 4.23 ms | 1.96 ms | 14.0 ms |
| 20 000 | 16.8 ms | 8.0 ms | 57 ms |

What this shows:
- WASM makes the rollout about **2× faster**.
- But the rollout is only about a third of each iteration. **Generating the Gaussian noise costs more than the rollout.** Box-Muller needs `log`, `sqrt`, `sin` and `cos`. So switching to WASM saves ~0.4 ms of a ~2.5 ms step at K = 1000. You can see this split live in the stats box.
- At the default K = 1000, everything fits easily in the 50 ms control period with either backend. WASM starts to matter near K = 20 000, where the JS iteration is about 55 ms.

## GPU: decided against, with numbers

MPPI is the textbook GPU workload: K independent rollouts. It would make sense to move both the noise and the rollout into a WebGPU compute shader. I did not build it, for these reasons:

- At K = 1000, the whole iteration takes ~2.5 ms on the CPU. A GPU dispatch plus `mapAsync` readback typically costs on the order of a millisecond or more on its own. It also makes the control loop asynchronous.
- WGSL has no f64. Costs would differ from the JS reference, so the bit-exact check above would no longer be possible.
- It adds a second code path, with a different language and buffer management, to a demo whose point is clarity.

When it would pay off: at about **K ≥ 20 000**, or if the noise moved onto the GPU too (a hash-based PRNG in the shader). Then the GPU removes the noise cost as well as the rollout cost. Only the weighted average (K × 60 numbers) or the costs (K numbers) need to come back. That is the upgrade path if you want 100 000 samples.

## Files

| File | What |
|---|---|
| `index.html` | Page, canvas drawing, controls. Loads the two scripts below. |
| `mppi.js` | All MPPI logic plus A* routing and waypoint selection: model, cost, sampling, weights, plan update, scenarios. Works in the browser and in Node. |
| `kernel.wat` | WebAssembly rollout + cost kernel (source). |
| `kernel.wasm.js` | Generated: the assembled kernel as base64. |
| `build-wasm.js` | Assembles `kernel.wat` → `kernel.wasm.js`. |
| `test.js` | Node tests (`npm test`). |

## Simplifications

- Point-mass double integrator. There is no drag, attitude or motor model.
- The noise smoothing is a fixed AR(1) filter (0.9). Real systems often use colored noise or spline-parameterized controls.
- There is no control-effort term in the cost. Full MPPI adds `λ·uᵀΣ⁻¹ε`, which matters when controls are expensive. It is omitted here to keep the cost readable.
- Collision is a circle test per step. A fast drone can tunnel through a thin pillar between two steps. The pillars here are large compared with ~0.4 m of travel per step.

## License

MIT. See [LICENSE](LICENSE).
