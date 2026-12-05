# Repository Guide

## Setup and commands

- Requires Node.js with the built-in `node:test` runner (Node 18+).
- Install the pinned development dependency: `npm ci`.
- Run the demo locally on macOS: `open index.html`. It loads directly from disk; no server or application build is required.
- Rebuild the checked-in WASM payload after editing `kernel.wat`: `npm run build`. This generates `kernel.wasm.js` from the WAT source.
- Run the full test suite: `npm test` (equivalent to `node --test test.js`). Tests are deterministic but exercise thousands of MPPI rollouts and may take several seconds.
- There is no configured linter or formatter. Match the style of the surrounding file and use `npm test` as the required check.

## Layout

- `index.html`: browser UI, canvas rendering, controls, and simulation loop.
- `mppi.js`: DOM-free model and MPPI implementation shared by the browser and Node tests. It exposes `globalThis.MPPI` and `module.exports`.
- `kernel.wat`: source for the WebAssembly rollout/cost hot loop.
- `kernel.wasm.js`: generated, checked-in base64 WASM payload. Never edit it manually.
- `build-wasm.js`: WAT-to-JavaScript payload generator using `wabt`.
- `test.js`: Node test suite covering controller behavior and JS/WASM equivalence.
- `docs/`: static project documentation and images; update it when user-facing behavior or documented architecture changes.

## Project rules

- Keep the app dependency-free at runtime and compatible with direct `file://` loading. Use classic scripts, not browser ES modules or runtime `fetch()` for WASM.
- Keep browser-independent logic in `mppi.js`; UI and drawing code belongs in `index.html`.
- Preserve deterministic seeded simulations. Add tests with fixed seeds and assert outcomes rather than timing values.
- `rolloutJS` and `kernel.wat` intentionally perform the same f64 operations in the same order so their costs match bit-for-bit. Change both implementations together, rebuild `kernel.wasm.js`, and run `npm test`.
- Preserve packed data layouts: controls are `K * T * 2` f64 values (`ax, ay`), and trees are triples (`x, y, (r + DRONE_R)^2`). Recreate typed-array views after WebAssembly memory growth.
- Use the existing plain JavaScript style: CommonJS for Node tooling, semicolons, two-space indentation, `const` by default, and concise comments explaining algorithmic intent.
- Do not commit `node_modules/`, `.claude/`, `tasks/`, or OS metadata.
