t # Optima

A linear programming solver written in Rust, compiled to WebAssembly, with a
browser interface. Solving runs entirely client-side; there is no server component.

## Features

- Two-phase dense simplex solver
- Integer and binary variables (mixed-integer programs) via branch and bound
- `<=`, `>=` and `=` constraints
- Variable bounds (including negative lower bounds) and free variables
- Detects infeasible and unbounded models
- Handles redundant equality constraints and degenerate cycling (Bland's rule fallback)
- Web UI: model editor, example models, variable values, constraint activity/slack
  with binding constraints highlighted, and a feasible-region plot for 2-variable models

## Requirements

- Rust (edition 2024, i.e. Rust 1.85+)
- The `wasm32-unknown-unknown` target: `rustup target add wasm32-unknown-unknown`
- [`wasm-pack`](https://rustwasm.github.io/wasm-pack/)
- Python 3 (only used to serve the static files)

## Build and run

```sh
./build.sh serve     # build the WASM into web/pkg, then serve http://localhost:8080
./build.sh           # build only
cargo test           # run the solver tests
```

Any static file server works for `web/`; the page must be served over HTTP
(not opened via `file://`) so the browser can load the `.wasm` module.

## Model format

```
# comments start with # or //
maximize: 3x + 2y
subject to
  c1: x + y <= 4        # optional label before the colon
  x + 3y <= 6
  x <= 3                # unlabelled single-variable relation = bound
  x >= -2               # bounds replace the default x >= 0
free z                  # z may take any sign
int x, y                # x and y must be integers
bin b                   # b must be 0 or 1
```

- Start with `maximize:` or `minimize:` (`max`/`min` also work).
- `subject to`, `s.t.` or `st` header lines are optional.
- Relations: `<=`, `>=`, `=`. Variables and constants may appear on either side.
- Coefficients may be written `3x`, `3 x`, `3*x`, `0.5x` or `1/2 x`; constants in
  the objective are allowed.
- Variables default to `>= 0`. A one-variable relation without a label sets a bound
  instead of adding a row; give it a label (`cap: x <= 3`) to keep it as a constraint.

## Project layout

| Path | Purpose |
| --- | --- |
| `src/simplex.rs` | Simplex solver (variable substitution, phase 1/2) |
| `src/mip.rs` | Branch-and-bound for integer/binary variables |
| `src/parser.rs` | Text format parser |
| `src/lib.rs` | `solve(text) -> JSON` API, exported to JS via `wasm-bindgen`, plus tests |
| `web/` | Static frontend (`index.html`, `about.html` theory page, `app.js`, `style.css`); `web/pkg` is generated |
| `build.sh` | Build/serve helper |

## JavaScript API

```js
import init, { solve } from "./pkg/optima_wasm.js";
await init();
const result = JSON.parse(solve("maximize: x + y\nsubject to\n x + 2y <= 4\n x <= 3"));
// result.status: "optimal" | "infeasible" | "unbounded" | "error"
// result.objective, result.variables[], result.constraints[], result.iterations
```

## Limitations

- Integer search is plain depth-first branch and bound (no cuts or presolve), capped at
  50,000 nodes; large integer models may stop early with a "node limit" message.
- No dual values or sensitivity analysis.
- Dense tableau, so best suited to small and medium problems.
