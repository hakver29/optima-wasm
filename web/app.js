import init, { solve } from "./pkg/optima_wasm.js";

const EXAMPLES = {
  "Production planning (2 vars)": `# Maximise profit from two products
maximize: 40 chairs + 30 tables
subject to
  wood:   2 chairs + 3 tables <= 120
  labour: 4 chairs + 2 tables <= 160
  chairs <= 35`,
  "Diet problem (minimise)": `minimize: 0.6 bread + 0.35 milk + 1.2 cheese
subject to
  calories: 250 bread + 120 milk + 400 cheese >= 2000
  protein:  8 bread + 9 milk + 25 cheese >= 55
  calcium:  20 bread + 300 milk + 200 cheese >= 800
  milk <= 10`,
  "Transportation": `minimize: 8 a1 + 6 a2 + 10 a3 + 9 b1 + 12 b2 + 13 b3
subject to
  supplyA: a1 + a2 + a3 <= 35
  supplyB: b1 + b2 + b3 <= 50
  d1: a1 + b1 = 45
  d2: a2 + b2 = 20
  d3: a3 + b3 = 10`,
  "Integer: production (int)": `# Same as the LP, but whole items only
maximize: 40 chairs + 30 tables
subject to
  wood:   2 chairs + 3 tables <= 121
  labour: 4 chairs + 2 tables <= 161
int chairs, tables`,
  "Binary: knapsack (bin)": `# Pick items to maximise value within the weight limit
maximize: 6 a + 8 b + 6 c + 5 d
subject to
  weight: 5 a + 6 b + 3 c + 4 d <= 10
bin a, b, c, d`,
  "Infeasible": `maximize: x + y
subject to
  x + y <= 2
  x + y >= 5`,
  "Unbounded": `maximize: x + y
subject to
  x - y <= 1`,
};

const $ = (id) => document.getElementById(id);
const model = $("model"), btn = $("solve");
const fmt = (v) => (Math.abs(v) < 1e-9 ? 0 : +v.toFixed(6)).toString();
const esc = (s) => s.replace(/[&<>]/g, (c) => ({ "&": "&amp;", "<": "&lt;", ">": "&gt;" })[c]);

for (const name of Object.keys(EXAMPLES)) $("examples").add(new Option(name, name));
$("examples").onchange = (e) => {
  if (EXAMPLES[e.target.value]) { model.value = EXAMPLES[e.target.value]; run(); }
  e.target.value = "";
};
model.value = EXAMPLES["Production planning (2 vars)"];

function run() {
  const r = JSON.parse(solve(model.value));
  const st = $("status"), out = $("out"), plot = $("plot");
  st.className = "status " + r.status;
  plot.hidden = true;
  out.innerHTML = "";
  if (r.status === "error") {
    st.textContent = "Error";
    out.innerHTML = `<div class="err">${esc(r.message)}</div>`;
    return;
  }
  if (r.status !== "optimal") {
    st.textContent = r.status === "infeasible"
      ? "Infeasible – no point satisfies all constraints"
      : "Unbounded – the objective can improve indefinitely";
    if (r.variables.length === 2) drawPlot(r, plot, false);
    return;
  }
  st.textContent = `Optimal · ${r.maximize ? "max" : "min"} objective = ${fmt(r.objective)}`;
  out.innerHTML =
    `<table><tr><th>Variable</th><th>Value</th></tr>${r.variables.map((v) => `<tr><td>${esc(v.name)}</td><td class="num">${fmt(v.value)}</td></tr>`).join("")}</table>` +
    (r.constraints.length
      ? `<table><tr><th>Constraint</th><th>Activity</th><th>Slack</th><th></th></tr>${r.constraints.map((c) =>
          `<tr class="${c.binding ? "binding" : ""}"><td>${esc(c.name)}</td><td class="num">${fmt(c.activity)} ${c.rel} ${fmt(c.rhs)}</td><td class="num">${fmt(c.slack)}</td><td>${c.binding ? "binding" : ""}</td></tr>`).join("")}</table>`
      : "") +
    (r.message ? `<div class="err">${esc(r.message)}</div>` : "") +
    `<small>${r.iterations} simplex iterations` +
    (r.variables.some((v) => v.integer) ? ` · ${r.nodes} branch-and-bound nodes` : "") +
    `</small>`;
  if (r.variables.length === 2) drawPlot(r, plot, true);
}

// Clip polygon by half-plane a*x + b*y <= c
function clip(poly, a, b, c) {
  const res = [];
  for (let i = 0; i < poly.length; i++) {
    const p = poly[i], q = poly[(i + 1) % poly.length];
    const fp = a * p[0] + b * p[1] - c, fq = a * q[0] + b * q[1] - c;
    if (fp <= 0) res.push(p);
    if ((fp < 0 && fq > 0) || (fp > 0 && fq < 0)) {
      const t = fp / (fp - fq);
      res.push([p[0] + t * (q[0] - p[0]), p[1] + t * (q[1] - p[1])]);
    }
  }
  return res;
}

// 2-variable view: feasible region, constraint lines and the optimum.
function drawPlot(r, canvas, solved) {
  canvas.hidden = false;
  const ctx = canvas.getContext("2d"), W = canvas.width, H = canvas.height, pad = 40;
  const fg = getComputedStyle(document.body).color;
  const accent = getComputedStyle(document.documentElement).getPropertyValue("--accent").trim();
  ctx.clearRect(0, 0, W, H);
  // Half-planes [a, b, c] meaning a x + b y <= c
  const hp = [], lines = [];
  for (const c of r.constraints) {
    const [a, b] = c.coefs;
    if (c.rel !== ">=") hp.push([a, b, c.rhs]);
    if (c.rel !== "<=") hp.push([-a, -b, -c.rhs]);
    lines.push([a, b, c.rhs]);
  }
  r.variables.forEach((v, j) => {
    const e = j ? [0, 1] : [1, 0];
    if (v.lower !== null) hp.push([-e[0], -e[1], -v.lower]);
    if (v.upper !== null) hp.push([e[0], e[1], v.upper]);
    // draw finite bounds as lines too
    if (v.lower !== null) lines.push([e[0], e[1], v.lower]);
    if (v.upper !== null) lines.push([e[0], e[1], v.upper]);
  });
  const pt = solved ? [r.variables[0].value, r.variables[1].value] : [0, 0];
  let M = 10;
  for (const [a, b, c] of lines) {
    if (a) M = Math.max(M, Math.abs(c / a) * 1.2);
    if (b) M = Math.max(M, Math.abs(c / b) * 1.2);
  }
  M = Math.min(M, 1e6);
  M = Math.max(M, Math.abs(pt[0]) * 1.3, Math.abs(pt[1]) * 1.3);
  const lo = r.variables.map((v) => (v.lower === null ? -M : Math.min(0, v.lower)));
  let poly = [[lo[0], lo[1]], [M, lo[1]], [M, M], [lo[0], M]];
  for (const [a, b, c] of hp) poly = clip(poly, a, b, c);
  const sx = (x) => pad + ((x - lo[0]) / (M - lo[0])) * (W - 2 * pad);
  const sy = (y) => H - pad - ((y - lo[1]) / (M - lo[1])) * (H - 2 * pad);

  ctx.strokeStyle = fg; ctx.fillStyle = fg; ctx.globalAlpha = 0.5; ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(pad, H - pad); ctx.lineTo(W - pad, H - pad);
  ctx.moveTo(pad, H - pad); ctx.lineTo(pad, pad);
  ctx.stroke();
  ctx.font = "12px system-ui"; ctx.globalAlpha = 0.8;
  ctx.fillText(r.variables[0].name + " →", W - pad - 30, H - pad + 28);
  ctx.fillText("↑ " + r.variables[1].name, 6, pad - 14);
  ctx.fillText(`${fmt(lo[0])} … ${fmt(M)}`, pad, H - pad + 16);

  if (poly.length > 2) {
    ctx.globalAlpha = 0.2; ctx.fillStyle = accent; ctx.beginPath();
    poly.forEach(([x, y], i) => (i ? ctx.lineTo(sx(x), sy(y)) : ctx.moveTo(sx(x), sy(y))));
    ctx.closePath(); ctx.fill();
  }
  ctx.globalAlpha = 0.8; ctx.lineWidth = 1.5;
  lines.forEach(([a, b, c], i) => {
    let seg;
    if (b) seg = [[lo[0], (c - a * lo[0]) / b], [M, (c - a * M) / b]];
    else if (a) seg = [[c / a, lo[1]], [c / a, M]];
    else return;
    ctx.strokeStyle = `hsl(${(i * 67) % 360} 60% 50%)`;
    ctx.beginPath(); ctx.moveTo(sx(seg[0][0]), sy(seg[0][1])); ctx.lineTo(sx(seg[1][0]), sy(seg[1][1])); ctx.stroke();
  });
  if (solved) {
    ctx.globalAlpha = 1; ctx.fillStyle = "#e03131";
    ctx.beginPath(); ctx.arc(sx(pt[0]), sy(pt[1]), 6, 0, 7); ctx.fill();
    ctx.fillStyle = fg; ctx.fillText(`(${fmt(pt[0])}, ${fmt(pt[1])})`, sx(pt[0]) + 10, sy(pt[1]) - 8);
  }
}

btn.onclick = run;
model.addEventListener("keydown", (e) => { if (e.key === "Enter" && (e.ctrlKey || e.metaKey)) run(); });
btn.disabled = true;
init().then(() => { btn.disabled = false; run(); }).catch((e) => {
  $("status").className = "status error";
  $("status").textContent = "Failed to load WebAssembly: " + e;
});
