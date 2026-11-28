//! Dense two-phase simplex solver.

const EPS: f64 = 1e-9;
const FEAS_TOL: f64 = 1e-7;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Rel {
    Le,
    Ge,
    Eq,
}

#[derive(Clone, Debug)]
pub struct Row {
    pub coefs: Vec<f64>,
    pub rel: Rel,
    pub rhs: f64,
}

/// A linear program over variables with individual bounds.
#[derive(Clone, Debug)]
pub struct Problem {
    pub maximize: bool,
    pub objective: Vec<f64>,
    pub rows: Vec<Row>,
    pub lower: Vec<f64>, // may be -inf
    pub upper: Vec<f64>, // may be +inf
}

#[derive(Clone, Debug, PartialEq)]
pub enum Status {
    Optimal,
    Infeasible,
    Unbounded,
}

#[derive(Clone, Debug)]
pub struct Solution {
    pub status: Status,
    /// Objective value excluding any constant term (only meaningful when Optimal).
    pub objective: f64,
    pub x: Vec<f64>,
    pub iterations: usize,
}

/// How an original variable maps to non-negative solver columns:
/// x = offset + sign * y[pos] - y[neg]
struct VarMap {
    offset: f64,
    pos: usize,
    sign: f64,
    neg: Option<usize>,
}

struct Tableau {
    a: Vec<Vec<f64>>, // m rows, ncols + 1 (last = rhs)
    basis: Vec<usize>,
    ncols: usize,
    iterations: usize,
}

enum Outcome {
    Optimal,
    Unbounded,
}

impl Tableau {
    fn pivot(&mut self, r: usize, c: usize, obj: &mut [f64]) {
        let p = self.a[r][c];
        for v in self.a[r].iter_mut() {
            *v /= p;
        }
        let prow = self.a[r].clone();
        for (i, row) in self.a.iter_mut().enumerate() {
            if i != r {
                let f = row[c];
                if f.abs() > 0.0 {
                    for (v, pv) in row.iter_mut().zip(&prow) {
                        *v -= f * pv;
                    }
                    row[c] = 0.0;
                }
            }
        }
        let f = obj[c];
        if f.abs() > 0.0 {
            for (v, pv) in obj.iter_mut().zip(&prow) {
                *v -= f * pv;
            }
            obj[c] = 0.0;
        }
        self.basis[r] = c;
        self.iterations += 1;
    }

    /// Minimise `cost` over columns `0..allowed`. `cost` has ncols entries.
    fn optimise(&mut self, cost: &[f64], allowed: usize) -> Outcome {
        // Reduced-cost row; last entry tracks -objective.
        let mut obj: Vec<f64> = cost.to_vec();
        obj.push(0.0);
        for (i, &b) in self.basis.iter().enumerate() {
            let f = obj[b];
            if f != 0.0 {
                for (v, av) in obj.iter_mut().zip(&self.a[i]) {
                    *v -= f * av;
                }
            }
        }
        let m = self.a.len();
        let limit = 50_000 + 200 * (m + self.ncols);
        let mut degenerate_streak = 0;
        for _ in 0..limit {
            let bland = degenerate_streak > 25;
            // Entering column.
            let mut enter = None;
            let mut best = -EPS;
            for j in 0..allowed {
                if obj[j] < best {
                    enter = Some(j);
                    if bland {
                        break;
                    }
                    best = obj[j];
                }
            }
            let Some(c) = enter else { return Outcome::Optimal };
            // Leaving row (ratio test, ties -> smallest basis index).
            let mut leave: Option<usize> = None;
            let mut min_ratio = f64::INFINITY;
            for i in 0..m {
                let v = self.a[i][c];
                if v > EPS {
                    let ratio = self.a[i][self.ncols] / v;
                    let better = match leave {
                        None => true,
                        Some(l) => {
                            ratio < min_ratio - 1e-12
                                || (ratio <= min_ratio + 1e-12 && self.basis[i] < self.basis[l])
                        }
                    };
                    if better {
                        min_ratio = ratio;
                        leave = Some(i);
                    }
                }
            }
            let Some(r) = leave else { return Outcome::Unbounded };
            if min_ratio.abs() < 1e-12 {
                degenerate_streak += 1;
            } else {
                degenerate_streak = 0;
            }
            self.pivot(r, c, &mut obj);
        }
        Outcome::Optimal // iteration cap; treat current basis as final
    }
}

pub fn solve(p: &Problem) -> Solution {
    let n = p.objective.len();
    let fail = |status| Solution { status, objective: 0.0, x: vec![0.0; n], iterations: 0 };

    // --- Variable substitution so all solver columns are >= 0 ---
    let mut maps = Vec::with_capacity(n);
    let mut ny = 0;
    let mut rows: Vec<Row> = p.rows.clone();
    let mut bound_rows: Vec<(usize, f64)> = Vec::new(); // (var, upper bound)
    for j in 0..n {
        let (lo, hi) = (p.lower[j], p.upper[j]);
        if lo > hi + FEAS_TOL {
            return fail(Status::Infeasible);
        }
        if lo.is_finite() {
            maps.push(VarMap { offset: lo, pos: ny, sign: 1.0, neg: None });
            ny += 1;
            if hi.is_finite() {
                bound_rows.push((j, hi));
            }
        } else if hi.is_finite() {
            maps.push(VarMap { offset: hi, pos: ny, sign: -1.0, neg: None });
            ny += 1;
        } else {
            maps.push(VarMap { offset: 0.0, pos: ny, sign: 1.0, neg: Some(ny + 1) });
            ny += 2;
        }
    }
    for (j, hi) in bound_rows {
        let mut coefs = vec![0.0; n];
        coefs[j] = 1.0;
        rows.push(Row { coefs, rel: Rel::Le, rhs: hi });
    }

    // --- Build rows in y-space with rhs >= 0 ---
    struct YRow {
        a: Vec<f64>,
        rel: Rel,
        rhs: f64,
    }
    let mut yrows: Vec<YRow> = Vec::new();
    for r in &rows {
        let mut a = vec![0.0; ny];
        let mut rhs = r.rhs;
        for j in 0..n {
            let cj = r.coefs[j];
            if cj == 0.0 {
                continue;
            }
            let m = &maps[j];
            rhs -= cj * m.offset;
            a[m.pos] += cj * m.sign;
            if let Some(k) = m.neg {
                a[k] -= cj;
            }
        }
        let mut rel = r.rel;
        if rhs < 0.0 {
            for v in a.iter_mut() {
                *v = -*v;
            }
            rhs = -rhs;
            rel = match rel {
                Rel::Le => Rel::Ge,
                Rel::Ge => Rel::Le,
                Rel::Eq => Rel::Eq,
            };
        }
        yrows.push(YRow { a, rel, rhs });
    }

    let m = yrows.len();
    let n_slack = yrows.iter().filter(|r| r.rel != Rel::Eq).count();
    let n_art = yrows.iter().filter(|r| r.rel != Rel::Le).count();
    let ncols = ny + n_slack + n_art;
    let art_start = ny + n_slack;

    let mut t = Tableau { a: Vec::with_capacity(m), basis: Vec::with_capacity(m), ncols, iterations: 0 };
    let (mut si, mut ai) = (ny, art_start);
    for r in &yrows {
        let mut row = vec![0.0; ncols + 1];
        row[..ny].copy_from_slice(&r.a);
        row[ncols] = r.rhs;
        match r.rel {
            Rel::Le => {
                row[si] = 1.0;
                t.basis.push(si);
                si += 1;
            }
            Rel::Ge => {
                row[si] = -1.0;
                si += 1;
                row[ai] = 1.0;
                t.basis.push(ai);
                ai += 1;
            }
            Rel::Eq => {
                row[ai] = 1.0;
                t.basis.push(ai);
                ai += 1;
            }
        }
        t.a.push(row);
    }

    // --- Phase 1 ---
    if n_art > 0 {
        let mut cost = vec![0.0; ncols];
        for c in cost.iter_mut().skip(art_start) {
            *c = 1.0;
        }
        t.optimise(&cost, ncols);
        let infeas: f64 = t
            .basis
            .iter()
            .zip(&t.a)
            .filter(|(b, _)| **b >= art_start)
            .map(|(_, row)| row[ncols])
            .sum();
        if infeas > FEAS_TOL * (1.0 + yrows.iter().map(|r| r.rhs).fold(0.0, f64::max)) {
            let mut s = fail(Status::Infeasible);
            s.iterations = t.iterations;
            return s;
        }
        // Drive remaining (zero-level) artificials out of the basis.
        let mut i = 0;
        while i < t.a.len() {
            if t.basis[i] >= art_start {
                if let Some(c) = (0..art_start).find(|&c| t.a[i][c].abs() > 1e-7) {
                    let mut dummy = vec![0.0; ncols + 1];
                    t.pivot(i, c, &mut dummy);
                } else {
                    // Redundant constraint.
                    t.a.remove(i);
                    t.basis.remove(i);
                    continue;
                }
            }
            i += 1;
        }
    }

    // --- Phase 2 ---
    let sense = if p.maximize { -1.0 } else { 1.0 };
    let mut cost = vec![0.0; ncols];
    for j in 0..n {
        let m = &maps[j];
        cost[m.pos] += sense * p.objective[j] * m.sign;
        if let Some(k) = m.neg {
            cost[k] -= sense * p.objective[j];
        }
    }
    if let Outcome::Unbounded = t.optimise(&cost, art_start) {
        let mut s = fail(Status::Unbounded);
        s.iterations = t.iterations;
        return s;
    }

    let mut y = vec![0.0; ncols];
    for (i, &b) in t.basis.iter().enumerate() {
        y[b] = t.a[i][ncols].max(0.0);
    }
    let x: Vec<f64> = maps
        .iter()
        .map(|m| m.offset + m.sign * y[m.pos] - m.neg.map_or(0.0, |k| y[k]))
        .collect();
    let objective = x.iter().zip(&p.objective).map(|(a, b)| a * b).sum();
    Solution { status: Status::Optimal, objective, x, iterations: t.iterations }
}
