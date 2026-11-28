//! Mixed-integer programming via depth-first branch and bound on top of the
//! simplex solver.

use crate::simplex::{self, Problem, Solution, Status};

const INT_TOL: f64 = 1e-6;
const NODE_LIMIT: usize = 50_000;

pub struct MipSolution {
    pub solution: Solution,
    /// Number of LP relaxations solved.
    pub nodes: usize,
    /// True if the node limit stopped the search before optimality was proven.
    pub limit_hit: bool,
}

/// Index of the integer variable whose relaxed value is the most fractional.
fn most_fractional(x: &[f64], integer: &[bool]) -> Option<usize> {
    let mut best = None;
    let mut best_frac = INT_TOL;
    for (j, &v) in x.iter().enumerate() {
        if integer[j] {
            let frac = (v - v.round()).abs();
            if frac > best_frac {
                best_frac = frac;
                best = Some(j);
            }
        }
    }
    best
}

pub fn solve(p: &Problem, integer: &[bool]) -> MipSolution {
    let sense = if p.maximize { -1.0 } else { 1.0 };
    let mut nodes = 0;
    let mut iterations = 0;
    let mut incumbent: Option<Solution> = None;
    let mut limit_hit = false;
    let mut stack = vec![p.clone()];

    // An unbounded relaxation at the root means the MIP is unbounded or infeasible;
    // we report it as unbounded.
    while let Some(node) = stack.pop() {
        if nodes >= NODE_LIMIT {
            limit_hit = true;
            break;
        }
        nodes += 1;
        let sol = simplex::solve(&node);
        iterations += sol.iterations;
        match sol.status {
            Status::Infeasible => continue,
            Status::Unbounded => {
                if nodes == 1 {
                    return MipSolution {
                        solution: Solution { iterations, ..sol },
                        nodes,
                        limit_hit: false,
                    };
                }
                continue;
            }
            Status::Optimal => {}
        }
        // Prune by bound (minimisation sense).
        if let Some(inc) = &incumbent {
            if sense * sol.objective >= sense * inc.objective - 1e-9 {
                continue;
            }
        }
        let Some(j) = most_fractional(&sol.x, integer) else {
            // Integer feasible: snap integer variables and record as the new incumbent.
            let mut sol = sol;
            for (v, &is_int) in sol.x.iter_mut().zip(integer) {
                if is_int {
                    *v = v.round();
                }
            }
            sol.objective = sol.x.iter().zip(&p.objective).map(|(a, b)| a * b).sum();
            incumbent = Some(sol);
            continue;
        };
        let v = sol.x[j];
        let mut down = node.clone();
        down.upper[j] = v.floor();
        let mut up = node;
        up.lower[j] = v.ceil();
        // Push the branch nearer the relaxed value last so it is explored first.
        if v - v.floor() > 0.5 {
            stack.push(down);
            stack.push(up);
        } else {
            stack.push(up);
            stack.push(down);
        }
    }

    let solution = match incumbent {
        Some(s) => Solution { iterations, ..s },
        None => Solution {
            status: Status::Infeasible,
            objective: 0.0,
            x: vec![0.0; p.objective.len()],
            iterations,
        },
    };
    MipSolution { solution, nodes, limit_hit }
}
