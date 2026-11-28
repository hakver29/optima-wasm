//! Linear and mixed-integer programming solver with a WebAssembly interface.

pub mod mip;
pub mod parser;
pub mod simplex;

use serde::Serialize;
use simplex::{Rel, Status};
use wasm_bindgen::prelude::*;

#[derive(Serialize)]
struct VarOut {
    name: String,
    value: f64,
    lower: Option<f64>,
    upper: Option<f64>,
    integer: bool,
}

#[derive(Serialize)]
struct RowOut {
    name: String,
    coefs: Vec<f64>,
    rel: &'static str,
    rhs: f64,
    activity: f64,
    slack: f64,
    binding: bool,
}

#[derive(Serialize)]
struct Output {
    status: &'static str,
    message: Option<String>,
    maximize: bool,
    objective: Option<f64>,
    variables: Vec<VarOut>,
    constraints: Vec<RowOut>,
    iterations: usize,
    /// Branch-and-bound nodes (LP relaxations) solved; 1 for pure LPs.
    nodes: usize,
}

fn finite(v: f64) -> Option<f64> {
    v.is_finite().then_some(v)
}

fn error_output(msg: String) -> Output {
    Output {
        status: "error",
        message: Some(msg),
        maximize: false,
        objective: None,
        variables: vec![],
        constraints: vec![],
        iterations: 0,
        nodes: 0,
    }
}

/// Parse and solve an LP given as text. Returns the result as a JSON string.
pub fn solve_text(text: &str) -> String {
    let out = match parser::parse(text) {
        Err(e) => error_output(e),
        Ok(model) => {
            let mip = mip::solve(&model.problem, &model.integer);
            let sol = mip.solution;
            let ok = sol.status == Status::Optimal;
            let p = &model.problem;
            let constraints = p
                .rows
                .iter()
                .zip(&model.row_names)
                .map(|(r, name)| {
                    let activity: f64 = r.coefs.iter().zip(&sol.x).map(|(a, b)| a * b).sum();
                    let slack = match r.rel {
                        Rel::Le => r.rhs - activity,
                        Rel::Ge => activity - r.rhs,
                        Rel::Eq => 0.0,
                    };
                    RowOut {
                        name: name.clone(),
                        coefs: r.coefs.clone(),
                        rel: match r.rel {
                            Rel::Le => "<=",
                            Rel::Ge => ">=",
                            Rel::Eq => "=",
                        },
                        rhs: r.rhs,
                        activity,
                        slack,
                        binding: ok && slack.abs() < 1e-7,
                    }
                })
                .collect();
            Output {
                status: match sol.status {
                    Status::Optimal => "optimal",
                    Status::Infeasible => "infeasible",
                    Status::Unbounded => "unbounded",
                },
                message: mip.limit_hit.then(|| {
                    if ok {
                        "Node limit reached: solution is feasible but may not be optimal".to_string()
                    } else {
                        "Node limit reached before any integer solution was found".to_string()
                    }
                }),
                maximize: p.maximize,
                objective: ok.then(|| sol.objective + model.constant),
                variables: model
                    .names
                    .iter()
                    .enumerate()
                    .map(|(j, n)| VarOut {
                        name: n.clone(),
                        value: if ok { sol.x[j] } else { 0.0 },
                        lower: finite(p.lower[j]),
                        upper: finite(p.upper[j]),
                        integer: model.integer[j],
                    })
                    .collect(),
                constraints,
                iterations: sol.iterations,
                nodes: mip.nodes,
            }
        }
    };
    serde_json::to_string(&out).unwrap()
}

/// WebAssembly entry point.
#[wasm_bindgen]
pub fn solve(text: &str) -> String {
    solve_text(text)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn run(text: &str) -> serde_json::Value {
        serde_json::from_str(&solve_text(text)).unwrap()
    }
    fn obj(v: &serde_json::Value) -> f64 {
        v["objective"].as_f64().unwrap()
    }

    #[test]
    fn classic_max() {
        let r = run("maximize: 3x + 2y\nsubject to\n x + y <= 4\n x + 3y <= 6\n x <= 3");
        assert_eq!(r["status"], "optimal");
        assert!((obj(&r) - 11.0).abs() < 1e-9);
    }

    #[test]
    fn min_with_ge_and_eq() {
        // min 2a + 3b st a + b >= 4, a - b = 1 -> a=2.5,b=1.5 => 9.5
        let r = run("min: 2a + 3b\n a + b >= 4\n a - b = 1");
        assert_eq!(r["status"], "optimal");
        assert!((obj(&r) - 9.5).abs() < 1e-9);
    }

    #[test]
    fn infeasible() {
        let r = run("max: x\n x + y <= 1\n x + y >= 3");
        assert_eq!(r["status"], "infeasible");
    }

    #[test]
    fn unbounded() {
        let r = run("max: x + y\n x - y <= 1");
        assert_eq!(r["status"], "unbounded");
    }

    #[test]
    fn free_and_negative_bounds() {
        // min x with x >= -5 (bound, not row)
        let r = run("min: x\n x >= -5\n x + y <= 10");
        assert!((obj(&r) + 5.0).abs() < 1e-9);
        // free variable
        let r = run("min: z\nfree z\n z >= -7 + y\n y <= 0");
        assert_eq!(r["status"], "optimal");
        let r = run("min: z\nfree z\n z + y >= -3\n y <= 1\n y >= 1");
        assert!((obj(&r) + 4.0).abs() < 1e-9);
    }

    #[test]
    fn upper_only_bound_on_free_side() {
        // x <= 4 with x free (lower -inf): max x -> 4
        let r = run("max: x\nfree x\n x <= 4\n x + y <= 100");
        assert!((obj(&r) - 4.0).abs() < 1e-9);
    }

    #[test]
    fn redundant_equalities() {
        let r = run("max: x + y\n x + y = 2\n 2x + 2y = 4\n x <= 1");
        assert_eq!(r["status"], "optimal");
        assert!((obj(&r) - 2.0).abs() < 1e-9);
    }

    #[test]
    fn degenerate_klee_minty_like() {
        let r = run("max: 100a + 10b + c\n a <= 1\n 20a + b <= 100\n 200a + 20b + c <= 10000\n a+b+c>=0");
        assert_eq!(r["status"], "optimal");
        assert!((obj(&r) - 10000.0).abs() < 1e-6);
    }

    #[test]
    fn constants_and_fractions() {
        let r = run("max: 1/2 x + 5\n x <= 4\n y >= 0\n x + y <= 10");
        assert!((obj(&r) - 7.0).abs() < 1e-9);
    }

    #[test]
    fn integer_knapsack() {
        // Classic textbook integer program; optimum is 13 (a=2, b=0, c=1).
        let r = run("max: 5a + 4b + 3c\n 2a + 3b + c <= 5\n 4a + b + 2c <= 11\n 3a + 4b + 2c <= 8\nint a, b, c");
        assert_eq!(r["status"], "optimal");
        assert!((obj(&r) - 13.0).abs() < 1e-9);
        assert!(r["variables"][0]["integer"].as_bool().unwrap());
    }

    #[test]
    fn integer_rounds_down_relaxation() {
        // LP optimum is x=3.5 -> 7; integer optimum x=3 -> 6.
        let r = run("max: 2x\n 2x <= 7\n y <= 1\nint x");
        // single-variable relations are bounds: x <= 3.5
        assert_eq!(r["status"], "optimal");
        assert!((obj(&r) - 6.0).abs() < 1e-9);
        assert!((r["variables"][0]["value"].as_f64().unwrap() - 3.0).abs() < 1e-9);
    }

    #[test]
    fn integer_infeasible() {
        // 0.2 <= x <= 0.8 has no integer point.
        let r = run("max: x\n x >= 0.2\n x <= 0.8\nint x");
        assert_eq!(r["status"], "infeasible");
    }

    #[test]
    fn binary_selection() {
        // 0/1 knapsack, capacity 10: best is b+c (value 14, weight 9).
        let r = run("max: 6a + 8b + 6c\n 5a + 6b + 3c <= 10\nbin a, b, c");
        assert_eq!(r["status"], "optimal");
        assert!((obj(&r) - 14.0).abs() < 1e-9);
    }

    #[test]
    fn mixed_integer() {
        // x integer, y continuous: max x + y st 2x + 2y <= 5, x <= 2.4 -> x=2, y=0.5.
        let r = run("max: x + y\n 2x + 2y <= 5\n x <= 2.4\nint x");
        assert!((obj(&r) - 2.5).abs() < 1e-9);
    }

    #[test]
    fn parse_errors() {
        assert_eq!(run("hello")["status"], "error");
        assert_eq!(run("max: x\n x ?? 3")["status"], "error");
        assert_eq!(run("max: x\n x + y")["status"], "error");
    }
}
