//! Parser for a small, human-friendly LP text format:
//!
//! ```text
//! maximize: 3x + 2y
//! subject to
//!   c1: x + y <= 4
//!   x + 3y <= 6
//!   x <= 3          # single-variable relations are bounds
//! free z            # optional: unrestricted-sign variables
//! int x, y          # optional: integer variables
//! bin b             # optional: binary (0/1) variables
//! ```
//! Variables are >= 0 unless stated otherwise via bounds or `free`.

use crate::simplex::{Problem, Rel, Row};

pub struct Model {
    pub problem: Problem,
    pub names: Vec<String>,
    /// Per-variable integrality flag (parallel to `names`).
    pub integer: Vec<bool>,
    pub row_names: Vec<String>,
    pub constant: f64,
}

#[derive(Default)]
struct Expr {
    terms: Vec<(String, f64)>,
    constant: f64,
}

struct Lexer<'a> {
    s: &'a [u8],
    i: usize,
}

impl<'a> Lexer<'a> {
    fn ws(&mut self) {
        while self.i < self.s.len() && self.s[self.i].is_ascii_whitespace() {
            self.i += 1;
        }
    }
    fn peek(&mut self) -> Option<u8> {
        self.ws();
        self.s.get(self.i).copied()
    }
}

fn is_ident_start(c: u8) -> bool {
    c.is_ascii_alphabetic() || c == b'_'
}

fn parse_expr(text: &str) -> Result<Expr, String> {
    let mut lx = Lexer { s: text.as_bytes(), i: 0 };
    let mut e = Expr::default();
    if lx.peek().is_none() {
        return Err("empty expression".into());
    }
    while let Some(_) = lx.peek() {
        let mut sign = 1.0;
        let mut saw_sign = false;
        while let Some(c) = lx.peek() {
            if c == b'+' || c == b'-' {
                if c == b'-' {
                    sign = -sign;
                }
                saw_sign = true;
                lx.i += 1;
            } else {
                break;
            }
        }
        let _ = saw_sign;
        // optional number
        let start = lx.i;
        let mut coef = None;
        if let Some(c) = lx.peek() {
            if c.is_ascii_digit() || c == b'.' {
                let st = lx.i;
                while lx.i < lx.s.len() && (lx.s[lx.i].is_ascii_digit() || lx.s[lx.i] == b'.') {
                    lx.i += 1;
                }
                let t = &text[st..lx.i];
                coef = Some(t.parse::<f64>().map_err(|_| format!("bad number '{t}'"))?);
            }
        }
        if coef.is_some() && lx.peek() == Some(b'/') {
            lx.i += 1;
            lx.ws();
            let st = lx.i;
            while lx.i < lx.s.len() && (lx.s[lx.i].is_ascii_digit() || lx.s[lx.i] == b'.') {
                lx.i += 1;
            }
            let d: f64 = text[st..lx.i].parse().map_err(|_| "bad denominator".to_string())?;
            if d == 0.0 {
                return Err("division by zero".into());
            }
            coef = coef.map(|c| c / d);
        }
        if lx.peek() == Some(b'*') && coef.is_some() {
            lx.i += 1;
        }
        let mut var = None;
        if let Some(c) = lx.peek() {
            if is_ident_start(c) {
                let st = lx.i;
                while lx.i < lx.s.len()
                    && (lx.s[lx.i].is_ascii_alphanumeric() || matches!(lx.s[lx.i], b'_' | b'.' | b'[' | b']'))
                {
                    lx.i += 1;
                }
                var = Some(text[st..lx.i].to_string());
            }
        }
        match (coef, var) {
            (None, None) => {
                let _ = start;
                let bad = text[lx.i.min(text.len())..].chars().next().unwrap_or(' ');
                return Err(format!("unexpected '{bad}' in '{}'", text.trim()));
            }
            (c, Some(v)) => e.terms.push((v, sign * c.unwrap_or(1.0))),
            (Some(c), None) => e.constant += sign * c,
        }
        match lx.peek() {
            None => {}
            Some(b'+') | Some(b'-') => {}
            Some(c) => return Err(format!("unexpected '{}' in '{}'", c as char, text.trim())),
        }
    }
    Ok(e)
}

fn find_rel(line: &str) -> Option<(usize, usize, Rel)> {
    let b = line.as_bytes();
    for i in 0..b.len() {
        match b[i] {
            b'<' => return Some((i, if b.get(i + 1) == Some(&b'=') { 2 } else { 1 }, Rel::Le)),
            b'>' => return Some((i, if b.get(i + 1) == Some(&b'=') { 2 } else { 1 }, Rel::Ge)),
            b'=' => {
                let len = if matches!(b.get(i + 1), Some(b'<') | Some(b'>')) { 2 } else { 1 };
                let rel = match b.get(i + 1) {
                    Some(b'<') => Rel::Le,
                    Some(b'>') => Rel::Ge,
                    _ => Rel::Eq,
                };
                return Some((i, len, rel));
            }
            _ => {}
        }
    }
    None
}

fn strip_label(s: &str) -> (Option<&str>, &str) {
    if let Some(i) = s.find(':') {
        let l = s[..i].trim();
        if !l.is_empty() && is_ident_start(l.as_bytes()[0]) && l.bytes().all(|c| c.is_ascii_alphanumeric() || c == b'_') {
            return (Some(l), &s[i + 1..]);
        }
    }
    (None, s)
}

fn index_of(names: &mut Vec<String>, n: &str) -> usize {
    names.iter().position(|x| x == n).unwrap_or_else(|| {
        names.push(n.to_string());
        names.len() - 1
    })
}

pub fn parse(text: &str) -> Result<Model, String> {
    let mut names: Vec<String> = Vec::new();
    let mut maximize: Option<bool> = None;
    let mut obj = Expr::default();
    let mut cons: Vec<(String, Expr, Rel, f64)> = Vec::new(); // name, lhs terms, rel, rhs
    let mut bounds: Vec<(String, Rel, f64)> = Vec::new();
    let mut free: Vec<String> = Vec::new();
    let mut ints: Vec<String> = Vec::new(); // integer variables (includes binaries)
    let mut binary: Vec<String> = Vec::new();
    // Gather statements: each line is one statement.
    for (ln, raw) in text.lines().enumerate() {
        let mut line = raw;
        for pat in ["#", "//"] {
            if let Some(i) = line.find(pat) {
                line = &line[..i];
            }
        }
        let line = line.trim();
        if line.is_empty() {
            continue;
        }
        let err = |m: String| format!("line {}: {m}", ln + 1);
        let lower = line.to_ascii_lowercase();
        let kw = |k: &str| -> Option<usize> {
            lower.strip_prefix(k).and_then(|rest| {
                let c = rest.chars().next();
                if c.is_none_or(|c| c.is_whitespace() || c == ':') { Some(k.len()) } else { None }
            })
        };
        if maximize.is_none() {
            let (mx, n) = if let Some(n) = kw("maximize").or(kw("maximise")).or(kw("max")) {
                (true, n)
            } else if let Some(n) = kw("minimize").or(kw("minimise")).or(kw("min")) {
                (false, n)
            } else {
                return Err(err("model must start with 'maximize:' or 'minimize:'".into()));
            };
            let body = line[n..].trim_start().trim_start_matches(':');
            obj = parse_expr(body).map_err(&err)?;
            maximize = Some(mx);
            continue;
        }
        if ["subject to", "such that", "s.t.", "st", "st:", "subject to:", "s.t"].contains(&lower.as_str()) {
            continue;
        }
        if let Some(n) = kw("free") {
            for v in line[n..].trim_start_matches(':').split(|c: char| c == ',' || c.is_whitespace()) {
                if !v.is_empty() {
                    free.push(v.to_string());
                }
            }
            continue;
        }
        let int_kw = kw("integers").or(kw("integer")).or(kw("general")).or(kw("int"));
        let bin_kw = kw("binaries").or(kw("binary")).or(kw("bin"));
        if let Some((n, is_bin)) = int_kw.map(|n| (n, false)).or(bin_kw.map(|n| (n, true))) {
            for v in line[n..].trim_start().trim_start_matches(':').split(|c: char| c == ',' || c.is_whitespace()) {
                if !v.is_empty() {
                    if is_bin {
                        binary.push(v.to_string());
                    }
                    ints.push(v.to_string());
                }
            }
            continue;
        }
        // Constraint (possibly after a "subject to" prefix on same line)
        let mut body = line;
        for pre in ["subject to", "s.t.", "st"] {
            if lower.starts_with(pre) && !lower[pre.len()..].starts_with(|c: char| c.is_alphanumeric() || c == '_') {
                body = line[pre.len()..].trim_start_matches(':').trim();
                break;
            }
        }
        let (label, body) = strip_label(body);
        let (i, l, rel) = find_rel(body).ok_or_else(|| err("expected <=, >= or =".into()))?;
        let lhs = parse_expr(&body[..i]).map_err(&err)?;
        let rhs = parse_expr(&body[i + l..]).map_err(&err)?;
        // Move everything to the form: sum(terms) rel constant.
        let mut terms = lhs.terms;
        terms.extend(rhs.terms.into_iter().map(|(v, c)| (v, -c)));
        let k = rhs.constant - lhs.constant;
        let mut e = Expr { terms, constant: 0.0 };
        // merge duplicates
        let mut merged: Vec<(String, f64)> = Vec::new();
        for (v, c) in e.terms.drain(..) {
            match merged.iter_mut().find(|(n, _)| *n == v) {
                Some(t) => t.1 += c,
                None => merged.push((v, c)),
            }
        }
        merged.retain(|(_, c)| *c != 0.0 || false);
        for (v, _) in &merged {
            index_of(&mut names, v);
        }
        if merged.is_empty() {
            return Err(err("constraint has no variables".into()));
        }
        if merged.len() == 1 && label.is_none() {
            let (v, c) = merged.pop().unwrap();
            let rel = if c < 0.0 {
                match rel {
                    Rel::Le => Rel::Ge,
                    Rel::Ge => Rel::Le,
                    Rel::Eq => Rel::Eq,
                }
            } else {
                rel
            };
            bounds.push((v, rel, k / c));
        } else {
            let name = label.map(String::from).unwrap_or_else(|| format!("R{}", cons.len() + 1));
            cons.push((name, Expr { terms: merged, constant: 0.0 }, rel, k));
        }
    }
    let maximize = maximize.ok_or("empty model")?;
    // Register variables: objective first so their order is natural.
    let mut ordered: Vec<String> = Vec::new();
    for (v, _) in &obj.terms {
        index_of(&mut ordered, v);
    }
    for v in &names {
        index_of(&mut ordered, v);
    }
    for v in free.iter().chain(&ints) {
        index_of(&mut ordered, v);
    }
    let names = ordered;
    let n = names.len();
    let idx = |v: &str| names.iter().position(|x| x == v).unwrap();
    let mut objective = vec![0.0; n];
    for (v, c) in &obj.terms {
        objective[idx(v)] += c;
    }
    let mut lower = vec![0.0; n];
    let mut upper = vec![f64::INFINITY; n];
    let mut lower_set = vec![false; n];
    for v in &free {
        lower[idx(v)] = f64::NEG_INFINITY;
        lower_set[idx(v)] = true;
    }
    for (v, rel, k) in bounds {
        let j = idx(&v);
        if matches!(rel, Rel::Ge | Rel::Eq) {
            lower[j] = if lower_set[j] && lower[j] > k { lower[j] } else { k };
            lower_set[j] = true;
        }
        if matches!(rel, Rel::Le | Rel::Eq) {
            upper[j] = upper[j].min(k);
        }
    }
    let mut integer = vec![false; n];
    for v in &ints {
        integer[idx(v)] = true;
    }
    for v in &binary {
        let j = idx(v);
        lower[j] = lower[j].max(0.0);
        upper[j] = upper[j].min(1.0);
    }
    let mut rows = Vec::new();
    let mut row_names = Vec::new();
    for (name, e, rel, rhs) in cons {
        let mut coefs = vec![0.0; n];
        for (v, c) in e.terms {
            coefs[idx(&v)] += c;
        }
        rows.push(Row { coefs, rel, rhs });
        row_names.push(name);
    }
    Ok(Model {
        problem: Problem { maximize, objective, rows, lower, upper },
        names,
        integer,
        row_names,
        constant: obj.constant,
    })
}
