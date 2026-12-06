//! The steps of the searches of one variable in `DCubed::dcm2::utility::v1` that need no subclass: the minimum of the
//! parabola of `line_search_minimum` and the bracket of `brent_stepper`. [`Brent`] and [`LineSearchMinimum`] are the
//! two searches for a problem of the DCM, with the virtual functions in a trait.
//!
//! The comparisons follow the jumps of the original: `jb` after `comisd` is true for "less than" and for an unordered
//! pair (a NaN), and `jnb` is true only for an ordered "greater than or equal".

/// `comisd a, b` then `jb`: `a < b`, or a NaN.
fn below(a: f64, b: f64) -> bool {
    !matches!(
        a.partial_cmp(&b),
        Some(core::cmp::Ordering::Greater | core::cmp::Ordering::Equal)
    )
}

/// `line_search_minimum::quadratic_minimum(&x)` (0xb675b0): the abscissa of the minimum of the parabola through the
/// three points `(x[i], f[i])`, or `None` if the denominator is 0. The fields of the object: the points at +32, +40,
/// and +48, and the values at +80, +88, and +96. A NaN denominator gives a result, as `ucomisd` with `jp` does. O(1).
#[must_use]
pub fn quadratic_minimum(x: [f64; 3], f: [f64; 3]) -> Option<f64> {
    let a = x[2] - x[1];
    let b = x[2] - x[0];
    let fa = f[2] - f[0];
    let fb = f[2] - f[1];
    let denominator = a * fa - b * fb;
    if denominator == 0.0 {
        return None;
    }
    Some(x[2] - ((a * a) * fa - (b * b) * fb) * 0.5 / denominator)
}

/// The writes of `brent_stepper::current_bound(&low, &high)` (0xb66a40): the lower and the upper bound of the three
/// abscissas at +104, +112, and +120. A bound that the function does not write is `None`. The port follows the
/// branches of the disassembly, thus a NaN gives the bounds of the original. O(1).
#[must_use]
pub fn current_bound(v: [f64; 3]) -> (Option<f64>, Option<f64>) {
    /// The places of the code, by the address of their first instruction.
    #[derive(Clone, Copy)]
    enum At {
        L69,
        L6f,
        L7b,
        L90,
        La8,
        Lc0,
        Lc6,
        Ld0,
        Lf8,
    }
    let [x0, x1, x2] = v;
    let (mut low, mut high) = (None, None);
    let mut at = if below(x1, x0) || below(x2, x0) {
        At::L90
    } else {
        low = Some(x0);
        At::L69
    };
    loop {
        at = match at {
            At::L69 => {
                if x0 >= x1 {
                    At::Lc0
                } else {
                    At::L6f
                }
            }
            At::L6f => {
                if !below(x1, x0) && x1 >= x2 {
                    high = Some(x1);
                    return (low, high);
                }
                At::L7b
            }
            At::L7b => {
                if !below(x2, x0) && !below(x2, x1) {
                    high = Some(x2);
                }
                return (low, high);
            }
            At::L90 => {
                if below(x0, x1) {
                    At::Ld0
                } else if x2 >= x1 {
                    At::Lf8
                } else if below(x0, x2) {
                    At::L6f
                } else if below(x1, x2) {
                    At::Lc6
                } else {
                    At::La8
                }
            }
            At::La8 => {
                low = Some(x2);
                if below(x0, x1) { At::L6f } else { At::Lc0 }
            }
            At::Lc0 => {
                if below(x0, x2) {
                    At::L6f
                } else {
                    At::Lc6
                }
            }
            At::Lc6 => {
                high = Some(x0);
                return (low, high);
            }
            At::Ld0 => {
                if below(x0, x2) {
                    At::L69
                } else if x1 >= x2 {
                    At::La8
                } else if below(x0, x1) {
                    At::L6f
                } else {
                    At::Lc6
                }
            }
            At::Lf8 => {
                low = Some(x1);
                At::L69
            }
        };
    }
}

/// `0x3cf4000000000000`: four times the machine epsilon, the factor of `tol1` of `brent_stepper::take_step`.
const FOUR_EPSILON: f64 = 4.440_892_098_500_626e-15;

/// `minsd a, b`: `a` if `a < b`, else `b` (also for a NaN).
fn minsd(a: f64, b: f64) -> f64 {
    if a < b { a } else { b }
}

/// The virtual functions of a `brent` of the DCM: the slots of its virtual base `brent_enquiry` and slot 4
/// `initial_bound`. The crate `dcm-cpp` has the same method for an object of the application, in its memory.
pub trait BrentProblem {
    /// Slot 4: `initial_bound(&a, &b, &fa, &fb)`. The result `false` makes `initialise` evaluate a and b.
    fn initial_bound(&mut self, a: &mut f64, b: &mut f64, fa: &mut f64, fb: &mut f64) -> bool;

    /// Slot 0 of the base: `function_value(&x, &f, flag)`. The flag, if given, gets `true` if the function changed
    /// its equation.
    fn function_value(&mut self, x: f64, f: &mut f64, flag: Option<&mut bool>) -> bool;

    /// Slot 2 of the base: `tolerance()`.
    fn tolerance(&mut self) -> f64;

    /// Slot 1 of the base: `brent_enquiry::converged(f, x)` (0xacce40): `tolerance() > |f|`.
    fn converged(&mut self, f: f64, x: f64) -> bool {
        let _ = x;
        self.tolerance() > f.abs()
    }
}

/// The fields of a `brent` (0xA0 bytes): a `brent_stepper` with the names of Numerical Recipes.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct Brent {
    /// +0x08
    pub d: f64,
    /// +0x10
    pub e: f64,
    /// +0x48
    pub tol1: f64,
    /// +0x50
    pub xm: f64,
    /// +0x68
    pub a: f64,
    /// +0x70
    pub b: f64,
    /// +0x78
    pub c: f64,
    /// +0x80
    pub fa: f64,
    /// +0x88
    pub fb: f64,
    /// +0x90
    pub fc: f64,
    /// The maximum number of steps (+0x98)
    pub limit: i32,
}

/// A step of [`Brent::take_step`] that does not end the search.
#[derive(Clone, Copy, PartialEq, Debug)]
enum Step {
    /// 0: converged at (x, f)
    Converged(f64, f64),
    /// 1: the bracket is less than the tolerance, at (x, f)
    Small(f64, f64),
    /// 2: a `function_value` gave false
    Failed,
    /// 3: no bracket
    NoBracket,
    /// 4: a step with no change of the flag
    Same,
    /// 5: a step after a change of the flag
    Changed,
}

impl Brent {
    /// A `brent` with the step limit `limit` and fields of 0.0. O(1).
    #[must_use]
    pub fn new(limit: i32) -> Self {
        Self {
            limit,
            ..Self::default()
        }
    }

    /// `brent::initialise()` (0xb66990): `initial_bound`; if it gives false, `function_value` of a and of b, and the
    /// result `false` if one of them fails. Then c = b and fc = fb. O(1) plus the calls.
    fn initialise(&mut self, p: &mut dyn BrentProblem) -> bool {
        let ok = p.initial_bound(&mut self.a, &mut self.b, &mut self.fa, &mut self.fb);
        if !ok {
            let (mut fa, mut fb) = (self.fa, self.fb);
            if !p.function_value(self.a, &mut fa, None) {
                return false;
            }
            self.fa = fa;
            if !p.function_value(self.b, &mut fb, None) {
                return false;
            }
            self.fb = fb;
        }
        self.c = self.b;
        self.fc = self.fb;
        true
    }

    /// `brent_stepper::take_step(&x, &f)` (0xb66b10): one step of the method of Brent. The comparisons follow the
    /// port of `dcm-cpp` (`brent_take_step`). O(1) plus the calls.
    #[expect(clippy::too_many_lines, reason = "one function of the original, in its sequence")]
    fn take_step(&mut self, p: &mut dyn BrentProblem) -> Step {
        let mut fb = self.fb;
        let mut b = self.b;
        let mut fc = self.fc;
        let mut c;
        if fb * fc > 0.0 {
            c = self.a;
            fc = self.fa;
            self.c = c;
            self.fc = fc;
            self.d = b - c;
            self.e = b - c;
        } else {
            c = self.c;
        }
        if fb.abs() > fc.abs() {
            self.a = b;
            self.b = c;
            self.c = b;
            self.fa = fb;
            self.fb = fc;
            self.fc = fb;
            core::mem::swap(&mut b, &mut c);
        }
        self.tol1 = b.abs() * FOUR_EPSILON;
        self.xm = (c - b) * 0.5;
        let tol = p.tolerance();
        fc = self.fc;
        fb = self.fb;
        let t = fc * fb;
        if t > 0.0 {
            if p.converged(fb, self.b) {
                return Step::Converged(self.b, self.fb);
            }
            if p.converged(self.fc, self.c) {
                return Step::Converged(self.c, self.fc);
            }
            return Step::NoBracket;
        }
        let xm = self.xm;
        let tol1 = self.tol1;
        b = self.b;
        // `comisd tol1, |xm|; jnb`: tol1 >= |xm|, false for a NaN.
        if tol1 >= xm.abs() {
            return Step::Small(b, self.fb);
        }
        let e = self.e;
        let mut interpolate = e.abs() >= tol1;
        let fa = self.fa;
        let mut step = xm;
        if interpolate {
            interpolate = fa.abs() > tol + fb.abs();
        }
        if interpolate {
            let s = fb / fa;
            let a = self.a;
            let xm2 = xm + xm;
            let (mut pv, mut q);
            // `ucomisd`: an ordered equality.
            if a == self.c {
                pv = xm2 * s;
                q = 1.0 - s;
            } else {
                let q0 = fa / fc;
                let r = fb / fc;
                pv = ((xm2 * q0) * (q0 - r) - (b - a) * (r - 1.0)) * s;
                q = ((q0 - 1.0) * (r - 1.0)) * (s - 1.0);
            }
            if pv > 0.0 {
                q = -q;
            }
            pv = pv.abs();
            let min1 = (3.0 * xm) * q - (tol1 * q).abs();
            let min2 = (e * q).abs();
            interpolate = minsd(min1, min2) > pv + pv;
            if interpolate {
                let old = self.d;
                step = pv / q;
                self.d = step;
                self.e = old;
            }
        }
        if !interpolate {
            self.d = xm;
            self.e = xm;
            step = xm;
        }
        self.a = b;
        self.fa = fb;
        // `t < 0` is false only for 0 here: `t > 0` was false. A NaN goes on.
        if !(t < 0.0 || t.is_nan()) {
            if p.converged(fb, b) {
                return Step::Converged(self.a, self.fa);
            }
            if p.converged(self.fc, self.c) {
                return Step::Converged(self.c, self.fc);
            }
            return Step::NoBracket;
        }
        // `cmpnlesd` and `blendvpd`: the sign of the minimum step follows xm, and a NaN gives the negative step.
        let next = if step.abs() > tol1 {
            b + step
        } else if 0.0 <= xm {
            b + tol1.abs()
        } else {
            b + -tol1.abs()
        };
        let mut flag = false;
        self.b = next;
        let mut f = self.fb;
        if !p.function_value(self.b, &mut f, Some(&mut flag)) {
            return Step::Failed;
        }
        self.fb = f;
        if p.converged(self.fb, self.b) {
            return Step::Converged(self.b, self.fb);
        }
        if !flag {
            return Step::Same;
        }
        let fb = self.fb;
        if 0.0 > self.fa * fb {
            let mut fa = self.fa;
            if !p.function_value(self.a, &mut fa, None) {
                return Step::Failed;
            }
            self.fa = fa;
            if p.converged(self.fa, self.a) {
                // The original writes a into the two outputs.
                return Step::Converged(self.a, self.a);
            }
            self.fc = self.fb;
            self.c = self.b;
            return Step::Changed;
        }
        // `comisd` with `ja`: an unordered product does not evaluate c.
        let negative = 0.0 > self.fc * fb;
        if !negative {
            return Step::Changed;
        }
        let mut fc = self.fc;
        if !p.function_value(self.c, &mut fc, None) {
            return Step::Failed;
        }
        self.fc = fc;
        if p.converged(self.fc, self.c) {
            // The original writes c into the two outputs.
            return Step::Converged(self.c, self.c);
        }
        self.fa = self.fc;
        self.a = self.c;
        Step::Changed
    }

    /// `brent::doit(&x, &f, &n)` (0xb67280). The result: 0 converged, 1 the two values have the same sign, 3
    /// `initialise` or a `function_value` gave false, 4 the bracket is less than the tolerance, 5 no convergence in
    /// the steps, and for no bracket 1 plus the result of `initialise` after a step of the result 4 or 5, else 1.
    /// The second value is the abscissa x, if the result writes it. O(limit) plus the calls.
    pub fn doit(&mut self, p: &mut dyn BrentProblem) -> (i32, Option<f64>) {
        if !self.initialise(p) {
            return (3, None);
        }
        if p.converged(self.fa, self.a) {
            return (0, Some(self.a));
        }
        if p.converged(self.fb, self.b) {
            return (0, Some(self.b));
        }
        let fb = self.fb;
        if self.fa * fb > 0.0 {
            return (1, None);
        }
        self.fc = fb;
        let mut stepped = false;
        let mut i = 0;
        while self.limit > i {
            match self.take_step(p) {
                Step::Converged(x, _) => return (0, Some(x)),
                Step::Small(x, _) => return (4, Some(x)),
                Step::Failed => return (3, None),
                Step::NoBracket => return (i32::from(stepped) + 1, None),
                Step::Same | Step::Changed => stepped = true,
            }
            i += 1;
        }
        (5, None)
    }
}

/// `0x3fe3c6ef372fe950`: the golden section step of `line_search_minimum::do_step`.
const GOLDEN: f64 = 0.618_033_988_749_894_9;

/// `maxsd a, b`: `a` if `a > b`, else `b` (also for a NaN).
fn maxsd(a: f64, b: f64) -> f64 {
    if a > b { a } else { b }
}

/// The virtual functions of a `line_search_minimum` of the DCM. The crate `dcm-cpp` has the same search for an object
/// of the application, in its memory (`line_search_doit`).
pub trait LineSearchProblem {
    /// Slot 0: `initial_bound(&x0, &f0, &x1, &f1)`. The result `None` is the result `false`, which ends the search.
    fn initial_bound(&mut self) -> Option<[f64; 4]>;

    /// Slot 1: `tolerance()`.
    fn tolerance(&mut self) -> f64;

    /// Slot 2: `function_value(x)`.
    fn function_value(&mut self, x: f64) -> f64;
}

/// The fields of a `line_search_minimum` (0x70 bytes): the bracket and the three best points of the method of Brent
/// for a minimum, with their values.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub struct LineSearchMinimum {
    /// The low end of the bracket (+0x08)
    pub x0: f64,
    /// The high end of the bracket (+0x10)
    pub x1: f64,
    /// The last new point (+0x18)
    pub u: f64,
    /// The third best point (+0x20)
    pub v: f64,
    /// The second best point (+0x28)
    pub w: f64,
    /// The best point (+0x30)
    pub x: f64,
    /// The value at x0 (+0x38)
    pub f0: f64,
    /// The value at x1 (+0x40)
    pub f1: f64,
    /// The value at u (+0x48)
    pub fu: f64,
    /// The value at v (+0x50)
    pub fv: f64,
    /// The value at w (+0x58)
    pub fw: f64,
    /// The value at x (+0x60)
    pub fx: f64,
    /// The tolerance (+0x68)
    pub tol: f64,
}

impl LineSearchMinimum {
    /// `line_search_minimum::do_step()` (0xb67630): a parabola through x, w, and v ([`quadratic_minimum`]) if the
    /// three points are far enough apart and its minimum is in the bracket, else a golden section step. Then the new
    /// point u, its value, and the update of the bracket and of the three best points. The compares are the compares
    /// of `line_search_do_step` of `dcm-cpp`. O(1) plus one call.
    fn do_step(&mut self, p: &mut dyn LineSearchProblem) {
        let tol = self.tol;
        let parabola =
            if (self.x - self.w).abs() > tol && (self.x - self.v).abs() > tol && (self.w - self.v).abs() > tol {
                quadratic_minimum([self.v, self.w, self.x], [self.fv, self.fw, self.fx])
                    .filter(|&t| t > self.x0 && self.x1 > t)
            } else {
                None
            };
        let u = if let Some(t) = parabola {
            self.u = t;
            if tol > (t - self.x0).abs() {
                self.x0 + tol
            } else if tol > (t - self.x1).abs() {
                self.x1 - tol
            } else if tol > (t - self.x).abs() {
                if (self.x0 - self.x).abs() > (self.x1 - self.x).abs() {
                    self.x - tol
                } else {
                    tol + self.x
                }
            } else {
                t
            }
        } else {
            let a0 = (self.x0 - self.x).abs();
            let a1 = (self.x1 - self.x).abs();
            if a0 > a1 {
                a0 * GOLDEN + self.x0
            } else {
                a1 * GOLDEN + self.x
            }
        };
        self.u = u;
        let fu = p.function_value(u);
        self.fu = fu;
        let fx = self.fx;
        // `comisd fx, fu; jnb`: fx >= fu, false for a NaN.
        if fx >= fu {
            let (v, w, fw) = (self.v, self.w, self.fw);
            if v > self.x0 && u > v {
                self.x0 = v;
                self.f0 = self.fv;
            }
            if w > self.x0 && u > w {
                self.x0 = w;
                self.f0 = fw;
            }
            if self.x1 > v && v > u {
                self.x1 = v;
                self.f1 = self.fv;
            }
            if self.x1 > w && w > u {
                self.x1 = w;
                self.f1 = fw;
            }
            self.fv = fw;
            self.fw = fx;
            self.v = w;
            self.w = self.x;
            self.x = u;
            self.fx = fu;
        } else {
            if self.fw >= fu {
                self.fv = self.fw;
                self.fw = fu;
                self.v = self.w;
                self.w = u;
            }
            if self.x > u {
                self.x0 = u;
                self.f0 = fu;
            } else {
                self.x1 = u;
                self.f1 = fu;
            }
        }
    }

    /// `line_search_minimum::doit(n)` (0xb67970): slot 0 `initial_bound`, the tests of the bracket and of the
    /// tolerance (slot 1), then halving steps of x from x1 until a value is less than f0 (a maximum of `n` steps;
    /// with no such value, the largest point of a tie with f0, if one, gets its value), then a maximum of `n` minus
    /// the halving steps of `do_step` (0xb67630) until the bracket is less than two tolerances, and a last value at x
    /// if x is far from u. The result is the result of `initial_bound`. O(n) calls.
    pub fn doit(&mut self, p: &mut dyn LineSearchProblem, n: i32) -> bool {
        let Some([x0, f0, x1, f1]) = p.initial_bound() else {
            return false;
        };
        (self.x0, self.f0, self.x1, self.f1) = (x0, f0, x1, f1);
        if self.f0 > self.f1 {
            return true;
        }
        self.tol = p.tolerance();
        if self.tol > (self.x1 - self.x0).abs() {
            return true;
        }
        self.x = self.x1;
        let mut f = p.function_value(self.x1);
        self.fx = f;
        let mut i = 0;
        let mut tie = -1.0_f64;
        if n <= 0 {
            // `comisd f, f0; jnb`.
            if f >= self.f0 {
                return true;
            }
        } else {
            while self.f0 <= f || f.is_nan() || self.f0.is_nan() {
                // `ucomisd`: an ordered equality.
                if self.f0 == f {
                    tie = maxsd(self.x, tie);
                }
                self.x *= 0.5;
                i += 1;
                f = p.function_value(self.x);
                self.fx = f;
                if i == n {
                    if f < self.f0 || f.is_nan() {
                        break;
                    }
                    if tie < 0.0 || tie.is_nan() {
                        return true;
                    }
                    self.x = tie;
                    self.fx = p.function_value(tie);
                    return true;
                }
            }
        }
        let mut x = self.x;
        self.fw = f;
        self.fu = f;
        self.fv = f;
        self.w = x;
        self.u = x;
        self.v = x;
        for _ in 0..n.saturating_sub(i).max(0) {
            self.do_step(p);
            x = self.x;
            let reach = maxsd((self.x0 - x).abs(), (self.x1 - x).abs());
            if self.tol + self.tol > reach {
                break;
            }
        }
        if (self.u - x).abs() > self.tol {
            // The original discards the value.
            let _ = p.function_value(x);
        }
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// f(x) = x − 0.3 with the tolerance 1e-12.
    struct Line;

    impl BrentProblem for Line {
        fn initial_bound(&mut self, a: &mut f64, b: &mut f64, fa: &mut f64, fb: &mut f64) -> bool {
            *a = 1.0;
            *b = 0.0;
            *fa = 0.7;
            *fb = -0.3;
            true
        }

        fn function_value(&mut self, x: f64, f: &mut f64, flag: Option<&mut bool>) -> bool {
            *f = x - 0.3;
            if let Some(flag) = flag {
                *flag = false;
            }
            true
        }

        fn tolerance(&mut self) -> f64 {
            1e-12
        }
    }

    /// f(x) = (x − 0.3)² on the bracket [0, 1] with the tolerance 1e-6, and the count of the values.
    struct Parabola(usize);

    impl LineSearchProblem for Parabola {
        fn initial_bound(&mut self) -> Option<[f64; 4]> {
            Some([0.0, 0.09, 1.0, 0.49])
        }

        fn tolerance(&mut self) -> f64 {
            1e-6
        }

        fn function_value(&mut self, x: f64) -> f64 {
            self.0 += 1;
            (x - 0.3) * (x - 0.3)
        }
    }

    #[test]
    fn the_line_search_finds_the_minimum_of_a_parabola() {
        let mut search = LineSearchMinimum::default();
        let mut p = Parabola(0);
        assert!(search.doit(&mut p, 20));
        assert!((search.x - 0.3).abs() < 1e-5);
        assert!(p.0 <= 21);
        // A value at x0 that is more than the value at x1 ends the search with no value.
        let mut search = LineSearchMinimum::default();
        assert!(search.doit(&mut Falling, 20));
    }

    /// A bound with f0 > f1: the search asks no value.
    struct Falling;

    impl LineSearchProblem for Falling {
        fn initial_bound(&mut self) -> Option<[f64; 4]> {
            Some([0.0, 1.0, 1.0, 0.5])
        }

        fn tolerance(&mut self) -> f64 {
            1e-6
        }

        fn function_value(&mut self, _: f64) -> f64 {
            unreachable!("the search asks no value")
        }
    }

    #[test]
    fn the_root_of_a_line_is_found() {
        let (result, x) = Brent::new(20).doit(&mut Line);
        assert_eq!(result, 0);
        assert!((x.expect("a root") - 0.3).abs() < 1e-12);
    }

    #[test]
    fn the_parabola_through_three_points_has_its_minimum() {
        // f(x) = (x - 1)² at 0, 0.5, and 2.
        assert_eq!(quadratic_minimum([0.0, 0.5, 2.0], [1.0, 0.25, 1.0]), Some(1.0));
        assert_eq!(quadratic_minimum([0.0, 1.0, 2.0], [1.0, 1.0, 1.0]), None);
    }

    #[test]
    fn the_bounds_are_the_least_and_the_greatest_abscissa() {
        for values in [
            [0.25, 0.5, 0.75],
            [0.75, 0.5, 0.25],
            [0.5, 0.25, 0.75],
            [0.5, 0.75, 0.25],
        ] {
            assert_eq!(current_bound(values), (Some(0.25), Some(0.75)), "{values:?}");
        }
        assert_eq!(current_bound([1.0, 1.0, 1.0]), (Some(1.0), Some(1.0)));
    }
}
