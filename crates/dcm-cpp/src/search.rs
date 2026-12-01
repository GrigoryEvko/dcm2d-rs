//! The searches of one variable of `DCubed::dcm2::utility::v1` that call virtual functions of a subclass of the
//! application: `brent::initialise` (0xb66990), `brent::doit` (0xb67280), `brent_stepper::take_step` (0xb66b10),
//! `line_search_minimum::doit` (0xb67970), and `line_search_minimum::do_step` (0xb67630) (task C.1fm).
//!
//! The DCM uses them in `DCM2_subdiagram_nr::solve_inequalities_to_boundary` (0xad2ef0) and
//! `DCM2_subdiagram_nr_simplex::take_step_that_improves_solution` (0xad3eb0), which the port does not have. The
//! application gives the object: its memory, its virtual table, and the virtual functions. Thus each function of this
//! module reads and writes the fields in the memory of the caller at the same points as the original, because a
//! virtual function can read and change them.
//!
//! # The objects
//!
//! A `brent` (0xA0 bytes) is a `brent_stepper` with a public virtual base `brent_enquiry`. The fields (the names of
//! Numerical Recipes): +0x08 d, +0x10 e, +0x18 min1, +0x20 min2, +0x28 p, +0x30 q, +0x38 r, +0x40 s, +0x48 tol1, +0x50
//! xm, +0x68 a, +0x70 b, +0x78 c, +0x80 fa, +0x88 fb, +0x90 fc, and the `int` +0x98: the maximum number of steps. The
//! virtual table of the object has slot 3 `initialise` and slot 4 `initial_bound(&a, &b, &fa, &fb)`. The entry −48
//! bytes before the address point of the table is the offset of the virtual base. The table of the base has slot 0
//! `function_value(&x, &f, flag *)`, slot 1 `converged(f, x)`, and slot 2 `tolerance()`.
//!
//! The original calls `converged` in place, as `tolerance() > |f|`, if slot 1 is its own `brent_enquiry::converged`
//! (0xacce40). That inline code makes the same calls and gives the same result. Thus this module always calls slot 1.
//!
//! A `line_search_minimum` (0x70 bytes) has no base. Its fields: +0x08 x0, +0x10 x1 (the bracket), +0x18 u, +0x20 v,
//! +0x28 w, +0x30 x, +0x38 f0, +0x40 f1, +0x48 fu, +0x50 fv, +0x58 fw, +0x60 fx, +0x68 tol. Its virtual table has slot 0
//! `initial_bound(&x0, &f0, &x1, &f1)`, slot 1 `tolerance()`, and slot 2 `function_value(x)`.
//!
//! # The compares
//!
//! `gt(a, b)` is `comisd a, b; ja`: false for a NaN. The other compares give their instructions in a comment. A
//! function of the application that returns a `bool` sets `al`, thus the tests read the low byte of `eax`.

use core::ffi::{c_int, c_void};

/// `0x3cf4000000000000`: four times the machine epsilon, the factor of `tol1`
const FOUR_EPSILON: f64 = 4.440_892_098_500_626e-15;

/// `0x3fe3c6ef372fe950`: the golden section step
const GOLDEN: f64 = 0.618_033_988_749_894_9;

/// `comisd a, b; ja`: `a > b`, false for a NaN.
fn gt(a: f64, b: f64) -> bool {
    a > b
}

/// `minsd a, b`: `a` if `a < b`, else `b` (also for a NaN).
fn minsd(a: f64, b: f64) -> f64 {
    if a < b { a } else { b }
}

/// `maxsd a, b`: `a` if `a > b`, else `b` (also for a NaN).
fn maxsd(a: f64, b: f64) -> f64 {
    if a > b { a } else { b }
}

/// `true` if the low byte of a `bool` result is not 0.
const fn yes(result: u32) -> bool {
    result & 0xff != 0
}

/// The memory of an object of the application.
#[derive(Clone, Copy)]
struct Object(*mut u8);

impl Object {
    /// Return the `double` at `offset`.
    ///
    /// # Safety
    ///
    /// The object must have a readable `double` at `offset`.
    unsafe fn get(self, offset: usize) -> f64 {
        // SAFETY: the caller guarantees the field.
        unsafe { self.0.add(offset).cast::<f64>().read_unaligned() }
    }

    /// Write the `double` at `offset`.
    ///
    /// # Safety
    ///
    /// The object must have a writable `double` at `offset`.
    unsafe fn set(self, offset: usize, value: f64) {
        // SAFETY: the caller guarantees the field.
        unsafe { self.0.add(offset).cast::<f64>().write_unaligned(value) }
    }

    /// Return the address of the field at `offset`.
    fn field(self, offset: usize) -> *mut f64 {
        self.0.wrapping_add(offset).cast()
    }

    /// Return the slot `index` of the virtual table of the object.
    ///
    /// # Safety
    ///
    /// The first word of the object must be the address point of a virtual table with this slot.
    unsafe fn slot(self, index: usize) -> *const c_void {
        // SAFETY: the caller guarantees the table.
        unsafe { self.0.cast::<*const *const c_void>().read().add(index).read() }
    }

    /// The virtual base `brent_enquiry`: the object plus the offset at −48 bytes in the virtual table. The original
    /// reads the table again before each call.
    ///
    /// # Safety
    ///
    /// The object must be a `brent`.
    unsafe fn base(self) -> Self {
        // SAFETY: the caller guarantees the table and its offset entry.
        let offset = unsafe { self.0.cast::<*const u8>().read().sub(48).cast::<isize>().read() };
        Self(self.0.wrapping_offset(offset))
    }
}

/// `brent_enquiry::function_value(&x, &f, flag)` (slot 0 of the base).
type FunctionValue = unsafe extern "C" fn(*mut c_void, *mut f64, *mut f64, *mut u8) -> u32;
/// `brent_enquiry::converged(f, x)` (slot 1 of the base).
type Converged = unsafe extern "C" fn(*mut c_void, f64, f64) -> u32;
/// `brent_enquiry::tolerance()` (slot 2 of the base) and `line_search_minimum::tolerance()` (slot 1).
type Tolerance = unsafe extern "C" fn(*mut c_void) -> f64;
/// `brent::initialise()` (slot 3).
type Initialise = unsafe extern "C" fn(*mut c_void) -> u32;
/// `brent::initial_bound(&a, &b, &fa, &fb)` (slot 4) and `line_search_minimum::initial_bound(&x0, &f0, &x1, &f1)`
/// (slot 0).
type InitialBound = unsafe extern "C" fn(*mut c_void, *mut f64, *mut f64, *mut f64, *mut f64) -> u32;
/// `line_search_minimum::function_value(x)` (slot 2).
type LineFunction = unsafe extern "C" fn(*mut c_void, f64) -> f64;

/// The calls of the virtual functions of a `brent`.
impl Object {
    /// Slot 0 of the base: `function_value(&field, &value, flag)`.
    ///
    /// # Safety
    ///
    /// The object must be a `brent` of the application.
    unsafe fn function_value(self, x: usize, f: usize, flag: *mut u8) -> bool {
        // SAFETY: the caller guarantees the object and its tables.
        unsafe {
            let base = self.base();
            let call = core::mem::transmute::<*const c_void, FunctionValue>(base.slot(0));
            yes(call(base.0.cast(), self.field(x), self.field(f), flag))
        }
    }

    /// Slot 1 of the base: `converged(f, x)`.
    ///
    /// # Safety
    ///
    /// As for [`Self::function_value`].
    unsafe fn converged(self, f: f64, x: f64) -> bool {
        // SAFETY: the caller guarantees the object and its tables.
        unsafe {
            let base = self.base();
            let call = core::mem::transmute::<*const c_void, Converged>(base.slot(1));
            yes(call(base.0.cast(), f, x))
        }
    }

    /// Slot 2 of the base: `tolerance()`.
    ///
    /// # Safety
    ///
    /// As for [`Self::function_value`].
    unsafe fn tolerance(self) -> f64 {
        // SAFETY: the caller guarantees the object and its tables.
        unsafe {
            let base = self.base();
            let call = core::mem::transmute::<*const c_void, Tolerance>(base.slot(2));
            call(base.0.cast())
        }
    }
}

/// Write `x` and `f` into the two outputs of the caller, each one if it is not null.
///
/// # Safety
///
/// Each output must be null or writable.
unsafe fn write_outputs(x_out: *mut f64, f_out: *mut f64, x: f64, f: f64) {
    // SAFETY: the caller guarantees null or writable outputs.
    unsafe {
        if !x_out.is_null() {
            x_out.write(x);
        }
        if !f_out.is_null() {
            f_out.write(f);
        }
    }
}

/// `brent::initialise()` (0xb66990): slot 4 `initial_bound(&a, &b, &fa, &fb)`. If it gives false, `function_value` of
/// a and of b (with no flag), and the result of `initial_bound` if one of them gives false. Then c = b, fc = fb, and the
/// result is 1.
///
/// # Safety
///
/// `this` must be a `brent` of the application (refer to the module documentation).
#[unsafe(export_name = "_ZN6DCubed4dcm27utility2v15brent10initialiseEv")]
pub unsafe extern "C" fn brent_initialise(this: *mut c_void) -> u32 {
    let o = Object(this.cast());
    // SAFETY: the caller guarantees the object, its fields, and its tables.
    unsafe {
        let bound = core::mem::transmute::<*const c_void, InitialBound>(o.slot(4));
        let r = bound(this, o.field(0x68), o.field(0x70), o.field(0x80), o.field(0x88));
        if !yes(r)
            && (!o.function_value(0x68, 0x80, core::ptr::null_mut())
                || !o.function_value(0x70, 0x88, core::ptr::null_mut()))
        {
            return r;
        }
        o.set(0x78, o.get(0x70));
        o.set(0x90, o.get(0x88));
    }
    1
}

/// `brent_stepper::take_step(&x, &f)` (0xb66b10): one step of the method of Brent. The result: 0 converged (with `x`
/// and `f`), 1 the bracket is less than the tolerance (with `x` and `f`), 2 a `function_value` gave false, 3 no bracket,
/// 4 a step with no change of the flag, and 5 a step after a change of the flag. Refer to the module documentation for
/// the fields. O(1) plus the calls.
///
/// # Safety
///
/// `this` must be a `brent` of the application, and `x` and `f` writable.
#[unsafe(export_name = "_ZN6DCubed4dcm27utility2v113brent_stepper9take_stepEPdS4_")]
#[expect(clippy::too_many_lines, reason = "one function of the original, in its sequence")]
pub unsafe extern "C" fn brent_take_step(this: *mut c_void, x: *mut f64, f: *mut f64) -> c_int {
    let o = Object(this.cast());
    // SAFETY: the caller guarantees the object, its fields, its tables, and the two outputs.
    unsafe {
        let out = |xv: f64, fv: f64| {
            x.write(xv);
            f.write(fv);
        };
        let mut fb = o.get(0x88);
        let mut b = o.get(0x70);
        let mut fc = o.get(0x90);
        let mut c;
        if gt(fb * fc, 0.0) {
            c = o.get(0x68);
            fc = o.get(0x80);
            o.set(0x78, c);
            o.set(0x90, fc);
            o.set(0x08, b - c);
            o.set(0x10, b - c);
        } else {
            c = o.get(0x78);
        }
        if gt(fb.abs(), fc.abs()) {
            o.set(0x68, b);
            o.set(0x70, c);
            o.set(0x78, b);
            o.set(0x80, fb);
            o.set(0x88, fc);
            o.set(0x90, fb);
            core::mem::swap(&mut b, &mut c);
        }
        o.set(0x48, b.abs() * FOUR_EPSILON);
        o.set(0x50, (c - b) * 0.5);
        let tol = o.tolerance();
        fc = o.get(0x90);
        fb = o.get(0x88);
        let t = fc * fb;
        if gt(t, 0.0) {
            if o.converged(fb, o.get(0x70)) {
                out(o.get(0x70), o.get(0x88));
                return 0;
            }
            if o.converged(o.get(0x90), o.get(0x78)) {
                out(o.get(0x78), o.get(0x90));
                return 0;
            }
            return 3;
        }
        let xm = o.get(0x50);
        let tol1 = o.get(0x48);
        b = o.get(0x70);
        // `comisd tol1, |xm|; jnb`: tol1 >= |xm|, false for a NaN.
        if tol1 >= xm.abs() {
            out(b, o.get(0x88));
            return 1;
        }
        let e = o.get(0x10);
        let mut interpolate = e.abs() >= tol1;
        let fa = o.get(0x80);
        let mut step = xm;
        if interpolate {
            interpolate = gt(fa.abs(), tol + fb.abs());
        }
        if interpolate {
            let s = fb / fa;
            o.set(0x40, s);
            let a = o.get(0x68);
            let xm2 = xm + xm;
            let (mut p, mut q);
            // `ucomisd`: an ordered equality.
            if a == o.get(0x78) {
                p = xm2 * s;
                q = 1.0 - s;
            } else {
                let q0 = fa / fc;
                let r = fb / fc;
                o.set(0x38, r);
                p = ((xm2 * q0) * (q0 - r) - (b - a) * (r - 1.0)) * s;
                q = ((q0 - 1.0) * (r - 1.0)) * (s - 1.0);
            }
            if gt(p, 0.0) {
                q = -q;
            }
            p = p.abs();
            o.set(0x30, q);
            o.set(0x28, p);
            let min1 = (3.0 * xm) * q - (tol1 * q).abs();
            let min2 = (e * q).abs();
            o.set(0x18, min1);
            o.set(0x20, min2);
            interpolate = gt(minsd(min1, min2), p + p);
            if interpolate {
                let old = o.get(0x08);
                step = p / q;
                o.set(0x08, step);
                o.set(0x10, old);
            }
        }
        if !interpolate {
            o.set(0x08, xm);
            o.set(0x10, xm);
            step = xm;
        }
        o.set(0x68, b);
        o.set(0x80, fb);
        // `t < 0` is false only for 0 here: `gt(t, 0)` was false. A NaN goes on.
        if !(t < 0.0 || t.is_nan()) {
            if o.converged(fb, b) {
                out(o.get(0x68), o.get(0x80));
                return 0;
            }
            if o.converged(o.get(0x90), o.get(0x78)) {
                out(o.get(0x78), o.get(0x90));
                return 0;
            }
            return 3;
        }
        // `cmpnlesd` and `blendvpd`: the sign of the minimum step follows xm, and a NaN gives the negative step.
        let next = if gt(step.abs(), tol1) {
            b + step
        } else if 0.0 <= xm {
            b + tol1.abs()
        } else {
            b + -tol1.abs()
        };
        let mut flag = 0_u8;
        o.set(0x70, next);
        if !o.function_value(0x70, 0x88, &raw mut flag) {
            return 2;
        }
        if o.converged(o.get(0x88), o.get(0x70)) {
            out(o.get(0x70), o.get(0x88));
            return 0;
        }
        if flag == 0 {
            return 4;
        }
        let fb = o.get(0x88);
        if gt(0.0, o.get(0x80) * fb) {
            if !o.function_value(0x68, 0x80, core::ptr::null_mut()) {
                return 2;
            }
            if o.converged(o.get(0x80), o.get(0x68)) {
                // The original writes a into the two outputs.
                out(o.get(0x68), o.get(0x68));
                return 0;
            }
            o.set(0x90, o.get(0x88));
            o.set(0x78, o.get(0x70));
            return 5;
        }
        if !gt(0.0, o.get(0x90) * fb) {
            return 5;
        }
        if !o.function_value(0x78, 0x90, core::ptr::null_mut()) {
            return 2;
        }
        if o.converged(o.get(0x90), o.get(0x78)) {
            // The original writes c into the two outputs.
            out(o.get(0x78), o.get(0x78));
            return 0;
        }
        o.set(0x80, o.get(0x90));
        o.set(0x68, o.get(0x78));
        5
    }
}

/// `brent::doit(&x, &f, &n)` (0xb67280): slot 3 `initialise`, the tests of the two bounds, then a maximum of +0x98
/// steps of [`brent_take_step`]. The result: 0 converged, 1 the two values have the same sign, 3 `initialise` or a
/// `function_value` gave false, 4 the bracket is less than the tolerance, 5 no convergence in the steps, and for no
/// bracket 1 plus the low byte of the result of `initialise` after a step of the result 4 or 5, else 1. `n` gets the
/// number of steps. Each output is written only if it is not null.
///
/// # Safety
///
/// `this` must be a `brent` of the application, and each output null or writable.
#[unsafe(export_name = "_ZN6DCubed4dcm27utility2v15brent4doitEPdS4_Pi")]
pub unsafe extern "C" fn brent_doit(this: *mut c_void, x: *mut f64, f: *mut f64, n: *mut c_int) -> c_int {
    let o = Object(this.cast());
    // SAFETY: the caller guarantees the object, its fields, its tables, and the outputs.
    unsafe {
        let count = |i: c_int| {
            if !n.is_null() {
                n.write(i);
            }
        };
        count(0);
        let initialise = core::mem::transmute::<*const c_void, Initialise>(o.slot(3));
        let started = initialise(this);
        if !yes(started) {
            return 3;
        }
        if o.converged(o.get(0x80), o.get(0x68)) {
            write_outputs(x, f, o.get(0x68), o.get(0x80));
            return 0;
        }
        if o.converged(o.get(0x88), o.get(0x70)) {
            write_outputs(x, f, o.get(0x70), o.get(0x88));
            return 0;
        }
        let fb = o.get(0x88);
        if gt(o.get(0x80) * fb, 0.0) {
            return 1;
        }
        o.set(0x90, fb);
        let mut stepped = 0_u8;
        let mut i: c_int = 0;
        while o.0.add(0x98).cast::<c_int>().read_unaligned() > i {
            let (mut xv, mut fv) = (0.0, 0.0);
            match brent_take_step(this, &raw mut xv, &raw mut fv) {
                0 => {
                    write_outputs(x, f, xv, fv);
                    count(i);
                    return 0;
                }
                1 => {
                    write_outputs(x, f, xv, fv);
                    count(i);
                    return 4;
                }
                2 => {
                    count(i);
                    return 3;
                }
                3 => {
                    count(i);
                    return c_int::from(stepped) + 1;
                }
                _ => stepped = started.to_le_bytes()[0],
            }
            i += 1;
        }
        count(i);
        5
    }
}

/// The calls of the virtual functions of a `line_search_minimum`.
impl Object {
    /// Slot 2: `function_value(x)`.
    ///
    /// # Safety
    ///
    /// The object must be a `line_search_minimum` of the application.
    unsafe fn line_value(self, x: f64) -> f64 {
        // SAFETY: the caller guarantees the object and its table.
        unsafe {
            let call = core::mem::transmute::<*const c_void, LineFunction>(self.slot(2));
            call(self.0.cast(), x)
        }
    }
}

/// `line_search_minimum::do_step()` (0xb67630): one step of the method of Brent for a minimum: a parabola through x, w,
/// and v (`quadratic_minimum`, 0xb675b0) if the three points are far enough apart and its minimum is in the bracket,
/// else a golden section step. Then the new point u, its value, and the update of the bracket and of the three best
/// points. O(1) plus the calls.
///
/// # Safety
///
/// `this` must be a `line_search_minimum` of the application.
#[unsafe(export_name = "_ZN6DCubed4dcm27utility2v119line_search_minimum7do_stepEv")]
pub unsafe extern "C" fn line_search_do_step(this: *mut c_void) {
    let o = Object(this.cast());
    // SAFETY: the caller guarantees the object, its fields, and its table.
    unsafe {
        let x = o.get(0x30);
        let tol = o.get(0x68);
        let mut t = f64::NAN;
        let parabola = gt((x - o.get(0x28)).abs(), tol)
            && gt((x - o.get(0x20)).abs(), tol)
            && gt((o.get(0x28) - o.get(0x20)).abs(), tol)
            && crate::classes::line_search_quadratic_minimum(this, &raw mut t) != 0
            && gt(t, o.get(0x08))
            && gt(o.get(0x10), t);
        let u = if parabola {
            o.set(0x18, t);
            let tol = o.get(0x68);
            if gt(tol, (t - o.get(0x08)).abs()) {
                o.get(0x08) + tol
            } else if gt(tol, (t - o.get(0x10)).abs()) {
                o.get(0x10) - tol
            } else if gt(tol, (t - o.get(0x30)).abs()) {
                let x = o.get(0x30);
                if gt((o.get(0x08) - x).abs(), (o.get(0x10) - x).abs()) {
                    x - tol
                } else {
                    tol + x
                }
            } else {
                t
            }
        } else {
            let x = o.get(0x30);
            let a0 = (o.get(0x08) - x).abs();
            let a1 = (o.get(0x10) - x).abs();
            if gt(a0, a1) {
                a0 * GOLDEN + o.get(0x08)
            } else {
                a1 * GOLDEN + x
            }
        };
        o.set(0x18, u);
        let fu = o.line_value(u);
        o.set(0x48, fu);
        let fx = o.get(0x60);
        // `comisd fx, fu; jnb`: fx >= fu, false for a NaN.
        if fx >= fu {
            let v = o.get(0x20);
            let u = o.get(0x18);
            if gt(v, o.get(0x08)) && gt(u, v) {
                o.set(0x08, v);
                o.set(0x38, o.get(0x50));
            }
            let w = o.get(0x28);
            let fw = o.get(0x58);
            if gt(w, o.get(0x08)) && gt(u, w) {
                o.set(0x08, w);
                o.set(0x38, fw);
            }
            if gt(o.get(0x10), v) && gt(v, u) {
                o.set(0x10, v);
                o.set(0x40, o.get(0x50));
            }
            if gt(o.get(0x10), w) && gt(w, u) {
                o.set(0x10, w);
                o.set(0x40, fw);
            }
            o.set(0x50, fw);
            o.set(0x58, fx);
            o.set(0x20, w);
            o.set(0x28, o.get(0x30));
            o.set(0x30, u);
            o.set(0x60, fu);
        } else {
            let fw = o.get(0x58);
            let u = o.get(0x18);
            let x = o.get(0x30);
            if fw >= fu {
                o.set(0x50, fw);
                o.set(0x58, fu);
                o.set(0x20, o.get(0x28));
                o.set(0x28, u);
            }
            if gt(x, u) {
                o.set(0x08, u);
                o.set(0x38, fu);
            } else {
                o.set(0x10, u);
                o.set(0x40, fu);
            }
        }
    }
}

/// `line_search_minimum::doit(n)` (0xb67970): slot 0 `initial_bound(&x0, &f0, &x1, &f1)`, the tests of the bracket and
/// of the tolerance (slot 1), then halving steps of x from x1 until a value is less than f0 (a maximum of `n` steps;
/// with no such value, the largest point of a tie with f0, if one, gets its value), then a maximum of `n` minus the
/// halving steps of [`line_search_do_step`] until the bracket is less than two tolerances, and a last value at x if
/// x is far from u. The result is the result of `initial_bound`. O(n) calls.
///
/// # Safety
///
/// `this` must be a `line_search_minimum` of the application.
#[unsafe(export_name = "_ZN6DCubed4dcm27utility2v119line_search_minimum4doitEi")]
pub unsafe extern "C" fn line_search_doit(this: *mut c_void, n: c_int) -> u32 {
    let o = Object(this.cast());
    // SAFETY: the caller guarantees the object, its fields, and its table.
    unsafe {
        let bound = core::mem::transmute::<*const c_void, InitialBound>(o.slot(0));
        let ok = bound(this, o.field(0x08), o.field(0x38), o.field(0x10), o.field(0x40));
        if !yes(ok) || gt(o.get(0x38), o.get(0x40)) {
            return ok;
        }
        let tolerance = core::mem::transmute::<*const c_void, Tolerance>(o.slot(1));
        let tol = tolerance(this);
        o.set(0x68, tol);
        if gt(tol, (o.get(0x10) - o.get(0x08)).abs()) {
            return ok;
        }
        o.set(0x30, o.get(0x10));
        let mut f = o.line_value(o.get(0x10));
        o.set(0x60, f);
        let mut i: c_int = 0;
        let mut tie = -1.0_f64;
        if n <= 0 {
            // `comisd f, f0; jnb`.
            if f >= o.get(0x38) {
                return ok;
            }
        } else {
            while !gt(o.get(0x38), f) {
                let mut x = o.get(0x30);
                // `ucomisd`: an ordered equality.
                if o.get(0x38) == f {
                    tie = maxsd(x, tie);
                }
                x *= 0.5;
                i += 1;
                o.set(0x30, x);
                f = o.line_value(x);
                o.set(0x60, f);
                if i == n {
                    if f < o.get(0x38) || f.is_nan() {
                        break;
                    }
                    if tie < 0.0 || tie.is_nan() {
                        return ok;
                    }
                    o.set(0x30, tie);
                    o.set(0x60, o.line_value(tie));
                    return ok;
                }
            }
        }
        let mut x = o.get(0x30);
        o.set(0x58, f);
        o.set(0x48, f);
        o.set(0x50, f);
        o.set(0x28, x);
        o.set(0x18, x);
        o.set(0x20, x);
        for _ in 0..n.saturating_sub(i).max(0) {
            line_search_do_step(this);
            x = o.get(0x30);
            let reach = maxsd((o.get(0x08) - x).abs(), (o.get(0x10) - x).abs());
            if gt(o.get(0x68) + o.get(0x68), reach) {
                break;
            }
        }
        if gt((o.get(0x18) - x).abs(), o.get(0x68)) {
            // The original discards the value.
            let _ = o.line_value(x);
        }
        ok
    }
}
