//! Compare the matrix solvers of `dcm-matrix` with `DCubed::dcm2::matrix::v1` of the original, bit for bit.
//!
//! The smoke tests give one fixed input to each wrapper, on the two sides of each size limit. Each property test
//! runs 10,000 cases with a constant seed. Each property has a second test that also gives NaN and infinite
//! values. All NaN values are equal, unless `DCM_ORACLE_STRICT_NAN` is set.
//!
//! The tests do not give the original an input that makes it read or write outside an array:
//!
//! - A square solve or `plu_factorise` with no unknowns reads the value before the row scales.
//! - `form_nr_svd` with `anorm = 0` reads `w[-1]`, and then writes `rv1[-1]` (refer to [`anorm_is_positive`]).
//!   [`svd_is_safe`] selects the inputs that are safe.
//! - The degenerate solve with a truncation index after the last singular value reads after its array.
//!
//! Such an input goes only to the port, and the property counts it. Each property also counts the cases of each
//! branch, and panics if a branch has too few cases. Run a property with `--nocapture` to see the counts.

use std::collections::BTreeMap;
use std::ffi::{c_char, c_int, c_void};
use std::sync::Mutex;
use std::sync::atomic::{AtomicUsize, Ordering};

use dcm_matrix::sparse::solve_sparse_linear_system_using_cholesky;
use dcm_matrix::svd::{sort_descending, truncation_index};
use dcm_matrix::{
    Lapack, LuSolver, Matrix, SparseCol, TINY, ZERO_TOLERANCE, calculate_aat, calculate_aat_non_sparse,
    calculate_aat_sparse, form_nr_svd, plu_factorise, solve_1x1, solve_2x2, solve_degenerate_linear,
    solve_general_linear, solve_general_linear_from_nr_svd, solve_nxn, solve_sparse_linear_system,
};
use dcm_oracle::matrix::{Dense, Matrices, OriginalMatrix};
use dcm_oracle::model::app_pointer;
use dcm_oracle::{Oracle, acquire};
use dcm_types::ffi;
use proptest::prelude::*;
use proptest::sample::Index;
use proptest::test_runner::{Config, RngAlgorithm, TestRng, TestRunner};

/// The number of cases of each property test.
const CASES: u32 = 10_000;

/// The stack size of the thread of a property. The shrink of a large input can use more than 2 MiB.
const STACK: usize = 64 << 20;

/// The environment variable that makes the comparisons also compare the sign and the payload of a NaN.
const STRICT_NAN_VARIABLE: &str = "DCM_ORACLE_STRICT_NAN";

/// Open the original and find the matrix functions, or `None` if the original is not available.
fn matrices() -> Option<(Oracle, Matrices)> {
    let oracle = acquire().expect("open the original library")?;
    let matrices = Matrices::load(&oracle).expect("find the matrix functions of the original");
    Some((oracle, matrices))
}

/// Return the bits of the values. A NaN gives one pattern unless [`STRICT_NAN_VARIABLE`] is set.
fn bits(values: &[f64]) -> Vec<u64> {
    let strict = std::env::var_os(STRICT_NAN_VARIABLE).is_some();
    values
        .iter()
        .map(|value| {
            if value.is_nan() && !strict {
                f64::NAN.to_bits()
            } else {
                value.to_bits()
            }
        })
        .collect()
}

/// Make the matrix of the original with the values of a matrix of the port.
fn original(matrices: &Matrices, a: &Matrix) -> OriginalMatrix {
    // SAFETY: `Matrices::load` validated the addresses.
    unsafe { matrices.matrix(a.rows(), a.cols(), a.as_column_major()) }
}

/// Return the pivots of the port as the C `int` values of the original.
fn pivots(values: &[usize]) -> Vec<i32> {
    values
        .iter()
        .map(|&value| i32::try_from(value).expect("a pivot fits in an i32"))
        .collect()
}

/// A system of the original, which the drop deletes.
struct System<'a> {
    /// The oracle
    oracle: &'a Oracle,
    /// The system
    ds: *mut ffi::dimension_system,
}

impl<'a> System<'a> {
    /// Make a system with the default resolutions and no callbacks.
    fn new(oracle: &'a Oracle) -> Self {
        // SAFETY: the function gets an opaque application pointer.
        let ds = unsafe { (oracle.api().dimension_system1)(app_pointer(0)) };
        assert!(!ds.is_null(), "the original gave no dimension system");
        Self { oracle, ds }
    }
}

impl Drop for System<'_> {
    fn drop(&mut self) {
        // SAFETY: the system is active, and no value uses it after the drop.
        unsafe { (self.oracle.api().delete_dimension_system)(self.ds) };
    }
}

/// The results of the port for one square solve.
fn port_square(n: usize, a: &[f64], b: &[f64], x: &[f64]) -> (bool, Vec<f64>) {
    let mut x = x.to_vec();
    let solved = match n {
        1 => solve_1x1(a, b, &mut x),
        2 => solve_2x2(a, b, &mut x),
        _ => solve_nxn(n, a, b, &mut x),
    };
    (solved, x)
}

/// Compare one square solve, and return a text with the input and the two results if they are different.
fn compare_square(matrices: &Matrices, n: usize, a: &[f64], b: &[f64], x: &[f64]) -> Option<String> {
    // SAFETY: the sizes agree, and `n` is not 0.
    let theirs = unsafe { matrices.solve_square(n, a, b, x) };
    let ours = port_square(n, a, b, x);
    (theirs.0 != ours.0 || bits(&theirs.1) != bits(&ours.1))
        .then(|| format!("solve n = {n}, a = {a:?}, b = {b:?}, x = {x:?}: original {theirs:?}, port {ours:?}"))
}

/// Compare `plu_factorise`, and return a text if the results are different.
fn compare_plu(matrices: &Matrices, n: usize, a: &[f64]) -> Option<String> {
    // SAFETY: `a` has n·n values, and `n` is 3 or more.
    let theirs = unsafe { matrices.plu_factorise(n, a) };
    let ours = plu_factorise(n, a);
    let same = match (&theirs.factors, &ours) {
        (None, None) => theirs.singular,
        (Some((lu, p)), Some(factors)) => {
            !theirs.singular && bits(lu) == bits(factors.lu()) && *p == pivots(factors.pivots())
        }
        _ => false,
    };
    (!same).then(|| format!("plu_factorise n = {n}, a = {a:?}: original {theirs:?}, port {ours:?}"))
}

/// Compare a `lu_solver`, and return a text if the results are different.
fn compare_lu(matrices: &Matrices, a: &Matrix, b: &[f64]) -> Option<String> {
    let matrix = original(matrices, a);
    // SAFETY: the matrix is square, and `b` has n values.
    let theirs = unsafe { matrices.lu_solver(&matrix, b) };
    let mut solver = LuSolver::new(a);
    let initialised = solver.initialise();
    let mut solution = b.to_vec();
    solver.solve(&mut solution);
    let factors_agree = match &theirs.factors {
        Some((lu, index)) => bits(lu) == bits(solver.lu().as_column_major()) && *index == pivots(solver.index()),
        None => true,
    };
    let same = theirs.initialised == initialised && factors_agree && bits(&theirs.solution) == bits(&solution);
    (!same).then(|| {
        format!(
            "lu_solver a = {a:?}, b = {b:?}: original {theirs:?}, port initialised {initialised}, lu {:?}, index {:?}, solution {solution:?}",
            solver.lu().as_column_major(),
            solver.index()
        )
    })
}

/// The signature of the `calculate_AAt` functions of the port.
type PortAat = fn(&[f64], usize, usize, &mut [f64]);

/// Compare the three `calculate_AAt` functions, and return a text if the results are different.
fn compare_aat(matrices: &Matrices, a: &[f64], rows: usize, cols: usize) -> Option<String> {
    let port: [PortAat; 3] = [calculate_aat, calculate_aat_sparse, calculate_aat_non_sparse];
    for (which, function) in (0_u8..).zip(port) {
        // SAFETY: `a` has rows·cols values.
        let theirs = unsafe { matrices.calculate_aat(which, a, rows, cols) };
        let mut ours = vec![f64::NAN; rows * rows];
        function(a, rows, cols, &mut ours);
        if bits(&theirs) != bits(&ours) {
            return Some(format!(
                "calculate_AAt kind {which}, {rows} x {cols}, a = {a:?}: original {theirs:?}, port {ours:?}"
            ));
        }
    }
    None
}

/// Compare `solve_general_linear` without LAPACK, and return a text if the results are different.
fn compare_general(matrices: &Matrices, a: &Matrix, b: &[f64], x: &[f64], cutoff: i32) -> Option<String> {
    let matrix = original(matrices, a);
    // SAFETY: `b` has the rows and `x` the columns of `a`, and the rows are not 0.
    let theirs = unsafe { matrices.solve_general_linear(&matrix, b, x, std::ptr::null(), cutoff) };
    let mut ours = x.to_vec();
    let outcome = solve_general_linear(a, b, &mut ours, None, usize::try_from(cutoff).ok());
    let same =
        theirs.solved == outcome.solved && theirs.used_lapack == outcome.used_lapack && bits(&theirs.x) == bits(&ours);
    (!same).then(|| {
        format!("solve_general_linear a = {a:?}, b = {b:?}, x = {x:?}: original {theirs:?}, port {outcome:?} {ours:?}")
    })
}

/// Compare `solve_sparse_linear_system` without LAPACK, and return a text if the results are different.
fn compare_sparse(matrices: &Matrices, a: &Matrix, b: &[f64], x: &[f64]) -> Option<String> {
    let matrix = original(matrices, a);
    // SAFETY: `b` has the rows and `x` the columns of `a`, and a square matrix is not 0 x 0.
    let theirs = unsafe { matrices.solve_sparse(&matrix, b, x, std::ptr::null(), -1) };
    let mut ours = x.to_vec();
    let outcome = solve_sparse_linear_system(a, b, &mut ours, None, None);
    let same = theirs.solved == outcome.solved
        && theirs.used_lapack == outcome.used_lapack
        && theirs.cholesky_failed == outcome.cholesky_failed
        && bits(&theirs.x) == bits(&ours);
    (!same).then(|| {
        format!(
            "solve_sparse_linear_system a = {a:?}, b = {b:?}, x = {x:?}: original {theirs:?}, port {outcome:?} {ours:?}"
        )
    })
}

/// Compare `form_nr_svd` without LAPACK, and return a text if the results are different.
fn compare_svd(matrices: &Matrices, a: &Matrix, want_u: bool, want_v: bool) -> Option<String> {
    let matrix = original(matrices, a);
    // SAFETY: `w` has the columns of `a`, and the caller selected an input with `anorm` more than 0.
    let theirs = unsafe { matrices.form_nr_svd(&matrix, a.cols(), want_u, want_v, std::ptr::null(), -1) };
    let mut w = vec![f64::NAN; a.cols()];
    let (mut u, mut v) = (Matrix::default(), Matrix::default());
    let outcome = form_nr_svd(
        a,
        &mut w,
        want_u.then_some(&mut u),
        want_v.then_some(&mut v),
        None,
        None,
    );
    let dense_agrees = |theirs: &Option<Dense>, ours: &Matrix| match theirs {
        Some(dense) => {
            dense.rows == ours.rows()
                && dense.cols == ours.cols()
                && bits(&dense.values) == bits(ours.as_column_major())
        }
        None => true,
    };
    // If the decomposition does not succeed, it does not write `U` and `V`. Then the two sides keep 0 x 0 matrices.
    let same = theirs.solved == outcome.solved
        && theirs.used_lapack == outcome.used_lapack
        && bits(&theirs.w) == bits(&w)
        && dense_agrees(&theirs.u, &u)
        && dense_agrees(&theirs.v, &v);
    (!same).then(|| format!("form_nr_svd a = {a:?}: original {theirs:?}, port {outcome:?} w {w:?} u {u:?} v {v:?}"))
}

/// Compare `solve_general_linear_from_nr_svd`, and return a text if the results are different.
fn compare_from_svd(matrices: &Matrices, u: &Matrix, w: &[f64], v: &Matrix, b: &[f64], x: &[f64]) -> Option<String> {
    let (theirs_u, theirs_v) = (original(matrices, u), original(matrices, v));
    // SAFETY: `w` and `x` have the columns of `V`, and `b` has the rows of `U`.
    let theirs = unsafe { matrices.solve_from_svd(&theirs_u, w, &theirs_v, b, x) };
    let mut ours = x.to_vec();
    solve_general_linear_from_nr_svd(u, w, v, b, &mut ours);
    (bits(&theirs) != bits(&ours)).then(|| {
        format!("solve_general_linear_from_nr_svd u = {u:?}, w = {w:?}, v = {v:?}, b = {b:?}, x = {x:?}: original {theirs:?}, port {ours:?}")
    })
}

/// The input of one degenerate solve.
#[derive(Clone, Debug)]
struct Degenerate {
    /// The matrix `J`
    j: Matrix,
    /// The right-hand side, with the rows of `J`
    b: Vec<f64>,
    /// The initial solution, with the columns of `J`
    x: Vec<f64>,
    /// The angular resolution
    angular_resolution: f64,
    /// The zero tolerance
    zero_tolerance: f64,
}

/// Compare `DCM2_solve_degenerate_linear` with the globals of the system at the address `ds`, and return a text if
/// the results are different. The address goes across the thread of a property, thus it is an integer.
fn compare_degenerate(matrices: &Matrices, ds: usize, input: &Degenerate) -> Option<String> {
    let matrix = original(matrices, &input.j);
    let room = input.j.rows().max(input.j.cols());
    // SAFETY: the system at `ds` is active, `b` has room for the rows of the padded matrix, and the caller selected
    // an input with `anorm` more than 0 and a truncation index in the singular values.
    let theirs = unsafe {
        matrices.solve_degenerate(
            std::ptr::with_exposed_provenance_mut(ds),
            &matrix,
            &input.b,
            room,
            &input.x,
            input.angular_resolution,
            input.zero_tolerance,
        )
    };
    let mut ours = input.x.clone();
    let outcome = solve_degenerate_linear(
        &input.j,
        &input.b,
        &mut ours,
        input.angular_resolution,
        input.zero_tolerance,
        None,
        None,
    );
    let same = theirs.solved == outcome.solved && bits(&theirs.x) == bits(&ours);
    (!same).then(|| format!("DCM2_solve_degenerate_linear {input:?}: original {theirs:?}, port {outcome:?} {ours:?}"))
}

/// Panic with the first differences, if there are differences.
fn assert_none(what: &str, differences: &[String]) {
    assert!(
        differences.is_empty(),
        "{} differences in {what}. The first ones:\n{}",
        differences.len(),
        differences.iter().take(5).cloned().collect::<Vec<_>>().join("\n")
    );
}

/// Return a small index as a `f64`.
fn real(index: usize) -> f64 {
    f64::from(u32::try_from(index).expect("a small index"))
}

/// Return `count` values from 0 to 1 that do not repeat, minus `offset`.
fn values(count: usize, step: f64, offset: f64) -> Vec<f64> {
    (0..count).map(|k| (real(k) * step).fract() - offset).collect()
}

/// A matrix in row order with `n` rows and `n` columns, with 4.0 added to the diagonal.
fn square(n: usize, seed: f64) -> Vec<f64> {
    (0..n * n)
        .map(|k| {
            let diagonal = if k % (n + 1) == 0 { 4.0 } else { 0.0 };
            diagonal + ((real(k) + seed) * 0.37).fract() - 0.5
        })
        .collect()
}

/// One input on each side of the size limits of each wrapper gives the same result on the two sides.
#[test]
fn the_wrappers_agree_on_fixed_inputs() {
    let Some((oracle, matrices)) = matrices() else {
        return;
    };
    let mut differences = Vec::new();
    for n in [1, 2, 3, 10, 11] {
        let a = square(n, 1.0);
        let b: Vec<f64> = (0..n).map(|i| real(i) - 1.5).collect();
        differences.extend(compare_square(&matrices, n, &a, &b, &vec![9.0; n]));
        if n >= 3 {
            differences.extend(compare_plu(&matrices, n, &a));
            differences.extend(compare_plu(&matrices, n, &vec![0.0; n * n]));
        }
    }
    for n in [0, 1, 3, 5, 6] {
        let a = Matrix::from_row_major(n, n, &square(n, 2.0));
        differences.extend(compare_lu(&matrices, &a, &vec![1.0; n]));
        differences.extend(compare_lu(&matrices, &Matrix::zeros(n, n), &vec![1.0; n]));
    }
    let wide: Vec<f64> = (0..30)
        .map(|k| if k % 4 == 0 { real(k) * 0.25 - 2.0 } else { 0.0 })
        .collect();
    differences.extend(compare_aat(&matrices, &wide, 6, 5));
    differences.extend(compare_aat(&matrices, &wide, 5, 6));
    differences.extend(compare_aat(&matrices, &[], 0, 3));
    differences.extend(compare_aat(&matrices, &[], 3, 0));
    for (rows, cols) in [(3, 3), (6, 5), (5, 6), (17, 20), (20, 17), (11, 11), (3, 0)] {
        let a = Matrix::from_row_major(rows, cols, &values(rows * cols, 0.61, 0.4));
        let b: Vec<f64> = (0..rows).map(|i| real(i) * 0.5 - 1.0).collect();
        differences.extend(compare_general(&matrices, &a, &b, &vec![7.0; cols], -1));
        if rows > 0 && cols > 0 {
            differences.extend(compare_sparse(&matrices, &a, &b, &vec![7.0; cols]));
            for (want_u, want_v) in [(true, true), (false, false), (true, false)] {
                differences.extend(compare_svd(&matrices, &a, want_u, want_v));
            }
        }
    }
    let diagonal = Matrix::from_row_major(3, 3, &[2.0, 0.0, 0.0, 0.0, -3.0, 0.0, 0.0, 0.0, 0.5]);
    differences.extend(compare_svd(&matrices, &diagonal, true, true));
    let u = Matrix::from_row_major(3, 2, &[1.0, 0.5, -0.25, 2.0, 0.0, 1.0]);
    let v = Matrix::from_row_major(2, 2, &[0.0, 1.0, 1.0, 0.0]);
    differences.extend(compare_from_svd(
        &matrices,
        &u,
        &[2.0, 0.0],
        &v,
        &[1.0, -1.0, 3.0],
        &[5.0, 5.0],
    ));
    let system = System::new(&oracle);
    for (rows, cols) in [(3, 3), (2, 4), (4, 2)] {
        let input = Degenerate {
            j: Matrix::from_row_major(rows, cols, &values(rows * cols, 0.43, 0.3)),
            b: vec![0.5; rows],
            x: vec![9.0; cols],
            angular_resolution: 1e-8,
            zero_tolerance: ZERO_TOLERANCE,
        };
        differences.extend(compare_degenerate(&matrices, system.ds.expose_provenance(), &input));
    }
    assert_none("the fixed inputs", &differences);
}

// The predicates of the inputs that are safe for the original.

/// Return the sum `|a_0| + |a_1| + ...` in the sequence of the values, as the Householder steps calculate a scale.
fn scale_of(segment: impl Iterator<Item = f64>) -> f64 {
    segment.fold(0.0, |sum, value| sum + value.abs())
}

/// Return `true` if `form_nr_svd` of the finite matrix `a` gets `anorm > 0`.
///
/// Until the first Householder step with a scale more than [`TINY`], the reduction does not change the matrix,
/// and `w` and `rv1` stay 0. That first step writes a value that is not zero to `w` or to `rv1`, and thus to
/// `anorm`. A matrix with no columns has no QR phase, thus it is also safe. O(rows · cols).
///
/// The function is not correct for a NaN: a step that does not occur because its scale is NaN writes
/// `w_i = NaN · 0`. Then `maxsd` ignores the sum `|rv1_i| + |w_i|`, and `anorm` can stay 0 after a step that
/// occurs. With `anorm = 0`, the convergence test of the original (decompiled 0x6b6990) reads `w[-1]` at `l = 0`. Then
/// the cancellation loop starts at `l = -1` and writes `rv1[-1]`, before its heap array.
fn anorm_is_positive(a: &Matrix) -> bool {
    let (m, n) = (a.rows(), a.cols());
    if n == 0 {
        return true;
    }
    if !a.as_column_major().iter().all(|value| value.is_finite()) {
        return false;
    }
    let at = |row: usize, col: usize| a.as_column_major()[row + col * m];
    (0..n.min(m)).any(|i| scale_of((i..m).map(|k| at(k, i))) > TINY || scale_of((i + 1..n).map(|k| at(i, k))) > TINY)
}

/// Return `true` if the original can decompose `a` without a write outside its arrays.
///
/// If the decomposition of the port succeeds with a singular value that is not 0, it had `anorm > 0`. A success with
/// only zero singular values is the zero decomposition of `anorm` 0, which the original does not reach. If it does
/// not succeed with finite values, and [`anorm_is_positive`] is true, the QR phase stopped after 30 sweeps, and the
/// input is safe.
fn svd_is_safe(a: &Matrix) -> bool {
    let mut w = vec![0.0; a.cols()];
    if form_nr_svd(a, &mut w, None, None, None, None).solved {
        return !zero_decomposition(&w);
    }
    anorm_is_positive(a)
}

/// Return `true` for the singular values of the zero decomposition (`anorm` 0) of the port: one or more values,
/// each 0.
fn zero_decomposition(w: &[f64]) -> bool {
    !w.is_empty() && w.iter().all(|&value| value == 0.0)
}

/// Return the matrix `J` with zero rows to `max(rows, cols)` rows, as the degenerate solve makes it.
fn padded(j: &Matrix) -> Matrix {
    let (m, n) = (j.rows(), j.cols());
    let rows = m.max(n);
    let mut data = vec![0.0; rows * n];
    for col in 0..n {
        data[col * rows..col * rows + m].copy_from_slice(&j.as_column_major()[col * m..(col + 1) * m]);
    }
    Matrix::from_column_major(rows, n, data)
}

/// The reason that a degenerate solve does not go to the original.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Unsafe {
    /// `anorm` of the decomposition is possibly 0
    Anorm,
    /// The truncation index is after the last singular value
    Index,
}

/// Return `true` if the decomposition of the port gives a NaN singular value for this degenerate solve. Then the
/// order of the sort (0x6809d0) gives the truncation index.
fn nan_singular_value(input: &Degenerate) -> bool {
    let mut w = vec![0.0; input.j.cols()];
    form_nr_svd(&padded(&input.j), &mut w, None, None, None, None).solved && w.iter().any(|value| value.is_nan())
}

/// Return the reason that the original reads outside an array for this degenerate solve, or `None`.
fn degenerate_hazard(input: &Degenerate) -> Option<Unsafe> {
    let (m, n) = (input.j.rows(), input.j.cols());
    let largest = input.j.max_absolute_value();
    // With a NaN or an infinite value, the test does not use the early return of the port. If the original does
    // not return early, it decomposes a matrix with `anorm` possibly 0.
    let finite = input.j.as_column_major().iter().all(|value| value.is_finite());
    if n == 0 || (finite && input.zero_tolerance > largest) {
        return None;
    }
    let full = padded(&input.j);
    let mut w = vec![0.0; n];
    if !form_nr_svd(&full, &mut w, None, None, None, None).solved {
        return (!anorm_is_positive(&full)).then_some(Unsafe::Anorm);
    }
    if zero_decomposition(&w) {
        return Some(Unsafe::Anorm);
    }
    sort_descending(&mut w);
    if input.angular_resolution > w[0] {
        return None;
    }
    (truncation_index(&w, m, largest, input.angular_resolution) == w.len()).then_some(Unsafe::Index)
}

// The property runner.

/// Run a property with a constant seed and [`CASES`] cases, and panic with the smallest input that gives an error.
fn check<S: Strategy>(strategy: &S, test: impl Fn(S::Value) -> Result<(), TestCaseError>)
where
    S::Value: std::fmt::Debug,
{
    let config = Config {
        cases: CASES,
        failure_persistence: None,
        ..Config::default()
    };
    let mut runner = TestRunner::new_with_rng(config, TestRng::deterministic_rng(RngAlgorithm::ChaCha));
    if let Err(error) = runner.run(strategy, test) {
        panic!("{error}");
    }
}

/// Run `property` on a thread with a stack of [`STACK`] bytes, and give its panic to the caller.
fn on_large_stack(property: impl FnOnce() + Send) {
    let result = std::thread::scope(|scope| {
        std::thread::Builder::new()
            .stack_size(STACK)
            .spawn_scoped(scope, property)
            .expect("start the thread of the property")
            .join()
    });
    if let Err(payload) = result {
        std::panic::resume_unwind(payload);
    }
}

/// Make a test error from a difference.
fn verdict(difference: Option<String>) -> Result<(), TestCaseError> {
    difference.map_or(Ok(()), |text| Err(TestCaseError::fail(text)))
}

/// The counts of the cases of a property, by a name: the cases of each branch, and the cases that went only to the
/// port.
#[derive(Default)]
struct Tally(Mutex<BTreeMap<&'static str, usize>>);

impl Tally {
    /// Add one to the count of `name`.
    fn add(&self, name: &'static str) {
        *self.0.lock().expect("the lock of the tally").entry(name).or_default() += 1;
    }

    /// Print the counts, and panic if a count in `minimums` is less than its minimum.
    fn report(&self, what: &str, minimums: &[(&str, usize)]) {
        let counts = self.0.lock().expect("the lock of the tally");
        eprintln!("{what}: {counts:?}");
        for &(name, minimum) in minimums {
            let count = counts.get(name).copied().unwrap_or_default();
            assert!(
                count >= minimum,
                "{what}: the count of \"{name}\" is {count}, less than {minimum}"
            );
        }
    }
}

/// The names of the safety counts.
mod names {
    /// The cases that went to the original and to the port
    pub const COMPARED: &str = "compared";
    /// The cases that went only to the port, because `anorm` is possibly 0
    pub const ANORM: &str = "only port: anorm";
    /// The cases that went only to the port, because the truncation index is after the array
    pub const INDEX: &str = "only port: index";
    /// The compared degenerate cases with a NaN singular value: the order of the sort changes the result
    pub const NAN_ORDER: &str = "compared with a NaN singular value";
    /// The compared degenerate cases in which the original reads `b` after its size
    pub const PAST_SIZE: &str = "compared with a read of b after its size";
    /// The cases in which the port solved the system
    pub const SOLVED: &str = "solved";
    /// The cases in which the port did not solve the system
    pub const FAILED: &str = "failed";
}

// The strategies.

/// The special values: -0.0, ±1, and values near the tolerances 10ε and `TINY`. With `nan`, also NaN and the two
/// infinities. A very large value in a usual matrix makes almost all matrices singular, thus the large values come
/// from [`SCALES`].
fn specials(nan: bool) -> Vec<f64> {
    let mut values = vec![-0.0, 1.0, -1.0, 1e-300, 2.2e-15, -3e-15, 1e-30, -2e-30];
    if nan {
        values.extend([f64::NAN, f64::INFINITY, f64::NEG_INFINITY]);
    }
    values
}

/// A matrix value: usual values, small values, zero, and the special values.
fn number(nan: bool) -> impl Strategy<Value = f64> + Clone {
    prop_oneof![
        5 => -10.0..10.0_f64,
        2 => -1.0e3..1.0e3_f64,
        1 => -1.0e-9..1.0e-9_f64,
        2 => Just(0.0),
        1 => prop::sample::select(specials(nan)),
    ]
}

/// The factors of a copied row or column. 0.0 gives a zero row.
static FACTORS: [f64; 6] = [1.0, -2.0, 0.5, 3.0, 1e-8, 0.0];
/// The changes after a copy: zero, and changes near 10ε.
static DELTAS: [f64; 6] = [0.0, 1e-15, -1e-14, 1e-13, 1e-17, 3e-16];
/// The factors of a row or of the matrix: near 10ε, near `TINY`, less, and very large.
static SCALES: [f64; 9] = [1e-14, 3e-15, 2.2e-15, 1e-30, 1e-31, 1e-29, 1e-200, 1e100, -1e150];
/// The fractions of zero values of a sparse matrix, in percent. 90 % gives the 10 % limit of `calculate_AAt`.
static DENSITIES: [u8; 6] = [50, 80, 88, 90, 92, 100];

/// A change of a random matrix that makes it singular, almost singular, sparse, small, or large.
#[derive(Clone, Copy, Debug)]
struct Shape {
    /// 0 none, 1 sparse, 2 a row copy, 3 a column copy, 4 a scaled row, 5 a scaled matrix
    kind: u8,
    /// The first row or column
    first: Index,
    /// The second row or column
    second: Index,
    /// The factor of a copy
    factor: f64,
    /// The change after a copy
    delta: f64,
    /// The factor of a scaled row or matrix
    scale: f64,
    /// The fraction of zero values, in percent
    density: u8,
}

/// A [`Shape`].
fn shape() -> impl Strategy<Value = Shape> {
    (
        prop_oneof![3 => Just(0_u8), 2 => Just(1_u8), 2 => Just(2_u8), 1 => Just(3_u8), 1 => Just(4_u8), 1 => Just(5_u8)],
        any::<Index>(),
        any::<Index>(),
        prop::sample::select(&FACTORS[..]),
        prop::sample::select(&DELTAS[..]),
        prop::sample::select(&SCALES[..]),
        prop::sample::select(&DENSITIES[..]),
    )
        .prop_map(|(kind, first, second, factor, delta, scale, density)| Shape {
            kind,
            first,
            second,
            factor,
            delta,
            scale,
            density,
        })
}

/// Apply a shape to the values of a `rows x cols` matrix in row order. `mask` has a percent for each value.
fn apply(values: &mut [f64], rows: usize, cols: usize, shape: Shape, mask: &[u8]) {
    let at = |row: usize, col: usize| row * cols + col;
    match shape.kind {
        1 => {
            for (value, &percent) in values.iter_mut().zip(mask) {
                if percent < shape.density {
                    *value = 0.0;
                }
            }
        }
        2 if rows >= 2 && cols >= 1 => {
            let from = shape.first.index(rows);
            let to = (from + 1 + shape.second.index(rows - 1)) % rows;
            for col in 0..cols {
                values[at(to, col)] = values[at(from, col)] * shape.factor;
            }
            values[at(to, 0)] += shape.delta;
        }
        3 if cols >= 2 && rows >= 1 => {
            let from = shape.first.index(cols);
            let to = (from + 1 + shape.second.index(cols - 1)) % cols;
            for row in 0..rows {
                values[at(row, to)] = values[at(row, from)] * shape.factor;
            }
            values[at(0, to)] += shape.delta;
        }
        4 if rows >= 1 => {
            let row = shape.first.index(rows);
            for col in 0..cols {
                values[at(row, col)] *= shape.scale;
            }
        }
        5 => {
            for value in values.iter_mut() {
                *value *= shape.scale;
            }
        }
        _ => {}
    }
}

/// A `rows x cols` matrix in row order.
fn matrix(rows: usize, cols: usize, nan: bool) -> impl Strategy<Value = Vec<f64>> {
    let count = rows * cols;
    (
        prop::collection::vec(number(nan), count),
        shape(),
        prop::collection::vec(0_u8..100, count),
    )
        .prop_map(move |(mut values, shape, mask)| {
            apply(&mut values, rows, cols, shape, &mask);
            values
        })
}

/// A vector of `count` values.
fn vector(count: usize, nan: bool) -> impl Strategy<Value = Vec<f64>> {
    prop::collection::vec(number(nan), count)
}

/// A number of unknowns, with more cases near the limits 2/3 and 10/11 of the solvers.
fn unknowns(low: usize) -> impl Strategy<Value = usize> {
    prop_oneof![low..=4_usize, 9..=12_usize, low..=12_usize]
}

/// A square system: `n`, `A` in row order, `b`, and the initial `x`.
fn square_system(low: usize, nan: bool) -> impl Strategy<Value = (usize, Vec<f64>, Vec<f64>, Vec<f64>)> {
    unknowns(low).prop_flat_map(move |n| (Just(n), matrix(n, n, nan), vector(n, nan), vector(n, nan)))
}

/// A general system: `A`, `b` with the rows, and the initial `x` with the columns.
fn general_system(rows: usize, cols: usize, nan: bool) -> impl Strategy<Value = (Matrix, Vec<f64>, Vec<f64>)> {
    (matrix(rows, cols, nan), vector(rows, nan), vector(cols, nan))
        .prop_map(move |(values, b, x)| (Matrix::from_row_major(rows, cols, &values), b, x))
}

// The properties.

/// Return the name of the outcome of a solve.
const fn outcome(solved: bool) -> &'static str {
    if solved { names::SOLVED } else { names::FAILED }
}

/// `linear_system_1x1`, `linear_system_2x2`, and `linear_system_nxn` agree with the port.
fn square_solves_agree(nan: bool, minimums: &[(&str, usize)]) {
    let Some((_oracle, matrices)) = matrices() else {
        return;
    };
    let tally = Tally::default();
    on_large_stack(|| {
        check(&square_system(1, nan), |(n, a, b, x)| {
            tally.add(outcome(port_square(n, &a, &b, &x).0));
            verdict(compare_square(&matrices, n, &a, &b, &x))
        });
    });
    tally.report(
        if nan {
            "the square solves with NaN"
        } else {
            "the square solves"
        },
        minimums,
    );
}

/// The square solves agree with finite values.
#[test]
fn square_solves_agree_with_finite_values() {
    square_solves_agree(false, &[(names::SOLVED, 2_000), (names::FAILED, 1_000)]);
}

/// The square solves agree with NaN and infinite values.
#[test]
fn square_solves_agree_with_nan_and_infinite_values() {
    square_solves_agree(true, &[(names::SOLVED, 1_000), (names::FAILED, 1_000)]);
}

/// `plu_factorise` gives the same singular flag, factors, and pivots.
fn plu_factorise_agrees(nan: bool, minimums: &[(&str, usize)]) {
    let Some((_oracle, matrices)) = matrices() else {
        return;
    };
    let tally = Tally::default();
    on_large_stack(|| {
        check(&square_system(3, nan), |(n, a, _, _)| {
            tally.add(outcome(plu_factorise(n, &a).is_some()));
            verdict(compare_plu(&matrices, n, &a))
        });
    });
    tally.report(if nan { "plu_factorise with NaN" } else { "plu_factorise" }, minimums);
}

/// `plu_factorise` agrees with finite values.
#[test]
fn plu_factorise_agrees_with_finite_values() {
    plu_factorise_agrees(false, &[(names::SOLVED, 2_000), (names::FAILED, 1_000)]);
}

/// `plu_factorise` agrees with NaN and infinite values.
#[test]
fn plu_factorise_agrees_with_nan_and_infinite_values() {
    plu_factorise_agrees(true, &[(names::SOLVED, 1_000), (names::FAILED, 1_000)]);
}

/// `lu_solver` gives the same flag, factors, pivots, and solution. The sizes are 0 to 7: 5 x 5 has the 25 inline
/// values of a matrix, and 6 x 6 has a buffer.
fn lu_solver_agrees(nan: bool, minimums: &[(&str, usize)]) {
    let Some((_oracle, matrices)) = matrices() else {
        return;
    };
    let tally = Tally::default();
    let strategy = (0..=7_usize).prop_flat_map(move |n| general_system(n, n, nan));
    on_large_stack(|| {
        check(&strategy, |(a, b, _)| {
            tally.add(outcome(LuSolver::new(&a).initialise()));
            verdict(compare_lu(&matrices, &a, &b))
        });
    });
    tally.report(if nan { "lu_solver with NaN" } else { "lu_solver" }, minimums);
}

/// `lu_solver` agrees with finite values.
#[test]
fn lu_solver_agrees_with_finite_values() {
    lu_solver_agrees(false, &[(names::SOLVED, 2_000), (names::FAILED, 500)]);
}

/// `lu_solver` agrees with NaN and infinite values.
#[test]
fn lu_solver_agrees_with_nan_and_infinite_values() {
    lu_solver_agrees(true, &[(names::SOLVED, 1_000), (names::FAILED, 500)]);
}

/// The three `calculate_AAt` functions agree, with 0 to 9 rows and columns.
fn aat_agrees(nan: bool) {
    let Some((_oracle, matrices)) = matrices() else {
        return;
    };
    let tally = Tally::default();
    let strategy =
        (0..=9_usize, 0..=9_usize).prop_flat_map(move |(rows, cols)| (Just(rows), Just(cols), matrix(rows, cols, nan)));
    on_large_stack(|| {
        check(&strategy, |(rows, cols, a)| {
            // The selection of `calculate_AAt`, as the port documents it.
            let count = a.iter().filter(|&&value| value != 0.0).count();
            let dense = real(count) > real(rows) * 0.1 * real(cols);
            tally.add(if dense { "dense sum" } else { "sparse sum" });
            verdict(compare_aat(&matrices, &a, rows, cols))
        });
    });
    tally.report(
        if nan { "calculate_AAt with NaN" } else { "calculate_AAt" },
        &[("dense sum", 1_000), ("sparse sum", 1_000)],
    );
}

/// `calculate_AAt` agrees with finite values.
#[test]
fn aat_agrees_with_finite_values() {
    aat_agrees(false);
}

/// `calculate_AAt` agrees with NaN and infinite values.
#[test]
fn aat_agrees_with_nan_and_infinite_values() {
    aat_agrees(true);
}

/// `solve_general_linear` without LAPACK agrees, with 1 to 12 rows and 0 to 12 columns. The cutoff has no
/// effect without a maths frustum.
fn general_agrees(nan: bool, minimums: &[(&str, usize)]) {
    let Some((_oracle, matrices)) = matrices() else {
        return;
    };
    let tally = Tally::default();
    let sizes = prop_oneof![
        1 => unknowns(1).prop_map(|n| (n, n)),
        3 => (unknowns(1), prop_oneof![Just(0_usize), unknowns(1)]),
    ];
    let strategy = (sizes, prop::sample::select(vec![-1, 0, 2, 100]))
        .prop_flat_map(move |((rows, cols), cutoff)| (general_system(rows, cols, nan), Just(cutoff)));
    on_large_stack(|| {
        check(&strategy, |((a, b, x), cutoff)| {
            let mut ours = x.clone();
            let solved = solve_general_linear(&a, &b, &mut ours, None, None).solved;
            tally.add(match (kind(a.rows(), a.cols()), solved) {
                ("square", true) => "square, solved",
                ("square", false) => "square, failed",
                ("wide", true) => "wide, solved",
                ("wide", false) => "wide, failed",
                (_, true) => "tall, solved",
                (_, false) => "tall, failed",
            });
            verdict(compare_general(&matrices, &a, &b, &x, cutoff))
        });
    });
    tally.report(
        if nan {
            "solve_general_linear with NaN"
        } else {
            "solve_general_linear"
        },
        minimums,
    );
}

/// `solve_general_linear` agrees with finite values.
#[test]
fn general_agrees_with_finite_values() {
    general_agrees(
        false,
        &[
            ("square, solved", 300),
            ("square, failed", 100),
            ("wide, solved", 300),
            ("wide, failed", 100),
            ("tall, failed", 300),
        ],
    );
}

/// `solve_general_linear` agrees with NaN and infinite values.
#[test]
fn general_agrees_with_nan_and_infinite_values() {
    general_agrees(
        true,
        &[
            ("square, solved", 100),
            ("square, failed", 100),
            ("wide, solved", 100),
            ("wide, failed", 100),
        ],
    );
}

/// `solve_sparse_linear_system` without LAPACK agrees: the dense LU of a square matrix, the Cholesky solve of
/// `A A^T`, and the dense LU after a negative pivot. The sizes are 1 to 12, and 13 to 40 with more zero values.
fn sparse_agrees(nan: bool, minimums: &[(&str, usize)]) {
    let Some((_oracle, matrices)) = matrices() else {
        return;
    };
    let tally = Tally::default();
    let sizes = prop_oneof![3 => (1..=12_usize, 1..=12_usize), 1 => (13..=40_usize, 13..=40_usize)];
    let strategy = sizes.prop_flat_map(move |(rows, cols)| general_system(rows, cols, nan));
    on_large_stack(|| {
        check(&strategy, |(a, b, x)| {
            let name = if a.rows() == a.cols() {
                "square"
            } else {
                let mut ours = x.clone();
                let cholesky =
                    solve_sparse_linear_system_using_cholesky(&SparseCol::from_dense(&a), &b, &mut ours, false);
                match (cholesky.solved, cholesky.small_pivot) {
                    (true, _) => "Cholesky solved",
                    (false, true) => "Cholesky small pivot",
                    (false, false) => "Cholesky negative pivot, then the dense LU",
                }
            };
            tally.add(name);
            verdict(compare_sparse(&matrices, &a, &b, &x))
        });
    });
    tally.report(
        if nan {
            "solve_sparse_linear_system with NaN"
        } else {
            "solve_sparse_linear_system"
        },
        minimums,
    );
}

/// `solve_sparse_linear_system` agrees with finite values.
#[test]
fn sparse_agrees_with_finite_values() {
    sparse_agrees(
        false,
        &[
            ("square", 300),
            ("Cholesky solved", 300),
            ("Cholesky small pivot", 300),
            ("Cholesky negative pivot, then the dense LU", 10),
        ],
    );
}

/// `solve_sparse_linear_system` agrees with NaN and infinite values.
#[test]
fn sparse_agrees_with_nan_and_infinite_values() {
    sparse_agrees(
        true,
        &[("square", 300), ("Cholesky solved", 100), ("Cholesky small pivot", 100)],
    );
}

/// `form_nr_svd` without LAPACK agrees, with 0 to 8 rows and columns, with and without `U` and `V`.
fn svd_agrees(nan: bool, minimums: &[(&str, usize)]) {
    let Some((_oracle, matrices)) = matrices() else {
        return;
    };
    let tally = Tally::default();
    let strategy =
        (0..=8_usize, 0..=8_usize, any::<bool>(), any::<bool>()).prop_flat_map(move |(rows, cols, want_u, want_v)| {
            (matrix(rows, cols, nan), Just((rows, cols, want_u, want_v)))
        });
    on_large_stack(|| {
        check(&strategy, |(values, (rows, cols, want_u, want_v))| {
            let a = Matrix::from_row_major(rows, cols, &values);
            if !svd_is_safe(&a) {
                tally.add(names::ANORM);
                return Ok(());
            }
            tally.add(names::COMPARED);
            let mut w = vec![0.0; cols];
            tally.add(outcome(form_nr_svd(&a, &mut w, None, None, None, None).solved));
            verdict(compare_svd(&matrices, &a, want_u, want_v))
        });
    });
    tally.report(if nan { "form_nr_svd with NaN" } else { "form_nr_svd" }, minimums);
}

/// `form_nr_svd` agrees with finite values.
#[test]
fn svd_agrees_with_finite_values() {
    svd_agrees(false, &[(names::COMPARED, 8_000)]);
}

/// `form_nr_svd` agrees with NaN and infinite values.
#[test]
fn svd_agrees_with_nan_and_infinite_values() {
    svd_agrees(true, &[(names::COMPARED, 5_000)]);
}

/// `solve_general_linear_from_nr_svd` agrees, with 0 to 6 rows of `U` and 0 to 6 columns. `w` has zero values.
fn from_svd_agrees(nan: bool) {
    let Some((_oracle, matrices)) = matrices() else {
        return;
    };
    let w_value = prop_oneof![3 => number(nan), 1 => Just(0.0)];
    let strategy = (0..=6_usize, 0..=6_usize).prop_flat_map(move |(m, n)| {
        (
            matrix(m, n, nan),
            prop::collection::vec(w_value.clone(), n),
            matrix(n, n, nan),
            vector(m, nan),
            vector(n, nan),
            Just((m, n)),
        )
    });
    on_large_stack(|| {
        check(&strategy, |(u, w, v, b, x, (m, n))| {
            let u = Matrix::from_row_major(m, n, &u);
            let v = Matrix::from_row_major(n, n, &v);
            verdict(compare_from_svd(&matrices, &u, &w, &v, &b, &x))
        });
    });
}

/// `solve_general_linear_from_nr_svd` agrees with finite values.
#[test]
fn from_svd_agrees_with_finite_values() {
    from_svd_agrees(false);
}

/// `solve_general_linear_from_nr_svd` agrees with NaN and infinite values.
#[test]
fn from_svd_agrees_with_nan_and_infinite_values() {
    from_svd_agrees(true);
}

/// `DCM2_solve_degenerate_linear` agrees, with 1 to 6 rows and columns, and different resolutions and tolerances.
fn degenerate_agrees(nan: bool, minimums: &[(&str, usize)]) {
    let Some((oracle, matrices)) = matrices() else {
        return;
    };
    let system = System::new(&oracle);
    let ds = system.ds.expose_provenance();
    let tally = Tally::default();
    let resolutions = [1e-8, 1e-6, 1e-3, 1.0, 10.0, 1e-12, 0.0, -1.0];
    let mut tolerances = vec![ZERO_TOLERANCE, 0.0, 1e-12, 1e-3, 1.0];
    if nan {
        tolerances.push(f64::NAN);
    }
    let strategy = (1..=6_usize, 1..=6_usize).prop_flat_map(move |(rows, cols)| {
        (
            general_system(rows, cols, nan),
            prop::sample::select(resolutions.to_vec()),
            prop::sample::select(tolerances.clone()),
        )
            .prop_map(|((j, b, x), angular_resolution, zero_tolerance)| Degenerate {
                j,
                b,
                x,
                angular_resolution,
                zero_tolerance,
            })
    });
    on_large_stack(|| {
        check(&strategy, |input| {
            match degenerate_hazard(&input) {
                Some(Unsafe::Anorm) => tally.add(names::ANORM),
                Some(Unsafe::Index) => tally.add(names::INDEX),
                None => {
                    tally.add(names::COMPARED);
                    if input.j.rows() < input.j.cols() {
                        tally.add(names::PAST_SIZE);
                    }
                    if nan_singular_value(&input) {
                        tally.add(names::NAN_ORDER);
                    }
                    let mut ours = input.x.clone();
                    let solved = solve_degenerate_linear(
                        &input.j,
                        &input.b,
                        &mut ours,
                        input.angular_resolution,
                        input.zero_tolerance,
                        None,
                        None,
                    )
                    .solved;
                    tally.add(outcome(solved));
                    return verdict(compare_degenerate(&matrices, ds, &input));
                }
            }
            Ok(())
        });
    });
    tally.report(
        if nan {
            "the degenerate solve with NaN"
        } else {
            "the degenerate solve"
        },
        minimums,
    );
}

/// `DCM2_solve_degenerate_linear` agrees with finite values.
#[test]
fn degenerate_agrees_with_finite_values() {
    degenerate_agrees(
        false,
        &[(names::COMPARED, 8_000), (names::SOLVED, 2_000), (names::FAILED, 1_000)],
    );
}

/// `DCM2_solve_degenerate_linear` agrees with NaN and infinite values.
#[test]
fn degenerate_agrees_with_nan_and_infinite_values() {
    degenerate_agrees(
        true,
        &[
            (names::COMPARED, 5_000),
            (names::SOLVED, 1_000),
            (names::FAILED, 1_000),
            (names::NAN_ORDER, 10),
        ],
    );
}

/// A value for the sort: usual values, repeated small integers, ±0.0, and with `nan` the two infinities and NaN values
/// with the two signs.
fn sort_value(nan: bool) -> impl Strategy<Value = f64> + Clone {
    let mut specials = vec![0.0, -0.0, 1.0, 1e-300];
    if nan {
        specials.extend([f64::NAN, -f64::NAN, f64::INFINITY, f64::NEG_INFINITY]);
    }
    prop_oneof![
        4 => -1.0e3..1.0e3_f64,
        3 => (-3_i32..=3).prop_map(f64::from),
        1 => prop::sample::select(specials),
    ]
}

/// `d3_stl::sort` (0x6809d0) and `sort_descending` give the same bits, with 0 to 35 values (the insertion sort) and
/// 36 to 120 values (the partition steps).
fn sort_agrees(nan: bool, minimums: &[(&str, usize)]) {
    let Some((_oracle, matrices)) = matrices() else {
        return;
    };
    let tally = Tally::default();
    let strategy = prop_oneof![0..=35_usize, 36..=120_usize]
        .prop_flat_map(move |count| prop::collection::vec(sort_value(nan), count));
    on_large_stack(|| {
        check(&strategy, |values| {
            tally.add(if values.len() <= 35 {
                "insertion sort"
            } else {
                "partition steps"
            });
            if values.iter().any(|value| value.is_nan()) {
                tally.add("with NaN");
            }
            let mut theirs = values.clone();
            // SAFETY: `Matrices::load` validated the address.
            unsafe { matrices.sort_descending(&mut theirs) };
            let mut ours = values.clone();
            sort_descending(&mut ours);
            // The sort moves values and does no arithmetic, thus the test compares all bits, also of a NaN.
            let raw = |v: &[f64]| v.iter().map(|value| value.to_bits()).collect::<Vec<_>>();
            // The order of `total_cmp`, which the port used before round 4, for the report.
            let mut total = values.clone();
            total.sort_by(|p, q| q.total_cmp(p));
            if raw(&total) != raw(&theirs) {
                let zero_sign_only = total.iter().zip(&theirs).all(|(p, q)| p == q);
                tally.add(if zero_sign_only {
                    "total_cmp gives a different order of 0.0 and -0.0 only"
                } else {
                    "total_cmp gives a different order of the values"
                });
            }
            verdict(
                (raw(&theirs) != raw(&ours)).then(|| format!("sort of {values:?}: original {theirs:?}, port {ours:?}")),
            )
        });
    });
    tally.report(if nan { "the sort with NaN" } else { "the sort" }, minimums);
}

/// The sort agrees with finite values.
#[test]
fn sort_agrees_with_finite_values() {
    sort_agrees(false, &[("insertion sort", 3_000), ("partition steps", 3_000)]);
}

/// The sort agrees with NaN and infinite values.
#[test]
fn sort_agrees_with_nan_and_infinite_values() {
    sort_agrees(
        true,
        &[
            ("insertion sort", 3_000),
            ("partition steps", 3_000),
            ("with NaN", 3_000),
        ],
    );
}

/// The input that stopped the process with "double free or corruption" when the test gave it to the original goes
/// only to the port. Its first column has a NaN, thus `w_0 = NaN · 0`, and the row step 0 writes NaN and infinite
/// values into the other rows. The port decomposition then does not succeed, because `anorm` stays 0.
#[test]
fn the_input_that_corrupted_the_heap_goes_only_to_the_port() {
    let (nan, inf) = (f64::NAN, f64::INFINITY);
    let j = Matrix::from_column_major(
        5,
        4,
        vec![
            7.407_092_036_347_236,
            -6.150_247_755_779_932,
            0.0,
            nan,
            625.414_765_636_387_4,
            -1.0,
            -inf,
            8.737_731_515_546_145,
            0.0,
            0.0,
            888.010_634_209_178_2,
            -850.907_605_658_520_5,
            -3.690_672_730_359_694_7,
            -500.245_676_231_331_35,
            -5.804_596_726_996_972,
            358.937_056_097_252_5,
            6.105_143_897_308_095,
            -4.932_867_510_299_530_5,
            nan,
            0.0,
        ],
    );
    let mut w = vec![0.0; 4];
    assert!(!form_nr_svd(&j, &mut w, None, None, None, None).solved);
    assert!(!anorm_is_positive(&j));
    let input = Degenerate {
        j,
        b: vec![
            9.089_943_903_181_003e-10,
            7.392_172_808_397_17,
            0.0,
            0.0,
            -4.922_920_518_393_250_5,
        ],
        x: vec![
            5.848_842_446_890_799,
            0.575_553_255_995_034_8,
            8.131_830_306_992_534,
            -6.230_751_180_074_657e-10,
        ],
        angular_resolution: 10.0,
        zero_tolerance: 1e-3,
    };
    assert_eq!(degenerate_hazard(&input), Some(Unsafe::Anorm));
}

// The LAPACK dispatch.

/// The calls of the three LAPACK routines of the maths frustum: `dgels`, `dgesdd`, and `dgesv`.
static LAPACK_CALLS: [AtomicUsize; 3] = [AtomicUsize::new(0), AtomicUsize::new(0), AtomicUsize::new(0)];

/// A `dgels` that records the call and gives `info = 1`.
unsafe extern "C" fn dgels(
    _trans: *const c_char,
    _m: *const c_int,
    _n: *const c_int,
    _nrhs: *const c_int,
    _a: *mut f64,
    _lda: *const c_int,
    _b: *mut f64,
    _ldb: *const c_int,
    _work: *mut f64,
    _lwork: *const c_int,
    info: *mut c_int,
) {
    LAPACK_CALLS[0].fetch_add(1, Ordering::Relaxed);
    // SAFETY: the original gives a pointer to its `info` variable.
    unsafe { info.write(1) };
}

/// A `dgesdd` that records the call and gives `info = 1`.
unsafe extern "C" fn dgesdd(
    _jobz: *const c_char,
    _m: *const c_int,
    _n: *const c_int,
    _a: *mut f64,
    _lda: *const c_int,
    _s: *mut f64,
    _u: *mut f64,
    _ldu: *const c_int,
    _vt: *mut f64,
    _ldvt: *const c_int,
    _work: *mut f64,
    _lwork: *const c_int,
    _iwork: *mut c_int,
    info: *mut c_int,
) {
    LAPACK_CALLS[1].fetch_add(1, Ordering::Relaxed);
    // SAFETY: the original gives a pointer to its `info` variable.
    unsafe { info.write(1) };
}

/// A `dgesv` that records the call and gives `info = 1`.
unsafe extern "C" fn dgesv(
    _n: *const c_int,
    _nrhs: *const c_int,
    _a: *mut f64,
    _lda: *const c_int,
    _ipiv: *mut c_int,
    _b: *mut f64,
    _ldb: *const c_int,
    info: *mut c_int,
) {
    LAPACK_CALLS[2].fetch_add(1, Ordering::Relaxed);
    // SAFETY: the original gives a pointer to its `info` variable.
    unsafe { info.write(1) };
}

/// Set the three call counts to 0.
fn clear_calls() {
    for count in &LAPACK_CALLS {
        count.store(0, Ordering::Relaxed);
    }
}

/// Return the three call counts.
fn calls() -> [usize; 3] {
    [0, 1, 2].map(|k| LAPACK_CALLS[k].load(Ordering::Relaxed))
}

/// A port LAPACK that records the calls of each method and returns `false`.
#[derive(Default)]
struct Recorder {
    /// The calls of `solve_general_linear`, `solve_linear_system`, and `form_svd`
    calls: std::cell::Cell<[usize; 3]>,
}

impl Recorder {
    /// Add one to the count of a method.
    fn add(&self, method: usize) {
        let mut calls = self.calls.get();
        calls[method] += 1;
        self.calls.set(calls);
    }
}

impl Lapack for Recorder {
    fn solve_general_linear(&self, _: &Matrix, _: &[f64], _: &mut [f64]) -> bool {
        self.add(0);
        false
    }

    fn solve_linear_system(&self, _: &Matrix, _: &[f64], _: &mut [f64]) -> bool {
        self.add(1);
        false
    }

    fn form_svd(&self, _: &Matrix, _: &mut [f64], _: Option<&mut Matrix>, _: Option<&mut Matrix>) -> bool {
        self.add(2);
        false
    }
}

/// The maths frustum: three routine addresses. A zero address is a missing routine.
fn frustum(missing: Option<usize>) -> [usize; 3] {
    let mut table = [
        (dgels as *const ()).addr(),
        (dgesdd as *const ()).addr(),
        (dgesv as *const ()).addr(),
    ];
    if let Some(k) = missing {
        table[k] = 0;
    }
    table
}

/// One case of the LAPACK dispatch: the matrix size, the cutoff, and the missing routine.
#[derive(Clone, Copy, Debug)]
struct Dispatch {
    /// The number of rows
    rows: usize,
    /// The number of columns
    cols: usize,
    /// The cutoff. A negative cutoff is 100
    cutoff: i32,
    /// The index of the null routine, or `None` for the full table
    missing: Option<usize>,
}

/// Record the routine calls of one solve of the original. Add a difference if the original calls a routine with no
/// LAPACK flag.
fn record_calls(
    what: &str,
    case: Dispatch,
    used_lapack: bool,
    differences: &mut Vec<String>,
    facts: &mut std::collections::BTreeSet<String>,
) {
    let made = calls();
    if used_lapack {
        facts.insert(format!("{what} {}: routine calls {made:?}", kind(case.rows, case.cols)));
    } else if made != [0, 0, 0] {
        differences.push(format!(
            "{what} {case:?}: the original called {made:?} with no LAPACK flag"
        ));
    }
}

/// Compare the LAPACK flags and the results of the three solvers for one case.
fn compare_dispatch(
    matrices: &Matrices,
    case: Dispatch,
    differences: &mut Vec<String>,
    facts: &mut std::collections::BTreeSet<String>,
) {
    let Dispatch {
        rows,
        cols,
        cutoff,
        missing,
    } = case;
    let table = frustum(missing);
    let maths = table.as_ptr().cast::<c_void>();
    let a = Matrix::from_row_major(rows, cols, &values(rows * cols, 0.61, 0.4));
    let theirs_matrix = original(matrices, &a);
    let (b, x) = (vec![1.0; rows], vec![3.0; cols]);
    let port_cutoff = usize::try_from(cutoff).ok();
    let recorder = Recorder::default();
    let lapack: Option<&dyn Lapack> = missing.is_none().then_some(&recorder as &dyn Lapack);

    clear_calls();
    // SAFETY: the table has three routines with the signatures of the original, or a null routine.
    let theirs = unsafe { matrices.solve_general_linear(&theirs_matrix, &b, &x, maths, cutoff) };
    record_calls("solve_general_linear", case, theirs.used_lapack, differences, facts);
    let mut ours = x.clone();
    let outcome = solve_general_linear(&a, &b, &mut ours, lapack, port_cutoff);
    if theirs.used_lapack != outcome.used_lapack || theirs.solved != outcome.solved || bits(&theirs.x) != bits(&ours) {
        differences.push(format!(
            "solve_general_linear {case:?}: original {theirs:?}, port {outcome:?} {ours:?}"
        ));
    }

    clear_calls();
    // SAFETY: as above.
    let theirs = unsafe { matrices.solve_sparse(&theirs_matrix, &b, &x, maths, cutoff) };
    record_calls(
        "solve_sparse_linear_system",
        case,
        theirs.used_lapack,
        differences,
        facts,
    );
    let mut ours = x.clone();
    let outcome = solve_sparse_linear_system(&a, &b, &mut ours, port_cutoff, lapack);
    if theirs.used_lapack != outcome.used_lapack || theirs.solved != outcome.solved || bits(&theirs.x) != bits(&ours) {
        differences.push(format!(
            "solve_sparse_linear_system {case:?}: original {theirs:?}, port {outcome:?} {ours:?}"
        ));
    }

    clear_calls();
    // SAFETY: as above. The matrix has values that are not zero, thus `anorm` is more than 0.
    let theirs = unsafe { matrices.form_nr_svd(&theirs_matrix, cols, true, true, maths, cutoff) };
    record_calls("form_nr_svd", case, theirs.used_lapack, differences, facts);
    let mut w = vec![f64::NAN; cols];
    let (mut u, mut v) = (Matrix::default(), Matrix::default());
    let outcome = form_nr_svd(&a, &mut w, Some(&mut u), Some(&mut v), lapack, port_cutoff);
    if theirs.used_lapack != outcome.used_lapack || (theirs.used_lapack && theirs.solved != outcome.solved) {
        differences.push(format!("form_nr_svd {case:?}: original {theirs:?}, port {outcome:?}"));
    }
}

/// The original uses the maths frustum only if `min(rows, cols)` is more than the cutoff and the three
/// routines are present. A negative cutoff is 100: the cases 100 and 101 with the cutoff -1 show the limit. The
/// three solvers set their LAPACK flag in the same cases as the port, and the original calls no routine without the
/// flag. The original calls `dgesv` for a square matrix, `dgels` for a wide matrix, and no routine for a tall matrix
/// in `solve_general_linear`. With `info = 1`, no solve succeeds.
#[test]
fn the_lapack_dispatch_agrees() {
    let Some((_oracle, matrices)) = matrices() else {
        return;
    };
    let mut differences = Vec::new();
    let mut facts = std::collections::BTreeSet::new();
    let mut cases = Vec::new();
    for missing in [None, Some(0), Some(1), Some(2)] {
        for cutoff in [-1, 0, 1, 2, 3, 4, 100] {
            for rows in 1..=5_usize {
                for cols in 1..=5_usize {
                    cases.push(Dispatch {
                        rows,
                        cols,
                        cutoff,
                        missing,
                    });
                }
            }
        }
    }
    for (rows, cols) in [(100, 100), (101, 101), (100, 102), (101, 102), (102, 100), (102, 101)] {
        cases.push(Dispatch {
            rows,
            cols,
            cutoff: -1,
            missing: None,
        });
    }
    for case in cases {
        compare_dispatch(&matrices, case, &mut differences, &mut facts);
    }
    eprintln!("The routine calls (dgels, dgesdd, dgesv) of the original with info = 1:");
    for fact in &facts {
        eprintln!("  {fact}");
    }
    assert_none("the LAPACK dispatch", &differences);
}

/// Return "square", "wide", or "tall" for a matrix size.
fn kind(rows: usize, cols: usize) -> &'static str {
    match rows.cmp(&cols) {
        std::cmp::Ordering::Equal => "square",
        std::cmp::Ordering::Less => "wide",
        std::cmp::Ordering::Greater => "tall",
    }
}
