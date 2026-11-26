//! Call the matrix solvers of the original (`DCubed::dcm2::matrix::v1`) on objects of the original.
//!
//! The layouts come from the constructors and from the uses in `solve_general_linear` (0x6b9990):
//!
//! - `matrix` (224 bytes): the vtable (+0), the rows (+8), the columns (+12), the data pointer (+16), and
//!   25 inline values (+24). The value at row `i` and column `j` is at `i + j·rows`. The constructor
//!   `matrix(int, int)` (0x6bcdd0) allocates with `operator new[]` for more than 25 values.
//! - `vector<double, 16>` (144 bytes): 16 inline values (+0), the data pointer (+128), the size (+136),
//!   and the capacity (+140).
//! - `linear_system` (from `construct_linear_system`, 0x6bc320): the size (+8), and the pointers to `A` in
//!   row order (+16), `b` (+24), and `x` (+32). The `nxn` kind also has the flag "factorise" (+40), the
//!   singular flag (+41), the factors (+48), the pivots (+856), and the row scales (+904). The vtable of
//!   each kind has `solve` in slot 0, the destructor in slot 1, and the deleting destructor in slot 2.
//! - `lu_solver` (240 bytes): a `matrix` (+0), the pivot rows (+224), and the flag "initialised" (+232).
//! - The maths frustum: three pointers to `dgels` (+0), `dgesdd` (+8), and `dgesv` (+16). The original uses
//!   LAPACK only if the three pointers are not null.
//!
//! A [`OriginalMatrix`] and a [`OriginalVector`] stay in a box, because their data pointer can point into
//! the object. The matrix constructor and destructor of the original make and release the data. A vector
//! uses its inline values for 16 values or less, and a buffer of this crate for more values. The
//! solvers read and write the vectors through the data pointer. Only the sparse solves (0x6cb0d0 and
//! 0x6ca760) resize `x`, to the number of columns. Thus the wrappers give `x` with that size, and the
//! original does not release the buffer of this crate.

use std::ffi::{c_int, c_void};
use std::mem::MaybeUninit;

use dcm_types::ffi;

use crate::internal::Locator;
use crate::loader::{Error, Oracle};

/// The memory of a `matrix`.
#[repr(C)]
#[derive(Debug)]
pub struct RawMatrix {
    /// The vtable pointer
    vptr: *const c_void,
    /// The number of rows
    rows: c_int,
    /// The number of columns
    cols: c_int,
    /// The values in column order
    data: *mut f64,
    /// The inline values
    inline: [f64; 25],
}

/// The memory of a `vector<double, 16>`.
#[repr(C)]
#[derive(Debug)]
pub struct RawVector {
    /// The inline values
    inline: [f64; 16],
    /// The values
    data: *mut f64,
    /// The number of values
    size: c_int,
    /// The capacity
    capacity: c_int,
}

/// The memory of a `lu_solver`.
#[repr(C)]
#[derive(Debug)]
pub struct RawLu {
    /// The factors
    matrix: RawMatrix,
    /// The pivot rows
    index: *mut c_int,
    /// The flag "initialised"
    initialised: u8,
    /// The padding to 240 bytes
    _padding: [u8; 7],
}

/// The memory of the first 42 bytes of a `linear_system`. The `nxn` kind is larger.
#[repr(C)]
#[derive(Debug)]
pub struct RawSystem {
    /// The vtable pointer
    vptr: *const unsafe extern "C" fn(*mut RawSystem),
    /// The number of unknowns
    n: c_int,
    /// The padding before the pointers
    _padding: c_int,
    /// `A` in row order
    a: *const f64,
    /// `b`
    b: *const f64,
    /// `x`
    x: *mut f64,
    /// The flag "factorise" (+40) and the singular flag (+41) of the `nxn` kind
    flags: [u8; 2],
}

const _: () = assert!(size_of::<RawMatrix>() == 224);
const _: () = assert!(size_of::<RawVector>() == 144);
const _: () = assert!(size_of::<RawLu>() == 240);

/// The signature of a solver function of a `linear_system`.
type SystemFn = unsafe extern "C" fn(*mut RawSystem) -> u8;
/// The signature of the three `calculate_AAt` functions.
type AatFn = unsafe extern "C" fn(*const f64, c_int, c_int, *mut f64);
/// The signature of `solve_general_linear`.
type GeneralFn =
    unsafe extern "C" fn(*const RawMatrix, *const RawVector, *mut RawVector, *mut bool, *const c_void, c_int) -> u8;
/// The signature of `solve_sparse_linear_system`.
type SparseFn = unsafe extern "C" fn(
    *const RawMatrix,
    *const RawVector,
    *mut RawVector,
    c_int,
    *const c_void,
    *mut bool,
    *mut bool,
) -> u8;
/// The signature of `form_nr_svd`.
type SvdFn = unsafe extern "C" fn(
    *const RawMatrix,
    *mut RawVector,
    *mut RawMatrix,
    *mut RawMatrix,
    *mut bool,
    *const c_void,
    c_int,
) -> u8;
/// The signature of `solve_general_linear_from_nr_svd`.
type FromSvdFn =
    unsafe extern "C" fn(*const RawMatrix, *const RawVector, *const RawMatrix, *const RawVector, *mut RawVector);
/// The signature of `DCM2_solve_degenerate_linear`.
type DegenerateFn = unsafe extern "C" fn(*const RawMatrix, *const RawVector, *mut RawVector, *mut u8, *mut u8) -> u8;

/// The mangled names of the wrapped functions.
mod names {
    /// `matrix::matrix(int, int)`
    pub const MATRIX_NEW: &str = "_ZN6DCubed4dcm26matrix2v16matrixC1Eii";
    /// `matrix::~matrix()`
    pub const MATRIX_DROP: &str = "_ZN6DCubed4dcm26matrix2v16matrixD1Ev";
    /// `linear_system::construct_linear_system(int)`
    pub const CONSTRUCT_SYSTEM: &str = "_ZN6DCubed4dcm26matrix2v113linear_system23construct_linear_systemEi";
    /// `linear_system_1x1::solve()`
    pub const SOLVE_1X1: &str = "_ZN6DCubed4dcm26matrix2v117linear_system_1x15solveEv";
    /// `linear_system_2x2::solve()`
    pub const SOLVE_2X2: &str = "_ZN6DCubed4dcm26matrix2v117linear_system_2x25solveEv";
    /// `linear_system_nxn::plu_factorise()`
    pub const PLU_FACTORISE: &str = "_ZN6DCubed4dcm26matrix2v117linear_system_nxn13plu_factoriseEv";
    /// `linear_system_nxn::solve()`
    pub const SOLVE_NXN: &str = "_ZN6DCubed4dcm26matrix2v117linear_system_nxn5solveEv";
    /// `lu_solver::lu_solver(matrix const&)`
    pub const LU_NEW: &str = "_ZN6DCubed4dcm26matrix2v19lu_solverC1ERKNS2_6matrixE";
    /// `lu_solver::~lu_solver()`
    pub const LU_DROP: &str = "_ZN6DCubed4dcm26matrix2v19lu_solverD1Ev";
    /// `lu_solver::initialise()`
    pub const LU_INITIALISE: &str = "_ZN6DCubed4dcm26matrix2v19lu_solver10initialiseEv";
    /// `lu_solver::solve(vector<double, 16>&) const`
    pub const LU_SOLVE: &str = "_ZNK6DCubed4dcm26matrix2v19lu_solver5solveERNS0_7utility2v16vectorIdLi16EEE";
    /// `calculate_AAt(double const*, int, int, double*)`
    pub const AAT: &str = "_ZN6DCubed4dcm26matrix2v113calculate_AAtEPKdiiPd";
    /// `calculate_AAt_sparse(double const*, int, int, double*)`
    pub const AAT_SPARSE: &str = "_ZN6DCubed4dcm26matrix2v120calculate_AAt_sparseEPKdiiPd";
    /// `calculate_AAt_non_sparse(double const*, int, int, double*)`
    pub const AAT_DENSE: &str = "_ZN6DCubed4dcm26matrix2v124calculate_AAt_non_sparseEPKdiiPd";
    /// `solve_general_linear(matrix const&, vector const&, vector&, bool*, void*, int)`
    pub const GENERAL: &str =
        "_ZN6DCubed4dcm26matrix2v120solve_general_linearERKNS2_6matrixERKNS0_7utility2v16vectorIdLi16EEERS9_PbPvi";
    /// `solve_sparse_linear_system(matrix const&, vector const&, vector&, int, void*, bool*, bool*)`
    pub const SPARSE: &str = "_ZN6DCubed4dcm26matrix2v126solve_sparse_linear_systemERKNS2_6matrixERKNS0_7utility2v16vectorIdLi16EEERS9_iPvPbSE_";
    /// `form_nr_svd(matrix const&, vector&, matrix*, matrix*, bool*, void*, int)`
    pub const SVD: &str =
        "_ZN6DCubed4dcm26matrix2v111form_nr_svdERKNS2_6matrixERNS0_7utility2v16vectorIdLi16EEEPS3_SB_PbPvi";
    /// `solve_general_linear_from_nr_svd(matrix const&, vector const&, matrix const&, vector const&, vector&)`
    pub const FROM_SVD: &str = "_ZN6DCubed4dcm26matrix2v132solve_general_linear_from_nr_svdERKNS2_6matrixERKNS0_7utility2v16vectorIdLi16EEES5_SB_RS9_";
    /// `DCM2_solve_degenerate_linear(matrix const&, vector const&, vector&, DCM2_manager_globals*, DCM2_g2_globals*)`
    pub const DEGENERATE: &str = "_Z28DCM2_solve_degenerate_linearRKN6DCubed4dcm26matrix2v16matrixERKNS0_7utility2v16vectorIdLi16EEERS9_P20DCM2_manager_globalsP15DCM2_g2_globals";
    /// `d3_stl::sort<reverse_iterator<double *>, less<double>>(first, last)`, the clone with two iterator pointers
    pub const SORT: &str = "_ZN6DCubed4dcm26d3_stl2v14sortISt16reverse_iteratorIPdESt4lessIdEEEvT_S9_T0_.isra.0";
}

/// The matrix functions of the original.
#[derive(Clone, Copy, Debug)]
pub struct Matrices {
    /// [`names::MATRIX_NEW`]
    matrix_new: unsafe extern "C" fn(*mut RawMatrix, c_int, c_int),
    /// [`names::MATRIX_DROP`]
    matrix_drop: unsafe extern "C" fn(*mut RawMatrix),
    /// [`names::CONSTRUCT_SYSTEM`]
    construct_system: unsafe extern "C" fn(c_int) -> *mut RawSystem,
    /// [`names::SOLVE_1X1`]
    solve_1x1: SystemFn,
    /// [`names::SOLVE_2X2`]
    solve_2x2: SystemFn,
    /// [`names::PLU_FACTORISE`]
    plu_factorise: unsafe extern "C" fn(*mut RawSystem),
    /// [`names::SOLVE_NXN`]
    solve_nxn: SystemFn,
    /// [`names::LU_NEW`]
    lu_new: unsafe extern "C" fn(*mut RawLu, *const RawMatrix),
    /// [`names::LU_DROP`]
    lu_drop: unsafe extern "C" fn(*mut RawLu),
    /// [`names::LU_INITIALISE`]
    lu_initialise: unsafe extern "C" fn(*mut RawLu) -> u8,
    /// [`names::LU_SOLVE`]
    lu_solve: unsafe extern "C" fn(*const RawLu, *mut RawVector),
    /// [`names::AAT`]
    aat: AatFn,
    /// [`names::AAT_SPARSE`]
    aat_sparse: AatFn,
    /// [`names::AAT_DENSE`]
    aat_dense: AatFn,
    /// [`names::GENERAL`]
    general: GeneralFn,
    /// [`names::SPARSE`]
    sparse: SparseFn,
    /// [`names::SVD`]
    svd: SvdFn,
    /// [`names::FROM_SVD`]
    from_svd: FromSvdFn,
    /// [`names::DEGENERATE`]
    degenerate: DegenerateFn,
    /// [`names::SORT`]: the two arguments point to the base pointers of the two reverse iterators
    sort: unsafe extern "C" fn(*const *mut f64, *const *mut f64),
}

/// A `matrix` of the original. The drop calls the destructor of the original.
#[derive(Debug)]
pub struct OriginalMatrix {
    /// The object
    raw: Box<RawMatrix>,
    /// The destructor
    drop: unsafe extern "C" fn(*mut RawMatrix),
}

impl OriginalMatrix {
    /// Return the number of rows and of columns.
    #[must_use]
    pub fn size(&self) -> (usize, usize) {
        (
            usize::try_from(self.raw.rows).unwrap_or_default(),
            usize::try_from(self.raw.cols).unwrap_or_default(),
        )
    }

    /// Return the values in column order.
    #[must_use]
    pub fn column_major(&self) -> Vec<f64> {
        let (rows, cols) = self.size();
        if rows * cols == 0 {
            return Vec::new();
        }
        // SAFETY: the data pointer of a matrix of the original points to rows·cols values.
        unsafe { std::slice::from_raw_parts(self.raw.data, rows * cols) }.to_vec()
    }
}

impl Drop for OriginalMatrix {
    fn drop(&mut self) {
        // SAFETY: the constructor of the original made the object, and no other value uses it.
        unsafe { (self.drop)(&raw mut *self.raw) };
    }
}

/// A `vector<double, 16>` with values that this crate owns.
#[derive(Debug)]
pub struct OriginalVector {
    /// The object
    raw: Box<RawVector>,
    /// The buffer of a vector with more than 16 values
    _heap: Vec<f64>,
}

impl OriginalVector {
    /// Make a vector with the values `values`.
    #[must_use]
    pub fn new(values: &[f64]) -> Self {
        Self::with_capacity(values, values.len())
    }

    /// Make a vector with the size `values.len()` and room for `room` values. The values after the size
    /// are 0.0. The original reads them if a function reads past the size.
    #[must_use]
    pub fn with_capacity(values: &[f64], room: usize) -> Self {
        let room = room.max(values.len());
        let mut raw = Box::new(RawVector {
            inline: [0.0; 16],
            data: std::ptr::null_mut(),
            size: c_int::try_from(values.len()).unwrap_or(c_int::MAX),
            capacity: c_int::try_from(room.max(16)).unwrap_or(c_int::MAX),
        });
        let mut heap = Vec::new();
        if room <= 16 {
            raw.inline[..values.len()].copy_from_slice(values);
            raw.data = raw.inline.as_mut_ptr();
        } else {
            heap = vec![0.0; room];
            heap[..values.len()].copy_from_slice(values);
            raw.data = heap.as_mut_ptr();
        }
        Self { raw, _heap: heap }
    }

    /// Return the values.
    #[must_use]
    pub fn values(&self) -> Vec<f64> {
        let size = usize::try_from(self.raw.size).unwrap_or_default();
        if size == 0 {
            return Vec::new();
        }
        // SAFETY: the data pointer points to `size` values or more, which the vector or the original owns.
        unsafe { std::slice::from_raw_parts(self.raw.data, size) }.to_vec()
    }
}

/// The result of a solve of the original.
#[derive(Clone, PartialEq, Debug)]
pub struct Solved {
    /// The return value
    pub solved: bool,
    /// The first `bool *` output: the solve used LAPACK
    pub used_lapack: bool,
    /// The second `bool *` output of the sparse solve: the Cholesky solve stopped at a small pivot
    pub cholesky_failed: bool,
    /// The solution vector after the call
    pub x: Vec<f64>,
}

/// The state of `linear_system_nxn` after `plu_factorise`.
#[derive(Clone, PartialEq, Debug)]
pub struct Plu {
    /// The singular flag
    pub singular: bool,
    /// The factors in row order and the pivot rows, if the flag is not set
    pub factors: Option<(Vec<f64>, Vec<i32>)>,
}

/// The state of a `lu_solver` after `initialise` and `solve`.
#[derive(Clone, PartialEq, Debug)]
pub struct LuState {
    /// The return value of `initialise`
    pub initialised: bool,
    /// The factors in column order and the pivot rows, if `initialise` succeeded
    pub factors: Option<(Vec<f64>, Vec<i32>)>,
    /// The vector after `solve`
    pub solution: Vec<f64>,
}

/// A matrix that the original gives through a pointer argument.
#[derive(Clone, PartialEq, Debug)]
pub struct Dense {
    /// The number of rows
    pub rows: usize,
    /// The number of columns
    pub cols: usize,
    /// The values in column order
    pub values: Vec<f64>,
}

/// The result of `form_nr_svd`.
#[derive(Clone, PartialEq, Debug)]
pub struct Svd {
    /// The return value
    pub solved: bool,
    /// The `bool *` output: the decomposition used LAPACK
    pub used_lapack: bool,
    /// The singular values vector after the call
    pub w: Vec<f64>,
    /// `U`, if the caller gave a matrix
    pub u: Option<Dense>,
    /// `V`, if the caller gave a matrix
    pub v: Option<Dense>,
}

/// The four members of `DCM2_manager_globals` that the degenerate solve reads.
#[derive(Clone, Copy, Debug)]
struct SolveGlobals {
    /// The angular resolution (+96)
    angular_resolution: f64,
    /// The zero tolerance (+104)
    zero_tolerance: f64,
    /// The LAPACK cutoff (+128)
    cutoff: c_int,
    /// The maths frustum (+152)
    maths: *const c_void,
}

impl SolveGlobals {
    /// Read the members.
    ///
    /// # Safety
    ///
    /// `globals` must point to an active `DCM2_manager_globals`.
    unsafe fn read(globals: *const u8) -> Self {
        // SAFETY: the four offsets are members of the active globals (0x681e60 and 0x55bac0).
        unsafe {
            Self {
                angular_resolution: globals.add(96).cast::<f64>().read(),
                zero_tolerance: globals.add(104).cast::<f64>().read(),
                cutoff: globals.add(128).cast::<c_int>().read(),
                maths: globals.add(152).cast::<*const c_void>().read(),
            }
        }
    }

    /// Write the members.
    ///
    /// # Safety
    ///
    /// `globals` must point to an active `DCM2_manager_globals`.
    unsafe fn write(self, globals: *mut u8) {
        // SAFETY: the four offsets are members of the active globals (0x681e60 and 0x55bac0).
        unsafe {
            globals.add(96).cast::<f64>().write(self.angular_resolution);
            globals.add(104).cast::<f64>().write(self.zero_tolerance);
            globals.add(128).cast::<c_int>().write(self.cutoff);
            globals.add(152).cast::<*const c_void>().write(self.maths);
        }
    }
}

/// Convert a size to a C `int`, or panic with the size.
fn c_size(size: usize) -> c_int {
    let Ok(value) = c_int::try_from(size) else {
        panic!("a size of the original must fit in a C int, but the size is {size}");
    };
    value
}

/// Read `count` values from `pointer`, or no values if `count` is 0.
///
/// # Safety
///
/// If `count` is not 0, `pointer` must point to `count` initialised values.
unsafe fn read_array<T: Copy>(pointer: *const T, count: usize) -> Vec<T> {
    if count == 0 {
        return Vec::new();
    }
    // SAFETY: the caller makes sure that `pointer` points to `count` initialised values.
    unsafe { std::slice::from_raw_parts(pointer, count) }.to_vec()
}

/// Call the deleting destructor of a linear system: vtable slot 2, after `solve` (slot 0) and the complete
/// destructor (slot 1). The vtables are at 0xd96e38, 0xd96e60, and 0xd96e88.
///
/// # Safety
///
/// `system` must come from `construct_linear_system`, and no other value can use it after the call.
unsafe fn delete_system(system: *mut RawSystem) {
    // SAFETY: the vtable of each kind has three slots, and slot 2 calls `operator delete` after the destructor.
    unsafe { (*(*system).vptr.add(2))(system) };
}

impl Matrices {
    /// Find the functions in the `.symtab` of the original.
    ///
    /// # Errors
    ///
    /// If a symbol is missing, or if the `.symtab` does not agree with the loaded code.
    pub fn load(oracle: &Oracle) -> Result<Self, Error> {
        let l = Locator::get(oracle)?;
        // SAFETY: each signature comes from the decompiled code and the mangled name of the function.
        unsafe {
            Ok(Self {
                matrix_new: l.function(names::MATRIX_NEW)?,
                matrix_drop: l.function(names::MATRIX_DROP)?,
                construct_system: l.function(names::CONSTRUCT_SYSTEM)?,
                solve_1x1: l.function(names::SOLVE_1X1)?,
                solve_2x2: l.function(names::SOLVE_2X2)?,
                plu_factorise: l.function(names::PLU_FACTORISE)?,
                solve_nxn: l.function(names::SOLVE_NXN)?,
                lu_new: l.function(names::LU_NEW)?,
                lu_drop: l.function(names::LU_DROP)?,
                lu_initialise: l.function(names::LU_INITIALISE)?,
                lu_solve: l.function(names::LU_SOLVE)?,
                aat: l.function(names::AAT)?,
                aat_sparse: l.function(names::AAT_SPARSE)?,
                aat_dense: l.function(names::AAT_DENSE)?,
                general: l.function(names::GENERAL)?,
                sparse: l.function(names::SPARSE)?,
                svd: l.function(names::SVD)?,
                from_svd: l.function(names::FROM_SVD)?,
                degenerate: l.function(names::DEGENERATE)?,
                sort: l.function(names::SORT)?,
            })
        }
    }

    /// Make a matrix of the original with the values `column_major` (`rows · cols` values in column order).
    ///
    /// # Safety
    ///
    /// The `.symtab` must agree with the loaded code (refer to [`Locator::get`]).
    ///
    /// # Panics
    ///
    /// If `column_major` does not have `rows · cols` values, or a size is too large for a C `int`.
    #[must_use]
    pub unsafe fn matrix(&self, rows: usize, cols: usize, column_major: &[f64]) -> OriginalMatrix {
        assert_eq!(
            column_major.len(),
            rows * cols,
            "a {rows} x {cols} matrix must have {} values",
            rows * cols
        );
        let mut raw = Box::new(RawMatrix {
            vptr: std::ptr::null(),
            rows: 0,
            cols: 0,
            data: std::ptr::null_mut(),
            inline: [0.0; 25],
        });
        // SAFETY: the constructor writes the 224 bytes of the object, which stays at this address.
        unsafe { (self.matrix_new)(&raw mut *raw, c_size(rows), c_size(cols)) };
        if !column_major.is_empty() {
            // SAFETY: the constructor gave room for rows·cols values.
            unsafe { std::ptr::copy_nonoverlapping(column_major.as_ptr(), raw.data, column_major.len()) };
        }
        OriginalMatrix {
            raw,
            drop: self.matrix_drop,
        }
    }

    /// Solve `n` equations in row order with the system that `construct_linear_system(n)` gives: the
    /// `1x1` kind for `n = 1`, the `2x2` kind for `n = 2`, and the `nxn` kind for the other sizes.
    ///
    /// The result is the return value of `solve` and the solution buffer after the call. The buffer
    /// starts with the values of `x`.
    ///
    /// # Safety
    ///
    /// The same as [`Matrices::matrix`]. `a` must have `n·n` values, and `b` and `x` must have `n` values.
    /// `n` must not be 0: then the original reads the value before its array of row scales.
    #[must_use]
    pub unsafe fn solve_square(&self, n: usize, a: &[f64], b: &[f64], x: &[f64]) -> (bool, Vec<f64>) {
        let mut x = x.to_vec();
        // SAFETY: the factory gives a new object of the kind of `n`. The solve reads `A` and `b` and writes `x`
        // through the three pointers, which point to buffers of the correct sizes.
        unsafe {
            let system = (self.construct_system)(c_size(n));
            (*system).a = a.as_ptr();
            (*system).b = b.as_ptr();
            (*system).x = x.as_mut_ptr();
            let solve = match n {
                1 => self.solve_1x1,
                2 => self.solve_2x2,
                _ => self.solve_nxn,
            };
            let solved = solve(system) != 0;
            delete_system(system);
            (solved, x)
        }
    }

    /// Factorise an `n x n` matrix in row order with `linear_system_nxn::plu_factorise`.
    ///
    /// # Safety
    ///
    /// The same as [`Matrices::matrix`]. `a` must have `n·n` values, and `n` must be 3 or more.
    #[must_use]
    pub unsafe fn plu_factorise(&self, n: usize, a: &[f64]) -> Plu {
        // SAFETY: as in `solve_square`. If the singular flag is not set, the factors at +48 (n·n values in row
        // order) and the pivots at +856 (n values) are initialised.
        unsafe {
            let system = (self.construct_system)(c_size(n));
            (*system).a = a.as_ptr();
            (self.plu_factorise)(system);
            let bytes = system.cast::<u8>();
            let singular = (*system).flags[1] != 0;
            let factors = (!singular).then(|| {
                let lu = read_array(bytes.add(48).cast::<*const f64>().read(), n * n);
                let pivots = read_array(bytes.add(856).cast::<*const c_int>().read(), n);
                (lu, pivots)
            });
            delete_system(system);
            Plu { singular, factors }
        }
    }

    /// Make a `lu_solver` of a square matrix, call `initialise`, and then call `solve` with `b`.
    ///
    /// The original lets a call of `solve` occur after an `initialise` that did not succeed. Then `solve` does not
    /// change the vector.
    ///
    /// # Safety
    ///
    /// The same as [`Matrices::matrix`]. `matrix` must be square, and `b` must have `n` values.
    #[must_use]
    pub unsafe fn lu_solver(&self, matrix: &OriginalMatrix, b: &[f64]) -> LuState {
        let mut raw = Box::new(MaybeUninit::<RawLu>::zeroed());
        let mut vector = OriginalVector::new(b);
        let n = matrix.size().0;
        // SAFETY: the constructor copies the matrix into the 240 bytes of the object, which stays at this
        // address, and allocates the pivot array. A successful `initialise` writes the n pivots. The destructor
        // releases the two buffers.
        unsafe {
            let lu = raw.as_mut_ptr();
            (self.lu_new)(lu, &raw const *matrix.raw);
            let initialised = (self.lu_initialise)(lu) != 0;
            (self.lu_solve)(lu, &raw mut *vector.raw);
            let factors = initialised.then(|| (read_array((*lu).matrix.data, n * n), read_array((*lu).index, n)));
            (self.lu_drop)(lu);
            LuState {
                initialised,
                factors,
                solution: vector.values(),
            }
        }
    }

    /// One of the three `calculate_AAt` functions: 0 the selection, 1 the sparse sum, 2 the dense sum.
    ///
    /// The result buffer starts with NaN values.
    ///
    /// # Safety
    ///
    /// The same as [`Matrices::matrix`]. `a` must have `rows·cols` values in row order.
    #[must_use]
    pub unsafe fn calculate_aat(&self, which: u8, a: &[f64], rows: usize, cols: usize) -> Vec<f64> {
        let mut out = vec![f64::NAN; rows * rows];
        let function = match which {
            0 => self.aat,
            1 => self.aat_sparse,
            _ => self.aat_dense,
        };
        // SAFETY: the function reads rows·cols values and writes rows·rows values.
        unsafe { function(a.as_ptr(), c_size(rows), c_size(cols), out.as_mut_ptr()) };
        out
    }

    /// `solve_general_linear(A, b, x, &used, maths, cutoff)`. `x` starts with the values `x`.
    ///
    /// # Safety
    ///
    /// The same as [`Matrices::matrix`]. `maths` must be null or point to three function pointers with the
    /// signatures of `dgels`, `dgesdd`, and `dgesv`. `b` must have the rows of `a`, and `x` its columns.
    /// The rows must not be 0: then the original reads the value before its array of row scales.
    #[must_use]
    pub unsafe fn solve_general_linear(
        &self,
        a: &OriginalMatrix,
        b: &[f64],
        x: &[f64],
        maths: *const c_void,
        cutoff: i32,
    ) -> Solved {
        let b = OriginalVector::new(b);
        let mut x = OriginalVector::new(x);
        let mut used = false;
        // SAFETY: the function reads the matrix and `b` and writes `x` through the data pointers.
        let solved = unsafe {
            (self.general)(
                &raw const *a.raw,
                &raw const *b.raw,
                &raw mut *x.raw,
                &raw mut used,
                maths,
                cutoff,
            )
        };
        Solved {
            solved: solved != 0,
            used_lapack: used,
            cholesky_failed: false,
            x: x.values(),
        }
    }

    /// `solve_sparse_linear_system(A, b, x, cutoff, maths, &used, &cholesky_failed)`.
    ///
    /// # Safety
    ///
    /// The same as [`Matrices::solve_general_linear`]. A square matrix must not be 0 x 0.
    #[must_use]
    pub unsafe fn solve_sparse(
        &self,
        a: &OriginalMatrix,
        b: &[f64],
        x: &[f64],
        maths: *const c_void,
        cutoff: i32,
    ) -> Solved {
        let b = OriginalVector::new(b);
        let mut x = OriginalVector::new(x);
        let (mut used, mut failed) = (false, false);
        // SAFETY: the function reads the matrix and `b` and writes `x` through the data pointers. `x` has the
        // size of the solution, thus the function does not release its buffer.
        let solved = unsafe {
            (self.sparse)(
                &raw const *a.raw,
                &raw const *b.raw,
                &raw mut *x.raw,
                cutoff,
                maths,
                &raw mut used,
                &raw mut failed,
            )
        };
        Solved {
            solved: solved != 0,
            used_lapack: used,
            cholesky_failed: failed,
            x: x.values(),
        }
    }

    /// `form_nr_svd(A, w, u, v, &used, maths, cutoff)`. `w` has `w_size` NaN values. `u` and `v` are new 0 x 0
    /// matrices if `want_u` and `want_v` are set, and null if not.
    ///
    /// # Safety
    ///
    /// The same as [`Matrices::solve_general_linear`]. `w_size` must be the number of columns or more. The
    /// decomposition must not have `anorm = 0`: then the original reads the value before its arrays.
    #[must_use]
    pub unsafe fn form_nr_svd(
        &self,
        a: &OriginalMatrix,
        w_size: usize,
        want_u: bool,
        want_v: bool,
        maths: *const c_void,
        cutoff: i32,
    ) -> Svd {
        let mut w = OriginalVector::new(&vec![f64::NAN; w_size]);
        // SAFETY: the caller makes sure that the `.symtab` agrees with the loaded code.
        let (mut u, mut v) = unsafe { (self.matrix(0, 0, &[]), self.matrix(0, 0, &[])) };
        let u_pointer: *mut RawMatrix = if want_u { &raw mut *u.raw } else { std::ptr::null_mut() };
        let v_pointer: *mut RawMatrix = if want_v { &raw mut *v.raw } else { std::ptr::null_mut() };
        let mut used = false;
        // SAFETY: the function reads the matrix, writes `w` through its data pointer, and resizes `u` and `v`
        // with the functions of the original.
        let solved = unsafe {
            (self.svd)(
                &raw const *a.raw,
                &raw mut *w.raw,
                u_pointer,
                v_pointer,
                &raw mut used,
                maths,
                cutoff,
            )
        };
        let read = |m: &OriginalMatrix, wanted: bool| {
            wanted.then(|| {
                let (rows, cols) = m.size();
                Dense {
                    rows,
                    cols,
                    values: m.column_major(),
                }
            })
        };
        Svd {
            solved: solved != 0,
            used_lapack: used,
            w: w.values(),
            u: read(&u, want_u),
            v: read(&v, want_v),
        }
    }

    /// `solve_general_linear_from_nr_svd(U, w, V, b, x)`. `x` starts with the values `x`.
    ///
    /// # Safety
    ///
    /// The same as [`Matrices::matrix`]. `w` and `x` must have the columns of `V` or more values, and `b`
    /// must have the rows of `U` or more values.
    #[must_use]
    pub unsafe fn solve_from_svd(
        &self,
        u: &OriginalMatrix,
        w: &[f64],
        v: &OriginalMatrix,
        b: &[f64],
        x: &[f64],
    ) -> Vec<f64> {
        let (w, b) = (OriginalVector::new(w), OriginalVector::new(b));
        let mut x = OriginalVector::new(x);
        // SAFETY: the function reads `U`, `w`, `V`, and `b`, and writes `x`.
        unsafe {
            (self.from_svd)(
                &raw const *u.raw,
                &raw const *w.raw,
                &raw const *v.raw,
                &raw const *b.raw,
                &raw mut *x.raw,
            )
        };
        x.values()
    }

    /// `DCM2_solve_degenerate_linear(J, b, x, globals, g2)` with the globals of the system `ds`.
    ///
    /// The function sets the angular resolution, the zero tolerance, the LAPACK cutoff (-1), and the maths
    /// frustum (null) of the globals, and sets the initial values again after the call. The g2 globals are a
    /// zero buffer: the maths adapter (0x55bac0) reads them only after a LAPACK solve. `b` has the size
    /// `b.len()` and room for `b_room` values, which are 0.0 after the size.
    ///
    /// # Safety
    ///
    /// The same as [`Matrices::form_nr_svd`] for the matrix `J` with zero rows to `max(rows, cols)` rows. `ds`
    /// must be an active system of the original. If `J` has fewer rows than columns, the original reads
    /// `cols` values of `b`, thus `b_room` must be `cols` or more.
    #[must_use]
    #[allow(clippy::too_many_arguments)]
    pub unsafe fn solve_degenerate(
        &self,
        ds: *mut ffi::dimension_system,
        j: &OriginalMatrix,
        b: &[f64],
        b_room: usize,
        x: &[f64],
        angular_resolution: f64,
        zero_tolerance: f64,
    ) -> Solved {
        let b = OriginalVector::with_capacity(b, b_room);
        let mut x = OriginalVector::new(x);
        let mut g2 = [0_u64; 64];
        // SAFETY: the system is active, thus its manager and its globals are active objects. The offsets are the
        // members that the solve and the maths adapter read.
        let solved = unsafe {
            let manager = ds.cast::<*mut u8>().read();
            let globals = manager.add(48).cast::<*mut u8>().read();
            let saved = SolveGlobals::read(globals);
            SolveGlobals {
                angular_resolution,
                zero_tolerance,
                cutoff: -1,
                maths: std::ptr::null(),
            }
            .write(globals);
            let solved = (self.degenerate)(
                &raw const *j.raw,
                &raw const *b.raw,
                &raw mut *x.raw,
                globals,
                g2.as_mut_ptr().cast(),
            );
            saved.write(globals);
            solved
        };
        Solved {
            solved: solved != 0,
            used_lapack: false,
            cholesky_failed: false,
            x: x.values(),
        }
    }

    /// Sort the values with `d3_stl::sort` over the reverse iterators of the array, as the degenerate solve does.
    ///
    /// # Safety
    ///
    /// The same as [`Matrices::matrix`].
    pub unsafe fn sort_descending(&self, values: &mut [f64]) {
        let range = values.as_mut_ptr_range();
        let (first, last) = (range.end, range.start);
        // SAFETY: `first` is the base of `rbegin` (the end of the array) and `last` the base of `rend` (its start). The
        // sort reads and writes only the values between them.
        unsafe { (self.sort)(&raw const first, &raw const last) };
    }
}
