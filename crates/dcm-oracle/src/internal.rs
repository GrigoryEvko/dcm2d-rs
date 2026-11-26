//! Call local functions of the original library for differential tests.
//!
//! Most functions of the original are local symbols: the `.symtab` has them, but `dlsym` does not
//! find them. [`Internals::load`] reads the `.symtab` of the loaded file, and adds the load address
//! from `dladdr`. It validates this sum with the exported `DCM_add_g` and with one exported method of
//! the random generator.
//!
//! The signatures come from the disassembly (`linux-78.3.0/disasm`):
//!
//! - A C++ method gets `this` in `rdi`. A `D3U_vec2 const&`, a `D3U_dir2 const&`, and a
//!   `D3U_resolution const&` are pointers. Thus no structure goes by value.
//! - `D3U_vec2` and `D3U_dir2` are two `double` values (x at byte 0, y at byte 8). `D3U_resolution` is
//!   four `double` values: linear, angular, and their squares (bytes 16 and 24).
//! - The predicates set only `al` (`setcc`). Thus they return `bool`.
//! - `random_generator` is three 64-bit words (24 bytes).
//!
//! The wrappers use plain arrays, because the types of `d3u` do not have the C layout.

use std::ffi::{c_int, c_uint, c_void};

use crate::elf::Symbols;
use crate::loader::{Error, Oracle};

/// The byte offset of the random generator in `DCM2_manager_globals` (`DCM2_rand` adds 0x138).
pub const GENERATOR_OFFSET: usize = 312;
/// The number of 64-bit words of the zero buffer that [`Internals::dcm2_rand`] gives to `DCM2_rand` in
/// place of the globals.
const GLOBALS_WORDS: usize = GENERATOR_OFFSET / 8 + 3;

/// The state of `DCubed::dcm2::common::v1::random_generator`: three 64-bit words.
pub type GeneratorState = [u64; 3];

/// The mangled names of the wrapped functions.
mod names {
    /// `D3U_vec2::operator%(D3U_vec2 const&) const`
    pub const DOT: &str = "_ZNK8D3U_vec2rmERKS_";
    /// `D3U_vec2::operator*(D3U_vec2 const&) const`
    pub const CROSS: &str = "_ZNK8D3U_vec2mlERKS_";
    /// `D3U_vec2::length() const`
    pub const LENGTH: &str = "_ZNK8D3U_vec26lengthEv";
    /// `D3U_vec2::length_squared() const`
    pub const LENGTH_SQUARED: &str = "_ZNK8D3U_vec214length_squaredEv";
    /// `D3U_vec2::length_sqrd() const`
    pub const LENGTH_SQRD: &str = "_ZNK8D3U_vec211length_sqrdEv";
    /// `D3U_vec2::argument() const`
    pub const ARGUMENT: &str = "_ZNK8D3U_vec28argumentEv";
    /// `D3U_vec2::zero_length(D3U_resolution const&) const`
    pub const ZERO_LENGTH: &str = "_ZNK8D3U_vec211zero_lengthERK14D3U_resolution";
    /// `D3U_dir2::is_parallel(D3U_dir2 const&, D3U_resolution const&, bool) const`
    pub const IS_PARALLEL: &str = "_ZNK8D3U_dir211is_parallelERKS_RK14D3U_resolutionb";
    /// `D3U_dir2::is_normal(D3U_dir2 const&, D3U_resolution const&) const`
    pub const IS_NORMAL: &str = "_ZNK8D3U_dir29is_normalERKS_RK14D3U_resolution";
    /// `DCM2_dm_circle_signs(int, int*, int*, int*)`
    pub const CIRCLE_SIGNS: &str = "_Z20DCM2_dm_circle_signsiPiS_S_";
    /// `DCM2_dm_build_circle_root(bool, int, int, int)`
    pub const BUILD_CIRCLE_ROOT: &str = "_Z25DCM2_dm_build_circle_rootbiii";
    /// `DCM2_dm_line_line_roots(int, int*, int*)`
    pub const LINE_LINE_ROOTS: &str = "_Z23DCM2_dm_line_line_rootsiPiS_";
    /// The constructor `random_generator::random_generator(unsigned int)`
    pub const GENERATOR_NEW: &str = "_ZN6DCubed4dcm26common2v116random_generatorC1Ej";
    /// `random_generator::set_seed(unsigned int)`
    pub const SET_SEED: &str = "_ZN6DCubed4dcm26common2v116random_generator8set_seedEj";
    /// `random_generator::random_int64()`
    pub const RANDOM_INT64: &str = "_ZN6DCubed4dcm26common2v116random_generator12random_int64Ev";
    /// `random_generator::random_int32()`
    pub const RANDOM_INT32: &str = "_ZN6DCubed4dcm26common2v116random_generator12random_int32Ev";
    /// `random_generator::random_double()`
    pub const RANDOM_DOUBLE: &str = "_ZN6DCubed4dcm26common2v116random_generator13random_doubleEv";
    /// `DCM2_rand(int, DCM2_manager_globals*)`
    pub const DCM2_RAND: &str = "_Z9DCM2_randiP20DCM2_manager_globals";
}

/// A pointer to a `D3U_vec2` or a `D3U_dir2`: two `double` values.
type Vec2Ptr = *const [f64; 2];
/// A pointer to a `D3U_resolution`: linear, angular, linear², and angular².
type ResolutionPtr = *const [f64; 4];

/// Typed pointers to local functions of the original library.
#[derive(Clone, Copy, Debug)]
pub struct Internals {
    /// [`names::DOT`]
    dot: unsafe extern "C" fn(Vec2Ptr, Vec2Ptr) -> f64,
    /// [`names::CROSS`]
    cross: unsafe extern "C" fn(Vec2Ptr, Vec2Ptr) -> f64,
    /// [`names::LENGTH`]
    length: unsafe extern "C" fn(Vec2Ptr) -> f64,
    /// [`names::LENGTH_SQUARED`]
    length_squared: unsafe extern "C" fn(Vec2Ptr) -> f64,
    /// [`names::LENGTH_SQRD`]
    length_sqrd: unsafe extern "C" fn(Vec2Ptr) -> f64,
    /// [`names::ARGUMENT`]
    argument: unsafe extern "C" fn(Vec2Ptr) -> f64,
    /// [`names::ZERO_LENGTH`]
    zero_length: unsafe extern "C" fn(Vec2Ptr, ResolutionPtr) -> bool,
    /// [`names::IS_PARALLEL`]
    is_parallel: unsafe extern "C" fn(Vec2Ptr, Vec2Ptr, ResolutionPtr, bool) -> bool,
    /// [`names::IS_NORMAL`]
    is_normal: unsafe extern "C" fn(Vec2Ptr, Vec2Ptr, ResolutionPtr) -> bool,
    /// [`names::CIRCLE_SIGNS`]
    circle_signs: unsafe extern "C" fn(c_int, *mut c_int, *mut c_int, *mut c_int),
    /// [`names::BUILD_CIRCLE_ROOT`]
    build_circle_root: unsafe extern "C" fn(bool, c_int, c_int, c_int) -> c_int,
    /// [`names::LINE_LINE_ROOTS`]
    line_line_roots: unsafe extern "C" fn(c_int, *mut c_int, *mut c_int),
    /// [`names::GENERATOR_NEW`]
    generator_new: unsafe extern "C" fn(*mut GeneratorState, c_uint),
    /// [`names::SET_SEED`]
    set_seed: unsafe extern "C" fn(*mut GeneratorState, c_uint),
    /// [`names::RANDOM_INT64`]
    random_int64: unsafe extern "C" fn(*mut GeneratorState) -> u64,
    /// [`names::RANDOM_INT32`]
    random_int32: unsafe extern "C" fn(*mut GeneratorState) -> u32,
    /// [`names::RANDOM_DOUBLE`]
    random_double: unsafe extern "C" fn(*mut GeneratorState) -> f64,
    /// [`names::DCM2_RAND`]
    dcm2_rand: unsafe extern "C" fn(c_int, *mut c_void) -> c_int,
}

/// The addresses of the local symbols of the loaded original: the `.symtab` values plus the load address.
#[derive(Debug)]
pub struct Locator {
    /// The `.symtab` of the original file
    symbols: Symbols,
    /// The load address of the original
    base: usize,
}

impl Locator {
    /// Return the locator of the process. The first call reads the `.symtab` and validates the addresses.
    ///
    /// # Errors
    ///
    /// If the function cannot read the file, if a validation symbol is missing, or if the `.symtab` does not
    /// agree with the loaded code.
    pub fn get(oracle: &Oracle) -> Result<&'static Self, Error> {
        static LOCATOR: std::sync::OnceLock<Result<Locator, Error>> = std::sync::OnceLock::new();
        LOCATOR
            .get_or_init(|| Self::load(oracle))
            .as_ref()
            .map_err(Clone::clone)
    }

    /// Read the `.symtab`, and compare two exported symbols with `dlsym`.
    fn load(oracle: &Oracle) -> Result<Self, Error> {
        let locator = Self {
            symbols: Symbols::read(&oracle.paths().library)?,
            base: oracle.base(),
        };
        for (exported, c_name) in [
            ("DCM_add_g", c"DCM_add_g"),
            (
                names::RANDOM_INT64,
                c"_ZN6DCubed4dcm26common2v116random_generator12random_int64Ev",
            ),
        ] {
            let found = oracle.library().symbol(c_name)?.as_ptr().addr();
            let computed = locator.address(exported)?;
            if found != computed {
                return Err(Error::new(format!(
                    "the .symtab gives {computed:#x} for {exported}, but dlsym gives {found:#x}. The file at {} \
                     is not the loaded library. Restart the test program",
                    oracle.paths().library.display()
                )));
            }
        }
        Ok(locator)
    }

    /// Return the address of the symbol `name` in the loaded original.
    ///
    /// # Errors
    ///
    /// If the `.symtab` has no symbol `name`, or two symbols `name` with different values.
    pub fn address(&self, name: &str) -> Result<usize, Error> {
        let value = usize::try_from(self.symbols.value(name)?)
            .map_err(|_| Error::new(format!("the value of {name} is not an address")))?;
        Ok(self.base + value)
    }

    /// Return the address of the file offset `offset`: the load address plus the offset.
    #[must_use]
    pub const fn at(&self, offset: usize) -> usize {
        self.base + offset
    }

    /// Return the function `name` as a pointer of the type `F`.
    ///
    /// # Safety
    ///
    /// `F` must be a function pointer type with the signature of the function `name` in the original.
    ///
    /// # Errors
    ///
    /// If the `.symtab` has no symbol `name`, or two symbols `name` with different values.
    pub unsafe fn function<F: Copy>(&self, name: &str) -> Result<F, Error> {
        let address = self.address(name)?;
        // SAFETY: the address is the entry of `name` in the loaded original, which stays loaded until the process
        // stops. The caller guarantees the signature.
        Ok(unsafe { function(address) })
    }
}

/// Convert an address to a function pointer of the type `F`.
///
/// # Safety
///
/// `address` must be the entry of a function with the signature `F`, and the code must stay loaded.
pub(crate) unsafe fn function<F: Copy>(address: usize) -> F {
    assert_eq!(size_of::<F>(), size_of::<usize>(), "F must be a function pointer type");
    // SAFETY: `F` is a function pointer type of the size of an address, and the caller guarantees the entry.
    unsafe { std::mem::transmute_copy::<usize, F>(&address) }
}

impl Internals {
    /// Find the wrapped functions in the `.symtab` of the original, and validate the addresses.
    ///
    /// # Errors
    ///
    /// If the function cannot read the file, if a symbol is missing or occurs two times with different values,
    /// or if the `.symtab` does not agree with the loaded code.
    pub fn load(oracle: &Oracle) -> Result<Self, Error> {
        let l = Locator::get(oracle)?;
        // SAFETY (each field): the signature of each field comes from the disassembly (refer to the module
        // notes), and the mangled name agrees with it.
        unsafe {
            Ok(Self {
                dot: l.function(names::DOT)?,
                cross: l.function(names::CROSS)?,
                length: l.function(names::LENGTH)?,
                length_squared: l.function(names::LENGTH_SQUARED)?,
                length_sqrd: l.function(names::LENGTH_SQRD)?,
                argument: l.function(names::ARGUMENT)?,
                zero_length: l.function(names::ZERO_LENGTH)?,
                is_parallel: l.function(names::IS_PARALLEL)?,
                is_normal: l.function(names::IS_NORMAL)?,
                circle_signs: l.function(names::CIRCLE_SIGNS)?,
                build_circle_root: l.function(names::BUILD_CIRCLE_ROOT)?,
                line_line_roots: l.function(names::LINE_LINE_ROOTS)?,
                generator_new: l.function(names::GENERATOR_NEW)?,
                set_seed: l.function(names::SET_SEED)?,
                random_int64: l.function(names::RANDOM_INT64)?,
                random_int32: l.function(names::RANDOM_INT32)?,
                random_double: l.function(names::RANDOM_DOUBLE)?,
                dcm2_rand: l.function(names::DCM2_RAND)?,
            })
        }
    }

    /// `D3U_vec2::operator%(D3U_vec2 const&)` (0xb5f160): the scalar product `a.x b.x + a.y b.y`.
    ///
    /// # Safety
    ///
    /// The file of the original must not change after the load, because the `.symtab` must agree with
    /// the loaded code. [`Internals::load`] validates this with two symbols.
    #[must_use]
    pub unsafe fn vec2_dot(&self, a: [f64; 2], b: [f64; 2]) -> f64 {
        // SAFETY: the function reads two values from each pointer. The caller guarantees the address.
        unsafe { (self.dot)(&raw const a, &raw const b) }
    }

    /// `D3U_vec2::operator*(D3U_vec2 const&)` (0xb5f1a0): the cross product `a.x b.y - a.y b.x`.
    ///
    /// # Safety
    ///
    /// The same as [`Internals::vec2_dot`].
    #[must_use]
    pub unsafe fn vec2_cross(&self, a: [f64; 2], b: [f64; 2]) -> f64 {
        // SAFETY: the function reads two values from each pointer. The caller guarantees the address.
        unsafe { (self.cross)(&raw const a, &raw const b) }
    }

    /// `D3U_vec2::length()` (0xb5f680).
    ///
    /// # Safety
    ///
    /// The same as [`Internals::vec2_dot`].
    #[must_use]
    pub unsafe fn vec2_length(&self, a: [f64; 2]) -> f64 {
        // SAFETY: the function reads two values. The caller guarantees the address.
        unsafe { (self.length)(&raw const a) }
    }

    /// `D3U_vec2::length_squared()` (0xb5f020).
    ///
    /// # Safety
    ///
    /// The same as [`Internals::vec2_dot`].
    #[must_use]
    pub unsafe fn vec2_length_squared(&self, a: [f64; 2]) -> f64 {
        // SAFETY: the function reads two values. The caller guarantees the address.
        unsafe { (self.length_squared)(&raw const a) }
    }

    /// `D3U_vec2::length_sqrd()` (0xb5f040), a second function for the square of the length.
    ///
    /// # Safety
    ///
    /// The same as [`Internals::vec2_dot`].
    #[must_use]
    pub unsafe fn vec2_length_sqrd(&self, a: [f64; 2]) -> f64 {
        // SAFETY: the function reads two values. The caller guarantees the address.
        unsafe { (self.length_sqrd)(&raw const a) }
    }

    /// `D3U_vec2::argument()` (0xb5f060). It calls `atan2` through the GOT of the original. Thus the
    /// result depends on the maths library that the loader binds (refer to [`crate::MathsBinding`]).
    ///
    /// # Safety
    ///
    /// The same as [`Internals::vec2_dot`].
    #[must_use]
    pub unsafe fn vec2_argument(&self, a: [f64; 2]) -> f64 {
        // SAFETY: the function reads two values. The caller guarantees the address.
        unsafe { (self.argument)(&raw const a) }
    }

    /// `D3U_vec2::zero_length(D3U_resolution const&)` (0xb5f350). `resolution` is linear, angular,
    /// linear², and angular². The function reads only linear² (byte 16).
    ///
    /// # Safety
    ///
    /// The same as [`Internals::vec2_dot`].
    #[must_use]
    pub unsafe fn vec2_zero_length(&self, a: [f64; 2], resolution: [f64; 4]) -> bool {
        // SAFETY: the function reads two and four values. The caller guarantees the address.
        unsafe { (self.zero_length)(&raw const a, &raw const resolution) }
    }

    /// `D3U_dir2::is_parallel(D3U_dir2 const&, D3U_resolution const&, bool)` (0xb5b7a0). The function reads
    /// angular² (byte 24) when `strict` is false.
    ///
    /// # Safety
    ///
    /// The same as [`Internals::vec2_dot`].
    #[must_use]
    pub unsafe fn dir2_is_parallel(&self, a: [f64; 2], b: [f64; 2], resolution: [f64; 4], strict: bool) -> bool {
        // SAFETY: the function reads two, two, and four values. The caller guarantees the address.
        unsafe { (self.is_parallel)(&raw const a, &raw const b, &raw const resolution, strict) }
    }

    /// `D3U_dir2::is_normal(D3U_dir2 const&, D3U_resolution const&)` (0xb5b720). The function reads angular².
    ///
    /// # Safety
    ///
    /// The same as [`Internals::vec2_dot`].
    #[must_use]
    pub unsafe fn dir2_is_normal(&self, a: [f64; 2], b: [f64; 2], resolution: [f64; 4]) -> bool {
        // SAFETY: the function reads two, two, and four values. The caller guarantees the address.
        unsafe { (self.is_normal)(&raw const a, &raw const b, &raw const resolution) }
    }

    /// `DCM2_dm_circle_signs(int, int*, int*, int*)` (0x2b5f60): the three signs of a circle root number.
    ///
    /// # Safety
    ///
    /// The same as [`Internals::vec2_dot`].
    #[must_use]
    pub unsafe fn dm_circle_signs(&self, root: i32) -> [i32; 3] {
        let mut signs = [0; 3];
        let [a, b, c] = signs.each_mut().map(std::ptr::from_mut);
        // SAFETY: the function writes one int through each pointer. The caller guarantees the address.
        unsafe { (self.circle_signs)(root, a, b, c) };
        signs
    }

    /// `DCM2_dm_build_circle_root(bool, int, int, int)` (0x2b6b00): the root number of three signs.
    ///
    /// # Safety
    ///
    /// The same as [`Internals::vec2_dot`].
    #[must_use]
    pub unsafe fn dm_build_circle_root(&self, flag: bool, signs: [i32; 3]) -> i32 {
        // SAFETY: the function reads only its arguments and a table of the library. The caller guarantees the address.
        unsafe { (self.build_circle_root)(flag, signs[0], signs[1], signs[2]) }
    }

    /// `DCM2_dm_line_line_roots(int, int*, int*)` (0x38cac0): the two bits of a line-line root number.
    ///
    /// `DCM2_dm_line_line_root(DCM2_geometry*, DCM2_geometry*)` (0x38ca10) is different: it makes virtual
    /// calls on two active geometry objects, thus this module does not wrap it.
    ///
    /// # Safety
    ///
    /// The same as [`Internals::vec2_dot`].
    #[must_use]
    pub unsafe fn dm_line_line_roots(&self, root: i32) -> [i32; 2] {
        let mut bits = [-1; 2];
        let [a, b] = bits.each_mut().map(std::ptr::from_mut);
        // SAFETY: the function writes one int through each pointer. The caller guarantees the address.
        unsafe { (self.line_line_roots)(root, a, b) };
        bits
    }

    /// The constructor `random_generator(unsigned int)` (0xb68e30): a generator with a seed.
    ///
    /// # Safety
    ///
    /// The same as [`Internals::vec2_dot`].
    #[must_use]
    pub unsafe fn generator_new(&self, seed: u32) -> GeneratorState {
        let mut state = [0; 3];
        // SAFETY: the constructor writes the 24 bytes of the generator. The caller guarantees the address.
        unsafe { (self.generator_new)(&raw mut state, seed) };
        state
    }

    /// `random_generator::set_seed(unsigned int)` (0xb68de0).
    ///
    /// # Safety
    ///
    /// The same as [`Internals::vec2_dot`].
    pub unsafe fn set_seed(&self, state: &mut GeneratorState, seed: u32) {
        // SAFETY: the method reads and writes the 24 bytes of the generator. The caller guarantees the address.
        unsafe { (self.set_seed)(state, seed) };
    }

    /// `random_generator::random_int64()` (0xb68d50).
    ///
    /// # Safety
    ///
    /// The same as [`Internals::vec2_dot`].
    pub unsafe fn random_int64(&self, state: &mut GeneratorState) -> u64 {
        // SAFETY: the method reads and writes the 24 bytes of the generator. The caller guarantees the address.
        unsafe { (self.random_int64)(state) }
    }

    /// `random_generator::random_int32()` (0xb68e50): the low 32 bits of `random_int64`.
    ///
    /// # Safety
    ///
    /// The same as [`Internals::vec2_dot`].
    pub unsafe fn random_int32(&self, state: &mut GeneratorState) -> u32 {
        // SAFETY: the method reads and writes the 24 bytes of the generator. The caller guarantees the address.
        unsafe { (self.random_int32)(state) }
    }

    /// `random_generator::random_double()` (0xb68e60).
    ///
    /// # Safety
    ///
    /// The same as [`Internals::vec2_dot`].
    pub unsafe fn random_double(&self, state: &mut GeneratorState) -> f64 {
        // SAFETY: the method reads and writes the 24 bytes of the generator. The caller guarantees the address.
        unsafe { (self.random_double)(state) }
    }

    /// `DCM2_rand(int, DCM2_manager_globals*)` (0x730b70) on a generator state.
    ///
    /// The function reads only the generator at byte [`GENERATOR_OFFSET`] of the globals. Thus the wrapper
    /// gives it a zero buffer with `state` at that offset, and copies the new state back.
    ///
    /// # Safety
    ///
    /// The same as [`Internals::vec2_dot`]. Also, `n` must not be 0: the function divides by `n` with
    /// `idiv`, and a zero divisor stops the process with `SIGFPE`.
    pub unsafe fn dcm2_rand(&self, n: i32, state: &mut GeneratorState) -> i32 {
        let mut globals = [0_u64; GLOBALS_WORDS];
        let slot = GENERATOR_OFFSET / 8..GLOBALS_WORDS;
        globals[slot.clone()].copy_from_slice(state);
        // SAFETY: the function uses only the generator at byte 312 of the buffer, which has 336 bytes.
        // The caller guarantees the address and a divisor that is not zero.
        let result = unsafe { (self.dcm2_rand)(n, globals.as_mut_ptr().cast()) };
        state.copy_from_slice(&globals[slot]);
        result
    }
}
