//! Call small local functions of the original: the transform slot of a state, the option table, the root
//! numbers, the geometry type tables, and the s index.
//!
//! Some functions read a member of a larger object, for example the state in the g2 globals. The wrappers give
//! them a zero buffer with only that member, as [`crate::internal::Internals::dcm2_rand`] does. The offsets come
//! from the disassembly. Each wrapper names them.

use std::ffi::{c_int, c_void};

use dcm_types::ffi;

use crate::internal::Locator;
use crate::loader::{Error, Oracle};

/// The memory of a `DCM2_s_index_data`: the value (+0) and the case (+8).
#[repr(C)]
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct SIndexData {
    /// The value
    pub value: f64,
    /// The case: 0 to 4
    pub case: i32,
}

/// The number of 64-bit words of the zero buffers of the probes.
const BUFFER_WORDS: usize = 64;

/// The byte offset of the angular resolution in `DCM2_manager_globals`, which `singular` reads (0x96e210).
const GLOBALS_ANGULAR: usize = 96;

/// The mangled names of the probed functions.
mod names {
    /// `DCM2_g_node::set_t_status(DCM2_t_status)`
    pub const SET_T_STATUS: &str = "_ZN11DCM2_g_node12set_t_statusE13DCM2_t_status";
    /// `D3U_option_table::look(int const&, D3U_option_base**) const`
    pub const LOOK: &str = "_ZNK16D3U_option_table4lookERKiPP15D3U_option_base";
    /// `DCM2_dm_circle_half_spaces(int, DCM_half_space*, DCM_half_space*)`
    pub const CIRCLE_HALF_SPACES: &str = "_Z26DCM2_dm_circle_half_spacesiP14DCM_half_spaceS0_";
    /// `DCM2_dm_flip_circle_root(int, int)`
    pub const FLIP_CIRCLE_ROOT: &str = "_Z24DCM2_dm_flip_circle_rootii";
    /// `DCM2_dm_circle_root_tangent_outside(int)`
    pub const TANGENT_OUTSIDE: &str = "_Z35DCM2_dm_circle_root_tangent_outsidei";
    /// `DCM2_dm_is_min_dist_root(int)`
    pub const IS_MIN_DIST_ROOT: &str = "_Z24DCM2_dm_is_min_dist_rooti";
    /// `DCM2_dm_comp_is_ambiguous(int, int)`
    pub const COMP_IS_AMBIGUOUS: &str = "_Z25DCM2_dm_comp_is_ambiguousii";
    /// `DCM2_dm_change_line_line_root_alignment(int, DCM_alignment)`
    pub const CHANGE_ALIGNMENT: &str = "_Z39DCM2_dm_change_line_line_root_alignmenti13DCM_alignment";
    /// `DCM2_dm_line_half_space(int, DCM_half_space*)`
    pub const LINE_HALF_SPACE: &str = "_Z23DCM2_dm_line_half_spaceiP14DCM_half_space";
    /// `DCM2_type_to_type_bp(DCM2_geometry_type)`
    pub const TYPE_BIT: &str = "_Z20DCM2_type_to_type_bp18DCM2_geometry_type";
    /// `DCM2_gm_degrees_of_freedom(DCM2_geometry_type)`
    pub const FREEDOMS: &str = "_Z26DCM2_gm_degrees_of_freedom18DCM2_geometry_type";
    /// `DCM2_gm_rigid_body_freedoms(DCM2_geometry_type)`
    pub const RIGID_FREEDOMS: &str = "_Z27DCM2_gm_rigid_body_freedoms18DCM2_geometry_type";
    /// The constructor `DCM2_s_index_data(DCM2_s_index_case)`
    pub const S_INDEX_NEW: &str = "_ZN17DCM2_s_index_dataC1E17DCM2_s_index_case";
    /// `DCM2_s_index_data::define_from_single_double(double)`
    pub const S_INDEX_DEFINE: &str = "_ZN17DCM2_s_index_data25define_from_single_doubleEd";
    /// `DCM2_s_index_data::set_case_from_value()`
    pub const S_INDEX_SET_CASE: &str = "_ZN17DCM2_s_index_data19set_case_from_valueEv";
    /// `DCM2_s_index_data::resolvable() const`
    pub const S_INDEX_RESOLVABLE: &str = "_ZNK17DCM2_s_index_data10resolvableEv";
    /// `DCM2_s_index_data::has_value() const`
    pub const S_INDEX_HAS_VALUE: &str = "_ZNK17DCM2_s_index_data9has_valueEv";
    /// `DCM2_s_index_data::singular(DCM2_manager_globals*, bool) const`
    pub const S_INDEX_SINGULAR: &str = "_ZNK17DCM2_s_index_data8singularEP20DCM2_manager_globalsb";
    /// `DCM2_s_index_data::bad_but_allowed_threshold_localised_solve() const`
    pub const S_INDEX_BAD: &str = "_ZNK17DCM2_s_index_data41bad_but_allowed_threshold_localised_solveEv";
    /// `DCM2_s_index_data::low_s_index() const`
    pub const S_INDEX_LOW: &str = "_ZNK17DCM2_s_index_data11low_s_indexEv";
    /// `DCM2_s_index_data::combine(DCM2_manager_globals*, DCM2_s_index_data const&) const`
    pub const S_INDEX_COMBINE: &str = "_ZNK17DCM2_s_index_data7combineEP20DCM2_manager_globalsRKS_";
    /// `DCM2_s_index_data::better_than(DCM2_s_index_data const&) const`
    pub const S_INDEX_BETTER: &str = "_ZNK17DCM2_s_index_data11better_thanERKS_";
}

/// Typed pointers to small local functions of the original.
#[derive(Clone, Copy, Debug)]
pub struct Probes {
    /// [`names::SET_T_STATUS`]
    set_t_status: unsafe extern "C" fn(*mut c_void, c_int),
    /// [`names::LOOK`]
    look: unsafe extern "C" fn(*const c_void, *const c_int, *mut *const c_void) -> u8,
    /// [`names::CIRCLE_HALF_SPACES`]
    circle_half_spaces: unsafe extern "C" fn(c_int, *mut c_int, *mut c_int) -> c_int,
    /// [`names::FLIP_CIRCLE_ROOT`]
    flip_circle_root: unsafe extern "C" fn(c_int, c_int) -> c_int,
    /// [`names::TANGENT_OUTSIDE`]
    tangent_outside: unsafe extern "C" fn(c_int) -> u8,
    /// [`names::IS_MIN_DIST_ROOT`]
    is_min_dist_root: unsafe extern "C" fn(c_int) -> u8,
    /// [`names::COMP_IS_AMBIGUOUS`]
    comp_is_ambiguous: unsafe extern "C" fn(c_int, c_int) -> u8,
    /// [`names::CHANGE_ALIGNMENT`]
    change_alignment: unsafe extern "C" fn(c_int, c_int) -> c_int,
    /// [`names::LINE_HALF_SPACE`]
    line_half_space: unsafe extern "C" fn(c_int, *mut c_int) -> c_int,
    /// [`names::TYPE_BIT`]
    type_bit: unsafe extern "C" fn(c_int) -> u32,
    /// [`names::FREEDOMS`]
    freedoms: unsafe extern "C" fn(c_int) -> c_int,
    /// [`names::RIGID_FREEDOMS`]
    rigid_freedoms: unsafe extern "C" fn(c_int) -> c_int,
    /// [`names::S_INDEX_NEW`]
    s_index_new: unsafe extern "C" fn(*mut SIndexData, c_int),
    /// [`names::S_INDEX_DEFINE`]
    s_index_define: unsafe extern "C" fn(*mut SIndexData, f64),
    /// [`names::S_INDEX_SET_CASE`]
    s_index_set_case: unsafe extern "C" fn(*mut SIndexData),
    /// [`names::S_INDEX_RESOLVABLE`]
    s_index_resolvable: unsafe extern "C" fn(*const SIndexData) -> u8,
    /// [`names::S_INDEX_HAS_VALUE`]
    s_index_has_value: unsafe extern "C" fn(*const SIndexData) -> u8,
    /// [`names::S_INDEX_SINGULAR`]
    s_index_singular: unsafe extern "C" fn(*const SIndexData, *const c_void, bool) -> u8,
    /// [`names::S_INDEX_BAD`]
    s_index_bad: unsafe extern "C" fn(*const SIndexData) -> u8,
    /// [`names::S_INDEX_LOW`]
    s_index_low: unsafe extern "C" fn(*const SIndexData) -> u8,
    /// [`names::S_INDEX_COMBINE`], with the result memory first
    s_index_combine:
        unsafe extern "C" fn(*mut SIndexData, *const SIndexData, *const c_void, *const SIndexData) -> *mut SIndexData,
    /// [`names::S_INDEX_BETTER`]
    s_index_better: unsafe extern "C" fn(*const SIndexData, *const SIndexData) -> u8,
}

impl Probes {
    /// Find the probed functions in the `.symtab` of the original.
    ///
    /// # Errors
    ///
    /// If a symbol is missing, or if the `.symtab` does not agree with the loaded code.
    pub fn load(oracle: &Oracle) -> Result<Self, Error> {
        let l = Locator::get(oracle)?;
        // SAFETY (each field): the signature of each field comes from the disassembly of the function, and the
        // mangled name agrees with it.
        unsafe {
            Ok(Self {
                set_t_status: l.function(names::SET_T_STATUS)?,
                look: l.function(names::LOOK)?,
                circle_half_spaces: l.function(names::CIRCLE_HALF_SPACES)?,
                flip_circle_root: l.function(names::FLIP_CIRCLE_ROOT)?,
                tangent_outside: l.function(names::TANGENT_OUTSIDE)?,
                is_min_dist_root: l.function(names::IS_MIN_DIST_ROOT)?,
                comp_is_ambiguous: l.function(names::COMP_IS_AMBIGUOUS)?,
                change_alignment: l.function(names::CHANGE_ALIGNMENT)?,
                line_half_space: l.function(names::LINE_HALF_SPACE)?,
                type_bit: l.function(names::TYPE_BIT)?,
                freedoms: l.function(names::FREEDOMS)?,
                rigid_freedoms: l.function(names::RIGID_FREEDOMS)?,
                s_index_new: l.function(names::S_INDEX_NEW)?,
                s_index_define: l.function(names::S_INDEX_DEFINE)?,
                s_index_set_case: l.function(names::S_INDEX_SET_CASE)?,
                s_index_resolvable: l.function(names::S_INDEX_RESOLVABLE)?,
                s_index_has_value: l.function(names::S_INDEX_HAS_VALUE)?,
                s_index_singular: l.function(names::S_INDEX_SINGULAR)?,
                s_index_bad: l.function(names::S_INDEX_BAD)?,
                s_index_low: l.function(names::S_INDEX_LOW)?,
                s_index_combine: l.function(names::S_INDEX_COMBINE)?,
                s_index_better: l.function(names::S_INDEX_BETTER)?,
            })
        }
    }

    /// Return the transform slot S(state) of the code at 0x5f54fd, through `DCM2_g_node::set_t_status`.
    ///
    /// The function reads the state at g2 globals +0 through two pointers (g node +56, then global data +256),
    /// and it writes its argument to the dword at g node +216 + 4·S. The wrapper gives it a zero node and
    /// finds the changed dword. The result is `None` if no dword in +216 to +236 changed.
    ///
    /// # Safety
    ///
    /// The `.symtab` must agree with the loaded code (refer to [`Locator::get`]).
    #[must_use]
    pub unsafe fn transform_slot(&self, state: i32) -> Option<usize> {
        /// The value that the function writes, which the zero buffer does not contain
        const MARK: c_int = 0x5a5a;
        let g2 = [state, 0, 0, 0];
        let mut data = [0_usize; BUFFER_WORDS];
        data[256 / 8] = g2.as_ptr().addr();
        let mut node = [0_u64; BUFFER_WORDS];
        node[56 / 8] = data.as_ptr().addr() as u64;
        // SAFETY: the function reads two pointers in the buffers, which point to active buffers, and it writes one
        // dword in +216 to +236 of the node buffer, which has 512 bytes.
        unsafe { (self.set_t_status)(node.as_mut_ptr().cast(), MARK) };
        (0..6).position(|k| {
            let offset = 216 + 4 * k;
            let word = node[offset / 8];
            // The low dword of a little-endian word comes first.
            let dword = if offset % 8 == 0 {
                word & 0xffff_ffff
            } else {
                word >> 32
            };
            dword == MARK as u64
        })
    }

    /// Return the raw value (the dword at +16 of the option object) of the key `key` in an active system.
    ///
    /// The path is: the system (8 bytes) → the manager → the globals (+48) → the option object (+120) → the
    /// table (+8), then `D3U_option_table::look`. The result is `None` for a key that the table does not have.
    ///
    /// # Safety
    ///
    /// The same as [`Probes::transform_slot`], and `ds` must be an active system of the original.
    #[must_use]
    pub unsafe fn option_raw(&self, ds: *mut ffi::dimension_system, key: i32) -> Option<i32> {
        // SAFETY: each pointer is a member of an active object of the original (the offsets of the notes, sections 19,
        // 20, and 84, and of `set_option2` at 0x966f30).
        unsafe {
            let manager = ds.cast::<*const u8>().read();
            let globals = manager.add(48).cast::<*const u8>().read();
            let options = globals.add(120).cast::<*const u8>().read();
            let table = options.add(8).cast::<c_void>();
            let mut base: *const c_void = std::ptr::null();
            if (self.look)(table, &raw const key, &raw mut base) == 0 || base.is_null() {
                return None;
            }
            Some(base.cast::<u8>().add(16).cast::<i32>().read())
        }
    }

    /// `DCM2_dm_circle_half_spaces(root, h1, h2)` (0x2b6080): h1, h2, and the return value.
    ///
    /// # Safety
    ///
    /// The same as [`Probes::transform_slot`].
    #[must_use]
    pub unsafe fn circle_half_spaces(&self, root: i32) -> (i32, i32, i32) {
        let (mut h1, mut h2) = (-1, -1);
        // SAFETY: the function writes one int through each pointer.
        let result = unsafe { (self.circle_half_spaces)(root, &raw mut h1, &raw mut h2) };
        (h1, h2, result)
    }

    /// `DCM2_dm_flip_circle_root(root, k)` (0x2b6b40).
    ///
    /// # Safety
    ///
    /// The same as [`Probes::transform_slot`].
    #[must_use]
    pub unsafe fn flip_circle_root(&self, root: i32, k: i32) -> i32 {
        // SAFETY: the function reads only its arguments.
        unsafe { (self.flip_circle_root)(root, k) }
    }

    /// `DCM2_dm_circle_root_tangent_outside(root)` (0x2b6e20).
    ///
    /// # Safety
    ///
    /// The same as [`Probes::transform_slot`].
    #[must_use]
    pub unsafe fn tangent_outside(&self, root: i32) -> bool {
        // SAFETY: the function reads only its argument and a jump table of the library.
        unsafe { (self.tangent_outside)(root) != 0 }
    }

    /// `DCM2_dm_is_min_dist_root(root)` (0x2b5f50).
    ///
    /// # Safety
    ///
    /// The same as [`Probes::transform_slot`].
    #[must_use]
    pub unsafe fn is_min_dist_root(&self, root: i32) -> bool {
        // SAFETY: the function reads only its argument.
        unsafe { (self.is_min_dist_root)(root) != 0 }
    }

    /// `DCM2_dm_comp_is_ambiguous(root, k)` (0x2b66b0). The function sets only `al`.
    ///
    /// # Safety
    ///
    /// The same as [`Probes::transform_slot`].
    #[must_use]
    pub unsafe fn comp_is_ambiguous(&self, root: i32, k: i32) -> bool {
        // SAFETY: the function reads only its arguments.
        unsafe { (self.comp_is_ambiguous)(root, k) != 0 }
    }

    /// `DCM2_dm_change_line_line_root_alignment(root, alignment)` (0x38cae0).
    ///
    /// # Safety
    ///
    /// The same as [`Probes::transform_slot`].
    #[must_use]
    pub unsafe fn change_alignment(&self, root: i32, alignment: i32) -> i32 {
        // SAFETY: the function reads only its arguments.
        unsafe { (self.change_alignment)(root, alignment) }
    }

    /// `DCM2_dm_line_half_space(root, h)` (0x2b6100): h and the return value.
    ///
    /// # Safety
    ///
    /// The same as [`Probes::transform_slot`].
    #[must_use]
    pub unsafe fn line_half_space(&self, root: i32) -> (i32, i32) {
        let mut h = -1;
        // SAFETY: the function writes one int through the pointer.
        let result = unsafe { (self.line_half_space)(root, &raw mut h) };
        (h, result)
    }

    /// `DCM2_type_to_type_bp`, `DCM2_gm_degrees_of_freedom`, and `DCM2_gm_rigid_body_freedoms` of a type.
    ///
    /// # Safety
    ///
    /// The same as [`Probes::transform_slot`].
    #[must_use]
    pub unsafe fn type_tables(&self, kind: i32) -> (u32, i32, i32) {
        // SAFETY: the three functions read only their argument and their tables.
        unsafe {
            (
                (self.type_bit)(kind),
                (self.freedoms)(kind),
                (self.rigid_freedoms)(kind),
            )
        }
    }

    /// The constructor of `DCM2_s_index_data` with a case.
    ///
    /// # Safety
    ///
    /// The same as [`Probes::transform_slot`].
    #[must_use]
    pub unsafe fn s_index_new(&self, case: i32) -> SIndexData {
        let mut s = SIndexData {
            value: f64::NAN,
            case: -1,
        };
        // SAFETY: the constructor writes the two members.
        unsafe { (self.s_index_new)(&raw mut s, case) };
        s
    }

    /// `define_from_single_double(value)` on `s`.
    ///
    /// # Safety
    ///
    /// The same as [`Probes::transform_slot`].
    pub unsafe fn s_index_define(&self, s: &mut SIndexData, value: f64) {
        // SAFETY: the method writes the two members.
        unsafe { (self.s_index_define)(s, value) };
    }

    /// `set_case_from_value()` on `s`.
    ///
    /// # Safety
    ///
    /// The same as [`Probes::transform_slot`].
    pub unsafe fn s_index_set_case(&self, s: &mut SIndexData) {
        // SAFETY: the method reads the value and writes the case.
        unsafe { (self.s_index_set_case)(s) };
    }

    /// The predicates of `s`: `resolvable`, `has_value`, `singular` (with the angular resolution and `foa`),
    /// `bad_but_allowed_threshold_localised_solve`, and `low_s_index`.
    ///
    /// # Safety
    ///
    /// The same as [`Probes::transform_slot`].
    #[must_use]
    pub unsafe fn s_index_predicates(&self, s: &SIndexData, angular: f64, foa: bool) -> [bool; 5] {
        let mut globals = [0.0_f64; BUFFER_WORDS];
        globals[GLOBALS_ANGULAR / 8] = angular;
        // SAFETY: the methods read the two members, and `singular` reads the double at +96 of the globals buffer.
        unsafe {
            [
                (self.s_index_resolvable)(s) != 0,
                (self.s_index_has_value)(s) != 0,
                (self.s_index_singular)(s, globals.as_ptr().cast(), foa) != 0,
                (self.s_index_bad)(s) != 0,
                (self.s_index_low)(s) != 0,
            ]
        }
    }

    /// `combine(globals, other)` with the angular resolution in the globals.
    ///
    /// # Safety
    ///
    /// The same as [`Probes::transform_slot`].
    #[must_use]
    pub unsafe fn s_index_combine(&self, s: &SIndexData, angular: f64, other: &SIndexData) -> SIndexData {
        let mut globals = [0.0_f64; BUFFER_WORDS];
        globals[GLOBALS_ANGULAR / 8] = angular;
        let mut result = SIndexData {
            value: f64::NAN,
            case: -1,
        };
        // SAFETY: the method writes the result memory, reads the two indices, and reads the globals buffer.
        unsafe { (self.s_index_combine)(&raw mut result, s, globals.as_ptr().cast(), other) };
        result
    }

    /// `better_than(other)`.
    ///
    /// # Safety
    ///
    /// The same as [`Probes::transform_slot`].
    #[must_use]
    pub unsafe fn s_index_better(&self, s: &SIndexData, other: &SIndexData) -> bool {
        // SAFETY: the method reads the two indices.
        unsafe { (self.s_index_better)(s, other) != 0 }
    }
}
