//! The C functions of the auto-constrain: `DCM_autoconstrain` and `DCM_autoconstrain2`.
//!
//! Each function is a thunk of the original (0x39b320 and 0x39b330) to `dimension_system::autoconstrain` (0x3b4360 and
//! 0x3b4de0), which writes the journal lines and calls the manager. Refer to the module `autoconstrain` of the core.
//! A list with a count of 0 or less, or with a null array, is an empty list. Each entry of a list is read with no
//! check in the original, thus a null or a dead g node stops the process.

use core::ffi::c_int;

use dcm_core::model::arena::Id;
use dcm_core::system::System;
use dcm_core::system::autoconstrain::AutoconRequest;
use dcm_core::system::nodes::GNode;
use dcm_types::enums::AutoconResult;
use dcm_types::ffi;

use crate::edit::g_node;
use crate::frustum::CApp;
use crate::system::with_system;

/// The value of `DCM_AUTOCON_VERSION_2`.
const VERSION_2: c_int = 1;

/// The value of `DCM_AUTOCON_CHECK_MOVEMENT_LEVEL_1`.
const CHECK_MOVEMENT_LEVEL_1: c_int = 1;

/// The second mask of `DCM_AUTOCON_VERSION_1` and of `DCM_autoconstrain`, and the maximum of the second mask of
/// `DCM_AUTOCON_VERSION_2` (the constant at 0xb8ef60).
const MASK2_MAXIMUM: u32 = 63;

/// One list of `DCM_autocon_options` and its count: 16 bytes with the padding.
#[repr(C)]
struct ListField {
    /// The array of g nodes, or null
    nodes: *mut *mut ffi::g_node,
    /// The number of g nodes
    count: c_int,
}

/// The C struct `DCM_autocon_options`: 152 bytes, with the offsets that `dimension_system::autoconstrain` (0x3b4de0)
/// reads.
#[repr(C)]
struct AutoconOptions {
    /// The `DCM_autocon_version` (offset 0)
    version: c_int,
    /// The linear tolerance (offset 8)
    linear: f64,
    /// The angular tolerance (offset 16)
    angular: f64,
    /// The mask of the types (offset 24)
    mask: c_int,
    /// The second mask, which `DCM_AUTOCON_VERSION_2` reads (offset 28)
    mask2: c_int,
    /// The first five lists and their counts (offsets 32 thru 104)
    lists: [ListField; 5],
    /// The sixth list (offset 112)
    last: *mut *mut ffi::g_node,
    /// The count of the sixth list (offset 120)
    last_count: c_int,
    /// The `DCM_solving_mode` (offset 124)
    mode: c_int,
    /// The `DCM_autocon_check_movement` (offset 128)
    check: c_int,
    /// The linear and the angular tolerance of the movement check (offsets 136 and 144)
    movement: [f64; 2],
}

/// The result of a call on a failed system.
fn failed() -> ffi::DCM_autocon_result {
    ffi::DCM_autocon_result::from(AutoconResult::Succeeded)
}

/// Return the core nodes of a C list: an empty list for a count of 0 or less or a null array, as
/// `DCM2_idimension_system::autoconstrain` (0x2a22d0). O(n).
///
/// # Safety
///
/// For a positive count, `nodes` must be null or point to `count` readable pointers.
unsafe fn list(system: &System<CApp>, name: &str, nodes: *mut *mut ffi::g_node, count: c_int) -> Vec<Id<GNode>> {
    let Ok(count) = usize::try_from(count) else {
        return Vec::new();
    };
    if nodes.is_null() || count == 0 {
        return Vec::new();
    }
    // SAFETY: the caller guarantees `count` readable pointers.
    let pointers = unsafe { core::slice::from_raw_parts(nodes, count) };
    pointers.iter().map(|&pointer| g_node(system, name, pointer)).collect()
}

/// `DCM_autoconstrain(ds, L, A, mask, gns1, n1, ..., gns6, n6)` (0x39b320): `dimension_system::autoconstrain`
/// (0x3b4360) gives the mode 1, no movement check, the movement tolerances 0.0, and the second mask 63 to
/// `DCM2_idim_sys_manager::autoconstrain` (0x6990c0). Refer to `System::autoconstrain` of the core.
///
/// The names of the parameters follow the Windows prototype: `n1` is the mask, and each list is followed by its count.
///
/// # Safety
///
/// `ds` must be a live system of this library. Each list with a positive count must be null or point to that many
/// live g nodes of the system.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_autoconstrain(
    ds: *mut ffi::dimension_system,
    value1: f64,
    value2: f64,
    n1: c_int,
    gns1: *mut *mut ffi::g_node,
    n2: c_int,
    gns2: *mut *mut ffi::g_node,
    n3: c_int,
    gns3: *mut *mut ffi::g_node,
    n4: c_int,
    gns4: *mut *mut ffi::g_node,
    n5: c_int,
    gns5: *mut *mut ffi::g_node,
    n6: c_int,
    gns6: *mut *mut ffi::g_node,
    n7: c_int,
) -> ffi::DCM_autocon_result {
    const NAME: &str = "DCM_autoconstrain";
    let work = |system: &mut System<CApp>| {
        let pairs = [(gns1, n2), (gns2, n3), (gns3, n4), (gns4, n5), (gns5, n6), (gns6, n7)];
        // SAFETY: the caller guarantees each list.
        let lists = pairs.map(|(nodes, count)| unsafe { list(system, NAME, nodes, count) });
        let request = AutoconRequest::from_lists(value1, value2, n1, lists);
        ffi::DCM_autocon_result::from(system.autoconstrain(&request))
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, failed(), work) }
}

/// `DCM_autoconstrain2(ds, options)` (0x39b330): `dimension_system::autoconstrain(DCM_autocon_options *)` (0x3b4de0)
/// reads the fields of the options and calls `DCM2_idim_sys_manager::autoconstrain` (0x6990c0). The second mask is
/// `min(mask2, 63)` (an unsigned minimum) for `DCM_AUTOCON_VERSION_2`, else 63. Refer to `System::autoconstrain` of the
/// core.
///
/// # Safety
///
/// `ds` must be a live system of this library, and `autocon_options` a readable `DCM_autocon_options` whose lists
/// obey the rules of `DCM_autoconstrain`.
#[unsafe(no_mangle)]
pub unsafe extern "C" fn DCM_autoconstrain2(
    ds: *mut ffi::dimension_system,
    autocon_options: *mut ffi::DCM_autocon_options,
) -> ffi::DCM_autocon_result {
    const NAME: &str = "DCM_autoconstrain2";
    let work = |system: &mut System<CApp>| {
        if autocon_options.is_null() {
            crate::fatal(NAME, "the options are null, and the original reads them with no check");
        }
        // SAFETY: the caller guarantees a readable `DCM_autocon_options` with this layout.
        let options = unsafe { &*autocon_options.cast::<AutoconOptions>() };
        let mask2 = if options.version == VERSION_2 {
            let raw = u32::from_ne_bytes(options.mask2.to_ne_bytes()).min(MASK2_MAXIMUM);
            c_int::try_from(raw).unwrap_or(c_int::MAX)
        } else {
            c_int::try_from(MASK2_MAXIMUM).unwrap_or(c_int::MAX)
        };
        let fields = [
            (options.lists[0].nodes, options.lists[0].count),
            (options.lists[1].nodes, options.lists[1].count),
            (options.lists[2].nodes, options.lists[2].count),
            (options.lists[3].nodes, options.lists[3].count),
            (options.lists[4].nodes, options.lists[4].count),
            (options.last, options.last_count),
        ];
        // SAFETY: the caller guarantees each list.
        let lists = fields.map(|(nodes, count)| unsafe { list(system, NAME, nodes, count) });
        let request = AutoconRequest {
            linear: options.linear,
            angular: options.angular,
            mask: options.mask,
            mask2,
            lists,
            mode: options.mode,
            check_movement: options.check == CHECK_MOVEMENT_LEVEL_1,
            movement: options.movement,
        };
        ffi::DCM_autocon_result::from(system.autoconstrain(&request))
    };
    // SAFETY: the caller guarantees that `ds` is a live system of this library.
    unsafe { with_system(ds, NAME, failed(), work) }
}
