//! The profile manager of the application (`DCM2_pgm_itf`): a C++ object with a virtual table of `extern "C"`
//! functions, which the step `pgm_setup` registers on the PGM interface.
//!
//! The library calls the profile manager through its virtual table. Each slot of [`Manager`] records a callback
//! entry `pgm.N` with its arguments (a node as its pointer value, an application pointer as its id) and its answer.
//! A slot with no answer in this module writes the end of the log to the standard error stream and stops the process
//! with [`EXIT_NO_ANSWER`] ("pgm slot N has no answer"): an answer that is not known must not go into a record.
//!
//! The answers:
//!
//! - Slot 5 gives the active flag of the step `pgm_setup`. With an active PGM, `dimension_system` sends its solves to
//!   the profile manager: slot 7 (`evaluate`), 8 and 9 (`re_evaluate`), 13 (`dynamic_evaluate`), 14
//!   (`move_and_evaluate`), and 22 (`undo_evaluation`). The profile manager then solves with the PGM interface: the
//!   evaluate sequence of `evaluate_script` (slots 41, 70, and 43 with the caches around them), the drag of
//!   `drag_script` for the slots 10 thru 13 (54, 71), the move for slot 14 (91, 92, 72), or the internal undo (94
//!   and 95). Slot 6 (the merge of the partitions) answers `false`.
//! - The mirrored frustum: for a node that the interface added (slots 8 thru 10 and 27), the library asks the profile
//!   manager in place of the frustum. Slots 53 thru 58 give the type and the position of a geometry from the model,
//!   67 and 69 the type and the value of a dimension, 83 thru 87 the default alignments, and 25, 31, 50, 63, 68, 70,
//!   88, and 89 are notifications or the defaults of the library.
//! - Slot 98 gives the frustum pointer of a high-level d node from its application pointer: the identity. Thus the
//!   library asks the callbacks of the application for the value of a loop dimension.
//! - Slot 96 gives the value of a loop with the flag "constrains offset": the value of its dimension, or 0 for each
//!   coordinate of the offset of a centroid from its point (refer to [`crate::model::Model::pgm_loop_value`]).
//! - Slot 51 tells that a high-level d node is satisfied: `true` with the status 3 (`DCM_SS_SATISFIED`).
//! - Slot 110 starts the PGM part of a debug transmit: the profile manager asks the transmit tags (slots 205 thru 207)
//!   of the loop d nodes and the g nodes of the run, which the library permits only here.
//! - The other known slots are notifications with no answer, or queries whose answer is 0 or `false`.
//!
//! The port must make the same calls on the same object, thus the log entries of this module are the contract.

use std::ffi::{c_char, c_int, c_void};
use std::io::Write as _;

use super::{Returned, Word, call_name, find, invoke};
use crate::frustum::{Record, Session, callback, with_session};
use crate::log::{Entry, Value};

unsafe extern "C" {
    /// The C function `_exit`: stop the process at once, with no exit handler.
    fn _exit(status: c_int) -> !;
}

/// The exit status of the process when the library calls a slot of the profile manager with no answer.
pub const EXIT_NO_ANSWER: c_int = 71;

/// The number of slots of the virtual table of [`Manager`]. The census of the task found no slot after 120.
pub const MOCK_SLOTS: usize = 160;

/// The `DCM2_evaluate_type` values of the solves of the profile manager. The PGM defines them: the library tests 1
/// (always a full solve), 2 and 3, 4 and 5, and 6 against the last solve of each partition
/// (`DCM2_idim_sys_manager::on_pgm_compute_start`, 0x81d540). The end of the type 6 cleans the cache of a move of the
/// library (`on_pgm_compute_end`, 0x817b80), thus the profile manager does not use it; the drag and the move use the
/// types of research task R.1.
pub mod evaluate_type {
    /// `evaluate`
    pub const EVALUATE: i64 = 1;
    /// `re_evaluate`
    pub const RE_EVALUATE: i64 = 3;
    /// `dynamic_evaluate` and `old_transform_and_evaluate`
    pub const DRAG: i64 = 2;
    /// `move_and_evaluate`
    pub const MOVE: i64 = 4;
}

/// The state of the profile manager in the session of a run.
#[derive(Debug)]
pub(crate) struct State {
    /// The PGM interface (`DCM2_profile_itf_impl *`)
    pub(crate) itf: *mut c_void,
    /// The answer of slot 5: the PGM is active
    pub(crate) active: bool,
    /// The loop d nodes of the run, in the sequence of their ids, for the transmit tags of slot 110
    pub(crate) loops: Vec<*mut c_void>,
    /// The g nodes of the run, in the sequence of their ids, for the transmit tags of slot 110
    pub(crate) geometry: Vec<*mut c_void>,
}

/// A function of the virtual table with no type.
type Raw = unsafe extern "C" fn();

/// The profile manager: a C++ object whose first word is its virtual table.
#[repr(C)]
#[derive(Debug)]
pub struct Manager {
    /// The virtual table
    vtable: *const Raw,
}

impl Manager {
    /// Make a profile manager. The library keeps its pointer until the delete of the system, thus the caller must keep
    /// the box until then.
    #[must_use]
    pub fn new() -> Box<Self> {
        Box::new(Self {
            vtable: VTABLE.as_ptr(),
        })
    }
}

/// Return the log value of a pointer in the session.
fn pointer(session: &mut Session, pointer: *const c_void) -> Value {
    session.pointer(pointer)
}

/// Return the log value of a C `int`.
fn int(value: c_int) -> Value {
    Value::Int(value.into())
}

/// The slot `N` with no answer: write the end of the log and stop the process.
unsafe extern "C" fn unknown<const N: usize>() {
    let text = format!("pgm slot {N} has no answer");
    let mut stderr = std::io::stderr().lock();
    let _ = writeln!(
        stderr,
        "dcm-oracle: {text}. Give the slot an answer in crates/dcm-oracle/src/pgm/mock.rs. The last entries of the log:"
    );
    with_session(|session| {
        session.push(Entry::Error {
            context: format!("pgm.{N}"),
            text: text.clone(),
        });
        let start = session.entries.len().saturating_sub(20);
        for (index, entry) in session.entries.iter().enumerate().skip(start) {
            let _ = writeln!(stderr, "{index:5} {entry}");
        }
    });
    let _ = stderr.flush();
    // SAFETY: `_exit` stops the process at once. The state of the original is not known at this point.
    unsafe { _exit(EXIT_NO_ANSWER) }
}

/// Return the table of slots with no answer.
macro_rules! unknown_table {
    ($($n:literal)*) => {
        [$(unknown::<$n> as Raw),*]
    };
}

/// The slots with no answer, by index.
const UNKNOWN: [Raw; MOCK_SLOTS] = unknown_table!(
    0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20 21 22 23 24 25 26 27 28 29 30 31 32 33 34 35 36 37 38 39
    40 41 42 43 44 45 46 47 48 49 50 51 52 53 54 55 56 57 58 59 60 61 62 63 64 65 66 67 68 69 70 71 72 73 74 75 76
    77 78 79 80 81 82 83 84 85 86 87 88 89 90 91 92 93 94 95 96 97 98 99 100 101 102 103 104 105 106 107 108 109 110
    111 112 113 114 115 116 117 118 119 120 121 122 123 124 125 126 127 128 129 130 131 132 133 134 135 136 137 138
    139 140 141 142 143 144 145 146 147 148 149 150 151 152 153 154 155 156 157 158 159
);

/// Make a [`Raw`] from a slot function of a different type.
macro_rules! raw {
    ($f:expr, $t:ty) => {
        // SAFETY: the library calls the slot with the signature of its type. The table stores it with no type.
        unsafe { std::mem::transmute::<$t, Raw>($f) }
    };
}

/// The type of a slot with no argument and no result.
type Notify = unsafe extern "C" fn(*mut c_void);

/// The type of a slot with no argument and an integer result.
type Query = unsafe extern "C" fn(*mut c_void) -> c_int;

/// The type of a slot that writes one vector of a geometry: the buffer and the frustum pointer.
type VectorSlot = unsafe extern "C" fn(*mut c_void, *mut f64, *mut c_void);

/// The type of the alignment slots: the frustum pointer and the answer.
type Alignment = unsafe extern "C" fn(*mut c_void, *mut c_void) -> c_int;

/// The type of the slots of the half spaces: the frustum pointer of the d node, two geometries, and two outputs.
type HalfSpace = unsafe extern "C" fn(*mut c_void, *mut c_void, *mut c_void, *mut c_void, *mut c_int, *mut c_int);

/// The virtual table of [`Manager`].
static VTABLE: [Raw; MOCK_SLOTS] = {
    let mut table = UNKNOWN;
    table[1] = raw!(
        slot1 as unsafe extern "C" fn(*mut c_void, *mut c_char, c_int),
        unsafe extern "C" fn(*mut c_void, *mut c_char, c_int)
    );
    table[2] = raw!(notify::<2> as Notify, Notify);
    table[5] = raw!(
        slot5 as unsafe extern "C" fn(*mut c_void) -> u8,
        unsafe extern "C" fn(*mut c_void) -> u8
    );
    table[6] = raw!(
        slot6 as unsafe extern "C" fn(*mut c_void, u8) -> u8,
        unsafe extern "C" fn(*mut c_void, u8) -> u8
    );
    table[7] = raw!(
        slot7 as unsafe extern "C" fn(*mut c_void, c_int, *mut *mut c_void, c_int) -> c_int,
        unsafe extern "C" fn(*mut c_void, c_int, *mut *mut c_void, c_int) -> c_int
    );
    table[8] = raw!(
        slot8 as unsafe extern "C" fn(*mut c_void, c_int, *mut *mut c_void, u8, c_int) -> c_int,
        unsafe extern "C" fn(*mut c_void, c_int, *mut *mut c_void, u8, c_int) -> c_int
    );
    table[9] = raw!(
        slot9 as unsafe extern "C" fn(*mut c_void, c_int, *mut *mut c_void, c_int, c_int) -> c_int,
        unsafe extern "C" fn(*mut c_void, c_int, *mut *mut c_void, c_int, c_int) -> c_int
    );
    table[10] = raw!(
        slot10
            as unsafe extern "C" fn(
                *mut c_void,
                c_int,
                *mut *mut c_void,
                *mut f64,
                *mut f64,
                c_int,
                *mut c_void,
                c_int,
            ) -> c_int,
        unsafe extern "C" fn(
            *mut c_void,
            c_int,
            *mut *mut c_void,
            *mut f64,
            *mut f64,
            c_int,
            *mut c_void,
            c_int,
        ) -> c_int
    );
    table[11] = raw!(
        slot11
            as unsafe extern "C" fn(
                *mut c_void,
                c_int,
                *mut *mut c_void,
                *mut c_void,
                *mut f64,
                c_int,
                *mut c_void,
                c_int,
            ) -> c_int,
        unsafe extern "C" fn(
            *mut c_void,
            c_int,
            *mut *mut c_void,
            *mut c_void,
            *mut f64,
            c_int,
            *mut c_void,
            c_int,
        ) -> c_int
    );
    table[12] = raw!(
        slot12
            as unsafe extern "C" fn(
                *mut c_void,
                c_int,
                *mut *mut c_void,
                *mut c_void,
                *mut f64,
                *mut c_int,
                c_int,
                *mut c_void,
                c_int,
            ) -> c_int,
        unsafe extern "C" fn(
            *mut c_void,
            c_int,
            *mut *mut c_void,
            *mut c_void,
            *mut f64,
            *mut c_int,
            c_int,
            *mut c_void,
            c_int,
        ) -> c_int
    );
    table[13] = raw!(
        slot13
            as unsafe extern "C" fn(
                *mut c_void,
                c_int,
                *mut *mut c_void,
                *mut c_void,
                *mut f64,
                *mut c_int,
                *mut c_void,
                c_int,
                c_int,
            ) -> c_int,
        unsafe extern "C" fn(
            *mut c_void,
            c_int,
            *mut *mut c_void,
            *mut c_void,
            *mut f64,
            *mut c_int,
            *mut c_void,
            c_int,
            c_int,
        ) -> c_int
    );
    table[14] = raw!(
        slot14
            as unsafe extern "C" fn(
                *mut c_void,
                c_int,
                *mut *mut c_void,
                *mut c_void,
                *mut f64,
                *mut f64,
                c_int,
            ) -> c_int,
        unsafe extern "C" fn(*mut c_void, c_int, *mut *mut c_void, *mut c_void, *mut f64, *mut f64, c_int) -> c_int
    );
    table[51] = raw!(
        slot51 as unsafe extern "C" fn(*mut c_void, *mut c_void, *mut c_int, f64, f64) -> u8,
        unsafe extern "C" fn(*mut c_void, *mut c_void, *mut c_int, f64, f64) -> u8
    );
    table[52] = raw!(
        slot52 as unsafe extern "C" fn(*mut c_void, *mut c_int, u8, u8, f64, f64) -> u8,
        unsafe extern "C" fn(*mut c_void, *mut c_int, u8, u8, f64, f64) -> u8
    );
    table[31] = raw!(
        slot31 as unsafe extern "C" fn(*mut c_void, *mut c_void, *mut c_void),
        unsafe extern "C" fn(*mut c_void, *mut c_void, *mut c_void)
    );
    table[53] = raw!(
        slot53 as unsafe extern "C" fn(*mut c_void, *mut c_void) -> c_int,
        unsafe extern "C" fn(*mut c_void, *mut c_void) -> c_int
    );
    table[54] = raw!(slot54 as VectorSlot, VectorSlot);
    table[55] = raw!(slot55 as VectorSlot, VectorSlot);
    table[56] = raw!(slot56 as VectorSlot, VectorSlot);
    table[57] = raw!(slot57 as VectorSlot, VectorSlot);
    table[58] = raw!(
        slot58 as unsafe extern "C" fn(*mut c_void, *mut c_void) -> f64,
        unsafe extern "C" fn(*mut c_void, *mut c_void) -> f64
    );
    table[63] = raw!(
        slot63 as unsafe extern "C" fn(*mut c_void, *mut c_void) -> c_int,
        unsafe extern "C" fn(*mut c_void, *mut c_void) -> c_int
    );
    table[67] = raw!(
        slot67 as unsafe extern "C" fn(*mut c_void, *mut c_void) -> c_int,
        unsafe extern "C" fn(*mut c_void, *mut c_void) -> c_int
    );
    table[68] = raw!(
        slot68 as unsafe extern "C" fn(*mut c_void, *mut c_void) -> c_int,
        unsafe extern "C" fn(*mut c_void, *mut c_void) -> c_int
    );
    table[69] = raw!(
        slot69 as unsafe extern "C" fn(*mut c_void, *mut c_void, *mut f64) -> c_int,
        unsafe extern "C" fn(*mut c_void, *mut c_void, *mut f64) -> c_int
    );
    table[70] = raw!(
        slot70 as unsafe extern "C" fn(*mut c_void, *mut c_void, *mut c_int),
        unsafe extern "C" fn(*mut c_void, *mut c_void, *mut c_int)
    );
    table[83] = raw!(alignment::<83, 3> as Alignment, Alignment);
    table[84] = raw!(
        slot84 as unsafe extern "C" fn(*mut c_void, *mut c_void, *mut c_void) -> c_int,
        unsafe extern "C" fn(*mut c_void, *mut c_void, *mut c_void) -> c_int
    );
    table[85] = raw!(alignment::<85, 0> as Alignment, Alignment);
    table[86] = raw!(alignment::<86, 0> as Alignment, Alignment);
    table[87] = raw!(alignment::<87, 0> as Alignment, Alignment);
    table[88] = raw!(half_space::<88> as HalfSpace, HalfSpace);
    table[89] = raw!(half_space::<89> as HalfSpace, HalfSpace);
    table[106] = raw!(notify::<106> as Notify, Notify);
    table[107] = raw!(
        query_byte::<107> as unsafe extern "C" fn(*mut c_void) -> u8,
        unsafe extern "C" fn(*mut c_void) -> u8
    );
    table[15] = raw!(query::<15> as Query, Query);
    table[16] = raw!(query::<16> as Query, Query);
    table[18] = raw!(query::<18> as Query, Query);
    table[19] = raw!(query::<19> as Query, Query);
    table[20] = raw!(query::<20> as Query, Query);
    table[22] = raw!(
        slot22 as unsafe extern "C" fn(*mut c_void, c_int),
        unsafe extern "C" fn(*mut c_void, c_int)
    );
    table[23] = raw!(
        slot23 as unsafe extern "C" fn(*mut c_void, u8),
        unsafe extern "C" fn(*mut c_void, u8)
    );
    table[24] = raw!(notify::<24> as Notify, Notify);
    table[25] = raw!(
        slot25 as unsafe extern "C" fn(*mut c_void, c_int, *mut c_void, *mut c_void),
        unsafe extern "C" fn(*mut c_void, c_int, *mut c_void, *mut c_void)
    );
    table[43] = raw!(
        slot43 as unsafe extern "C" fn(*mut c_void, *mut c_void, c_int) -> u8,
        unsafe extern "C" fn(*mut c_void, *mut c_void, c_int) -> u8
    );
    table[50] = raw!(
        slot50 as unsafe extern "C" fn(*mut c_void, c_int, c_int, *mut c_void),
        unsafe extern "C" fn(*mut c_void, c_int, c_int, *mut c_void)
    );
    table[96] = raw!(
        slot96 as unsafe extern "C" fn(*mut c_void, *mut c_void, c_int) -> f64,
        unsafe extern "C" fn(*mut c_void, *mut c_void, c_int) -> f64
    );
    table[97] = raw!(
        slot97 as unsafe extern "C" fn(*mut c_void, *mut c_void, *mut c_void) -> f64,
        unsafe extern "C" fn(*mut c_void, *mut c_void, *mut c_void) -> f64
    );
    table[98] = raw!(
        slot98 as unsafe extern "C" fn(*mut c_void, *mut c_void) -> *mut c_void,
        unsafe extern "C" fn(*mut c_void, *mut c_void) -> *mut c_void
    );
    table[103] = raw!(
        slot103 as unsafe extern "C" fn(*mut c_void, *const c_char, u8),
        unsafe extern "C" fn(*mut c_void, *const c_char, u8)
    );
    table[105] = raw!(notify::<105> as Notify, Notify);
    table[108] = raw!(
        slot108 as unsafe extern "C" fn(*mut c_void) -> u8,
        unsafe extern "C" fn(*mut c_void) -> u8
    );
    table[109] = raw!(notify::<109> as Notify, Notify);
    table[110] = raw!(
        slot110 as unsafe extern "C" fn(*mut c_void, *mut c_void),
        unsafe extern "C" fn(*mut c_void, *mut c_void)
    );
    table[111] = raw!(notify::<111> as Notify, Notify);
    table[112] = raw!(
        slot112 as unsafe extern "C" fn(*mut c_void, u32, *mut c_void, *mut c_void) -> bool,
        unsafe extern "C" fn(*mut c_void, u32, *mut c_void, *mut c_void) -> bool
    );
    table[120] = raw!(
        slot120
            as unsafe extern "C" fn(
                *mut c_void,
                *mut c_void,
                *mut c_void,
                *mut c_void,
                c_int,
                *mut *mut c_void,
                *mut *mut c_void,
            ) -> c_int,
        unsafe extern "C" fn(
            *mut c_void,
            *mut c_void,
            *mut c_void,
            *mut c_void,
            c_int,
            *mut *mut c_void,
            *mut *mut c_void,
        ) -> c_int
    );
    table
};

/// Return the table of the names of the callback entries: `pgm.N` for the slot N.
macro_rules! name_table {
    ($($n:literal)*) => {
        [$(concat!("pgm.", stringify!($n))),*]
    };
}

/// The names of the callback entries, by slot.
const NAMES: [&str; MOCK_SLOTS] = name_table!(
    0 1 2 3 4 5 6 7 8 9 10 11 12 13 14 15 16 17 18 19 20 21 22 23 24 25 26 27 28 29 30 31 32 33 34 35 36 37 38 39
    40 41 42 43 44 45 46 47 48 49 50 51 52 53 54 55 56 57 58 59 60 61 62 63 64 65 66 67 68 69 70 71 72 73 74 75 76
    77 78 79 80 81 82 83 84 85 86 87 88 89 90 91 92 93 94 95 96 97 98 99 100 101 102 103 104 105 106 107 108 109 110
    111 112 113 114 115 116 117 118 119 120 121 122 123 124 125 126 127 128 129 130 131 132 133 134 135 136 137 138
    139 140 141 142 143 144 145 146 147 148 149 150 151 152 153 154 155 156 157 158 159
);

/// The slots of the profile manager that have an answer, in sequence. The other slots stop the process.
pub const ANSWERED: [usize; 57] = [
    1, 2, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 18, 19, 20, 22, 23, 24, 25, 31, 43, 50, 51, 52, 53, 54, 55, 56,
    57, 58, 63, 67, 68, 69, 70, 83, 84, 85, 86, 87, 88, 89, 96, 97, 98, 103, 105, 106, 107, 108, 109, 110, 111, 112,
    120,
];

/// A notification with no argument and no result: the entry only.
unsafe extern "C" fn notify<const N: usize>(_this: *mut c_void) {
    callback(NAMES[N], (), |_| Ok((Record::args(Vec::new()), ())));
}

/// A query with no argument and the answer 0.
unsafe extern "C" fn query<const N: usize>(_this: *mut c_void) -> c_int {
    callback(NAMES[N], 0, |_| Ok((Record::args(Vec::new()).result(int(0)), 0)))
}

/// A query with no argument and the answer `false`.
unsafe extern "C" fn query_byte<const N: usize>(_this: *mut c_void) -> u8 {
    callback(NAMES[N], 0, |_| Ok((Record::args(Vec::new()).result(Value::Int(0)), 0)))
}

/// Slot 1 (`debug_xmit_ostream`, 0x6942a9): the text of the PGM in a buffer of the library, which holds "-1". The
/// profile manager writes no text.
unsafe extern "C" fn slot1(_this: *mut c_void, _text: *mut c_char, size: c_int) {
    callback(NAMES[1], (), |_| Ok((Record::args(vec![int(size)]), ())));
}

/// Slot 5: is the PGM active.
unsafe extern "C" fn slot5(_this: *mut c_void) -> u8 {
    callback(NAMES[5], 0, |session| {
        let active = session.pgm.as_ref().is_some_and(|state| state.active);
        Ok((
            Record::args(Vec::new()).result(Value::Int(active.into())),
            u8::from(active),
        ))
    })
}

/// Slot 6 (`constraint_balance` with 1, `autoconstrain` with 0): the merge of all partitions. The answer `false`
/// keeps the work in the library.
unsafe extern "C" fn slot6(_this: *mut c_void, flag: u8) -> u8 {
    callback(NAMES[6], 0, |_| {
        Ok((Record::args(vec![Value::Int(flag.into())]).result(Value::Int(0)), 0))
    })
}

/// Return the log values of an array of `n` node pointers of the library, or null for a null array.
///
/// # Safety
///
/// `nodes` must be null or point to `n` pointers.
unsafe fn node_list(session: &mut Session, n: c_int, nodes: *mut *mut c_void) -> Vec<Value> {
    if nodes.is_null() {
        return vec![Value::Null];
    }
    let count = usize::try_from(n).unwrap_or(0);
    // SAFETY: the caller guarantees `n` pointers.
    let nodes = unsafe { std::slice::from_raw_parts(nodes, count) };
    nodes.iter().map(|node| pointer(session, node.cast_const())).collect()
}

/// Slot 7: `evaluate(n, gs, mode)` of an active PGM. The profile manager runs [`evaluate_script`].
unsafe extern "C" fn slot7(this: *mut c_void, n: c_int, nodes: *mut *mut c_void, mode: c_int) -> c_int {
    let itf = callback(NAMES[7], std::ptr::null_mut(), |session| {
        let mut args = vec![int(n)];
        // SAFETY: the library gives `n` g nodes, or null.
        args.extend(unsafe { node_list(session, n, nodes) });
        args.push(int(mode));
        Ok((Record::args(args), itf_of(session)))
    });
    let _ = this;
    evaluate_script(itf, evaluate_type::EVALUATE, n, nodes, mode)
}

/// Slot 8: `old_re_evaluate(n, gs, flag, mode)` of an active PGM.
unsafe extern "C" fn slot8(_this: *mut c_void, n: c_int, nodes: *mut *mut c_void, flag: u8, mode: c_int) -> c_int {
    let itf = callback(NAMES[8], std::ptr::null_mut(), |session| {
        let mut args = vec![int(n)];
        // SAFETY: the library gives `n` g nodes, or null.
        args.extend(unsafe { node_list(session, n, nodes) });
        args.extend([Value::Int(flag.into()), int(mode)]);
        Ok((Record::args(args), itf_of(session)))
    });
    evaluate_script(itf, evaluate_type::RE_EVALUATE, n, nodes, mode)
}

/// Slot 9: `re_evaluate(n, gs, flag, mode)` of an active PGM.
unsafe extern "C" fn slot9(_this: *mut c_void, n: c_int, nodes: *mut *mut c_void, flag: c_int, mode: c_int) -> c_int {
    let itf = callback(NAMES[9], std::ptr::null_mut(), |session| {
        let mut args = vec![int(n)];
        // SAFETY: the library gives `n` g nodes, or null.
        args.extend(unsafe { node_list(session, n, nodes) });
        args.extend([int(flag), int(mode)]);
        Ok((Record::args(args), itf_of(session)))
    });
    evaluate_script(itf, evaluate_type::RE_EVALUATE, n, nodes, mode)
}

/// Return the log values of an array of `n` 3×3 transforms (`double (**)[3]`), or null.
///
/// # Safety
///
/// `matrices` must be null or point to `n` pointers to 9 doubles.
unsafe fn matrix_list(n: c_int, matrices: *const *const f64) -> Value {
    if matrices.is_null() {
        return Value::Null;
    }
    let count = usize::try_from(n).unwrap_or(0);
    // SAFETY: the caller guarantees `n` pointers to 9 doubles.
    let values: Vec<f64> = unsafe { std::slice::from_raw_parts(matrices, count) }
        .iter()
        .flat_map(|matrix| {
            // SAFETY: each pointer points to 9 doubles.
            unsafe { std::slice::from_raw_parts(*matrix, 9) }.to_vec()
        })
        .collect();
    Value::doubles(&values)
}

/// Return the log value of an array of `n` doubles, or null.
///
/// # Safety
///
/// `values` must be null or point to `n` doubles.
unsafe fn double_list(n: c_int, values: *const f64) -> Value {
    if values.is_null() {
        return Value::Null;
    }
    // SAFETY: the caller guarantees `n` doubles.
    Value::doubles(unsafe { std::slice::from_raw_parts(values, usize::try_from(n).unwrap_or(0)) })
}

/// The drag of the profile manager for a drag of `dimension_system` (slots 10 thru 13): the start of the type
/// [`evaluate_type::DRAG`], the cache of the drag positions (slot 54), the internal drag (slot 71) with the result
/// pointer of the call, and the end. The result is the evaluation type of slot 71.
#[expect(clippy::too_many_arguments, reason = "the arguments of the drag of the library")]
fn drag_script(
    itf: *mut c_void,
    n: c_int,
    nodes: *mut *mut c_void,
    matrices: *mut c_void,
    values: *mut f64,
    result: *mut c_void,
    option: c_int,
    mode: c_int,
) -> c_int {
    let mode = pgm_mode(mode);
    if itf.is_null() {
        return 4;
    }
    let kind = evaluate_type::DRAG;
    let mut start = -7_i32;
    let words = [word(kind), Word::I((&raw mut start).expose_provenance() as u64)];
    let returned = call(itf, 41, &words, vec![Value::Int(kind)]);
    finish(41, vec![int(start)], returned);
    let mut inputs = vec![int(n)];
    inputs.extend(
        with_session(|session| {
            // SAFETY: the library gives `n` g nodes, or null.
            unsafe { node_list(session, n, nodes) }
        })
        .unwrap_or_default(),
    );
    inputs.extend([int(option), Value::Int(kind)]);
    let words = [
        word(n.into()),
        Word::I(nodes.expose_provenance() as u64),
        Word::I(matrices.expose_provenance() as u64),
        Word::I(values.expose_provenance() as u64),
        word(option.into()),
        word(kind),
    ];
    let returned = call(itf, 54, &words, inputs);
    finish(54, Vec::new(), returned);
    let mut evaluation = -7_i32;
    let words = [
        word(mode.into()),
        Word::I((&raw mut evaluation).expose_provenance() as u64),
        Word::I(result.expose_provenance() as u64),
        word(1),
        word(0),
        word(0),
    ];
    let returned = call(itf, 71, &words, vec![int(mode), int(1), int(0), int(0)]);
    finish(71, vec![int(evaluation)], returned);
    simple_call(itf, 84, &[]);
    simple_call(itf, 43, &[kind]);
    simple_call(itf, 224, &[]);
    evaluation
}

/// Record and make a call of a slot with integer arguments, and its return.
fn simple_call(itf: *mut c_void, index: usize, args: &[i64]) {
    let words: Vec<Word> = args.iter().map(|value| word(*value)).collect();
    let inputs = args.iter().map(|value| Value::Int(*value)).collect();
    let returned = call(itf, index, &words, inputs);
    finish(index, Vec::new(), returned);
}

/// Slot 10: `old_transform_and_evaluate(n, gs, mat, values, option, result, mode)` of an active PGM, with one
/// transform for all geometries.
unsafe extern "C" fn slot10(
    _this: *mut c_void,
    n: c_int,
    nodes: *mut *mut c_void,
    matrix: *mut f64,
    values: *mut f64,
    option: c_int,
    result: *mut c_void,
    mode: c_int,
) -> c_int {
    let itf = callback(NAMES[10], std::ptr::null_mut(), |session| {
        let mut args = vec![int(n)];
        // SAFETY: the library gives `n` g nodes, one transform, and `n` values, or null.
        unsafe {
            args.extend(node_list(session, n, nodes));
            args.push(double_list(9, matrix));
            args.push(double_list(n, values));
        }
        args.extend([int(option), int(mode)]);
        Ok((Record::args(args), itf_of(session)))
    });
    // The drag cache of slot 54 needs one transform for each geometry: the same transform n times.
    let count = usize::try_from(n).unwrap_or(0);
    let mut pointers = vec![matrix; count];
    drag_script(
        itf,
        n,
        nodes,
        pointers.as_mut_ptr().cast(),
        values,
        result,
        option,
        mode,
    )
}

/// Slots 11 and 12: `old_transform_and_evaluate(n, gs, mats, values, [transformations,] option, result, mode)` of an
/// active PGM.
unsafe extern "C" fn slot11(
    _this: *mut c_void,
    n: c_int,
    nodes: *mut *mut c_void,
    matrices: *mut c_void,
    values: *mut f64,
    option: c_int,
    result: *mut c_void,
    mode: c_int,
) -> c_int {
    let itf = callback(NAMES[11], std::ptr::null_mut(), |session| {
        let mut args = vec![int(n)];
        // SAFETY: the library gives `n` g nodes, transforms, and values, or null.
        unsafe {
            args.extend(node_list(session, n, nodes));
            args.push(matrix_list(n, matrices.cast()));
            args.push(double_list(n, values));
        }
        args.extend([int(option), int(mode)]);
        Ok((Record::args(args), itf_of(session)))
    });
    drag_script(itf, n, nodes, matrices, values, result, option, mode)
}

/// Slot 12: `old_transform_and_evaluate(n, gs, mats, values, transformations, option, result, mode)`.
unsafe extern "C" fn slot12(
    _this: *mut c_void,
    n: c_int,
    nodes: *mut *mut c_void,
    matrices: *mut c_void,
    values: *mut f64,
    _transformations: *mut c_int,
    option: c_int,
    result: *mut c_void,
    mode: c_int,
) -> c_int {
    let itf = callback(NAMES[12], std::ptr::null_mut(), |session| {
        let mut args = vec![int(n)];
        // SAFETY: the library gives `n` g nodes, transforms, and values, or null.
        unsafe {
            args.extend(node_list(session, n, nodes));
            args.push(matrix_list(n, matrices.cast()));
            args.push(double_list(n, values));
        }
        args.extend([int(option), int(mode)]);
        Ok((Record::args(args), itf_of(session)))
    });
    drag_script(itf, n, nodes, matrices, values, result, option, mode)
}

/// Slot 13: `dynamic_evaluate(n, gs, mats, values, transformations, result, option, mode)` of an active PGM.
unsafe extern "C" fn slot13(
    _this: *mut c_void,
    n: c_int,
    nodes: *mut *mut c_void,
    matrices: *mut c_void,
    values: *mut f64,
    _transformations: *mut c_int,
    result: *mut c_void,
    option: c_int,
    mode: c_int,
) -> c_int {
    let itf = callback(NAMES[13], std::ptr::null_mut(), |session| {
        let mut args = vec![int(n)];
        // SAFETY: the library gives `n` g nodes, transforms, and values, or null.
        unsafe {
            args.extend(node_list(session, n, nodes));
            args.push(matrix_list(n, matrices.cast()));
            args.push(double_list(n, values));
        }
        args.extend([int(option), int(mode)]);
        Ok((Record::args(args), itf_of(session)))
    });
    drag_script(itf, n, nodes, matrices, values, result, option, mode)
}

/// Slot 14: `move_and_evaluate(n, gs, mats, values1, values2, mode)` of an active PGM. The profile manager moves
/// with the slots 91 and 92, and solves with the start of the type [`evaluate_type::MOVE`], the internal move (slot 72),
/// and the end. The result is the evaluation type of slot 72.
unsafe extern "C" fn slot14(
    _this: *mut c_void,
    n: c_int,
    nodes: *mut *mut c_void,
    matrices: *mut c_void,
    values1: *mut f64,
    values2: *mut f64,
    mode: c_int,
) -> c_int {
    let itf = callback(NAMES[14], std::ptr::null_mut(), |session| {
        let mut args = vec![int(n)];
        // SAFETY: the library gives `n` g nodes, transforms, and values, or null.
        unsafe {
            args.extend(node_list(session, n, nodes));
            args.push(matrix_list(n, matrices.cast()));
            args.push(double_list(n, values1));
            args.push(double_list(n, values2));
        }
        args.push(int(mode));
        Ok((Record::args(args), itf_of(session)))
    });
    let mode = pgm_mode(mode);
    if itf.is_null() {
        return 4;
    }
    let nodes_value = with_session(|session| {
        // SAFETY: the library gives `n` g nodes, or null.
        unsafe { node_list(session, n, nodes) }
    })
    .unwrap_or_default();
    let mut inputs = vec![int(n)];
    inputs.extend(nodes_value.clone());
    let words = [
        word(n.into()),
        Word::I(nodes.expose_provenance() as u64),
        Word::I(matrices.expose_provenance() as u64),
    ];
    let returned = call(itf, 91, &words, inputs.clone());
    finish(91, Vec::new(), returned);
    let words = [
        word(n.into()),
        Word::I(nodes.expose_provenance() as u64),
        Word::I(matrices.expose_provenance() as u64),
        Word::I(values1.expose_provenance() as u64),
        Word::I(values2.expose_provenance() as u64),
    ];
    let returned = call(itf, 92, &words, inputs);
    finish(92, Vec::new(), returned);
    let kind = evaluate_type::MOVE;
    let mut start = -7_i32;
    let words = [word(kind), Word::I((&raw mut start).expose_provenance() as u64)];
    let returned = call(itf, 41, &words, vec![Value::Int(kind)]);
    finish(41, vec![int(start)], returned);
    let mut evaluation = -7_i32;
    let words = [
        word(mode.into()),
        word(0),
        Word::I((&raw mut evaluation).expose_provenance() as u64),
        word(1),
        word(0),
        word(0),
    ];
    let returned = call(itf, 72, &words, vec![int(mode), int(0), int(1), int(0), int(0)]);
    finish(72, vec![int(evaluation)], returned);
    simple_call(itf, 43, &[kind]);
    simple_call(itf, 224, &[]);
    evaluation
}

/// The `DCM_satisfied_status` answer of slot 51: `DCM_SS_SATISFIED`.
pub const HIGH_LEVEL_SATISFIED: c_int = 3;

/// Slot 51 (`DCM2_model_satisfied::check_dl`, 0x6f9200, and `DCM2_idim_sys_manager::satisfied`, 0x6faff0): is a
/// high-level PGM d node satisfied. The arguments are the node, the output status (`DCM_satisfied_status *`), the
/// linear resolution, and the size (`linear / angular`).
///
/// The contract of the callback: the profile manager writes the status and gives `true` when it checks the node.
/// `check_dl` reads the status after each answer, also after `false`, and pushes a status other than 0 after `true`.
/// The statuses 3 (`DCM_SS_SATISFIED`) and 5 (`DCM_SS_NOT_CHECKED`) count as satisfied. `satisfied` gives the status
/// after `true`, and 5 after `false`.
///
/// The profile manager of the sessions solves each loop with the PGM interface, thus a loop that the solve keeps is
/// satisfied: the answer is `true` with [`HIGH_LEVEL_SATISFIED`]. The entry gives the arguments, the status as its
/// output, and the result.
unsafe extern "C" fn slot51(_this: *mut c_void, node: *mut c_void, status: *mut c_int, linear: f64, size: f64) -> u8 {
    callback(NAMES[51], 1, |session| {
        if status.is_null() {
            return Err("the library gave a null output status".to_owned());
        }
        // SAFETY: the library gives the address of a `DCM_satisfied_status` local.
        unsafe { *status = HIGH_LEVEL_SATISFIED };
        let args = vec![
            pointer(session, node),
            Value::F64(linear.into()),
            Value::F64(size.into()),
        ];
        let out = vec![Value::Int(HIGH_LEVEL_SATISFIED.into())];
        Ok((Record::args(args).out(out).result(Value::Int(1)), 1))
    })
}

/// Slot 52 (`DCM2_idim_sys_manager::model_satisfied`, 0x6fdd40): the satisfied test of the model by the PGM, with an
/// output status (3 at the start), two flags, and two resolutions. The answer `false` leaves the test to the library.
unsafe extern "C" fn slot52(
    _this: *mut c_void,
    _status: *mut c_int,
    first: u8,
    second: u8,
    linear: f64,
    size: f64,
) -> u8 {
    callback(NAMES[52], 0, |_| {
        let args = vec![
            Value::Int(first.into()),
            Value::Int(second.into()),
            Value::F64(linear.into()),
            Value::F64(size.into()),
        ];
        Ok((Record::args(args).result(Value::Int(0)), 0))
    })
}

// The mirrored frustum: the library asks the profile manager, not the frustum of the application, for the data of a
// node that the PGM added (the slots 8 thru 10 and 27 add with the PGM flag 0x20 of the node data). The frustum pointer
// of such a node is its application pointer. The answers come from the model, as the frustum callbacks give them.

/// Return the id of an application pointer, or an error text for the log.
fn app_of(pointer: *const c_void) -> Result<u32, String> {
    crate::model::app_id(pointer).ok_or_else(|| format!("the pointer {pointer:p} is not an application pointer"))
}

/// Return the type of the geometry `id` of the model as a `DCM_g_type` value.
fn shape_type(session: &Session, id: u32) -> Result<c_int, String> {
    use crate::scenario::Shape;
    Ok(match session.model.shape(id)? {
        Shape::Point(_) => 0,
        Shape::Line { .. } => 1,
        Shape::Circle { .. } => 2,
        Shape::Ellipse { .. } => 3,
        Shape::Parametric(_) => 4,
        Shape::Spline(_) => 5,
        other => return Err(format!("app#{id} is a {other:?}, which the PGM does not add")),
    })
}

/// Slot 53 (`DCM2_frustum_wrapper::g_identify`): the type of a geometry of the PGM.
unsafe extern "C" fn slot53(_this: *mut c_void, frustum: *mut c_void) -> c_int {
    callback(NAMES[53], 0, |session| {
        let id = app_of(frustum)?;
        let kind = shape_type(session, id)?;
        Ok((Record::args(vec![Value::App(id)]).result(int(kind)), kind))
    })
}

/// The body of the slots 54 thru 57: one vector of a geometry of the PGM into the buffer of the library.
fn vector_slot(
    name: &'static str,
    out: *mut f64,
    frustum: *mut c_void,
    select: fn(&crate::scenario::Shape) -> Option<[f64; 2]>,
) {
    callback(name, (), |session| {
        let id = app_of(frustum)?;
        let shape = session.model.shape(id)?;
        let vector = select(shape).ok_or_else(|| format!("app#{id} is a {shape:?}, and {name} does not apply"))?;
        if out.is_null() {
            return Err("the library gave a null output".to_owned());
        }
        // SAFETY: the library gives room for two values, as for the frustum function of the slot.
        unsafe { std::ptr::copy_nonoverlapping(vector.as_ptr(), out, 2) };
        Ok((
            Record::args(vec![Value::App(id)]).out(vec![Value::doubles(&vector)]),
            (),
        ))
    });
}

/// Slot 54 (`point_point`): the position of a point of the PGM.
unsafe extern "C" fn slot54(_this: *mut c_void, out: *mut f64, frustum: *mut c_void) {
    vector_slot(NAMES[54], out, frustum, |shape| match shape {
        crate::scenario::Shape::Point(p) => Some(*p),
        _ => None,
    });
}

/// Slot 55 (`line_point`): a point of a line of the PGM.
unsafe extern "C" fn slot55(_this: *mut c_void, out: *mut f64, frustum: *mut c_void) {
    vector_slot(NAMES[55], out, frustum, |shape| match shape {
        crate::scenario::Shape::Line { point, .. } => Some(*point),
        _ => None,
    });
}

/// Slot 56 (`line_direction`): the direction of a line of the PGM.
unsafe extern "C" fn slot56(_this: *mut c_void, out: *mut f64, frustum: *mut c_void) {
    vector_slot(NAMES[56], out, frustum, |shape| match shape {
        crate::scenario::Shape::Line { direction, .. } => Some(*direction),
        _ => None,
    });
}

/// Slot 57 (`circle_centre`): the center of a circle of the PGM.
unsafe extern "C" fn slot57(_this: *mut c_void, out: *mut f64, frustum: *mut c_void) {
    vector_slot(NAMES[57], out, frustum, |shape| match shape {
        crate::scenario::Shape::Circle { center, .. } => Some(*center),
        _ => None,
    });
}

/// Slot 58 (`circle_radius`): the radius of a circle of the PGM.
unsafe extern "C" fn slot58(_this: *mut c_void, frustum: *mut c_void) -> f64 {
    callback(NAMES[58], 0.0, |session| {
        let id = app_of(frustum)?;
        match session.model.shape(id)? {
            crate::scenario::Shape::Circle { radius, .. } => Ok((
                Record::args(vec![Value::App(id)]).result(Value::F64((*radius).into())),
                *radius,
            )),
            other => Err(format!("app#{id} is a {other:?}, not a circle")),
        }
    })
}

/// Slot 31 (`DCM2_frustum_wrapper::transform`, 0x55e2c0): the transform of a geometry of the PGM, as a
/// `DCM2_transform_2d` of the library. The PGM keeps its positions, thus the profile manager records only the
/// geometry.
unsafe extern "C" fn slot31(_this: *mut c_void, _transform: *mut c_void, frustum: *mut c_void) {
    callback(NAMES[31], (), |session| {
        Ok((Record::args(vec![pointer(session, frustum)]), ()))
    });
}

/// Slot 63 (`g_transform_bias` of a geometry of the PGM): the answer 0 (no bias).
unsafe extern "C" fn slot63(_this: *mut c_void, frustum: *mut c_void) -> c_int {
    callback(NAMES[63], 0, |session| {
        Ok((Record::args(vec![pointer(session, frustum)]).result(int(0)), 0))
    })
}

/// Slot 67 (`dimension_type`): the type of a dimension of the PGM.
unsafe extern "C" fn slot67(_this: *mut c_void, frustum: *mut c_void) -> c_int {
    callback(NAMES[67], 0, |session| {
        let id = app_of(frustum)?;
        let d_type = session.model.dimension(id)?.d_type;
        Ok((Record::args(vec![Value::App(id)]).result(int(d_type)), d_type))
    })
}

/// Slot 68 (`equal_value_dimension_type`): the answer 0.
unsafe extern "C" fn slot68(_this: *mut c_void, frustum: *mut c_void) -> c_int {
    callback(NAMES[68], 0, |session| {
        Ok((Record::args(vec![pointer(session, frustum)]).result(int(0)), 0))
    })
}

/// Slot 69 (`dimension_value`): the value of a dimension of the PGM into the buffer, and 0 for success.
unsafe extern "C" fn slot69(_this: *mut c_void, frustum: *mut c_void, out: *mut f64) -> c_int {
    callback(NAMES[69], 1, |session| {
        let id = app_of(frustum)?;
        let value = session.model.dimension(id)?.value;
        if out.is_null() {
            return Err("the library gave a null output".to_owned());
        }
        // SAFETY: the library gives a buffer of one value.
        unsafe { *out = value };
        Ok((
            Record::args(vec![Value::App(id)])
                .out(vec![Value::F64(value.into())])
                .result(int(0)),
            0,
        ))
    })
}

/// Slot 70 (`dimension_rigid`): the rigidity of a dimension of the PGM into the buffer, which holds 0 at the start.
/// The profile manager writes nothing.
unsafe extern "C" fn slot70(_this: *mut c_void, frustum: *mut c_void, _out: *mut c_int) {
    callback(NAMES[70], (), |session| {
        Ok((Record::args(vec![pointer(session, frustum)]), ()))
    });
}

/// The alignment slots of a d node of the PGM with the answer `A`, the default of the library for the frustum
/// function: 83 (`tangent_alignment`, `DCM_TAN_ALIGNMENT_FREE`), and 85 thru 87 (`dimension_alignment` of
/// `DCM2_frustum_wrapper::dimension_alignment`, `DCM_ALIGNMENT_NOT_SPECIFIED`).
unsafe extern "C" fn alignment<const N: usize, const A: c_int>(_this: *mut c_void, frustum: *mut c_void) -> c_int {
    callback(NAMES[N], A, |session| {
        Ok((Record::args(vec![pointer(session, frustum)]).result(int(A)), A))
    })
}

/// Slot 84 (`DCM2_frustum_wrapper::normal_alignment` of a d node of the PGM): the frustum pointer and the geometry, and
/// the default of the library, `DCM_NORM_ALIGNMENT_FREE` (3).
unsafe extern "C" fn slot84(_this: *mut c_void, frustum: *mut c_void, geometry: *mut c_void) -> c_int {
    callback(NAMES[84], 3, |session| {
        let args = vec![pointer(session, frustum), pointer(session, geometry)];
        Ok((Record::args(args).result(int(3)), 3))
    })
}

/// Slots 88 and 89 (`dimension_half_space` of a d node of the PGM): the profile manager writes no half space.
unsafe extern "C" fn half_space<const N: usize>(
    _this: *mut c_void,
    frustum: *mut c_void,
    first: *mut c_void,
    second: *mut c_void,
    _out1: *mut c_int,
    _out2: *mut c_int,
) {
    callback(NAMES[N], (), |session| {
        let args = vec![
            pointer(session, frustum),
            pointer(session, first),
            pointer(session, second),
        ];
        Ok((Record::args(args), ()))
    });
}

/// Slot 22: `undo_evaluation(mode)` of an active PGM. The profile manager asks `needs_undo` (slot 94) and calls
/// `internal_undo` (slot 95).
unsafe extern "C" fn slot22(_this: *mut c_void, mode: c_int) {
    let itf = callback(NAMES[22], std::ptr::null_mut(), |session| {
        Ok((Record::args(vec![int(mode)]), itf_of(session)))
    });
    if itf.is_null() {
        return;
    }
    let mut need = 7_u8;
    let words = [
        Word::I(i64::from(mode) as u64),
        Word::I((&raw mut need).expose_provenance() as u64),
    ];
    let returned = call(itf, 94, &words, vec![int(mode)]);
    finish(94, vec![Value::Int(need.into())], returned);
    let returned = call(itf, 95, &[Word::I(i64::from(mode) as u64)], vec![int(mode)]);
    finish(95, Vec::new(), returned);
}

/// Slot 23 (`place_geometries_in_initial_positions`): a notification with a `bool`.
unsafe extern "C" fn slot23(_this: *mut c_void, flag: u8) {
    callback(NAMES[23], (), |_| Ok((Record::args(vec![Value::Int(flag.into())]), ())));
}

/// Slot 25 (`DCM2_high_frustum_wrapper::erased_node`, 0x61d6e0): a high-level d node goes. The arguments are those of
/// the frustum function `erased_node`: the node type, the node, and its frustum pointer. As the frustum function
/// `erased_node`, the log forgets the number of the node: a new node at the same address gets a new number, thus the
/// numbers do not depend on the reuse of the addresses.
unsafe extern "C" fn slot25(_this: *mut c_void, node_type: c_int, node: *mut c_void, frustum: *mut c_void) {
    callback(NAMES[25], (), |session| {
        let args = vec![int(node_type), pointer(session, node), pointer(session, frustum)];
        session.forget(node);
        Ok((Record::args(args), ()))
    });
}

/// Slot 43 (`DCM2_frustum_wrapper::parametric_extension_data` of a PGM geometry): the PGM has no extension data.
unsafe extern "C" fn slot43(_this: *mut c_void, frustum: *mut c_void, end: c_int) -> u8 {
    callback(NAMES[43], 0, |session| {
        Ok((
            Record::args(vec![pointer(session, frustum), int(end)]).result(Value::Int(0)),
            0,
        ))
    })
}

/// Slot 50 (`DCM2_frustum_wrapper::d_status` of a PGM d node): the two statuses and the frustum pointer.
unsafe extern "C" fn slot50(_this: *mut c_void, old: c_int, new: c_int, frustum: *mut c_void) {
    callback(NAMES[50], (), |session| {
        Ok((Record::args(vec![int(old), int(new), pointer(session, frustum)]), ()))
    });
}

/// Slot 96 (`calculate_trimmed_current_value_from_pgm`, 0x8383a0): the double value (in xmm0) of a loop with the flag
/// "constrains offset", with the frustum pointer of the loop and the component. The library calls it for the residual
/// and the numerical derivatives of a loop dimension row (0x8382a0) and for the coordinates of a centroid (0x8393d0).
/// The answer is [`crate::model::Model::pgm_loop_value`]: the value of the loop dimension, or 0 for a coordinate of
/// the offset of a centroid from its point.
unsafe extern "C" fn slot96(_this: *mut c_void, frustum: *mut c_void, index: c_int) -> f64 {
    callback(NAMES[96], 0.0, |session| {
        let value = session.model.pgm_loop_value(app_of(frustum)?, index)?;
        let args = vec![pointer(session, frustum), int(index)];
        Ok((Record::args(args).result(Value::F64(value.into())), value))
    })
}

/// Slot 97 (`calculate_current_value_for_edge`, 0x8373e0): the value of an edge from the PGM. The answer is 0.
unsafe extern "C" fn slot97(_this: *mut c_void, frustum: *mut c_void, edge: *mut c_void) -> f64 {
    callback(NAMES[97], 0.0, |session| {
        let args = vec![pointer(session, frustum), pointer(session, edge)];
        Ok((Record::args(args).result(Value::F64(0.0.into())), 0.0))
    })
}

/// Slot 98: the frustum pointer of a high-level d node from its application pointer, the identity.
unsafe extern "C" fn slot98(_this: *mut c_void, app: *mut c_void) -> *mut c_void {
    callback(NAMES[98], app, |session| {
        let value = pointer(session, app);
        Ok((Record::args(vec![value.clone()]).result(value), app))
    })
}

/// Slot 103 (`journal_by_name`, 0x3b1fb0): the journal of the PGM opens, with the file name and a flag. The log does
/// not give the name, which is a file of the run.
unsafe extern "C" fn slot103(_this: *mut c_void, name: *const c_char, flag: u8) {
    callback(NAMES[103], (), |_| {
        Ok((
            Record::args(vec![Value::Int(i64::from(!name.is_null())), Value::Int(flag.into())]),
            (),
        ))
    });
}

/// Slot 108 (`journal_by_name`): does the PGM write the journal. The answer `false`.
unsafe extern "C" fn slot108(_this: *mut c_void) -> u8 {
    callback(NAMES[108], 0, |_| {
        Ok((Record::args(Vec::new()).result(Value::Int(0)), 0))
    })
}

/// Slot 110 (`DCM2_debug_xmit::initialise` and `start_pgm_xmit`): the PGM part of a debug transmit starts. The profile
/// manager asks the transmit tags of the loop d nodes (slots 205 and 207) and of the g nodes (slot 206).
unsafe extern "C" fn slot110(_this: *mut c_void, stream: *mut c_void) {
    callback(NAMES[110], (), |_| {
        Ok((Record::args(vec![Value::Int(i64::from(!stream.is_null()))]), ()))
    });
    let nodes = with_session(|session| {
        session
            .pgm
            .as_ref()
            .map(|state| (state.itf, state.loops.clone(), state.geometry.clone()))
    })
    .flatten();
    let Some((itf, loops, geometry)) = nodes else {
        return;
    };
    for node in loops {
        let input = with_session(|session| pointer(session, node)).unwrap_or(Value::Null);
        let returned = call(
            itf,
            205,
            &[Word::I(node.expose_provenance() as u64)],
            vec![input.clone()],
        );
        finish(205, Vec::new(), returned);
        let words = [Word::I(node.expose_provenance() as u64), Word::I(77)];
        let returned = call(itf, 207, &words, vec![input, int(77)]);
        finish(207, Vec::new(), returned);
    }
    for node in geometry {
        let input = with_session(|session| pointer(session, node)).unwrap_or(Value::Null);
        let returned = call(itf, 206, &[Word::I(node.expose_provenance() as u64)], vec![input]);
        finish(206, Vec::new(), returned);
    }
}

/// Slot 112 (`DCM2_debug_xmit::xmit_pgm_list`, 0x348aa0): the PGM writes its list into the transmit file. The profile
/// manager writes nothing and gives the C++ `bool` `true`. `xmit_pgm_list` returns that byte, and
/// `dimension_system::debug_xmit` (0x3b0c20) and the interface slot 204 (0x813500) give it to the application.
unsafe extern "C" fn slot112(_this: *mut c_void, kind: u32, _data: *mut c_void, _count: *mut c_void) -> bool {
    callback(NAMES[112], true, |_| {
        Ok((Record::args(vec![Value::Int(kind.into())]).result(Value::Int(1)), true))
    })
}

/// Slot 120 (`DCM2_high_level_pgm_d_node::get_g`, 0x80db20): the g nodes of a high-level d node from the PGM. The
/// answer is no g node.
unsafe extern "C" fn slot120(
    _this: *mut c_void,
    frustum: *mut c_void,
    node: *mut c_void,
    data: *mut c_void,
    n: c_int,
    _nodes: *mut *mut c_void,
    _apps: *mut *mut c_void,
) -> c_int {
    callback(NAMES[120], 0, |session| {
        let args = vec![
            pointer(session, frustum),
            pointer(session, node),
            Value::Int(i64::from(!data.is_null())),
            int(n),
        ];
        Ok((Record::args(args).result(int(0)), 0))
    })
}

/// Return the `DCM2_PGM_solving_mode` of the solve of the profile manager for a `DCM_solving_mode` of the library: the
/// mode 0 (`DCM_MINIMUM_MOVE_SOLVE`) stays, and each other mode gives 1 (`DCM_STANDARD_SOLVE`). The PGM mode 2 crashes
/// the original in the internal solves of the interface (measured on the generated sessions).
const fn pgm_mode(mode: c_int) -> c_int {
    if mode == 0 { 0 } else { 1 }
}

/// Return the interface of the session, or null.
fn itf_of(session: &Session) -> *mut c_void {
    session.pgm.as_ref().map_or(std::ptr::null_mut(), |state| state.itf)
}

/// Record a call of the slot `index` of the interface with the log values `inputs`, and make it.
fn call(itf: *mut c_void, index: usize, words: &[Word], inputs: Vec<Value>) -> Option<Returned> {
    let name = find(index).map_or_else(|| format!("itf.{index}"), call_name);
    with_session(|session| session.push(Entry::Call { name, args: inputs }));
    let double = find(index).is_some_and(|slot| slot.ret == super::Ret::Double);
    // SAFETY: `itf` is the PGM interface of the run, and the words are the arguments of the slot (the callers of this
    // module give them).
    unsafe { invoke(itf, index, words, double) }
}

/// Record the return of the slot `index` with the outputs and the result of the call.
fn finish(index: usize, out: Vec<Value>, returned: Option<Returned>) {
    let result = result_of(index, returned);
    let name = find(index).map_or_else(|| format!("itf.{index}"), call_name);
    with_session(|session| session.push(Entry::Return { name, out, result }));
}

/// Return the log value of the result of the slot `index`, by the result type of its row.
fn result_of(index: usize, returned: Option<Returned>) -> Option<Value> {
    let (Some(slot), Some(returned)) = (find(index), returned) else {
        return None;
    };
    // SAFETY: no slot that the profile manager calls gives a text.
    unsafe { super::returned_value(slot.ret, returned, &mut |_| Value::Null) }
}

/// The word of an integer.
const fn word(value: i64) -> Word {
    Word::I(value as u64)
}

/// The solve of the profile manager for a solve of `dimension_system` of the type `kind`, in the sequence of the probe
/// of research task R.1: the start (slot 41), the caches and the starting positions (46 thru 52, 61, 62), the bonds
/// and the roots (69, 67, 68, 89, 112, 114, 109), the internal evaluate (70) with the geometries of the call, the
/// statuses, the transforms, and the regenerations (110 thru 66, 102, 101, 83, 84, 42, 90), the evaluation type
/// (104), and the end (43). The result is the evaluation type of slot 70.
fn evaluate_script(itf: *mut c_void, kind: i64, n: c_int, nodes: *mut *mut c_void, mode: c_int) -> c_int {
    let mode = pgm_mode(mode);
    if itf.is_null() {
        return 4;
    }
    let simple = |index: usize, args: &[i64]| {
        let words: Vec<Word> = args.iter().map(|value| word(*value)).collect();
        let inputs = args.iter().map(|value| Value::Int(*value)).collect();
        let returned = call(itf, index, &words, inputs);
        finish(index, Vec::new(), returned);
    };
    let mut start = -7_i32;
    let words = [word(kind), Word::I((&raw mut start).expose_provenance() as u64)];
    let returned = call(itf, 41, &words, vec![Value::Int(kind)]);
    finish(41, vec![int(start)], returned);
    simple(106, &[1]);
    for index in [46, 47, 48] {
        simple(index, &[kind]);
    }
    simple(49, &[]);
    simple(50, &[kind]);
    simple(52, &[kind]);
    simple(51, &[1, 0]);
    simple(61, &[kind, 0, 0]);
    simple(62, &[kind, 0]);
    for index in [69, 67, 68, 89, 112, 114, 109] {
        simple(index, &[]);
    }
    let mut evaluation = -7_i32;
    let mut inputs = vec![int(n)];
    inputs.extend(
        with_session(|session| {
            // SAFETY: the library gives `n` g nodes, or null.
            unsafe { node_list(session, n, nodes) }
        })
        .unwrap_or_default(),
    );
    inputs.extend([int(mode), int(1), int(0), int(0), int(0), int(0)]);
    let words = [
        word(n.into()),
        Word::I(nodes.expose_provenance() as u64),
        word(mode.into()),
        word(1),
        word(0),
        Word::I((&raw mut evaluation).expose_provenance() as u64),
        word(0),
        word(0),
        word(0),
    ];
    let returned = call(itf, 70, &words, inputs);
    finish(70, vec![int(evaluation)], returned);
    simple(110, &[]);
    let mut satisfied = 7_u8;
    let words = [Word::I((&raw mut satisfied).expose_provenance() as u64), word(0)];
    let returned = call(itf, 73, &words, vec![int(0)]);
    finish(73, vec![Value::Int(satisfied.into())], returned);
    simple(74, &[0]);
    for index in [75, 76, 77] {
        simple(index, &[]);
    }
    simple(78, &[1, 0]);
    simple(79, &[1, 0]);
    for index in [58, 59, 81, 82, 118] {
        simple(index, &[]);
    }
    simple(120, &[0, 0]);
    for index in [100, 85, 86, 87, 88, 63, 64, 65] {
        simple(index, &[]);
    }
    simple(66, &[1]);
    simple(102, &[1]);
    for index in [101, 83, 84] {
        simple(index, &[]);
    }
    simple(42, &[1]);
    simple(90, &[]);
    simple(104, &[i64::from(evaluation.max(0))]);
    simple(106, &[0]);
    simple(43, &[kind]);
    simple(96, &[1]);
    evaluation
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_answered_slots_are_in_sequence_and_in_the_table() {
        assert!(ANSWERED.windows(2).all(|pair| pair[0] < pair[1]));
        assert!(ANSWERED.iter().all(|slot| *slot < MOCK_SLOTS));
        assert_eq!(NAMES[98], "pgm.98");
        assert_eq!(pgm_mode(0), 0);
        assert_eq!(pgm_mode(2), 1);
        assert_eq!(evaluate_type::DRAG, 2);
    }
}
