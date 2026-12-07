//! The solve statuses (`DCM2_solve_statuses`, task C.1fm): the statistics of the solves, which the backdoors
//! `DCM2_used_num_occ`, `DCM2_used_lc_solving`, `DCM2_solve_statuses_output`, `DCM2_solve_statuses_entry_string`, and
//! `DCM2_diff_solve_statuses` read. The statuses give no callback.
//!
//! # The objects of the original
//!
//! A `DCM2_solve_statuses` (32 bytes) has these fields: the valid byte (+0, 1 after `initialise_entry_list`), the lock
//! byte (+1, the constructor 0x982c80 writes 1), the count 31 (+4), the entry array (+8), and a shared reference count
//! (+16) and a shared tree of the names (+24). Each entry (40 bytes) has the value (+0), the tolerance 0 (+4), the
//! name (+8, a `D3U_string`), and the unset byte (+32). The position p is at the index p − 1 ([`Stat`]).
//!
//! The master statuses (`DCM2_master_solve_statuses`) are at manager globals +48 ([`super::System::master_statuses`]).
//! Each partition has its statuses (`DCM2_idim_sys_solve_statuses`) in its g2 globals (+112)
//! ([`super::Partition::solve_statuses`]). The g2 globals constructor (0x5a63d0) makes them, thus a new partition has
//! locked statuses with the values 0.
//!
//! # The writes
//!
//! `private_increment` (0x981060), `private_set_worst` (0x981080), and `private_set_value` (0x9810a0) do nothing while
//! the lock byte is set. A manager entry unlocks and resets the master, and an unlock object unlocks and resets the
//! statuses of the partitions that it solves. At its end, the object locks each of these statuses and adds them into
//! the master ([`SolveStatuses::merge`]). Then the master computes its averages and becomes locked. Thus each write
//! outside such a window does nothing. The windows are in [`super::System::open_master_statuses`] and the functions
//! after it.
//!
//! The writes of a solver that reads no system (`DCM2_newtraph_1D::nr_solve` 0x749de0 and `DCM2_newtraph_2D::
//! run_solver` 0x74bf10) go to the g2 globals that their caller gives. The port keeps them in a log of the thread
//! ([`record`]), and [`super::System::flush_solve_statuses`] applies the log to the statuses of the partition of the
//! active g2 globals ([`super::System::g2_owner`]). Each change of the lock bytes and each change of the active
//! partition flushes the log first, thus each write sees the lock byte of its time.
//!
//! # The texts
//!
//! The text of the statuses is `name value, ` for the positions 1 thru 22, then `name value` for the position 23
//! (`output_to_string`, 0x981770). The positions 24 thru 31 (the totals and the call counts) are not in the text.
//! [`diff`] reads two such texts.
//!
//! The transformation achieved signature (`DCM2_transformation_achieved_signature` at manager +2408) is the last part
//! of this module.

use core::cell::{Cell, RefCell};

use dcm_frustum::app::Application;

use super::drag::Drag;
use super::g2::G2Globals;
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::transform::Transform2d;

/// The number of entries (+4): `initialise_entry_list` (0x982260) writes 31.
pub const ENTRY_COUNT: usize = 31;

/// The name of each position, at the index p − 1 (`initialise_entry_list`, 0x982260). The position 12 has spaces in
/// its name.
pub const NAMES: [&str; ENTRY_COUNT] = [
    "average_nr1_steps",
    "worst_nr1_steps",
    "average_nr2_steps",
    "worst_nr2_steps",
    "average_num_subdiagram_steps",
    "worst_num_subdiagram_steps",
    "max_subdiagram_size",
    "n_jig_compute_fails",
    "n_split_marker_g_nodes",
    "num_occ_used",
    "last_chance_solv_used",
    "number of chains",
    "number_of_part",
    "average_part_size",
    "maximum_part_size",
    "average_num_subdiagram_homotopy_steps",
    "worst_num_subdiagram_homotopy_steps",
    "math_frustum_used",
    "num_pre_res_g",
    "n_lc_solved_g",
    "n_lc_solved_v",
    "max_subdiagram_singularity",
    "total_subdiagram_singularities",
    "nr1_tot_loops",
    "nr1_calls",
    "nr2_tot_loops",
    "nr2_calls",
    "subdiagram_num_tot_loops",
    "subdiagram_num_calls",
    "subdiagram_homotopy_num_tot_loops",
    "subdiagram_homotopy_num_calls",
];

/// The positions that the text of the statuses shows: 1 thru 23 (`output_to_string`, 0x981770, and the stack
/// compare 0x981560).
const SHOWN: usize = 23;

/// One position of the statuses: `DCM2_solve_stat_positions`. The value of each variant is the position.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(u8)]
pub enum Stat {
    /// 1: the average count of the 1D Newton iterations (24 / 25)
    AverageNr1Steps = 1,
    /// 2: the largest count of the 1D Newton iterations
    WorstNr1Steps = 2,
    /// 3: the average count of the 2D Newton iterations (26 / 27)
    AverageNr2Steps = 3,
    /// 4: the largest count of the 2D Newton iterations
    WorstNr2Steps = 4,
    /// 5: the average count of the iterations of the numerical subdiagrams (28 / 29)
    AverageNumSubdiagramSteps = 5,
    /// 6: the largest count of the iterations of a numerical subdiagram
    WorstNumSubdiagramSteps = 6,
    /// 7: the largest count of the g records of a numerical subdiagram
    MaxSubdiagramSize = 7,
    /// 8: the computes that failed in a jiggle state
    JigComputeFails = 8,
    /// 9: the split markers of the plans
    SplitMarkerGNodes = 9,
    /// 10: a numerical node with a constraint correction was made
    NumOccUsed = 10,
    /// 11: a last chance solve solved records
    LastChanceSolvUsed = 11,
    /// 12: the chains
    NumberOfChains = 12,
    /// 13: the partitions that are not empty (the master only)
    NumberOfPart = 13,
    /// 14: the average count of the g nodes of a partition (the master only)
    AveragePartSize = 14,
    /// 15: the largest count of the g nodes of a partition (the master only)
    MaximumPartSize = 15,
    /// 16: the average count of the homotopy solves (30 / 31)
    AverageNumSubdiagramHomotopySteps = 16,
    /// 17: the largest count of the solves of a homotopy
    WorstNumSubdiagramHomotopySteps = 17,
    /// 18: a linear solve used LAPACK
    MathFrustumUsed = 18,
    /// 19: the pre-resolved g nodes of the plans
    NumPreResG = 19,
    /// 20: the g records of the last last chance solve
    LcSolvedG = 20,
    /// 21: the v records of the last last chance solve
    LcSolvedV = 21,
    /// 22: the largest singular count of a numerical subdiagram
    MaxSubdiagramSingularity = 22,
    /// 23: the sum of the singular counts of the numerical subdiagrams
    TotalSubdiagramSingularities = 23,
    /// 24: the sum of the 1D Newton iterations
    Nr1TotLoops = 24,
    /// 25: the 1D Newton solves
    Nr1Calls = 25,
    /// 26: the sum of the 2D Newton iterations
    Nr2TotLoops = 26,
    /// 27: the 2D Newton solves
    Nr2Calls = 27,
    /// 28: the sum of the iterations of the numerical subdiagrams
    SubdiagramNumTotLoops = 28,
    /// 29: the solves of the numerical subdiagrams
    SubdiagramNumCalls = 29,
    /// 30: the sum of the homotopy solves
    SubdiagramHomotopyNumTotLoops = 30,
    /// 31: the homotopies
    SubdiagramHomotopyNumCalls = 31,
}

impl Stat {
    /// Return the index of the entry of the position: p − 1.
    const fn index(self) -> usize {
        self as usize - 1
    }
}

/// The way that [`SolveStatuses::merge`] adds a position of a partition into the master
/// (`update_master_solve_statuses`, 0x981dd0).
#[derive(Clone, Copy)]
enum Merge {
    /// The master keeps its value (the averages, and the partition values 13 thru 15)
    Keep,
    /// The wrapping sum of the two values
    Sum,
    /// The larger value (a signed compare)
    Max,
}

/// The merge of each position, at the index p − 1.
const MERGES: [Merge; ENTRY_COUNT] = {
    use Merge::{Keep, Max, Sum};
    [
        Keep, Max, Keep, Max, Keep, Max, Max, Sum, Sum, Max, Max, Sum, Keep, Keep, Keep, Keep, Max, Max, Sum, Sum, Sum,
        Max, Sum, Sum, Sum, Sum, Sum, Sum, Sum, Sum, Sum,
    ]
};

/// The averages of `compute_averages` (0x981360): the average, the total, and the count.
const AVERAGES: [(Stat, Stat, Stat); 4] = [
    (Stat::AverageNr1Steps, Stat::Nr1TotLoops, Stat::Nr1Calls),
    (Stat::AverageNr2Steps, Stat::Nr2TotLoops, Stat::Nr2Calls),
    (
        Stat::AverageNumSubdiagramSteps,
        Stat::SubdiagramNumTotLoops,
        Stat::SubdiagramNumCalls,
    ),
    (
        Stat::AverageNumSubdiagramHomotopySteps,
        Stat::SubdiagramHomotopyNumTotLoops,
        Stat::SubdiagramHomotopyNumCalls,
    ),
];

/// The values and the lock byte of one `DCM2_solve_statuses`. The fields are cells, because the numeric solve reads
/// the system through `&self` and writes the statuses.
///
/// The port keeps no valid byte: `initialise_entry_list` always succeeds, thus the byte is 1. It keeps no unset byte
/// either: only the temporary statuses of [`diff`] read it, and [`Parsed`] has it.
#[derive(Debug)]
pub struct SolveStatuses {
    /// The value of each entry (+0 of the entry), at the index p − 1
    values: [Cell<i32>; ENTRY_COUNT],
    /// The lock byte (+1)
    locked: Cell<bool>,
    /// The first write of the original that the port does not do, with its function, since the last reset: the port
    /// marks it instead of the write ([`Self::mark_unported`]). Not a field of the original.
    unported: Cell<Option<&'static str>>,
}

impl Default for SolveStatuses {
    /// The constructor (0x982c80): the lock byte 1 and the values 0.
    fn default() -> Self {
        Self {
            values: Default::default(),
            locked: Cell::new(true),
            unported: Cell::new(None),
        }
    }
}

impl SolveStatuses {
    /// Return the value of a position. O(1).
    #[must_use]
    pub fn value(&self, stat: Stat) -> i32 {
        self.values[stat.index()].get()
    }

    /// Return the values of all positions, at the index p − 1. O(1).
    #[must_use]
    pub fn values(&self) -> [i32; ENTRY_COUNT] {
        core::array::from_fn(|i| self.values[i].get())
    }

    /// Return `true` if the lock byte (+1) is set. O(1).
    #[must_use]
    pub fn is_locked(&self) -> bool {
        self.locked.get()
    }

    /// `DCM2_solve_statuses::lock()` (0x9810c0): the lock byte becomes 1. O(1).
    pub fn lock(&self) {
        self.locked.set(true);
    }

    /// `DCM2_solve_statuses::unlock()` (0x9810d0): the lock byte becomes 0. O(1).
    pub fn unlock(&self) {
        self.locked.set(false);
    }

    /// `DCM2_solve_statuses::reset()` (0x982c20): each value becomes 0 (and each unset byte 1). The reset does not
    /// read the lock byte. O(1).
    pub fn reset(&self) {
        for value in &self.values {
            value.set(0);
        }
        self.unported.set(None);
    }

    /// Mark a write of the original that the port does not do: with no lock, `what` (the function of the original)
    /// stays until the next reset, and goes into the master with the merge. The backdoors that read a value of such
    /// a write stop with the name ([`System::solve_statuses_output`]). O(1).
    pub fn mark_unported(&self, what: &'static str) {
        if !self.locked.get() && self.unported.get().is_none() {
            self.unported.set(Some(what));
        }
    }

    /// Return the first write that the port does not do since the last reset ([`Self::mark_unported`]). O(1).
    #[must_use]
    pub fn unported(&self) -> Option<&'static str> {
        self.unported.get()
    }

    /// `private_increment(p, n)` (0x981060): with no lock, the value of p gets the wrapping sum with n. O(1).
    pub fn increment(&self, stat: Stat, n: i32) {
        if !self.locked.get() {
            let value = &self.values[stat.index()];
            value.set(value.get().wrapping_add(n));
        }
    }

    /// `private_set_worst(p, n)` (0x981080): with no lock, the value of p becomes n if n is larger (a signed compare).
    /// O(1).
    pub fn set_worst(&self, stat: Stat, n: i32) {
        let value = &self.values[stat.index()];
        if !self.locked.get() && n > value.get() {
            value.set(n);
        }
    }

    /// `private_set_value(p, n)` (0x9810a0): with no lock, the value of p becomes n. O(1).
    pub fn set_value(&self, stat: Stat, n: i32) {
        if !self.locked.get() {
            self.values[stat.index()].set(n);
        }
    }

    /// `DCM2_idim_sys_solve_statuses::set_used_last_chance_solving(g, v)` (0x981f70): with no lock, the position 20
    /// becomes g, 21 becomes v, and 11 becomes 1 if g or v is not 0, else 0. O(1).
    pub fn set_used_last_chance_solving(&self, g: i32, v: i32) {
        if !self.locked.get() {
            self.values[Stat::LcSolvedG.index()].set(g);
            self.values[Stat::LcSolvedV.index()].set(v);
            self.values[Stat::LastChanceSolvUsed.index()].set(i32::from((g | v) != 0));
        }
    }

    /// `DCM2_master_solve_statuses::set_partitioning_statuses(n, average, maximum)` (0x981f50): with no lock, the
    /// positions 13, 14, and 15 get the three values. O(1).
    pub fn set_partitioning_statuses(&self, n: i32, average: i32, maximum: i32) {
        if !self.locked.get() {
            self.values[Stat::NumberOfPart.index()].set(n);
            self.values[Stat::AveragePartSize.index()].set(average);
            self.values[Stat::MaximumPartSize.index()].set(maximum);
        }
    }

    /// `DCM2_master_solve_statuses::update_master_solve_statuses(idim)` (0x981dd0) on the master `self`: with no lock
    /// of the master, each position of `idim` goes into the master by its merge (a wrapping sum or the larger value).
    /// The averages and the positions 13 thru 15 do not change. The function does not read the lock of `idim`. O(1).
    pub fn merge(&self, idim: &Self) {
        if self.locked.get() {
            return;
        }
        if let Some(what) = idim.unported.get() {
            self.mark_unported(what);
        }
        for ((master, value), merge) in self.values.iter().zip(&idim.values).zip(MERGES) {
            let (a, b) = (master.get(), value.get());
            match merge {
                Merge::Keep => {}
                Merge::Sum => master.set(a.wrapping_add(b)),
                Merge::Max => {
                    if b > a {
                        master.set(b);
                    }
                }
            }
        }
    }

    /// `DCM2_master_solve_statuses::compute_averages()` (0x981360): with no lock, each average becomes the total
    /// divided by the count (`idiv`, which truncates), or 0 for the count 0. O(1).
    ///
    /// # Panics
    ///
    /// For the total `i32::MIN` and the count −1, where `idiv` of the original stops the process.
    pub fn compute_averages(&self) {
        if self.locked.get() {
            return;
        }
        for (average, total, count) in AVERAGES {
            let n = self.value(count);
            let value = if n == 0 { 0 } else { self.value(total) / n };
            self.values[average.index()].set(value);
        }
    }
}

/// The text of the values (`output_to_string`, 0x981770): `name value, ` for the positions 1 thru 22 and `name value`
/// for the position 23. The values are the `%d` texts of `append_format`. O(1).
#[must_use]
pub fn output_text(values: &[i32; ENTRY_COUNT]) -> String {
    let mut text = String::new();
    for (index, (name, value)) in NAMES.iter().zip(values).take(SHOWN).enumerate() {
        if index > 0 {
            text.push_str(", ");
        }
        text.push_str(name);
        text.push(' ');
        text.push_str(&value.to_string());
    }
    text
}

/// Return the name of the entry `i` (`entry_string`, 0x981c90), or `None` if i is not 1 thru 31. O(1).
#[must_use]
pub fn entry_name(i: i32) -> Option<&'static str> {
    let index = usize::try_from(i).ok()?.checked_sub(1)?;
    NAMES.get(index).copied()
}

/// The values of a text: `get_values_from_string` (0x981160) on temporary statuses.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct Parsed {
    /// The value of each position, at the index p − 1
    pub values: [i32; ENTRY_COUNT],
    /// The unset byte (+32) of each position: `true` if the text gives no value
    pub unset: [bool; ENTRY_COUNT],
}

/// `DCM2_master_solve_statuses::get_values_from_string(text)` (0x981160). O(31 · n) in the length n of the text.
///
/// For each position: `D3U_string::find` (0xb76620) gives the first place of the name. If the name is in the text,
/// the sub-text is `right(len − place − 1 − name_len)` (0xb75de0): the last characters of the text. The count is
/// unsigned (a wrap gives the full text), thus the sub-text skips exactly one character after the name, and a name at
/// the end of the text gives the full text. `sscanf(sub, "%d")` ([`scan_int`]) gives the value and clears the unset
/// byte. Else the value is 0 and the unset byte is set.
#[must_use]
pub fn parse_values(text: &[u8]) -> Parsed {
    let mut parsed = Parsed {
        values: [0; ENTRY_COUNT],
        unset: [true; ENTRY_COUNT],
    };
    for (index, name) in NAMES.iter().enumerate() {
        let name = name.as_bytes();
        let Some(place) = find(text, name) else {
            continue;
        };
        let count = (text.len() as u64)
            .wrapping_sub(place as u64)
            .wrapping_sub(1)
            .wrapping_sub(name.len() as u64);
        let kept = usize::try_from(count).map_or(text.len(), |count| count.min(text.len()));
        if let Some(value) = scan_int(&text[text.len() - kept..]) {
            parsed.values[index] = value;
            parsed.unset[index] = false;
        }
    }
    parsed
}

/// `D3U_string::find(needle)` (0xb76620): the first place of `needle` in `text`. An empty needle gives 0. O(n·m).
fn find(text: &[u8], needle: &[u8]) -> Option<usize> {
    if needle.len() > text.len() {
        return None;
    }
    (0..=text.len() - needle.len()).find(|&start| text[start..].starts_with(needle))
}

/// `sscanf(text, "%d", &value)` of glibc: the white space (`isspace` of the C locale) goes, then an optional sign and
/// at least one decimal digit. The digits give a 64-bit value as `strtol` does, which saturates, and the result is its
/// low 32 bits. The text stops at a zero byte. `None` if there is no digit. O(n).
#[must_use]
pub fn scan_int(text: &[u8]) -> Option<i32> {
    let text = text.split(|&b| b == 0).next().unwrap_or_default();
    let mut rest = text
        .iter()
        .skip_while(|&&b| matches!(b, b' ' | b'\t' | b'\n' | 0x0b | 0x0c | b'\r'))
        .copied()
        .peekable();
    let negative = match rest.peek() {
        Some(b'-') => {
            rest.next();
            true
        }
        Some(b'+') => {
            rest.next();
            false
        }
        _ => false,
    };
    let mut digits = 0_usize;
    let mut magnitude: u64 = 0;
    let mut overflow = false;
    while let Some(&b) = rest.peek() {
        if !b.is_ascii_digit() {
            break;
        }
        rest.next();
        digits += 1;
        match magnitude
            .checked_mul(10)
            .and_then(|m| m.checked_add(u64::from(b - b'0')))
        {
            Some(m) => magnitude = m,
            None => overflow = true,
        }
    }
    if digits == 0 {
        return None;
    }
    // `strtol` saturates at `LONG_MIN` and `LONG_MAX`.
    let long = if negative {
        if overflow || magnitude > i64::MIN.unsigned_abs() {
            i64::MIN
        } else {
            0_i64.wrapping_sub_unsigned(magnitude)
        }
    } else if overflow || magnitude > i64::MAX.unsigned_abs() {
        i64::MAX
    } else {
        i64::try_from(magnitude).unwrap_or(i64::MAX)
    };
    #[expect(
        clippy::cast_possible_truncation,
        reason = "the `(int)` cast of glibc keeps the low 32 bits"
    )]
    Some(long as i32)
}

/// The result of [`diff`]: the outputs of `DCM2_diff_solve_statuses` (0x2b0f50).
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct Diff {
    /// The result: 0 for no difference, 1 for a difference
    pub result: i32,
    /// The positions that are different, in descending order (the stack of 0x981560 from its top)
    pub positions: Vec<i32>,
    /// The new text of the message, or `None` if the message does not change
    pub message: Option<String>,
    /// The new text of the delta, or `None` if the delta does not change
    pub delta: Option<String>,
}

/// `DCM2_master_solve_statuses::diff_solve_statuses(s1, s2, &count, positions, msg, delta)` (0x9832a0) and
/// `different` (0x982e70). `message_empty` and `delta_empty` are `D3U_string::is_empty` (0xb76d10) of the two output
/// strings. O(n) in the lengths of the texts.
///
/// 1. Two temporary statuses A and B get the values of `s1` and `s2` ([`parse_values`]). Their valid bytes are 1, thus
///    the result 2 of the original (a parse failure, or a valid byte 0) does not occur.
/// 2. `different(A, B, stack)` (0x981560): each position p of 1 thru 23, with the name of A, finds its entry in B
///    through the shared tree of the names, thus the same position. p goes onto the stack if the names are different
///    or `fabs((double)a − (double)b) > (double)tolerance` (the tolerance 0), and the two unset bytes are 0. The stack
///    grows down, thus the positions come out in descending order.
/// 3. If the delta is empty, it becomes the text of a copy of A with each value minus the value of B (a wrapping
///    subtraction of all 31 values, [`output_text`]).
/// 4. With no difference the result is 0. Else the result is 1, and an empty message becomes
///    `output_difference_string(A, B, n, positions, msg, true)` (0x9819c0): `DCM solve signature has changed in n
///    entry: ` (or `entries: `), then for each position in ascending order `name from a to b`, with `, ` after each
///    item and one space after the last item.
#[must_use]
pub fn diff(s1: &[u8], s2: &[u8], message_empty: bool, delta_empty: bool) -> Diff {
    let a = parse_values(s1);
    let b = parse_values(s2);
    let positions: Vec<i32> = (1..=SHOWN)
        .rev()
        .filter(|&p| {
            let i = p - 1;
            let changed = (f64::from(a.values[i]) - f64::from(b.values[i])).abs() > 0.0;
            changed && !a.unset[i] && !b.unset[i]
        })
        .map(|p| i32::try_from(p).unwrap_or(i32::MAX))
        .collect();
    let delta = delta_empty.then(|| {
        let values: [i32; ENTRY_COUNT] = core::array::from_fn(|i| a.values[i].wrapping_sub(b.values[i]));
        output_text(&values)
    });
    if positions.is_empty() {
        return Diff {
            result: 0,
            positions,
            message: None,
            delta,
        };
    }
    let message = message_empty.then(|| {
        let n = positions.len();
        let mut text = format!(
            "DCM solve signature has changed in {n}{}",
            if n == 1 { " entry: " } else { " entries: " }
        );
        for (k, &p) in positions.iter().rev().enumerate() {
            let i = usize::try_from(p - 1).unwrap_or_default();
            text.push_str(&format!("{} from {} to {}", NAMES[i], a.values[i], b.values[i]));
            text.push_str(if k + 1 == n { " " } else { ", " });
        }
        text
    });
    Diff {
        result: 1,
        positions,
        message,
        delta,
    }
}

/// One write of a solver with no system: refer to [`record`].
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Write {
    /// `private_increment(p, n)`
    Increment(Stat, i32),
    /// `private_set_worst(p, n)`
    Worst(Stat, i32),
}

thread_local! {
    /// The writes of the Newton solvers with no system that [`System::flush_solve_statuses`] did not apply yet, in
    /// their order
    static PENDING: RefCell<Vec<Write>> = const { RefCell::new(Vec::new()) };
}

/// Add one write of a solver with no system to the log of this thread: the 1D and the 2D Newton solvers, which write
/// into the statuses of the g2 globals of their caller. O(1) amortized.
pub fn record(write: Write) {
    PENDING.with(|log| log.borrow_mut().push(write));
}

/// Remove all writes from the log of this thread, and return them in their order. O(1).
fn take_pending() -> Vec<Write> {
    PENDING.with(|log| core::mem::take(&mut *log.borrow_mut()))
}

/// Remove all writes from the log of this thread. A new system calls it: a different system of the thread can leave
/// writes in the log. O(1).
pub fn discard_pending() {
    drop(take_pending());
}

/// `DCM2_transformation_achieved_signature` (manager +2408): the first value (+2408) and the vector of the results of
/// the last drag (+2416 thru +2432).
#[derive(Clone, PartialEq, Eq, Debug)]
pub struct AchievedSignature {
    /// The first value (+2408). The constructor (0x96bc40) writes 1, and no function changes it.
    pub first: i32,
    /// The vector (+2416): for each dragged node 1 if the solve gave the requested transform, else 0. The vector
    /// stays across the calls.
    pub values: Vec<i32>,
}

impl Default for AchievedSignature {
    /// The constructor (0x96bc40): the first value 1 and an empty vector.
    fn default() -> Self {
        Self {
            first: 1,
            values: Vec::new(),
        }
    }
}

/// The largest count of values that `results` (0x96bdf0) copies.
pub const SIGNATURE_LIMIT: usize = 512;

impl AchievedSignature {
    /// `DCM2_transformation_achieved_signature::results(&first, &count, values)` (0x96bdf0): the first value, the
    /// size of the vector (an `int`), and a maximum of [`SIGNATURE_LIMIT`] values. O(n).
    #[must_use]
    pub fn results(&self) -> (i32, i32, &[i32]) {
        #[expect(
            clippy::cast_possible_truncation,
            reason = "the original writes the low 32 bits of the size"
        )]
        let count = self.values.len() as i32;
        let shown = self.values.len().min(SIGNATURE_LIMIT);
        (self.first, count, &self.values[..shown])
    }
}

impl<F: Application> System<F> {
    /// Apply the writes of the log of this thread ([`record`]) to the statuses of the partition of the active g2
    /// globals ([`System::g2_owner`]), with the lock byte of this time. A deleted partition gets no write. O(k) in the
    /// writes.
    pub fn flush_solve_statuses(&self) {
        let writes = take_pending();
        let Some(partition) = self.partitions.get(self.g2_owner) else {
            return;
        };
        for write in writes {
            match write {
                Write::Increment(stat, n) => partition.solve_statuses.increment(stat, n),
                Write::Worst(stat, n) => partition.solve_statuses.set_worst(stat, n),
            }
        }
    }

    /// Return the statuses of the partition `p`: the statuses of its g2 globals (+112). O(1).
    ///
    /// # Panics
    ///
    /// If the partition was deleted.
    #[must_use]
    pub fn statuses_of(&self, p: Id<Partition>) -> &SolveStatuses {
        &self.partitions[p].solve_statuses
    }

    /// The start of a manager entry: `unlock` (0x9810d0) and `reset` (0x982c20) of the master statuses. The entries
    /// with this start: `evaluate_internal` (0x69e5a0), `re_evaluate_internal` (0x69f3e0), `old_re_evaluate`
    /// (0x69ede0), `dynamic_evaluate_internal` (0x69d330), `move_and_evaluate` (0x69df50), `autodimension` (0x698e30),
    /// and `autoconstrain` (0x6990c0). O(k) in the log of the thread.
    pub fn open_master_statuses(&self) {
        self.flush_solve_statuses();
        self.master_statuses.unlock();
        self.master_statuses.reset();
    }

    /// The end of a manager entry, also after an abort: `compute_averages` (0x981360) and `lock` of the master. O(k)
    /// in the log of the thread.
    pub fn close_master_statuses(&self) {
        self.flush_solve_statuses();
        self.master_statuses.compute_averages();
        self.master_statuses.lock();
    }

    /// The constructor of an unlock object (`DCM2_unlock_ids_solve_statuses` 0x63cea0 for one partition,
    /// `DCM2_unlock_ids_stack_solve_statuses` 0x63cfd0 for a stack, `DCM2_unlock_ids_list_solve_statuses` 0x63cf20
    /// for the partition list): `unlock` and `reset` of the statuses of each partition. O(n) in the partitions.
    pub fn unlock_partition_statuses(&self, partitions: &[Id<Partition>]) {
        self.flush_solve_statuses();
        for &p in partitions {
            let statuses = &self.partitions[p].solve_statuses;
            statuses.unlock();
            statuses.reset();
        }
    }

    /// The destructor of an unlock object (0x63ced0, 0x63d040, 0x63cf70): `lock` of the statuses of each partition,
    /// then `update_master_solve_statuses` (0x981dd0) into the master. A partition that a solve deleted gets no work.
    /// O(n) in the partitions.
    pub fn lock_partition_statuses(&self, partitions: &[Id<Partition>]) {
        self.flush_solve_statuses();
        for &p in partitions {
            if let Some(partition) = self.partitions.get(p) {
                partition.solve_statuses.lock();
                self.master_statuses.merge(&partition.solve_statuses);
            }
        }
    }

    /// `DCM2_idimension_system::update_solve_sigs()` (0x63c8e0): slot 81 (`update_solve_sigs`) of each node of the
    /// resolved list (+72) of `p`, from the head. The three slots of the 87 g node classes, which write into the
    /// statuses of `p`:
    ///
    /// - `DCM2_numerical_g_node` (0x35d680): with a subdiagram (+528), the worst value 7 gets its g record count
    ///   (+48), the position 23 gets its singular count (+2608), and the worst value 22 gets the singular count.
    /// - `DCM2_split_marker_g_node`, `DCM2_two_point_marker`, and `DCM2_one_point_marker` (0x9b0850): the position 9
    ///   gets 1.
    /// - Each other class, the base `DCM2_g_node` (0x5f6230): a pre-resolved node (bit 0x8000 of +488) that is not a
    ///   system node (slot 55, `system(false)`) adds 1 to the position 19.
    ///
    /// The statuses of the subdiagram (+16) and of slot 224 (`idim_sys`) of a node of the resolved list of `p` are the
    /// statuses of `p`. O(n) in the nodes.
    pub fn update_solve_sigs(&self, p: Id<Partition>) {
        const PRE_RESOLVED: u32 = 0x8000;
        let statuses = &self.partitions[p].solve_statuses;
        let resolved = self.partitions[p].resolved;
        for g in crate::model::list::nodes_of(&self.g_nodes, &self.g_lists, resolved) {
            if let Some(s) = self.g_nodes[g].subdiagram.as_deref() {
                let size = i32::try_from(s.g.len()).unwrap_or(i32::MAX);
                statuses.set_worst(Stat::MaxSubdiagramSize, size);
                statuses.increment(Stat::TotalSubdiagramSingularities, s.singular_count);
                statuses.set_worst(Stat::MaxSubdiagramSingularity, s.singular_count);
            } else if self.is_split_marker(g) {
                statuses.increment(Stat::SplitMarkerGNodes, 1);
            } else if self.g_nodes[g].flags & PRE_RESOLVED != 0 && !self.system_node(g) {
                statuses.increment(Stat::NumPreResG, 1);
            }
        }
    }

    /// Return the statuses of the g2 globals of a subdiagram (+16): the statuses of its dimension system (+32), else of
    /// the owner of the list of its seed, else of the active g2 globals. The constructors of the subdiagrams take the
    /// g2 globals of the active partition. O(1).
    #[must_use]
    pub fn subdiagram_statuses(&self, s: &crate::numeric::subdiagram::Subdiagram) -> &SolveStatuses {
        let list = self.g_nodes.get(s.seed).and_then(|g| g.links.list_field());
        let p = s
            .partition
            .or_else(|| list.and_then(|l| self.owner.get(&l).copied()))
            .unwrap_or(self.g2_owner);
        &self.partitions[p].solve_statuses
    }

    /// The write of `DCM2_internal_maths_frustum::solve_general_linear` (0x55b6a0) and `form_nr_svd` (0x55bac0) into
    /// the statuses of their g2 globals, the g2 globals of the subdiagram `s`: the position 18 becomes 1 if the solve
    /// used LAPACK (`SolveOutcome::used_lapack` of `dcm-matrix`). The port gives no LAPACK to the solves, thus the
    /// flag is `false`. O(1).
    pub fn note_maths_frustum(&self, s: &crate::numeric::subdiagram::Subdiagram, used_lapack: bool) {
        if used_lapack {
            self.subdiagram_statuses(s).set_value(Stat::MathFrustumUsed, 1);
        }
    }

    /// The journal line number of `DCM2_internal_maths_frustum::solve_general_linear` (0x55b6a0): each call takes one
    /// number with `D3U_journaller::next_line` at its start (in each of its two branches, the dense solve of a matrix
    /// with a side up to 127 and the sparse solve). It writes lines only with `DCM_JOU_OPT_MATHS_FRU_ON` and an external
    /// solution ([`Self::stop_at_maths_frustum_lines`] for the matrix of `rows` rows and `cols` columns). Measured with
    /// `gdb` in the api session of the seed 377: the pre-solve of a drag (`DCM2_subdiagram::solve_constraints`,
    /// 0x765850) takes the number. O(1).
    ///
    /// # Panics
    ///
    /// Where [`Self::stop_at_maths_frustum_lines`] panics.
    pub fn solve_general_linear_line(&self, rows: usize, cols: usize) {
        // The deferred reads of the geometries with no cache occurred before this call in the original: they take
        // their line numbers first.
        self.app.send_frustum_reads();
        let _ = self.app.journaller().next_line();
        self.stop_at_maths_frustum_lines(rows, cols);
    }

    /// The journal lines of the maths frustum functions `solve_general_linear` (0x55b6a0) and `form_nr_svd` (0x55bac0)
    /// for a matrix of `rows` rows and `cols` columns. O(1).
    ///
    /// The two functions write their lines only with the manager globals byte +145 ([`super::Globals::maths_journal`])
    /// and an external solution (`DCubed::dcm2::matrix::v1::external_solution`, 0x6b6940): min(rows, cols) more than
    /// the cutoff of LAPACK (+128, 100 for a negative cutoff), and a maths frustum with its three routines (+152). The
    /// port does not keep the maths frustum of the application, thus the test of the size alone is a superset of the
    /// test of the original.
    ///
    /// # Panics
    ///
    /// With the byte +145 and a matrix more than the cutoff: the lines of an external solution have no port (task B.7,
    /// part a).
    pub fn stop_at_maths_frustum_lines(&self, rows: usize, cols: usize) {
        let cutoff = usize::try_from(self.globals.backdoor.lapack_cutoff).unwrap_or(dcm_matrix::DEFAULT_LAPACK_CUTOFF);
        assert!(
            !(self.globals.maths_journal && rows.min(cols) > cutoff),
            "the journal lines of the maths frustum for an external solution (external_solution, 0x6b6940) of a \
             {rows}×{cols} matrix have no port (task B.7, part a)"
        );
    }

    /// `DCM2_idim_sys_manager::update_partition_solve_sigs()` (0x68c3d0): only with the manager globals byte +243
    /// (`DCM2_partition_solve_sigs`). `partition()` calls it at its early end and at its end. O(n) in the nodes.
    ///
    /// The master gets `set_partitioning_statuses` (0x981f50): the count of the partitions that are not empty
    /// (`DCM2_idimension_system::empty`, 0x63c270), the average (`idiv`) and the largest of the counts of
    /// `my_partition(P, null)` (0x2b26c0) that are more than 0, or 0 and 0 with no such count. `my_partition` counts
    /// the g nodes of the unknown, the resolved, and the unresolved list (+56, +72, and +80: the decompiled code puts
    /// the qwords +56 and +72 into one register with `unpcklqdq`, then +80) that are not system nodes (slot 55,
    /// `system(false)`) and whose geometry has none of the type bits 0xA703800 (+28).
    pub fn update_partition_solve_sigs(&self) {
        const NOT_GEOMETRY: u32 = 0x0A70_3800;
        if !self.globals.backdoor.partition_solve_sigs {
            return;
        }
        let used = self
            .partition_list
            .iter()
            .filter(|&&p| !self.is_empty_partition(p))
            .count();
        let (mut counted, mut sum, mut largest) = (0_i32, 0_i32, 0_i32);
        for &p in &self.partition_list {
            let q = &self.partitions[p];
            let mut n = 0_i32;
            for list in [q.unknown, q.resolved, q.unresolved] {
                for g in crate::model::list::nodes_of(&self.g_nodes, &self.g_lists, list) {
                    if !self.system_node(g) && self.geometry(g).type_bit & NOT_GEOMETRY == 0 {
                        n = n.wrapping_add(1);
                    }
                }
            }
            if n > 0 {
                counted += 1;
                sum = sum.wrapping_add(n);
                largest = largest.max(n);
            }
        }
        let average = if counted == 0 { 0 } else { sum / counted };
        let used = i32::try_from(used).unwrap_or(i32::MAX);
        self.master_statuses.set_partitioning_statuses(used, average, largest);
    }

    /// `DCM2_used_num_occ(ds)` (0x2aeb90): `true` if the master value of the position 10 is not 0. O(1).
    #[must_use]
    pub fn used_num_occ(&self) -> bool {
        self.master_statuses.value(Stat::NumOccUsed) != 0
    }

    /// `DCM2_used_lc_solving(ds)` (0x2aec00): `true` if the master value of the position 11 is not 0. O(1).
    #[must_use]
    pub fn used_lc_solving(&self) -> bool {
        self.master_statuses.value(Stat::LastChanceSolvUsed) != 0
    }

    /// `DCM2_solve_statuses_output(ds, s)` (0x2b0ed0): `DCM2_master_solve_statuses::output(s)` (0x9818a0). The master
    /// has the valid byte 1, thus the result is the text of the master ([`output_text`]), which replaces the string.
    /// O(1).
    ///
    /// # Panics
    ///
    /// If the last manager entry ran a write of the original that the port does not do
    /// ([`SolveStatuses::mark_unported`]): the text would be different.
    #[must_use]
    pub fn solve_statuses_output(&self) -> String {
        if let Some(what) = self.master_statuses.unported() {
            panic!(
                "DCM2_solve_statuses_output (0x2b0ed0) after the 1D Newton solves of {what}, which the port does not \
                 have (task C.1fm)"
            );
        }
        output_text(&self.master_statuses.values())
    }

    /// Return the values of the g2 globals of the partition `p`: the active values ([`super::Globals`]) for the
    /// partition of [`System::g2_owner`], else the saved values, else the values of a new partition. O(1).
    fn g2_values(&self, p: Id<Partition>) -> G2Globals {
        if self.g2_owner == p {
            return G2Globals::save(&self.globals);
        }
        self.partitions[p]
            .g2
            .unwrap_or_else(|| G2Globals::new(&self.globals.resolutions))
    }

    /// `DCM2_transformation_achieved_signature::fill_from_drag(n, nodes, matrices, values, types)` (0x96be30), which
    /// `output_signatures_and_checksums_drag` (0x698a90) calls at the end of `dynamic_evaluate` (0x69dda0) and of
    /// `dynamic_evaluate_partitions` (0x69dca0), also after an abort. O(n) in the drags.
    ///
    /// 1. The vector gets the size n. New entries get 0, and the old entries keep their values.
    /// 2. The first node whose geometry has none of the type bits 0xA703800 (+28) gives the tolerances: A and E of its
    ///    manager globals (+96 and +104), and the linear accuracy L of the g2 globals of its geometry (+88). With no
    ///    such node, the function stops.
    /// 3. For each node i: S is `transform_from_start` (0x5b4a80) of its geometry: the slot of the state of its g2
    ///    globals (the manager globals byte +33 of the PGM path is 0). D is the identity with the drag of the node:
    ///    the matrix for the types 0 and 1 (`set_transform(m, A, E)`, 0xb17fa0), offset 1 for the types 2, 3, and 5,
    ///    offset 2 for the type 4, and the scale for the type 6 (`set_scale`, 0xb175e0). I is `D.inverse(E)`
    ///    (0xb17120), then `S.apply(I, A, E, false)` (0xb194e0) gives S ∘ D⁻¹ in I. The entry i is
    ///    `I.am_i_identity(E, L)` (0xb1a0c0).
    ///
    /// The original reads the matrices, the values, and the types with no null check.
    pub fn fill_achieved_signature(&mut self, drags: &[Drag]) {
        const NOT_GEOMETRY: u32 = 0x0A70_3800;
        self.signature.values.resize(drags.len(), 0);
        let Some(first) = drags
            .iter()
            .find(|drag| self.geometry(drag.node).type_bit & NOT_GEOMETRY == 0)
        else {
            return;
        };
        let (angular, relative) = (self.globals.resolutions.angular, self.globals.resolutions.relative);
        let linear = self.g2_values(self.partition_of(first.node)).linear_accuracy;
        let values: Vec<i32> = drags
            .iter()
            .map(|drag| {
                let state = self.g2_values(self.partition_of(drag.node)).apply_state;
                let start = self.geometry(drag.node).slots.slots[state.slot()];
                let mut d = Transform2d::IDENTITY;
                match drag.transformation {
                    0 | 1 => {
                        d.set_transform(Some(&drag.matrix), angular, relative, None, None, None);
                    }
                    2 | 3 => {
                        d.set_transform(None, angular, relative, Some(drag.value), None, None);
                    }
                    4 => {
                        d.set_transform(None, angular, relative, None, Some(drag.value), None);
                    }
                    5 => d.offset_1 = drag.value,
                    6 => d.set_scale(drag.value),
                    _ => {}
                }
                let mut i = d.inverse(relative);
                start.compose_onto(&mut i, angular, relative, false);
                i32::from(i.am_i_identity(relative, linear))
            })
            .collect();
        self.signature.values = values;
    }

    /// `DCM2_get_transformation_achieved_signature(ds, &first, &count, values)` (0x2b3590): the journal object
    /// `DCM2_get_trans_verification_sigs` takes the next line number. If a journal file is open, the depth increases,
    /// the comment `Backdoor call` goes out, and the depth decreases: the call writes no line of tokens. Then
    /// `results` ([`AchievedSignature::results`]). O(n) in the values.
    #[must_use]
    pub fn transformation_achieved_signature(&self) -> (i32, i32, Vec<i32>) {
        let call = self
            .app
            .journaller()
            .call("DCM2_get_trans_verification_sigs", self.app.journal_system());
        call.comment("Backdoor call");
        let (first, count, values) = self.signature.results();
        let values = values.to_vec();
        drop(call);
        (first, count, values)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_text_has_23_positions_and_the_names_of_the_original() {
        let mut values = [0; ENTRY_COUNT];
        values[0] = 7;
        values[11] = -3;
        values[22] = 9;
        values[23] = 100;
        let text = output_text(&values);
        assert!(text.starts_with("average_nr1_steps 7, worst_nr1_steps 0, "));
        assert!(text.contains(", number of chains -3, "));
        assert!(text.ends_with(", total_subdiagram_singularities 9"));
        assert!(!text.contains("nr1_tot_loops"));
        assert_eq!(text.matches(", ").count(), 22);
    }

    #[test]
    fn the_entries_are_1_thru_31() {
        assert_eq!(entry_name(1), Some("average_nr1_steps"));
        assert_eq!(entry_name(31), Some("subdiagram_homotopy_num_calls"));
        assert_eq!(entry_name(0), None);
        assert_eq!(entry_name(32), None);
        assert_eq!(entry_name(-1), None);
    }

    #[test]
    fn scan_int_is_the_d_conversion_of_glibc() {
        assert_eq!(scan_int(b" 12, x"), Some(12));
        assert_eq!(scan_int(b"\t-7"), Some(-7));
        assert_eq!(scan_int(b"+5"), Some(5));
        assert_eq!(scan_int(b"-"), None);
        assert_eq!(scan_int(b" x1"), None);
        assert_eq!(scan_int(b""), None);
        assert_eq!(scan_int(b"4294967297"), Some(1));
        assert_eq!(scan_int(b"99999999999999999999"), Some(-1));
        assert_eq!(scan_int(b"-99999999999999999999"), Some(0));
        assert_eq!(scan_int(b"1\x002"), Some(1));
    }

    #[test]
    fn the_parse_reads_the_value_after_one_character() {
        let parsed = parse_values(b"worst_nr1_steps 4, num_occ_used 1");
        assert_eq!(parsed.values[1], 4);
        assert!(!parsed.unset[1]);
        assert_eq!(parsed.values[9], 1);
        // A name at the end of the text gives the full text, which starts with a name.
        let end = parse_values(b"average_nr1_steps");
        assert!(end.unset[0]);
        let end = parse_values(b"3 average_nr1_steps");
        assert_eq!((end.values[0], end.unset[0]), (3, false));
    }

    #[test]
    fn the_diff_gives_the_positions_in_descending_order_and_the_message() {
        let a = output_text(&core::array::from_fn(|i| i32::try_from(i).unwrap_or(0)));
        let mut values: [i32; ENTRY_COUNT] = core::array::from_fn(|i| i32::try_from(i).unwrap_or(0));
        values[1] = 9;
        values[20] = -1;
        let b = output_text(&values);
        let d = diff(a.as_bytes(), b.as_bytes(), true, true);
        assert_eq!(d.result, 1);
        assert_eq!(d.positions, vec![21, 2]);
        assert_eq!(
            d.message.as_deref(),
            Some(
                "DCM solve signature has changed in 2 entries: worst_nr1_steps from 1 to 9, n_lc_solved_v from 20 to -1 "
            )
        );
        let delta = d.delta.expect("an empty delta gets the text");
        assert!(delta.starts_with("average_nr1_steps 0, worst_nr1_steps -8, "));
        assert!(delta.contains("n_lc_solved_v 21, "));
        let same = diff(a.as_bytes(), a.as_bytes(), true, false);
        assert_eq!(
            (same.result, same.positions.len(), same.message, same.delta),
            (0, 0, None, None)
        );
    }

    #[test]
    fn the_lock_stops_each_write_and_the_merge_follows_the_table() {
        let master = SolveStatuses::default();
        let idim = SolveStatuses::default();
        idim.increment(Stat::Nr1Calls, 1);
        assert_eq!(idim.value(Stat::Nr1Calls), 0);
        idim.unlock();
        master.unlock();
        idim.increment(Stat::Nr1Calls, 2);
        idim.increment(Stat::Nr1TotLoops, 7);
        idim.set_worst(Stat::WorstNr1Steps, 5);
        idim.set_worst(Stat::WorstNr1Steps, 3);
        idim.set_value(Stat::NumberOfPart, 4);
        master.set_worst(Stat::WorstNr1Steps, 6);
        master.merge(&idim);
        master.merge(&idim);
        assert_eq!(master.value(Stat::Nr1Calls), 4);
        assert_eq!(master.value(Stat::WorstNr1Steps), 6);
        assert_eq!(master.value(Stat::NumberOfPart), 0);
        master.compute_averages();
        assert_eq!(master.value(Stat::AverageNr1Steps), 3);
        master.lock();
        master.merge(&idim);
        assert_eq!(master.value(Stat::Nr1Calls), 4);
        idim.set_used_last_chance_solving(0, 2);
        assert_eq!(idim.value(Stat::LastChanceSolvUsed), 1);
    }
}
