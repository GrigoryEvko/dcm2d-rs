//! The debug transmit writer: `DCM2_idim_sys_manager::debug_xmit` (0x699be0), `debug_xmit_ostream` (0x694160), and
//! the writers of `DCM2_debug_xmit` (unit `dcm_xmit.cpp`, notes section 125.7).
//!
//! The writer gives a text form of the full model: a header, the display list (the options), the g nodes, the d nodes,
//! the r nodes, the e nodes, the preferences, and a footer. [`Lines`] gives the line forms, and `dcm_io::xmit` gives
//! the grammar.
//!
//! The port has the line forms, the header, the display list, and the node writers of the points, the lines, the
//! circles, the constraints with no help point, and the radius dimensions (refer to the module `nodes`). The other
//! parts stop with a named panic (task B.7, part b).

use std::ffi::{CStr, OsStr};
use std::io::{BufWriter, Write};
use std::os::unix::ffi::OsStrExt as _;
use std::path::Path;

use d3u::journal::xmit_double_text;
use dcm_frustum::app::Application;

use crate::manager::Resolutions;
use crate::model::arena::Id;
use crate::system::System;
use crate::system::e_node::ENode;
use crate::system::nodes::{DNode, GNode, RNode};
use crate::system::queries::{PartKind, Walked};

mod nodes;

/// The text of the copyright in the first line (`write_header`, 0x3376c0).
const COPYRIGHT: &str = "2025 Siemens";
/// The version text of the header (`write_header` writes `%d.%d.%d` of 78, 3, 0).
const VERSION: &str = "78.3.0";
/// The build date and time of the unit `dcm_xmit.cpp`. The journal writer has a different time (`10:10:38`).
const BUILD: (&str, &str) = ("Mar 27 2025", "10:10:21");
/// The maximum column of a list line (`write_list_entry`, 0x33abc0 thru 0x33b3c0).
const LIST_WIDTH: usize = 79;

/// The output of the writer: the stream holder of `DCM2_debug_xmit` (+8) and the list column (+72).
///
/// The original does not examine the state of the stream. Thus a write error has no effect on the result, and the
/// writer ignores it.
pub struct Lines<'a> {
    /// The stream
    out: &'a mut dyn Write,
    /// Flush the stream after each line end (the byte +8 of the stream holder)
    flush: bool,
    /// The column of the open list line (+72). The head of the list is not in the column
    column: usize,
}

impl core::fmt::Debug for Lines<'_> {
    fn fmt(&self, f: &mut core::fmt::Formatter<'_>) -> core::fmt::Result {
        f.debug_struct("Lines")
            .field("flush", &self.flush)
            .field("column", &self.column)
            .finish_non_exhaustive()
    }
}

impl<'a> Lines<'a> {
    /// Write to `out`. If `flush` is set, each line end flushes the stream.
    pub fn new(out: &'a mut dyn Write, flush: bool) -> Self {
        Self { out, flush, column: 0 }
    }

    /// Write `text` with no line end.
    fn raw(&mut self, text: &str) {
        let _ = self.out.write_all(text.as_bytes());
    }

    /// Write the line end ` \n` of a usual line, and flush if necessary.
    fn end(&mut self) {
        self.raw(" \n");
        if self.flush {
            let _ = self.out.flush();
        }
    }

    /// `write_separator` (0x337570): `#` and the line end.
    pub fn separator(&mut self) {
        self.raw("#");
        self.end();
    }

    /// `write_footer` (0x3375d0): `# end of data` and the line end.
    pub fn footer(&mut self) {
        self.raw("# end of data");
        self.end();
    }

    /// `write_entry(name)` (0x337630): the name and the line end.
    pub fn entry(&mut self, name: &str) {
        self.raw(name);
        self.end();
    }

    /// Write `text` and the line end `end` of a writer that does not end its line with ` \n`, and flush if necessary.
    pub fn entry_with_end(&mut self, text: &str, end: &str) {
        self.raw(text);
        self.raw(end);
        if self.flush {
            let _ = self.out.flush();
        }
    }

    /// `write_entry(name, int)` (0x338c40): the name, ` %d`, and the line end.
    pub fn entry_int(&mut self, name: &str, value: i32) {
        self.raw(name);
        self.raw(&format!(" {value}"));
        self.end();
    }

    /// `write_entry(name, int, int)` (0x337b40): the name, two ` %d`, and the line end.
    pub fn entry_ints(&mut self, name: &str, first: i32, second: i32) {
        self.raw(name);
        self.raw(&format!(" {first} {second}"));
        self.end();
    }

    /// `write_entry(name, double)` (0x338d20): the name, ` %.16g`, and the line end.
    pub fn entry_double(&mut self, name: &str, value: f64) {
        self.raw(name);
        self.raw(" ");
        self.raw(&xmit_double_text(value));
        self.end();
    }

    /// `write_entry(name, vec_2d)` (0x337920): the name, two ` %.16g`, and the line end.
    pub fn entry_vector(&mut self, name: &str, value: [f64; 2]) {
        self.raw(name);
        for part in value {
            self.raw(" ");
            self.raw(&xmit_double_text(part));
        }
        self.end();
    }

    /// `write_entry(name, text)` (0x338e10) and the enum writers (0x337c30 thru 0x339540): the name, a space, the
    /// text, and the line end.
    pub fn entry_text(&mut self, name: &str, text: &str) {
        self.raw(name);
        self.raw(" ");
        self.raw(text);
        self.end();
    }

    /// `write_entry(name, pointer)` (0x338f00): the name, a space, ` %%%p`, and the line end. Thus a label has two
    /// spaces before it: `USER_LABEL  %0xdc00010 `. The `%p` of the C library writes `(nil)` for a null pointer.
    pub fn entry_pointer(&mut self, name: &str, address: usize) {
        self.raw(name);
        if address == 0 {
            self.raw("  %(nil)");
        } else {
            self.raw(&format!("  %{address:#x}"));
        }
        self.end();
    }

    /// `write_list_head` (0x33ab40): the name with no space, and the column 0.
    pub fn list_head(&mut self, name: &str) {
        self.raw(name);
        self.column = 0;
    }

    /// Write one item of a list: start a new line first if the item does not fit into the column [`LIST_WIDTH`].
    fn list_item(&mut self, text: &str) {
        if self.column + text.len() > LIST_WIDTH {
            self.raw("\n");
            self.column = 0;
        }
        self.raw(text);
        self.column += text.len();
    }

    /// `write_list_entry(int)`: ` %d`.
    pub fn list_int(&mut self, value: i32) {
        self.list_item(&format!(" {value}"));
    }

    /// `write_list_entry(double)` (0x33ac90): ` %.16g`.
    pub fn list_double(&mut self, value: f64) {
        self.list_item(&format!(" {}", xmit_double_text(value)));
    }

    /// The enum forms of `write_list_entry` (for example 0x33afb0): a space and the enum text.
    pub fn list_text(&mut self, text: &str) {
        self.list_item(&format!(" {text}"));
    }

    /// `write_list_entry(vec_2d)` (0x33ad60): ` %.16g %.16g` and `\n`, always. A list of vectors has no other end.
    pub fn list_vector(&mut self, value: [f64; 2]) {
        self.raw(&format!(
            " {} {}\n",
            xmit_double_text(value[0]),
            xmit_double_text(value[1])
        ));
    }

    /// The end of a list of int, double, or enum items, which the caller writes inline: `""` and the line end.
    pub fn list_end(&mut self) {
        self.end();
    }
}

/// `DCM2_debug_xmit::write_header(command, partitions)` (0x3376c0): the five comment lines. The writer adds the line
/// of the journal command number only if `command` is more than 0. `res_size` is the linear resolution divided by the
/// angular resolution (manager globals +88 and +96), thus it is not always the size of the system.
pub fn write_header(lines: &mut Lines<'_>, resolutions: &Resolutions, command: i32, partitions: i32) {
    lines.entry(&format!("# DCM debug transmit file. Copyright {COPYRIGHT}."));
    lines.entry(&format!(
        "# DCM version {VERSION} res_linear {} res_size {} sub_version {VERSION}",
        xmit_double_text(resolutions.linear),
        xmit_double_text(resolutions.linear / resolutions.angular)
    ));
    lines.entry(&format!("# DCM Build Date/Time {} {}", BUILD.0, BUILD.1));
    lines.entry(&format!("# Number of partitions {partitions}"));
    if command > 0 {
        lines.entry(&format!("# Journal file command number {command}"));
    }
}

/// The source of the values that the writer reads: the argument `query` of `debug_xmit_ostream` (0x694160), which
/// `set_lists` (0x34a010) keeps in the byte +172 of the writer.
///
/// The node writers copy the byte into the manager globals byte +146 during their walks. Each value reader of the
/// library tests that byte: with the byte set, a geometry or a dimension of the application asks the frustum, and
/// with the byte clear, it reads its own data (the cache of a geometry, the cached fields of a dimension). The
/// writers also give the apply-transforms state of the walks: `xmit_gnodes` (0x348be0), `xmit_rnodes` (0x33ef30),
/// and `xmit_enodes` (0x3449d0) make a `DCM2_apply_transforms` with the state 0 for a query, and with the present
/// state of the g2 globals for no query.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Source {
    /// The query of `DCM_debug_xmit`: the frustum for the values of the application, and the state 0. The port reads
    /// the internal values of each partition in the state 0.
    Query,
    /// No query, for the transmit sections of the journal (`xmit_into_journal`, 0x699790): the data of the library,
    /// in the present state of the g2 globals of the partition of each node.
    Present,
}

/// `DCM2_idim_sys_manager::debug_xmit(name, n, query, flush, not_configure_view)` (0x699be0): open the file `name`
/// for output, and write the model with [`debug_xmit_ostream`].
///
/// The original opens an `std::fstream` and does not examine it. Thus a file that does not open gives no error: the
/// writer writes to no file and gives the result of [`debug_xmit_ostream`].
///
/// `dimension_system::debug_xmit` (0x3b0c20) gives `query` and `pgm` as `true`. Slot 204 of the PGM interface
/// (0x813500) gives its own three flags.
///
/// # Panics
///
/// Refer to [`debug_xmit_ostream`].
pub fn debug_xmit<F: Application>(s: &mut System<F>, name: &CStr, n: i32, query: bool, pgm: bool, flush: bool) -> bool {
    let source = if query { Source::Query } else { Source::Present };
    match std::fs::File::create(Path::new(OsStr::from_bytes(name.to_bytes()))) {
        Ok(file) => {
            let mut out = BufWriter::new(file);
            let written = debug_xmit_ostream(s, &mut out, n, source, pgm, flush);
            // The original closes the `filebuf` and ignores its result.
            let _ = out.flush();
            written
        }
        Err(_) => debug_xmit_ostream(s, &mut std::io::sink(), n, source, pgm, flush),
    }
}

/// A transmit section of the journal: the values of `D3U_xmit_in_jou` that the port writes. The value is the
/// argument of `D3U_journal_file::write_xmit` (0xb6bb60), which gives the name of the section.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
#[repr(i32)]
pub enum XmitSection {
    /// `start_eval`: `evaluate_internal` (0x69e5a0) after the refresh
    StartEval = 0,
    /// `end_eval`: `evaluate_internal` after the solves, before the output
    EndEval = 1,
    /// `start_re_eval`: `re_evaluate_internal` (0x69f3e0) and `old_re_evaluate` (0x69ede0) after the refresh
    StartReEval = 2,
    /// `end_re_eval`: the two re-evaluate functions after the solves, before the output
    EndReEval = 3,
    /// `start_move_eval`: `move_and_evaluate` (0x69df50) after the refresh
    StartMoveEval = 4,
    /// `end_move_eval`: `move_and_evaluate` after the solves
    EndMoveEval = 5,
    /// `start_dyn_eval`: `dynamic_evaluate_internal` (0x69d330) and `old_transform_and_evaluate`
    StartDynEval = 6,
    /// `end_dyn_eval`: the end of the dynamic evaluate functions
    EndDynEval = 7,
    /// `start_journal`: `jou_init` (0x39b620) with `DCM_JOU_OPT_XMIT_START` and a model with nodes
    StartJournal = 8,
    /// `start_auto_con`: `DCM2_idimension_system::autoconstrain` (0x2a22d0) after the refresh
    StartAutoCon = 9,
    /// `end_auto_con`: the end of `autoconstrain`
    EndAutoCon = 10,
    /// `start_auto_dim`: `initialise_autodimensioning` (0x2a60c0)
    StartAutoDim = 11,
    /// `end_auto_dim`: `autodim_completed` (0x2a4260)
    EndAutoDim = 12,
}

impl XmitSection {
    /// Return the section of the `D3U_xmit_in_jou` value `value`, or `None` for a value that the port does not have.
    #[must_use]
    pub const fn from_value(value: i32) -> Option<Self> {
        Some(match value {
            0 => Self::StartEval,
            1 => Self::EndEval,
            2 => Self::StartReEval,
            3 => Self::EndReEval,
            4 => Self::StartMoveEval,
            5 => Self::EndMoveEval,
            6 => Self::StartDynEval,
            7 => Self::EndDynEval,
            8 => Self::StartJournal,
            9 => Self::StartAutoCon,
            10 => Self::EndAutoCon,
            11 => Self::StartAutoDim,
            12 => Self::EndAutoDim,
            _ => return None,
        })
    }
}

/// The bit `DCM_JOU_OPT_XMIT` of the journal options (manager +2208).
const JOU_XMIT: u32 = 2;
/// The bits `DCM_JOU_OPT_ON` and `DCM_JOU_OPT_XMIT`.
const JOU_ON_XMIT: u32 = 3;
/// The bit `DCM_JOU_OPT_XMIT_INC`.
const JOU_XMIT_INC: u32 = 4;
/// The bit `DCM_JOU_OPT_FLUSH_OFF`.
const JOU_FLUSH_OFF: u32 = 64;
/// The sections whose `DCM2_temp_view_model_mode_all_partitions` sets a state: the bit set 0x28000AA of
/// `xmit_into_journal` (0x699790), the end sections 1, 3, 5, 7, 23, and 25.
const VIEW_SECTIONS: u32 = 0x0280_00AA;

impl<F: Application> System<F> {
    /// `DCM2_idim_sys_manager::is_journalling_xmits()` (0x698830): the bit `DCM_JOU_OPT_XMIT` of the journal options.
    /// `evaluate_internal`, `move_and_evaluate`, and the auto-constrain and auto-dimension functions test it before
    /// [`Self::xmit_into_journal`].
    #[must_use]
    pub fn journalling_xmits(&self) -> bool {
        self.app.journaller().options().0 & JOU_XMIT != 0
    }

    /// The test of the start section of `re_evaluate_internal` (0x69f3e0) and of `old_re_evaluate` (0x69ede0): the
    /// journal options have `DCM_JOU_OPT_ON` and `DCM_JOU_OPT_XMIT`, and `DCM_JOU_OPT_XMIT_INC` or a partition whose
    /// `e_status` (+2788) is not 1 (the walk from the tail of the partition list). With no such partition,
    /// `re_evaluate_internal` also writes the section if `mode_changed` (the solving mode of the re-evaluate checker
    /// changed). The end section comes only after a start section. O(n) in the partitions.
    #[must_use]
    pub fn re_evaluate_xmits(&self, mode_changed: bool) -> bool {
        let options = self.app.journaller().options().0;
        if options & JOU_ON_XMIT != JOU_ON_XMIT {
            return false;
        }
        options & JOU_XMIT_INC != 0
            || self.partition_list.iter().any(|&p| self.partitions[p].e_status != 1)
            || mode_changed
    }

    /// `DCM2_idim_sys_manager::xmit_into_journal(kind)` (0x699790): write the model into the open journal file as the
    /// transmit section `kind`. With no open file (`DCM2_manager_globals::jfile`), the function does nothing.
    ///
    /// 1. The comment `DCM2: Start of journal xmt frustum calls`. The manager int +2504 counts the sections (no
    ///    reader in the library).
    /// 2. `DCM2_temp_view_model_mode_all_partitions(manager, mode, flag)` (0x699460): the mode is 1 for the sections
    ///    23 and 25, else 8, and the flag is set for the end sections (the bit set 0x28000AA). With the flag, each
    ///    partition gets the state of `DCM2_temp_view_model_mode` (0xb848b0, refer to
    ///    [`crate::model::view::view_state`]): the mode 8 gives the state 4 to a partition with the cache status 3.
    /// 3. [`debug_xmit_ostream`] into a string stream with the count of the journal options (manager +2212), no query,
    ///    and the flush of `DCM_JOU_OPT_FLUSH_OFF`.
    /// 4. The comment `DCM2: End of journal xmt frustum calls`, then `D3U_journal_file::write_xmit` with the text
    ///    ([`d3u::journal::JournalFile::write_xmit`]).
    /// 5. The destructor of step 2 gives each partition its state again, in the opposite order.
    ///
    /// The frustum calls of the writer, if any, come between the two comments.
    ///
    /// # Panics
    ///
    /// Where [`debug_xmit_ostream`] panics.
    pub fn xmit_into_journal(&mut self, kind: XmitSection) {
        let journaller = self.app.journaller().clone();
        if !journaller.is_open() {
            return;
        }
        // The reads of the geometries with no cache before the section come before its first comment, and the reads
        // of the writer come between the two comments.
        self.send_frustum_reads();
        journaller.with_file(|file| file.write_comment("DCM2: Start of journal xmt frustum calls"));
        let value = kind as i32;
        let (options, n) = journaller.options();
        let flag = VIEW_SECTIONS >> value & 1 != 0;
        let mode = if matches!(value, 23 | 25) { 1 } else { 8 };
        let saved = if flag {
            self.temp_view_model_mode_all_partitions(crate::model::view::ViewModelMode(mode))
        } else {
            Vec::new()
        };
        let mut text = Vec::new();
        debug_xmit_ostream(self, &mut text, n, Source::Present, true, options & JOU_FLUSH_OFF == 0);
        self.send_frustum_reads();
        journaller.with_file(|file| {
            file.write_comment("DCM2: End of journal xmt frustum calls");
            file.write_xmit(value, &text);
        });
        for (p, state) in saved.into_iter().rev() {
            self.set_partition_apply_state(p, state);
        }
    }

    /// The states of `DCM2_temp_view_model_mode_all_partitions(manager, mode, true)` (0x699460): the main partition
    /// (manager +16) and each partition of the partition list get the state of `DCM2_temp_view_model_mode` (0xb848b0)
    /// with the mode `mode`. The result holds the old state of each partition, in the order of the changes. The
    /// manager globals byte +28 is 0 in the port. O(n) in the partitions.
    fn temp_view_model_mode_all_partitions(
        &mut self,
        mode: crate::model::view::ViewModelMode,
    ) -> Vec<(Id<crate::system::Partition>, crate::model::view::ApplyState)> {
        let mut partitions = vec![self.main];
        partitions.extend(self.partition_list.iter().copied());
        let mut saved = Vec::with_capacity(partitions.len());
        for p in partitions {
            if self.partitions.get(p).is_none() {
                continue;
            }
            let g2 = self.partition_g2(p);
            let state = crate::model::view::view_state(mode, g2.apply_state, false, g2.cache_status);
            saved.push((p, g2.apply_state));
            self.set_partition_apply_state(p, state);
        }
        saved
    }
}

/// The running integers of `DCM2_idimension_system::set_all_list_ints(&g, &d, &r, &e)` (0x2b2430) across the
/// partitions.
#[derive(Clone, Copy, Debug, Default)]
struct ListInts {
    /// The g nodes of the g lists
    g: i32,
    /// The d nodes
    d: i32,
    /// The r nodes
    r: i32,
    /// The e nodes
    e: i32,
}

/// The integer k + 1 of the node at the index k of a list that starts from 0 (`set_ints_as_order(0)`, 0x730b00). O(1).
fn list_int(k: usize) -> i32 {
    i32::try_from(k).map_or(i32::MAX, |k| k.wrapping_add(1))
}

/// `DCM2_node_list::set_ints_as_order(start)` (0x730b00) on the nodes `nodes`: the nodes get `start + 1`, `start + 2`,
/// and so on. The result is the last value. O(n).
fn number_in_order(nodes: &[usize], start: i32, mut write: impl FnMut(usize, i32)) -> i32 {
    let mut value = start;
    for &node in nodes {
        value = value.wrapping_add(1);
        write(node, value);
    }
    value
}

impl<F: Application> System<F> {
    /// `DCM2_g_node_list::box_geometry(box, true)` (0x72c080) on the g lists +56, +72, and +80 of the partition `p`
    /// (the lists +64 and +88 have no nodes in the port): each node that is not a system node (slot 55) adds its
    /// geometry to the model box `b` (slot 251, `DCM2_gm_box(g, box, true)`, 0x5bf330), and a set adds its members.
    /// The manager globals byte +146 is clear at this point, thus a geometry with a cache reads it, and only a
    /// geometry with no cache (a part child) asks the application. O(n) in the nodes.
    fn box_model(&self, p: Id<crate::system::Partition>, b: &mut crate::system::prepare::Box2) {
        let partition = &self.partitions[p];
        for list in [partition.unknown, partition.resolved, partition.unresolved] {
            self.box_g_list(list, b);
        }
    }

    /// The bond list (+168) and the radius bond list (+176) of `g` get the integers from 0
    /// (`DCM2_node_list::set_ints_as_order(0)`, 0x730b00), or 0 with `reset` (`reset_int`). O(b) in the bonds.
    fn bond_list_ints(&mut self, g: Id<crate::system::nodes::GNode>, reset: bool) {
        use crate::model::list::nodes_of;
        let bonds = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds);
        for (k, &h) in bonds.iter().enumerate() {
            self.bonds[h].number = if reset { 0 } else { list_int(k) };
        }
        if let Some(list) = self.g_nodes[g].radius_bonds {
            let bonds = nodes_of(&self.radius_bonds, &self.radius_bond_lists, list);
            for (k, &h) in bonds.iter().enumerate() {
                self.radius_bonds[h].number = if reset { 0 } else { list_int(k) };
            }
        }
    }

    /// `DCM2_idimension_system::set_all_list_ints(&g, &d, &r, &e)` (0x2b2430) of the partition `p` with the running
    /// integers `ints`, or [`Self::reset_all_list_ints`] (0x2b2110) with `reset`: the g lists (+56, +72, +80) continue
    /// the integer g, the bond list (+168) and the radius bond list (+176) of each node start from 0, the dimension list
    /// (+104) continues d, the radius list (+160) continues r, and the e node list (+184) continues e. The reset writes
    /// 0 into each of these nodes. O(n) in the nodes and the bonds.
    fn list_ints(&mut self, p: Id<crate::system::Partition>, ints: &mut ListInts, reset: bool) {
        use crate::model::list::nodes_of;
        let partition = &self.partitions[p];
        let (g_lists, dimensions, radii, equations) = (
            [partition.unknown, partition.resolved, partition.unresolved],
            partition.dimensions,
            partition.radii,
            partition.equations,
        );
        let ordered = |start: i32, nodes: &[usize], write: &mut dyn FnMut(usize, i32)| {
            if reset {
                for &node in nodes {
                    write(node, 0);
                }
                start
            } else {
                number_in_order(nodes, start, write)
            }
        };
        for list in g_lists {
            let nodes = nodes_of(&self.g_nodes, &self.g_lists, list);
            let indices: Vec<usize> = (0..nodes.len()).collect();
            ints.g = ordered(ints.g, &indices, &mut |i, v| self.g_nodes[nodes[i]].number = v);
            for &g in &nodes {
                self.bond_list_ints(g, reset);
                if self.geometry(g).type_bit & 0x0400_0380 == 0 {
                    continue;
                }
                // A set (the type bits 0x4000380): its member list (slot 26) gets the integers from 0, but
                // `reset_all_list_ints` (0x2b2110) does not reset them. Then the bond lists of each member.
                let list = self.g_nodes[g].app_set.as_ref().map_or_else(
                    || panic!("set_all_list_ints (0x2b2430): slot 26 of a set g node with no member list"),
                    |set| set.members,
                );
                let members = nodes_of(&self.g_nodes, &self.g_lists, list);
                if !reset {
                    let indices: Vec<usize> = (0..members.len()).collect();
                    number_in_order(&indices, 0, |i, v| self.g_nodes[members[i]].number = v);
                }
                for &m in &members {
                    self.bond_list_ints(m, reset);
                }
            }
        }
        let nodes = nodes_of(&self.d_nodes, &self.d_lists, dimensions);
        let indices: Vec<usize> = (0..nodes.len()).collect();
        ints.d = ordered(ints.d, &indices, &mut |i, v| self.d_nodes[nodes[i]].number = v);
        if let Some(list) = radii {
            let nodes = nodes_of(&self.r_nodes, &self.r_lists, list);
            let indices: Vec<usize> = (0..nodes.len()).collect();
            ints.r = ordered(ints.r, &indices, &mut |i, v| self.r_nodes[nodes[i]].number = v);
        }
        if let Some(list) = equations {
            let nodes = nodes_of(&self.e_nodes, &self.e_lists, list);
            let indices: Vec<usize> = (0..nodes.len()).collect();
            ints.e = ordered(ints.e, &indices, &mut |i, v| self.e_nodes[nodes[i]].number = v);
        }
    }
}

/// `DCM2_idim_sys_manager::debug_xmit_ostream(out, n, query, pgm, flush, end_configure, not_configure_view)`
/// (0x694160): write the model to `out` with the values of `source`. The result is the result of the PGM list of the
/// preferences (`xmit_pgm_list(0x400)`, 0x348aa0), which is 1 with no PGM part.
///
/// With `pgm` and a profile manager (manager globals +344), the writer has a PGM part (the byte +173 of
/// `DCM2_debug_xmit`): slot 110 of the profile manager after the header (the byte +174 then holds the end), slot 1
/// for the text of the PGM version (a text that is not a number of 0 or more writes no line, as the buffer "-1"),
/// `xmit_pgm_list` (slot 112) with 0x40 before the g nodes, 0x300 before the d nodes, and 0x400 after the e nodes,
/// and slot 111 (`end_pgm_xmit`) before the footer. `end_configure` (the writer byte +175) is
/// set only for the section `end_configure` of the PGM, and `not_configure_view` (+176) is clear only for the
/// sections 23 and 25 of the PGM: the callers of the port give 0 and 1, thus the port has no argument for them.
///
/// 1. The header ([`write_header`]) with the last line number of the journaller (the line of the API call
///    `DCM_debug_xmit` is in it) and the node count of the partition list (manager +24).
/// 2. The display list (`xmit_dislis`, 0x33b4d0).
/// 3. The arrays of the g, d, r, e, and v nodes of the list functions of each partition (`list_g_nodes` with the list
///    type 1, which differs from the type 0 only for the nodes of the PGM), sorted by their creation numbers
///    (`set_lists`, 0x34a010: an insertion sort for 35 nodes or less, else a quick sort; the creation numbers are
///    different, thus the sequence is the sorted sequence).
/// 4. For each partition from the head: its integer +48 gets its place from 1, and `set_all_list_ints` numbers the
///    nodes and the bonds. `box_geometry` makes the box of the model for the dimensions.
/// 5. The g nodes, the d nodes, the r nodes, and the e nodes, then `reset_all_list_ints` writes 0 into each integer.
/// 6. The footer `# end of data` (the destructor, 0x337490).
///
/// # Panics
///
/// If a call before the debug transmit file took a journal line number with no known rule (the number in the header
/// can be incorrect), for each part of the writers with no port (task B.7, part b), for a PGM version text of a
/// number, and for the nodes of the PGM frustum (the list type 1 of the list functions, refer to
/// `assert_no_pgm_frustum_nodes`).
pub fn debug_xmit_ostream<F: Application>(
    s: &mut System<F>,
    out: &mut dyn Write,
    n: i32,
    source: Source,
    pgm: bool,
    flush: bool,
) -> bool {
    assert_no_pgm_frustum_nodes(s);
    let journaller = s.app.journaller().clone();
    if let Some(call) = journaller.guessed() {
        panic!(
            "the line numbers of the journal are not known: the call {call} took a line number before the debug \
             transmit file, and its rule has no port (task B.7, part a)"
        );
    }
    let line = journaller.last_line();
    let partitions = i32::try_from(s.partition_list.len()).unwrap_or(i32::MAX);
    let mut lines = Lines::new(out, flush);
    write_header(&mut lines, &s.globals.resolutions, line, partitions);
    let manager = if pgm { s.pgm.shared_manager() } else { None };
    if let Some(manager) = &manager {
        s.send_frustum_reads();
        manager.start_pgm_xmit(s);
        // `xmit_dislis` (0x33b4d0) writes `PGM_VERSION` only for a text that `sscanf("%d")` reads as 0 or more.
        let text = manager.pgm_version_text(20);
        if text.is_some_and(|t| t.trim().parse::<i64>().is_ok_and(|v| v >= 0)) {
            crate::pgm::not_ported(
                "the line PGM_VERSION of the display list of a debug transmit (xmit_dislis)",
                0x33_b4d0,
            );
        }
    }
    let mut g_nodes: Vec<Id<GNode>> = Vec::new();
    let mut d_nodes: Vec<Id<DNode>> = Vec::new();
    let mut r_nodes: Vec<Id<RNode>> = Vec::new();
    let mut e_nodes: Vec<Id<ENode>> = Vec::new();
    let mut variables: Vec<Id<GNode>> = Vec::new();
    for &p in &s.partition_list.clone() {
        for (node, _) in s.partition_entries(p, PartKind::G) {
            if let Walked::G(g) = node {
                g_nodes.push(g);
            }
        }
        for (node, _) in s.partition_entries(p, PartKind::D) {
            if let Walked::D(d) = node {
                d_nodes.push(d);
            }
        }
        for (node, _) in s.partition_entries(p, PartKind::R) {
            if let Walked::R(r) = node {
                r_nodes.push(r);
            }
        }
        for (node, _) in s.partition_entries(p, PartKind::E) {
            if let Walked::E(e) = node {
                e_nodes.push(e);
            }
        }
        for (node, _) in s.partition_entries(p, PartKind::V) {
            if let Walked::V(v) | Walked::G(v) = node {
                variables.push(v);
            }
        }
    }
    g_nodes.sort_by_key(|&g| s.geometry(g).creation_number);
    d_nodes.sort_by_key(|&d| s.d_nodes[d].creation_number);
    r_nodes.sort_by_key(|&r| s.r_nodes[r].creation_number);
    e_nodes.sort_by_key(|&e| s.e_nodes[e].creation_number);
    variables.sort_by_key(|&v| s.geometry(v).creation_number);
    let mut ints = ListInts::default();
    let mut model_box = crate::system::prepare::Box2::UNSET;
    // Each geometry reads its value in the state of the g2 globals of its partition (geometry +8). The active g2
    // globals of the port go back to their partition after the walk.
    let owner = s.g2_owner;
    for p in s.partition_list.clone() {
        s.list_ints(p, &mut ints, false);
        s.use_g2(p);
        s.box_model(p, &mut model_box);
    }
    if s.partitions.get(owner).is_some() {
        s.use_g2(owner);
    }
    let written;
    {
        let pgm_part = manager.as_deref();
        let mut writer = nodes::Writer::new(s, &mut lines, variables, model_box, n, source);
        writer.display_list();
        writer.pgm_list(pgm_part, 0x40);
        writer.with_walk_state(|w| w.g_nodes(&g_nodes));
        writer.pgm_list(pgm_part, 0x300);
        writer.d_nodes(&d_nodes);
        writer.with_walk_state(|w| w.r_nodes(&r_nodes));
        writer.with_walk_state(|w| w.e_nodes(&e_nodes));
        // The base `xmit_preferences` (slot 17 of the manager) writes nothing: only the PGM list of the preferences.
        written = writer.pgm_list(pgm_part, 0x400);
    }
    for p in s.partition_list.clone() {
        s.list_ints(p, &mut ints, true);
    }
    // The destructor (0x337490): slot 111 of the profile manager with the byte +174, then the footer.
    if let Some(manager) = &manager {
        manager.end_pgm_xmit();
    }
    lines.footer();
    written
}

/// Stop for a node of the PGM frustum: the list functions of `debug_xmit_ostream` use the list type 1, which also
/// gives the g nodes of the PGM frustum (`collect_g_list`, 0x277980: slot 9 of the geometry, the bit 1 of +32) and
/// the d nodes of the PGM frustum in the dimension list (`list_d_nodes`, 0x277e40: the flag 0x20 of the data). The
/// writers of these nodes (for example `PGM_INTERNAL` of `xmit_gnodes`, 0x348be0) have no port. O(n) in the nodes.
///
/// # Panics
///
/// For a g node of the PGM frustum (the slots 27 and 31 of the PGM interface), or a d node of the PGM frustum with
/// no application pointer of its data (the slots 8 thru 10).
fn assert_no_pgm_frustum_nodes<F: Application>(s: &System<F>) {
    if s.g_nodes.iter().any(|(g, _)| s.geometry(g).pgm.frustum) {
        crate::pgm::not_ported(
            "the g nodes of the PGM frustum in a debug transmit (the list type 1 of collect_g_list, PGM_INTERNAL of \
             xmit_gnodes 0x348be0)",
            0x27_7980,
        );
    }
    let flag = crate::model::dimension::flags::VALUE_ARGUMENT;
    if s.d_nodes
        .iter()
        .any(|(_, d)| d.data.flags & flag != 0 && !d.data.has_app)
    {
        crate::pgm::not_ported(
            "the d nodes of the PGM frustum in a debug transmit (the list type 1 of list_d_nodes)",
            0x27_7e40,
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Return the text that `write` gives to a [`Lines`] with no flush.
    fn text(write: impl FnOnce(&mut Lines<'_>)) -> String {
        let mut out = Vec::new();
        write(&mut Lines::new(&mut out, false));
        String::from_utf8(out).expect("the writer gives UTF-8")
    }

    #[test]
    fn the_header_agrees_with_the_measured_lines() {
        let resolutions = Resolutions {
            linear: 1e-8,
            angular: 1e-8 / 1000.0,
            relative: 10.0 * f64::EPSILON,
        };
        assert_eq!(
            text(|l| write_header(l, &resolutions, 1, 1)),
            "# DCM debug transmit file. Copyright 2025 Siemens. \n\
             # DCM version 78.3.0 res_linear 1e-08 res_size 999.9999999999999 sub_version 78.3.0 \n\
             # DCM Build Date/Time Mar 27 2025 10:10:21 \n\
             # Number of partitions 1 \n\
             # Journal file command number 1 \n"
        );
        assert!(!text(|l| write_header(l, &resolutions, 0, 2)).contains("command number"));
    }

    #[test]
    fn the_entries_agree_with_the_measured_lines() {
        let out = text(|l| {
            l.separator();
            l.entry_text("CLASS", "DISPLAY_LIST 0");
            l.entry_vector("FVALUE", [6.0, 8.0]);
            l.entry_double("RES_LINEAR", 1e-8);
            l.entry_int("FDEBUG_INT", 2);
            l.entry_ints("CONTROL VERTICES", 2, 4);
            l.entry_pointer("USER_LABEL", 0xdc0_0010);
            l.entry_pointer("DCM_LABEL", 0);
            l.entry("FIS_PERIODIC");
            l.footer();
        });
        assert_eq!(
            out,
            "# \nCLASS DISPLAY_LIST 0 \nFVALUE 6 8 \nRES_LINEAR 1e-08 \nFDEBUG_INT 2 \nCONTROL VERTICES 2 4 \n\
             USER_LABEL  %0xdc00010 \nDCM_LABEL  %(nil) \nFIS_PERIODIC \n# end of data \n"
        );
    }

    #[test]
    fn a_list_breaks_before_an_item_after_the_column_79() {
        let out = text(|l| {
            l.list_head("KNOT_VECTOR");
            for knot in [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0] {
                l.list_double(knot);
            }
            l.list_end();
            l.list_head("CP_VECTORS");
            l.list_vector([0.0, 0.0]);
            l.list_vector([1.3, 2.4]);
            l.list_head("CP_FREEDOMS");
            for _ in 0..4 {
                l.list_text("DCM_BS_CP_FREEDOM_FREE");
            }
            l.list_end();
            l.list_head("N");
            l.list_int(4);
            l.list_end();
        });
        assert_eq!(
            out,
            "KNOT_VECTOR 0 0 0 0 1 1 1 1 \nCP_VECTORS 0 0\n 1.3 2.4\n\
             CP_FREEDOMS DCM_BS_CP_FREEDOM_FREE DCM_BS_CP_FREEDOM_FREE DCM_BS_CP_FREEDOM_FREE\n \
             DCM_BS_CP_FREEDOM_FREE \nN 4 \n"
        );
    }
}
