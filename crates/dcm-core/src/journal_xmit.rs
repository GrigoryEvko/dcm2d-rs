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

/// `DCM2_idim_sys_manager::debug_xmit(name, n, query, flush, not_configure_view)` (0x699be0): open the file `name`
/// for output, and write the model with [`debug_xmit_ostream`].
///
/// The original opens an `std::fstream` and does not examine it. Thus a file that does not open gives no error: the
/// writer writes to no file and gives the result of [`debug_xmit_ostream`].
///
/// # Panics
///
/// Refer to [`debug_xmit_ostream`].
pub fn debug_xmit<F: Application>(s: &mut System<F>, name: &CStr, n: i32, query: bool, flush: bool) -> bool {
    match std::fs::File::create(Path::new(OsStr::from_bytes(name.to_bytes()))) {
        Ok(file) => {
            let mut out = BufWriter::new(file);
            let written = debug_xmit_ostream(s, &mut out, n, query, flush, false, true);
            // The original closes the `filebuf` and ignores its result.
            let _ = out.flush();
            written
        }
        Err(_) => debug_xmit_ostream(s, &mut std::io::sink(), n, query, flush, false, true),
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

/// `DCM2_idim_sys_manager::debug_xmit_ostream(out, n, query, flush, end_configure, not_configure_view)` (0x694160):
/// write the model to `out`. The result is the result of the PGM list of the preferences (`xmit_pgm_list(0x400)`,
/// 0x348aa0), which is 1 with no PGM interface.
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
/// can be incorrect), and for each part of the writers with no port (task B.7, part b).
pub fn debug_xmit_ostream<F: Application>(
    s: &mut System<F>,
    out: &mut dyn Write,
    n: i32,
    query: bool,
    flush: bool,
    _end_configure: bool,
    _not_configure_view: bool,
) -> bool {
    assert!(
        query,
        "debug_xmit_ostream (0x694160) with no query (set_lists byte +172) has no port (task B.7, part b)"
    );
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
    for p in s.partition_list.clone() {
        s.list_ints(p, &mut ints, false);
        s.box_model(p, &mut model_box);
    }
    {
        let mut writer = nodes::Writer::new(s, &mut lines, variables, model_box, n);
        writer.display_list();
        writer.g_nodes(&g_nodes);
        writer.d_nodes(&d_nodes);
        writer.r_nodes(&r_nodes);
        writer.e_nodes(&e_nodes);
    }
    for p in s.partition_list.clone() {
        s.list_ints(p, &mut ints, true);
    }
    lines.footer();
    true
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
