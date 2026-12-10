//! The walks of the public nodes: `DCM_get_X_of_Y` (the manager functions 0x6975a0 thru 0x697fa0).
//!
//! A walk gives the nodes of the kind X that a node of the kind Y uses, and the application pointer of each node.
//! The C function writes the first n entries into the two arrays of the application and returns the count of all
//! the entries. A walk of this module gives the count and the entries that the original writes, each with its index
//! in the arrays. A walk sends no callback.
//!
//! The port makes no p node (task B.2): a walk to p nodes gives 0, and a walk from a p node stops with a named
//! panic.

use core::ffi::CStr;

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::System;
use super::e_node::ENode;
use super::nodes::{DNode, GNode, RNode, VNode};
use super::p_node::PNode;
use crate::model::arena::Id;

/// The task of the walks that this module does not port.
const WALKS: &str = "X.1 (part r)";

/// The type bits that the walks to g nodes skip (`DCM2_d_node::get_g` 0x289540, `DCM2_e_node::get_g` 0x28a760, and
/// `DCM2_r_node::get_g` 0x28a640): the geometry bit +28 & 0xA703800.
const INTERNAL_TYPE_BITS: u32 = 0x0A70_3800;

/// A node in the result of a walk: a node of the application.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub enum Walked {
    /// A g node
    G(Id<GNode>),
    /// A public variable (a `DCM2_variable_g_node` with an application pointer)
    V(Id<GNode>),
    /// A d node
    D(Id<DNode>),
    /// An r node
    R(Id<RNode>),
    /// An e node
    E(Id<ENode>),
    /// A p node
    P(Id<super::p_node::PNode>),
}

/// The kind of the nodes of a list function of a partition, and of the backdoors `DCM2_get_part_X_of_node`.
#[derive(Clone, Copy, PartialEq, Eq, Hash, Debug)]
pub enum PartKind {
    /// The g nodes (`list_g_nodes` 0x277c60 with the list type 0)
    G,
    /// The d nodes (`list_d_nodes` 0x277e40)
    D,
    /// The r nodes (`list_r_nodes` 0x278110)
    R,
    /// The e nodes (`list_e_nodes` 0x2783e0)
    E,
    /// The public variables (`list_v_nodes` 0x278650)
    V,
}

/// The result of a walk: the count that the C function returns, and the entries that it writes.
#[derive(Clone, PartialEq, Eq, Debug, Default)]
pub struct Walk {
    /// The count of all the entries: the result of the C function
    pub count: i32,
    /// Each entry that the original writes: the index in the two arrays, the node, and its application pointer. The
    /// node array gets the node, and the array of the application pointers gets the pointer.
    pub written: Vec<(usize, Walked, AppPtr)>,
    /// The variable of each written entry of `DCM_list_d_nodes` and `DCM_list_r_nodes`, at the same index, or `None`
    /// for a d node with no variable. Empty for the other walks.
    pub variables: Vec<Option<Walked>>,
}

impl Walk {
    /// Return the walk of a sequence of entries, of which the original writes the first `n` at the indices 0, 1, ...
    /// O(k) in the entries.
    fn first(entries: Vec<(Walked, AppPtr)>, n: i32) -> Self {
        let limit = usize::try_from(n).unwrap_or(0);
        Self {
            count: count_of(entries.len()),
            written: entries
                .into_iter()
                .take(limit)
                .enumerate()
                .map(|(index, (node, app))| (index, node, app))
                .collect(),
            variables: Vec::new(),
        }
    }

    /// Return the walk of a function with no count argument: the original writes the first entry with no test of a
    /// count. O(1).
    fn single(entry: Option<(Walked, AppPtr)>) -> Self {
        Self::first(entry.into_iter().collect(), 1)
    }
}

/// Return a count of entries as the `int` of the C interface.
fn count_of(len: usize) -> i32 {
    i32::try_from(len).expect("a walk has less than 2^31 entries")
}

/// The maximum length of a text label: 255 bytes and the zero at the end.
const LABEL_BYTES: usize = 255;

/// `D3U_text_label::set_text_label(text)` (0x330550): the label that a text gives. O(k) in the bytes of the text.
///
/// - A null text or an empty text gives no label (`None`).
/// - Else the label is the text until its first control byte (`iscntrl` of the C locale: 0 thru 31 and 127), with a
///   maximum of 255 bytes. A text that starts with a control byte gives an empty label, which is not `None`.
/// - A text of 256 bytes or more with no control byte in its first 255 bytes gives the first 252 bytes and `...`.
#[must_use]
pub fn text_label(text: Option<&CStr>) -> Option<Vec<u8>> {
    let bytes = text?.to_bytes();
    if bytes.is_empty() {
        return None;
    }
    let end = (bytes.iter().take(LABEL_BYTES))
        .position(|&byte| byte < 0x20 || byte == 0x7f)
        .unwrap_or_else(|| bytes.len().min(LABEL_BYTES));
    let mut label = bytes[..end].to_vec();
    // The original writes "..." and a zero at 252 thru 255 for each text of 256 bytes or more. A control byte before
    // 252 ends the label first, and the write goes after the end of the copy.
    if bytes.len() > LABEL_BYTES && end >= LABEL_BYTES - 3 {
        label.truncate(LABEL_BYTES - 3);
        label.extend_from_slice(b"...");
    }
    Some(label)
}

/// Stop with the name, the address, and the task of a part that the port does not have.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

impl<F: Application> System<F> {
    /// Return the walk node of a g node: [`Walked::V`] for a public variable, else [`Walked::G`]. O(1).
    fn walked_g(&self, g: Id<GNode>) -> Walked {
        if self.g_nodes[g].public_variable.is_some() {
            Walked::V(g)
        } else {
            Walked::G(g)
        }
    }

    /// Return the entry of a g node: the node and the application pointer of its geometry (`DCM2_g_node::my_app_ptr`).
    fn g_entry(&self, g: Id<GNode>) -> (Walked, AppPtr) {
        (self.walked_g(g), self.geometry(g).app)
    }

    /// `DCM2_g_node_origins::get_d` (0x279600): the d nodes of the application list of `g` (slot 3 `a_d_node` is
    /// false for an r node, measured with the oracle). A d node whose dimension data has the flag 0x20 (the PGM
    /// frustum, a d node of slot 8 of the PGM interface) is passed, unless slot 121 (`a_pgm_loop_d_node`) is true,
    /// which only a loop d node gives: the pgm seed 1482 gives no entry for such a d node. O(k) in the list.
    fn origins_d(&self, g: Id<GNode>) -> impl Iterator<Item = (Walked, AppPtr)> + '_ {
        (self.g_nodes[g].app_d_nodes.iter())
            .filter(|&&d| self.d_nodes[d].data.flags & crate::model::dimension::flags::VALUE_ARGUMENT == 0)
            .map(|&d| (Walked::D(d), self.d_nodes[d].app))
    }

    /// Slot 157 of a g node (`get_d`): `DCM2_variable_g_node::get_d` (0x28b1c0) for a public variable, else
    /// `DCM2_g_node::get_d` (0x289020). A variable first gives the d node of its dimension (the v node of the cf
    /// node +528, if slot 3 `a_d_node` is true and slot 129 `system(false)` is false), then the d node +544, which only
    /// a PGM loop d node writes (the port makes none), then its origins. The d node of `DCM_add_dv` is in the origins.
    /// O(k) in the list.
    fn slot_157(&self, g: Id<GNode>) -> Vec<(Walked, AppPtr)> {
        let dimension = (self.g_nodes[g].public_variable.as_ref()).and_then(|variable| match variable.dimension {
            Some(VNode::D(d)) => Some((Walked::D(d), self.d_nodes[d].app)),
            _ => None,
        });
        dimension.into_iter().chain(self.origins_d(g)).collect()
    }

    /// `DCM2_idim_sys_manager::get_d_of_g(g, n, ...)` (0x6977f0): slot 157 of `g`, then slot 157 of each part child
    /// of `g` in sequence. Each call writes after the entries of the calls before it. O(k) in the d nodes of `g` and
    /// of its part children.
    ///
    /// # Panics
    ///
    /// If `g` is stale. The original reads the node with no check.
    #[must_use]
    pub fn get_d_of_g(&self, g: Id<GNode>, n: i32) -> Walk {
        let mut entries = self.slot_157(g);
        for &child in &self.g_nodes[g].part_children {
            entries.extend(self.slot_157(child));
        }
        Walk::first(entries, n)
    }

    /// `DCM2_idim_sys_manager::get_d_of_v(v, n, ...)` (0x697e80): slot 157 of the node, with no part child. O(k) in
    /// the d nodes of `v`.
    ///
    /// # Panics
    ///
    /// If `v` is stale.
    #[must_use]
    pub fn get_d_of_v(&self, v: Id<GNode>, n: i32) -> Walk {
        Walk::first(self.slot_157(v), n)
    }

    /// Slot 158 of a g node (`get_r`) with the count `n`: `DCM2_variable_g_node::get_r` (0x28b380) for a public
    /// variable, else `DCM2_g_node::get_r` (0x289040), which walks the origins (`DCM2_g_node_origins::get_r`,
    /// 0x279750). A variable gives only the r node of its dimension (slot 7 `a_r_node` true and slot 129 false), and
    /// it writes that entry with no test of `n`. O(k) in the r nodes of `g`.
    fn slot_158(&self, g: Id<GNode>, n: i32) -> Walk {
        if let Some(variable) = &self.g_nodes[g].public_variable {
            let r = match variable.dimension {
                Some(VNode::R(r)) => Some((Walked::R(r), self.r_nodes[r].app)),
                _ => None,
            };
            return Walk::single(r);
        }
        let entries = (self.g_nodes[g].app_r_nodes.iter()).map(|&r| (Walked::R(r), self.r_nodes[r].app));
        Walk::first(entries.collect(), n)
    }

    /// `DCM2_idim_sys_manager::get_r_of_g(g, n, ...)` (0x697990): slot 158 of `g`. The manager walks no part child.
    /// O(k) in the r nodes of `g`.
    ///
    /// # Panics
    ///
    /// If `g` is stale.
    #[must_use]
    pub fn get_r_of_g(&self, g: Id<GNode>, n: i32) -> Walk {
        self.slot_158(g, n)
    }

    /// `DCM2_idim_sys_manager::get_r_of_v(v, ...)` (0x697ec0): slot 158 of the node with the count 0
    /// (`DCM2_idimension_system::get_r_of_v`, 0x2790b0). Thus a variable writes its r node, and a g node writes no
    /// entry. O(k) in the r nodes of `v`.
    ///
    /// # Panics
    ///
    /// If `v` is stale.
    #[must_use]
    pub fn get_r_of_v(&self, v: Id<GNode>) -> Walk {
        self.slot_158(v, 0)
    }

    /// The e nodes of the g node terms of `g`: the cf list +344 of `DCM2_g_node::get_e` (0x289060), with one entry
    /// for each e node that slot 129 (`system(false)`) does not skip. The cf list holds the newest cf node first, thus
    /// the port gives the e nodes in the opposite order of their creation numbers. O(e·t) in the e nodes and their
    /// terms.
    fn g_term_equations(&self, g: Id<GNode>) -> Vec<(Walked, AppPtr)> {
        let mut equations: Vec<_> = (self.e_nodes.iter())
            .filter(|(_, node)| node.terms.iter().any(|t| t.variable == g && t.component.is_some()))
            .map(|(e, node)| (node.creation_number, e))
            .collect();
        equations.sort_by_key(|&(number, _)| core::cmp::Reverse(number));
        (equations.into_iter())
            .map(|(_, e)| (Walked::E(e), self.e_nodes[e].app()))
            .collect()
    }

    /// Slot 159 of a g node (`get_e`): `DCM2_variable_g_node::get_e` (0x28b420) for a public variable, else
    /// `DCM2_g_node::get_e` (0x289060). A variable gives the e node of each cf node of its cf list (+344), from the
    /// head ([`Self::public_cf_list`]: the active cf nodes, the last move first, then the passive cf nodes), with no
    /// test of the passive flag. In the `api` session of the seed 896, the original gives the e node of a term that
    /// `DCM_add_v_to_e_value` added last after an older e node. A g node gives the e nodes of its g node terms. If it has none, the original
    /// walks the split children of the split parent data (+112, its +16) until one of them gives an entry. A node with
    /// no split child has no such data. O(e·t) in the e nodes and their terms.
    ///
    /// # Panics
    ///
    /// For a node with split children and no g node term: the port does not have the walk of the children (task X.1,
    /// part r).
    fn slot_159(&self, g: Id<GNode>) -> Vec<(Walked, AppPtr)> {
        if self.g_nodes[g].public_variable.is_some() {
            // The walk keeps the sequence of the cf list (slot 4 of the v node of each cf node selects the e nodes):
            // a passify moves a cf node to the tail, and an activate moves it to the head.
            return (self.public_cf_list(g).into_iter())
                .filter_map(|(cf, _)| match cf {
                    super::variable_solve::Cf::Equation(e) => Some((Walked::E(e), self.e_nodes[e].app())),
                    _ => None,
                })
                .collect();
        }
        let entries = self.g_term_equations(g);
        let split = self
            .split_nodes
            .children
            .get(&g)
            .is_some_and(|children| !children.is_empty());
        if entries.is_empty() && split {
            not_ported("the split children in DCM2_g_node::get_e", 0x28_9060, WALKS);
        }
        entries
    }

    /// `DCM2_idim_sys_manager::get_e_of_g(g, n, ...)` (0x6979d0): slot 159 of `g`, then slot 159 of each part child.
    /// O(e·t) in the e nodes and their terms, for each node.
    ///
    /// # Panics
    ///
    /// If `g` is stale.
    #[must_use]
    pub fn get_e_of_g(&self, g: Id<GNode>, n: i32) -> Walk {
        let mut entries = self.slot_159(g);
        for &child in &self.g_nodes[g].part_children {
            entries.extend(self.slot_159(child));
        }
        Walk::first(entries, n)
    }

    /// `DCM2_idim_sys_manager::get_e_of_v(v, n, ...)` (0x697ef0): slot 159 of the node, with no part child. O(e·t).
    ///
    /// # Panics
    ///
    /// If `v` is stale.
    #[must_use]
    pub fn get_e_of_v(&self, v: Id<GNode>, n: i32) -> Walk {
        Walk::first(self.slot_159(v), n)
    }

    /// Return `true` if a walk to g nodes keeps `g`: slot 55 (`system(false)`) is false, and the type bit of the
    /// geometry has no bit of 0xA703800. O(k) in the copies of the geometry.
    fn application_g(&self, g: Id<GNode>) -> bool {
        // A geometry of slot 27 of the PGM interface (the bit 0 of +32 clear, the bit 1 or 2 set) is not a system node,
        // but the walks leave it out: measured in the pgm seed 158, `list_g_nodes` (slot 57 of the g node in
        // `collect_g_list`, 0x277980) does not count it.
        let mut id = self.g_nodes[g].geometry;
        while let Some(original) = self.geometries[id].original {
            id = original;
        }
        !self.system_node(g) && !self.geometries[id].internal && self.geometry(g).type_bit & INTERNAL_TYPE_BITS == 0
    }

    /// Slot 307 of a d node (`get_g`) with no part parent: the g nodes of the d node, in the sequence that the
    /// original writes them. g1 and g2 are the g nodes of the bonds at the construction (+256 and +264,
    /// [`Self::initial_g_node`]), also when a split of the solve moved a bond onto a split child. O(d) in the depth of
    /// the split children.
    ///
    /// - `DCM2_d_node::get_g` (0x289540): g1, g2, and the line of a directed distance of the types 2 and 3. Each one
    ///   that [`Self::application_g`] keeps. g2 is not in the result if it is g1.
    /// - `DCM2_symmetric_d_node::get_g` (0x289e40) and `DCM2_midpoint_d_node::get_g` (0x289b40): g1, g2, and g3 (+312
    ///   or +320) with no filter. g3 is not in the result if it is g1 or g2, or if slot 55 of g3 is true. The same for
    ///   `DCM2_arc_length_d_node::get_g` (0x284360) with the circle (+312), and for `DCM2_patterned_d_node::get_g`
    ///   (0x289cc0) with the pattern node (+312).
    /// - `DCM2_equal_dimension_d_node::get_g` (0x2897b0) of an EQUAL_DISTANCE: [`Self::equal_dimension_g`].
    ///
    /// # Panics
    ///
    /// For a directed distance with a line, and for a class with a different override of slot 307: the port does not
    /// have these walks (task X.1, part r).
    pub(crate) fn d_node_g(&self, d: Id<DNode>) -> Vec<Id<GNode>> {
        let node = &self.d_nodes[d];
        let [g1, g2] = node.bonds.map(|h| self.initial_g_node(h));
        match node.kind.0 {
            // `DCM2_arc_length_d_node::get_g` (0x284360) has the same rule for its circle (+312, slot 178).
            9 | 14 | 31 => {
                let g3 = node.extra[0].filter(|&g3| g3 != g1 && g3 != g2 && !self.system_node(g3));
                [g1, g2].into_iter().chain(g3).collect()
            }
            // `DCM2_patterned_d_node::get_g` (0x289cc0): g1, g2, and the pattern node (+312) with no filter. The
            // pattern node is not in the result if it is g1 or g2, or if slot 55 (`system(false)`) of it is true.
            16 if self.patterned_d(d).is_some() => {
                let g3 = self
                    .patterned_d(d)
                    .map(|data| data.pattern)
                    .filter(|&g3| g3 != g1 && g3 != g2 && !self.system_node(g3));
                [g1, g2].into_iter().chain(g3).collect()
            }
            13 => self.equal_dimension_g(d),
            16 | 17 | 26 | 30 => not_ported(
                &format!(
                    "the override of DCM2_d_node::get_g (slot 307) for the d node type {}",
                    node.kind.0
                ),
                0x28_9540,
                WALKS,
            ),
            kind => {
                if (kind == 0 || kind == 38) && node.data.directed.is_some_and(|record| matches!(record.kind, 2 | 3)) {
                    not_ported(
                        "the line of a directed distance in DCM2_d_node::get_g",
                        0x28_9540,
                        WALKS,
                    );
                }
                let mut out = Vec::new();
                for (index, g) in [g1, g2].into_iter().enumerate() {
                    if self.application_g(g) && !(index == 1 && g2 == g1) {
                        out.push(g);
                    }
                }
                out
            }
        }
    }

    /// `DCM2_equal_dimension_d_node::get_g` (0x2897b0) of the EQUAL_DISTANCE `d`: g1 and g2 (+256 and +264) with no
    /// filter, then g3 and g4 (+312 and +320, [`super::nodes::DNode::extra`]). O(1).
    ///
    /// - g3 that is not null and is not g1 or g2 takes the third place. The count is 3, or 2 if slot 55 of g3
    ///   (`system(false)`) is true. If g4 is not null, not g1, g2, or g3, and slot 55 of g4 is false, the count
    ///   increases by 1 and g4 takes the fourth place. Thus a system g3 with such a g4 gives g1, g2, and g3.
    /// - Else g4 that is not null, not g1 or g2, and not a system node takes the third place, and the count is 3.
    ///   Else the count is 2.
    fn equal_dimension_g(&self, d: Id<DNode>) -> Vec<Id<GNode>> {
        let node = &self.d_nodes[d];
        let [g1, g2] = node.bonds.map(|h| self.initial_g_node(h));
        let [g3, g4] = node.extra;
        let g4 = g4.filter(|&g4| g4 != g1 && g4 != g2);
        match g3.filter(|&g3| g3 != g1 && g3 != g2) {
            Some(g3) => {
                let mut count = 3 - usize::from(self.system_node(g3));
                let mut out = vec![g1, g2, g3];
                if let Some(g4) = g4.filter(|&g4| g4 != g3 && !self.system_node(g4)) {
                    count += 1;
                    out.push(g4);
                }
                out.truncate(count);
                out
            }
            None => [g1, g2]
                .into_iter()
                .chain(g4.filter(|&g4| !self.system_node(g4)))
                .collect(),
        }
    }

    /// `DCM2_idim_sys_manager::get_g_of_d(d, n, ...)` (0x697be0): slot 307 of the d node, then slot 316
    /// (`part_parent`) replaces each written node. The application pointers stay those of the nodes before the
    /// replacement. O(1).
    ///
    /// # Panics
    ///
    /// If `d` is stale, or for a walk of slot 307 (`d_node_g`) that the port does not have.
    #[must_use]
    pub fn get_g_of_d(&self, d: Id<DNode>, n: i32) -> Walk {
        let entries = (self.d_node_g(d).into_iter()).map(|g| self.g_entry(g)).collect();
        self.with_part_parents(Walk::first(entries, n))
    }

    /// `DCM2_idim_sys_manager::get_g_of_d(d, n, ...)` (0x697be0) of the PGM loop d node `h`: slot 307 of the node
    /// (`DCM2_pgm_loop_d_node::get_g`, 0x82adf0), then slot 316 (`part_parent`) replaces each written node, as in
    /// [`Self::get_g_of_d`]. O(e) in the edges.
    ///
    /// `stack_unique_rim_gnodes` (0x82a8f0) walks the edges (+352) from the first: the start point (+16) if it has
    /// one, the curve (+32), and the end point (+24) if it has one, each one time (a flag). The nodes come from the top
    /// of the stack, thus in the reverse sequence, with their application pointers (`DCM2_g_node::my_app_ptr`). The
    /// count is the count of the stack.
    ///
    /// # Panics
    ///
    /// For a node with no edges (`DCM2_high_level_pgm_d_node::get_g`, 0x80db20, asks slot 120 of the profile
    /// manager), and for an edge with no curve.
    #[must_use]
    pub fn get_g_of_loop_d(&self, h: Id<crate::pgm::loops::HighLevelD>, n: i32) -> Walk {
        let edges = &self.pgm.node(h).edges;
        assert!(
            !edges.is_empty(),
            "DCM2_high_level_pgm_d_node::get_g (0x80db20) of a loop d node with no edges (slot 120 of the profile \
             manager) has no port (task C.1mg)"
        );
        let mut stack: Vec<Id<GNode>> = Vec::new();
        for e in edges {
            let curve = e
                .curve
                .expect("stack_unique_rim_gnodes (0x82a8f0) reads the curve (+32) of each edge with no test");
            for g in [e.start, Some(curve), e.end].into_iter().flatten() {
                if !stack.contains(&g) {
                    stack.push(g);
                }
            }
        }
        let entries = stack.into_iter().rev().map(|g| self.g_entry(g)).collect();
        self.with_part_parents(Walk::first(entries, n))
    }

    /// Replace each written g node of a walk with its part parent (slot 316, 0x7974e0), as the managers of
    /// `get_g_of_d`, `get_g_of_e`, and `get_g_of_g` do. O(k) in the entries.
    fn with_part_parents(&self, mut walk: Walk) -> Walk {
        for (_, node, _) in &mut walk.written {
            if let Walked::G(g) = *node {
                *node = self.walked_g(self.part_parent(g));
            }
        }
        walk
    }

    /// `DCM2_idim_sys_manager::get_g_of_r(r, ...)` (0x697d20): `DCM2_r_node::get_g` (0x28a640) gives the g node of
    /// the r node (+240, through its slot 62), if slot 55 of it is false and its type bit has no bit of 0xA703800.
    /// The manager replaces no node. O(1).
    ///
    /// # Panics
    ///
    /// If `r` is stale.
    #[must_use]
    pub fn get_g_of_r(&self, r: Id<RNode>) -> Walk {
        let g = self.r_nodes[r].g_node;
        Walk::single(self.application_g(g).then(|| self.g_entry(g)))
    }

    /// `DCM2_e_node::get_g` (0x28a760): the g node of each term that is not a variable (slot 309 false), through
    /// slot 62 of the node, if [`Self::application_g`] keeps it and no entry before it has the same node. The terms
    /// go from the index 0 of the term stack (+240). O(t²) in the terms.
    fn e_node_g(&self, e: Id<ENode>) -> Vec<Id<GNode>> {
        let mut out = Vec::new();
        for term in &self.e_nodes[e].terms {
            let g = term.variable;
            if self.g_nodes[g].public_variable.is_none() && self.application_g(g) && !out.contains(&g) {
                out.push(g);
            }
        }
        out
    }

    /// `DCM2_idim_sys_manager::get_g_of_e(e, n, ...)` (0x697d80): `DCM2_e_node::get_g` (`e_node_g`), then slot 316 replaces each
    /// written node. O(t²) in the terms.
    ///
    /// # Panics
    ///
    /// If `e` is stale.
    #[must_use]
    pub fn get_g_of_e(&self, e: Id<ENode>, n: i32) -> Walk {
        let entries = (self.e_node_g(e).into_iter()).map(|g| self.g_entry(g)).collect();
        self.with_part_parents(Walk::first(entries, n))
    }

    /// `DCM2_e_node::get_v` (0x28aae0) for `DCM2_idim_sys_manager::get_v_of_e(e, n, ...)` (0x697e00): the variable of
    /// each term that is a variable (slot 309 true), if slot 55 of it is false and no entry before it has the same
    /// variable. O(t²) in the terms.
    ///
    /// # Panics
    ///
    /// If `e` is stale.
    #[must_use]
    pub fn get_v_of_e(&self, e: Id<ENode>, n: i32) -> Walk {
        let mut variables = Vec::new();
        for term in &self.e_nodes[e].terms {
            let v = term.variable;
            if self.g_nodes[v].public_variable.is_some() && !self.system_node(v) && !variables.contains(&v) {
                variables.push(v);
            }
        }
        let entries = (variables.into_iter()).map(|v| self.g_entry(v)).collect();
        Walk::first(entries, n)
    }

    /// Return the public variable whose dimension is `node` (`DCM2_v_node::variable_g`): the variable of the cf node
    /// +128 of the dimension. A d node reads `System::dimension_variables`, and an r node its field
    /// [`RNode::variable`](super::nodes::RNode::variable). `add_radius_variable` gives a second add the same variable,
    /// thus an r node has one variable at most. O(1).
    fn dimension_variable(&self, node: VNode) -> Option<Id<GNode>> {
        match node {
            VNode::D(d) => self.dimension_variables.get(&d).copied(),
            VNode::R(r) => self.r_nodes[r].variable,
        }
    }

    /// `DCM2_idim_sys_manager::get_v_of_d(d, ...)` (0x697c60): `DCM2_d_node::get_v` (0x28a2e0) gives the variable of
    /// the first cf node of the d node (+128), with no filter. O(n) in the g nodes.
    ///
    /// # Panics
    ///
    /// If `d` is stale, or if two variables have the same dimension.
    #[must_use]
    pub fn get_v_of_d(&self, d: Id<DNode>) -> Walk {
        let _ = &self.d_nodes[d];
        let v = self.dimension_variable(VNode::D(d));
        Walk::single(v.map(|v| self.g_entry(v)))
    }

    /// `DCM2_idim_sys_manager::get_v_of_r(r, ...)` (0x697d50): `DCM2_r_node::get_v` (0x28a6f0), the same steps as
    /// [`Self::get_v_of_d`]. O(n) in the g nodes.
    ///
    /// # Panics
    ///
    /// If `r` is stale, or if two variables have the same dimension.
    #[must_use]
    pub fn get_v_of_r(&self, r: Id<RNode>) -> Walk {
        let _ = &self.r_nodes[r];
        let v = self.dimension_variable(VNode::R(r));
        Walk::single(v.map(|v| self.g_entry(v)))
    }

    /// The g nodes of the origins of `g` for `DCM2_g_node_origins::get_g` (0x2798d0): the nodes of the application g
    /// list with no flag, then slot 307 of each d node (slot 3 is false for an r node), with no node that has the flag
    /// and not `g`. Each new node gets the flag. O(k) in the nodes and the d nodes of `g`.
    ///
    /// # Panics
    ///
    /// For a node of the application g list with the flag before the last node of the list (task X.1, part r).
    fn origins_g(&self, g: Id<GNode>, flagged: &mut Vec<Id<GNode>>) -> Vec<Id<GNode>> {
        let mut out = Vec::new();
        // The first loop of 0x2798d0: the application g list (+40, the pattern nodes of a reference and the points of
        // a conic), in its sequence, with no test of `g`. The original writes the entry of the node at the index of
        // the node in the list (not at the count of the entries), thus a node with the flag before a new node would
        // leave a hole in the output arrays.
        for (index, &m) in self.g_nodes[g].app_g_nodes.iter().enumerate() {
            if flagged.contains(&m) {
                assert!(
                    index + 1 == self.g_nodes[g].app_g_nodes.len(),
                    "a flagged node before the end of the application g list of DCM2_g_node_origins::get_g \
                     (0x2798d0) leaves a hole in the output arrays: task X.1 (part r)"
                );
                continue;
            }
            flagged.push(m);
            out.push(m);
        }
        for &d in &self.g_nodes[g].app_d_nodes {
            for other in self.d_node_g(d) {
                if other != g && !flagged.contains(&other) {
                    flagged.push(other);
                    out.push(other);
                }
            }
        }
        out
    }

    /// Slot 156 of a set g node (`DCM2_set_g_node::get_g`, 0x288da0): the application members (+552, the count +560)
    /// in their sequence. A member that is a system node (slot 55 with `false`), that has a type bit of 0xA703800,
    /// or that has the flag gives nothing. Each other member gets the flag. The set walks no d node. O(m) in the
    /// members, times the flagged nodes.
    fn set_get_g(&self, members: &[Id<GNode>], flagged: &mut Vec<Id<GNode>>) -> Vec<Id<GNode>> {
        let mut out = Vec::new();
        for &m in members {
            if self.system_node(m) || self.geometry(m).type_bit & 0xA70_3800 != 0 || flagged.contains(&m) {
                continue;
            }
            flagged.push(m);
            out.push(m);
        }
        out
    }

    /// Slot 156 of a g node (`get_g` with a flag and a stack) for `DCM2_g_node_data::get_g` (0x287f50): the g nodes
    /// of the lists +192 of its split children (the last child first) and of the node, then the origins (0x2798d0,
    /// [`Self::origins_g`]): the application g list (+40), then the g nodes of the d nodes. A set g node of the
    /// application has its own override ([`Self::set_get_g`]). An offset curve (`DCM2_offset_g_node_data::get_g`,
    /// 0x288640) gives its offset list +192, then its parent (+32), then the origins. Measured in the `api` session of
    /// the seed 1104: `DCM_get_g_of_g` of an offset curve gives its parent. O(k) in the d nodes of `g`.
    ///
    /// # Panics
    ///
    /// For an offset curve with a split child, for a class with a different override of slot 156 (a resolved set, a
    /// copy, or a pattern node), and for the panics of [`Self::origins_g`]: the port does not have these walks (task
    /// X.1, part r).
    fn slot_156(&self, g: Id<GNode>, flagged: &mut Vec<Id<GNode>>) -> Vec<Id<GNode>> {
        let node = &self.g_nodes[g];
        if let Some(data) = node.app_set.as_deref() {
            return self.set_get_g(&data.app_members, flagged);
        }
        if node.set.is_some() || node.pattern.is_some() || node.pattern_2d.is_some() {
            not_ported("an override of DCM2_g_node::get_g (slot 156)", 0x28_3470, WALKS);
        }
        let mut out = Vec::new();
        let offset = node.offset_parent.is_some();
        // `DCM2_g_node_data::get_g` (0x287f50) pushes the node and then each split child (`DCM2_g_node::child(i)`,
        // 0x9b2eb0, the index 0 first) onto a stack, and reads the offset list +192 of each node from the top: the
        // last child first, the node last.
        let children = self.split_nodes.children.get(&g).map_or(&[][..], Vec::as_slice);
        assert!(
            !offset || children.is_empty(),
            "the split children of an offset curve in DCM2_offset_g_node_data::get_g (0x288640) come with task X.1 \
             (part r)"
        );
        // The offset list +192: `DCM2_g_node_data::get_g` skips a system node (slot 55 with `false`), and
        // `DCM2_offset_g_node_data::get_g` (0x288640) tests only the flag.
        for &n in children.iter().rev().chain(std::iter::once(&g)) {
            for &o in &self.g_nodes[n].offsets {
                if (offset || !self.system_node(o)) && !flagged.contains(&o) {
                    flagged.push(o);
                    out.push(o);
                }
            }
        }
        // `DCM2_offset_g_node_data::get_g` then gives the parent of the offset curve (+32), if it has no flag.
        if let Some(parent) = node.offset_parent
            && !flagged.contains(&parent)
        {
            flagged.push(parent);
            out.push(parent);
        }
        out.extend(self.origins_g(g, flagged));
        out
    }

    /// `DCM2_idim_sys_manager::get_g_of_g(g, n, ...)` (0x697580): slot 156 of `g`, then slot 156 of each part child
    /// with the same flag, then slot 316 replaces each written node. O(k) in the d nodes of `g` and of its part
    /// children, times the entries.
    ///
    /// # Panics
    ///
    /// If `g` is stale, or for a walk of slot 156 (`slot_156`) that the port does not have.
    #[must_use]
    pub fn get_g_of_g(&self, g: Id<GNode>, n: i32) -> Walk {
        let mut flagged = Vec::new();
        let mut nodes = self.slot_156(g, &mut flagged);
        for &child in &self.g_nodes[g].part_children {
            nodes.extend(self.slot_156(child, &mut flagged));
        }
        let entries = (nodes.into_iter()).map(|g| self.g_entry(g)).collect();
        self.with_part_parents(Walk::first(entries, n))
    }

    /// `DCM2_idim_sys_manager::get_s_of_g(g, ...)` (0x697bb0): slot 162 of `g` (`DCM2_g_node::get_s`, 0x289520)
    /// gives the set of the origins (+8, `DCM2_g_node_origins::get_s`, 0x279830), which `DCM2_g_node_origins::add_set`
    /// (0x2795b0) of `DCM_move_to_set` writes ([`GNode::original_set`]). The result is 1 with the set and its
    /// application pointer (`my_app_ptr`), else 0. O(1).
    ///
    /// # Panics
    ///
    /// If `g` is stale.
    ///
    /// [`GNode::original_set`]: super::nodes::GNode::original_set
    #[must_use]
    pub fn get_s_of_g(&self, g: Id<GNode>) -> Walk {
        match self.g_nodes[g].original_set {
            Some(set) => Walk::first(vec![self.g_entry(set)], 1),
            None => Walk::default(),
        }
    }

    /// Return the entry of the p node `p`: the node and its application pointer (+192). O(1).
    fn p_entry(&self, p: Id<PNode>) -> (Walked, AppPtr) {
        (Walked::P(p), self.p_nodes.nodes[p].app)
    }

    /// `DCM2_idim_sys_manager::get_p_of_g(g, n, ...)` (0x697b70): slot 160 of `g` in its partition
    /// (`DCM2_g_node::get_p`, 0x289420) gives the p nodes of the list +184, from the head, with the application bit
    /// (bit 0 of +184). The original writes the entry k if k < n, and counts all. O(n) in the p nodes of `g`.
    ///
    /// # Panics
    ///
    /// If `g` is stale.
    #[must_use]
    pub fn get_p_of_g(&self, g: Id<GNode>, n: i32) -> Walk {
        let _ = &self.g_nodes[g];
        let entries = (self.p_nodes_of_g(g).into_iter())
            .filter(|&p| self.p_nodes.nodes[p].flags & super::p_node::APPLICATION != 0)
            .map(|p| self.p_entry(p))
            .collect();
        Walk::first(entries, n)
    }

    /// `DCM2_idim_sys_manager::get_p_of_d(d, n, ...)` (0x697c90): slot 309 of `d` in its partition. The original writes
    /// the entry k if k < n, and counts all. O(1).
    ///
    /// - `DCM2_d_node::get_p` (0x28a350): the p node of the first bond (+88), then of the second bond, if the bond has
    ///   one and `DCM2_p_node::system_for_PGM(false)` (0x853160) gives `false`: bit 3 of +184 (a p node of
    ///   `parameter_node`) is set.
    /// - `DCM2_equal_parameter_d_node::get_p` (0x28a5c0) of an EQUAL_PARAMETER of `DCM_add_dp`: its two p nodes (+328
    ///   and +336) that have the application bit (bit 0 of +184).
    ///
    /// # Panics
    ///
    /// If `d` is stale.
    #[must_use]
    pub fn get_p_of_d(&self, d: Id<DNode>, n: i32) -> Walk {
        let entries = if let Some(equal) = self.p_nodes.equal_parameters.get(&d) {
            (equal.p_nodes.iter())
                .filter(|&&p| self.p_nodes.nodes[p].flags & super::p_node::APPLICATION != 0)
                .map(|&p| self.p_entry(p))
                .collect()
        } else {
            (self.d_nodes[d].bonds.iter())
                .filter_map(|h| self.p_nodes.by_bond.get(h).copied())
                .filter(|&p| self.p_nodes.nodes[p].flags & super::p_node::ASKED != 0)
                .map(|p| self.p_entry(p))
                .collect()
        };
        Walk::first(entries, n)
    }

    /// `DCM2_idim_sys_manager::get_p_of_e(e, n, ...)` (0x697e40): `DCM2_e_node::get_p` (0x28ae50) gives the p nodes of
    /// the terms (the stack +248, from its top: the newest term first). The original writes the entry k if k < n, and
    /// counts all. O(t²) in the terms.
    ///
    /// A term gives its p node if the d node of the bond of the p node (+112, its +56) is not a system d node (slot
    /// 129 with `false`), the g node of the p node (`parametric`) is not a system node (slot 55 with `false`), the p
    /// node has the application bit (bit 0 of +184), and it has no flag: a p node of two terms gives one entry.
    ///
    /// # Panics
    ///
    /// If `e` is stale.
    #[must_use]
    pub fn get_p_of_e(&self, e: Id<ENode>, n: i32) -> Walk {
        let _ = &self.e_nodes[e];
        let mut flagged: Vec<Id<PNode>> = Vec::new();
        for &p in self.p_nodes.e_terms.get(&e).map_or(&[][..], Vec::as_slice) {
            let node = &self.p_nodes.nodes[p];
            if self.d_system(self.bonds[node.bond].d_node)
                || self.system_node(self.parametric(p))
                || node.flags & super::p_node::APPLICATION == 0
                || flagged.contains(&p)
            {
                continue;
            }
            flagged.push(p);
        }
        Walk::first(flagged.into_iter().map(|p| self.p_entry(p)).collect(), n)
    }

    /// Return the g lists of the partition `p` in the sequence of the list walks: the lists +56 thru +96. The port
    /// keeps only the unknown list (+56), the resolved list (+72), and the unresolved list (+80): the lists +64, +88,
    /// and +96 are empty outside a solve. O(1).
    fn partition_g_lists(&self, p: Id<super::Partition>) -> [Id<crate::model::list::NodeList<GNode>>; 3] {
        let partition = &self.partitions[p];
        [partition.unknown, partition.resolved, partition.unresolved]
    }

    /// Return the nodes of the g lists of the partition `p` ([`Self::partition_g_lists`]), in sequence. O(n) in the
    /// g nodes and the members of the sets.
    ///
    /// `list_g_nodes_in_list` (0x277b00) reads each list from its head (`collect_g_list`, 0x277980), and then each
    /// set of that list (the type bits 0x4000380), from the head of the list: the member list of the set (+536,
    /// slot 26 of slot 228 `set_gnode`), and then the dormant list of the set (+544) if it has one. The port has no
    /// dormant list of a set (`DCM2_g_node::make_dormant` of a member stops). A member that is a set adds no members.
    ///
    /// # Panics
    ///
    /// For a node with the type bits of a set that is not a set of the application (slot 228 is not ported for it).
    fn listed_g_nodes(&self, p: Id<super::Partition>) -> Vec<Id<GNode>> {
        // The dormant list (+96) is the last list of the walk.
        let dormant = self.partitions[p].dormant;
        let mut nodes = Vec::new();
        for list in self.partition_g_lists(p).into_iter().chain(dormant) {
            let listed = crate::model::list::nodes_of(&self.g_nodes, &self.g_lists, list);
            nodes.extend(listed.iter().copied());
            for &g in &listed {
                if self.geometry(g).type_bit & 0x0400_0380 == 0 {
                    continue;
                }
                if !self.is_app_set(g) {
                    not_ported(
                        "slot 228 of a set that is not a set g node in list_g_nodes_in_list",
                        0x27_7b00,
                        WALKS,
                    );
                }
                nodes.extend(self.set_members(g));
            }
        }
        nodes
    }

    /// The entries of one partition `p` of the list functions of the partition (`list_g_nodes` 0x277c60 with the list
    /// type 0, `list_d_nodes` 0x277e40, `list_r_nodes` 0x278110, `list_e_nodes` 0x2783e0, `list_v_nodes` 0x278650),
    /// for the nodes of `kind`. Refer to the functions `list_of_*` for the filters. O(n) in the nodes of the
    /// partition.
    #[must_use]
    pub fn partition_entries(&self, p: Id<super::Partition>, kind: PartKind) -> Vec<(Walked, AppPtr)> {
        let partition = &self.partitions[p];
        match kind {
            PartKind::G => (self.listed_g_nodes(p).into_iter())
                .filter(|&g| self.part_parent(g) == g && self.application_g(g))
                .map(|g| self.g_entry(g))
                .collect(),
            PartKind::V => (self.listed_g_nodes(p).into_iter())
                .filter(|&v| self.g_nodes[v].public_variable.is_some() && !self.system_node(v))
                .map(|v| self.g_entry(v))
                .collect(),
            PartKind::D => {
                let mut entries = Vec::new();
                for (list, external) in [(partition.dimensions, true), (partition.system_dimensions, false)] {
                    for d in crate::model::list::nodes_of(&self.d_nodes, &self.d_lists, list) {
                        let data = &self.d_nodes[d].data;
                        if data.has_app
                            || (external && data.flags & crate::model::dimension::flags::VALUE_ARGUMENT == 0)
                        {
                            entries.push((Walked::D(d), self.d_nodes[d].app));
                        }
                    }
                }
                entries
            }
            PartKind::R => {
                let mut entries = Vec::new();
                for list in [partition.radii, partition.system_radii].into_iter().flatten() {
                    let listed = crate::model::list::nodes_of(&self.r_nodes, &self.r_lists, list);
                    entries.extend(
                        (listed.into_iter())
                            .filter(|&r| self.r_nodes[r].data.has_app)
                            .map(|r| (Walked::R(r), self.r_nodes[r].app)),
                    );
                }
                entries
            }
            PartKind::E => partition.equations.map_or_else(Vec::new, |list| {
                let listed = crate::model::list::nodes_of(&self.e_nodes, &self.e_lists, list);
                (listed.into_iter())
                    .map(|e| (Walked::E(e), self.e_nodes[e].app()))
                    .collect()
            }),
        }
    }

    /// Return the entries of `kind` of each partition from the head of the list of the manager (+24). O(n).
    fn all_partition_entries(&self, kind: PartKind) -> Vec<(Walked, AppPtr)> {
        (self.partition_list.iter())
            .flat_map(|&p| self.partition_entries(p, kind))
            .collect()
    }

    /// `DCM2_idim_sys_manager::get_part_X_of_node(node, nodes, apps)` (0x6981c0, 0x698310, 0x698460, 0x6985b0,
    /// 0x6986f0) of the backdoors `DCM2_get_part_X_of_node`: the entries of `kind` of the partition of `node` (slot 28,
    /// `idim_sys`), and for a g node or a variable (slot 5, `a_g_node`) the entries of the partition of each part child
    /// in the sequence of its part children. The original writes all entries (it has no count argument), and two part
    /// children of one partition give its entries two times. The result is the count of all entries. O(n) in the nodes
    /// of the partitions.
    ///
    /// Slot 28 of an r node is the partition of its circle (+240), and slot 28 of a d node or an e node is the owner of
    /// its list.
    ///
    /// # Panics
    ///
    /// If the node is stale.
    #[must_use]
    pub fn part_nodes(&self, node: Walked, kind: PartKind) -> Walk {
        let p = match node {
            Walked::R(r) => self.partition_of(self.r_nodes[r].g_node),
            _ => self.partition_of_walked(node),
        };
        let mut entries = self.partition_entries(p, kind);
        if let Walked::G(g) | Walked::V(g) = node {
            for &child in &self.g_nodes[g].part_children {
                entries.extend(self.partition_entries(self.partition_of(child), kind));
            }
        }
        Walk::first(entries, i32::MAX)
    }

    /// `DCM2_my_partition(g, out)` (0x2b2960): `DCM2_idimension_system::my_partition(out)` (0x2b26c0) of the partition
    /// of `g` (slot 28). The walk takes the nodes of the lists +56, +72, and +80 that are not system nodes (slot 55) and
    /// have no type bit of 0xA703800, with no test of the part parent, onto a stack. The result is the application pointer of the geometry of each node
    /// (slot 10 of the geometry, +40) in the sequence of the pops: the reverse of the walk. The count is the length.
    /// O(n) in the g nodes of the partition.
    ///
    /// # Panics
    ///
    /// If `g` is stale.
    #[must_use]
    pub fn my_partition(&self, g: Id<GNode>) -> Vec<AppPtr> {
        let p = self.partition_of(g);
        let mut walked: Vec<AppPtr> = (self.partition_g_lists(p).into_iter())
            .flat_map(|list| crate::model::list::nodes_of(&self.g_nodes, &self.g_lists, list))
            .filter(|&node| self.application_g(node))
            .map(|node| self.geometry(node).app)
            .collect();
        walked.reverse();
        walked
    }

    /// `DCM2_idim_sys_manager::list_g_nodes(n, ...)` (0x693d40) with the list type 0: `collect_g_list` (0x277980)
    /// for each g list of each partition (`listed_g_nodes`). A node is in the result if it is its own part parent (slot 316),
    /// slot 57 is false (the port uses slot 55, `system(false)`), and its type bit has no bit of 0xA703800. The
    /// original writes the entry k if k < n. O(n) in the g nodes.
    #[must_use]
    pub fn list_of_g_nodes(&self, n: i32) -> Walk {
        Walk::first(self.all_partition_entries(PartKind::G), n)
    }

    /// `DCM2_idim_sys_manager::list_v_nodes(n, ...)` (0x693fa0): `list_v_nodes_in_list` (0x278460) for each list of
    /// each g list of each partition (`listed_g_nodes`). A node is in the result if it is a public variable (slot 309)
    /// and slot 55 is false.
    /// O(n) in the g nodes.
    #[must_use]
    pub fn list_of_v_nodes(&self, n: i32) -> Walk {
        Walk::first(self.all_partition_entries(PartKind::V), n)
    }

    /// `DCM2_idim_sys_manager::list_d_nodes(n, ...)` (0x693dd0) with the list type 0: `list_d_nodes` of each partition
    /// (0x277e40) walks the lists +104, +136, +112, and +144. The port keeps the dimension list (+104) and the system
    /// dimension list (+144). A d node is in the result if the v node flag +232 has bit 0x20 and not bit 0x40 (the
    /// port reads the application pointer bit of the dimension data), or if it is external (in the list +104) and
    /// bit 0x20 of the dimension data flags is clear. Each entry also gives the variable of the d node
    /// (`DCM2_v_node::variable_g`), in [`Walk::variables`]. O(n) in the d nodes, plus O(g) for each variable.
    #[must_use]
    pub fn list_of_d_nodes(&self, n: i32) -> Walk {
        let mut walk = Walk::first(self.all_partition_entries(PartKind::D), n);
        walk.variables = (walk.written.iter())
            .map(|&(_, node, _)| match node {
                Walked::D(d) => self.dimension_variable(VNode::D(d)).map(Walked::V),
                _ => None,
            })
            .collect();
        walk
    }

    /// `DCM2_idim_sys_manager::list_r_nodes(n, ...)` (0x693e80): `list_r_nodes` of each partition (0x278110) walks the
    /// lists +160, +176, +168, and +152. The port keeps the radius list (+160) and the system radius list (+152). An r
    /// node is in the result if the v node flag +232 has bit 0x20 and not bit 0x40 (the port reads the application
    /// pointer bit of the dimension data). Each entry also gives the variable of the r node. O(n) in the r nodes.
    #[must_use]
    pub fn list_of_r_nodes(&self, n: i32) -> Walk {
        let mut walk = Walk::first(self.all_partition_entries(PartKind::R), n);
        walk.variables = (walk.written.iter())
            .map(|&(_, node, _)| match node {
                Walked::R(r) => self.dimension_variable(VNode::R(r)).map(Walked::V),
                _ => None,
            })
            .collect();
        walk
    }

    /// `DCM2_idim_sys_manager::list_e_nodes(n, ...)` (0x693f20): `list_e_nodes` of each partition (0x2783e0) walks the
    /// lists +184, +192, and +200. The port keeps the e node list (+184). Each e node of the application has bit 0x20
    /// of the v node flag +232. O(n) in the e nodes.
    #[must_use]
    pub fn list_of_e_nodes(&self, n: i32) -> Walk {
        Walk::first(self.all_partition_entries(PartKind::E), n)
    }

    /// `DCM2_idim_sys_manager::list_p_nodes(n, ...)` (0x694020): the application p nodes of the curves of each
    /// partition, from the head of the list of the manager. The original writes the entry k if k < n. O(n) in the g
    /// nodes and the p nodes.
    ///
    /// `DCM2_idimension_system::list_p_nodes` (0x278cf0) calls `list_p_nodes_in_list` (0x278860) for the six g lists
    /// +56 thru +96 (`listed_g_nodes`: the lists +64 and +88 are empty outside a solve). Each list gives its
    /// nodes from the head, then the members of each set of the list (the type bits 0x4000380, slot 26). A node gives
    /// the p nodes of its p node list (+184, `list_p_nodes_on_g_node` 0x2786e0) with the application bit (bit 0 of
    /// +184), from the head, if it is not a system node (slot 55 with `false`) and its type bit has no bit of
    /// 0xA703800 and a bit of 0xF0078 (a curve). A `DCM2_t_of_p_node` (slot 56, `faked_external_p_node`) gives the p
    /// node of its t node, but the port makes no t node of a p node.
    ///
    /// The manager moves the two arrays by the count of each partition, and n down by it: thus the index of an entry is
    /// its index in the sequence of all the partitions.
    #[must_use]
    pub fn list_of_p_nodes(&self, n: i32) -> Walk {
        let entries = (self.partition_list.iter())
            .flat_map(|&p| self.listed_g_nodes(p))
            .filter(|&g| {
                let bits = self.geometry(g).type_bit;
                !self.system_node(g) && bits & 0xA70_3800 == 0 && bits & 0xF_0078 != 0
            })
            .flat_map(|g| self.p_nodes_of_g(g))
            .filter(|&q| self.p_nodes.nodes[q].flags & super::p_node::APPLICATION != 0)
            .map(|q| (Walked::P(q), self.p_nodes.nodes[q].app))
            .collect();
        Walk::first(entries, n)
    }

    /// `DCM2_idim_sys_manager::set_label(node, text)` (0x6924e0 thru 0x6925a0): `D3U_text_label::set_text_label`
    /// (0x330550) of the node. Refer to [`text_label`]. A label sends no callback, and no function of the API reads
    /// it. O(k) in the bytes of the text.
    ///
    /// # Panics
    ///
    /// If the node is stale.
    pub fn set_label(&mut self, node: Walked, text: Option<&CStr>) {
        let _ = self.partition_of_walked(node);
        match text_label(text) {
            Some(label) => self.labels.insert(node, label),
            None => self.labels.remove(&node),
        };
    }

    /// `DCM_set_p_label(ds, p, text)` (0x39a9c0): `DCM2_idim_sys_manager::set_label(DCM2_p_node *)` (0x6925e0) does
    /// nothing for a null p node, else `DCM2_idimension_system::set_label` (0x631470) of the partition of the p node
    /// (slot 28) calls `DCM2_p_node::set_text_label` (0x854540): `D3U_text_label::set_text_label` (0x330550) of the
    /// label +200. Refer to [`text_label`]. A label sends no callback. O(k) in the bytes of the text.
    ///
    /// # Panics
    ///
    /// If `p` is stale.
    pub fn set_p_label(&mut self, p: Id<PNode>, text: Option<&CStr>) {
        let _ = &self.p_nodes.nodes[p];
        match text_label(text) {
            Some(label) => self.p_labels.insert(p, label),
            None => self.p_labels.remove(&p),
        };
    }

    /// Return the text label of a node, or `None` for a node with no label. O(1).
    #[must_use]
    pub fn label(&self, node: Walked) -> Option<&[u8]> {
        self.labels.get(&node).map(Vec::as_slice)
    }

    /// Return the partition of a node (slot 28, +224, of the node). O(p) in the partitions for a d node or an r node.
    ///
    /// # Panics
    ///
    /// If the node is stale, or if it is in no list of a partition.
    pub(crate) fn partition_of_walked(&self, node: Walked) -> Id<super::Partition> {
        match node {
            Walked::G(g) | Walked::V(g) => self.partition_of(g),
            Walked::D(d) => self.partition_of_d(d),
            Walked::R(r) => self.partition_of_r(r),
            Walked::E(e) => {
                let list = (self.e_nodes[e].links.list_field()).expect("an application e node is in a list");
                self.e_owner[&list]
            }
            Walked::P(p) => self.partition_of_p(p),
        }
    }

    /// `DCM2_idim_sys_manager::reset(node)` (0x693650 thru 0x693740): `DCM2_idimension_system::reset(false, false,
    /// true, false)` (0x641bd0) of the partition of the node. Refer to `System::reset_with`. A g node and a variable
    /// have the same manager function (0x693650, 0x693710). O(n) in the nodes of the partition.
    ///
    /// # Panics
    ///
    /// If the node is stale. The original reads the node with no check.
    pub fn reset_node(&mut self, node: Walked) {
        let p = self.partition_of_walked(node);
        self.reset_with(p, false, false, true, false);
    }

    /// `DCM_reset_p(ds, p)` (0x39ad00): `DCM2_idim_sys_manager::reset(p)` (0x693740), which calls
    /// `DCM2_idimension_system::reset(false, false, true, false)` (0x641bd0) of slot 28 of the p node (`idim_sys`,
    /// 0x852e60): the partition of the g node of its p node list ([`Self::partition_of_p`]). O(n) in the nodes of the
    /// partition.
    ///
    /// # Panics
    ///
    /// If `p` is stale. The original reads the node with no check.
    pub fn reset_p(&mut self, p: Id<PNode>) {
        let partition = self.partition_of_p(p);
        self.reset_with(partition, false, false, true, false);
    }

    /// `DCM2_idim_sys_manager::changed(node, longevity)` (0x6937c0 thru 0x693a00): the change mark of the node, the
    /// changed status of its partition, and the changed status of the manager (+2240, +2200). A g node also marks
    /// each part child. Refer to [`Self::changed_g`], [`Self::changed_d`], [`Self::changed_r`], and
    /// [`Self::changed_e_node`]. The C functions do not call this function for a null node.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::changed_d`] and [`Self::changed_r`].
    pub fn changed_node(&mut self, node: Walked, longevity: i32) {
        match node {
            Walked::G(g) | Walked::V(g) => self.changed_g(g, longevity),
            Walked::D(d) => self.changed_d(d, longevity),
            Walked::R(r) => self.changed_r(r, longevity),
            Walked::E(e) => self.changed_e_node(e, longevity),
            Walked::P(_) => panic!("DCM2_idim_sys_manager::changed has no form for a p node (0x6937c0)"),
        }
    }

    /// `DCM2_idim_sys_manager::get_d_of_p(p, n, ...)` (0x697f30): the partition function (0x2790f0) calls
    /// `DCM2_p_node::get_d` (0x28b620). O(k) in the EQUAL_PARAMETER d nodes of `p`.
    ///
    /// The first entry is the d node of the bond of the p node (+112, its +56), which the function writes with a
    /// count n of 1 or more. Then each d node of the array +168 goes to the next index while the index is less than
    /// n. The count is 1 plus the d nodes of the array. The application pointer of each d node is slot 47
    /// (`my_frustum_pointer`): the pointer of its frustum data (+112, its +24).
    ///
    /// # Panics
    ///
    /// If `p` is stale.
    #[must_use]
    pub fn get_d_of_p(&self, p: Id<PNode>, n: i32) -> Walk {
        let node = &self.p_nodes.nodes[p];
        let first = self.bonds[node.bond].d_node;
        let entries = core::iter::once(first)
            .chain(node.equal_parameters.iter().copied())
            .map(|d| (Walked::D(d), self.d_nodes[d].app))
            .collect();
        Walk::first(entries, n)
    }

    /// `DCM2_idim_sys_manager::get_e_of_p(p, n, ...)` (0x697fa0): the partition function (0x279110) calls
    /// `DCM2_p_node::get_e` (0x28b850): the e node (+56) of each term of the pncf list +136, from the head. The
    /// function writes the first n entries, and the count is the number of the terms. The application pointer of each
    /// e node is slot 47 (`my_frustum_pointer`): the pointer of its equation (+264, its +32). O(t) in the terms.
    ///
    /// # Panics
    ///
    /// If `p` is stale.
    #[must_use]
    pub fn get_e_of_p(&self, p: Id<PNode>, n: i32) -> Walk {
        let entries = (self.p_nodes.nodes[p].terms.iter())
            .map(|term| (Walked::E(term.equation), self.e_nodes[term.equation].app()))
            .collect();
        Walk::first(entries, n)
    }

    /// `DCM2_idim_sys_manager::get_g_of_p(p, ...)` (0x697f70): the partition function (0x279100) calls
    /// `DCM2_p_node::get_g` (0x28b7d0): slot 62 of the g node of `DCM2_p_node::parametric` ([`Self::parametric`]), if
    /// slot 55 (`system(false)`) is false and the type bit of its geometry has no bit of 0xA703800 (the test of
    /// [`Self::get_g_of_r`]). The function has no count, thus it writes the one entry with no test. O(1).
    ///
    /// # Panics
    ///
    /// If `p` is stale.
    #[must_use]
    pub fn get_g_of_p(&self, p: Id<PNode>) -> Walk {
        let g = self.parametric(p);
        Walk::single(self.application_g(g).then(|| self.g_entry(g)))
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::enums::DType;

    use super::*;
    use crate::system::test_app::{Shape, TestApp};

    /// The test model: the system, the four g nodes, the three d nodes, and the r node.
    type Model = (System<TestApp>, [Id<GNode>; 4], [Id<DNode>; 3], Id<RNode>);

    /// Make a system with a line, two points, and a circle: a distance from each point to the line, a radius, and a
    /// tangent between the circle and the line.
    fn system() -> Model {
        let mut app = TestApp::default();
        app.shapes.extend([
            (1, Shape::Line([0.0, 0.0], [1.0, 0.0])),
            (2, Shape::Point([2.0, 3.0])),
            (3, Shape::Point([8.0, -4.0])),
            (4, Shape::Circle([3.0, 5.0], 1.5)),
        ]);
        app.dimensions.extend([
            (10, (DType::Distance, 1.0)),
            (11, (DType::Distance, 2.0)),
            (12, (DType::Radius, 2.0)),
            (14, (DType::Tangent, 0.0)),
        ]);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2, 3, 4].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a geometry"));
        let d10 = s.add_d(AppPtr::from_addr(10), g[0], g[1]).expect("a distance");
        let d11 = s.add_d(AppPtr::from_addr(11), g[0], g[2]).expect("a distance");
        let r = s.add_r(AppPtr::from_addr(12), g[3]).expect("a radius");
        let d14 = s.add_d(AppPtr::from_addr(14), g[3], g[0]).expect("a tangent");
        s.app.take_log();
        (s, g, [d10, d11, d14], r)
    }

    /// Return the nodes of the written entries of a walk.
    fn nodes(walk: &Walk) -> Vec<Walked> {
        walk.written.iter().map(|&(_, node, _)| node).collect()
    }

    #[test]
    fn the_walks_of_a_line_give_its_d_nodes_and_their_other_g_nodes() {
        let (s, g, d, r) = system();
        let walk = s.get_d_of_g(g[0], 8);
        assert_eq!(walk.count, 3);
        assert_eq!(nodes(&walk), d.map(Walked::D));
        assert_eq!(walk.written[2].2, AppPtr::from_addr(14));
        let short = s.get_d_of_g(g[0], 2);
        assert_eq!((short.count, short.written.len()), (3, 2));
        assert_eq!(s.get_d_of_g(g[0], 0).written, []);
        assert_eq!(nodes(&s.get_g_of_g(g[0], 8)), [g[1], g[2], g[3]].map(Walked::G));
        assert_eq!(nodes(&s.get_g_of_d(d[2], 8)), [g[3], g[0]].map(Walked::G));
        assert_eq!(nodes(&s.get_r_of_g(g[3], 8)), [Walked::R(r)]);
        assert_eq!(s.get_d_of_g(g[3], 8).count, 1);
        assert_eq!(nodes(&s.get_g_of_r(r)), [Walked::G(g[3])]);
        for walk in [
            s.get_e_of_g(g[0], 8),
            s.get_s_of_g(g[0]),
            s.get_p_of_g(g[0], 8),
            s.get_p_of_d(d[0], 8),
            s.get_v_of_d(d[0]),
        ] {
            assert_eq!(walk, Walk::default());
        }
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn the_lists_give_each_node_of_the_application() {
        let (s, g, d, r) = system();
        let walk = s.list_of_g_nodes(8);
        assert_eq!(walk.count, 4);
        let mut listed = nodes(&walk);
        listed.sort_by_key(|node| format!("{node:?}"));
        let mut expected = g.map(Walked::G).to_vec();
        expected.sort_by_key(|node| format!("{node:?}"));
        assert_eq!(listed, expected);
        let dimensions = s.list_of_d_nodes(2);
        assert_eq!((dimensions.count, dimensions.written.len()), (3, 2));
        assert_eq!(dimensions.variables, [None, None]);
        assert!(d.contains(&match dimensions.written[0].1 {
            Walked::D(x) => x,
            other => panic!("a d node, not {other:?}"),
        }));
        assert_eq!(nodes(&s.list_of_r_nodes(8)), [Walked::R(r)]);
        assert_eq!(s.list_of_e_nodes(8), Walk::default());
        assert_eq!(s.list_of_v_nodes(8), Walk::default());
        assert_eq!(s.list_of_p_nodes(8), Walk::default());
    }

    #[test]
    fn a_text_label_stops_at_a_control_byte_and_at_255_bytes() {
        assert_eq!(text_label(None), None);
        assert_eq!(text_label(Some(c"")), None);
        assert_eq!(text_label(Some(c"line 1")).as_deref(), Some(&b"line 1"[..]));
        assert_eq!(text_label(Some(c"ab\tcd")).as_deref(), Some(&b"ab"[..]));
        assert_eq!(text_label(Some(c"\ncd")).as_deref(), Some(&b""[..]));
        let long = std::ffi::CString::new(vec![b'x'; 300]).expect("no zero");
        let label = text_label(Some(&long)).expect("a label");
        assert_eq!(label.len(), 255);
        assert!(label.ends_with(b"x..."));
        let exact = std::ffi::CString::new(vec![b'y'; 255]).expect("no zero");
        assert_eq!(text_label(Some(&exact)).map(|l| l.len()), Some(255));
        let mut early = vec![b'z'; 300];
        early[10] = 1;
        let early = std::ffi::CString::new(early).expect("no zero");
        assert_eq!(text_label(Some(&early)).map(|l| l.len()), Some(10));
    }

    #[test]
    fn a_label_goes_to_its_node_and_a_null_text_removes_it() {
        let (mut s, g, d, _) = system();
        s.set_label(Walked::G(g[0]), Some(c"base"));
        s.set_label(Walked::D(d[0]), Some(c"gap"));
        assert_eq!(s.label(Walked::G(g[0])), Some(&b"base"[..]));
        assert_eq!(s.label(Walked::D(d[0])), Some(&b"gap"[..]));
        s.set_label(Walked::G(g[0]), None);
        assert_eq!(s.label(Walked::G(g[0])), None);
        assert!(s.app.take_log().is_empty());
    }

    #[test]
    fn a_reset_of_a_node_resets_its_partition() {
        let (mut s, g, _, r) = system();
        s.partitions[s.main].e_status = 3;
        s.reset_node(Walked::R(r));
        assert_eq!(s.partitions[s.main].e_status, 0);
        s.reset_node(Walked::G(g[1]));
        assert_eq!(s.partitions[s.main].e_status, 0);
    }

    #[test]
    fn a_change_mark_of_a_d_node_gives_d_unknown_and_the_changed_statuses() {
        let (mut s, _, d, _) = system();
        s.d_nodes[d[0]].status = 11;
        s.d_nodes[d[0]].previous_status = [11, 11];
        let p = s.partition_of_d(d[0]);
        assert_eq!(s.partitions[p].changed_status, 4, "the reset of the adds writes 4");
        s.partitions[p].changed_status = 0;
        s.changed_node(Walked::D(d[0]), 0);
        assert_eq!(s.app.take_log(), ["d_status(11, 0, 10)"]);
        assert_eq!((s.d_nodes[d[0]].changed, s.d_nodes[d[0]].status), (0, 0));
        assert_eq!(s.d_nodes[d[0]].previous_status, [0, 0]);
        assert_eq!(s.partitions[p].changed_status, 2, "until re_evaluate");
        assert_eq!(s.manager_changed, [2, 0]);
        assert_eq!(s.changed_counter, Some(0));
        // The same mark again changes nothing. The other longevity gives the status 3 of the two kinds.
        s.changed_node(Walked::D(d[0]), 0);
        assert!(s.app.take_log().is_empty());
        s.changed_node(Walked::D(d[1]), 1);
        assert_eq!(s.partitions[p].changed_status, 3);
        assert_eq!(s.manager_changed, [3, 0]);
    }

    #[test]
    fn a_change_mark_of_a_g_node_gives_the_status_of_its_fixed_state_with_no_callback() {
        let (mut s, g, _, _) = system();
        s.fix(g[0]);
        let _ = s.app.take_log();
        let p = s.partition_of(g[1]);
        s.partitions[p].changed_status = 0;
        s.changed_node(Walked::G(g[1]), 1);
        s.changed_node(Walked::G(g[0]), 1);
        assert!(s.app.take_log().is_empty());
        assert_eq!((s.g_nodes[g[1]].changed, s.g_nodes[g[1]].status), (1, 0));
        assert_eq!((s.g_nodes[g[0]].status, s.g_nodes[g[0]].previous_status), (1, [1, 1]));
        assert_eq!(s.partitions[p].changed_status, 1, "until evaluate");
        assert_eq!(s.manager_changed, [0, 0], "a g node does not change the manager status");
    }

    /// `DCM_changed_r` (0x693920) follows the rules of a d node: the callback `d_status` to `D_UNKNOWN`, the mark,
    /// and the changed statuses of the partition and of the manager.
    #[test]
    fn a_change_mark_of_an_r_node_gives_d_unknown_and_the_changed_statuses() {
        let (mut s, _, _, r) = system();
        s.r_nodes[r].status = 11;
        s.r_nodes[r].previous_status = [11, 11];
        let p = s.partition_of_r(r);
        s.partitions[p].changed_status = 0;
        s.changed_node(Walked::R(r), 1);
        assert_eq!(s.app.take_log(), ["d_status(11, 0, 12)"]);
        assert_eq!((s.r_nodes[r].changed, s.r_nodes[r].status), (1, 0));
        assert_eq!(s.r_nodes[r].previous_status, [0, 0]);
        assert_eq!(s.partitions[p].changed_status, 1, "until evaluate");
        assert_eq!(s.manager_changed, [1, 0]);
        assert_eq!(s.changed_counter, Some(0));
        s.changed_node(Walked::R(r), 1);
        assert!(s.app.take_log().is_empty());
        // The other longevity on a node with a mark gives the status 4 of the partition.
        s.changed_node(Walked::R(r), 0);
        assert_eq!(s.partitions[p].changed_status, 4);
        assert_eq!(s.manager_changed, [3, 0]);
    }

    /// The change mark of a d node with a variable goes to the variable (0xb7f0e0) and to the e nodes of its terms:
    /// each gets the mark and the status 0.
    #[test]
    fn a_change_mark_of_a_d_node_goes_to_its_variable_and_its_equations() {
        let mut app = TestApp::default();
        app.shapes
            .extend([(1, Shape::Point([0.0, 0.0])), (2, Shape::Point([3.0, 4.0]))]);
        app.dimensions.insert(3, (DType::Distance, 5.0));
        app.equations.insert(5, (0, 1.0));
        app.coefficients.insert(6, 1.0);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(3), g1, g2).expect("a distance");
        let v = s.add_vd(AppPtr::from_addr(4), d);
        let e = s.add_e(AppPtr::from_addr(5)).expect("an equation");
        s.add_v_to_e(AppPtr::from_addr(6), e, v);
        s.g_nodes[v].status = 10;
        s.e_nodes[e].changed = 2;
        let _ = s.app.take_log();
        s.changed_node(Walked::D(d), 1);
        assert_eq!((s.g_nodes[v].changed, s.g_nodes[v].status), (1, 0));
        assert_eq!(s.g_nodes[v].previous_status[1], 0);
        assert_eq!(s.e_nodes[e].changed, 1);
        assert!(s.app.take_log().iter().any(|l| l.starts_with("v_status(10, 0")));
    }

    #[test]
    fn a_variable_gives_its_dimension_and_its_equations() {
        let mut app = TestApp::default();
        app.shapes
            .extend([(1, Shape::Point([0.0, 0.0])), (2, Shape::Point([3.0, 4.0]))]);
        app.dimensions.insert(3, (DType::Distance, 5.0));
        app.equations.insert(5, (0, 1.0));
        app.coefficients.insert(6, 1.0);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g1 = s.add_g(AppPtr::from_addr(1)).expect("a point");
        let g2 = s.add_g(AppPtr::from_addr(2)).expect("a point");
        let d = s.add_d(AppPtr::from_addr(3), g1, g2).expect("a distance");
        let v = s.add_vd(AppPtr::from_addr(4), d);
        let e = s.add_e(AppPtr::from_addr(5)).expect("an equation");
        s.add_v_to_e(AppPtr::from_addr(6), e, v);
        assert_eq!(nodes(&s.get_d_of_v(v, 8)), [Walked::D(d)]);
        assert_eq!(nodes(&s.get_v_of_d(d)), [Walked::V(v)]);
        assert_eq!(nodes(&s.get_e_of_v(v, 8)), [Walked::E(e)]);
        assert_eq!(nodes(&s.get_v_of_e(e, 8)), [Walked::V(v)]);
        assert_eq!(s.get_g_of_e(e, 8), Walk::default());
        assert_eq!(s.get_r_of_v(v), Walk::default());
    }

    /// Return a system with the ellipse 1, the point 2 on it (the coincident 10), the p node 20 of the coincident on
    /// the ellipse, and the three nodes.
    fn system_with_p_node() -> (System<TestApp>, [Id<GNode>; 2], Id<DNode>, Id<PNode>) {
        let mut app = TestApp::default();
        app.shapes.insert(1, Shape::Ellipse([0.0, 0.0], [1.0, 0.0], 3.0, 2.0));
        app.shapes.insert(2, Shape::Point([2.9, 0.6]));
        app.dimensions.insert(10, (DType::Coincident, 0.0));
        app.help_parameters.borrow_mut().insert((10, 1), 0.2);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let g = [1, 2].map(|id| s.add_g(AppPtr::from_addr(id)).expect("a geometry"));
        let d = s.add_d(AppPtr::from_addr(10), g[1], g[0]).expect("a coincident");
        let p = s.parameter_node(AppPtr::from_addr(20), g[0], d).expect("a p node");
        (s, g, d, p)
    }

    /// The p node of the COINCIDENT on the ellipse gives the COINCIDENT, no e node, and the ellipse.
    #[test]
    fn the_walks_from_a_p_node_give_its_d_node_and_its_curve() {
        let (s, g, d, p) = system_with_p_node();
        let walk = s.get_d_of_p(p, 4);
        assert_eq!(walk.count, 1);
        assert_eq!(walk.written, vec![(0, Walked::D(d), AppPtr::from_addr(10))]);
        assert_eq!(s.get_d_of_p(p, 0).written, Vec::new());
        assert_eq!(s.get_e_of_p(p, 4), Walk::default());
        let walk = s.get_g_of_p(p);
        assert_eq!(walk.count, 1);
        assert_eq!(walk.written, vec![(0, Walked::G(g[0]), AppPtr::from_addr(1))]);
    }

    #[test]
    fn the_walks_to_the_p_nodes_give_the_p_node_of_the_ellipse() {
        let (s, g, d, p) = system_with_p_node();
        // The point has no p node.
        assert_eq!(s.get_p_of_g(g[1], 4), Walk::default());
        let entry = vec![(0, Walked::P(p), AppPtr::from_addr(20))];
        assert_eq!(s.get_p_of_g(g[0], 4).written, entry);
        assert_eq!(s.get_p_of_d(d, 4).written, entry);
        let walk = s.get_p_of_d(d, 0);
        assert_eq!((walk.count, walk.written.len()), (1, 0));
    }

    /// The list of the p nodes gives the application p node of the ellipse, and counts it also with no room.
    #[test]
    fn the_list_of_the_p_nodes_gives_the_p_node_of_the_curve() {
        let (s, _, _, p) = system_with_p_node();
        let walk = s.list_of_p_nodes(4);
        assert_eq!(walk.count, 1);
        assert_eq!(walk.written, vec![(0, Walked::P(p), AppPtr::from_addr(20))]);
        let walk = s.list_of_p_nodes(0);
        assert_eq!((walk.count, walk.written.len()), (1, 0));
    }

    #[test]
    fn a_p_label_goes_to_its_p_node_and_an_empty_text_removes_it() {
        let (mut s, _, _, p) = system_with_p_node();
        let _ = s.app.take_log();
        s.set_p_label(p, Some(c"end a"));
        assert_eq!(s.p_labels.get(&p).map(Vec::as_slice), Some(&b"end a"[..]));
        assert!(s.labels.is_empty(), "the p label is not a label of a different node");
        s.set_p_label(p, Some(c""));
        assert!(s.p_labels.is_empty());
        assert!(s.app.take_log().is_empty(), "a label sends no callback");
    }
}
