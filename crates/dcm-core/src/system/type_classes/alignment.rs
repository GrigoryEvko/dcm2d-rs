//! The direction alignment classes (`DCM2_direction_alignment_class`, task B.5, part u).
//!
//! Each directed geometry with type classes (a line, in the port) gets a `DCM2_direction_alignment_node` in a class
//! of its own, in the direction alignment table of its tt (global data +288 + 8·tt). The node holds a quarter-turn
//! offset (+64, 0 to 3). A d node with a specified alignment joins the classes of its two geometries
//! (`update_direction_alignment`, 0x27c5a0), and the offsets keep the relative alignment of the two directions.
//! `relative_alignment` (0x3b9700) reads the classes: two geometries in different classes give 0.
//!
//! The port keeps each alignment table in the [`TypesTables`] of the same partition and tt. The original cleans the
//! two together (`clean_up_nodes`, 0x640850, and `regenerate_type_classes`, 0x281030), and the clean-up of the port
//! resets all of [`TypesTables`].
//!
//! Measured with `gdb` in the eight COMSOL scenarios (`x2_comsol_*`): `update_direction_alignment` gets the
//! alignments 0, 2, and 5. The alignments 2 and 5 (the between-fixed PARALLEL and PERPENDICULAR) give the only
//! includes. `verify_direction_alignment` gets the alignment 0 only. No scenario calls `merge_direction_alignment_classes`
//! (0x3b9220), `merge_local_direction_alignment_classes` (0x3b94a0), `DCM2_direction_alignment_table::copy_to`
//! (0xb2f230), or `DCM2_unfixed_g_node::initialise` (0x35da00). Option 1038100 is off in these scenarios.

use dcm_frustum::app::Application;

use super::TypesTables;
use crate::model::arena::Id;
use crate::system::nodes::{DNode, GNode};
use crate::system::{Partition, System};

/// The key of option 1038100 (`FX2D_BEHAVIOUR`)
const X2D_BEHAVIOUR: i32 = 1_038_100;
/// Bit 0 of the d node flag word +296: an identity d node
const D_IDENTITY: u32 = 1;
/// `DCM_ALIGNMENT_CURRENT`
const CURRENT: i32 = 1;
/// `DCM_ALIGNMENT_ANTI_ALIGN`
const ANTI_ALIGN: i32 = 3;
/// `DCM_ALIGNMENT_CLOCKWISE`
const CLOCKWISE: i32 = 4;
/// `DCM_ALIGNMENT_ANTICLOCKWISE`
const ANTICLOCKWISE: i32 = 5;
/// `CSWTCH_146` (0xb8ef88, measured with `gdb`: 4, 3, 5): the `DCM_alignment` of the offset differences 1, 2, and 3
const ALIGNMENT_OF_OFFSET: [i32; 3] = [CLOCKWISE, ANTI_ALIGN, ANTICLOCKWISE];

/// A `DCM2_direction_alignment_class` (0x68 bytes, vtable 0xdb68e0) of a direction alignment table.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct AlignmentClass {
    /// The number of the class (+96): the count of the table (+28) after the increase
    pub number: u32,
    /// The g nodes of the alignment nodes (the list +72), from the head
    pub members: Vec<Id<GNode>>,
    /// The byte +100: `set_not_resolvable` (0x3b8d30) writes 1
    pub not_resolvable: bool,
}

/// A `DCM2_direction_alignment_node` (0x48 bytes, vtable 0xdb6800) of a g node: slot 4 of the type nodes record of
/// the g node (`DCM2_g_node::direction_alignment_node`, 0x3b9030).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct AlignmentNode {
    /// The number of the class of the node (the owner list +8, then +16)
    pub class: u32,
    /// The quarter-turn offset (+64), 0 to 3
    pub offset: i32,
}

impl TypesTables {
    /// The index of the alignment class with the number `number`, from the head. O(k) for k classes.
    ///
    /// # Panics
    ///
    /// If no alignment class has that number: a node always points to a class of its table.
    fn alignment_index(&self, number: u32) -> usize {
        self.alignment_classes
            .iter()
            .position(|c| c.number == number)
            .unwrap_or_else(|| panic!("the direction alignment class {number} is not in its table"))
    }
}

impl<F: Application> System<F> {
    /// `DCM2_g_node::make_new_direction_alignment_class(tt)` (0x3b8de0) for `g` in the table of `p` and `tt`. O(1).
    ///
    /// The new class goes to the tail of the table and takes the next number of the table (+28). The node
    /// constructor (0x3b8af0) gives the node the offset 0, puts it at the tail of the class, and writes it into the
    /// type nodes record of `g` (slot 5).
    pub(crate) fn make_new_direction_alignment_class(&mut self, p: Id<Partition>, g: Id<GNode>, tt: u8) {
        let tables = self.type_classes.tables.entry((p, tt)).or_default();
        tables.alignment_last_number += 1;
        let number = tables.alignment_last_number;
        tables.alignment_classes.push(AlignmentClass {
            number,
            members: vec![g],
            not_resolvable: false,
        });
        tables.alignment_nodes.insert(
            g,
            AlignmentNode {
                class: number,
                offset: 0,
            },
        );
    }

    /// The constructor `DCM2_direction_alignment_node(class, g, offset)` (0x3b8af0) in the table of `p` and `tt`: the
    /// node of `g` goes to the tail of the class with the number `class`, with the quarter-turn offset `offset`. O(k)
    /// for k classes.
    ///
    /// The constructor writes the node into the type nodes record of `g` for the tt of the table of the class, or
    /// for the tt 2 if the class has a local table (+16 of the owner). The port has no local table here: the callers
    /// give the tt 0 and 1.
    ///
    /// # Panics
    ///
    /// If the table has no class with the number `class`.
    pub(crate) fn add_direction_alignment_node(
        &mut self,
        p: Id<Partition>,
        tt: u8,
        class: u32,
        g: Id<GNode>,
        offset: i32,
    ) {
        let tables = self.type_classes.tables.entry((p, tt)).or_default();
        let i = tables.alignment_index(class);
        tables.alignment_classes[i].members.push(g);
        tables.alignment_nodes.insert(g, AlignmentNode { class, offset });
    }

    /// The alignment node of `g` in the tt `tt` (`DCM2_g_node::direction_alignment_node(tt)`, 0x3b9030), with the
    /// partition of its table. The record of `g` holds the node in the original, thus the reader needs no partition.
    /// O(t) in the tables.
    pub(crate) fn direction_alignment_node_of(&self, g: Id<GNode>, tt: u8) -> Option<(Id<Partition>, AlignmentNode)> {
        self.type_classes
            .tables
            .iter()
            .filter(|((_, t), _)| *t == tt)
            .find_map(|(&(p, _), tables)| tables.alignment_nodes.get(&g).map(|&n| (p, n)))
    }

    /// The destructor of the alignment nodes of `g`: each node leaves the member list of its class and the record of
    /// `g`, in each table. Interpretation, not measured: the erase of a node deletes its type nodes record, as for
    /// the type nodes (`System::remove_type_nodes`). O(t·m) in the tables and the members of the classes.
    pub(crate) fn remove_direction_alignment_nodes(&mut self, g: Id<GNode>) {
        for tables in self.type_classes.tables.values_mut() {
            if tables.alignment_nodes.remove(&g).is_some() {
                for class in &mut tables.alignment_classes {
                    class.members.retain(|&m| m != g);
                }
            }
        }
    }

    /// The alignment node of `g` in the table of `p` and `tt` (`DCM2_g_node::direction_alignment_node(tt)`,
    /// 0x3b9030), or `None`. O(1).
    pub(crate) fn alignment_node(&self, p: Id<Partition>, tt: u8, g: Id<GNode>) -> Option<AlignmentNode> {
        self.type_classes.tables.get(&(p, tt))?.alignment_nodes.get(&g).copied()
    }

    /// `DCM2_direction_alignment_class::include(a1, offset)` (0x3b8c90) of the class `this` in the table of `p` and
    /// `tt`. O(m + k) for m nodes and k classes.
    ///
    /// For two different classes: the byte +100 of `a1` goes to `this`, and each node of `a1`, from its head, adds
    /// `offset` to its offset (mod 4) and goes to the tail of `this` (`DCM2_node::move_to_list` 0x730010, before the
    /// head). The empty class `a1` stays in its table. The result is `true`. For the same class, a non-zero offset
    /// that is new sets the byte +100 and gives `false`. Each other case gives `true`.
    pub(crate) fn include_alignment_class(
        &mut self,
        p: Id<Partition>,
        tt: u8,
        this: u32,
        a1: u32,
        offset: i32,
    ) -> bool {
        let tables = self.type_classes.tables.entry((p, tt)).or_default();
        let i = tables.alignment_index(this);
        if this == a1 {
            let class = &mut tables.alignment_classes[i];
            if offset == 0 || class.not_resolvable {
                return true;
            }
            class.not_resolvable = true;
            return false;
        }
        let j = tables.alignment_index(a1);
        if tables.alignment_classes[j].not_resolvable {
            tables.alignment_classes[i].not_resolvable = true;
        }
        let moved = std::mem::take(&mut tables.alignment_classes[j].members);
        for &g in &moved {
            let node = tables
                .alignment_nodes
                .get_mut(&g)
                .expect("each member of an alignment class has its node");
            node.offset = (offset + node.offset) % 4;
            node.class = this;
        }
        tables.alignment_classes[i].members.extend(moved);
        true
    }

    /// `DCM2_d_node::update_direction_alignments(a1)` (0x27ceb0) of the d node `d` in slot 210, with the alignment
    /// `a1` (`pp_alignment` of its dimension data). O(m + k) for m nodes and k classes.
    ///
    /// 1. A PARALLEL or a PERPENDICULAR (the types 4 and 5), an identity of a line or an ellipse (bit 0 of +296), and
    ///    a DISTANCE of two lines go to step 3.
    /// 2. Each other d node: slot 270 (0x3fe240, measured for the types 2, 5, and 6) gives 0. An identity of a spline
    ///    or a conic (the types 5 and 6) then includes the alignment classes of its two geometries.
    /// 3. If the two geometries have alignment nodes: the same class gives [`Self::verify_direction_alignment`], and
    ///    two classes give [`Self::update_direction_alignment`].
    ///
    /// # Errors
    ///
    /// For the identity of a spline or a conic, and for the errors of step 3.
    pub(crate) fn update_direction_alignments(
        &mut self,
        p: Id<Partition>,
        tt: u8,
        d: Id<DNode>,
        a1: i32,
    ) -> Result<(), String> {
        let node = &self.d_nodes[d];
        let [h1, h2] = node.bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let kind = |g: Id<GNode>| self.geometry(g).kind.0;
        let identity = node.flags & D_IDENTITY != 0;
        let joins = match node.kind.0 {
            4 | 5 => true,
            _ if identity => kind(g1) & !2 == 1,
            0 => kind(g1) == 1 && kind(g2) == 1,
            _ => false,
        };
        if !joins {
            if identity && matches!(kind(g1), 5 | 6) {
                return Err(
                    "DCM2_direction_alignment_class::include (0x3b8c90) of an identity of a spline or a conic in \
                     update_direction_alignments (0x27ceb0) (task B.5, part u)"
                        .to_owned(),
                );
            }
            return Ok(());
        }
        let (Some(n1), Some(n2)) = (self.alignment_node(p, tt, g1), self.alignment_node(p, tt, g2)) else {
            return Ok(());
        };
        if n1.class == n2.class {
            self.verify_direction_alignment(p, tt, d, a1)
        } else {
            self.update_direction_alignment(p, tt, d, a1)
        }
    }

    /// `DCM2_d_node::update_direction_alignment(a1)` (0x27c5a0): the include of the alignment class of the second
    /// geometry of `d` into the class of the first one. O(m + k) for m nodes and k classes.
    ///
    /// With the alignments 2 to 5, the turn t is 0 (ALIGN), 2 (ANTI_ALIGN), 1 (CLOCKWISE), or 3 (ANTICLOCKWISE). The
    /// offset of the include is `(o1 + t − o2) mod 4` (C remainder, then +4 if negative), with the offsets o1 and o2
    /// of the two nodes. The alignment CURRENT gets the alignment of the present directions in the view model mode 0
    /// ([`Self::current_direction_alignment`]), and an alignment that stays CURRENT includes with the offset −1. With
    /// the alignment 0 (or a value that is not 1 to 5), the function does nothing if the object at the system +3280 is
    /// null (always in the port) and option 1038100 is off. With the option, the alignment of the present directions
    /// replaces it ([`Self::unspecified_direction_alignment`]).
    ///
    /// # Errors
    ///
    /// For an include that gives `false` (slot 29 of the d node, `set_status(2, 0)`).
    pub(crate) fn update_direction_alignment(
        &mut self,
        p: Id<Partition>,
        tt: u8,
        d: Id<DNode>,
        a1: i32,
    ) -> Result<(), String> {
        let mut a1 = a1;
        match a1 {
            CURRENT => {
                // `DCM2_temp_view_model_mode(0, true)` around the direction reads.
                let old = self.globals.apply_state;
                let view = crate::model::view::ViewModelMode(0);
                self.globals.apply_state = crate::model::view::view_state(view, old, false, 0);
                let current = self.current_direction_alignment(d, true);
                self.globals.apply_state = old;
                let Some(a) = current else {
                    return Ok(());
                };
                a1 = a;
            }
            2..=5 => {}
            _ if self.globals.options.flag(X2D_BEHAVIOUR) => match self.unspecified_direction_alignment(p, tt, d) {
                Some(a) => a1 = a,
                None => return Ok(()),
            },
            _ => return Ok(()),
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let (Some(n1), Some(n2)) = (self.alignment_node(p, tt, g1), self.alignment_node(p, tt, g2)) else {
            unreachable!("update_direction_alignments (0x27ceb0) found the two alignment nodes");
        };
        let turn = match a1 {
            CLOCKWISE => 1,
            ANTICLOCKWISE => 3,
            _ => 2 * i32::from(a1 == ANTI_ALIGN),
        };
        // An alignment that stays CURRENT includes with the offset −1 (0x27c6d9).
        let offset = if a1 == CURRENT {
            -1
        } else {
            let offset = (n1.offset + turn - n2.offset) % 4;
            if offset < 0 { offset + 4 } else { offset }
        };
        if !self.include_alignment_class(p, tt, n1.class, n2.class, offset) {
            return Err(
                "slot 29 (set_status(2, 0)) of the d node in DCM2_d_node::update_direction_alignment (0x27c5a0) (task \
                 B.5, part u)"
                    .to_owned(),
            );
        }
        Ok(())
    }

    /// `DCM2_d_node::verify_direction_alignment(a1)` (0x27cbd0) of a d node whose two geometries are in one alignment
    /// class. O(k) for k classes.
    ///
    /// The alignment 0 does nothing. The alignments 2 to 5 compare `a1` with [`Self::relative_alignment`] of the two
    /// geometries: a different value sets the byte +100 of the class (`set_not_resolvable`, 0x3b8d30). The alignment
    /// CURRENT first gets the alignment of the present directions ([`Self::current_direction_alignment`]).
    ///
    /// # Errors
    ///
    /// For the errors of [`Self::relative_alignment`].
    pub(crate) fn verify_direction_alignment(
        &mut self,
        p: Id<Partition>,
        tt: u8,
        d: Id<DNode>,
        a1: i32,
    ) -> Result<(), String> {
        if a1 == 0 {
            return Ok(());
        }
        let mut a1 = a1;
        if a1 == CURRENT {
            // No change of the view model mode: the reads are in the present state.
            let Some(a) = self.current_direction_alignment(d, false) else {
                return Ok(());
            };
            a1 = a;
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        if a1 != self.relative_alignment(p, tt, g1, g2)? {
            let n1 = self
                .alignment_node(p, tt, g1)
                .expect("update_direction_alignments (0x27ceb0) found the two alignment nodes");
            let tables = self.type_classes.tables.entry((p, tt)).or_default();
            let i = tables.alignment_index(n1.class);
            tables.alignment_classes[i].not_resolvable = true;
        }
        Ok(())
    }

    /// The alignment of `d` in `update_direction_alignment` (0x27c5a0, decompiled lines 196 thru 245) for an alignment
    /// that is not 1 to 5, with option 1038100. `None` is the return with no change. O(1).
    ///
    /// The d node acts if it is satisfied: slot 107 (`satisfied(1, 0, 0)`) for a system d node (slot 129), else slot
    /// 126 (`satisfied_cached(false)`). Two geometries in one alignment class give `None`. Else the present
    /// directions d1 and d2 of g1 (the node of the bond +120) and g2 (slot 172 with `(true, true)`, d2 first, with no
    /// view model mode and no tolerance test) give the alignment: ANTI_ALIGN (3) if d1 · d2 is less than 0, else
    /// ALIGN (2), for a PARALLEL (4), an identity (bit 0 of +296) whose g1 is a line or an ellipse, and a DISTANCE (0)
    /// of two lines. Each other d node gives ANTICLOCKWISE (5) if d1 × d2 is not less than 0, else CLOCKWISE (4).
    ///
    /// # Panics
    ///
    /// For the direction of a geometry type with no port ([`crate::construct::geometry::BondGeometry::direction`]),
    /// and for the panics of the satisfied tests.
    fn unspecified_direction_alignment(&mut self, p: Id<Partition>, tt: u8, d: Id<DNode>) -> Option<i32> {
        let satisfied = if self.d_system(d) {
            self.d_node_satisfied_option(d, 1)
        } else {
            self.satisfied_cached(d)
        };
        if !satisfied {
            return None;
        }
        let node = &self.d_nodes[d];
        let h1 = node.bonds[0];
        let h2 = self.bonds[h1].pair.expect("a bond of a d node has a pair");
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let class = |g: Id<GNode>| self.alignment_node(p, tt, g).map(|n| n.class);
        if class(g1) == class(g2) {
            return None;
        }
        let (t1, t2) = (self.geometry(g1).kind.0, self.geometry(g2).kind.0);
        let kind = node.kind.0;
        let parallel = kind == 4
            || if node.flags & D_IDENTITY != 0 {
                t1 & !2 == 1
            } else {
                kind == 0 && t1 == 1 && t2 == 1
            };
        let view = self.bond_globals().view;
        let (d2, d1) = (
            self.bond_geometry(g2).direction(&view),
            self.bond_geometry(g1).direction(&view),
        );
        // `comisd` with `setnbe` for the dot product, and `ucomisd` with `setbe` (a NaN gives 5) for the cross product.
        Some(if parallel {
            i32::from(0.0 > d1.dot(d2)) + 2
        } else {
            i32::from(crate::branch::jbe(0.0, d1.cross(d2))) + 4
        })
    }

    /// The alignment CURRENT of `d` in `update_direction_alignment` (0x27c5a0, `update` = `true`) and in
    /// `verify_direction_alignment` (0x27cbd0, `update` = `false`): the alignment of the present directions of the two
    /// geometries (slot 172 with `(true, true)`). `None` is the return with no change. O(1).
    ///
    /// d1 and d2 are the directions of g1 (the node of the bond +120) and g2 (the node of its pair +64), and the
    /// tolerance is the angular resolution (`DCM2_vec_2d::parallel` 0xb7fe90 and `perpendicular` 0xb7fec0, the manager
    /// globals +96, `comisd` with `ja`).
    ///
    /// - The parallel test: a PARALLEL (the type 4), an identity (bit 0 of +296) whose g1 is a line or an ellipse, and
    ///   a DISTANCE (the type 0) of two lines. If d1 and d2 are perpendicular (|d1 · d2| less than the tolerance), the
    ///   result is `None`. Else ANTI_ALIGN (3) if d1 · d2 is less than 0, else ALIGN (2).
    /// - The perpendicular test: a PERPENDICULAR (the type 5), and in `verify_direction_alignment` each other d node.
    ///   If d1 and d2 are parallel (|d1 × d2| less than the tolerance), the result is `None`. Else ANTICLOCKWISE (5) if
    ///   d1 × d2 is not less than 0 or a NaN (`ucomisd` with `setbe`), else CLOCKWISE (4).
    /// - In `update_direction_alignment`, each other d node keeps CURRENT: the include then uses the offset −1.
    ///
    /// # Panics
    ///
    /// For the direction of a geometry type with no port ([`crate::construct::geometry::BondGeometry::direction`]).
    fn current_direction_alignment(&self, d: Id<DNode>, update: bool) -> Option<i32> {
        let node = &self.d_nodes[d];
        let h1 = node.bonds[0];
        let h2 = self.bonds[h1].pair.expect("a bond of a d node has a pair");
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let (t1, t2) = (self.geometry(g1).kind.0, self.geometry(g2).kind.0);
        let kind = node.kind.0;
        let parallel_test = if kind == 4 {
            true
        } else if node.flags & D_IDENTITY != 0 {
            t1 & !2 == 1
        } else {
            kind == 0 && t1 == 1 && t2 == 1
        };
        if !parallel_test && update && kind != 5 {
            return Some(CURRENT);
        }
        let view = self.bond_globals().view;
        let angular = self.globals.resolutions.angular;
        let direction = |g: Id<GNode>| self.bond_geometry(g).direction(&view);
        let (d2, d1) = (direction(g2), direction(g1));
        if parallel_test {
            if angular > d1.dot(d2).abs() {
                return None;
            }
            let (d2, d1) = (direction(g2), direction(g1));
            return Some(i32::from(0.0 > d1.dot(d2)) + 2);
        }
        if angular > d1.cross(d2).abs() {
            return None;
        }
        let (d2, d1) = (direction(g2), direction(g1));
        // `ucomisd` with `setbe` (0x27c7d2 and 0x27c96b): a NaN gives ANTICLOCKWISE (5).
        Some(i32::from(crate::branch::jbe(0.0, d1.cross(d2))) + 4)
    }

    /// `DCM2_g_node::relative_alignment(a1)` (0x3b9700) of `g` in the table of `p` and `tt`: a `DCM_alignment`. O(1).
    ///
    /// The result is 0 if one of the two nodes has no alignment node, or if the two nodes are in different classes.
    /// Else the difference d of the offsets (`a1` minus `g`, C remainder by 4) selects the result: 0 gives 2 (ALIGN),
    /// and 1, 2, 3 (or −3, −2, −1) give 4, 3, 5 (`CSWTCH_146`).
    ///
    /// # Errors
    ///
    /// If the alignment table has a case that the port does not have ([`TypesTables::alignment_marks`]): the classes
    /// can then be incorrect.
    pub(crate) fn relative_alignment(
        &self,
        p: Id<Partition>,
        tt: u8,
        g: Id<GNode>,
        a1: Id<GNode>,
    ) -> Result<i32, String> {
        if let Some(mark) = self
            .type_classes
            .tables
            .get(&(p, tt))
            .and_then(|t| t.alignment_marks.first())
        {
            return Err(format!(
                "DCM2_g_node::relative_alignment (0x3b9700) of a direction alignment table with the case {mark}"
            ));
        }
        let (Some(n1), Some(n2)) = (self.alignment_node(p, tt, g), self.alignment_node(p, tt, a1)) else {
            return Ok(0);
        };
        if n1.class != n2.class {
            return Ok(0);
        }
        let difference = (n2.offset - n1.offset) % 4;
        Ok(match difference {
            0 => 2,
            k if k < 0 => ALIGNMENT_OF_OFFSET[usize::try_from(k + 3).expect("k is −3 to −1")],
            k => ALIGNMENT_OF_OFFSET[usize::try_from(k - 1).expect("k is 1 to 3")],
        })
    }

    /// `DCM2_g_node::relative_alignment_root(a1)` (0x3b9850) of `g`: 0 for a geometry that is not directed. Else
    /// [`Self::relative_alignment`] gives 1 for ALIGN (2), 2 for ANTI_ALIGN (3), and 0 for the other values. O(1).
    ///
    /// # Errors
    ///
    /// As [`Self::relative_alignment`].
    pub(crate) fn relative_alignment_root(
        &self,
        p: Id<Partition>,
        tt: u8,
        g: Id<GNode>,
        a1: Id<GNode>,
    ) -> Result<i32, String> {
        if !self.directed(g) {
            return Ok(0);
        }
        Ok(match self.relative_alignment(p, tt, g, a1)? {
            2 => 1,
            ANTI_ALIGN => 2,
            _ => 0,
        })
    }

    /// `DCM2_direction_alignment_table::erase_empty_classes()` (0x3b8d90) on the table of `p` and `tt`: each class
    /// with no node gets slot 21 (`erase`, 0x3b9fe0). O(k) for k classes.
    pub(crate) fn erase_empty_alignment_classes(&mut self, p: Id<Partition>, tt: u8) {
        if let Some(tables) = self.type_classes.tables.get_mut(&(p, tt)) {
            tables.alignment_classes.retain(|c| !c.members.is_empty());
        }
    }
}

#[cfg(test)]
mod tests {
    use super::AlignmentNode;
    use crate::model::kinds::{ConstraintKind, GeometryKind};
    use crate::system::type_classes::make::tests::with_classes;

    /// A new node of the class of a line (the node of a split child) has the offset of the line, thus the two are
    /// aligned. Its destructor takes it from the class and from the record.
    #[test]
    fn a_node_in_the_class_of_a_line_is_aligned_with_it_until_it_goes() {
        let (mut s, g, ..) = with_classes();
        let main = s.main;
        s.make_new_direction_alignment_class(main, g[0], 0);
        assert_eq!(s.direction_alignment_node_of(g[1], 0), None);
        let (p, node) = s
            .direction_alignment_node_of(g[0], 0)
            .expect("the line has a node in the tt 0");
        assert_eq!(p, main);
        assert_eq!(s.direction_alignment_node_of(g[0], 1), None, "no node in the tt 1");
        s.add_direction_alignment_node(main, 0, node.class, g[1], node.offset);
        assert_eq!(s.relative_alignment(main, 0, g[1], g[0]), Ok(2), "ALIGN");
        let tables = s.type_classes.tables_unchecked(main, 0);
        assert_eq!(
            tables.alignment_classes[0].members,
            [g[0], g[1]],
            "the tail of the class"
        );
        s.remove_direction_alignment_nodes(g[1]);
        assert_eq!(s.alignment_node(main, 0, g[1]), None);
        assert_eq!(s.relative_alignment(main, 0, g[1], g[0]), Ok(0));
        let tables = s.type_classes.tables_unchecked(main, 0);
        assert_eq!(tables.alignment_classes[0].members, [g[0]]);
    }

    #[test]
    fn the_include_joins_two_classes_and_adds_its_offset() {
        let (mut s, g, ..) = with_classes();
        let main = s.main;
        for x in [g[0], g[1], g[2]] {
            s.make_new_direction_alignment_class(main, x, 0);
        }
        assert_eq!(s.relative_alignment(main, 0, g[0], g[1]), Ok(0), "two classes");
        assert_eq!(s.relative_alignment(main, 0, g[0], g[0]), Ok(2), "the same node");
        assert!(s.include_alignment_class(main, 0, 1, 2, 3));
        assert_eq!(
            s.alignment_node(main, 0, g[1]),
            Some(AlignmentNode { class: 1, offset: 3 })
        );
        assert_eq!(s.relative_alignment(main, 0, g[0], g[1]), Ok(5), "the difference 3");
        assert_eq!(s.relative_alignment(main, 0, g[1], g[0]), Ok(4), "the difference −3");
        assert!(s.include_alignment_class(main, 0, 3, 1, 2));
        assert_eq!(
            s.alignment_node(main, 0, g[1]),
            Some(AlignmentNode { class: 3, offset: 1 })
        );
        assert_eq!(s.relative_alignment(main, 0, g[2], g[0]), Ok(3), "the difference 2");
        let tables = s.type_classes.tables_unchecked(main, 0);
        assert_eq!(tables.alignment_classes[2].members, [g[2], g[0], g[1]]);
        assert!(
            s.include_alignment_class(main, 0, 3, 3, 0),
            "the same class with no offset"
        );
        assert!(
            !s.include_alignment_class(main, 0, 3, 3, 1),
            "the same class with an offset"
        );
        assert!(s.include_alignment_class(main, 0, 3, 3, 1), "the byte +100 is set");
        s.erase_empty_alignment_classes(main, 0);
        let tables = s.type_classes.tables_unchecked(main, 0);
        assert_eq!(tables.alignment_classes.len(), 1);
        assert!(tables.alignment_classes[0].not_resolvable);
    }

    #[test]
    fn a_specified_alignment_joins_the_classes_of_the_two_geometries() {
        let (mut s, g, ..) = with_classes();
        let main = s.main;
        let h = crate::model::list::nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[g[6]].bonds)[0];
        let d = s.bonds[h].d_node;
        let [h1, h2] = s.d_nodes[d].bonds;
        let (g1, g2) = (s.bonds[h1].g_node, s.bonds[h2].g_node);
        s.make_new_direction_alignment_class(main, g1, 0);
        assert_eq!(
            s.update_direction_alignments(main, 0, d, 5),
            Ok(()),
            "a DISTANCE of two points"
        );
        s.make_new_direction_alignment_class(main, g2, 0);
        s.d_nodes[d].kind = ConstraintKind::COINCIDENT;
        assert_eq!(s.update_direction_alignments(main, 0, d, 5), Ok(()), "a COINCIDENT");
        s.d_nodes[d].kind = ConstraintKind::PERPENDICULAR;
        assert_eq!(s.update_direction_alignments(main, 0, d, 0), Ok(()), "no alignment");
        assert_eq!(s.relative_alignment(main, 0, g1, g2), Ok(0));
        // CURRENT of two points: the zero directions are parallel, thus the update makes no change.
        assert_eq!(s.update_direction_alignments(main, 0, d, 1), Ok(()), "CURRENT");
        assert_eq!(s.relative_alignment(main, 0, g1, g2), Ok(0));
        assert_eq!(s.update_direction_alignments(main, 0, d, 5), Ok(()));
        assert_eq!(s.relative_alignment(main, 0, g1, g2), Ok(5), "ANTICLOCKWISE");
        assert_eq!(
            s.update_direction_alignments(main, 0, d, 5),
            Ok(()),
            "the verify of the same value"
        );
        assert!(!s.type_classes.tables_unchecked(main, 0).alignment_classes[0].not_resolvable);
        assert_eq!(
            s.update_direction_alignments(main, 0, d, 4),
            Ok(()),
            "the verify of a different value"
        );
        assert!(s.type_classes.tables_unchecked(main, 0).alignment_classes[0].not_resolvable);
        // The verify of CURRENT of two points: the zero directions are perpendicular, thus no change.
        assert_eq!(
            s.update_direction_alignments(main, 0, d, 1),
            Ok(()),
            "the verify of CURRENT"
        );
    }

    #[test]
    fn a_mark_of_the_alignment_table_stops_the_reader() {
        let (mut s, g, ..) = with_classes();
        let main = s.main;
        s.make_new_direction_alignment_class(main, g[0], 0);
        assert_eq!(
            s.relative_alignment_root(main, 0, g[0], g[0]),
            Ok(0),
            "a point is not directed"
        );
        s.geometry_mut(g[0]).kind = GeometryKind::LINE;
        assert_eq!(s.relative_alignment_root(main, 0, g[0], g[0]), Ok(1), "the same line");
        s.write_alignment_mark(main, 0, "a case");
        let error = s.relative_alignment(main, 0, g[0], g[0]).expect_err("a mark");
        assert!(error.contains("0x3b9700") && error.contains("a case"), "{error}");
    }
}
