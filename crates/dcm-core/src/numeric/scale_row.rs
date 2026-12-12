//! The scale row and its gate: `DCM2_subdiagram::scale_row_allowed()` (0xab79d0),
//! `DCM2_subdiagram::scalable_components(a, b, g1, g2)` (0xab76c0), and `DCM2_scale_row` (0x6db3d0) (task N.3, part q).
//!
//! `process_for_resolve` (0xac7e40) and `process_for_compute` (0xac8e20) ask the gate when the scaling freedom is
//! free (`fix_scaling_freedom` gives 0). If the gate gives 1, the original makes a `DCM2_scale_row` (0x6db3d0) or a
//! `DCM2_pp_scale_row` (0x6db540) with the next row number ([`System::make_scale_row`]). The port keeps the two rows
//! as a [`ScaleRow`]; a `DCM2_pp_scale_row` has [`ScaleRow::pp`].
//!
//! # The measured calls (`gdb`)
//!
//! In `c8_angle_lines`, `process_for_resolve` asks the gate two times in each of the two drags (the steps 47 and 59).
//! Each time the subdiagram has 1 member, 2 fixed neighbours, and 3 v records. The byte +177 (`diagnostic_mode`) is 1,
//! and the solving mode +2432 is 0. `scalable_components` gives 0, thus the gate gives 0 and no scale row follows.
//! `c8_over_defined` does not ask the gate, because `fix_scaling_freedom` gives 1 there.

use dcm_frustum::app::Application;

use super::scaling::fixed_type;
use super::subdiagram::Subdiagram;
use crate::model::arena::Id;
use crate::system::nodes::{GNode, VNode};
use crate::system::{Partition, System};

/// The types that `scalable_components` (0xab76c0) accepts for the components 0 and 1 (the mask 0x43E17FD).
const SCALABLE_TYPES: u64 = 0x43E_17FD;

/// The coincident d node type (+236), which `scale_row_allowed` counts.
const COINCIDENT: i32 = 6;

/// Stop with a named panic for a path of the original that the port does not have.
fn not_in_slice(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) is not in the slice")
}

/// The four outputs of `scalable_components` (0xab76c0): two member components, each with its column (`comp`), its
/// component index, and its g node.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct ScalableComponents {
    /// The column of each component (the outputs `a` and `b`)
    pub columns: [i32; 2],
    /// The component index of each component (the stack array at `rsp+0x38`)
    pub components: [usize; 2],
    /// The g node of each component (the outputs `g1` and `g2`)
    pub nodes: [Id<GNode>; 2],
}

/// The fields of a `DCM2_scale_row` (vtable 0xdeca00, constructor 0x6db3d0, 0x50 bytes). The row has one row number
/// and no v record.
///
/// A `DCM2_pp_scale_row` (vtable 0xdeccc0, constructor 0x6db540, 0x60 bytes) is the same row with [`ScaleRow::pp`].
/// Its vtable differs from the vtable of the scale row only in the two destructors, `write_derivative` (slot 35),
/// `write_residual` (slot 38), and `type` (slot 52, 23 and not 22), thus the other slots of the port are the slots of
/// the scale row.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct ScaleRow {
    /// The byte +70: `scalable_components` gave two components
    pub found: bool,
    /// The byte +71: the first component is a point with a SYMMETRY to the second and no equal distance to it
    pub symmetric: bool,
    /// The columns of the two components (+72 and +76, −1 with no components)
    pub columns: [i32; 2],
    /// The fields of a `DCM2_pp_scale_row`, or `None` for a `DCM2_scale_row`
    pub pp: Option<PpScaleRow>,
}

/// The fields of a `DCM2_pp_scale_row` (0x6db540): two points and the distance between them at the construction.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct PpScaleRow {
    /// The two points (+72 and +80)
    pub nodes: [Id<GNode>; 2],
    /// The distance of the two points at the construction (+88): `D3U_vec2::length` of the first value minus the
    /// second value (slot 50, `value(true)`, the second point read first)
    pub distance: f64,
}

/// The result of the test of one component in `scalable_components` (0xab76c0).
enum Component {
    /// The component does not count (the next component of the same member)
    Skip,
    /// The component counts (LABEL_31)
    Take,
    /// The member has the type 8: the result of the function is 0
    Stop,
}

impl<F: Application> System<F> {
    /// The byte +376 of the subdiagram `s`: the constructor (0xabd7d0) writes `use_t_nodes` of its system
    /// ([`System::use_t_nodes`]): the manager globals byte +16, or a t node in the partition of the subdiagram (or of
    /// the list of its seed if the maker gave no partition). O(p) in the partitions for a seed in a list with no
    /// owner, else O(1).
    ///
    /// # Panics
    ///
    /// For a seed in a list with no owner while a partition has t nodes: the partition of the subdiagram is not known.
    #[must_use]
    pub fn subdiagram_t_nodes(&self, s: &Subdiagram) -> bool {
        if self.create_t_nodes() {
            return true;
        }
        let owner = s.partition.or_else(|| {
            let list = self.g_nodes[s.seed].links.list_field()?;
            match self.set_lists.get(&list) {
                Some(&set) => Some(self.partition_of(set)),
                None => self.owner.get(&list).copied(),
            }
        });
        match owner {
            Some(p) => self.use_t_nodes(p),
            None => {
                assert!(
                    self.partitions.iter().all(|(_, q)| q.global_data.t_nodes == 0),
                    "the byte +376 of a subdiagram whose seed is in a list with no owner, with t nodes, comes with \
                     task {}",
                    crate::system::value_nodes::TASK
                );
                false
            }
        }
    }

    /// The dimension system of a subdiagram (+32): [`Subdiagram::partition`], or else the owner of the list of the
    /// seed. O(1).
    ///
    /// # Panics
    ///
    /// With no partition, if the list of the seed has no owner (for example the temporary list of
    /// `seek_numerical`).
    #[must_use]
    pub fn subdiagram_partition(&self, s: &Subdiagram) -> Id<Partition> {
        if let Some(p) = s.partition {
            return p;
        }
        let list = self.g_nodes[s.seed].links.list_field();
        match list.and_then(|l| self.owner.get(&l)) {
            Some(&p) => p,
            None => not_in_slice(
                "the dimension system (+32) of a subdiagram with no partition and a seed in a list with no owner",
                0xab_79e1,
            ),
        }
    }

    /// `DCM2_idimension_system::solving_mode_localising()` (0x635ca0): the mode +2432 is 0, 4, or 5. O(1).
    #[must_use]
    pub fn solving_mode_localising(&self, p: Id<Partition>) -> bool {
        let mode = self.partitions[p].mode;
        mode == 0 || u32::try_from(mode - 4).is_ok_and(|x| x <= 1)
    }

    /// `DCM2_subdiagram::g_has_active_dependees(g)` (0xab3690) for a member `g` of `s`. O(n + b).
    ///
    /// 1. A type other than 4, 5, and 6 gives `false`.
    /// 2. `DCM2_g_node::active_dependees` ([`Self::active_dependees`]) of `g` gives `true` at once.
    /// 3. Slot 104 of a local subdiagram (`local_subdiagram`, 0x683300) gives 1, thus `false`. Slot 104 of the other
    ///    subdiagrams is the base `contains_pp_symmetry`, which the code does not call.
    /// 4. A `g` that is not a member (and whose set is not a member) gives `false`.
    /// 5. Else the descendants of the original of `g` (slot 62, [`Self::stack_children`]) from the top of the stack:
    ///    the first one that is not `g`, has active dependees, and is a member (or its set is) gives `true`. Else the
    ///    result is `false`.
    #[must_use]
    pub fn g_has_active_dependees(&self, s: &Subdiagram, g: Id<GNode>) -> bool {
        let kind = self.geometry(g).kind.0;
        if !(4..=6).contains(&kind) {
            return false;
        }
        if self.active_dependees(g) {
            return true;
        }
        let member = |x: Id<GNode>| {
            let set = self.my_set(x);
            s.g.iter().any(|r| r.node == x || Some(r.node) == set)
        };
        if s.local || !member(g) {
            return false;
        }
        self.stack_children(self.split_original(g))
            .into_iter()
            .rev()
            .any(|x| x != g && self.active_dependees(x) && member(x))
    }

    /// `DCM2_g_node_util::stack_children(g, stack)` (0x607c40): the descendants of `g` in the split children, then
    /// `g`. Each child of `g` (`child(k)` from the index 0) puts its own descendants on the stack first, and then
    /// itself. The last push (0x607c40 at its end) is `g`, thus `g` is the top. The result holds the stack from the
    /// bottom. O(n) in the descendants.
    #[must_use]
    pub fn stack_children(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        let mut stack = Vec::new();
        self.stack_children_into(g, &mut stack);
        stack.push(g);
        stack
    }

    /// `DCM2_g_node::stack_family_tree(stack)` (0x5f8db0): `g` and its descendants in the split children, in pre-order.
    /// `g` goes on the stack first, then each child of `g` (`child(k)` from the index 0) with its own family tree.
    /// The result holds the stack from the bottom. O(n) in the descendants.
    #[must_use]
    pub fn stack_family_tree(&self, g: Id<GNode>) -> Vec<Id<GNode>> {
        let mut stack = Vec::new();
        self.stack_family_tree_into(g, &mut stack);
        stack
    }

    /// The recursion of [`Self::stack_family_tree`]. O(n) in the descendants.
    fn stack_family_tree_into(&self, g: Id<GNode>, stack: &mut Vec<Id<GNode>>) {
        stack.push(g);
        for &c in self.split_nodes.children.get(&g).into_iter().flatten() {
            self.stack_family_tree_into(c, stack);
        }
    }

    /// The recursion of [`Self::stack_children`]. O(n) in the descendants.
    fn stack_children_into(&self, g: Id<GNode>, stack: &mut Vec<Id<GNode>>) {
        for &c in self.split_nodes.children.get(&g).into_iter().flatten() {
            self.stack_children_into(c, stack);
            stack.push(c);
        }
    }

    /// `DCM2_subdiagram::scalable_components(a, b, g1, g2)` (0xab76c0): two member components that a scale row can
    /// use, or `None` (the result 0). O(n·k) in the members and their components.
    ///
    /// Each member that is not a variable (slot 310, `variable_g`) and has no active dependees gives a maximum of one
    /// component. The loop stops when it has two components. For the component c of a member of the type t:
    ///
    /// 1. A type of the mask 0x43E17FD (with the point and the circles) counts only for c ≤ 1. The type 8 gives the
    ///    result 0. The types 7 and 9 count only for the first such component of the function. A line (type 1)
    ///    counts only for c = 0. The other types do not count.
    /// 2. A component with a fixed type (`fixed_type`, 0x74d3d0) does not count.
    /// 3. The second component does not count if its node is coincident to the first node (`coincident_to`), is
    ///    concentric to it, or has the same identity class (+144, more than 0). A point and a line (in the two
    ///    orders) go to `same_comp_pl` (0xaa51b0) with c = 0 of the line: its result `true` makes the component not
    ///    count (the jump to 0xab7905).
    ///
    /// The arguments of `same_comp_pl` come from the disassembly: (the component of the first, the present line) at
    /// 0xab7984, and (the present component, the first line) at 0xab79a8.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::g_has_active_dependees`].
    #[must_use]
    pub fn scalable_components(&self, s: &Subdiagram) -> Option<ScalableComponents> {
        let mut found: Vec<(Id<GNode>, i32, usize)> = Vec::with_capacity(2);
        let mut seen_7_or_9 = false;
        for r in &s.g {
            let g = r.node;
            if self.a_variable_g_node(g) || self.g_has_active_dependees(s, g) {
                continue;
            }
            let mut c = 0;
            while c < self.subdiagram_n_freedoms(s, g) {
                match self.scalable_component(s, g, c, &found, &mut seen_7_or_9) {
                    Component::Stop => return None,
                    Component::Take => {
                        found.push((g, r.columns[c], c));
                        break;
                    }
                    Component::Skip => {
                        c += 1;
                        if self.g_has_active_dependees(s, g) {
                            break;
                        }
                    }
                }
            }
            if found.len() == 2 {
                break;
            }
        }
        let [(g1, a, c1), (g2, b, c2)] = found.as_slice() else {
            return None;
        };
        Some(ScalableComponents {
            columns: [*a, *b],
            components: [*c1, *c2],
            nodes: [*g1, *g2],
        })
    }

    /// The test of the component `c` of the member `g` in `scalable_components` (0xab77e3 thru 0xab79bd). O(b) in
    /// the bonds for `coincident_to`.
    fn scalable_component(
        &self,
        s: &Subdiagram,
        g: Id<GNode>,
        c: usize,
        found: &[(Id<GNode>, i32, usize)],
        seen_7_or_9: &mut bool,
    ) -> Component {
        let kind = self.geometry(g).kind.0;
        let Some(bit) = u32::try_from(kind).ok().filter(|&t| t <= 26).map(|t| 1_u64 << t) else {
            return Component::Skip;
        };
        if bit & SCALABLE_TYPES != 0 {
            if c > 1 {
                return Component::Skip;
            }
            if matches!(kind, 7 | 9) {
                if *seen_7_or_9 {
                    return Component::Skip;
                }
                *seen_7_or_9 = true;
            } else if kind == 8 {
                return Component::Stop;
            }
        } else if kind != 1 || c != 0 {
            return Component::Skip;
        }
        let record = s.g.iter().find(|r| r.node == g).expect("a member has a record");
        if fixed_type(record, c) != 0 {
            return Component::Skip;
        }
        let [(first, _, first_c)] = found else {
            return Component::Take;
        };
        let first = *first;
        if self.coincident_to(first, g) || self.concentric(first, g) {
            return Component::Skip;
        }
        let class = self.g_nodes[g].identity_class;
        if class > 0 && class == self.g_nodes[first].identity_class {
            return Component::Skip;
        }
        let first_kind = self.geometry(first).kind.0;
        let same = match kind {
            0 if first_kind == 1 && *first_c == 0 => self.same_comp_pl(s, c, first),
            1 if c == 0 && first_kind == 0 => self.same_comp_pl(s, *first_c, g),
            _ => false,
        };
        if same {
            return Component::Skip;
        }
        Component::Take
    }

    /// `same_comp_pl(point, c, line, 0, s)` (its part 0xaa51b0) for the component `c` of a point and a `line`: `true`
    /// if the component of the point moves along the line. O(n + b) in the walk of `angle_to_fixed`.
    ///
    /// 1. F = `DCM2_g_node::angle_to_fixed(null, true)` of the line ([`Self::angle_to_fixed_through_parents`]) must
    ///    be a fixed neighbour of `s` (the records +88). Else the result is `false`.
    /// 2. d is the direction of F (slot 172, `direction(true, true)`). If the line is perpendicular to F
    ///    (`DCM2_g_node::perpendicular`), d becomes (d.y, −d.x). Else the line must be parallel to F
    ///    (`DCM2_g_node::parallel`, the parallel class +148), else the result is `false`.
    /// 3. The component 0 gives Lg > |d.x|, and the component 1 gives Lg > |d.y|, with Lg the linear accuracy of
    ///    the g2 globals of the geometry of the line (+8, then +88). Another component gives `false`.
    fn same_comp_pl(&self, s: &Subdiagram, c: usize, line: Id<GNode>) -> bool {
        let Some(fixed) = self.angle_to_fixed_through_parents(line) else {
            return false;
        };
        if !s.fixed.iter().any(|r| r.node == fixed) {
            return false;
        }
        let view = self.bond_globals().view;
        let mut d = self.bond_geometry(fixed).direction(&view);
        if self.perpendicular(line, fixed) {
            d = d3u::geom::Vec2::new(d.y, -d.x);
        } else if !self.g_parallel(line, fixed) {
            return false;
        }
        let accuracy = self.globals.linear_accuracy;
        match c {
            0 => accuracy > d.x.abs(),
            1 => accuracy > d.y.abs(),
            _ => false,
        }
    }

    /// `DCM2_subdiagram::scale_row_allowed()` (0xab79d0). O(n·k + m) in the records and the v records.
    ///
    /// 1. If the solving mode is localising ([`Self::solving_mode_localising`]) and the subdiagram is not in the
    ///    diagnostic mode (+177), the result is `false`. Else the result r is [`Self::scalable_components`]. With
    ///    no components, the result is `false`.
    /// 2. The members, then the fixed neighbours: count the points and the lines. A record of a different type
    ///    counts as an equal size (slot 266, `equal_size`) or a 2D pattern star (slot 112, `patt2d_star`). Else the
    ///    result is r.
    /// 3. The v records: each must be a d node (slot 3). Count the coincidents (+236 = 6), the internal equal
    ///    distances, and the types 48 and 47. A different d node gives r.
    /// 4. With 5 members, 1 line, and 3 points: 1 equal size and 5 v records give `false` for 3 coincidents and 2
    ///    internal equal distances. 1 pattern star and 6 v records give `false` for 3 coincidents, one type 48, and
    ///    two types 47. Each other case gives r.
    ///
    /// Slot 266 of a g node is not 0 only for a `DCM2_equal_size` (0x47f780 gives the node). Slot 112 (+896, the call
    /// at 0xab7ba6) is not 0 only for a `DCM2_patt2d_star` (0x35c810): a star of the kind
    /// [`crate::system::star::StarKind::Pattern2d`]. Thus a symmetry star or a pattern star in the records gives r.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::scalable_components`].
    #[must_use]
    pub fn scale_row_allowed(&self, s: &Subdiagram) -> bool {
        let p = self.subdiagram_partition(s);
        if self.solving_mode_localising(p) && !s.diagnostic {
            return false;
        }
        if self.scalable_components(s).is_none() {
            return false;
        }
        let (mut points, mut lines, mut equal_sizes, mut pattern_stars) = (0, 0, 0, 0);
        for r in s.g.iter().chain(&s.fixed) {
            let star = self.g_nodes[r.node].star.as_ref().map(|x| x.kind);
            match self.geometry(r.node).kind.0 {
                0 => points += 1,
                1 => lines += 1,
                _ if self.g_nodes[r.node].equal_size.is_some() => equal_sizes += 1,
                _ if star == Some(crate::system::star::StarKind::Pattern2d) => pattern_stars += 1,
                _ => return true,
            }
        }
        let (mut coincidents, mut internal, mut type_48, mut type_47) = (0, 0, 0, 0);
        for v in &s.v {
            let VNode::D(d) = v.node else {
                return true;
            };
            let kind = self.d_nodes[d].kind.0;
            if kind == COINCIDENT {
                coincidents += 1;
            } else if self.an_internal_equal_distance(d) {
                internal += 1;
            } else if kind == 48 {
                type_48 += 1;
            } else if kind == 47 {
                type_47 += 1;
            } else {
                return true;
            }
        }
        let shape = s.g.len() == 5 && lines == 1 && points == 3;
        if shape && equal_sizes == 1 && s.v.len() == 5 {
            return !(coincidents == 3 && internal == 2);
        }
        if shape && pattern_stars == 1 && s.v.len() == 6 {
            return !(coincidents == 3 && type_48 == 1 && type_47 == 2);
        }
        true
    }

    /// The scale row after the gate: the path at `address` of `caller`. O(n·k + b) in the records and the bonds of
    /// the two components.
    ///
    /// In `process_for_resolve` (0xac8c8b) the byte +367 becomes `true` if slot 58 of the seed
    /// (`computing_object_type`) gives 1. In `process_for_compute` (0xac9f37) the byte +367 of the last resolve stays.
    /// With the byte, `pp_scale_row_allowed` (0xaaf9c0) can select a `DCM2_pp_scale_row` (0x6db540). Else the
    /// original makes a `DCM2_scale_row(m, list)` (0x6db3d0): its row number is m, and m increases by 1.
    ///
    /// The constructor writes +70 with `scalable_components` (the columns of the two components go to +72 and +76).
    /// The byte +71 becomes 1 if the first component is a point, `DCM2_g_node::symmetry_between(g1, g2, null)`
    /// gives a bond, and `DCM2_g_node::any_equal_distances(g1, g2)` (0x4649b0) gives no d node.
    ///
    /// `gdb` measured the CAD seeds 23076 and 35801 (`process_for_resolve`, the row number 2) and 29587 and 34863
    /// (`process_for_compute`, the row numbers 8 and 10, the byte +70 1 and the byte +71 0).
    ///
    /// The row has no v record. The field `v` of the port is `usize::MAX`, and the field `d` is the node of the
    /// first v record, which no slot of the scale row reads.
    ///
    /// With the byte +367 and two points of [`Self::pp_scale_row_allowed`], the row is a `DCM2_pp_scale_row`
    /// (0x6db540) of the two points: its row number is m, and m increases by 1.
    ///
    /// # Panics
    ///
    /// For a subdiagram with no v record.
    pub fn make_scale_row(&self, s: &mut Subdiagram, caller: &str, address: u32) {
        if caller == "process_for_resolve" {
            s.flag_367 = self.lc_computing_object_type(s.seed) == 1;
        }
        let node =
            s.v.first()
                .unwrap_or_else(|| not_in_slice("a scale row in a subdiagram with no v record", address))
                .node;
        if s.flag_367
            && let Some(nodes) = self.pp_scale_row_allowed(s)
        {
            let view = self.bond_globals().view;
            let second = self.bond_geometry(nodes[1]).value(&view);
            let first = self.bond_geometry(nodes[0]).value(&view);
            let row = ScaleRow {
                found: false,
                symmetric: false,
                columns: [-1, -1],
                pp: Some(PpScaleRow {
                    nodes,
                    distance: (first - second).length(),
                }),
            };
            let mut matrix_row = super::process::MatrixRow::without_record(usize::MAX, node, 1, s.m);
            matrix_row.scale = Some(row);
            s.rows.push(matrix_row);
            s.m += 1;
            return;
        }
        let components = self.scalable_components(s);
        let symmetric = components.is_some_and(|c| {
            let [g1, g2] = c.nodes;
            self.geometry(g1).kind.0 == 0
                && self.symmetry_between(g1, g2).is_some()
                && !self.any_equal_distances_to(g1, g2)
        });
        let row = ScaleRow {
            found: components.is_some(),
            symmetric,
            columns: components.map_or([-1, -1], |c| c.columns),
            pp: None,
        };
        let mut matrix_row = super::process::MatrixRow::without_record(usize::MAX, node, 1, s.m);
        matrix_row.scale = Some(row);
        s.rows.push(matrix_row);
        s.m += 1;
    }

    /// `DCM2_subdiagram::pp_scale_row_allowed(&g1, &g2)` (0xaaf9c0, with its part 0xaa3990) after the test of the byte
    /// +367: two points of the members. O(n) in the members.
    ///
    /// The members from the record 0: the first point is P. For each next point Q, if the distance of the values
    /// (slot 50, `value(true)`: `length(Q − P)`, with P read first) is more than L (the manager globals +88, `>`, thus
    /// a NaN does not count) and the columns of the component 0 (`DCM2_numeric_g::comp(0)`, +16) of P and Q differ,
    /// the result is (P, Q). Else `None`.
    #[must_use]
    pub fn pp_scale_row_allowed(&self, s: &Subdiagram) -> Option<[Id<GNode>; 2]> {
        let view = self.bond_globals().view;
        let linear = self.globals.resolutions.linear;
        let mut first: Option<&super::subdiagram::NumericG> = None;
        for r in &s.g {
            if self.geometry(r.node).kind.0 != 0 {
                continue;
            }
            let Some(p) = first else {
                first = Some(r);
                continue;
            };
            let a = self.bond_geometry(p.node).value(&view);
            let b = self.bond_geometry(r.node).value(&view);
            if (b - a).length() > linear && p.columns.first() != r.columns.first() {
                return Some([p.node, r.node]);
            }
        }
        None
    }

    /// `DCM2_g_node::any_equal_distances(b)` (0x4649b0) of `a`: `true` if an active equal distance bond of `a`
    /// (`store_all_active_equal_dist`) goes to a node with the identity class (+144, more than 0) of `b`. The original
    /// gives the d node of the first such bond, from the top of the stack. O(b).
    fn any_equal_distances_to(&self, a: Id<GNode>, b: Id<GNode>) -> bool {
        let class = self.g_nodes[b].identity_class;
        let mut stack = Vec::new();
        self.store_all_active_equal_dist(a, None, &mut stack);
        stack.iter().any(|&h| {
            let other = self.g_nodes[self.other_node(h)].identity_class;
            other > 0 && other == class
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numeric::subdiagram::tests::free_angle_lines;

    /// The subdiagram of the line 2 of the free angle lines after `process_for_resolve`: the members are the line 2
    /// and the point 3, and the fixed neighbours are the line 1 and the point 4.
    fn processed() -> (System<crate::system::test_app::TestApp>, Subdiagram) {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        sub.params_374 = true;
        s.collect_members(&mut sub);
        s.estimate_size(&mut sub);
        assert!(s.process_for_resolve(&mut sub, false));
        (s, sub)
    }

    #[test]
    fn the_localising_modes_are_0_4_and_5() {
        let (mut s, [l1, ..], _) = free_angle_lines();
        let p = s.partition_of(l1);
        let localising: Vec<i32> = (-1..8)
            .filter(|&m| {
                s.partitions[p].mode = m;
                s.solving_mode_localising(p)
            })
            .collect();
        assert_eq!(localising, [0, 4, 5]);
        // The partition of a subdiagram: the field +32, else the owner of the list of the seed.
        let mut sub = Subdiagram::new(l1, false);
        assert_eq!(s.subdiagram_partition(&sub), p);
        // A seed in a list with no owner, as in `seek_numerical`.
        let temp = s.g_lists.insert(crate::model::list::NodeList::new());
        crate::model::list::move_to_list(&mut s.g_nodes, &mut s.g_lists, l1, Some(temp), None);
        let owner = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| s.subdiagram_partition(&sub)));
        assert!(owner.is_err());
        sub.partition = Some(p);
        assert_eq!(s.subdiagram_partition(&sub), p);
    }

    /// One member gives a maximum of one component. Thus a subdiagram with one member has no scalable components
    /// (the measured case of `c8_angle_lines`), and the gate gives `false`.
    #[test]
    fn one_member_gives_no_scalable_components() {
        let (mut s, mut sub) = processed();
        let p = s.partition_of(sub.seed);
        s.partitions[p].mode = 0;
        sub.diagnostic = true;
        let line = sub.g[0].clone();
        sub.g.retain(|r| s.geometry(r.node).kind.0 == 1);
        assert_eq!(sub.g.len(), 1);
        assert_eq!(s.scalable_components(&sub), None);
        assert!(!s.scale_row_allowed(&sub));
        // The localising mode out of the diagnostic mode gives `false` before the components.
        sub.diagnostic = false;
        sub.g.push(line);
        assert!(!s.scale_row_allowed(&sub));
    }

    /// The line 2 and the point 3 are coincident. The coincident bond of the line goes to the point, and with an
    /// identity class of the point the second component does not count. With no class, the pair goes to
    /// `same_comp_pl`, which is not in the port.
    #[test]
    fn a_coincident_pair_gives_no_second_component() {
        let (mut s, mut sub) = processed();
        sub.diagnostic = true;
        let (l2, p3) = (sub.g[0].node, sub.g[1].node);
        let (l2, p3) = if s.geometry(l2).kind.0 == 1 { (l2, p3) } else { (p3, l2) };
        // The free unknowns of the two members: the components 0 of the line and the point.
        for r in &mut sub.g {
            r.fixed.fill(0);
        }
        sub.g.sort_by_key(|r| s.geometry(r.node).kind.0 != 1);
        s.g_nodes[p3].identity_class = 9;
        s.g_nodes[l2].identity_class = 0;
        s.g_nodes[l2].classes = [0; 4];
        assert!(s.coincident_to(l2, p3));
        assert_eq!(s.scalable_components(&sub), None);
        // With no class, the pair goes to `same_comp_pl`: the line 2 and the fixed line 1 have no parallel class,
        // thus the point counts as the second component.
        s.g_nodes[p3].identity_class = 0;
        let found = s.scalable_components(&sub).expect("two components");
        assert_eq!(found.nodes, [l2, p3]);
    }

    /// Two lines with no common class give two components. With a member that is not a point or a line, and not
    /// an equal size, the gate gives the result of the components.
    #[test]
    fn two_free_lines_give_two_components() {
        let (mut s, mut sub) = processed();
        sub.diagnostic = true;
        let line = sub
            .g
            .iter()
            .find(|r| s.geometry(r.node).kind.0 == 1)
            .expect("the line 2")
            .clone();
        let fixed_line = sub
            .fixed
            .iter()
            .map(|r| r.node)
            .find(|&g| s.geometry(g).kind.0 == 1)
            .expect("the fixed line 1");
        let mut second = line.clone();
        second.node = fixed_line;
        second.fixed.fill(0);
        second.columns = vec![7, 8, 9];
        let mut first = line;
        first.fixed.fill(0);
        sub.g = vec![first.clone(), second];
        for g in [first.node, fixed_line] {
            s.g_nodes[g].classes = [0; 4];
            s.g_nodes[g].identity_class = 0;
        }
        let found = s.scalable_components(&sub).expect("two components");
        assert_eq!(found.nodes, [first.node, fixed_line]);
        assert_eq!(found.columns, [first.columns[0], 7]);
        assert_eq!(found.components, [0, 0]);
        // Two lines and two fixed records, with v records that are not coincidents: the gate gives the result 1.
        assert!(s.scale_row_allowed(&sub));
    }

    /// `DCM2_scale_row::write_derivative` (0x70ecb0) adds 1.0 to the first column and 1.0 (or −1.0 with the byte +71)
    /// to the second column, in the row of its number. With no components it writes nothing. The residual is 0.
    #[test]
    fn the_scale_row_adds_its_two_derivatives() {
        let (s, mut sub) = processed();
        let mut row = super::super::process::MatrixRow::without_record(usize::MAX, sub.v[0].node, 1, 1);
        let mut scale = ScaleRow {
            found: true,
            symmetric: false,
            columns: [0, 2],
            pp: None,
        };
        row.scale = Some(scale);
        let mut j = dcm_matrix::Matrix::zeros(3, 3);
        *j.get_mut(1, 0).expect("in J") = 0.5;
        System::<crate::system::test_app::TestApp>::write_scale_derivative(&row, &scale, &mut j);
        assert_eq!(
            (j.get(1, 0), j.get(1, 2), j.get(0, 0)),
            (Some(1.5), Some(1.0), Some(0.0))
        );
        scale.symmetric = true;
        System::<crate::system::test_app::TestApp>::write_scale_derivative(&row, &scale, &mut j);
        assert_eq!(j.get(1, 2), Some(0.0));
        scale.found = false;
        System::<crate::system::test_app::TestApp>::write_scale_derivative(&row, &scale, &mut j);
        assert_eq!(j.get(1, 0), Some(2.5));
        let mut r = vec![7.0; 3];
        sub.rows.push(row);
        let last = sub.rows.last().expect("the scale row");
        s.write_residual(&sub, last, &mut r);
        assert_eq!(r, [7.0, 0.0, 7.0]);
    }

    /// The scale row (0x6db3d0) gets the row number m, and m increases by 1. Its fields come from
    /// `scalable_components`. The byte +367 stops the port.
    #[test]
    fn the_scale_row_takes_the_next_row_number() {
        // The two free lines of `two_free_lines_give_two_components`.
        let (mut s, mut sub) = processed();
        let line = sub
            .g
            .iter()
            .find(|r| s.geometry(r.node).kind.0 == 1)
            .expect("the line 2")
            .clone();
        let fixed_line = sub
            .fixed
            .iter()
            .map(|r| r.node)
            .find(|&g| s.geometry(g).kind.0 == 1)
            .expect("the fixed line 1");
        let mut second = line.clone();
        second.node = fixed_line;
        second.fixed.fill(0);
        second.columns = vec![7, 8, 9];
        let mut first = line;
        first.fixed.fill(0);
        sub.g = vec![first.clone(), second];
        for g in [first.node, fixed_line] {
            s.g_nodes[g].classes = [0; 4];
            s.g_nodes[g].identity_class = 0;
        }
        let (m, rows) = (sub.m, sub.rows.len());
        let components = s.scalable_components(&sub);
        s.make_scale_row(&mut sub, "process_for_compute", 0xac_9f37);
        assert_eq!((sub.m, sub.rows.len()), (m + 1, rows + 1));
        let row = sub.rows.last().expect("the scale row");
        assert_eq!(row.numbers, [m]);
        let scale = row.scale.expect("the fields of the scale row");
        assert!(scale.found && !scale.symmetric);
        assert_eq!(Some(scale.columns), components.map(|c| c.columns));
        assert!(!row.attaches(0));
        // The byte +367 with no two points of `pp_scale_row_allowed` (the members are two lines) gives a
        // `DCM2_scale_row` again.
        sub.flag_367 = true;
        assert_eq!(s.pp_scale_row_allowed(&sub), None);
        s.make_scale_row(&mut sub, "process_for_compute", 0xac_9f37);
        assert_eq!(sub.m, m + 2);
        assert!(sub.rows.last().and_then(|r| r.scale).is_some_and(|x| x.pp.is_none()));
    }
}
