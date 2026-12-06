//! The equally local pair g node of the localised modes 4 and 5: `DCM2_equally_local_pair` (vtable 0xdc3518,
//! constructor 0x47d010), which the code 5 of `DCM2_g_node::resolve` makes (`equally_local_pair_resolve`, 0x47a2d0).
//!
//! The pair resolves two equally local geometries g1 and g2 together. Its bonds between g1 and g2 (+544 and +552)
//! move the two geometries toward each other by halves, and its supports (+560, the count +568) then move the two
//! geometries together. The pair overrides these slots of the g node vtable 0xe0cb18 (read in the relocations of
//! the library): 21 (`erase`), 58 (`computing_object_type`, 11), 168 and 169 (`equally_local_pair`), 176
//! (`move_supports`), 181 (`passify_all_active`), 185 (`compute`), 186 (`restore_graph`), 187
//! (`restore_subgraphs`), 194 (`initialise`), 213 thru 216 (the transient and the computing bonds), 221
//! (`enter_lc_subdiag`), 318 (`generate_foa_data`), and the export slots.
//!
//! Measured with `gdb` in the api seed 3631 (`DCM_old_re_evaluate_mode` with `DCM_LOCALISED_SOLVE`): the points
//! app#1 and app#4 on one line, with a DISTANCE between them, make one pair with the DISTANCE between them and two
//! COINCIDENT supports. Each compute runs `compute_from_bond_between` and then `compute_from_supports`.

use dcm_frustum::app::Application;

use super::super::nodes::{Bond, GNode, Geometry};
use super::super::{Partition, System};
use crate::compute::ComputeArgs;
use crate::construct::dispatch::GeometrySolver;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list};
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::system::type_classes::GComp;
use d3u::geom::Vec2;
use d3u::maths;
use dcm_types::AppPtr;

/// The internal status `RESOLVED`.
const RESOLVED: i32 = 11;
/// The internal status 13 that the compute and `restore_graph` write.
const STATUS_13: i32 = 13;
/// The resolvable type 4 that `move_supports` writes into g1 and g2 (+288).
const PLAIN_RESOLVE: i32 = 4;
/// The component bits of a geometry with an offset 1 (`g_comp & 0x10A`).
const OFFSET_1_COMPONENTS: u32 = 0x10A;
/// The component bits of a geometry with an offset 2 (`g_comp & 0x14`).
const OFFSET_2_COMPONENTS: u32 = 0x14;

/// The data of a `DCM2_equally_local_pair` (+528 thru +583). Each field gives its offset.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct EquallyLocalPairData {
    /// The first geometry (+528): the node of the code 5
    pub g1: Id<GNode>,
    /// The second geometry (+536): the equally local partner
    pub g2: Id<GNode>,
    /// The bonds of g1 that go to g2 (+544 and +552), at most two, in the order of the bond list of g1
    pub between: Vec<Id<Bond>>,
    /// The supports (+560, the count +568): the other active bonds of g1, from the last to the first, then the
    /// active bonds of g2 that do not go to g1, from the last to the first
    pub supports: Vec<Id<Bond>>,
    /// The root of the bonds between (+572)
    pub root_between: i32,
    /// The roots of the supports with the translation-only forms (+576) and without them (+580)
    pub roots: [i32; 2],
}

impl<F: Application> System<F> {
    /// The data of the pair `pair`. O(1).
    ///
    /// # Panics
    ///
    /// If `pair` is not an equally local pair.
    fn elp(&self, pair: Id<GNode>) -> &EquallyLocalPairData {
        self.g_nodes[pair]
            .equally_local_pair
            .as_deref()
            .expect("an equally local pair holds its data")
    }

    /// `DCM2_g_node::equally_local_pair_resolve(R, U)` (0x47a2d0), the resolve of the code 5. The result is `true`
    /// if a pair resolves. O(b) in the bonds of the two nodes, plus the resolves of g1 and g2.
    ///
    /// 1. A node with a bond count (+16 of +168) more than 0 that is not a pair walks its bonds from the head: the
    ///    first node at the other end that is not a pair, has the geometry type of `g`, the same depth (+272, more
    ///    than 0), and a heap key (+264) within the linear resolution, is g2. The pair is
    ///    `DCM2_equally_local_pair(g, g2, U)` ([`Self::new_equally_local_pair`]).
    /// 2. Else `connected_equally_local_node` (0x47a060) gives the node of a `DCM2_equally_local_pair_midpoint`.
    /// 3. Slot 194 (`initialise`: the roots), `resolve_common(R)`, slot 181 (`passify_all_active`), and slot 176
    ///    (`move_supports(U)`). The result is `true`.
    ///
    /// # Panics
    ///
    /// For the midpoint pair (`DCM2_equally_local_pair_midpoint`, task K.5), and for the panics of the steps.
    pub(crate) fn equally_local_pair_resolve(
        &mut self,
        p: Id<Partition>,
        g: Id<GNode>,
        unknown: Id<NodeList<GNode>>,
    ) -> bool {
        let kind = self.geometry(g).kind;
        let partner = if self.g_nodes[g].bond_counts.0[0] > 0 && self.g_nodes[g].equally_local_pair.is_none() {
            self.active_bonds(g).into_iter().map(|h| self.other_node(h)).find(|&q| {
                let (a, b) = (&self.g_nodes[g], &self.g_nodes[q]);
                b.equally_local_pair.is_none()
                    && self.geometry(q).kind == kind
                    && b.depth == a.depth
                    && a.depth > 0
                    && crate::branch::jbe((a.heap_key - b.heap_key).abs(), self.globals.resolutions.linear)
            })
        } else {
            None
        };
        let Some(g2) = partner else {
            assert!(
                self.connected_equally_local_node(g).is_none(),
                "DCM2_equally_local_pair_midpoint (0x47e7d0) of equally_local_pair_resolve comes with task K.5"
            );
            return false;
        };
        let pair = self.new_equally_local_pair(g, g2, unknown);
        self.elp_initialise(pair);
        let resolved = self.partitions[p].resolved;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, pair, Some(resolved), None);
        let partition = &mut self.partitions[p];
        self.g_nodes[pair].sequence = partition.plan_counter;
        partition.plan_counter += 1;
        self.set_node_status(pair, RESOLVED);
        self.elp_passify_all_active(pair);
        self.elp_move_supports(p, pair, unknown);
        true
    }

    /// The constructor `DCM2_equally_local_pair(globals, data, g1, g2, U)` (0x47d010): a g node with no
    /// application geometry and the type `NOT_GEOMETRY` at the head of `U`, with the data of the pair. O(b) in the
    /// bonds of g1 and g2.
    ///
    /// The active bonds of g1 (the count +16 of +168) from the head: a bond to g2 (the node of the list of its pair
    /// bond) goes to +544, then +552. Each other bond goes onto a stack. The active bonds of g2 that do not go to g1
    /// go onto a second stack. The supports are the first stack from its top, then the second stack from its top.
    fn new_equally_local_pair(&mut self, g1: Id<GNode>, g2: Id<GNode>, unknown: Id<NodeList<GNode>>) -> Id<GNode> {
        let mut between = Vec::new();
        let mut own = Vec::new();
        for h in self.active_bonds(g1) {
            if self.other_node(h) == g2 {
                between.push(h);
            } else {
                own.push(h);
            }
        }
        assert!(
            (1..=2).contains(&between.len()),
            "an equally local pair has one or two bonds between its nodes (+544 and +552)"
        );
        let other: Vec<Id<Bond>> = self
            .active_bonds(g2)
            .into_iter()
            .filter(|&h| self.other_node(h) != g1)
            .collect();
        let supports = own.into_iter().rev().chain(other.into_iter().rev()).collect();
        let mut geometry = Geometry::new(GeometryKind::NOT_GEOMETRY, AppPtr::NULL, false);
        geometry.internal = true;
        let bonds = self.bond_lists.insert(NodeList::new());
        let pair = self.insert_g_node(geometry, bonds);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, pair, Some(unknown), None);
        self.g_nodes[pair].equally_local_pair = Some(Box::new(EquallyLocalPairData {
            g1,
            g2,
            between,
            supports,
            root_between: 0,
            roots: [0, 0],
        }));
        pair
    }

    /// `DCM2_equally_local_pair::erase()` (slot 21, 0x47e800): the supports array goes, then `DCM2_g_node::erase`
    /// (0x5fb5b0). `system(true)` of the pair is 1 (its geometry is internal), thus no `erasing` call and no
    /// `erased_node` callback. O(1).
    ///
    /// # Panics
    ///
    /// If the node is not a pair, or if it has a bond.
    pub(crate) fn erase_equally_local_pair(&mut self, pair: Id<GNode>) {
        let list = self.g_nodes[pair].bonds;
        assert!(
            self.g_nodes[pair].equally_local_pair.is_some() && self.bond_lists[list].is_empty(),
            "the erase of an equally local pair with a bond (0x5fb5b0) is not in the slice"
        );
        move_to_list(&mut self.g_nodes, &mut self.g_lists, pair, None, None);
        let node = self.g_nodes.remove(pair).expect("the pair is in the arena");
        self.bond_lists.remove(list);
        self.geometries.remove(node.geometry);
    }

    /// `DCM2_equally_local_pair::must_be_numerical()` (slot 367, 0x47cb30): `true` if only the local subdiagram can
    /// compute the pair. O(s) in the supports.
    ///
    /// - A line: `true` only with one bond between whose d node is a PARALLEL (4) and two supports.
    /// - An ellipse: with one bond between and no support, the opposite of slot 105 (`angle`) of the d node between.
    ///   Else `true`.
    /// - A circle (the type 2): a variable circle whose supports have more than two rows (slot 64, `n_constraints`)
    ///   gives `true`. Then a support of the type CONCENTRIC (2) gives `true`. Then a first bond between that is a
    ///   CONCENTRIC, or a second bond between that is a CONCENTRIC, gives `true`. With one bond between and
    ///   supports, a first bond between with the bit 0 of +296 clear and a support that is a non-rigid bond gives
    ///   `true`. Then a bond between that is a non-rigid bond gives `true`. Else `false`.
    /// - Each other type: `false`.
    fn elp_must_be_numerical(&self, pair: Id<GNode>) -> bool {
        let data = self.elp(pair);
        let kind = |h: Id<Bond>| self.d_nodes[self.bonds[h].d_node].kind;
        let first = data.between[0];
        match self.geometry(data.g1).kind.0 {
            1 => data.between.len() == 1 && kind(first) == ConstraintKind::PARALLEL && data.supports.len() == 2,
            3 => {
                if data.between.len() == 1 && data.supports.is_empty() {
                    !self.d_angle(self.bonds[first].d_node)
                } else {
                    true
                }
            }
            2 => {
                if self.a_variable_circle(data.g1) {
                    let rows: i32 = data.supports.iter().map(|&h| self.d_rows(self.bonds[h].d_node)).sum();
                    if rows > 2 {
                        return true;
                    }
                }
                if data.supports.iter().any(|&h| kind(h) == ConstraintKind::CONCENTRIC) {
                    return true;
                }
                if kind(first) == ConstraintKind::CONCENTRIC {
                    return true;
                }
                if let Some(&second) = data.between.get(1) {
                    if kind(second) == ConstraintKind::CONCENTRIC {
                        return true;
                    }
                } else if !data.supports.is_empty()
                    && self.d_nodes[self.bonds[first].d_node].flags & 1 == 0
                    && data.supports.iter().any(|&h| self.non_rigid_bond(self.bonds[h].d_node))
                {
                    return true;
                }
                data.between.iter().any(|&h| self.non_rigid_bond(self.bonds[h].d_node))
            }
            _ => false,
        }
    }

    /// `DCM2_equally_local_pair::initialise()` (slot 194, 0x47d790): `root_from_bond_between` (0x47d5d0) into +572,
    /// then `root_from_supports` (0x47d6a0). O(b) plus the roots.
    ///
    /// A pair that must be numerical gets the roots −1. Else the solver of the bonds between, each loaded with the
    /// node g1 and no value, gives +572. The solver of the supports, each loaded with its own node and no value,
    /// gives +576 with the byte +1657 set, and then +580 with the byte +1657 clear. The roots write the dimension
    /// data of the bonds.
    fn elp_initialise(&mut self, pair: Id<GNode>) {
        if self.elp_must_be_numerical(pair) {
            let data = self.g_nodes[pair].equally_local_pair.as_deref_mut().expect("a pair");
            data.root_between = -1;
            data.roots = [-1, -1];
            return;
        }
        let data = self.elp(pair).clone();
        let mut solver = int_solver(
            data.between
                .iter()
                .map(|&h| self.load_into_bond_with_node(h, data.g1, false).0)
                .collect(),
        );
        let root_between = solver.root();
        let written: Vec<_> = solver.bonds.iter().map(|b| b.dimension).collect();
        for (&h, dimension) in data.between.iter().zip(written) {
            self.store_bond_roots(h, dimension);
        }
        let mut solver = int_solver(
            data.supports
                .iter()
                .map(|&h| self.load_into_bond_of_node(h, false).0)
                .collect(),
        );
        solver.translate_only = true;
        let first = solver.root();
        solver.translate_only = false;
        let second = solver.root();
        let written: Vec<_> = solver.bonds.iter().map(|b| b.dimension).collect();
        for (&h, dimension) in data.supports.iter().zip(written) {
            self.store_bond_roots(h, dimension);
        }
        let data = self.g_nodes[pair].equally_local_pair.as_deref_mut().expect("a pair");
        data.root_between = root_between;
        data.roots = [first, second];
    }

    /// `DCM2_equally_local_pair::passify_all_active()` (slot 181, 0x47cda0). O(b) in the bonds of the pair.
    ///
    /// Each support: its d node gets the status 11, the pair bond (+64) becomes passive, slot 61 of the d node
    /// (`free_subgraph`), and the support becomes passive. Each bond between: the bond and its pair bond become
    /// passive, the d node gets the status 11, and slot 61 of the d node.
    fn elp_passify_all_active(&mut self, pair: Id<GNode>) {
        let data = self.elp(pair).clone();
        for &h in &data.supports {
            let d = self.bonds[h].d_node;
            self.set_d_status(d, RESOLVED);
            self.passify_bond(self.bonds[h].pair.expect("a support has a pair bond"));
            self.d_free_subgraph(d);
            self.passify_bond(h);
        }
        for &h in &data.between {
            self.passify_bond(h);
            self.passify_bond(self.bonds[h].pair.expect("a bond between has a pair bond"));
            let d = self.bonds[h].d_node;
            self.set_d_status(d, RESOLVED);
            self.d_free_subgraph(d);
        }
    }

    /// `DCM2_equally_local_pair::move_supports(U)` (slot 176, 0x47ca00). O(b) plus the resolves of g1 and g2.
    ///
    /// 1. Each support: slot 63 of its d node (`move_dependent(U)`), then slot 177
    ///    (`move_now_resolvable_to_unknown_list`) of the graph node of its pair bond.
    /// 2. Slot 63 of the d node of each bond between (`move_supports_on_between_bonds`, slot 368, 0x47c380).
    /// 3. g1 and g2 get the resolvable type 4 (+288), then slot 174 (`resolve(R, U, D)`, with R the list of the pair
    ///    and D the system dimension list) of g1 and of g2.
    /// 4. The pair is the computing object (+304) of g1 and g2, and their roots (+320) are −1.
    fn elp_move_supports(&mut self, p: Id<Partition>, pair: Id<GNode>, unknown: Id<NodeList<GNode>>) {
        let data = self.elp(pair).clone();
        for &h in &data.supports {
            self.d_move_dependent(p, self.bonds[h].d_node, unknown);
            let other = self.graph_node(self.other_node(h));
            self.move_now_resolvable_to_unknown_list(p, other, unknown);
        }
        for &h in &data.between {
            self.d_move_dependent(p, self.bonds[h].d_node, unknown);
        }
        for g in [data.g1, data.g2] {
            self.g_nodes[g].resolvable_type = PLAIN_RESOLVE;
        }
        for g in [data.g1, data.g2] {
            self.resolve_node(p, g, unknown);
        }
        for g in [data.g1, data.g2] {
            self.g_nodes[g].computing_object = Some(pair);
            self.g_nodes[g].root_number = -1;
        }
    }

    /// `DCM2_equally_local_pair::restore_subgraphs()` (slot 187, 0x47c3d0): slot 62 (`restore_subgraph`) of the d
    /// node of each support, then of each bond between. O(b).
    pub(crate) fn elp_restore_subgraphs(&mut self, pair: Id<GNode>) {
        let data = self.elp(pair).clone();
        for &h in data.supports.iter().chain(&data.between) {
            self.restore_subgraph(self.bonds[h].d_node);
        }
    }

    /// `DCM2_equally_local_pair::passify_transient_bonds()` (slot 213, 0x47c460): each support and then each bond
    /// between becomes passive, and its d node gets slot 271. O(b).
    pub(crate) fn elp_passify_transient_bonds(&mut self, pair: Id<GNode>) {
        let data = self.elp(pair).clone();
        for &h in data.supports.iter().chain(&data.between) {
            self.passify_bond(h);
            self.d_passify_transient_bonds(self.bonds[h].d_node);
        }
    }

    /// `DCM2_equally_local_pair::activate_transient_bonds()` (slot 214, 0x47c640): each support becomes active and
    /// its d node gets slot 272. Then each bond between becomes active. O(b).
    pub(crate) fn elp_activate_transient_bonds(&mut self, pair: Id<GNode>) {
        let data = self.elp(pair).clone();
        for &h in &data.supports {
            self.activate_bond(h);
            self.d_activate_transient_bonds(self.bonds[h].d_node);
        }
        for &h in &data.between {
            self.activate_bond(h);
        }
    }

    /// `DCM2_equally_local_pair::activate_computing_bonds()` (slot 216, 0x47c6c0): each support, then each bond
    /// between, becomes active. O(b).
    pub(crate) fn elp_activate_computing_bonds(&mut self, pair: Id<GNode>) {
        let data = self.elp(pair).clone();
        for &h in data.supports.iter().chain(&data.between) {
            self.activate_bond(h);
        }
    }

    /// `DCM2_equally_local_pair::restore_graph()` (slot 186, 0x47c9b0): slot 214 (activate the transient bonds),
    /// slot 187 (restore the subgraphs), and the status 13 for a pair with the status 11. O(b).
    pub(crate) fn elp_restore_graph(&mut self, pair: Id<GNode>) {
        self.elp_activate_transient_bonds(pair);
        self.elp_restore_subgraphs(pair);
        if self.s_status(pair) == RESOLVED {
            self.set_node_status(pair, STATUS_13);
        }
    }

    /// The nodes of `DCM2_equally_local_pair::enter_lc_subdiag(flag, stack, seed)` (slot 221, 0x670d00): g1 is the
    /// seed, then slot 221 of g1, of g2, and of the node at the other end of each support (the node of the list of
    /// its pair bond). O(1).
    pub(crate) fn elp_lc_nodes(&self, pair: Id<GNode>) -> Vec<Id<GNode>> {
        let data = self.elp(pair);
        [data.g1, data.g2]
            .into_iter()
            .chain(data.supports.iter().map(|&h| self.other_node(h)))
            .collect()
    }

    /// `DCM2_equally_local_pair::compute(args)` (slot 185, 0x47f340). The result is the result of `compute_pair`.
    /// O(b) plus the constructions.
    ///
    /// After a compute that is `true`: with the incremental argument (the byte 2 of the arguments), the pair gets
    /// `mark_incremental` if the transform of the geometry of g1 or of g2 is not the identity with offsets
    /// (`am_i_offset_identity` with E and the incremental accuracy of the g2 globals of g1). Then g1 and g2 get the
    /// status 13 (slot 29). In each case, `restore_graph` of the pair follows.
    pub(crate) fn equally_local_pair_compute(&mut self, pair: Id<GNode>, args: &ComputeArgs) -> bool {
        let ok = self.elp_compute_pair(pair);
        if ok {
            let data = self.elp(pair).clone();
            if args.incremental {
                let (e, accuracy) = (self.globals.resolutions.relative, self.globals.incremental_accuracy);
                let still = |s: &Self, g: Id<GNode>| s.geometry_transform(g).am_i_offset_identity(e, accuracy);
                if !still(self, data.g1) || !still(self, data.g2) {
                    self.mark_incremental(pair);
                }
            }
            self.set_node_status(data.g1, STATUS_13);
            self.set_node_status(data.g2, STATUS_13);
        }
        self.elp_restore_graph(pair);
        ok
    }

    /// `DCM2_g_node::apply_internal()` (slot 188, 0x8fd530): the internals of an ellipse, the internal radius of a
    /// circle (the type 2), else the status 2. O(1).
    fn elp_apply_internal(&mut self, g: Id<GNode>) -> TStatus {
        match self.geometry(g).kind.0 {
            3 => self.apply_ellipse_internals(g),
            2 => self.apply_circle_internal(g),
            _ => TStatus::Exact,
        }
    }

    /// `DCM2_equally_local_pair::compute_pair()` (0x47f220). O(b) plus the constructions.
    ///
    /// A pair that must be numerical gives `compute_from_subdiagram`. A node of the two with internal constraints
    /// (slot 200 more than 0) whose `apply_internal` (slot 188) fails gives `false`. Else `compute_from_bond_between`
    /// and then `compute_from_supports` must give `true`. A failure gives `restore_graph` of the pair and `false`.
    fn elp_compute_pair(&mut self, pair: Id<GNode>) -> bool {
        if self.elp_must_be_numerical(pair) {
            return self.elp_compute_from_subdiagram(pair);
        }
        let (g1, g2) = (self.elp(pair).g1, self.elp(pair).g2);
        let internal_fails =
            |s: &mut Self, g: Id<GNode>| s.n_internal_constraints(g) > 0 && s.elp_apply_internal(g) == TStatus::Failed;
        if internal_fails(self, g1) || internal_fails(self, g2) {
            return false;
        }
        if self.elp_compute_from_bond_between(pair) && self.elp_compute_from_supports(pair) {
            return true;
        }
        self.elp_restore_graph(pair);
        false
    }

    /// `DCM2_equally_local_pair::compute_from_bond_between()` (0x47da00): move g1 and g2 by the halves of the
    /// transform of the bonds between. O(1) plus the construction.
    ///
    /// 1. The bonds between, each loaded with the node g1 and a value. A load that fails gives `true`.
    /// 2. The solver (the bytes +1656 clear and +1657 set) with the root +572. For a line g1 that intersects the
    ///    line g2 (`DCM2_lines_intersect`), the intersection is the preferred centre of rotation. A compute that
    ///    fails gives `false`.
    /// 3. With T the result: if T has a stationary point P (`stationary_point` with A), the angle is the rotation of
    ///    T (with E), and (s, c) is `sincos` of the half angle. With one bond between, and an ellipse whose d node
    ///    between is an angle or a PARALLEL (4) d node between, T1 turns by (s, c) around the position of g1 and T2
    ///    by (−s, c) around the position of g2. Else T1 and T2 turn around P. The turns use `then_rotate` with L,
    ///    A, and E. Without a stationary point, T1 is T with the half translation, and T2 the opposite half
    ///    translation.
    /// 4. For the components 0x10A of the pair (`g_comp`), T1 gets half the offset 1 of T and T2 its negative. The
    ///    same for the components 0x14 and the offset 2.
    /// 5. Slot 236 (`transform_geometry(T, true)`) of g1 with T1 and of g2 with T2. The result is `true`.
    fn elp_compute_from_bond_between(&mut self, pair: Id<GNode>) -> bool {
        let data = self.elp(pair).clone();
        let writes: Vec<_> = data
            .between
            .iter()
            .map(|&h| self.load_into_bond_writes(h, true))
            .collect();
        let mut bonds = Vec::with_capacity(data.between.len());
        for (&h, w) in data.between.iter().zip(&writes) {
            let (b, ok) = self.load_written_into_bond_with_node(h, data.g1, true, w);
            if !ok {
                return true;
            }
            bonds.push(b.detached("compute_from_bond_between", 0x47_da00, "B.3"));
        }
        let ctx = self.bond_globals().view;
        let centre = if self.geometry(data.g1).kind == GeometryKind::LINE {
            crate::construct::midstar::lines_intersect(&self.bond_geometry(data.g1), &self.bond_geometry(data.g2), &ctx)
        } else {
            None
        };
        let mut solver = int_solver(bonds);
        solver.root = data.root_between;
        solver.preferred_centre = centre;
        let mut t = Transform2d::IDENTITY;
        let status = solver.compute(&mut t);
        let written: Vec<_> = solver.bonds.iter().map(|b| b.dimension).collect();
        drop(solver);
        for (&h, dimension) in data.between.iter().zip(written) {
            self.store_bond_help_parameters(h, dimension);
        }
        if status == TStatus::Failed {
            return false;
        }
        let r = self.globals.resolutions;
        let mut t1 = Transform2d::IDENTITY;
        let mut t2 = Transform2d::IDENTITY;
        if let Some(p) = stationary_point(&t, r.angular) {
            let (s, c) = maths::sincos(rotation(&t, r.relative) * 0.5);
            let d = self.bonds[data.between[0]].d_node;
            let own_centres = data.between.len() == 1
                && ((self.geometry(data.g1).kind == GeometryKind::ELLIPSE && self.d_angle(d))
                    || self.d_nodes[d].kind == ConstraintKind::PARALLEL);
            let (c1, c2) = if own_centres {
                (
                    self.bond_geometry(data.g1).value(&ctx),
                    self.bond_geometry(data.g2).value(&ctx),
                )
            } else {
                (p, p)
            };
            t1.then_rotate_composed(c1, s, c, r.linear, r.angular, r.relative);
            t2.then_rotate_composed(c2, -s, c, r.linear, r.angular, r.relative);
        } else {
            let v = Vec2::new(t.tx, t.ty);
            t1 = t;
            t1.tx = 0.5 * v.x;
            t1.ty = 0.5 * v.y;
            let half = Vec2::new(-v.x, -v.y) * 0.5;
            t2.set_translation(half);
        }
        let comp = GComp::of_kind(self.geometry(pair).kind).0;
        if comp & OFFSET_1_COMPONENTS != 0 {
            t1.offset_1 = 0.5 * t.offset_1;
            t2.offset_1 = -(0.5 * t.offset_1);
        }
        if comp & OFFSET_2_COMPONENTS != 0 {
            t1.offset_2 = 0.5 * t.offset_2;
            t2.offset_2 = -(0.5 * t.offset_2);
        }
        self.transform_geometry_rigid(data.g1, &t1);
        self.transform_geometry_rigid(data.g2, &t2);
        true
    }

    /// `DCM2_equally_local_pair::compute_from_supports()` (0x47ede0): move g1 and g2 together onto the supports.
    /// O(s) plus the construction.
    ///
    /// No support gives `true`. A root +576 below 0 gives `compute_from_subdiagram`. Else the solver of the supports,
    /// each loaded with a value (a load that fails gives `false`), computes T from the identity with the root +576 and
    /// the byte +1657 set. A failure writes the transforms of the geometries of g1 and g2 back, and computes again
    /// with the root +580 and the byte +1657 clear. A success gives slot 236 (`transform_geometry(T, true)`) of g1
    /// and of g2, and `true`. Two failures give `compute_from_subdiagram`.
    fn elp_compute_from_supports(&mut self, pair: Id<GNode>) -> bool {
        let data = self.elp(pair).clone();
        if data.supports.is_empty() {
            return true;
        }
        if data.roots[0] < 0 {
            return self.elp_compute_from_subdiagram(pair);
        }
        let writes: Vec<_> = data
            .supports
            .iter()
            .map(|&h| self.load_into_bond_writes(h, true))
            .collect();
        let mut bonds = Vec::with_capacity(data.supports.len());
        for (&h, w) in data.supports.iter().zip(&writes) {
            let (b, ok) = self.load_written_into_bond(h, true, w);
            if !ok {
                return false;
            }
            bonds.push(b.detached("compute_from_supports", 0x47_ede0, "B.3"));
        }
        let (t1, t2) = (self.geometry_transform(data.g1), self.geometry_transform(data.g2));
        let mut solver = int_solver(bonds);
        solver.root = data.roots[0];
        let mut t = Transform2d::IDENTITY;
        let mut status = solver.compute(&mut t);
        if status == TStatus::Failed {
            self.geometry_set_transform(data.g1, &t1);
            self.geometry_set_transform(data.g2, &t2);
            solver.translate_only = false;
            solver.root = data.roots[1];
            status = solver.compute(&mut t);
        }
        let written: Vec<_> = solver.bonds.iter().map(|b| b.dimension).collect();
        drop(solver);
        for (&h, dimension) in data.supports.iter().zip(written) {
            self.store_bond_help_parameters(h, dimension);
        }
        if status == TStatus::Failed {
            return self.elp_compute_from_subdiagram(pair);
        }
        self.transform_geometry_rigid(data.g1, &t);
        self.transform_geometry_rigid(data.g2, &t);
        true
    }

    /// `DCM2_equally_local_pair::compute_from_subdiagram()` (0x47e820): the compute of the local subdiagram of the
    /// two nodes and their supports, with two or three tries.
    ///
    /// # Panics
    ///
    /// Always: the local subdiagram of the data of the pair (0x684190) and its `compute(false, false, true, false)`
    /// come with task K.5. Each try writes its index into the dword +384 of the subdiagram, which the port keeps at
    /// −1 (`restrict_pair_freedoms` and `constrain_pair_freedoms` of `process_for_compute`, the homotopy test, and
    /// `fix_scaling_freedom` read it).
    fn elp_compute_from_subdiagram(&mut self, _pair: Id<GNode>) -> bool {
        panic!("DCM2_equally_local_pair::compute_from_subdiagram (0x47e820) comes with task K.5")
    }
}

/// The solver of the constructor `DCM2_geometry_solver(n, null)` (0x58a880): the word 257 at +1656 (the bytes +1656
/// and +1657 set), the root 0, no flag, and the internal freedoms (+1660) 0. O(1).
fn int_solver(bonds: Vec<crate::construct::bond::BondData<'_>>) -> GeometrySolver<'_> {
    GeometrySolver {
        apply: true,
        translate_only: true,
        internal_freedoms: 0,
        root: 0,
        ..GeometrySolver::new(bonds)
    }
}

/// `DCM2_transform_2d::stationary_point(&P, a)` (0xb1a310): the fixed point of a rotation, or `None` for a
/// translation. O(1).
///
/// With |s| less than `a` (`comisd` with `ja`) and a scale of the kind 0, a c more than 0 gives `None`. Else with
/// k = 1 − c and n = k·k + s·s, P = ((ty·s + k·tx), (ty·k + (−s)·tx)), and n not more than `a` gives `None`. Else P/n.
///
/// # Panics
///
/// For a scale of a kind other than 0 with |s| less than `a` (slot 17 of the scale object, task B.5).
fn stationary_point(t: &Transform2d, a: f64) -> Option<Vec2> {
    if a > t.s.abs() {
        assert!(
            t.scale.kind() == 0,
            "slot 17 of a scale object in DCM2_transform_2d::stationary_point (0xb1a310) comes with task B.5"
        );
        if t.c > 0.0 {
            return None;
        }
    }
    let k = 1.0 - t.c;
    let n = (k * k) + (t.s * t.s);
    let p = Vec2::new((t.ty * t.s) + (k * t.tx), (t.ty * k) + ((-t.s) * t.tx));
    if n <= a {
        return None;
    }
    Some(Vec2::new(p.x / n, p.y / n))
}

/// `DCM2_transform_2d::rotation(e)` (0xb1a6d0): 0.0 if `e` is more than |s| and more than |c|, else `atan2(s, c)`.
/// O(1).
fn rotation(t: &Transform2d, e: f64) -> f64 {
    if e > t.s.abs() && e > t.c.abs() {
        0.0
    } else {
        maths::atan2(t.s, t.c)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// From reading `stationary_point` (0xb1a310): a pure translation has no stationary point, and a half turn
    /// around (1, 2) has the point (1, 2).
    #[test]
    fn a_rotation_has_a_stationary_point_and_a_translation_has_none() {
        let mut t = Transform2d::IDENTITY;
        t.set_translation(Vec2::new(3.0, -1.0));
        assert_eq!(stationary_point(&t, 1.0e-10), None);
        let mut r = Transform2d::IDENTITY;
        r.c = -1.0;
        r.s = 0.0;
        r.tx = 2.0;
        r.ty = 4.0;
        assert_eq!(stationary_point(&r, 1.0e-10), Some(Vec2::new(1.0, 2.0)));
        assert_eq!(rotation(&r, 1.0e-10), maths::atan2(0.0, -1.0));
        assert_eq!(rotation(&Transform2d::IDENTITY, 2.0), 0.0);
    }
}
