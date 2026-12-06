//! The ladder resolved set: `DCM2_ladder_resolved_set` (0x230 bytes, vtable 0xe208b8, constructor 0xae65b0) and its
//! resolve `DCM2_g_node::ladder_resolved_set_resolve` (0x922280), task B.4.
//!
//! # The set
//!
//! A ladder resolved set is a g node of the type 23 (`NOT_GEOMETRY`, the base `DCM2_star_set_base`, 0xae4d10) with
//! no bond of its own. It holds the two external bonds of a ladder (`get_ladder_resolved_set_bonds`, 0x91e9c0) and
//! one support object (`DCM2_star_support`) for each ladder bond. A support object maps a geometry through the star of
//! its bond: a reflection for a symmetry star, and a translation for a linear pattern star.
//!
//! The root and the compute of the set use the rigid set functions of two bonds with the set as the star set
//! (`DCM2_star_set_base_g_g_root`, 0x947430, and `DCM2_star_set_base_g_g_compute`, 0x2fd370). The set maps the
//! geometries of the first support (the top external bond X) through the support objects: thus the solver sees the
//! two supports as if they were on one rigid body.
//!
//! # The order of the arrays
//!
//! The constructor copies the external bonds from the top of their stack: the index 0 is X, and the index 1 is the
//! other bond Y. The support objects come from the top of the stack of the ladder bonds. The port keeps each stack as a
//! vector in the order of the pushes, thus the arrays are the stacks from their end.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::resolved::SetDataWalk;
use crate::construct::bond::BondData;
use crate::construct::dispatch::GeometrySolver;
use crate::construct::geometry::BondGeometry;
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list};
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::model::view::{ApplyState, ViewModelMode, view_state};
use crate::system::local_subdiagram::LocalQuery;
use crate::system::nodes::{Bond, DNode, GNode, Geometry};
use crate::system::resolve::RESOLVED;
use crate::system::{Partition, System};

/// The internal status 13 (`UNDER_DEF`) that `restore_graph` writes.
const UNDER_DEF: i32 = 13;
/// The internal status 10 (`NOT_CHANGED`) that `not_changed` writes.
const NOT_CHANGED: i32 = 10;
/// The bit 0x1000 of the flags of the dimension data (+120): the root changes with an odd count of reflections.
const FLIP_ALIGNMENT: u32 = 0x1000;
/// The type bits 0x404 of a geometry that `update_tangent_aligned` (0x2be0b0) compares.
const TANGENT_ALIGNED_BITS: u32 = 0x404;

/// The slots of `DCM2_ladder_resolved_set` (0xe208b8) that differ from the g node vtable and that the port does not
/// have: the slot, the name, and the address. Slot 221 (`enter_lc_subdiag`, 0x670bd0) is in
/// `numeric/last_chance.rs`.
const LADDER_SET_G_SLOTS: [(u16, &str, u32); 3] = [
    (318, "DCM2_ladder_resolved_set::generate_foa_data", 0x53_3640),
    (358, "DCM2_ladder_resolved_set::export_class", 0x59_35b0),
    (362, "DCM2_ladder_resolved_set::export_class_pass_two", 0x59_6c00),
];

/// Return `true` for a circle or a fixed-radius circle (the types 2 and 12).
const fn is_circle(kind: GeometryKind) -> bool {
    matches!(kind.0, 2 | 12)
}

/// Panic for a path of the original that no scenario reaches.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// The class of a support object (`make_support_object`, 0xae6ad0, and the constructor 0xae65b0).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum StarSupportKind {
    /// `DCM2_symmetry_support` (vtable 0xd9a098): a bond of the type 40
    Symmetry,
    /// `DCM2_lpattern_support` (vtable 0xd9a0c0): a bond of the type 42 of a linear pattern (16)
    LinearPattern,
    /// `DCM2_cpattern_support` (vtable 0xd9a0e8): a bond of the type 42 of each other pattern
    CircularPattern,
    /// `DCM2_ert_support` (vtable 0xd9a110): a bond of the type 64
    RelativeTransform,
}

/// A support object `DCM2_star_support` (0x10 bytes): the class and the ladder bond (+8).
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct StarSupport {
    /// The class
    pub kind: StarSupportKind,
    /// The ladder bond (+8)
    pub h: Id<Bond>,
}

/// The data of a `DCM2_ladder_resolved_set` (+528 thru +559).
#[derive(Clone, Debug)]
pub struct LadderSetData {
    /// The external bonds (the array +544 and its count +536): the stack of the constructor from its top. The index
    /// 0 is X, and the index 1 is Y.
    pub supports: Vec<Id<Bond>>,
    /// The support objects (the array +552 and its count +540), from the top of the stack of the ladder bonds. A bond
    /// of a type other than 40, 42, and 64 gives a null object.
    pub links: Vec<Option<StarSupport>>,
    /// The set bond kind (+532), a `DCM2_resolvable_set_bond_type`
    pub kind: i32,
    /// The byte +528: the count of the symmetry objects is odd. Thus the set maps X through an odd count of
    /// reflections.
    pub reflected: bool,
}

/// `DCM2_bond_data::update_tangent_aligned()` (0x2be0b0): the alignment byte (+240) from the bit 0x10 of the flags
/// of the dimension data (+16, +120). With the bit 0x1000, the byte becomes the opposite if one of the two geometries
/// has a type bit of 0x404 and the other does not. A bond with no dimension data does not change. O(1).
///
/// # Panics
///
/// For a bond with dimension data and no geometry that moves: the original reads the type bit through a null pointer.
fn update_tangent_aligned(b: &mut BondData) {
    let Some(data) = b.dimension else { return };
    let aligned = data.flags & 0x10 != 0;
    b.alignment = aligned;
    if data.flags & FLIP_ALIGNMENT != 0 {
        let fixed = b.fixed.is_some_and(|f| f.type_bit() & TANGENT_ALIGNED_BITS != 0);
        let moving = b
            .moving
            .expect("update_tangent_aligned (0x2be0b0) reads the type bit of the geometry that moves")
            .type_bit()
            & TANGENT_ALIGNED_BITS
            != 0;
        if fixed != moving {
            b.alignment = !aligned;
        }
    }
}

/// `DCM2_copy_geometry::reset_original(g)` (0x5bc390): a copy of `g` with the transforms of `g`. O(1).
///
/// The first call is slot 0 of the copy, `DCM2_geometry::base_copy` (0x5b1800), with `g` still in `rsi`: it copies
/// the base and the five slots. `set_original` makes the object +400 only with "use best code" (manager globals
/// +19), and then each slot becomes the identity with offset 1 of `g`.
///
/// Measured with `gdb` in `cad_14480_30`: in the compute of the ladder resolved set, `t_pp_pl_translate` (0xb1dac0)
/// reads the partner line of Y with the transform of the line (the y of `gm_value_f` is 1.1918524548048874, and the
/// cached value is 1.1918524548048872).
///
/// # Panics
///
/// With "use best code": the identity slots of the object +400 come with task B.4.
fn reset_original<'a>(g: BondGeometry<'a>, best_code: bool) -> BondGeometry<'a> {
    assert!(
        !best_code,
        "DCM2_copy_geometry::reset_original (0x5bc390) with use best code (the object +400) comes with task B.4"
    );
    BondGeometry { copy: true, ..g }
}

/// `root()` of a geometry solver with the flag `ok` of the caller (`DCM2_geometry_solver(n, ok)`). O(1) plus the root
/// function.
fn root_with_flag(solver: &mut GeometrySolver, ok: Option<&mut bool>) -> i32 {
    solver.flag = ok.as_deref().copied();
    let root = solver.root();
    if let (Some(ok), Some(value)) = (ok, solver.flag) {
        *ok = value;
    }
    root
}

impl<F: Application> System<F> {
    /// Return the data of a ladder resolved set.
    ///
    /// # Panics
    ///
    /// If the node is not a ladder resolved set.
    #[must_use]
    pub fn ladder_set_data(&self, set: Id<GNode>) -> &LadderSetData {
        self.g_nodes[set]
            .ladder_set
            .as_deref()
            .expect("a ladder resolved set has its data")
    }

    /// The stop of a slot of `DCM2_ladder_resolved_set` that the port does not have (`LADDER_SET_G_SLOTS`). O(1).
    ///
    /// # Panics
    ///
    /// If `g` is a ladder resolved set and its class overrides `slot` with a function that has no port.
    pub fn stop_at_ladder_set_slot(&self, g: Id<GNode>, slot: u16) {
        if self.g_nodes[g].ladder_set.is_none() {
            return;
        }
        if let Some(&(_, name, address)) = LADDER_SET_G_SLOTS.iter().find(|o| o.0 == slot) {
            panic!("{name} ({address:#x}, slot {slot} of a ladder resolved set) comes with task B.4");
        }
    }

    /// `DCM2_g_node::ladder_resolved_set_resolve(R, U, D)` (0x922280) for the codes 10 and 11 of `resolve`. The result
    /// is `true` if the set resolves. O(n · (n + b)) in the nodes of the ladder, with a `resolvable` call for each
    /// partner.
    ///
    /// 1. The set bond type (+292) k selects the bond type of the walk: `CSWTCH_1298` (0xba4790) is (1, 2, 8, 0) for
    ///    the kinds 0 to 3, and each other kind gives 8.
    /// 2. [`Self::get_ladder_resolved_set_bonds`] gives the external bonds and the ladder bonds. The set comes from
    ///    them ([`Self::make_ladder_set`]).
    /// 3. [`Self::ladder_set_resolve`]. If it is `true`, the set gets the next sequence number of the plan (+320, the
    ///    system +2524). Then `g` goes to the head of U (slot 20, `move_to_list(U, null)`), if it is not in U or R.
    ///    Else slot 21 erases the set ([`Self::erase_ladder_set`]).
    pub fn ladder_resolved_set_resolve(
        &mut self,
        p: Id<Partition>,
        g: Id<GNode>,
        unknown: Id<NodeList<GNode>>,
    ) -> bool {
        let kind = self.g_nodes[g].set_bond_type;
        let along = match kind {
            0 => 1,
            1 => 2,
            3 => 0,
            _ => 8,
        };
        let (externals, ladders) = self.get_ladder_resolved_set_bonds(g, along, kind);
        let set = self.make_ladder_set(p, &externals, &ladders, kind);
        if !self.ladder_set_resolve(p, set, unknown) {
            self.erase_ladder_set(set);
            return false;
        }
        let partition = &mut self.partitions[p];
        self.g_nodes[set].sequence = partition.plan_counter;
        partition.plan_counter += 1;
        let list = self.g_nodes[g].links.list();
        if list != Some(unknown) && list != Some(self.partitions[p].resolved) {
            move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(unknown), None);
        }
        true
    }

    /// `make_support_object(h)` (0xae6ad0) and the loop of the constructor 0xae65b0: the support object of the ladder
    /// bond `h`. A bond of the type 42 gives a linear pattern object if the pattern node of its d node (slot 290) is a
    /// linear pattern (16), else a circular pattern object. The types 40 and 64 give their objects, and each other type
    /// gives `None`. O(1).
    #[must_use]
    pub fn star_support_object(&self, h: Id<Bond>) -> Option<StarSupport> {
        let d = self.bonds[h].d_node;
        let kind = match self.d_nodes[d].kind.0 {
            40 => StarSupportKind::Symmetry,
            42 if self.geometry(self.pattern_of_pattern_d(d)).kind == GeometryKind::LINEAR_PATTERN => {
                StarSupportKind::LinearPattern
            }
            42 => StarSupportKind::CircularPattern,
            64 => StarSupportKind::RelativeTransform,
            _ => return None,
        };
        Some(StarSupport { kind, h })
    }

    /// The constructor `DCM2_ladder_resolved_set(externals, ladders, kind, R, globals, MG)` (0xae65b0). O(n) in the
    /// bonds.
    ///
    /// The base constructor `DCM2_star_set_base` (0xae4d10) is the g node constructor (0x5e4ee0) with no application
    /// geometry and the type 23 (`NOT_GEOMETRY`). It puts the node at the head of R, the resolved list of `p`. The
    /// port marks the geometry internal, as the geometry of a resolved set.
    ///
    /// The external bonds go to the supports from the top of their stack. The ladder bonds are popped from the top:
    /// each one gives its support object ([`Self::star_support_object`]), and each symmetry object changes the byte
    /// +528.
    pub fn make_ladder_set(
        &mut self,
        p: Id<Partition>,
        externals: &[Id<Bond>],
        ladders: &[Id<Bond>],
        kind: i32,
    ) -> Id<GNode> {
        let mut geometry = Geometry::new(GeometryKind::NOT_GEOMETRY, AppPtr::NULL, false);
        geometry.internal = true;
        let bonds = self.bond_lists.insert(NodeList::new());
        let set = self.insert_g_node(geometry, bonds);
        let resolved = self.partitions[p].resolved;
        move_to_list(&mut self.g_nodes, &mut self.g_lists, set, Some(resolved), None);
        let supports: Vec<Id<Bond>> = externals.iter().rev().copied().collect();
        let links: Vec<Option<StarSupport>> = ladders.iter().rev().map(|&h| self.star_support_object(h)).collect();
        let reflected = links
            .iter()
            .filter(|l| l.is_some_and(|l| l.kind == StarSupportKind::Symmetry))
            .count()
            % 2
            == 1;
        self.g_nodes[set].ladder_set = Some(Box::new(LadderSetData {
            supports,
            links,
            kind,
            reflected,
        }));
        set
    }

    /// The star g node of a support object: slot 279 (`star_node`) of the d node of its bond. O(1).
    ///
    /// # Panics
    ///
    /// For a null support object: the original reads through a null pointer.
    fn link_star(&self, link: Option<StarSupport>) -> Id<GNode> {
        let link = link.expect(
            "a ladder resolved set reads a null support object (a ladder bond of a type other than 40, 42, and 64)",
        );
        self.star_of_d(self.bonds[link.h].d_node)
            .expect("the d node of a ladder bond has its star (slot 279)")
    }

    /// The step 4 of [`Self::ladder_set_resolve`] (0xae58f3 thru 0xae59c0), with `keep` false. O(n · b) in the nodes
    /// and the bonds of the walks.
    ///
    /// 1. Slot 114 of the d node of each support with `false` (the undo for dynamic of a v node).
    /// 2. With one flag for all the walks: `stack_equivalent(stack, kind, flag, null, null)` ([`Self::stack_equivalent`])
    ///    of the g node of the bond of each support object, with the set bond kind (+532).
    /// 3. The nodes of the stack, from its top: slot 75 with `(false, false, true)` (the undo for dynamic of a g node),
    ///    then the reset of the flag.
    ///
    /// # Panics
    ///
    /// For a null support object, and for the stops of [`Self::set_g_undo_for_dynamic`].
    fn ladder_set_clear_undo_for_dynamic(&mut self, data: &LadderSetData) {
        for &h in &data.supports {
            self.set_v_undo_for_dynamic(crate::system::nodes::VNode::D(self.bonds[h].d_node), false);
        }
        let mut stack = Vec::new();
        for &link in &data.links {
            let link = link.expect("a ladder resolved set reads a null support object in resolve_set (0xae5930)");
            self.stack_equivalent(self.bonds[link.h].g_node, data.kind, None, &mut stack);
        }
        for &g in stack.iter().rev() {
            self.set_g_undo_for_dynamic(g, false);
        }
    }

    /// `DCM2_ladder_resolved_set::resolve_set(U, D)` (slot 371, 0xae57c0). The result is `true` if the set resolves.
    /// O(n) in the supports and the support objects, with a `resolvable` call for each node that goes to U.
    ///
    /// 1. `calculate_roots(&keep, 0, 0, false)` ([`Self::ladder_set_calculate_roots`]). A negative root gives `false`.
    /// 2. The star of each support object gets `resolve_star(R)` ([`Self::resolve_star`]), with R the list of the set.
    /// 3. Slot 213 ([`Self::ladder_set_passify_transient_bonds`]).
    /// 4. With `keep` false: the reset of the undo for dynamic of the d nodes and the equivalent nodes
    ///    (`ladder_set_clear_undo_for_dynamic`).
    /// 5. For each support: slot 29 `set_status(11, 0)` of its d node, its pair bond (h +64) becomes passive, and slot
    ///    61 (`free_subgraph`). Then for each support: slot 63 (`move_dependent`) of its d node, and slot 177 of its
    ///    own node and of the graph node of its partner (`DCM2_h_node::graph_node` of the pair bond, 0x61db60: the set
    ///    of a set member), for a node that is not in U.
    /// 6. For each support object: slot 177 of the node of the first bond of the third star d node of its star, of
    ///    gact, and of goth, for a node that is not in U. gact and goth get the set as their computing object (+304).
    /// 7. Slot 29 `set_status(11, 0)` of the set.
    ///
    /// # Panics
    ///
    /// For a null support object, and for the stops of the undo for dynamic of a g node in step 4.
    pub fn ladder_set_resolve(&mut self, p: Id<Partition>, set: Id<GNode>, unknown: Id<NodeList<GNode>>) -> bool {
        let mut keep = true;
        if !self.ladder_set_calculate_roots(set, &mut keep) {
            return false;
        }
        let data = self.ladder_set_data(set).clone();
        for &link in &data.links {
            let star = self.link_star(link);
            self.resolve_star(p, star);
        }
        self.ladder_set_passify_transient_bonds(set);
        if !keep {
            self.ladder_set_clear_undo_for_dynamic(&data);
        }
        for &h in &data.supports {
            let d = self.bonds[h].d_node;
            self.set_d_status(d, RESOLVED);
            let pair = self.bonds[h].pair.expect("a support has a pair bond (h +64)");
            self.passify_bond(pair);
            self.d_free_subgraph(d);
        }
        let not_in_unknown = |s: &Self, g: Id<GNode>| s.g_nodes[g].links.list() != Some(unknown);
        for &h in &data.supports {
            self.d_move_dependent(p, self.bonds[h].d_node, unknown);
            // The original reads the owner of the bond list of h (h +8, its +24) and `DCM2_h_node::graph_node` of the
            // pair bond: the set of a partner that is a set member.
            for g in [self.bonds[h].g_node, self.graph_node(self.other_node(h))] {
                if not_in_unknown(self, g) {
                    self.move_now_resolvable_to_unknown_list(p, g, unknown);
                }
            }
        }
        for &link in &data.links {
            let star = self.link_star(link);
            let third = self.star_third_node(star);
            if not_in_unknown(self, third) {
                self.move_now_resolvable_to_unknown_list(p, third, unknown);
            }
            for end in [self.gact_node(star), self.goth_node(star)] {
                if not_in_unknown(self, end) {
                    self.move_now_resolvable_to_unknown_list(p, end, unknown);
                }
                self.g_nodes[end].computing_object = Some(set);
            }
        }
        self.set_node_status(set, RESOLVED);
        true
    }

    /// `DCM2_ladder_resolved_set::support_h_nodes()` (slot 38, 0xae5520): a copy of the supports (+544). O(n).
    #[must_use]
    pub fn ladder_set_support_h_nodes(&self, set: Id<GNode>) -> Vec<Id<Bond>> {
        self.ladder_set_data(set).supports.clone()
    }

    /// `DCM2_g_node::calculate_roots(&keep, 0, 0, false)` (0x902f60) of a ladder resolved set: `DCM2_roots::calculate`
    /// with the slots 38 and 39 of the set, in the apply-transforms state 0. A negative root gives `false`, and the
    /// set keeps its root. Else the root goes to the set. O(n) in the supports, with the root function.
    pub fn ladder_set_calculate_roots(&mut self, set: Id<GNode>, keep: &mut bool) -> bool {
        let saved = self.globals.apply_state;
        self.globals.apply_state = ApplyState(0);
        let supports = self.ladder_set_support_h_nodes(set);
        let root = self.ladder_set_find_root_number(set, &supports, Some(keep), ViewModelMode(0));
        self.globals.apply_state = saved;
        if root < 0 {
            return false;
        }
        self.g_nodes[set].root_number = root;
        true
    }

    /// `DCM2_ladder_resolved_set::find_root_number(supports, ok, mode)` (slot 39, 0xae4f70): in the state of
    /// `DCM2_temp_view_model_mode(mode, true)`, `DCM2_star_set_base_g_g_root(set, own(s1), s1, s0, false, ok)`
    /// (0x947430), which is [`Self::ladder_rigid_set_g_g_root`] of the supports 1 and 0. O(1) plus the root function.
    ///
    /// # Panics
    ///
    /// For less than two supports: the original reads the item 1.
    pub fn ladder_set_find_root_number(
        &mut self,
        set: Id<GNode>,
        supports: &[Id<Bond>],
        ok: Option<&mut bool>,
        mode: ViewModelMode,
    ) -> i32 {
        let saved = self.globals.apply_state;
        self.globals.apply_state = view_state(mode, saved, false, 0);
        let root = self.ladder_rigid_set_g_g_root(set, supports[1], supports[0], ok);
        self.globals.apply_state = saved;
        root
    }

    /// `DCM2_rigid_set_g_g_root(h1, h2, false, set, ok)` (0x946e30) with the ladder resolved set as the star set. O(l)
    /// in the support objects, plus the root function.
    ///
    /// 1. The two loaders take no value.
    /// 2. The four geometries of the two bonds become copies (`reset_original`): the geometry that moves and the
    ///    partner of each bond.
    /// 3. Slot 367 (`root_support`, [`Self::ladder_root_support`]) of the two partners, then slot 369
    ///    (`solve_geometry`, [`Self::ladder_solve_geometry`]) of the two geometries that move.
    /// 4. If the effective types of the two d nodes are 0, `common_line_for_pp_pp_translate` (0x946750) can give a
    ///    line for the third end (+48) of the two bonds.
    /// 5. The solver `(2, ok)`: +1656 = 1 and +1657 = 0. The copies of the dimension data go back to the d nodes.
    ///
    /// # Panics
    ///
    /// For a common line (task G.7), with "use best code" (`reset_original`), and for the panics of the support
    /// objects.
    pub fn ladder_rigid_set_g_g_root(
        &mut self,
        set: Id<GNode>,
        h1: Id<Bond>,
        h2: Id<Bond>,
        ok: Option<&mut bool>,
    ) -> i32 {
        let (mut b1, _) = self.load_into_bond(h1, false);
        let (mut b2, _) = self.load_into_bond(h2, false);
        let best = self.globals.use_best_code;
        let moving = "a loaded bond has the geometry of its node";
        let (mut m1, mut m2) = (
            reset_original(b1.moving.expect(moving), best),
            reset_original(b2.moving.expect(moving), best),
        );
        let fixed = "a loaded bond has its partner";
        let (mut f1, mut f2) = (
            reset_original(b1.fixed.expect(fixed), best),
            reset_original(b2.fixed.expect(fixed), best),
        );
        self.ladder_root_support(set, h1, &mut f1);
        self.ladder_root_support(set, h2, &mut f2);
        self.ladder_solve_geometry(set, h1, &mut m1);
        self.ladder_solve_geometry(set, h2, &mut m2);
        b1.load_geom(m1, false);
        b2.load_geom(m2, false);
        b1.load_geom_f(f1);
        b2.load_geom_f(f2);
        let distance = |h: Id<Bond>| self.d_effective_type(self.bonds[h].d_node) == ConstraintKind::DISTANCE;
        if distance(h1) && distance(h2) {
            let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
            let (p1, p2) = (self.partner(h1), self.partner(h2));
            if self.common_line_entry(g1, g2, p1, p2) {
                // `can_be_inverted` can write the cache of a geometry while the bonds stay, thus they borrow no spline.
                let detach = |b: BondData<'_>| b.detached("DCM2_rigid_set_g_g_root", 0x94_6e30, "B.3");
                let (d1, d2) = (detach(b1), detach(b2));
                if self.common_line_for_pp_pp_translate(g1, g2, p1, p2).is_some() {
                    not_ported(
                        "the common line at the third end (+48) of the two bonds of DCM2_rigid_set_g_g_root with a \
                         star set",
                        0x94_6e30,
                        "G.7",
                    );
                }
                (b1, b2) = (d1, d2);
            }
        }
        let mut solver = GeometrySolver::new(vec![b1, b2]);
        solver.apply = true;
        solver.translate_only = false;
        let root = root_with_flag(&mut solver, ok);
        let (data1, data2) = (solver.bonds[0].dimension, solver.bonds[1].dimension);
        self.store_bond_roots(h1, data1);
        self.store_bond_roots(h2, data2);
        root
    }

    /// `apply_transform(g)` (slot 2) of a support object: the map of the geometry `g` through the star of the ladder
    /// bond h. O(1).
    ///
    /// - `DCM2_symmetry_support` (0xae5170): `DCM2_gm_reflect(g, A)` (0x5c88a0), with A the axis of the symmetry star
    ///   of the d node of h (slot 288, then the third star d node). The transform T moves `g` onto the reflection of a
    ///   copy of `g` ([`Self::t_make_symmetric_geometry`] with the root 1), and geometry slot 38 applies T.
    /// - `DCM2_lpattern_support` (0xae54a0): m is slot 293 (`pattern_multiplier`) of the d node D of h with the own
    ///   node of h and its star partner. If m is not 0, `DCM2_gm_lpattern(g, P, −m)` (0x7b7be0) with P the pattern
    ///   node of D (slot 290): `then_translate` of `(u · v) · (−m)`, with u the direction (slot 172) and v the value
    ///   (slot 86) of P.
    ///
    /// # Panics
    ///
    /// For a circular pattern (`DCM2_gm_cpattern`, 0x7b7c70) and a relative transform (`DCM2_ert_support`, 0xae51b0):
    /// task B.4. Also for the panics of [`Self::t_make_symmetric_geometry`].
    pub fn star_support_apply(&self, link: StarSupport, g: &mut BondGeometry<'_>) {
        let d = self.bonds[link.h].d_node;
        let view = self.bond_globals().view;
        match link.kind {
            StarSupportKind::Symmetry => {
                let star = self
                    .symmetry_star_of_d(d)
                    .expect("slot 288 of a ladder bond of the type 40 gives its symmetry star");
                let axis = self.bond_geometry(self.star_third_node(star));
                let copy = *g;
                let mut t = Transform2d::IDENTITY;
                self.t_make_symmetric_geometry(g, &copy, &axis, 1, &mut t);
                g.apply_transform(&t, &view);
            }
            StarSupportKind::LinearPattern => {
                let own = self.bonds[link.h].g_node;
                let star = self.star_of_d(d).expect("a ladder bond has its star (slot 279)");
                let Some(partner) = self.star_partner_of(star, own) else {
                    return;
                };
                let origin = self
                    .pattern_star_origin(d)
                    .expect("a star d node of a pattern star has its PATTERNED d node");
                let m = self.signed_pattern_multiplier(origin, own, partner);
                if m == 0 {
                    return;
                }
                let pattern = self.bond_geometry(self.pattern_of_pattern_d(d));
                let u = pattern.direction(&view);
                let v = pattern.pattern_value(&view);
                let step = (u * v) * f64::from(m.wrapping_neg());
                g.slots.slots[view.state.slot()].then_translate(step);
            }
            StarSupportKind::CircularPattern => not_ported(
                "DCM2_cpattern_support::apply_transform (DCM2_gm_cpattern)",
                0xae_5660,
                "B.4",
            ),
            StarSupportKind::RelativeTransform => not_ported("DCM2_ert_support::apply_transform", 0xae_51b0, "B.4"),
        }
    }

    /// Each support object of the set, from the index 0, applies its map to `g` ([`Self::star_support_apply`]). O(l).
    ///
    /// # Panics
    ///
    /// For a null support object, and for the panics of [`Self::star_support_apply`].
    fn apply_links(&self, set: Id<GNode>, g: &mut BondGeometry<'_>) {
        for &link in &self.ladder_set_data(set).links {
            let link = link.expect("a ladder resolved set calls a null support object");
            self.star_support_apply(link, g);
        }
    }

    /// `DCM2_ladder_resolved_set::root_support(h, F)` (slot 367, 0xae5c20): for a bond other than the support 1, the
    /// support objects map the copy F of its partner. O(l).
    pub fn ladder_root_support(&self, set: Id<GNode>, h: Id<Bond>, f: &mut BondGeometry<'_>) {
        if self.ladder_set_data(set).supports[1] != h {
            self.apply_links(set, f);
        }
    }

    /// `DCM2_ladder_resolved_set::solve_geometry(h, M)` (slot 369, 0xae5300): for the support 0, the support objects
    /// map the copy M of its geometry, unless the own node of h and the own node of the support 1 have one identity
    /// class (+144, more than 0). O(l).
    pub fn ladder_solve_geometry(&self, set: Id<GNode>, h: Id<Bond>, m: &mut BondGeometry<'_>) {
        let data = self.ladder_set_data(set);
        let other = self.bonds[data.supports[1]].g_node;
        let class = self.g_nodes[self.bonds[h].g_node].identity_class;
        let one_class = class > 0 && class == self.g_nodes[other].identity_class;
        if !one_class && data.supports[0] == h {
            self.apply_links(set, m);
        }
    }

    /// `DCM2_ladder_resolved_set::compute_support(h, F, &v)` (slot 368, 0xae5380). O(l) in the support objects.
    ///
    /// For a bond other than the support 1:
    ///
    /// 1. The support objects map the copy F of the partner.
    /// 2. With the byte +528: an angle (slot 155 gives 1) negates the value v. Else, if the own node or the partner of
    ///    the support 0 is a line, the flags (+120) of the data of slot 170 (`compute_dimension_data`) get the bit
    ///    0x1000.
    /// 3. `DCM2_dynamic_root_update` of the d node of h ([`Self::d_dynamic_root_update`]).
    pub fn ladder_compute_support(&mut self, set: Id<GNode>, h: Id<Bond>, f: &mut BondGeometry<'_>, value: &mut f64) {
        let data = self.ladder_set_data(set).clone();
        if data.supports[1] == h {
            return;
        }
        self.apply_links(set, f);
        let d = self.bonds[h].d_node;
        let owner = self.compute_dimension_data(d);
        let x = data.supports[0];
        let line = |s: &Self, g: Id<GNode>| s.geometry(g).kind == GeometryKind::LINE;
        if self.d_effective_type(d) == ConstraintKind::ANGLE {
            if data.reflected {
                *value = -*value;
            }
        } else if (line(self, self.bonds[x].g_node) || line(self, self.other_node(x))) && data.reflected {
            self.d_nodes[owner].data.flags |= FLIP_ALIGNMENT;
        }
        self.d_dynamic_root_update(d);
    }

    /// `DCM2_ladder_resolved_set::compute(args)` (slot 185, 0xae5290). The result is `true` for a success. O(n + b) in
    /// the nodes that the walks move, with the constructions.
    ///
    /// 1. A set that does not have the status `RESOLVED` gives `true`.
    /// 2. `the_internal_compute_method(prop, null)` (0x8fdcb0): the `DCM2_computer` loop calls slot 40
    ///    ([`Self::ladder_set_compute_root`]) one time with the supports of slot 38, because no support has an
    ///    inequality.
    /// 3. Slot 186 ([`Self::ladder_set_restore_graph`]).
    /// 4. A status 0 gives `false`. Else the incremental argument (+2) gives `mark_incremental` of the set.
    pub fn ladder_set_compute(&mut self, set: Id<GNode>, args: &crate::compute::ComputeArgs) -> bool {
        if self.s_status(set) != RESOLVED {
            return true;
        }
        let supports = self.ladder_set_support_h_nodes(set);
        let status = self.ladder_set_compute_root(set, &supports);
        self.ladder_set_restore_graph(set);
        if status == TStatus::Failed {
            return false;
        }
        if args.incremental {
            self.mark_incremental(set);
        }
        true
    }

    /// `DCM2_star_support::solve_internal(T)` (0xae7060) of a support object: the bond B of the star partner of its
    /// ladder bond (`DCM2_h_node::star_partner_h`, the first bond of the star d node of the partner) goes into a bond
    /// data with its value (d node slot 326), and `DCM2_geometry_solver(B, null)::compute(T)` writes T. The result is
    /// the node of B. O(1) plus the construction.
    ///
    /// # Panics
    ///
    /// For a ladder bond with no star partner, and for the panics of the loader and of the construction.
    fn star_support_solve_internal(&mut self, link: StarSupport, t: &mut Transform2d) -> Id<GNode> {
        let d = self.bonds[link.h].d_node;
        let star = self.star_of_d(d).expect("a ladder bond has its star (slot 279)");
        let own = self.bonds[link.h].g_node;
        let [first, second, _] = self.star_d_nodes(star);
        let end =
            |s: &Self, x: crate::model::arena::Id<crate::system::nodes::DNode>| s.bonds[s.d_nodes[x].bonds[0]].g_node;
        let partner_d = if own == end(self, first) {
            second
        } else if own == end(self, second) {
            first
        } else {
            not_ported(
                "DCM2_star_node::partner_h of a split end in DCM2_star_support::solve_internal",
                0xae_7060,
                "B.4",
            )
        };
        let h = self.d_nodes[partner_d].bonds[0];
        let w = self.load_into_bond_writes(h, true);
        let (b, _) = self.load_written_into_bond(h, true, &w);
        let mut solver = GeometrySolver::new(vec![b]);
        let _ = solver.compute(t);
        let dimension = solver.bonds[0].dimension;
        self.store_bond_help_parameters(h, dimension);
        self.bonds[h].g_node
    }

    /// The walk `all_connected(g, DCM2_resolved_set_data(T, null, kind, status), null, true, true)` of the compute of
    /// a ladder resolved set: each node of the set of `g` moves by T ([`Self::set_data_next`]). O(n + b).
    fn ladder_move_set(&mut self, g: Id<GNode>, t: &Transform2d, kind: i32, status: TStatus) {
        let mut walk = SetDataWalk::new(t, None, kind, status);
        self.set_data_next(&mut walk, g, None);
    }

    /// `DCM2_ladder_resolved_set::compute_root(supports, prop, T)` (slot 40, 0xae7710). The result is the t status. O(l
    /// · (n + b)) in the support objects and the nodes that the walks move.
    ///
    /// G is the own node of the support 1 (Y). The worse t status of the two partners is not used.
    ///
    /// 1. With one support object and two supports: if slot 304 (`active_centre_component`) of the d node of the
    ///    ladder bond is `false`, the two own nodes are points, and the two partners are lines, the original can solve
    ///    the angle only (`solve_angle_only`, 0xae7180, task B.4).
    /// 2. For each support object, from the last: T' starts as the identity, `solve_internal(T')`
    ///    (`star_support_solve_internal`) gives a node N, and the walk of the set moves N and its set by T' with
    ///    the status 2.
    /// 3. T starts as the identity. The status S is `DCM2_star_set_base_g_g_compute(set, G, Y, X, root, T, false)`
    ///    (0x2fd370), that is [`Self::ladder_rigid_set_g_g_compute`].
    /// 4. S = 0 gives 0 if G is not a circle (the type 2 or 12), or if a circle of the set has its radius defined
    ///    ([`Self::ladder_radius_defined`]). Else S is the compute again with the variable circle
    ///    ([`Self::ladder_variable_circle_set_g_g_compute`], with the T of step 3), and S = 0 gives 0.
    /// 5. The walk of the set moves G by T with the status S. Then step 2 runs again with the status S.
    ///
    /// Measured with `gdb` in the CAD seeds 2095, 36222, 326, 28437, 17755, and 15 other seeds: each status 0 of step
    /// 3 with a circle G has `radius_defined` 1, thus the result 0.
    ///
    /// # Panics
    ///
    /// For the paths of task B.4 in steps 1 and 4, and for the panics of the callees.
    pub fn ladder_set_compute_root(&mut self, set: Id<GNode>, supports: &[Id<Bond>]) -> TStatus {
        let data = self.ladder_set_data(set).clone();
        let (x, y) = (supports[0], supports[1]);
        let g = self.bonds[y].g_node;
        if data.links.len() == 1 && supports.len() == 2 {
            let link = data.links[0].expect("a ladder resolved set reads a null support object");
            let d = self.bonds[link.h].d_node;
            let point = |s: &Self, n: Id<GNode>| s.geometry(n).kind == GeometryKind::POINT;
            let line = |s: &Self, n: Id<GNode>| s.geometry(n).kind == GeometryKind::LINE;
            let angle_only = !self.active_centre_component(d)
                && point(self, self.bonds[x].g_node)
                && point(self, g)
                && line(self, self.other_node(x))
                && line(self, self.other_node(y));
            let coincident = |s: &Self, h: Id<Bond>| s.d_nodes[s.bonds[h].d_node].kind == ConstraintKind::COINCIDENT;
            if angle_only && (coincident(self, x) || coincident(self, y)) {
                not_ported(
                    "solve_angle_only of DCM2_ladder_resolved_set::compute_root",
                    0xae_7180,
                    "B.4",
                );
            }
        }
        self.ladder_solve_links(set, &data.links, TStatus::Exact);
        let mut t = Transform2d::IDENTITY;
        let root = self.g_nodes[set].root_number;
        let mut status = self.ladder_rigid_set_g_g_compute(set, y, x, root, &mut t);
        if status == TStatus::Failed {
            if !is_circle(self.geometry(g).kind) || self.ladder_radius_defined(set) {
                return status;
            }
            // The second compute with the variable circle (0xae7e1b) starts from the T of the first compute.
            status = self.ladder_variable_circle_set_g_g_compute(set, g, y, x, root, &mut t);
            if status == TStatus::Failed {
                return status;
            }
        }
        self.ladder_move_set(g, &t, data.kind, status);
        self.ladder_solve_links(set, &data.links, status);
        status
    }

    /// `DCM2_ladder_resolved_set::collect_circles(nodes)` (0xae6870): the circles (the types 2 and 12) of the set, in
    /// the sequence of the pushes. A node goes on the list one time only (the flag of `DCM2_flagged_nodes_base::push`).
    /// O(l) in the support objects.
    ///
    /// 1. G, the own node of the support 1 (Y), then X0, the own node of the support 0 (X), if they are circles.
    /// 2. The own node of the ladder bond of the last support object must have an identity class (+144) more than 0
    ///    and equal to the class of G. Else the star partner (`DCM2_h_node::star_partner`) of the ladder bond of the
    ///    first support object must have a class more than 0 and equal to the class of X0. Else the list stays.
    /// 3. The star partner of the ladder bond of each support object, from the last, if it is a circle.
    ///
    /// # Panics
    ///
    /// For a set with no support object or with a null support object (the original reads a null pointer), and for a
    /// ladder bond with no star partner.
    #[must_use]
    pub fn ladder_collect_circles(&self, set: Id<GNode>) -> Vec<Id<GNode>> {
        let data = self.ladder_set_data(set);
        let link = |i: usize| data.links[i].expect("a ladder resolved set reads a null support object");
        let g = self.bonds[data.supports[1]].g_node;
        let x0 = self.bonds[data.supports[0]].g_node;
        let mut circles = Vec::new();
        let push = |circles: &mut Vec<Id<GNode>>, n: Id<GNode>| {
            if is_circle(self.geometry(n).kind) && !circles.contains(&n) {
                circles.push(n);
            }
        };
        push(&mut circles, g);
        push(&mut circles, x0);
        let last = data
            .links
            .len()
            .checked_sub(1)
            .expect("collect_circles (0xae6870) reads the last support object of a ladder resolved set");
        let class = |n: Id<GNode>| self.g_nodes[n].identity_class;
        let same = |c: i32, n: Id<GNode>| c > 0 && c == class(n);
        let own = self.bonds[link(last).h].g_node;
        if !same(class(own), g) {
            let (_, partner) = self.ladder_star_and_partner(link(0).h);
            if !same(class(partner), x0) {
                return circles;
            }
        }
        for i in (0..=last).rev() {
            let (_, partner) = self.ladder_star_and_partner(link(i).h);
            push(&mut circles, partner);
        }
        circles
    }

    /// `DCM2_ladder_resolved_set::radius_defined()` (0xae69e0): `true` if a circle of [`Self::ladder_collect_circles`]
    /// has a radius bond, or an `EQUAL_RADIUS` bond to a node that is not on the list. O(c · b) in the circles and their
    /// bonds.
    ///
    /// For each circle: a list of the radius bonds (+176) with an active count (+16) that is not 0 gives `true`. Then
    /// each active bond of the bond list (+168) with a d node of the type 12 (+236) and a node at the other end
    /// (`graph_node(h +64)`) that does not have the flag of the list gives `true`. The original reads the circles from
    /// the top of the stack: the result is the same.
    ///
    /// # Panics
    ///
    /// As [`Self::ladder_collect_circles`].
    #[must_use]
    pub fn ladder_radius_defined(&self, set: Id<GNode>) -> bool {
        let circles = self.ladder_collect_circles(set);
        circles.iter().rev().any(|&c| {
            let node = &self.g_nodes[c];
            if node.radius_bonds.is_some() && node.radius_bond_counts.0[0] != 0 {
                return true;
            }
            self.active_bonds(c).into_iter().any(|h| {
                self.d_nodes[self.bonds[h].d_node].kind == ConstraintKind::EQUAL_RADIUS
                    && !circles.contains(&self.other_node(h))
            })
        })
    }

    /// The loops of `solve_internal` in [`Self::ladder_set_compute_root`]: each support object, from the last, moves
    /// the node of the star partner and its set by the transform of `solve_internal`. O(l · (n + b)).
    fn ladder_solve_links(&mut self, set: Id<GNode>, links: &[Option<StarSupport>], status: TStatus) {
        let kind = self.ladder_set_data(set).kind;
        for &link in links.iter().rev() {
            let link = link.expect("a ladder resolved set reads a null support object");
            let mut t = Transform2d::IDENTITY;
            let n = self.star_support_solve_internal(link, &mut t);
            self.ladder_move_set(n, &t, kind, status);
        }
    }

    /// `DCM2_rigid_set_g_g_compute(h1, h2, root, false, false, T, set, false)` (0x2fad50) with the ladder resolved set
    /// as the star set. The construction writes T. O(l) in the support objects, plus the construction.
    ///
    /// 1. The writes of the two loaders, then the two loads with a value. A failed load gives 0.
    /// 2. The geometries that move become copies with the transforms of the geometries (`copy_transforms_from`).
    /// 3. With a star set the partners become copies (`reset_original`). Slot 368 (`compute_support`,
    ///    [`Self::ladder_compute_support`]) maps each partner and can change the value of each bond. Then
    ///    `update_tangent_aligned` of each bond, and slot 369 (`solve_geometry`, [`Self::ladder_solve_geometry`]) of
    ///    the two geometries that move.
    /// 4. No propagation transform: the argument `prop` is `false`.
    /// 5. The common line test, then `compute(T)` of the solver with the root at +1644 and +1657 = 0.
    /// 6. The bit 0x1000 of the data of each d node gives `DCM2_dynamic_root_update`
    ///    (`root_update_after_flag_0x1000`). The π-flip guard does not run with a star set.
    ///
    /// The bonds of the original point to the dimension data that slot 170 of the loader gave. Thus the port reads the
    /// data of that d node (`LoaderWrites::owner`) again after slot 368, which writes it. The port does not call slot
    /// 170 again: its `DCM2_g_g_root` reads a line with no cache, and the original does not do this read (measured
    /// with `gdb` in the CAD seed 36728).
    ///
    /// # Panics
    ///
    /// For "use best code", for a common line (task G.7), for a failed first load after the writes of a second
    /// loader (task B.4, part r), and for the panics of the support objects.
    pub fn ladder_rigid_set_g_g_compute(
        &mut self,
        set: Id<GNode>,
        h1: Id<Bond>,
        h2: Id<Bond>,
        root: i32,
        t: &mut Transform2d,
    ) -> TStatus {
        let (d1, d2) = (self.bonds[h1].d_node, self.bonds[h2].d_node);
        let w1 = self.load_into_bond_writes(h1, true);
        let w2 = self.load_into_bond_writes(h2, true);
        let (b1, ok1) = self.load_written_into_bond(h1, true, &w1);
        if !ok1 {
            assert!(
                !self.loader_writes(d2),
                "the writes of the second loader of DCM2_rigid_set_g_g_compute (0x2fad50) before a failed first load \
                 come with task B.4 (part r)"
            );
            return TStatus::Failed;
        }
        let (b2, ok2) = self.load_written_into_bond(h2, true, &w2);
        if !ok2 {
            return TStatus::Failed;
        }
        assert!(
            !self.globals.use_best_code,
            "the copies of DCM2_rigid_set_g_g_compute (0x2fad50) with use best code are not ported"
        );
        // The bonds hold geometries that borrow the system. The port detaches them, because slot 368 writes the
        // system.
        let detach = |b: BondData<'_>| b.detached("DCM2_rigid_set_g_g_compute with a star set", 0x2f_ad50, "B.4");
        let (mut b1, mut b2) = (detach(b1), detach(b2));
        let mut f1 = reset_original(b1.fixed.expect("a loaded bond has its partner"), false);
        let mut f2 = reset_original(b2.fixed.expect("a loaded bond has its partner"), false);
        for b in [&mut b1, &mut b2] {
            let g = b.moving.expect("a loaded bond has the geometry of its node");
            b.load_geom(BondGeometry { copy: true, ..g }, false);
        }
        let (mut v1, mut v2) = (b1.value, b2.value);
        self.ladder_compute_support(set, h1, &mut f1, &mut v1);
        self.ladder_compute_support(set, h2, &mut f2, &mut v2);
        (b1.value, b2.value) = (v1, v2);
        b1.load_geom_f(f1);
        b2.load_geom_f(f2);
        for (b, owner) in [(&mut b1, w1.owner), (&mut b2, w2.owner)] {
            if b.dimension.is_some() {
                b.dimension = Some(self.d_nodes[owner].data);
            }
            update_tangent_aligned(b);
        }
        let (mut m1, mut m2) = (
            b1.moving.expect("a loaded bond has the geometry of its node"),
            b2.moving.expect("a loaded bond has the geometry of its node"),
        );
        self.ladder_solve_geometry(set, h1, &mut m1);
        self.ladder_solve_geometry(set, h2, &mut m2);
        b1.moving = Some(m1);
        b2.moving = Some(m2);
        if b1.effective_type() == ConstraintKind::DISTANCE && b2.effective_type() == ConstraintKind::DISTANCE {
            let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
            let (p1, p2) = (self.partner(h1), self.partner(h2));
            if self.common_line_entry(g1, g2, p1, p2) {
                // `can_be_inverted` can write the cache of a geometry while the bonds stay, thus they borrow no spline.
                let detach = |b: BondData<'_>| b.detached("DCM2_rigid_set_g_g_compute", 0x2f_ad50, "B.3");
                let (d1, d2) = (detach(b1), detach(b2));
                if self.common_line_for_pp_pp_translate(g1, g2, p1, p2).is_some() {
                    not_ported(
                        "the common line at the third end (+48) of the two bonds of DCM2_rigid_set_g_g_compute with \
                         a star set",
                        0x2f_ad50,
                        "G.7",
                    );
                }
                (b1, b2) = (d1, d2);
            }
        }
        let mut solver = GeometrySolver::new(vec![b1, b2]);
        solver.root = root;
        solver.translate_only = false;
        let r = solver.compute(t);
        let (data1, data2) = (solver.bonds[0].dimension, solver.bonds[1].dimension);
        self.store_bond_help_parameters(h1, data1);
        self.store_bond_help_parameters(h2, data2);
        for d in [d1, d2] {
            self.root_update_after_flag_0x1000(d);
        }
        r.worse(TStatus::Exact)
    }

    /// `DCM2_star_set_base_g_g_compute(set, g, h1, h2, root, T, true)` (0x2fd370) of the ladder resolved set `set`: the
    /// compute of the variable circle `g`. The construction writes T. O(l) in the support objects, plus the
    /// construction.
    ///
    /// An EQUAL_RADIUS (12) d node of h1 or of h2 goes to slot 370 of the set and `DCM2_rigid_set_g_compute` of the
    /// other bond (task B.4). Else `DCM2_variable_circle_set_g_g_compute(g, h1, h2, root, false, T, set)` (0x2fc8a0)
    /// with the star set:
    ///
    /// 1. The writes of the two loaders, then the two loads with the node `g` and the value. Two bonds to the centre
    ///    (+129), or two curve partners, go to [`Self::ladder_rigid_set_g_g_compute`].
    /// 2. The status of the values is `Exact` (the d nodes of the port have no value node).
    /// 3. A copy of the geometry of `g` becomes the geometry that moves of the two bonds (with a star set the
    ///    localising test does not apply). The partners become copies (`reset_original`), and slot 368
    ///    (`compute_support`, [`Self::ladder_compute_support`]) maps each one with a copy of the value +72; the
    ///    original does not write that value back. Then +64 of each bond becomes +80, the two bytes +129 become 0,
    ///    and `update_tangent_aligned` of each bond follows. No propagation transform: `prop` is `false`.
    /// 4. Each bond gets the root `circle_root(1)` of its d node at +44, then `compute(T)`. A failure goes to
    ///    `DCM2_invert_circle` ([`Self::invert_circle`]) and a second try.
    /// 5. The flags 0x1000 of the two d nodes give `DCM2_dynamic_root_update`.
    /// 6. The tests of [`Self::variable_circle_checks`]. With a star set, `dm_measures_ok` runs only for a bond whose
    ///    node has the application pointer (the copy +40) of `g`.
    ///
    /// # Panics
    ///
    /// For an EQUAL_RADIUS d node, for "use best code", and for the panics of the loaders, the support objects, and the
    /// construction.
    pub fn ladder_variable_circle_set_g_g_compute(
        &mut self,
        set: Id<GNode>,
        g: Id<GNode>,
        h1: Id<Bond>,
        h2: Id<Bond>,
        root: i32,
        t: &mut Transform2d,
    ) -> TStatus {
        let (d1, d2) = (self.bonds[h1].d_node, self.bonds[h2].d_node);
        if self.d_nodes[d1].kind == ConstraintKind::EQUAL_RADIUS
            || self.d_nodes[d2].kind == ConstraintKind::EQUAL_RADIUS
        {
            not_ported(
                "slot 370 and DCM2_rigid_set_g_compute of an EQUAL_RADIUS in DCM2_star_set_base_g_g_compute",
                0x2f_d370,
                "B.4",
            );
        }
        let writes = [h1, h2].map(|x| self.load_into_bond_writes(x, true));
        let (b1, _) = self.load_written_into_bond_with_node(h1, g, true, &writes[0]);
        let (b2, _) = self.load_written_into_bond_with_node(h2, g, true, &writes[1]);
        let curve = GeometryKind(3);
        if (b1.to_centre && b2.to_centre) || (b1.gm_alias_f() == curve && b2.gm_alias_f() == curve) {
            return self.ladder_rigid_set_g_g_compute(set, h1, h2, root, t);
        }
        assert!(
            !self.globals.use_best_code,
            "the copy of DCM2_variable_circle_set_g_g_compute (0x2fc9ff) with use best code is not ported"
        );
        let detach =
            |b: BondData<'_>| b.detached("DCM2_variable_circle_set_g_g_compute with a star set", 0x2f_c8a0, "B.4");
        let (mut b1, mut b2) = (detach(b1), detach(b2));
        let circle = BondGeometry {
            copy: true,
            ..self.bond_geometry(g)
        }
        .detached("DCM2_variable_circle_set_g_g_compute with a star set", 0x2f_c8a0, "B.4");
        b1.load_geom(circle, false);
        b2.load_geom(circle, false);
        let mut f1 = reset_original(b1.fixed.expect("a loaded bond has its partner"), false);
        let mut f2 = reset_original(b2.fixed.expect("a loaded bond has its partner"), false);
        let (mut v1, mut v2) = (b1.effective_value, b2.effective_value);
        self.ladder_compute_support(set, h1, &mut f1, &mut v1);
        self.ladder_compute_support(set, h2, &mut f2, &mut v2);
        b1.load_geom_f(f1);
        b2.load_geom_f(f2);
        for (b, owner) in [(&mut b1, writes[0].owner), (&mut b2, writes[1].owner)] {
            if b.dimension.is_some() {
                b.dimension = Some(self.d_nodes[owner].data);
            }
            b.to_centre = false;
            b.value = b.solved_value;
            update_tangent_aligned(b);
        }
        let mut solver = GeometrySolver::new(vec![b1, b2]);
        solver.translate_only = true;
        solver.set_geometry(crate::construct::dispatch::SolverGeometry::Other(Box::new(
            self.bond_geometry(g)
                .detached("DCM2_variable_circle_set_g_g_compute with a star set", 0x2f_c8a0, "B.4"),
        )));
        solver.root = root;
        solver.bonds[0].root_argument = self.d_nodes[d1].circle_roots[1];
        solver.bonds[1].root_argument = self.d_nodes[d2].circle_roots[1];
        let mut r = solver.compute(t);
        if r == TStatus::Failed {
            // The loop of two tries: `DCM2_invert_circle(g, false)` after each failure, before the root updates. An
            // inversion after the first failure gives the second try with the same solver: each bond gets the root
            // `circle_root(1)` of its d node at +44 again, and it reads the dimension data after the root updates.
            for second in [false, true] {
                if !self.invert_circle(g, false) || second {
                    break;
                }
                let owners = [writes[0].owner, writes[1].owner];
                for ((b, x), owner) in solver.bonds.iter_mut().zip([d1, d2]).zip(owners) {
                    b.root_argument = self.d_nodes[x].circle_roots[1];
                    if b.dimension.is_some() {
                        b.dimension = Some(self.d_nodes[owner].data);
                    }
                }
                r = solver.compute(t);
                if r != TStatus::Failed {
                    break;
                }
            }
        }
        let bonds = std::mem::take(&mut solver.bonds);
        drop(solver);
        let data = [bonds[0].dimension, bonds[1].dimension];
        self.store_bond_help_parameters(h1, data[0]);
        self.store_bond_help_parameters(h2, data[1]);
        for d in [d1, d2] {
            self.root_update_after_flag_0x1000(d);
        }
        if r == TStatus::Failed {
            return TStatus::Failed;
        }
        let app = self.geometry(g).app;
        let skip = [h1, h2].map(|h| self.geometry(self.bonds[h].g_node).app != app);
        let data = [d1, d2].map(|d| Some(self.d_nodes[d].data));
        let status = self.variable_circle_checks(&bonds, [h1, h2], skip, data, r, t);
        if status == TStatus::Failed {
            return status;
        }
        status.worse(TStatus::Exact)
    }

    /// `DCM2_ladder_resolved_set::restore_graph()` (slot 186, 0xae61b0). O(l + n) in the support objects and the
    /// supports.
    ///
    /// 1. A set with the status `RESOLVED`: slot 29 `set_status(13, 0)` of the star of each support object, then of the
    ///    set.
    /// 2. Slot 214 ([`Self::ladder_set_activate_transient_bonds`]).
    /// 3. Slot 187 (`restore_subgraphs`, 0xae4da0): slot 62 ([`Self::restore_subgraph`]) of the d node of each
    ///    support.
    pub fn ladder_set_restore_graph(&mut self, set: Id<GNode>) {
        let data = self.ladder_set_data(set).clone();
        if self.s_status(set) == RESOLVED {
            for &link in &data.links {
                let star = self.link_star(link);
                self.set_node_status(star, UNDER_DEF);
            }
            self.set_node_status(set, UNDER_DEF);
        }
        self.ladder_set_activate_transient_bonds(set);
        for &h in &data.supports {
            self.restore_subgraph(self.bonds[h].d_node);
        }
    }

    /// `DCM2_ladder_resolved_set::passify_transient_bonds()` (slot 213, 0xae4ff0). O(l + n).
    ///
    /// The three star d nodes of the star of each support object get `DCM2_d_node::make_passive`. Then each support
    /// becomes passive (`DCM2_h_node::passify`), and slot 271 of its d node runs ([`Self::d_passify_transient_bonds`]).
    pub fn ladder_set_passify_transient_bonds(&mut self, set: Id<GNode>) {
        let data = self.ladder_set_data(set).clone();
        for &link in &data.links {
            let star = self.link_star(link);
            for d in self.star_d_nodes(star) {
                self.make_passive(d);
            }
        }
        for &h in &data.supports {
            self.passify_bond(h);
            self.d_passify_transient_bonds(self.bonds[h].d_node);
        }
    }

    /// `DCM2_ladder_resolved_set::activate_transient_bonds()` (slot 214, 0xae50b0). O(l + n).
    ///
    /// The three star d nodes of the star of each support object get slot 53 (`make_active`, 0x3ff160): the first
    /// bond, then the second bond of each becomes active. Then each support becomes active (`DCM2_h_node::activate`),
    /// and slot 272 of its d node runs ([`Self::d_activate_transient_bonds`]).
    pub fn ladder_set_activate_transient_bonds(&mut self, set: Id<GNode>) {
        let data = self.ladder_set_data(set).clone();
        for &link in &data.links {
            let star = self.link_star(link);
            for d in self.star_d_nodes(star) {
                let [h1, h2] = self.d_nodes[d].bonds;
                self.activate_bond(h1);
                self.activate_bond(h2);
            }
        }
        for &h in &data.supports {
            self.activate_bond(h);
            self.d_activate_transient_bonds(self.bonds[h].d_node);
        }
    }

    /// `DCM2_g_node::calculate_ladder_resolved_set_s_index()` (0x920760): the s index value of the codes 10 and 11
    /// (`calculate_s_index`, 0x90fa80, `define_from_single_double`). O(n · (n + b)) in the nodes of the ladder.
    ///
    /// 1. A line follows the bond type 0 with the set kind 3, and a point or a circle (0, 2, 12) the bond type 1 with
    ///    the set kind 0. Each other type goes to step 6.
    /// 2. In the apply-transforms state 11: [`Self::get_ladder_resolved_set_bonds`] must give two external bonds and
    ///    one ladder bond or more. X is the top external bond, and Y the other.
    /// 3. Without the correct s indices (g2 globals +8), each ladder bond must be of the type 42. Y must start at `g`.
    /// 4. A copy (`DCM2_copy_geometry(G)`, with the transforms of G) of the partner G of X goes through the support
    ///    object of each ladder bond, from the top ([`Self::star_support_apply`]). The types 40, 42, and 64 have an
    ///    object, and each other type is skipped.
    /// 5. B1 = `DCM2_bond_data(g, copy, dim_end(X), circle_root(1) of X, 0.0)` and B2 = the same with the partner of Y
    ///    and Y. The value is the value of `DCM2_singular_index_ud` (0x96dfc0) for a variable circle `g`, else of
    ///    `DCM2_singular_index` (0x96d5d0).
    /// 6. Else: the local subdiagram of `g` with a ladder query ([`Self::ladder_bond_fully_defining`],
    ///    [`Self::ladder_bond_centre_defining`], or [`Self::ladder_bond_identity_defining`]: the constructor 0x683a60)
    ///    and its `mark_resolved(&s, 0)` ([`Self::local_mark_resolved_with_query`]). A result other than 1 gives 0.0,
    ///    else the value is the estimate.
    ///
    /// Measured with `gdb` in the generated CAD models: the point of seed 17370 gives the result 1 and the estimate
    /// 0x3fb2da70de70e616, and the point of seed 17122 gives the result 0, thus 0.0.
    ///
    /// # Panics
    ///
    /// For the panics of the support objects, of the s index functions, and of the local subdiagram.
    pub fn calculate_ladder_resolved_set_s_index(&mut self, g: Id<GNode>) -> f64 {
        let (along, kind, query): (u32, i32, LocalQuery<F>) = match self.geometry(g).kind.0 {
            1 => (0, 3, Self::ladder_bond_fully_defining),
            0 | 2 | 12 => (1, 0, Self::ladder_bond_centre_defining),
            _ => (0, 0, Self::ladder_bond_identity_defining),
        };
        if !matches!(self.geometry(g).kind.0, 1 | 0 | 2 | 12) {
            return self.ladder_local_s_index(g, query);
        }
        let saved = self.globals.apply_state;
        self.globals.apply_state = ApplyState(11);
        let value = self.ladder_s_index_of_bonds(g, along, kind);
        self.globals.apply_state = saved;
        value.unwrap_or_else(|| self.ladder_local_s_index(g, query))
    }

    /// Step 6 of [`Self::calculate_ladder_resolved_set_s_index`] (0x9208b2 thru 0x9208f3): the estimate of the local
    /// subdiagram of `g` with the query, or 0.0 if `mark_resolved` does not give 1. O(n²) and the cost of the rank
    /// test.
    fn ladder_local_s_index(&mut self, g: Id<GNode>, query: LocalQuery<F>) -> f64 {
        let mut estimate = 0.0;
        if self.local_mark_resolved_with_query(g, query, &mut estimate) != 1 {
            return 0.0;
        }
        estimate
    }

    /// `ladder_bond_fully_defining(d)` (0x918090): [`Self::ladder_defining_bond`] or bit 0 of the property bits
    /// (+284). O(1).
    ///
    /// # Panics
    ///
    /// As [`Self::ladder_defining_bond`].
    #[must_use]
    pub fn ladder_bond_fully_defining(&self, d: Id<DNode>) -> bool {
        self.ladder_defining_bond(d) || self.d_nodes[d].properties & 1 != 0
    }

    /// `ladder_bond_centre_defining(d)` (0x9181b0): [`Self::ladder_defining_bond`] or bit 1 of the property bits
    /// (+284, `sar 1` and `and 1`). O(1).
    ///
    /// # Panics
    ///
    /// As [`Self::ladder_defining_bond`].
    #[must_use]
    pub fn ladder_bond_centre_defining(&self, d: Id<DNode>) -> bool {
        self.ladder_defining_bond(d) || (self.d_nodes[d].properties >> 1) & 1 != 0
    }

    /// `ladder_bond_identity_defining(d)` (0x918120): [`Self::ladder_defining_bond`] or bit 2 of the property bits
    /// (+284). O(1).
    ///
    /// # Panics
    ///
    /// As [`Self::ladder_defining_bond`].
    #[must_use]
    pub fn ladder_bond_identity_defining(&self, d: Id<DNode>) -> bool {
        self.ladder_defining_bond(d) || (self.d_nodes[d].properties >> 2) & 1 != 0
    }

    /// The type test of the three ladder queries (0x918090, 0x9181b0, 0x918120). The result `false` goes to the test
    /// of the property bit. O(1).
    ///
    /// - The type 42 (a star d node of a pattern star) gives `true` if the g node of its first bond is not a pattern
    ///   node (`sub 16`, `cmp 1`, and `ja`: the types 16 and 17 fail) and the pattern node of `d` (slot 290) is not a
    ///   circular pattern (17).
    /// - The type 64 gives `a_localised_solving_mode` (0x635b20) of the system of `d` (slot 28): the solving mode
    ///   (+2432) minus 4 is 1 or less, unsigned.
    /// - The type 40 (`SYMMETRY`) gives `true`. The other types give `false`.
    ///
    /// # Panics
    ///
    /// For the type 42 without a pattern star (refer to `pattern_of_pattern_d`).
    #[must_use]
    pub fn ladder_defining_bond(&self, d: Id<DNode>) -> bool {
        let node = &self.d_nodes[d];
        match node.kind.0 {
            42 => {
                let first = self.bonds[node.bonds[0]].g_node;
                !matches!(self.geometry(first).kind.0, 16 | 17)
                    && self.geometry(self.pattern_of_pattern_d(d)).kind != GeometryKind::CIRCULAR_PATTERN
            }
            64 => {
                let p = self.partition_of(self.bonds[node.bonds[0]].g_node);
                matches!(self.partitions[p].mode, 4 | 5)
            }
            40 => true,
            _ => false,
        }
    }

    /// The steps 2 thru 5 of [`Self::calculate_ladder_resolved_set_s_index`]. The result is `None` for step 6. O(n ·
    /// (n + b)).
    fn ladder_s_index_of_bonds(&self, g: Id<GNode>, along: u32, kind: i32) -> Option<f64> {
        let (externals, ladders) = self.get_ladder_resolved_set_bonds(g, along, kind);
        let [y, x] = externals[..] else { return None };
        if ladders.is_empty() {
            return None;
        }
        let all_patterns = ladders.iter().all(|&h| self.d_nodes[self.bonds[h].d_node].kind.0 == 42);
        // 0x9208a2: `correct_s_indices_required` (0x635ab0), also true in the singular mode.
        if !self.correct_s_indices(self.partition_of(g)) && !all_patterns {
            return None;
        }
        if self.bonds[y].g_node != g {
            return None;
        }
        let mut copy = BondGeometry {
            copy: true,
            ..self.bond_geometry(self.other_node(x))
        };
        for &h in ladders.iter().rev() {
            if let Some(link) = self.star_support_object(h) {
                self.star_support_apply(link, &mut copy);
            }
        }
        let b1 = self.ladder_s_index_bond(g, x, copy);
        let b2 = self.ladder_s_index_bond(g, y, self.bond_geometry(self.other_node(y)));
        let index = if self.a_variable_circle(g) {
            crate::construct::non_rigid::singular_index_ud(&b1, &b2)
        } else {
            crate::construct::s_index::singular_index(&b1, &b2)
        };
        Some(index.value)
    }

    /// `DCM2_bond_data(g, partner, dim_end(h), circle_root(1) of the d node of h, 0.0)` (0x2bc600) of step 5 of
    /// [`Self::calculate_ladder_resolved_set_s_index`]. O(1).
    fn ladder_s_index_bond<'a>(&'a self, g: Id<GNode>, h: Id<Bond>, partner: BondGeometry<'a>) -> BondData<'a> {
        let d = &self.d_nodes[self.bonds[h].d_node];
        BondData::with_root(
            Some(self.bond_geometry(g)),
            Some(partner),
            Some(d.data),
            d.bonds[0] == h,
            d.circle_roots[1],
            0.0,
            self.bond_globals(),
        )
    }

    /// `DCM2_ladder_resolved_set::not_changed(a1, other, a3, flag)` (slot 72, 0xae4df0). O(l + n) in the support
    /// objects and the supports, plus the cost of the walk of `not_changed`.
    ///
    /// 1. The star (slot 279 of the d node of its bond) of each support object, from the index 0, gets slot 30
    ///    (`set_worse_status`) with 10 (`NOT_CHANGED`).
    /// 2. The own node of each support, from the index 0, gets slot 69 (`set_not_changed`) with 1 if `flag` is null,
    ///    else with 0.
    /// 3. Slot 72 of the own node of the support 0 (X) with the same arguments.
    ///
    /// # Panics
    ///
    /// For a null support object, and for the panics of `not_changed`.
    pub fn ladder_set_not_changed(
        &mut self,
        set: Id<GNode>,
        a1: bool,
        other: Option<Id<GNode>>,
        a3: bool,
        flag: Option<&mut crate::system::failure::FlaggedNodes>,
    ) {
        let data = self.ladder_set_data(set).clone();
        for &link in &data.links {
            let star = self.link_star(link);
            self.set_worse_g_status(star, NOT_CHANGED);
        }
        for &h in &data.supports {
            self.set_not_changed(self.bonds[h].g_node, flag.is_none());
        }
        let first = self.bonds[data.supports[0]].g_node;
        self.not_changed(first, a1, other, a3, flag);
    }

    /// `DCM2_ladder_resolved_set::not_consistent(s)` (slot 74, 0xae5c80). O(l + n) in the support objects and the
    /// supports, plus the cost of the walks of `not_consistent_propagation`.
    ///
    /// 1. The supports (the array +544), from the index 0, go onto a stack.
    /// 2. For each support object, from the index 0: its star (slot 279 of the d node of its bond) gets slot 29
    ///    (`set_status(s, 0)`). Then the first bonds (+120) of the three star d nodes of the star (+528, +536, +544) go
    ///    onto the stack.
    /// 3. `not_consistent_propagation(stack, s)` (0x5fcce0) of the set. The stack has 5 bonds or more, thus the
    ///    function does no step of the chain ends. It walks from the g node of each bond, from the top.
    /// 4. The own node of each support, from the index 0, gets slot 70 (`set_not_consistent(s)`).
    ///
    /// Measured with `gdb` in the CAD models 14959 and 159: the sets have two supports and one linear pattern object
    /// (vtable 0xd9a0c0), and `set_uncomputed_statuses` calls slot 72 with a flag and then slot 74 with the status 8.
    /// The stack of `not_consistent_propagation` has 5 bonds. Its top is on the linear pattern node
    /// (`DCM2_linear_pattern_node`, the third star d node), then on the ends of the second and the first star d node,
    /// then on Y and X.
    ///
    /// # Panics
    ///
    /// For a null support object, for a star with fewer than three star d nodes, and for the panics of the walks.
    pub fn ladder_set_not_consistent(&mut self, set: Id<GNode>, s: i32) {
        let data = self.ladder_set_data(set).clone();
        let mut stack = data.supports.clone();
        for &link in &data.links {
            let star = self.link_star(link);
            self.set_node_status(star, s);
            for d in self.star_d_nodes(star) {
                stack.push(self.d_nodes[d].bonds[0]);
            }
        }
        // The stack from the top: the last push first.
        stack.reverse();
        self.not_consistent_propagation(&stack, s);
        for &h in &data.supports {
            let _ = self.set_not_consistent(self.bonds[h].g_node, s);
        }
    }

    /// The own node of the support 0 (X). `DCM2_ladder_resolved_set::reset_not_changed_transforms` (slot 73,
    /// 0xae4f10) calls the same slot of that node with the same argument. O(1).
    #[must_use]
    pub fn ladder_set_first_member(&self, set: Id<GNode>) -> Id<GNode> {
        self.bonds[self.ladder_set_data(set).supports[0]].g_node
    }

    /// `DCM2_ladder_resolved_set::erase()` (slot 21, 0xae7100): the two arrays (+544 and +552) and the support objects
    /// go, then `DCM2_g_node::erase` (0x5fb5b0). O(1).
    ///
    /// `system(true)` of the set (slot 55, 0xae4d80) gives 1, thus the partition gets no `erasing` call, and the
    /// frustum gets no `erased_node` callback. The set has no bond of its own.
    ///
    /// # Panics
    ///
    /// If the node is not a ladder resolved set, or if it has a bond.
    pub fn erase_ladder_set(&mut self, set: Id<GNode>) {
        assert!(
            self.g_nodes[set].ladder_set.is_some(),
            "erase_ladder_set of a node that is not a ladder resolved set"
        );
        let list = self.g_nodes[set].bonds;
        assert!(
            self.bond_lists[list].is_empty(),
            "the erase of a ladder resolved set with a bond (0x5fb5b0) is not in the slice"
        );
        move_to_list(&mut self.g_nodes, &mut self.g_lists, set, None, None);
        let node = self.g_nodes.remove(set).expect("the set is in the arena");
        self.bond_lists.remove(list);
        self.geometries.remove(node.geometry);
    }
}

#[cfg(test)]
mod tests;
