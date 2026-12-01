//! The radius freedom of a split circle (task B.5): `DCM2_radius_freedom` (0x228 bytes, constructor 0x940fb0, vtable
//! 0xe10570), a g node of the type `NOT_GEOMETRY`, and `DCM2_renormalise_r_node` (0x110 bytes, constructor 0x940a80,
//! vtable 0xe0fff8), an r node on one circle of the split. A `DCM2_hren_node` (0x40 bytes, constructor 0x61e120) in
//! the list +528 of the radius freedom links each renormalise r node to its radius freedom.
//!
//! # The path of the original
//!
//! `make_split_child` (0x9c06d0) of a circle (type 2) that is not `centre_only` (slot 115) and has no identical fixed
//! radius circle (`fixed_radius_identical`, 0x9b5000) calls `DCM2_g_node::radius_freedom(g_new, r_list, RADIUS)`
//! (0x600210) on the parent. An ellipse (type 3) calls it with `MAJOR_RADIUS` and then with `MINOR_RADIUS`. The
//! function gives the radius freedom of a renormalise r node of the type on the parent, or a new radius freedom in
//! `g_new` with a renormalise r node on the parent. Then the child gets its own renormalise r node of the same radius
//! freedom. Thus the hren list holds the r node of the child at its head and the r node of the parent at its tail.
//!
//! The radius freedom goes to the unresolved list with the other nodes of `g_new` (`end_split_object`). Its slots
//! `resolve` (174), `mark_resolved` (178), `compute` (185), and `restore_graph` (186) select one renormalise r node
//! (`defining`) whose circle holds the radius of the two circles.
//!
//! # The resolve path (measured with `gdb` in the CAD model 1567)
//!
//! 1. `seek_numerical` makes a subdiagram with the child circle and its renormalise r node. `DCM2_subdiagram::resolve`
//!    calls slot 99 of that r node ([`System::renormalise_numerical_resolve`]): the parent is not a member, thus the
//!    hren node of the child becomes passive. Slot 101 ([`System::r_move_dependent`]) finds one active hren node and
//!    moves the parent circle to the unknown list.
//! 2. The resolve of the parent (`resolve_internal`, slot 157 of its r node) passifies the last hren node. Its slot 63
//!    finds no active hren node and moves the radius freedom to the unknown list.
//! 3. `mark_resolved` gives 6, `resolve` gives the status 11, and `compute` gives the status 13. Thus the tail of the
//!    hren list is the defining r node in the solves that follow.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::System;
use super::nodes::{GNode, Geometry, RNode};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::{NodeList, move_to_list};

/// The node status `UNRESOLVED` (1) that the constructor of the radius freedom writes.
const UNRESOLVED: i32 = 1;
/// The internal status `UNDER_DEF` (13) that slot 186 writes over the status 11.
const UNDER_DEF: i32 = 13;

/// Panic for a branch of the radius freedom that no scenario takes.
fn not_ported(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) of the radius freedom comes with task B.5")
}

/// A `DCM2_hren_node` (an ap node, 0x40 bytes, constructor 0x61e120): the link of a renormalise r node in the hren
/// list (+528) of its radius freedom.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Hren {
    /// The renormalise r node (+56)
    pub r: Id<RNode>,
    /// The dword +52: `DCM2_ap_node::passify` (0x61da80) writes 1 and moves the node to the tail,
    /// `DCM2_ap_node::activate` (0x61dab0) writes 0 and moves it to the head. The constructor writes 0.
    pub passive: bool,
}

/// The fields of a `DCM2_radius_freedom` (+528 thru +549).
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct RadiusFreedomData {
    /// The hren list (+528, a `DCM2_hren_node_list`), the head first. The constructor of a hren node puts it at the
    /// head (`DCM2_node::DCM2_node`). The counters +16 (active) and +20 (all) of the list are the counts of the
    /// nodes: refer to [`Self::active_count`].
    pub hren: Vec<Hren>,
    /// The circle of the constructor (+536)
    pub circle: Id<GNode>,
    /// The dimension type of the radius (+544): `RADIUS`, or `MAJOR_RADIUS` and `MINOR_RADIUS` for an ellipse
    pub kind: ConstraintKind,
    /// The byte +548: the argument a6 of the constructor (the list of the circle has a set, slots 10 and 7 of the
    /// list). The port has no such list, thus it is `false`.
    pub set_list: bool,
    /// The byte +549: the constructor writes 0 (the word +548). The slots of the radius freedom read it.
    pub byte_549: bool,
}

impl RadiusFreedomData {
    /// The counter +16 of the hren list: the nodes with the dword +52 at 0. O(r) in the list.
    #[must_use]
    pub fn active_count(&self) -> i32 {
        i32::try_from(self.hren.iter().filter(|h| !h.passive).count()).unwrap_or(i32::MAX)
    }

    /// `DCM2_radius_freedom::n_total_radii()` (0x941720): `DCM2_node_list::node_count` of the hren list, the count
    /// of a walk over the ring. O(1).
    #[must_use]
    pub fn n_total_radii(&self) -> usize {
        self.hren.len()
    }
}

/// The fields of a `DCM2_renormalise_r_node` (+256 thru +267) over the fields of a plain r node.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Renormalise {
    /// The radius freedom: the owner (+24) of the list of the hren node (+256), slot 163 (`radius_freedom`,
    /// 0x93e5c0)
    pub freedom: Id<GNode>,
    /// The dword +264: the constructor writes 0
    pub dword_264: i32,
}

impl<F: Application> System<F> {
    /// `true` if `g` is a `DCM2_radius_freedom`. O(1).
    #[must_use]
    pub fn is_radius_freedom(&self, g: Id<GNode>) -> bool {
        self.g_nodes[g].radius_freedom.is_some()
    }

    /// Slot 82 of an r node (`renormalised`): `DCM2_renormalise_r_node::renormalised` (0x93dec0) gives 1, and the
    /// base function (0x93dd40) gives 0. O(1).
    #[must_use]
    pub fn r_renormalised(&self, r: Id<RNode>) -> bool {
        self.r_nodes[r].renormalise.is_some()
    }

    /// The g node of the list of the radius bond of `r`: `*(*(r +120) +8) +24`, which the slots of the radius freedom
    /// read for the circle of an r node. It is the geometry node of `r` (+240), or a position child after
    /// `split_position` moved the radius bond. O(1).
    #[must_use]
    pub fn radius_bond_owner(&self, r: Id<RNode>) -> Id<GNode> {
        self.radius_bonds[self.r_nodes[r].bond].g_node
    }

    /// The next node of the renormalised radius step of `DCM2_g_node_data::all_connected` (0x5df9b0) for the r node
    /// `r`: for a renormalise r node (slot 159, `renormalise_r_node`, 0x944710), the owner of the radius bond of the r
    /// node of the next hren node (+16 of the hren node +256, in the ring of the hren list). `None` for a plain r node
    /// (0x287ae0 gives null). O(h) in the hren list.
    ///
    /// # Panics
    ///
    /// If the hren list of the radius freedom does not hold `r`.
    #[must_use]
    pub fn renormalised_radius_next(&self, r: Id<RNode>) -> Option<Id<GNode>> {
        let freedom = self.r_radius_freedom(r)?;
        let hren = &self.radius_freedom_data(freedom).hren;
        let k = hren
            .iter()
            .position(|x| x.r == r)
            .expect("a renormalise r node has its hren node (+256)");
        Some(self.radius_bond_owner(hren[(k + 1) % hren.len()].r))
    }

    /// Slot 163 of an r node (`radius_freedom`): the radius freedom of a renormalise r node (0x93e5c0), else `None`
    /// (0x93dda0). O(1).
    #[must_use]
    pub fn r_radius_freedom(&self, r: Id<RNode>) -> Option<Id<GNode>> {
        self.r_nodes[r].renormalise.map(|x| x.freedom)
    }

    /// The data of the radius freedom `g`. O(1).
    ///
    /// # Panics
    ///
    /// If `g` is not a radius freedom.
    #[must_use]
    pub fn radius_freedom_data(&self, g: Id<GNode>) -> &RadiusFreedomData {
        self.g_nodes[g]
            .radius_freedom
            .as_deref()
            .expect("the node is a DCM2_radius_freedom")
    }

    /// `DCM2_radius_freedom::defining()` (0x941520): with the byte +549, the status 1, or the manager globals byte +19,
    /// the r node of the head of the hren list (the r node of the last child). Else the r node of the tail (the head
    /// +24, the r node of the first parent). O(1).
    ///
    /// # Panics
    ///
    /// For an empty hren list: the original reads a null pointer.
    #[must_use]
    pub fn radius_freedom_defining(&self, g: Id<GNode>) -> Id<RNode> {
        let data = self.radius_freedom_data(g);
        let head = data.byte_549 || self.s_status(g) == UNRESOLVED || self.globals.use_best_code;
        let hren = if head { data.hren.first() } else { data.hren.last() };
        hren.expect("a radius freedom has a hren node (defining, 0x941520)").r
    }

    /// `DCM2_radius_freedom::mark_resolved(alt, want, prune)` (slot 178, 0x93ded0) of `g`. The alt is `g`. O(r) in
    /// the hren list.
    ///
    /// The resolvable type (+288) becomes 4, and the byte +549 gives 4. Else with n the counter +16 of the hren list:
    /// without the manager globals byte +19, n = 0 gives 6, and with the byte, n ≤ 1 gives 6. Each other n writes 0
    /// into +288 and gives 0.
    pub fn radius_freedom_mark_resolved(&mut self, g: Id<GNode>) -> i32 {
        self.g_nodes[g].resolvable_type = 4;
        let data = self.radius_freedom_data(g);
        if data.byte_549 {
            return 4;
        }
        let n = data.active_count();
        let resolvable = if self.globals.use_best_code { n <= 1 } else { n == 0 };
        if resolvable {
            return 6;
        }
        self.g_nodes[g].resolvable_type = 0;
        0
    }

    /// `DCM2_radius_freedom::resolve(R, U, D)` (slot 174, 0x93ee20) of `g` in the partition `p`. O(b) in the bonds
    /// of `g`.
    ///
    /// With no byte +549, a counter +16 of the hren list that is not 0 (more than 1 with the manager globals byte
    /// +19) gives `false`. Else `resolve_common(R)` (0x902ef0, `chain_resolve_common`), then slot 176: the base
    /// `move_supports` calls slot 6 of the node data (`DCM2_g_node_data::move_supports`, 0x90e690, `move_supports`).
    /// The radius freedom has no bond and no radius bond, thus no node moves. The result is `true`.
    pub fn radius_freedom_resolve(
        &mut self,
        p: Id<super::Partition>,
        g: Id<GNode>,
        unknown: Id<NodeList<GNode>>,
    ) -> bool {
        let data = self.radius_freedom_data(g);
        let n = data.active_count();
        let limit = i32::from(self.globals.use_best_code);
        if !data.byte_549 && n > limit {
            return false;
        }
        self.chain_resolve_common(p, g);
        self.move_supports(p, g, unknown);
        true
    }

    /// `DCM2_radius_freedom::compute(args)` (slot 185, 0x93f820) of `g`. The result is `true`. O(1).
    ///
    /// The radius freedom gets the worse t status of the circle of its defining r node
    /// ([`Self::radius_freedom_defining`]). Without the byte +549, slot 186 follows
    /// ([`Self::radius_freedom_restore_graph`]).
    pub fn radius_freedom_compute(&mut self, g: Id<GNode>) -> bool {
        let r = self.radius_freedom_defining(g);
        let circle = self.radius_bond_owner(r);
        let t = self.t_status(circle);
        self.set_worst_t_status(g, t);
        if !self.radius_freedom_data(g).byte_549 {
            self.radius_freedom_restore_graph(g);
        }
        true
    }

    /// `DCM2_radius_freedom::restore_graph()` (slot 186, 0x93e7d0) of `g`: in a state with the status slot 0 (the
    /// table `CSWTCH_301` gives 1 for the states 2, 5, 6, 12, and 13, and the states 7 thru 9 return), the status 11
    /// becomes 13 (slot 29, `set_status(13, false)`). O(1).
    pub fn radius_freedom_restore_graph(&mut self, g: Id<GNode>) {
        if super::edit::status_slot(self.globals.apply_state.0) != 0 {
            return;
        }
        if self.s_status(g) == super::resolve::RESOLVED {
            self.set_g_status(g, UNDER_DEF);
        }
    }

    /// The hren node of the renormalise r node `r` in the list of its radius freedom: the freedom, the index in the
    /// list, and the dword +52. O(r) in the list.
    ///
    /// # Panics
    ///
    /// If `r` is not a renormalise r node.
    fn hren_of(&self, r: Id<RNode>) -> (Id<GNode>, usize, bool) {
        let freedom = self
            .r_radius_freedom(r)
            .expect("a renormalise r node has its radius freedom (slot 163)");
        let data = self.radius_freedom_data(freedom);
        let index = data
            .hren
            .iter()
            .position(|h| h.r == r)
            .expect("a renormalise r node has its hren node (+256)");
        (freedom, index, data.hren[index].passive)
    }

    /// Slot 64 of a renormalise r node (`n_constraints`, 0x93f220), or `None` for an r node of a different class: a
    /// dword +264 that is not 0 gives 1 for the value 1, else 0. Else the manager globals byte +19 gives 1. Else a
    /// passive hren node (+52) gives 1 for an active radius bond (+120, its +52 is 0), and an active hren node gives 1
    /// if the counter +16 of the hren list is not 1. O(r) in the hren list.
    #[must_use]
    pub fn renormalise_n_constraints(&self, r: Id<RNode>) -> Option<i32> {
        let data = self.r_nodes[r].renormalise?;
        Some(self.renormalise_rows(r, data))
    }

    /// The body of [`Self::renormalise_n_constraints`]. O(r).
    fn renormalise_rows(&self, r: Id<RNode>, data: Renormalise) -> i32 {
        if data.dword_264 != 0 {
            return i32::from(data.dword_264 == 1);
        }
        if self.globals.use_best_code {
            return 1;
        }
        let (freedom, _, passive) = self.hren_of(r);
        if passive {
            return i32::from(!self.radius_bonds[self.r_nodes[r].bond].passive);
        }
        i32::from(self.radius_freedom_data(freedom).active_count() != 1)
    }

    /// Slot 160 of an r node (`defining`): `false` for a plain r node (0x93dd40). A renormalise r node (0x93efb0):
    /// with the byte +549 of its radius freedom, an active hren node (+52 is 0). Else with the manager globals byte
    /// +19, the hren node is the head of the hren list, and without it the tail (the head +24). O(r).
    #[must_use]
    pub fn r_defining(&self, r: Id<RNode>) -> bool {
        if !self.r_renormalised(r) {
            return false;
        }
        let (freedom, index, passive) = self.hren_of(r);
        let data = self.radius_freedom_data(freedom);
        if data.byte_549 {
            return !passive;
        }
        if self.globals.use_best_code {
            index == 0
        } else {
            index + 1 == data.hren.len()
        }
    }

    /// Slot 158 of a renormalise r node (`effective_value(&t, &v)`, 0x93f750), or `None` for an r node of a different
    /// class: `DCM2_dm_measured_radius` (0x38a9a0) of the type of the radius freedom (+544) on the geometry of the
    /// circle of its defining r node ([`Self::radius_freedom_defining`]). For `RADIUS` that is slot 54
    /// (`circle_radius(true)`), the radius in the present view. For `MAJOR_RADIUS` and `MINOR_RADIUS` of an ellipse,
    /// it is slot 57 or slot 58 with `true` (`Self::dm_measured_radius`). O(r) in the hren list.
    ///
    /// # Panics
    ///
    /// For a different type, or a type 10 or 11 on a geometry that is not an ellipse (task B.5).
    #[must_use]
    pub fn renormalise_effective_value(&self, r: Id<RNode>) -> Option<f64> {
        let freedom = self.r_radius_freedom(r)?;
        let kind = self.radius_freedom_data(freedom).kind;
        let circle = self.radius_bond_owner(self.radius_freedom_defining(freedom));
        if kind != ConstraintKind::RADIUS {
            return Some(self.dm_measured_radius(kind, circle).unwrap_or_else(|| {
                not_ported(
                    "the effective value of a renormalise r node of a type that is not RADIUS, MAJOR_RADIUS, or \
                     MINOR_RADIUS on an ellipse",
                    0x93_f750,
                )
            }));
        }
        let view = self.bond_globals().view;
        Some(self.bond_geometry(circle).radius(&view))
    }

    /// Slot 96 of a renormalise r node (`value_t_status`, 0x93ef60), or `None` for an r node of a different class:
    /// `DCM2_worse_non_failure(EXACT, t_status(freedom))` of its radius freedom. O(1).
    #[must_use]
    pub fn renormalise_value_t_status(&self, r: Id<RNode>) -> Option<crate::model::status::TStatus> {
        let freedom = self.r_radius_freedom(r)?;
        Some(crate::model::status::TStatus::Exact.worse_non_failure(self.t_status(freedom)))
    }

    /// `DCM2_ap_node::passify()` (0x61da80) of the hren node of `r`: an active node goes to the tail and gets the
    /// dword +52 = 1, and the counter +16 decreases by 1. O(r).
    pub(crate) fn passify_hren(&mut self, r: Id<RNode>) {
        let (freedom, index, passive) = self.hren_of(r);
        if passive {
            return;
        }
        if let Some(data) = self.g_nodes[freedom].radius_freedom.as_deref_mut() {
            let mut hren = data.hren.remove(index);
            hren.passive = true;
            data.hren.push(hren);
        }
    }

    /// `DCM2_radius_freedom::radius_resolved(r, subdiagram)` (0x941600) of the radius freedom `g` and its renormalise r
    /// node `r`. O(r·n) in the hren list and the members.
    ///
    /// With no subdiagram, `DCM2_ap_node::passify` of the hren node of `r`. With a subdiagram and no byte +549, the
    /// walk reads the first n hren nodes from the head (n the counter +16 at each read). Without the manager globals
    /// byte +19, each r node must have the owner of its radius bond (`*(*(r +120) +8) +24`) as a member
    /// (`DCM2_subdiagram::contains(g, false, true)`). With the byte, each r node must be a v record
    /// (`contains(v)`). The first r node that fails gives the passify of the hren node of `r`. If all pass, the byte
    /// +549 becomes 1. With the byte +549 set, nothing changes.
    ///
    /// Measured with `gdb` in the CAD model 1567: `seek_numerical` makes a subdiagram with the child circle and its
    /// renormalise r node, but not the parent circle. Thus the hren node of the child becomes passive.
    pub fn radius_freedom_radius_resolved(
        &mut self,
        g: Id<GNode>,
        r: Id<RNode>,
        s: Option<&crate::numeric::subdiagram::Subdiagram>,
    ) {
        let Some(s) = s else {
            self.passify_hren(r);
            return;
        };
        if self.radius_freedom_data(g).byte_549 {
            return;
        }
        let mut i = 0;
        while i < self.radius_freedom_data(g).active_count() {
            let x = self.radius_freedom_data(g).hren[usize::try_from(i).unwrap_or(0)].r;
            let contained = if self.globals.use_best_code {
                s.v.iter().any(|v| v.node == super::nodes::VNode::R(x))
            } else {
                let owner = self.radius_bond_owner(x);
                s.g.iter().any(|m| m.node == owner)
            };
            if !contained {
                self.passify_hren(r);
                return;
            }
            i += 1;
        }
        if let Some(data) = self.g_nodes[g].radius_freedom.as_deref_mut() {
            data.byte_549 = true;
        }
    }

    /// Slot 99 of a renormalise r node (`numerical_resolve(status, subdiagram)`, 0x942fb0):
    /// [`Self::radius_freedom_radius_resolved`] of its radius freedom, then slot 29 (`set_status(status, false)`, the
    /// status in the slot of the state). O(r·n).
    pub fn renormalise_numerical_resolve(
        &mut self,
        r: Id<RNode>,
        status: i32,
        s: &crate::numeric::subdiagram::Subdiagram,
    ) {
        let freedom = self
            .r_radius_freedom(r)
            .expect("a renormalise r node has its radius freedom (slot 163)");
        self.radius_freedom_radius_resolved(freedom, r, Some(s));
        let k = super::edit::status_slot(self.globals.apply_state.0);
        self.r_nodes[r].s_status[k] = status;
    }

    /// Slot 157 of a renormalise r node (`resolve`, 0x943460): `DCM2_ap_node::passify` of the hren node (+256), then
    /// slot 29 (`DCM2_r_node::set_status(11, false)`, the status 11 in the slot of the state). The r node has no
    /// variable (+128), thus no other passify occurs. O(r).
    pub fn renormalise_resolve(&mut self, r: Id<RNode>) {
        self.passify_hren(r);
        let k = super::edit::status_slot(self.globals.apply_state.0);
        self.r_nodes[r].s_status[k] = super::resolve::RESOLVED;
    }

    /// Slot 63 of the r node `r` (`move_dependent(U)`) in the partition `p`. O(r) in the hren list, plus a
    /// `resolvable` call.
    ///
    /// `DCM2_r_node::move_dependent` (0x93dd50, also of the lock and the directed r nodes) acts only with a variable
    /// (+128, `DCM_add_vr`): slot 177 (`move_now_resolvable_to_unknown_list`) of the variable on `unknown`. A
    /// renormalise r node has no variable. `DCM2_renormalise_r_node::move_dependent` (0x943610) reads the radius
    /// freedom F of `r` (slot 163):
    ///
    /// 1. With the byte +549 of F: if F is not in `unknown` (its list +8), slot 202 of F (`move_to_unknown_list(U,
    ///    true)`).
    /// 2. Else, with n the counter +16 of the hren list, and with the manager globals byte +19: for n = 1, the r node R
    ///    of the head hren node gets `DCM2_hr_node::passify` of its radius bond and the status 11 (slot 29), then slot
    ///    177 (`move_now_resolvable_to_unknown_list`) of the owner of the list of that radius bond (`graph_node`, which
    ///    gives the node itself for a partition list), then slot 202 of F. Other n do nothing.
    /// 3. Without the byte +19: for n = 1, slot 177 of the owner of the list of the radius bond of R. For n = 0, slot
    ///    202 of F, then `DCM2_hr_node::passify` of the radius bond of `r`.
    ///
    /// The owner of the radius bond can be a position child (`split_position` moves the radius bonds of a circle), and
    /// not the geometry node of R (+240).
    pub fn r_move_dependent(&mut self, p: Id<super::Partition>, r: Id<RNode>, unknown: Id<NodeList<GNode>>) {
        if let Some(v) = self.r_nodes[r].variable {
            self.move_now_resolvable_to_unknown_list(p, v, unknown);
            return;
        }
        let Some(freedom) = self.r_radius_freedom(r) else {
            return;
        };
        let data = self.radius_freedom_data(freedom);
        if data.byte_549 {
            if self.g_nodes[freedom].links.list() != Some(unknown) {
                self.move_to_unknown_list(p, freedom, unknown);
            }
            return;
        }
        let n = data.active_count();
        let head = data.hren.first().map(|h| h.r);
        if self.globals.use_best_code {
            let (1, Some(head)) = (n, head) else {
                return;
            };
            let bond = self.r_nodes[head].bond;
            self.passify_radius_bond(bond);
            let k = super::edit::status_slot(self.globals.apply_state.0);
            self.r_nodes[head].s_status[k] = super::resolve::RESOLVED;
            let owner = self.radius_bonds[bond].g_node;
            self.move_now_resolvable_to_unknown_list(p, owner, unknown);
            self.move_to_unknown_list(p, freedom, unknown);
            return;
        }
        match (n, head) {
            (1, Some(head)) => {
                let owner = self.radius_bond_owner(head);
                self.move_now_resolvable_to_unknown_list(p, owner, unknown);
            }
            (0, _) => {
                self.move_to_unknown_list(p, freedom, unknown);
                let bond = self.r_nodes[r].bond;
                self.passify_radius_bond(bond);
            }
            _ => {}
        }
    }

    /// The renormalise r nodes of the first n hren nodes of the radius freedom `g` from the head, with n the counter
    /// +16. O(r) in the list.
    fn active_hren_r_nodes(&self, g: Id<GNode>) -> Vec<Id<RNode>> {
        let data = self.radius_freedom_data(g);
        let n = usize::try_from(data.active_count()).unwrap_or(0);
        data.hren.iter().take(n).map(|h| h.r).collect()
    }

    /// Slot 164 of a renormalise r node (`set_preview_free_flags`, 0x941470): for a radius freedom of a type that is
    /// not 10 or 11, `DCM2_radius_freedom::set_preview_free_flags` (0x941730 and its part 0x941350). O(r·b) in the
    /// hren list and the bonds of the circles.
    ///
    /// Each of the first n hren nodes (n the counter +16) gives the dword +264 of its r node. A circle whose first
    /// active bonds all go to the circle centre (`DCM2_h_node::to_circle_centre`, [`Self::to_circle_centre`]) gives
    /// 2. Else 1, and an r node with a radius freedom that is not `external` ([`Self::radius_freedom_external`]) is a
    /// candidate. With exactly one candidate, that r node gets 2.
    pub fn renormalise_set_preview_free_flags(&mut self, r: Id<RNode>) {
        let freedom = self
            .r_radius_freedom(r)
            .expect("a renormalise r node has its radius freedom (slot 163)");
        if matches!(self.radius_freedom_data(freedom).kind.0, 10 | 11) {
            return;
        }
        let mut candidates = 0;
        let mut last = None;
        for x in self.active_hren_r_nodes(freedom) {
            let circle = self.radius_bond_owner(x);
            let list = self.g_nodes[circle].bonds;
            let mut next = self.bond_lists[list].head();
            let mut i = 0;
            let mut all_to_centre = true;
            while i < self.g_nodes[circle].bond_counts.0[0] {
                let Some(h) = next else { break };
                if !self.to_circle_centre(h) {
                    all_to_centre = false;
                    break;
                }
                next = self.bonds[h].links.next();
                i += 1;
            }
            let flag = if all_to_centre {
                2
            } else {
                if !self.radius_freedom_external(freedom) {
                    candidates += 1;
                    last = Some(x);
                }
                1
            };
            if let Some(data) = self.r_nodes[x].renormalise.as_mut() {
                data.dword_264 = flag;
            }
        }
        if candidates == 1
            && let Some(x) = last
            && let Some(data) = self.r_nodes[x].renormalise.as_mut()
        {
            data.dword_264 = 2;
        }
    }

    /// Slot 165 of a renormalise r node (`reset_preview_free_flags`, 0x93f030): for a radius freedom of a type that
    /// is not 10 or 11, the dword +264 of the r node of each of the first n hren nodes (n the counter +16) becomes 0.
    /// O(r) in the hren list.
    pub fn renormalise_reset_preview_free_flags(&mut self, r: Id<RNode>) {
        let freedom = self
            .r_radius_freedom(r)
            .expect("a renormalise r node has its radius freedom (slot 163)");
        if matches!(self.radius_freedom_data(freedom).kind.0, 10 | 11) {
            return;
        }
        for x in self.active_hren_r_nodes(freedom) {
            if let Some(data) = self.r_nodes[x].renormalise.as_mut() {
                data.dword_264 = 0;
            }
        }
    }

    /// The first n radius bonds of `g` from the head (n the counter +16 at each read) have an r node of the type
    /// `kind` that is not renormalised (slot 82). O(b) in the radius bonds.
    fn has_plain_radius(&self, g: Id<GNode>, kind: ConstraintKind) -> bool {
        let Some(list) = self.g_nodes[g].radius_bonds else {
            return false;
        };
        let mut next = self.radius_bond_lists[list].head();
        let mut i = 0;
        while i < self.g_nodes[g].radius_bond_counts.0[0] {
            let Some(h) = next else { break };
            let r = self.radius_bonds[h].r_node;
            if self.r_nodes[r].kind == kind && !self.r_renormalised(r) {
                return true;
            }
            next = self.radius_bonds[h].links.next();
            i += 1;
        }
        false
    }

    /// `DCM2_radius_freedom::external()` (0x941080) of `g`: the circle of the radius freedom (+536) holds its radius
    /// from outside the split. O(b·r) in the bonds of the circle and the radius bonds of their partners.
    ///
    /// A circle with no list of radius bonds (+176) gives `false`. A fixed circle (+140 is 0) or the byte +548 gives
    /// `true`. Then an active r node of the type of the radius freedom that is not renormalised gives `true`, on the
    /// circle or on the other end of an active `EQUAL_RADIUS` (type 12) bond whose `position_only_partner` (slot 59)
    /// is the circle. Else `false`.
    #[must_use]
    pub fn radius_freedom_external(&self, g: Id<GNode>) -> bool {
        let data = self.radius_freedom_data(g);
        let (circle, kind) = (data.circle, data.kind);
        if self.g_nodes[circle].radius_bonds.is_none() {
            return false;
        }
        if self.g_nodes[circle].fixed == super::nodes::FixedState::FIXED || data.set_list {
            return true;
        }
        if self.has_plain_radius(circle, kind) {
            return true;
        }
        let list = self.g_nodes[circle].bonds;
        let mut next = self.bond_lists[list].head();
        let mut i = 0;
        while i < self.g_nodes[circle].bond_counts.0[0] {
            let Some(h) = next else { break };
            next = self.bonds[h].links.next();
            i += 1;
            if self.d_nodes[self.bonds[h].d_node].kind != ConstraintKind::EQUAL_RADIUS {
                continue;
            }
            let other = self.bond_partner_g(h);
            if self.position_only_partner(other) == Some(circle) && self.has_plain_radius(other, kind) {
                return true;
            }
        }
        false
    }

    /// `DCM2_g_node::radius_freedom(g_new, r_list, type)` (0x600210) of the circle `g`: the radius freedom of the
    /// radius of the type `kind`. O(b) in the radius bonds of `g`.
    ///
    /// 1. A fixed radius circle (type 12) gives `None`.
    /// 2. The walk over the first n radius bonds (+176) from the head, with n the counter +16 at each read: the first
    ///    r node of the type `kind` that is renormalised (slot 82) gives its radius freedom (slot 163), after
    ///    [`Self::adding_radii`].
    /// 3. Else a new radius freedom in `g_new` ([`Self::new_radius_freedom`]) and a new renormalise r node of `g` in
    ///    `r_list` ([`Self::new_renormalise_r_node`]). The argument a6 of the constructor is `false`: the list of the
    ///    node of the port has no set (slots 10 and 7 of the list).
    pub(super) fn split_radius_freedom(
        &mut self,
        g: Id<GNode>,
        g_new: Id<NodeList<GNode>>,
        r_list: Id<NodeList<RNode>>,
        kind: ConstraintKind,
    ) -> Option<Id<GNode>> {
        if self.geometry(g).kind == GeometryKind::FIXED_RADIUS_CIRCLE {
            return None;
        }
        if let Some(list) = self.g_nodes[g].radius_bonds {
            let mut next = self.radius_bond_lists[list].head();
            let mut i = 0;
            while i < self.g_nodes[g].radius_bond_counts.0[0] {
                let Some(h) = next else { break };
                let r = self.radius_bonds[h].r_node;
                if self.r_nodes[r].kind == kind && self.r_renormalised(r) {
                    let freedom = self
                        .r_radius_freedom(r)
                        .expect("a renormalise r node has its radius freedom (slot 163)");
                    self.adding_radii(freedom);
                    return Some(freedom);
                }
                next = self.radius_bonds[h].links.next();
                i += 1;
            }
        }
        let freedom = self.new_radius_freedom(g, g_new, kind, false);
        self.new_renormalise_r_node(g, freedom, r_list);
        Some(freedom)
    }

    /// `DCM2_radius_freedom::adding_radii()` (0x941a40): with the manager globals byte +19 and one hren node, slot 20
    /// of the radius freedom and `DCM2_ap_node::activate` of the radius bond of the head. Without the byte, nothing.
    /// O(1).
    ///
    /// # Panics
    ///
    /// With the manager globals byte +19 (the move of slot 20, task B.5).
    fn adding_radii(&mut self, g: Id<GNode>) {
        if self.globals.use_best_code && self.radius_freedom_data(g).hren.len() == 1 {
            not_ported(
                "DCM2_radius_freedom::adding_radii with the manager globals byte +19",
                0x94_1a40,
            );
        }
    }

    /// The constructor `DCM2_radius_freedom(circle, g_new, global, manager, type, a6)` (0x940fb0): a g node of the
    /// type `NOT_GEOMETRY` at the head of `g_new`, with no creation number. O(1).
    ///
    /// 1. The g node constructor (0x5e4ee0) with no geometry and the arguments a6 thru a11 at 0: a
    ///    `DCM2_geometry_base` of the type `NOT_GEOMETRY`, the split parent data, and the node data.
    /// 2. +536 = `circle`, +544 = `kind`, the word +548 = `a6` (thus the byte +549 is 0), and a new empty hren list
    ///    at +528.
    /// 3. `DCM2_g_node::set_status(UNRESOLVED, false)` (0x930f20) and `copy_status_to_computing_slots` (0x9d6590):
    ///    the three status slots get the status 1.
    /// 4. The dword +160 and the 16 bytes +144 thru +159 get −1: the identity class and the four equivalence classes.
    fn new_radius_freedom(
        &mut self,
        circle: Id<GNode>,
        g_new: Id<NodeList<GNode>>,
        kind: ConstraintKind,
        set_list: bool,
    ) -> Id<GNode> {
        let geometry = Geometry::new(GeometryKind::NOT_GEOMETRY, AppPtr::NULL, false);
        let bonds = self.bond_lists.insert(NodeList::new());
        let g = self.insert_g_node(geometry, bonds);
        move_to_list(&mut self.g_nodes, &mut self.g_lists, g, Some(g_new), None);
        let node = &mut self.g_nodes[g];
        node.radius_freedom = Some(Box::new(RadiusFreedomData {
            hren: Vec::new(),
            circle,
            kind,
            set_list,
            byte_549: false,
        }));
        node.s_status = [UNRESOLVED; 3];
        node.identity_class = -1;
        node.classes = [-1; 4];
        g
    }

    /// The constructor `DCM2_renormalise_r_node(g, freedom, list)` (0x940a80), `DCM2_v_node::make_readout`
    /// (0xb853f0, a direct call that is empty), and slot 51 (`DCM2_r_node::initialise(false, true, false)`,
    /// 0x943780). Return the r node. O(1).
    ///
    /// 1. The r node of the type +544 of `freedom` on `g`, at the head of `list`, with no application pointer and no
    ///    dimension: the body of the plain r node constructor (0x9401d0), with its radius bond at the head of the
    ///    list +176 of `g` ([`Self::insert_r_node`]). `set_dimension_properties` (0x93f150) of a RADIUS with no
    ///    variable sets the bit 0x10000000 of the dimension data +120, as the plain constructor does.
    /// 2. A `DCM2_hren_node` at the head of the hren list of `freedom`, with the dword +52 at 0. The dword +264 is 0.
    /// 3. Slot 51: the status steps of `DCM2_v_node::initialise` ([`Self::initialise_r_node`]). The radius bond is
    ///    active from its constructor, thus `DCM2_r_node::activate(true)` changes nothing.
    ///
    /// The type node of `update_type_classes(true)` (0x940350) has no state in the port, as for
    /// [`Self::set_drag_radius`].
    pub(super) fn new_renormalise_r_node(
        &mut self,
        g: Id<GNode>,
        freedom: Id<GNode>,
        list: Id<NodeList<RNode>>,
    ) -> Id<RNode> {
        let kind = self.radius_freedom_data(freedom).kind;
        let r = self.insert_r_node(list, AppPtr::NULL, g, kind, None);
        self.r_nodes[r].renormalise = Some(Renormalise { freedom, dword_264: 0 });
        if let Some(data) = self.g_nodes[freedom].radius_freedom.as_deref_mut() {
            data.hren.insert(0, Hren { r, passive: false });
        }
        self.initialise_r_node(r);
        r
    }

    /// `DCM2_g_node::check_identical_circle_radii(flag, from)` (0x5fca60) of `g`, the circle part of
    /// `check_split_equivalents` (0x5ff0b0) for the types 0, 2, and 12. O(n·b) in the class of `g`.
    ///
    /// The walk gives the flag of the call to each node of the splitting equivalence class of `g`. A circle (type 2 or
    /// 12) that the walk did not reach through an identity d node (bit 0 of +296 of `from`) gets its identicals
    /// (`stack_identicals`, 0x606310: the active identity bonds). Two identicals or more give
    /// [`Self::erase_unnecessary_radii`]. Then the walk reads the first n bonds from the head, with n the active
    /// count at each read, except the bond of `from`: a splitting equivalence gives the walk of its other end.
    pub(super) fn check_identical_circle_radii(&mut self, g: Id<GNode>) {
        let mut flagged = Vec::new();
        self.check_identical_circle_radii_from(g, None, &mut flagged);
    }

    /// The recursion of [`Self::check_identical_circle_radii`]. O(n·b) in the class.
    fn check_identical_circle_radii_from(
        &mut self,
        g: Id<GNode>,
        from: Option<Id<super::nodes::DNode>>,
        flagged: &mut Vec<Id<GNode>>,
    ) {
        if flagged.contains(&g) {
            return;
        }
        flagged.push(g);
        let circle = matches!(self.geometry(g).kind.0, 2 | 12);
        let identity = from.is_some_and(|d| self.d_nodes[d].flags & 1 != 0);
        if circle && !identity {
            let identicals = self.stack_identicals(g);
            if identicals.len() > 1 {
                self.erase_unnecessary_radii(&identicals);
            }
        }
        let mut next = self.bond_lists[self.g_nodes[g].bonds].head();
        let mut i = 0;
        while i < self.g_nodes[g].bond_counts.0[0] {
            let Some(h) = next else { break };
            next = self.bonds[h].links.next();
            let d = self.bonds[h].d_node;
            if Some(d) != from && self.splitting_equivalence(d) {
                let other = self.bond_partner_g(h);
                self.check_identical_circle_radii_from(other, Some(d), flagged);
            }
            i += 1;
        }
    }

    /// The first r node of the type 3 (`RADIUS`) that is renormalised (slot 82), in the first n radius bonds of `g`
    /// from the head (n is the counter +16 at each read). O(b) in the radius bonds.
    fn first_renormalised_radius(&self, g: Id<GNode>) -> Option<Id<RNode>> {
        let list = self.g_nodes[g].radius_bonds?;
        let mut next = self.radius_bond_lists[list].head();
        let mut i = 0;
        while i < self.g_nodes[g].radius_bond_counts.0[0] {
            let h = next?;
            let r = self.radius_bonds[h].r_node;
            if self.r_nodes[r].kind == ConstraintKind::RADIUS && self.r_renormalised(r) {
                return Some(r);
            }
            next = self.radius_bonds[h].links.next();
            i += 1;
        }
        None
    }

    /// `erase_unnecessary_radii(stack)` (0x5e0e00) of the identical circles `identicals` (in the push sequence, the
    /// bottom first). O(n·b) in the circles and their radius bonds.
    ///
    /// The two walks read the stack from its top. The first walk selects the kept circle: the first circle with a
    /// renormalised RADIUS ([`Self::first_renormalised_radius`]), or a later such circle whose circle has two active
    /// radius bonds or more, or whose radius freedom has more than two hren nodes. The second walk erases the
    /// renormalised RADIUS of each other circle that has one active radius bond or less
    /// ([`Self::renormalise_remove_and_erase`]).
    fn erase_unnecessary_radii(&mut self, identicals: &[Id<GNode>]) {
        let mut kept = None;
        for &c in identicals.iter().rev() {
            let Some(r) = self.first_renormalised_radius(c) else {
                continue;
            };
            if kept.is_none() {
                kept = Some(c);
            }
            // The g node of the list of the radius bond (`*(*(r +120) +8) +24`), not the node +240.
            let circle = self.radius_bond_owner(r);
            let freedom = self
                .r_radius_freedom(r)
                .expect("a renormalise r node has its radius freedom (slot 163)");
            if self.g_nodes[circle].radius_bond_counts.0[0] > 1 || self.radius_freedom_data(freedom).n_total_radii() > 2
            {
                kept = Some(c);
            }
        }
        for &c in identicals.iter().rev() {
            if Some(c) == kept {
                continue;
            }
            let Some(r) = self.first_renormalised_radius(c) else {
                continue;
            };
            let circle = self.radius_bond_owner(r);
            if self.g_nodes[circle].radius_bond_counts.0[0] <= 1 {
                self.renormalise_remove_and_erase(r);
            }
        }
    }

    /// `DCM2_renormalise_r_node::remove_and_erase()` (0x943f10) of `r`: with two hren nodes, slot 21 of the radius
    /// freedom ([`Self::erase_radius_freedom`]). Else slot 21 of `r` ([`Self::erase_renormalise_r_node`]). O(r).
    pub fn renormalise_remove_and_erase(&mut self, r: Id<RNode>) {
        let freedom = self
            .r_radius_freedom(r)
            .expect("a renormalise r node has its radius freedom (slot 163)");
        if self.radius_freedom_data(freedom).n_total_radii() == 2 {
            self.erase_radius_freedom(freedom);
        } else {
            self.erase_renormalise_r_node(r);
        }
    }

    /// `DCM2_radius_freedom::erase()` (slot 21, 0x943d60) of `g`: slot 21 of the r node of the head of the hren list
    /// until the list is empty, then the erase of the list and `DCM2_g_node::erase` (0x5fb5b0) of `g`. O(r).
    pub fn erase_radius_freedom(&mut self, g: Id<GNode>) {
        while let Some(&Hren { r, .. }) = self.radius_freedom_data(g).hren.first() {
            self.erase_renormalise_r_node(r);
        }
        self.erase_plain_g_node(g);
    }

    /// `DCM2_renormalise_r_node::erase()` (slot 21, 0x9439f0) of `r`: slot 21 of its hren node
    /// (`DCM2_ap_node::erase`, 0x61e1e0: the counters of the hren list and the node leave the list), then
    /// `DCM2_r_node::erase` (0x9437e0, `erase_r_node`). The r node is not in the radius list (+160), thus no
    /// `erased_node` callback occurs. O(r).
    pub fn erase_renormalise_r_node(&mut self, r: Id<RNode>) {
        let freedom = self
            .r_radius_freedom(r)
            .expect("a renormalise r node has its radius freedom (slot 163)");
        if let Some(data) = self.g_nodes[freedom].radius_freedom.as_deref_mut() {
            data.hren.retain(|h| h.r != r);
        }
        self.erase_r_node(r);
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;

    use super::*;
    use crate::model::list::nodes_of;
    use crate::system::split::SplitFlags;
    use crate::system::test_app::{Shape, TestApp};

    /// Two free circles: the circle 1 at (0, 0) with the radius 1, and the circle 2 at (3, 0) with the radius 2, after
    /// `prepare_for_resolve`. Also a new list "g_new" of the main partition.
    fn two_circles() -> (System<TestApp>, [Id<GNode>; 2], Id<NodeList<GNode>>) {
        let mut app = TestApp::default();
        app.shapes
            .extend([(1, Shape::Circle([0.0, 0.0], 1.0)), (2, Shape::Circle([3.0, 0.0], 2.0))]);
        let mut s = System::new(app, 1.0e-8, 1000.0);
        let c = [1, 2].map(|a| s.add_g(AppPtr::from_addr(a)).expect("a circle"));
        let main = s.main;
        assert!(s.prepare(main, 6, false));
        assert!(s.prepare_for_resolve(main, &[]));
        let g_new = s.g_lists.insert(NodeList::new());
        s.owner.insert(g_new, main);
        (s, c, g_new)
    }

    #[test]
    fn the_split_of_a_circle_gives_a_radius_freedom_with_the_child_at_the_head() {
        let (mut s, [c, _], g_new) = two_circles();
        let main = s.main;
        let child = s.split_all_equivalent(main, c, g_new, &mut SplitFlags::default());
        let nodes = nodes_of(&s.g_nodes, &s.g_lists, g_new);
        // The constructor of the radius freedom puts it at the head of g_new, after the child.
        assert_eq!(nodes.len(), 2);
        let (freedom, second) = (nodes[0], nodes[1]);
        assert_eq!(second, child);
        assert!(s.is_radius_freedom(freedom) && !s.is_radius_freedom(child));
        let data = s.radius_freedom_data(freedom).clone();
        assert_eq!(
            (data.circle, data.kind, data.set_list, data.byte_549),
            (c, ConstraintKind::RADIUS, false, false)
        );
        let [head, tail] = [data.hren[0].r, data.hren[1].r];
        assert_eq!((s.r_nodes[head].g_node, s.r_nodes[tail].g_node), (child, c));
        assert_eq!(data.active_count(), 2);
        for (g, r) in [(child, head), (c, tail)] {
            assert!(s.r_renormalised(r) && s.r_radius_freedom(r) == Some(freedom));
            assert_eq!(s.g_nodes[g].radius_bond_counts.0, [1, 1]);
            assert!(s.r_system(r));
        }
        // The constructor writes the status 1 and the classes −1.
        assert_eq!(s.s_status(freedom), UNRESOLVED);
        assert_eq!(
            (s.g_nodes[freedom].identity_class, s.g_nodes[freedom].classes),
            (-1, [-1; 4])
        );
        // The status 1 selects the head as the defining r node, and slot 160 of an r node reads the tail.
        assert_eq!(s.radius_freedom_defining(freedom), head);
        assert!(s.r_defining(tail) && !s.r_defining(head));
        // A second split of the circle finds the renormalise r node and gives the same radius freedom.
        let list = s.system_radius_list(main);
        assert_eq!(
            s.split_radius_freedom(c, g_new, list, ConstraintKind::RADIUS),
            Some(freedom)
        );
        assert_eq!(s.radius_freedom_data(freedom).hren.len(), 2);
    }

    #[test]
    fn the_radius_freedom_resolves_when_its_two_r_nodes_resolve() {
        let (mut s, [c, _], g_new) = two_circles();
        let main = s.main;
        let child = s.split_all_equivalent(main, c, g_new, &mut SplitFlags::default());
        let freedom = nodes_of(&s.g_nodes, &s.g_lists, g_new)[0];
        let rows = |s: &System<TestApp>, g: Id<GNode>| s.n_internal_constraints(g);
        // Two active hren nodes: each r node has one row, and the radius freedom is not resolvable.
        assert_eq!((rows(&s, c), rows(&s, child)), (1, 1));
        assert_eq!(s.radius_freedom_mark_resolved(freedom), 0);
        assert_eq!(s.g_nodes[freedom].resolvable_type, 0);
        let unknown = s.partitions[main].unknown;
        assert!(!s.radius_freedom_resolve(main, freedom, unknown));
        // Slot 157 of the r node of the child passifies its hren node: it goes to the tail.
        let head = s.radius_freedom_data(freedom).hren[0].r;
        s.renormalise_resolve(head);
        let data = s.radius_freedom_data(freedom).clone();
        assert_eq!(
            (data.hren[1].r, data.hren[1].passive, data.active_count()),
            (head, true, 1)
        );
        assert_eq!(s.r_nodes[head].s_status[0], super::super::resolve::RESOLVED);
        // A passive hren node with an active radius bond has one row, and the other r node has 0 rows now.
        assert_eq!((rows(&s, child), rows(&s, c)), (1, 0));
        assert_eq!(s.radius_freedom_mark_resolved(freedom), 0);
        s.renormalise_resolve(data.hren[0].r);
        assert_eq!(s.radius_freedom_mark_resolved(freedom), 6);
        assert_eq!(s.g_nodes[freedom].resolvable_type, 4);
        assert!(s.radius_freedom_resolve(main, freedom, unknown));
        assert_eq!(s.s_status(freedom), super::super::resolve::RESOLVED);
        // The compute takes the t status of the circle of the defining r node, and slot 186 writes the status 13.
        assert!(s.radius_freedom_compute(freedom));
        assert_eq!(s.s_status(freedom), UNDER_DEF);
    }

    #[test]
    fn the_numerical_resolve_of_a_subdiagram_without_the_parent_passifies_the_hren_node() {
        use crate::numeric::subdiagram::{NumericG, NumericV, Subdiagram};
        let (mut s, [c, _], g_new) = two_circles();
        let main = s.main;
        let child = s.split_all_equivalent(main, c, g_new, &mut SplitFlags::default());
        let freedom = nodes_of(&s.g_nodes, &s.g_lists, g_new)[0];
        let [head, tail] = {
            let data = s.radius_freedom_data(freedom);
            [data.hren[0].r, data.hren[1].r]
        };
        // A subdiagram with the child only, as in seek_numerical of the CAD model 1567: the hren node of the child
        // goes to the tail, and the r node gets the status 11.
        let mut sub = Subdiagram::new(child, false);
        sub.g.push(NumericG::new(child));
        sub.v.push(NumericV::new(crate::system::nodes::VNode::R(head)));
        s.renormalise_numerical_resolve(head, super::super::resolve::RESOLVED, &sub);
        let data = s.radius_freedom_data(freedom).clone();
        assert_eq!(
            (data.hren[0].r, data.hren[1].r, data.hren[1].passive, data.byte_549),
            (tail, head, true, false)
        );
        assert_eq!(s.r_nodes[head].s_status[0], super::super::resolve::RESOLVED);
        // A subdiagram with the two circles sets the byte +549, and the passive node stays passive.
        sub.g.push(NumericG::new(c));
        s.radius_freedom_radius_resolved(freedom, tail, Some(&sub));
        let data = s.radius_freedom_data(freedom).clone();
        assert!(data.byte_549 && data.hren[1].passive && !data.hren[0].passive);
        // No subdiagram: the passify of the hren node of the r node.
        s.radius_freedom_radius_resolved(freedom, tail, None);
        assert_eq!(s.radius_freedom_data(freedom).active_count(), 0);
    }

    /// The radius walk of `equivalence_path_between` (0xab2bc0) with the bond type 4: the radius bond of the circle
    /// goes through the hren ring of its radius freedom to the child. An owner with no record does not count, and the
    /// byte +374 stops the walk.
    #[test]
    fn the_radius_walk_goes_through_the_hren_ring_of_the_radius_freedom() {
        use crate::numeric::subdiagram::{NumericG, Subdiagram};
        const RADIUS_BOND: i32 = 4;
        let (mut s, [c, other], g_new) = two_circles();
        let main = s.main;
        let child = s.split_all_equivalent(main, c, g_new, &mut SplitFlags::default());
        let mut sub = Subdiagram::new(c, false);
        sub.g.extend([NumericG::new(c), NumericG::new(child)]);
        assert!(s.equivalence_path_between(&sub, c, child, RADIUS_BOND));
        assert!(s.equivalence_path_between(&sub, child, c, RADIUS_BOND));
        // The circle 2 has no radius freedom, and the bond type 1 has no radius walk.
        assert!(!s.equivalence_path_between(&sub, other, c, RADIUS_BOND));
        assert!(!s.equivalence_path_between(&sub, c, child, 1));
        sub.params_374 = true;
        assert!(!s.equivalence_path_between(&sub, c, child, RADIUS_BOND));
        sub.params_374 = false;
        sub.g.truncate(1);
        assert!(!s.equivalence_path_between(&sub, c, child, RADIUS_BOND));
    }

    #[test]
    fn the_preview_free_flags_select_the_one_circle_with_a_bond_that_is_not_to_the_centre() {
        let (mut s, [c, other], g_new) = two_circles();
        let main = s.main;
        let child = s.split_all_equivalent(main, c, g_new, &mut SplitFlags::default());
        let freedom = nodes_of(&s.g_nodes, &s.g_lists, g_new)[0];
        let [head, tail] = {
            let data = s.radius_freedom_data(freedom);
            [data.hren[0].r, data.hren[1].r]
        };
        let flag = |s: &System<TestApp>, r: Id<RNode>| s.r_nodes[r].renormalise.map(|x| x.dword_264);
        // No bond: each circle has only bonds to its centre, thus the flag 2.
        s.renormalise_set_preview_free_flags(head);
        assert_eq!((flag(&s, head), flag(&s, tail)), (Some(2), Some(2)));
        assert!(!s.radius_freedom_external(freedom));
        // A TANGENT on the child is not to its centre: the child is the one candidate, thus again 2. The parent
        // keeps 2.
        let list = s.partitions[main].system_dimensions;
        s.make_unpruned_constraint(child, other, ConstraintKind::TANGENT, list);
        s.renormalise_set_preview_free_flags(tail);
        assert_eq!((flag(&s, head), flag(&s, tail)), (Some(2), Some(2)));
        // A TANGENT on the parent too: two candidates with the flag 1.
        s.make_unpruned_constraint(c, other, ConstraintKind::TANGENT, list);
        s.renormalise_set_preview_free_flags(tail);
        assert_eq!((flag(&s, head), flag(&s, tail)), (Some(1), Some(1)));
        assert_eq!((s.r_n_constraints(head), s.r_n_constraints(tail)), (1, 1));
        s.renormalise_reset_preview_free_flags(head);
        assert_eq!((flag(&s, head), flag(&s, tail)), (Some(0), Some(0)));
        // A fixed circle of the radius freedom is external: no candidate, the flag 1 stays.
        s.g_nodes[c].fixed = crate::system::nodes::FixedState::FIXED;
        assert!(s.radius_freedom_external(freedom));
        s.renormalise_set_preview_free_flags(tail);
        assert_eq!((flag(&s, head), flag(&s, tail)), (Some(1), Some(1)));
    }

    #[test]
    fn the_identical_circles_keep_one_radius_freedom() {
        let (mut s, [c1, c2], g_new) = two_circles();
        let main = s.main;
        let list = s.partitions[main].system_dimensions;
        let identity = s.make_unpruned_constraint(c1, c2, ConstraintKind::IDENTICAL, list);
        s.d_nodes[identity].flags |= 1;
        // The identity is a splitting equivalence (bit 0 of +296), thus the split of c1 also splits c2.
        let child1 = s.split_all_equivalent(main, c1, g_new, &mut SplitFlags::default());
        let child2 = s.split_child(c2).expect("the split of the class gives c2 a child");
        let freedoms: Vec<_> = nodes_of(&s.g_nodes, &s.g_lists, g_new)
            .into_iter()
            .filter(|&g| s.is_radius_freedom(g))
            .collect();
        assert_eq!(freedoms.len(), 2);
        // The walk from c1: the identicals c1 and c2. The kept circle is the first with a renormalised RADIUS from the
        // top of the stack (c2). Thus the radius freedom of c1 goes, with the r nodes of c1 and of its child.
        s.check_identical_circle_radii(c1);
        let remaining: Vec<_> = freedoms.iter().copied().filter(|&g| s.g_nodes.contains(g)).collect();
        assert_eq!(remaining.len(), 1);
        assert_eq!(s.radius_freedom_data(remaining[0]).circle, c2);
        for (g, n) in [(c1, 0), (child1, 0), (c2, 1), (child2, 1)] {
            assert_eq!(s.g_nodes[g].radius_bond_counts.0, [n, n], "the radius bonds of {g:?}");
        }
        // The erase of the remaining radius freedom erases its two r nodes.
        s.erase_radius_freedom(remaining[0]);
        assert!(!s.g_nodes.contains(remaining[0]));
        assert_eq!(s.g_nodes[c2].radius_bond_counts.0, [0, 0]);
        assert!(s.r_nodes.iter().all(|(_, r)| r.renormalise.is_none()));
    }
}
