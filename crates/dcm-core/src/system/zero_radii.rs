//! The rule `DCM2_imply_zero_radii` (0xa1ef80, decompiled line 1488 of `prune_overconstrained`) with
//! `add_zero_radius_constraint` (0xa1eda0).
//!
//! The rule walks the circle classes of the active types tables. A circle whose centre is on the circle itself, or
//! on a curve to which the circle is TANGENT, can only have the radius 0. The rule then adds a rigid radius 0 to the
//! circle. A circle with a fixed radius that is less than the linear resolution gets a concentric point.

use dcm_frustum::app::Application;
use dcm_types::AppPtr;

use super::nodes::{DNode, GNode, RNode, VNode};
use super::type_classes::internal_freedom::RADIUS;
use super::type_classes::{FcState, GComp, InternalFreedom, TypeClass};
use super::{Partition, System};
use crate::branch::jbe;
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::{NodeList, nodes_of};
use crate::model::view::{ViewModelMode, view_state};

/// The index of the types table of the circles (the mask 514, the table at +40 of the types tables)
const CIRCLE_TABLE: usize = 3;
/// The rigidity `DCM_DIMENSION_RIGID` of the `DCM2_dimension` (+24) of `add_zero_radius_constraint`
const RIGID: i32 = 1;
/// The dimension types whose r node gives the internal freedom index 1 (`DCM2_r_node::internal_freedom_index`,
/// 0x940720): the bits 11, 29, 57, and 59 of the mask 0xA00000020000800
const SECOND_FREEDOM_TYPES: u64 = 0x0A00_0000_2000_0800;

/// The members of a `DCM2_constraint_loop` ("DCM2_imply_zero_radii") of `DCM2_imply_zero_radii`, in the
/// sequence of the calls: the d nodes of `add`, the radius 1 r node of a circle that does not allow the radius 0, the
/// d nodes of `add_path`, and the new radius 0 r node (`add_implied`, 0x317e60). The constructor (0x316480) puts the
/// loop into the loop list of the partition (+256), and `clean_up_nodes` (0x640850) empties the list.
pub type ZeroRadiusLoop = Vec<VNode>;

/// `DCM2_r_node::internal_freedom_index()` (0x940720) of an r node of the type `kind`: 1 for the bits 11, 29,
/// 57, and 59 of the mask 0xA00000020000800, else 0. A type more than 59 gives 0. O(1).
#[must_use]
pub fn r_internal_freedom_index(kind: ConstraintKind) -> i32 {
    match u32::try_from(kind.0) {
        Ok(t @ 0..=59) => i32::from(SECOND_FREEDOM_TYPES >> t & 1 != 0),
        _ => 0,
    }
}

impl<F: Application> System<F> {
    /// `DCM2_imply_zero_radii(system)` (0xa1ef80). The result is `true` if the rule adds a radius 0 to a circle.
    /// O(c·b) for c circle classes with b bond items, plus the makes.
    ///
    /// With `use_type_classes` (the manager globals byte +16, option 1038100, or option 10510 more than 0), the rule
    /// walks the classes of the circle table (+40) of the active types tables from the head. It reads the next class
    /// from the list after each class, because a make can change the list. A class with no member or with a
    /// contradiction does not change. P is the position class of the first member (`DCM2_g_node::point_class`).
    ///
    /// 1. Slot 32 of P (`coincident(C, false, null, &h)`, [`Self::coincident_bond`]): if P is COINCIDENT to the class
    ///    C, [`Self::add_zero_radius_constraint`] of the g node of the pair of h (the circle). With a new r node, the
    ///    result is `true`, and with `collect_constraint_loops(0)` a loop gets `add(h)`, the radius 1 r node, and
    ///    `add_implied` of the new r node.
    /// 2. Else, each bond item of C from the head that is active, with a TANGENT d node, to a class X of the kind 514
    ///    (a circle) or 1025 (a line): if P is COINCIDENT to X (slot 32 gives the bond k), the same act on the g node
    ///    of the bond of the item. For a circle X, the act needs `satisfied_cached(false)` (slot 126,
    ///    [`Self::satisfied_cached`]) of the TANGENT and of the d node of k, and a radius (slot 54) of the circle that
    ///    is not more than the linear resolution. The loop gets `add` of the TANGENT, of k, and of the radius 1 r
    ///    node, `add_path` of the circle and the g node of k for the component 512, and `add_implied`.
    /// 3. Then a second walk of the circle classes: a class whose radius freedom (the internal freedom of the index 0
    ///    of the first member) is fixed (the state 3) at a value less than the linear resolution, and whose first
    ///    member has no concentric point, gets `make_concentric_point` of the first member.
    ///
    /// With types tables that are not complete (a mark of the make), the port cannot read the classes. It then runs
    /// the guard [`Self::guard_imply_zero_radii`] of the graph, and the result is `false`.
    ///
    /// # Panics
    ///
    /// For a class that a make erases, for `add_auto_paths` (0x317f60, option 1038700), for a circle with no radius
    /// freedom, and for the panics of the callees.
    pub(crate) fn imply_zero_radii(&mut self, p: Id<Partition>) -> bool {
        if !self.use_type_classes() {
            return false;
        }
        let tt = self.active_tt(p);
        if !self.type_classes.marks(p, tt).is_empty() {
            self.guard_imply_zero_radii(p);
            return false;
        }
        let mut result = false;
        let mut next = self.type_classes.classes_of(p, tt, CIRCLE_TABLE).first().copied();
        while let Some(c) = next {
            if let Some(first) = self.usable_circle_class(c) {
                let centre = self.point_class(first).unwrap_or_else(|| {
                    panic!("DCM2_imply_zero_radii (0xa1ef80): the circle {first:?} has no point class")
                });
                if let Some(h) = self.coincident_bond(centre, c, false) {
                    let circle = self.bond_partner_g(h);
                    if self.zero_radius_act(p, circle, &[self.bonds[h].d_node], None) {
                        result = true;
                    }
                } else if self.zero_radius_tangents(p, c, centre) {
                    result = true;
                }
            }
            next = self.next_circle_class(p, tt, c);
        }
        let linear = self.globals.resolutions.linear;
        let mut next = self.type_classes.classes_of(p, tt, CIRCLE_TABLE).first().copied();
        while let Some(c) = next {
            if let Some(first) = self.usable_circle_class(c) {
                let f = self.internal_freedom_of(first, RADIUS, tt).unwrap_or_else(|| {
                    panic!("DCM2_imply_zero_radii (0xa1ef80): the circle {first:?} has no radius freedom")
                });
                let value = &self.type_classes.freedoms[f].value;
                if value.state == FcState::Fixed
                    && linear > value.values[0]
                    && self.concentric_point(first, false).is_none()
                {
                    let list = self.partitions[p].system_dimensions;
                    self.make_concentric_point(first, list);
                }
            }
            next = self.next_circle_class(p, tt, c);
        }
        result
    }

    /// The first member of the circle class `c`, or `None` if the class has no member or has a contradiction
    /// (`DCM2_type_class::empty`, 0xb33f10, and `includes_contradiction`, 0xb32910). O(1).
    fn usable_circle_class(&self, c: Id<TypeClass>) -> Option<Id<GNode>> {
        let class = self.type_classes.class(c);
        if class.includes_contradiction() {
            return None;
        }
        class.members.first().copied()
    }

    /// The class after `c` in the circle table of `p` and `tt` at this time, or `None` at the end of the list. O(k)
    /// for k classes.
    ///
    /// # Panics
    ///
    /// If a make erased `c`.
    fn next_circle_class(&self, p: Id<Partition>, tt: u8, c: Id<TypeClass>) -> Option<Id<TypeClass>> {
        let classes = self.type_classes.classes_of(p, tt, CIRCLE_TABLE);
        let at = classes
            .iter()
            .position(|&x| x == c)
            .unwrap_or_else(|| panic!("DCM2_imply_zero_radii (0xa1ef80) after a make that erases its circle class"));
        classes.get(at + 1).copied()
    }

    /// The walk of the bond items of the circle class `c` in step 2 of [`Self::imply_zero_radii`], with the position
    /// class `centre`. The result is `true` if an act adds a radius 0. O(b) for b items, plus the acts.
    ///
    /// The walk reads the next item from the list at this time, because an act can add items.
    ///
    /// # Panics
    ///
    /// If an act erases the item of the walk, and for the panics of the act.
    fn zero_radius_tangents(&mut self, p: Id<Partition>, c: Id<TypeClass>, centre: Id<TypeClass>) -> bool {
        let linear = self.globals.resolutions.linear;
        let mut result = false;
        let mut next = self.type_classes.class(c).items.first().copied();
        while let Some(t) = next {
            let item = self.type_classes.item(t).expect("an item of a class exists").clone();
            let other = item.partner.and_then(|o| self.type_classes.item(o)).map(|o| o.class);
            let tangent = self.bonds[item.bond].d_node;
            let candidate = other.filter(|&x| {
                let kind = self.type_classes.class(x).kind();
                !item.passive
                    && (kind == GComp::CIRCLE || kind == GComp::LINE)
                    && self.d_nodes[tangent].kind == ConstraintKind::TANGENT
            });
            if let Some(x) = candidate
                && let Some(k) = self.coincident_bond(centre, x, false)
            {
                let circle = self.bonds[item.bond].g_node;
                let acts = self.type_classes.class(x).kind() != GComp::CIRCLE || {
                    let coincident = self.bonds[k].d_node;
                    self.satisfied_cached(tangent) && self.satisfied_cached(coincident) && {
                        let view = self.bond_globals().view;
                        jbe(self.bond_geometry(circle).radius(&view), linear)
                    }
                };
                if acts {
                    let members = [tangent, self.bonds[k].d_node];
                    if self.zero_radius_act(p, circle, &members, Some((circle, self.bonds[k].g_node))) {
                        result = true;
                    }
                }
            }
            let items = &self.type_classes.class(c).items;
            let at = items
                .iter()
                .position(|&x| x == t)
                .unwrap_or_else(|| panic!("DCM2_imply_zero_radii (0xa1ef80) after a make that erases its bond item"));
            next = items.get(at + 1).copied();
        }
        result
    }

    /// One act of [`Self::imply_zero_radii`]: [`Self::add_zero_radius_constraint`] of `circle`, then the loop of the
    /// act with `collect_constraint_loops(0)`. The loop gets `add` of each d node of `added`, `add` of the radius 1 r
    /// node, `add_path` of the two g nodes of `path` for the component 512, and `add_implied` of the radius 0 r node.
    /// The result is `true` if the act makes an r node. O(n + b) for the path.
    ///
    /// # Panics
    ///
    /// For `add_auto_paths` (0x317f60, `collect_constraint_loops(2)`): task K.5. And for the panics of
    /// [`Self::add_zero_radius_constraint`].
    fn zero_radius_act(
        &mut self,
        p: Id<Partition>,
        circle: Id<GNode>,
        added: &[Id<DNode>],
        path: Option<(Id<GNode>, Id<GNode>)>,
    ) -> bool {
        let Some((zero, one)) = self.add_zero_radius_constraint(p, circle) else {
            return false;
        };
        if self.collect_constraint_loops(p, 0) {
            let mut members: ZeroRadiusLoop = added.iter().map(|&d| VNode::D(d)).collect();
            members.extend(one.map(VNode::R));
            if let Some((from, to)) = path {
                members.extend(
                    self.equivalence_path(from, to, GComp::POSITION)
                        .into_iter()
                        .map(VNode::D),
                );
            }
            members.push(VNode::R(zero));
            assert!(
                !self.collect_constraint_loops(p, 2),
                "add_auto_paths (0x317f60) of the loop of DCM2_imply_zero_radii (0xa1ef80) comes with task K.5"
            );
            self.partitions[p].plan.zero_radius_loops.push(members);
        }
        true
    }

    /// `add_zero_radius_constraint(circle, system radius list, system_dimension_list, &one)` (0xa1eda0). The result
    /// is the new radius 0 r node and the radius 1 r node `one`, or `None`. O(m·r) for m members of the radius
    /// freedom with r radius bonds, plus the make.
    ///
    /// 1. The radius freedom of `circle` (the internal freedom of the index 0) that is `directly_fixed`
    ///    ([`Self::freedom_directly_fixed`]) or contradicted (the state 5) gives `None`.
    /// 2. A new `DCM2_dimension(RADIUS, 0.0, DCM_DIMENSION_RIGID)` and its r node at the head of the system radius
    ///    list (+152), then `make_readout` (0xb853f0, empty) and slot 51 ([`Self::initialise_new_r_node`]).
    /// 3. If the geometry does not allow the radius 0 (slot 59, [`Self::allow_zero_radius`]): a second r node of the
    ///    same kind with the value 1.0 is `one`.
    /// 4. Else, the concentric point C of `circle` (`concentric_point(false)`) that is not COINCIDENT to `circle`
    ///    (`all_coincident_to`) gets `make_constraint(circle, C, COINCIDENT, system_dimension_list)`, with slot 210
    ///    (`update_type_classes`).
    ///
    /// # Panics
    ///
    /// For a circle with no radius freedom, and for the panics of the callees.
    fn add_zero_radius_constraint(
        &mut self,
        p: Id<Partition>,
        circle: Id<GNode>,
    ) -> Option<(Id<RNode>, Option<Id<RNode>>)> {
        let tt = self.active_tt(p);
        let f = self.internal_freedom_of(circle, RADIUS, tt).unwrap_or_else(|| {
            panic!("add_zero_radius_constraint (0xa1eda0): the circle {circle:?} has no radius freedom")
        });
        if self.freedom_directly_fixed(f) || self.type_classes.freedoms[f].value.state == FcState::Contradicted {
            return None;
        }
        let list = self.system_radius_list(p);
        let zero = self.new_rigid_radius(list, circle, 0.0);
        if !self.allow_zero_radius(circle) {
            let one = self.new_rigid_radius(list, circle, 1.0);
            return Some((zero, Some(one)));
        }
        if let Some(centre) = self.concentric_point(circle, false)
            && !self.all_coincident_to(centre, circle)
        {
            let system = self.partitions[p].system_dimensions;
            let d = self.make_unpruned_constraint(circle, centre, ConstraintKind::COINCIDENT, system);
            self.update_type_classes_of_new_d(p, d);
            self.prune_new_identity(circle, centre, d);
        }
        Some((zero, None))
    }

    /// A new rigid RADIUS r node of the internal value `value` on `circle` at the head of `list`, with
    /// `make_readout` (empty) and slot 51 (`initialise(false, true, false)`). O(1) plus the type classes.
    pub(crate) fn new_rigid_radius(&mut self, list: Id<NodeList<RNode>>, circle: Id<GNode>, value: f64) -> Id<RNode> {
        let r = self.insert_r_node(list, AppPtr::NULL, circle, ConstraintKind::RADIUS, Some(value));
        self.r_nodes[r].data.rigidity = RIGID;
        self.initialise_new_r_node(r);
        r
    }

    /// Slot 51 of a new r node: `DCM2_r_node::initialise(false, true, false)` (0x943780). O(m·r) in the members of
    /// the radius freedom, as [`Self::add_to_internal_freedom`].
    ///
    /// 1. `DCM2_v_node::initialise` (0xb85c00): the status steps ([`Self::initialise_r_node`]) and slot 38
    ///    (`set_rigidity`, [`Self::set_rigidity`]), because slot 4 (`an_e_node`) and slot 70 (`actual_d_node`) of an
    ///    r node are the base functions.
    /// 2. The dword +248 = 0, and slot 52 (`activate(true)`, [`Self::activate_r_node`]).
    /// 3. `DCM2_r_node::update_type_classes(true)` (0x940350): if the g node has a type class (the class of its full
    ///    component) and the classes can change (`modify_type_classes`), the internal freedom of the type of the r
    ///    node gets `DCM2_internal_freedom::add(r)` ([`Self::add_r_node_to_internal_freedom`]). With no such internal
    ///    freedom, `verify_equal_intf_node` ([`Self::verify_equal_intf_node`]). An error marks the types tables.
    pub(crate) fn initialise_new_r_node(&mut self, r: Id<RNode>) {
        self.initialise_r_node(r);
        self.set_rigidity(VNode::R(r));
        self.activate_r_node(r);
        let g = self.r_nodes[r].g_node;
        let p = self.partition_of_r(r);
        let tt = self.active_tt(p);
        let comp = GComp::of_kind(self.geometry(g).kind);
        if self.type_classes.type_class_unchecked(g, comp, tt).is_none() || !self.modify_type_classes(p) {
            return;
        }
        let kind = self.r_nodes[r].kind.0;
        let added = match self.internal_freedom_of(g, kind, tt) {
            Some(f) => self.add_r_node_to_internal_freedom(f, r),
            None => self.verify_equal_intf_node(p, g, kind, tt).map(|_| ()),
        };
        if let Err(reason) = added {
            self.mark_type_classes_unported(p, tt, reason);
        }
    }

    /// `DCM2_internal_freedom::directly_fixed(&v, null, null)` (0x65fa00) of `f`. O(m·r) for m members with r radius
    /// bonds.
    ///
    /// Only the state 3 (fixed) can give `true`. Each member from the head that is unmovable (slot 94,
    /// `unmovable(false)`) or in a set (`my_set(true)`) gives `true`. Else each of the first (the active count +16)
    /// radius bonds of the member (+176) from the head whose r node has the type of the member (+68), no variable
    /// (+128), and the rigid bit (+232 bit 0) gives `true`.
    pub(crate) fn freedom_directly_fixed(&self, f: Id<InternalFreedom>) -> bool {
        let freedom = &self.type_classes.freedoms[f];
        if freedom.value.state != FcState::Fixed {
            return false;
        }
        freedom.members.iter().any(|m| {
            if self.unmovable(m.g) || self.my_rigid_set(m.g).is_some() {
                return true;
            }
            let Some(list) = self.g_nodes[m.g].radius_bonds else {
                return false;
            };
            let count = usize::try_from(self.g_nodes[m.g].radius_bond_counts.0[0]).unwrap_or(0);
            nodes_of(&self.radius_bonds, &self.radius_bond_lists, list)
                .into_iter()
                .take(count)
                .any(|h| {
                    let node = &self.r_nodes[self.radius_bonds[h].r_node];
                    node.kind.0 == m.dim && node.variable.is_none() && node.rigid
                })
        })
    }

    /// `satisfied_cached(false)` (slot 126) of the d node `d`. O(1).
    ///
    /// `DCM2_v_node::satisfied_cached` (0x799550): with the valid bit 2 of +232, the result is the kept bit 1
    /// ([`System::satisfied_cache`]). Else the function makes a `DCM2_temp_view_model_mode` with the mode 5 if the last
    /// command of the partition (+2800) is 0, else with the mode 6, and calls slot 107 (`satisfied(1, 0, 0)`,
    /// [`Self::d_node_satisfied_option`] with the option 1). The result goes into the cache.
    ///
    /// A star d node (`DCM2_star_d_node::satisfied_cached`, 0x799710) with no kept result gives the result of the
    /// third d node of its star (+544), and the result goes into the caches of the first two d nodes (+528 and +536).
    ///
    /// Measured with `gdb` in the CAD model 4559 (0xa1f291 in `DCM2_imply_zero_radii`): the TANGENT of two circles
    /// is not satisfied in the first `DCM_evaluate`, and the call of each later `DCM_re_evaluate` gives the kept
    /// result, although the radius of one circle is 0 after the first solve.
    pub(crate) fn satisfied_cached(&mut self, d: Id<DNode>) -> bool {
        if let Some(&kept) = self.satisfied_cache.get(&d) {
            return kept;
        }
        let Some(star) = self.star_of_d(d) else {
            return self.v_node_satisfied_cached(d);
        };
        let [first, second, third] = self.star_d_nodes(star);
        let satisfied = self.v_node_satisfied_cached(third);
        self.satisfied_cache.insert(first, satisfied);
        self.satisfied_cache.insert(second, satisfied);
        satisfied
    }

    /// `DCM2_v_node::satisfied_cached(false)` (0x799550) of the d node `d`: refer to [`Self::satisfied_cached`].
    /// O(1).
    fn v_node_satisfied_cached(&mut self, d: Id<DNode>) -> bool {
        if let Some(&kept) = self.satisfied_cache.get(&d) {
            return kept;
        }
        let p = self.partition_of_d(d);
        let mode = if self.partitions[p].last_command == 0 { 5 } else { 6 };
        let old = self.globals.apply_state;
        self.globals.apply_state = view_state(ViewModelMode(mode), old, false, 0);
        let satisfied = self.d_node_satisfied_option(d, 1);
        self.globals.apply_state = old;
        self.satisfied_cache.insert(d, satisfied);
        satisfied
    }
}

#[cfg(test)]
mod tests {
    use super::r_internal_freedom_index;
    use crate::model::kinds::{ConstraintKind, GeometryKind};
    use crate::system::pre_resolve_general::prg::tests::scenario;
    use crate::system::type_classes::FcState;
    use crate::system::type_classes::internal_freedom::RADIUS;

    #[test]
    fn the_internal_freedom_index_of_an_r_node_is_1_for_the_second_radius_types() {
        let index = |t: i32| r_internal_freedom_index(ConstraintKind(t));
        assert_eq!(index(3), 0, "a RADIUS");
        assert_eq!(index(10), 0, "a MAJOR_RADIUS");
        assert_eq!(index(11), 1, "a MINOR_RADIUS");
        assert_eq!([index(29), index(57), index(59)], [1, 1, 1]);
        assert_eq!([index(58), index(60), index(-1)], [0, 0, 0]);
    }

    #[test]
    fn a_rigid_radius_0_fixes_the_radius_freedom_and_a_second_act_does_nothing() {
        // The model of `p4_relative_transform` after the pre-resolve, with the free point 7 changed to a circle, and
        // its type classes (the status 1: the classes can change).
        let (mut s, g, ..) = scenario();
        let main = s.main;
        s.initialise_nodes(main, false);
        s.pre_resolve(main);
        s.geometry_mut(g[6]).kind = GeometryKind::CIRCLE;
        let (a1, a2) = (s.temporary_d_list(main), s.temporary_d_list(main));
        s.initialise_type_classes(main, 0, a1, a2);
        let f = s
            .internal_freedom_of(g[6], RADIUS, 0)
            .expect("the radius freedom of the circle");
        assert_eq!(s.type_classes.freedoms[f].value.state, FcState::Free);
        assert!(!s.freedom_directly_fixed(f));
        let list = s.system_radius_list(main);
        let r = s.new_rigid_radius(list, g[6], 0.0);
        assert!(s.r_nodes[r].rigid, "the rigidity 1 of a RADIUS gives the rigid bit");
        let value = &s.type_classes.freedoms[f].value;
        assert_eq!((value.state, value.values[0], value.index), (FcState::Fixed, 0.0, 0));
        assert!(s.freedom_directly_fixed(f), "the rigid r node with no variable");
        assert_eq!(s.add_zero_radius_constraint(main, g[6]), None);
        // A second rigid radius with a different value contradicts the radius freedom.
        s.new_rigid_radius(list, g[6], 1.0);
        assert_eq!(s.type_classes.freedoms[f].value.state, FcState::Contradicted);
    }
}
