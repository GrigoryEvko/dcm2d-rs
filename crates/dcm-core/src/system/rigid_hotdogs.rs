//! The rule `DCM2_prune_hotdogs` (0xa0e5c0, decompiled line 1957 of `prune_overconstrained`) with
//! `prune_rigid_hotdogs` (0xa0e100) and `stp_is_rigid` (0xa0df90).
//!
//! A "rigid hotdog" is a circle class C in a set with two line classes L1 and L2 that are TANGENT to C and to a second
//! circle class E of the same fixed radius. If two COINCIDENT pins between E and L1, L2 make the shape rigid, the rule
//! makes a constraint loop of the eight d nodes. The walk measures each TANGENT and COINCIDENT with `satisfied` (slot
//! 107), and these measures read the geometries with no cache. Thus the port runs the walk also when the rule does not
//! act.

use dcm_frustum::app::Application;

use super::nodes::DNode;
use super::type_classes::{FcState, GComp, TcItem, TypeClass};
use super::{Partition, System};
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;

/// The circle table of the types tables (+40, the index 3).
const CIRCLE_TABLE: usize = 3;

/// Stop at the part of the rule that has no port: the rule acts.
#[cold]
#[track_caller]
fn stop_at_rigid_hotdog(function: &str, address: u32) -> ! {
    panic!("{function} ({address:#x}) of DCM2_prune_hotdogs (0xa0e5c0) comes with task C.1nd")
}

impl<F: Application> System<F> {
    /// `DCM2_prune_hotdogs(system)` (0xa0e5c0): with `use_type_classes`, `prune_rigid_hotdogs` on each circle class
    /// of the active types tables of `p`, from the head. The caller does not read the result. O(c·b⁴) for c circle
    /// classes with b bond items, plus the measures.
    ///
    /// With types tables that are not complete (a mark of the make), the port cannot read the classes, and the rule
    /// does nothing.
    ///
    /// # Panics
    ///
    /// Where the rule acts (refer to [`Self::prune_rigid_hotdogs`]), and for the panics of the measures.
    pub(crate) fn prune_hotdogs(&self, p: Id<Partition>) {
        if !self.use_type_classes() {
            return;
        }
        let tt = self.active_tt(p);
        if !self.type_classes.marks(p, tt).is_empty() {
            return;
        }
        for c in self.type_classes.classes_of(p, tt, CIRCLE_TABLE) {
            self.prune_rigid_hotdogs(c);
        }
    }

    /// The d node of the item `t` if it is active (+52 is 0), with the class at its other end and the type `kind`.
    /// O(1).
    fn hotdog_item(&self, t: Id<TcItem>, kind: ConstraintKind) -> Option<(Id<DNode>, Id<TypeClass>)> {
        let item = self.type_classes.item(t)?;
        if item.passive {
            return None;
        }
        let other = self.item_partner_class(t)?;
        let d = self.bonds[item.bond].d_node;
        (self.d_nodes[d].kind == kind).then_some((d, other))
    }

    /// The active items of the class `c` with the type `kind` whose other class has the kind `other_kind`, from the
    /// head, with no measure. The caller measures each d node (slot 107 with the option 1, `satisfied(1, 0, false)`)
    /// immediately before it reads the items of the next level, as the original does. O(b).
    fn hotdog_items(
        &self,
        c: Id<TypeClass>,
        kind: ConstraintKind,
        other_kind: GComp,
    ) -> Vec<(Id<TcItem>, Id<DNode>, Id<TypeClass>)> {
        let items = self.type_classes.class(c).items.clone();
        items
            .into_iter()
            .filter_map(|t| {
                let (d, other) = self.hotdog_item(t, kind)?;
                (self.type_classes.class(other).kind() == other_kind).then_some((t, d, other))
            })
            .collect()
    }

    /// Slot 107 of `d` with the option 1 (`satisfied(1, 0, false)`). O(1) plus the measure.
    fn hotdog_satisfied(&self, d: Id<DNode>) -> bool {
        self.d_node_satisfied_option(d, 1)
    }

    /// `prune_rigid_hotdogs(C, globals)` (0xa0e100) of the circle class `c`. O(b⁴) in the bond items, plus the
    /// measures.
    ///
    /// C must have members, no contradiction, and a member in a set (`DCM2_type_class::in_set`, 0xb33ae0). Then, from
    /// the head of each list, with each d node active and satisfied:
    ///
    /// 1. Each TANGENT item of C to a line class L1.
    /// 2. Each TANGENT item of L1 to a circle class E that is not C. Slot 38 of E (`internal_fc_state(RADIUS)`,
    ///    0xb31050) must give the state 3 (fixed) with the value v, and |v − r| must be at most the linear resolution,
    ///    with r the radius (slot 54) of the circle of the bond of that item.
    /// 3. Each TANGENT item of E to a line class L2 that is not L1.
    /// 4. Each TANGENT item of L2 back to C. Then `stp_is_rigid(C, L1, E)` and `stp_is_rigid(C, L2, E)`.
    ///
    /// The other kinds of the classes are tested before the measure of the d node: the measures occur only for the
    /// items of the right kinds. The original reads the test of the kind of the other class before the type of the d
    /// node, and neither test has a side effect.
    ///
    /// # Panics
    ///
    /// If the two `stp_is_rigid` give `true`: the constraint loop of the rule has no port.
    fn prune_rigid_hotdogs(&self, c: Id<TypeClass>) {
        let class = self.type_classes.class(c);
        if class.members.is_empty() || class.includes_contradiction() {
            return;
        }
        if !class.members.iter().any(|&g| self.my_set(g).is_some()) {
            return;
        }
        let linear = self.globals.resolutions.linear;
        let view = self.bond_globals().view;
        for (_, d1, l1) in self.hotdog_items(c, ConstraintKind::TANGENT, GComp::LINE) {
            if !self.hotdog_satisfied(d1) {
                continue;
            }
            for (t, d2, e) in self.hotdog_items(l1, ConstraintKind::TANGENT, GComp::CIRCLE) {
                if e == c || !self.hotdog_satisfied(d2) {
                    continue;
                }
                let Some(f) = self.class_internal_freedom(e) else {
                    continue;
                };
                let value = &self.type_classes.freedoms[f].value;
                if value.state != FcState::Fixed {
                    continue;
                }
                let bond = self.type_classes.items[t].bond;
                let pair = self.bonds[bond]
                    .pair
                    .expect("a bond of a d node has the other bond (+64)");
                let r = self.bond_geometry(self.bonds[pair].g_node).radius(&view);
                if !crate::branch::jbe((value.values[0] - r).abs(), linear) {
                    continue;
                }
                for (_, d3, l2) in self.hotdog_items(e, ConstraintKind::TANGENT, GComp::LINE) {
                    if l2 == l1 || !self.hotdog_satisfied(d3) {
                        continue;
                    }
                    let back = self.hotdog_items(l2, ConstraintKind::TANGENT, GComp::CIRCLE);
                    for (_, d4, _) in back.into_iter().filter(|&(_, _, x)| x == c) {
                        if !self.hotdog_satisfied(d4) {
                            continue;
                        }
                        if self.stp_is_rigid(c, l1, e) && self.stp_is_rigid(c, l2, e) {
                            stop_at_rigid_hotdog("the constraint loop of prune_rigid_hotdogs", 0xa0_e100);
                        }
                    }
                }
            }
        }
    }

    /// `stp_is_rigid(C, L, E, &d1, &d2)` (0xa0df90): each active COINCIDENT item of E to a point class P (from the
    /// head) with its d node satisfied, then each active COINCIDENT item of P back to L with its d node satisfied.
    /// For such a pair, `DCM2_type_class::common_set(C, P, true, null)` decides. O(b²) in the bond items, plus the
    /// measures.
    ///
    /// # Panics
    ///
    /// At `common_set` (0xb33bd0): it has no port.
    fn stp_is_rigid(&self, c: Id<TypeClass>, l: Id<TypeClass>, e: Id<TypeClass>) -> bool {
        let _ = c;
        for (_, d1, point) in self.hotdog_items(e, ConstraintKind::COINCIDENT, GComp::POSITION) {
            if !self.hotdog_satisfied(d1) {
                continue;
            }
            let items = self.type_classes.class(point).items.clone();
            for t in items {
                let Some((d, other)) = self.hotdog_item(t, ConstraintKind::COINCIDENT) else {
                    continue;
                };
                if other == l && self.hotdog_satisfied(d) {
                    stop_at_rigid_hotdog("DCM2_type_class::common_set in stp_is_rigid", 0xa0_df90);
                }
            }
        }
        false
    }
}
