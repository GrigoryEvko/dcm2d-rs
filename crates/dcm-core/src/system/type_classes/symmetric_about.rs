//! The type class functions of `prune_self_sym_spline_tans` (0xa52d40): `DCM2_type_class::simplest_node`
//! (0xb351b0), `DCM2_g_node::point_class` (0xb37380), and `DCM2_type_class::symmetric_about` (0xb33450).

use dcm_frustum::app::Application;

use super::{GComp, TypeClass};
use crate::model::arena::Id;
use crate::system::System;
use crate::system::nodes::GNode;

/// The internal type 40 (`SYMMETRY`): the star d node of a symmetry star on an end
const SYMMETRY_D: i32 = 40;
/// The start value of the smallest component of `simplest_node` (0x30000)
const NO_COMP: u32 = 196_608;

impl<F: Application> System<F> {
    /// `DCM2_type_class::simplest_node()` (0xb351b0) of the class `c`: the first member from the head (the list
    /// +72) whose component (`g_comp`, the component of the geometry type) is the kind of the class. Else the first
    /// member with the smallest component that is less than 0x30000 (`cmp` and `jg`, signed: the components of the
    /// port are less than 2³¹). `None` for no member. O(k) for k members.
    ///
    /// # Panics
    ///
    /// If the tables of the class are not complete.
    #[must_use]
    pub fn simplest_node(&self, c: Id<TypeClass>) -> Option<Id<GNode>> {
        let class = self.type_classes.class(c);
        let kind = class.kind();
        let mut best = None;
        let mut smallest = NO_COMP;
        for &g in &class.members {
            let comp = GComp::of_kind(self.geometry(g).kind);
            if comp == kind {
                return Some(g);
            }
            if smallest > comp.0 {
                best = Some(g);
                smallest = comp.0;
            }
        }
        best
    }

    /// `DCM2_g_node::point_class()` (0xb37380) of `g`: slot 6 of the type nodes of `g` for the tt of its partition
    /// (`point_class_node`), then its class. The point type nodes give the position entry (+8), thus the result is
    /// the position class of `g`. `None` if `g` has no type data or no position node. O(1).
    ///
    /// # Panics
    ///
    /// If the types tables are not complete.
    #[must_use]
    pub fn point_class(&self, g: Id<GNode>) -> Option<Id<TypeClass>> {
        let tt = self.active_tt(self.partition_of(g));
        self.type_classes.type_class(g, GComp::POSITION, tt)
    }

    /// `DCM2_type_class::symmetric_about(a1, stack, a3, null)` (0xb33450) of the class `this`. The result is the
    /// stack, in the order of the pushes. The original gives `true` if the stack is not empty. O(i) in the bond items
    /// of `this`.
    ///
    /// Each bond item of `this` (the list +104, all items from the head) whose d node is of the type 40:
    ///
    /// 1. The class of the kind of `this` (+8, +44) of the node of the other item of the d node (+80, its bond +64),
    ///    in the tt of `this` (+8, +24), must be `a1`. Slot 332 is the base `type_node` for each node of the port.
    /// 2. S is the symmetry star of the d node (slot 288), and A is its axis (slot 287).
    /// 3. A class of `this` that is not a direction class (+44 is not 1): the line class (1025) of A goes onto the
    ///    stack, with `a3` only if the centre of S is active (`active_centre`, 0x9319d0).
    /// 4. A direction class: the direction class (1) of A goes onto the stack, with `a3` only if the angle of S is
    ///    active (`active_angle`, 0x9318f0).
    ///
    /// A node with no class gives `None` (the original pushes null). The fourth argument (a stack of the stars) is
    /// null in the only caller, thus the port has no such stack.
    ///
    /// # Panics
    ///
    /// If the tables of the classes are not complete, and for a bond item of the type 40 with no other item, or whose
    /// d node is not a star d node of a symmetry star.
    #[must_use]
    pub fn symmetric_about(&self, this: Id<TypeClass>, a1: Id<TypeClass>, a3: bool) -> Vec<Option<Id<TypeClass>>> {
        let class = self.type_classes.class(this);
        let (kind, tt) = (class.kind(), class.tt);
        let mut stack = Vec::new();
        for &t in &class.items {
            let item = self
                .type_classes
                .item(t)
                .expect("a bond item of a class is in the arena");
            let d = self.bonds[item.bond].d_node;
            if self.d_nodes[d].kind.0 != SYMMETRY_D {
                continue;
            }
            let other = item
                .partner
                .and_then(|p| self.type_classes.item(p))
                .expect("a bond item of a d node of the type 40 has the item of the other end (+80)");
            let node = self.bonds[other.bond].g_node;
            if self.type_classes.type_class(node, kind, tt) != Some(a1) {
                continue;
            }
            let star = self
                .symmetry_star_of_d(d)
                .expect("slot 288 of a d node of the type 40 gives its symmetry star");
            let component = self.g_nodes[star]
                .rigid_star
                .expect("a symmetry star is a rigid star node (+552)");
            let axis = self.star_third_node(star);
            let (axis_comp, active) = if kind == GComp::DIRECTION {
                (GComp::DIRECTION, component.active_angle())
            } else {
                (GComp::LINE, component.active_centre())
            };
            if !a3 || active {
                stack.push(self.type_classes.type_class(axis, axis_comp, tt));
            }
        }
        stack
    }
}
