//! The PERPENDICULAR and COINCIDENT tests of `DCM2_g_node::causes_tc_contradiction` (0x5e6ac0), with slot 34
//! (`can_be_perpendicular`) of a dir class and slot 37 (`can_be_coincident`) of a pos class.
//!
//! The IDENTICAL test is [`System::causes_identical_contradiction`], and the PARALLEL test is in the module
//! `graph_rules::symmetry_identicals`.

use dcm_frustum::app::Application;

use super::{ClassFlavour, FcState, GComp, TypeClass};
use crate::model::arena::Id;
use crate::system::System;
use crate::system::nodes::GNode;

/// The constraint type ANGLE
const ANGLE: i32 = 1;
/// The constraint type DISTANCE
const DISTANCE: i32 = 0;
/// The constraint type PERPENDICULAR
const PERPENDICULAR: i32 = 5;
/// The constraint type COINCIDENT
const COINCIDENT: i32 = 6;

impl<F: Application> System<F> {
    /// `DCM2_g_node::causes_tc_contradiction(a1, PERPENDICULAR)` (0x5e6ac0) of `g`: with the direction classes of the
    /// two nodes (`direction_class`, 0xb37320), the result is `!can_be_perpendicular` (slot 34,
    /// [`Self::can_be_perpendicular`]). With no direction class of one node, the result is `false`. O(m) in the items
    /// of the class of `g`.
    ///
    /// # Panics
    ///
    /// If the make of the types tables of the partition stopped, and for the errors of slot 34 (task B.5).
    pub(crate) fn causes_perpendicular_contradiction(&self, g: Id<GNode>, a1: Id<GNode>) -> bool {
        let class = |x: Id<GNode>| {
            self.direction_class(x)
                .unwrap_or_else(|e| panic!("causes_tc_contradiction (0x5e6ac0) of a PERPENDICULAR stops at {e}"))
        };
        let (Some(this), Some(other)) = (class(g), class(a1)) else {
            return false;
        };
        !self
            .can_be_perpendicular(this, other)
            .unwrap_or_else(|e| panic!("causes_tc_contradiction (0x5e6ac0) of a PERPENDICULAR stops at {e}"))
    }

    /// `DCM2_g_node::causes_tc_contradiction(a1, COINCIDENT)` (0x5e6ac0) of `g`. O(m) in the items of the classes.
    ///
    /// For two nodes of the same geometry type, the test is the loop of the sub classes and the tail of the internal
    /// freedoms, as for an IDENTICAL ([`Self::causes_identical_contradiction`]). For two different types, with the
    /// type classes of the two nodes (`DCM2_g_node::type_class`, 0xb39120): slot 37 (`can_be_coincident`) of the
    /// class of `g`, if it is not the base `DCM2_type_class::can_be_coincident` (0x600490), gives the result
    /// `!can_be_coincident`. Only `DCM2_pos_type_class` overrides slot 37 ([`Self::can_be_coincident`]). Else the
    /// result is `false`.
    ///
    /// # Panics
    ///
    /// For types tables that are not complete, and for the errors of slot 37 (task B.5).
    pub(crate) fn causes_coincident_contradiction(&mut self, g: Id<GNode>, a1: Id<GNode>) -> bool {
        if self.geometry(g).kind == self.geometry(a1).kind {
            let tt = self.active_tt(self.partition_of(g));
            return self.causes_identical_contradiction(g, a1, tt);
        }
        let (Some(this), Some(other)) = (self.node_type_class(g), self.node_type_class(a1)) else {
            return false;
        };
        if self.type_classes.classes[this].flavour != ClassFlavour::Pos {
            return false;
        }
        !self
            .can_be_coincident(this, other)
            .unwrap_or_else(|e| panic!("causes_tc_contradiction (0x5e6ac0) of a COINCIDENT stops at {e}"))
    }

    /// `DCM2_dir_type_class::can_be_perpendicular(a1)` (0xb34f70), slot 34 of a dir class. O(b) for b items.
    ///
    /// 1. A class `a1` that is not a direction class (the mask +44 is not 1), or `a1` = `this`, gives `false`.
    /// 2. The walk of the items of `this` from the head (also the passive items) to `a1`: a PERPENDICULAR item gives
    ///    `true` (`DCM2_v_node::a_dimension` reads the d node, and the bond of the item is not null). A COINCIDENT
    ///    item of a class with the mask 512 goes to the next item.
    /// 3. An ANGLE to `a1` (`non_rigidly_constrained(a1, ANGLE, true)`, [`Self::non_rigidly_constrained`]) gives
    ///    `false`.
    /// 4. The states s of `this` and t of `a1` (the constrained freedom +112, then +32). If s is 1 or 2: `false` for
    ///    t = 3, else `true`. Else if t is 1 or 2: `s != 3`. Else if s or t is not 3: `true`. Else (two fixed classes)
    ///    `DCM2_vec_2d::perpendicular` (0xb7fec0): the angular resolution is more than |d1 · d2|, with the directions
    ///    of the constrained geometries (`this` first, [`Self::copy_direction`]).
    ///
    /// # Errors
    ///
    /// For a COINCIDENT item to `a1` of a class with a mask that is not 512: `DCM2_type_class::offset_constrained`
    /// (0xb34830) is not ported. Also as [`Self::non_rigidly_constrained`].
    pub(crate) fn can_be_perpendicular(&self, this: Id<TypeClass>, a1: Id<TypeClass>) -> Result<bool, String> {
        let classes = &self.type_classes.classes;
        if classes[a1].kind() != GComp::DIRECTION || this == a1 {
            return Ok(false);
        }
        for &t in &classes[this].items {
            if self.other_end_class(t) != Some(a1) {
                continue;
            }
            match self.item_d_type(t) {
                COINCIDENT if classes[this].kind() == GComp::POSITION => {}
                COINCIDENT => {
                    return Err(
                        "DCM2_type_class::offset_constrained (0xb34830) of DCM2_dir_type_class::can_be_perpendicular \
                         (0xb34f70) (task B.5, part u)"
                            .to_owned(),
                    );
                }
                PERPENDICULAR => return Ok(true),
                _ => {}
            }
        }
        if self.non_rigidly_constrained(this, a1, ANGLE)?.is_some() {
            return Ok(false);
        }
        let state = |c: Id<TypeClass>| classes[c].state;
        let defined = |s: FcState| matches!(s, FcState::PartiallyDefined | FcState::Defined);
        let (s, t) = (state(this), state(a1));
        if defined(s) {
            return Ok(t != FcState::Fixed);
        }
        if defined(t) {
            return Ok(s != FcState::Fixed);
        }
        if s != FcState::Fixed || t != FcState::Fixed {
            return Ok(true);
        }
        let (d1, d2) = (self.copy_direction(this), self.copy_direction(a1));
        Ok(self.globals.resolutions.angular > d1.dot(d2).abs())
    }

    /// `DCM2_pos_type_class::can_be_coincident(a1)` (0xb3c140), slot 37 of a pos class. O(b·n) for b items.
    ///
    /// 1. Slot 32 is `DCM2_pos_type_class::coincident`: the walk of the items of `this` from the head (also the
    ///    passive items) for a COINCIDENT item to `a1`, which gives `true`.
    /// 2. For the mask 512 or 1025 of `this`, the result is `true` if `non_rigidly_constrained(a1, DISTANCE, true)`
    ///    ([`Self::non_rigidly_constrained`]) finds no item. Else the result is `true` if `a1` has the mask 512.
    /// 3. `common_set(a1, true, null)` (0xb3b510) is null: a set marks the tables in the make. Thus the result of step
    ///    2 is the result.
    ///
    /// # Errors
    ///
    /// As [`Self::non_rigidly_constrained`].
    pub(crate) fn can_be_coincident(&self, this: Id<TypeClass>, a1: Id<TypeClass>) -> Result<bool, String> {
        let classes = &self.type_classes.classes;
        let coincident = classes[this]
            .items
            .iter()
            .any(|&t| self.other_end_class(t) == Some(a1) && self.item_d_type(t) == COINCIDENT);
        if coincident {
            return Ok(true);
        }
        let kind = classes[this].kind();
        if kind == GComp::POSITION || kind == GComp::LINE {
            return Ok(self.non_rigidly_constrained(this, a1, DISTANCE)?.is_none());
        }
        Ok(classes[a1].kind() == GComp::POSITION)
    }
}
