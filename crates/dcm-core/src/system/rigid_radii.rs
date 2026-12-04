//! The rule `DCM2_imply_equal_radii_from_rigid_radii` (0x8dd550, decompiled line 635 of `prune_overconstrained`)
//! with its static `flag_unfixed_equal_radius` (0x8dd330) and the heap comparison `val_comp_fn` (0x8d7400).
//!
//! Two free circles with rigid RADIUS r nodes whose values agree to the linear resolution get an implied
//! EQUAL_RADIUS. The rule sorts the r nodes in a `DCM2_heap` by their values, and each r node gets an EQUAL_RADIUS to
//! the first r node of its run of equal values.
//!
//! Measured with `gdb` (task C.1iz): the CAD model 13921 makes one EQUAL_RADIUS in the rule.

use std::collections::HashSet;

use dcm_frustum::app::Application;

use super::nodes::{DNode, GNode, RNode};
use super::{Partition, System};
use crate::branch::jbe;
use crate::model::arena::{Arena, Id};
use crate::model::heap::{Heap, HeapItem};
use crate::model::kinds::ConstraintKind;
use crate::model::list::nodes_of;

/// The bit 0 of d +296: an identity d node (a COINCIDENT in one identity class).
const D_IDENTITY: u32 = 1;

/// One record of the loop "imply_equal_radii_from_rigid_radii" of `DCM2_imply_equal_radii_from_rigid_radii`
/// (0x8dd550): the two RADIUS r nodes and the new EQUAL_RADIUS d node, in the sequence of the adds.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct RigidRadiiLoop {
    /// The r node of the first circle of the run (`v7`) and the r node of the second circle (`v10`)
    pub radii: [Id<RNode>; 2],
    /// The new EQUAL_RADIUS d node
    pub implied: Id<DNode>,
}

/// An item of the heap of the rule: `DCM2_v_heap_object` (40 bytes), with the RADIUS r node at +16.
#[derive(Debug)]
struct RadiusItem {
    /// The RADIUS r node (+16)
    r: Id<RNode>,
    /// The value of the r node (`DCM2_dimension_data::value` of slot 320)
    value: f64,
    /// The heap index (+8)
    index: i32,
}

impl HeapItem for RadiusItem {
    fn heap_index(&self) -> i32 {
        self.index
    }

    fn set_heap_index(&mut self, index: i32) {
        self.index = index;
    }
}

/// `val_comp_fn(a, b)` (0x8d7400) with the linear resolution `linear`: `true` if the value of `a` is more than
/// `linear + b`, `false` if `b − linear` is more than `a`, else `a > b` (`setnbe`). The three compares are `comisd`
/// with `ja`, thus a NaN gives `false`. O(1).
fn value_greater(a: f64, b: f64, linear: f64) -> bool {
    if a > linear + b {
        return true;
    }
    if b - linear > a {
        return false;
    }
    a > b
}

impl<F: Application> System<F> {
    /// `DCM2_imply_equal_radii_from_rigid_radii(system)` (0x8dd550). The result is `true` if the rule makes an
    /// EQUAL_RADIUS. O(n log n) for n circles, plus the walks of the bonds and the makes.
    ///
    /// 1. Each circle (the types 2 and 12) of `unknown_list` from the head, with no flag of the walk, gets
    ///    [`Self::flag_unfixed_equal_radius`] with `ok = true` and no r node. With `ok` and an r node, the heap gets
    ///    the r node ([`value_greater`]).
    /// 2. The heap gives the r nodes from the root. A run starts with an r node R and its value v. Each next r node S
    ///    with `|value(S) − v| <= linear` (`comisd` with `ja`, thus a NaN also) gets `make_constraint(circle of R,
    ///    circle of S, EQUAL_RADIUS, system_dimension_list, null, true, null, true, NOT_SPECIFIED, 3, false)`
    ///    (0x5f0ff0) and, with `collect_constraint_loops(0)`, the loop "imply_equal_radii_from_rigid_radii" (R, S,
    ///    and the new d node). Each other r node starts a new run.
    ///
    /// # Panics
    ///
    /// For the panics of the make.
    pub(crate) fn imply_equal_radii_from_rigid_radii(&mut self, p: Id<Partition>) -> bool {
        let linear = self.globals.resolutions.linear;
        let greater = |a: &RadiusItem, b: &RadiusItem| value_greater(a.value, b.value, linear);
        let mut items = Arena::new();
        let mut heap = Heap::new();
        let mut flagged = HashSet::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, self.partitions[p].unknown) {
            if !matches!(self.geometry(g).kind.0, 2 | 12) || flagged.contains(&g) {
                continue;
            }
            let mut ok = true;
            let mut radius = None;
            self.flag_unfixed_equal_radius(g, &mut flagged, &mut ok, &mut radius);
            if let Some(r) = radius.filter(|_| ok) {
                let value = self.r_nodes[r].data.value();
                let id = items.insert(RadiusItem { r, value, index: -1 });
                heap.insert(&mut items, id, greater);
            }
        }
        let mut result = false;
        let mut run: Option<(Id<RNode>, f64)> = None;
        while let Some(id) = heap.remove_root(&mut items, greater) {
            let RadiusItem { r, value, .. } = items[id];
            match run {
                Some((first, v)) if jbe((value - v).abs(), linear) => {
                    let a = self.radius_bonds[self.r_nodes[first].bond].g_node;
                    let b = self.radius_bonds[self.r_nodes[r].bond].g_node;
                    let list = self.partitions[p].system_dimensions;
                    let d = self.make_constraint(a, b, ConstraintKind::EQUAL_RADIUS, list);
                    self.update_type_classes_of_new_d(p, d);
                    if self.collect_constraint_loops(p, 0) {
                        self.partitions[p].plan.rigid_radii_loops.push(RigidRadiiLoop {
                            radii: [first, r],
                            implied: d,
                        });
                    }
                    result = true;
                }
                _ => run = Some((r, value)),
            }
        }
        result
    }

    /// The static `flag_unfixed_equal_radius(g, flag, &ok, &r)` (0x8dd330). O(n + b) in the nodes of the equal radius
    /// and identity links of `g`.
    ///
    /// 1. A node with the flag returns at once. Else it gets the flag.
    /// 2. A fixed node (+140 is 0) or a node of a set (`my_set`) makes `ok` false.
    /// 3. Each bond of the list +168 from the head, up to the first passive bond: an identity d node (bit 0 of +296)
    ///    or an EQUAL_RADIUS gives the same function on the other node.
    /// 4. With `ok`: each radius bond of the list +176 from the head, up to the first passive bond, with a RADIUS r
    ///    node R. If R has no rigidity bit (+232 bit 0) or has a variable (+128), `ok` becomes false and the function
    ///    returns. Else, with no r node, `r` becomes R. Else, if `|value(R) − value(r)| > linear` (`comisd` with `jbe`,
    ///    thus a NaN keeps `ok`), `ok` becomes false.
    fn flag_unfixed_equal_radius(
        &self,
        g: Id<GNode>,
        flagged: &mut HashSet<Id<GNode>>,
        ok: &mut bool,
        radius: &mut Option<Id<RNode>>,
    ) {
        if !flagged.insert(g) {
            return;
        }
        if self.g_nodes[g].fixed.0 == 0 || self.my_set(g).is_some() {
            *ok = false;
        }
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            if self.bonds[h].passive {
                break;
            }
            let d = self.bonds[h].d_node;
            if self.d_nodes[d].flags & D_IDENTITY != 0 || self.d_nodes[d].kind == ConstraintKind::EQUAL_RADIUS {
                let other = self.other_node(h);
                self.flag_unfixed_equal_radius(other, flagged, ok, radius);
            }
        }
        if !*ok {
            return;
        }
        let Some(list) = self.g_nodes[g].radius_bonds else {
            return;
        };
        let linear = self.globals.resolutions.linear;
        for hr in nodes_of(&self.radius_bonds, &self.radius_bond_lists, list) {
            if self.radius_bonds[hr].passive {
                break;
            }
            let r = self.radius_bonds[hr].r_node;
            let node = &self.r_nodes[r];
            if node.kind != ConstraintKind::RADIUS {
                continue;
            }
            if !node.rigid || node.variable.is_some() {
                *ok = false;
                return;
            }
            match *radius {
                Some(first) => {
                    let difference = (node.data.value() - self.r_nodes[first].data.value()).abs();
                    if !jbe(difference, linear) {
                        *ok = false;
                    }
                }
                None => *radius = Some(r),
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use super::value_greater;
    use crate::model::kinds::ConstraintKind;
    use crate::system::System;
    use crate::system::test_app::{Shape, TestApp};

    /// Three free circles with rigid RADIUS r nodes of the values `radii`. Return the system.
    fn circles(radii: [f64; 3]) -> System<TestApp> {
        let mut app = TestApp::default();
        for (k, &r) in radii.iter().enumerate() {
            let id = k + 1;
            app.shapes.insert(
                id,
                Shape::Circle([3.0 * f64::from(u8::try_from(k).expect("small")), 0.0], r),
            );
            app.dimensions.insert(10 + id, (DType::Radius, r));
        }
        let mut s = System::new(app, 1.0e-8, 1000.0);
        for id in 1..=3 {
            let g = s.add_g(AppPtr::from_addr(id)).expect("a circle");
            let r = s.add_r(AppPtr::from_addr(10 + id), g).expect("a radius");
            s.r_nodes[r].rigid = true;
        }
        s
    }

    /// The count of the EQUAL_RADIUS d nodes of the system.
    fn equal_radii(s: &System<TestApp>) -> usize {
        s.d_nodes
            .iter()
            .filter(|(_, d)| d.kind == ConstraintKind::EQUAL_RADIUS)
            .count()
    }

    /// Two equal radii in three give one EQUAL_RADIUS.
    #[test]
    fn two_equal_rigid_radii_give_one_equal_radius() {
        let mut s = circles([2.0, 1.0, 2.0]);
        assert!(s.imply_equal_radii_from_rigid_radii(s.main));
        assert_eq!(equal_radii(&s), 1);
    }

    /// Three different radii, or radii that are not rigid, give no EQUAL_RADIUS.
    #[test]
    fn different_or_not_rigid_radii_give_nothing() {
        let mut s = circles([1.0, 2.0, 3.0]);
        assert!(!s.imply_equal_radii_from_rigid_radii(s.main));
        let mut s = circles([2.0, 2.0, 2.0]);
        let ids: Vec<_> = s.r_nodes.iter().map(|(id, _)| id).collect();
        for r in ids {
            s.r_nodes[r].rigid = false;
        }
        assert!(!s.imply_equal_radii_from_rigid_radii(s.main));
        assert_eq!(equal_radii(&s), 0);
    }

    #[test]
    fn the_heap_compare_is_a_greater_than_with_nan_false() {
        assert!(value_greater(2.0, 1.0, 1.0e-8));
        assert!(!value_greater(1.0, 2.0, 1.0e-8));
        assert!(!value_greater(1.0, 1.0, 1.0e-8), "equal values");
        assert!(
            value_greater(1.0 + 1.0e-10, 1.0, 1.0e-8),
            "in the tolerance, the plain compare decides"
        );
        assert!(!value_greater(f64::NAN, 1.0, 1.0e-8));
        assert!(!value_greater(1.0, f64::NAN, 1.0e-8));
    }
}
