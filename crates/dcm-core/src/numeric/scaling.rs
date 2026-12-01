//! The member loop of `DCM2_subdiagram::old_fix_scaling_freedom()` (0xaaea60, decompiled lines 186 to 374), with
//! the slots that it reads (task N.3, part n).
//!
//! The loop runs when the v records do not fix the scaling freedom: each v record with rows is scale invariant, and
//! one of them is not an angle. In `c8_angle_lines` (step 47) the result of `fix_scaling_freedom` is 0 (a measure of
//! the task description at 0xac7e86 and 0xac8ebd, which this port did not measure again). The port gives 0 there.
//!
//! The panic address is a call site in the disassembly: geometry slot 59 (`+0x1d8`) at 0xaaf0c3.

use dcm_frustum::app::Application;

use super::subdiagram::{NumericG, Subdiagram};
use crate::model::arena::Id;
use crate::system::System;
use crate::system::nodes::{DNode, GNode};

/// The d node types for which `DCM2_d_node::angle(false)` (0x3fe120) is true: 1, 4, 5, and 63
const PLAIN_ANGLE_TYPES: [i32; 4] = [1, 4, 5, 63];

/// The option 1000590, `FNUMERICS_RESPECT_ALLOW_ZERO_RADIUS_CIRCLES`, that LABEL_73 reads
const RESPECT_ZERO_RADIUS: i32 = 1_000_590;

/// The component of the radius of a circle record
const RADIUS: usize = 2;

/// Stop with a named panic for a path of the original that the port does not have.
fn not_ported(function: &str, address: u32, task: &str) -> ! {
    panic!("{function} ({address:#x}) comes with task {task}")
}

/// `DCM2_numeric_g::fixed_type(k)` (0x74d3d0): the fixed type of the component `k`, or 0 if the record has no such
/// component. O(1).
pub(crate) fn fixed_type(r: &NumericG, k: usize) -> i32 {
    r.fixed.get(k).copied().unwrap_or(0)
}

impl<F: Application> System<F> {
    /// `DCM2_d_node::an_angle()` (slot 105, 0x3fe110): `angle(false)` (0x3fe120) of a plain d node, `true` for the
    /// types 1, 4, 5, and 63. O(1).
    #[must_use]
    pub fn d_an_angle(&self, d: Id<DNode>) -> bool {
        PLAIN_ANGLE_TYPES.contains(&self.d_nodes[d].kind.0)
    }

    /// `DCM2_g_node::centre_only()` (slot 115, 0x35cfb0): a split child asks its parent
    /// (`DCM2_split_child_data::centre_only`, 0x9aef10). A node with no node data (+112) gives `false`. The port has
    /// no other node data class. A radius child of `split_radius` (`DCM2_radius_g_node`, slot 115 is 0x35c7c0) gives
    /// `true`. An angular child and a position child have the base slot 115 and no split child data: `false`. O(d) in
    /// the depth of the split children.
    #[must_use]
    pub fn centre_only(&self, g: Id<GNode>) -> bool {
        if self.g_nodes[g].radius_child() {
            return true;
        }
        self.split_nodes
            .parent
            .get(&g)
            .is_some_and(|&parent| self.centre_only(parent))
    }

    /// `variable_g` (slot 310) of a g node: `true` for a `DCM2_variable_g_node` (0x287ba0), a public variable or the
    /// variable of a chain. A plain g node and an equal size give null (0x60e5f0). O(1).
    #[must_use]
    pub fn a_variable_g_node(&self, g: Id<GNode>) -> bool {
        self.is_variable_g(g)
    }

    /// The test of the decompiled lines 222 to 224 of `old_fix_scaling_freedom` (0xaaea60) for a variable member `g`:
    /// `true` if the variable has the cf node of a v node (+528) and slot 105 (`an_angle`) of that v node
    /// (`variable_v`, a d node or an r node) gives `true`. A free variable gives `false`. O(1) for a public variable,
    /// O(n) in the g nodes for the variable of a chain.
    #[must_use]
    pub fn variable_of_an_angle(&self, g: Id<GNode>) -> bool {
        let node = &self.g_nodes[g];
        let d = match (&node.public_variable, &node.variable) {
            (Some(public), _) => match public.dimension {
                Some(crate::system::nodes::VNode::D(d)) => Some(d),
                Some(crate::system::nodes::VNode::R(r)) => return self.r_an_angle(r),
                None => None,
            },
            (None, Some(chain)) => Some(chain.d_node),
            (None, None) => None,
        };
        d.is_some_and(|d| self.d_an_angle(d))
    }

    /// The member loop of `old_fix_scaling_freedom` (0xaaea60, decompiled lines 186 to 313). The v records gave
    /// v57 = 0, thus each return of v57 gives `false`. O(n²) in the members for the parallel tests.
    ///
    /// 1. Each member must be scale invariant (`DCM2_g_node::scale_invariant`, 0x591590, the same test as
    ///    `valid_scalable_subdiagram`), else the result is `true`. A circle that is not centre only (slot 115) with a
    ///    fixed radius (`fixed_type(2)`) gives `false`. Such a circle, the types 16 and 17, and an equal size (slot
    ///    267) set v55. A member that is not a variable (slot 310) and has a type above 1 that is not 15 counts in v58.
    ///    A variable counts in v58 unless it is the variable of an angle ([`Self::variable_of_an_angle`]).
    /// 2. With v58 > 0, the result is [`Self::scaling_fixed_circles`] (LABEL_73).
    /// 3. Else (LABEL_65) the loop finds the next member that is not a variable and not a point. Two points with
    ///    different identity classes (+144, or a class of 0 or less) go to LABEL_73. If that member is parallel
    ///    (`DCM2_g_node::parallel`) to a fixed neighbour or to a member after it that is not a variable, the result is
    ///    LABEL_73. Else the loop continues after it. At the end of the members, the result is `true`.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::scaling_fixed_circles`].
    #[must_use]
    pub fn old_fix_scaling_members(&self, s: &mut Subdiagram) -> bool {
        let mut v55 = false;
        let mut v58 = 0_usize;
        for r in &s.g {
            let g = r.node;
            if !self.valid_scalable_subdiagram(g) {
                return true;
            }
            let kind = self.geometry(g).kind.0;
            if kind == 2 && !self.centre_only(g) {
                if fixed_type(r, RADIUS) != 0 {
                    return false;
                }
                v55 = true;
            } else if (16..=17).contains(&kind) || self.g_nodes[g].equal_size.is_some() {
                v55 = true;
            }
            if self.is_variable_g(g) {
                // Decompiled lines 220 to 227: a variable counts unless it is the variable of an angle d node (the
                // cf node +528 and slot 105 of `variable_v`).
                if !self.variable_of_an_angle(g) {
                    v58 += 1;
                }
            } else if kind > 1 && kind != 15 {
                v58 += 1;
            }
        }
        if v58 != 0 {
            return self.scaling_fixed_circles(s, v55);
        }
        let n = s.g.len();
        let mut start = 0;
        let mut point: Option<Id<GNode>> = None;
        loop {
            let mut index = start;
            // A variable member (slot 310) goes to LABEL_67 here, and the loop of LABEL_100 skips it.
            let line = loop {
                let g = s.g[index].node;
                if self.is_variable_g(g) {
                    if index + 1 >= n {
                        return true;
                    }
                    index += 1;
                    continue;
                }
                if self.geometry(g).kind.0 != 0 {
                    break g;
                }
                if let Some(p) = point {
                    let class = self.g_nodes[p].identity_class;
                    if class <= 0 || class != self.g_nodes[g].identity_class {
                        return self.scaling_fixed_circles(s, v55);
                    }
                } else if index + 1 < n {
                    point = Some(g);
                }
                if index + 1 >= n {
                    return true;
                }
                index += 1;
            };
            let next = index + 1;
            let parallel = s.fixed.iter().any(|f| self.g_parallel(line, f.node))
                || s.g[next..]
                    .iter()
                    .any(|r| !self.is_variable_g(r.node) && self.g_parallel(line, r.node));
            if parallel {
                return self.scaling_fixed_circles(s, v55);
            }
            if next >= n {
                return true;
            }
            start = next;
        }
    }

    /// LABEL_73 of `old_fix_scaling_freedom` (0xaaea60, decompiled lines 314 to 373). O(n) in the members.
    ///
    /// The option 1000590 (`FNUMERICS_RESPECT_ALLOW_ZERO_RADIUS_CIRCLES`) gives v59. If v59 is 0 or v55 is set, the
    /// members from the first get these tests (`set_fixed`, 0x74d4b0, with the fixed type 2):
    ///
    /// - A circle (the types 2 and 12) with a fixed radius (`fixed_type(2)`) goes to the next member. With no record
    ///   at +112 (the radius share of `remove_equivalence_with`), its radius (the component 2) gets the fixed type 2,
    ///   and the result is `true`.
    /// - An ellipse (the type 3) with no record at +112 gets the fixed type on its major radius (the component 3), and
    ///   with no record at +120 on its minor radius (the component 4). The result is then `true`.
    ///
    /// With no such member, the result is v57, that is `false`. `remove_equivalences` writes +112 and +120 after this
    /// function, thus they are null here unless a record has them from an earlier step.
    ///
    /// # Panics
    ///
    /// For a circle with v59 set (geometry slot 59, task N.3, part o).
    #[must_use]
    pub fn scaling_fixed_circles(&self, s: &mut Subdiagram, v55: bool) -> bool {
        let v59 = self.globals.options.get(RESPECT_ZERO_RADIUS);
        if v59 != 0 && !v55 {
            return false;
        }
        for r in &mut s.g {
            let kind = self.geometry(r.node).kind.0;
            if v59 != 0 && kind == 2 {
                not_ported(
                    "geometry slot 59 of a circle in old_fix_scaling_freedom",
                    0xaa_f0c3,
                    "N.3 (part o)",
                );
            }
            match kind {
                2 | 12 if fixed_type(r, RADIUS) == 0 && r.radius_to == 0 => {
                    super::freedoms::set_fixed(r, 2, 2);
                    return true;
                }
                3 if r.radius_to == 0 => {
                    super::freedoms::set_fixed(r, 3, 2);
                    return true;
                }
                3 if r.minor_radius_to == 0 => {
                    super::freedoms::set_fixed(r, 4, 2);
                    return true;
                }
                _ => {}
            }
        }
        false
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::numeric::subdiagram::tests::free_angle_lines;

    #[test]
    fn an_angle_is_the_types_1_4_5_and_63() {
        let (s, _, d) = free_angle_lines();
        // The d nodes are the angle 10, the coincident 11, and the distances 12 and 14.
        assert!(s.d_an_angle(d[0]));
        assert!(!s.d_an_angle(d[1]) && !s.d_an_angle(d[2]));
    }

    #[test]
    fn a_plain_node_is_not_centre_only_and_not_a_variable() {
        let (s, [l1, l2, ..], _) = free_angle_lines();
        assert!(!s.centre_only(l2));
        assert!(!s.a_variable_g_node(l1));
    }

    #[test]
    fn two_lines_that_are_not_parallel_give_true() {
        let (mut s, [_, l2, p3, _], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        // The fixed line 1 is not parallel to the line 2: the loop gets to the end of the members.
        for r in &sub.fixed {
            s.g_nodes[r.node].classes[0] = 0;
        }
        s.g_nodes[l2].classes[0] = 0;
        assert!(sub.g.iter().any(|r| r.node == p3));
        assert!(s.old_fix_scaling_members(&mut sub));
        // A parallel fixed neighbour goes to LABEL_73, which gives v57 for lines and points.
        let fixed_line = sub
            .fixed
            .iter()
            .map(|r| r.node)
            .find(|&g| s.geometry(g).kind.0 == 1)
            .expect("the fixed line 1");
        s.g_nodes[fixed_line].classes[0] = 7;
        s.g_nodes[l2].classes[0] = 7;
        assert!(!s.old_fix_scaling_members(&mut sub));
        assert!(!s.scaling_fixed_circles(&mut sub, false));
    }

    #[test]
    fn a_member_that_is_not_scale_invariant_gives_true() {
        let (mut s, [_, l2, ..], _) = free_angle_lines();
        let mut sub = Subdiagram::new(l2, false);
        s.collect_members(&mut sub);
        s.fix(l2);
        assert!(!s.valid_scalable_subdiagram(l2));
        assert!(s.old_fix_scaling_members(&mut sub));
    }
}
