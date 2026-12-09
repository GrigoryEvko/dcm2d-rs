//! The member loop of `DCM2_subdiagram::old_fix_scaling_freedom()` (0xaaea60, decompiled lines 186 to 374), with
//! the slots that it reads (task N.3, part n).
//!
//! The loop runs when the v records do not fix the scaling freedom: each v record with rows is scale invariant, and
//! one of them is not an angle. In `c8_angle_lines` (step 47) the result of `fix_scaling_freedom` is 0 (a measure of
//! the task description at 0xac7e86 and 0xac8ebd, which this port did not measure again). The port gives 0 there.
//!
//! The panic address is a call site in the disassembly: geometry slot 59 (`+0x1d8`) at 0xaaf0c3.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::scalable_freedoms::{ScalableFreedoms, has_gm_value, scalable_geometry_type};
use super::subdiagram::{NumericG, NumericV, Subdiagram, VRecord};
use crate::model::arena::Id;
use crate::system::System;
use crate::system::nodes::{Bond, DNode, GNode, VNode};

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

/// The fixed type 2 (`DCM2_sub_fixed_type`) that `correct_fix_scaling_freedom` gives to the component that fixes the
/// scale.
const SCALE_FIXED: i32 = 2;

/// The component of the geometry slot 19 test: `add` of a node that is not a geometry adds the type 1 only for this
/// component (0x80000).
const NOT_GEOMETRY_COMPONENT: i32 = 0x8_0000;

/// The type bits that are not a geometry (0xA703800): the geometry slot 19 (`geometry`, 0x274230 for a
/// `DCM2_geometry`) gives null for such a node.
const NOT_GEOMETRY_BITS: u32 = 0x0A70_3800;

/// `DCM2_numeric_v::required(true)` (0x74e4b0): the largest row status is 0, 2, or 3. O(k) in the rows.
fn required_or_new(v: &NumericV) -> bool {
    let largest = v.statuses.iter().copied().max().unwrap_or(0);
    largest == 0 || matches!(largest, 2 | 3)
}

impl<F: Application> System<F> {
    /// `DCM2_subdiagram::correct_fix_scaling_freedom()` (0xab0e50), the "use best code" path of
    /// `fix_scaling_freedom`. The result is `true` if the scale of the subdiagram is fixed, thus no scale row is
    /// necessary. The function can give the fixed type 2 to one component of a member that fixes the scale. O(m·n)
    /// in the v records and the records, for the record searches.
    ///
    /// 1. The v records, in the sequence of the v array (+72) with the e records ([`Subdiagram::v_array`]). A record
    ///    with constraints (slot 64) goes to the tests. An r node (slot 7) passes only if slot 64 and slot 169
    ///    (`allocate_matrix_row`, 0x93de00) of the r node give 1, which they do for each r node class of the port.
    ///    - A record with a variable (the cf node +128) whose variable has no record (+296), or a record that is not
    ///      a member (+64 < 0), gives `true`. So does a variable with the byte +552 that is not scalable
    ///      (`variable_is_scalable`).
    ///    - A record that is not scale invariant (slot 108) gives `true`.
    ///    - A record that is not required (`DCM2_numeric_v::required(true)`) goes to the next record.
    ///    - A d node (slot 3) with an equal size (slot 77) that blocks a scale (`scale_blocking`) needs the equal size,
    ///      or its set, as a member, else the result is `true`. Then each end of the two bonds that is a fixed
    ///      neighbour (`use_numericg` with an index less than 0) goes into the scalable freedoms
    ///      (`add_scalable_end`). For a star d node (slot 324), the ends of the other two star d nodes
    ///      (`DCM2_star_d_node::other_two_bonds`, 0x9cc0a0) with such a record follow.
    ///    - While v57 is 1, v57 becomes `angle_equation` (slot 153) of an e record, else `an_angle` (slot 105).
    /// 2. v57 at 1 gives `true`. The fixed neighbours have no `DCM2_scalar_value_g_node` and no
    ///    `DCM2_vec_2d_value_g_node` (slots 283 and 289) in the port, thus their loop gives nothing.
    /// 3. A state of the scalable freedoms that does not keep a scale freedom (not 0, 2, 4, 6, or 8) gives `true`.
    /// 4. The member loops (`correct_fix_scaling_members`).
    ///
    /// # Panics
    ///
    /// For the panics of the steps.
    pub fn correct_fix_scaling_freedom(&mut self, s: &mut Subdiagram) -> bool {
        let r = self.globals.resolutions;
        let mut freedoms = ScalableFreedoms::new(r.linear, r.angular);
        let mut all_angles = true;
        for record in s.v_array() {
            let node = match record {
                VRecord::E(e) => {
                    // An e record: slot 64 gives 1, slot 7 is `false`, and an e node has no cf node at +128. The port
                    // keeps no row status for an e record: each one has the status 3 of its new row, thus it is
                    // required.
                    if !self.e_scale_invariant(e) {
                        return true;
                    }
                    if all_angles {
                        all_angles = self.e_angle_equation(e);
                    }
                    continue;
                }
                VRecord::V(node) => node,
            };
            let constraints = match node {
                VNode::D(d) => self.d_nodes[d].rows,
                VNode::R(n) => self.r_n_constraints(n),
            };
            if constraints == 0 {
                continue;
            }
            if let Some(v) = self.v_variable_g(node) {
                if s.record_of(v).is_none_or(|record| s.record(record).index < 0) {
                    return true;
                }
                if self.variable_resolution_byte(v) && !self.variable_is_scalable(s, v) {
                    return true;
                }
            }
            let invariant = match node {
                VNode::D(d) => self.d_scale_invariant(d),
                VNode::R(n) => self.r_scale_invariant(n),
            };
            if !invariant {
                return true;
            }
            let numeric =
                s.v.iter()
                    .find(|v| v.node == node)
                    .expect("a v record of the v array is in the v records");
            if !required_or_new(numeric) {
                continue;
            }
            if let VNode::D(d) = node
                && !self.add_scalable_bonds(s, d, &mut freedoms)
            {
                return true;
            }
            if all_angles {
                all_angles = match node {
                    VNode::D(d) => self.d_an_angle(d),
                    VNode::R(n) => self.r_an_angle(n),
                };
            }
        }
        if all_angles || !freedoms.scale_free() {
            return true;
        }
        self.correct_fix_scaling_members(s)
    }

    /// The d node part of the v loop of `correct_fix_scaling_freedom` (0xab0f8d to 0xab10e0). The result is `false`
    /// if the function returns 1 (an equal size that blocks the scale and is not a member). O(n) in the members.
    fn add_scalable_bonds(&self, s: &Subdiagram, d: Id<DNode>, freedoms: &mut ScalableFreedoms) -> bool {
        if let Some(size) = self.equal_size_of_d(d)
            && self.scale_blocking(d)
        {
            let set = self.my_set(size);
            if !s.g.iter().any(|r| r.node == size || Some(r.node) == set) {
                return false;
            }
        }
        let first = self.d_nodes[d].bonds[0];
        let pair = self.bonds[first].pair.expect("a bond of a d node has a pair");
        for h in [first, pair] {
            let g = self.bonds[h].g_node;
            if s.record(self.use_numericg(s, g)).index < 0 {
                self.add_scalable_end(freedoms, h, g);
            }
        }
        if self.star_of_d(d).is_some() {
            for other in self.other_two_bonds(d) {
                let h = self.d_nodes[other].bonds[0];
                let g = self.bonds[h].g_node;
                if self
                    .try_use_numericg(s, g)
                    .is_some_and(|record| s.record(record).index < 0)
                {
                    self.add_scalable_end(freedoms, h, g);
                }
            }
        }
        true
    }

    /// `DCM2_star_d_node::other_two_bonds(&a, &b)` (0x9cc0a0) of the star d node `d`: with the star s (slot 279), the
    /// two end star d nodes (+528, +536) if the first bond of the third star d node (+544) has the g node of the first
    /// bond of `d`. Else the partner (`DCM2_star_node::partner_bond`, 0x9cd2b0: the other end star d node) and the
    /// third star d node. O(1).
    ///
    /// # Panics
    ///
    /// If `d` is not a star d node of a star with its three d nodes, or if `partner_bond` gives null.
    fn other_two_bonds(&self, d: Id<DNode>) -> [Id<DNode>; 2] {
        let star = self.star_of_d(d).expect("other_two_bonds of a star d node");
        let [a, b, third] = self.star_d_nodes(star);
        let first_g = |x: Id<DNode>| self.bonds[self.d_nodes[x].bonds[0]].g_node;
        if first_g(third) == first_g(d) {
            return [a, b];
        }
        let partner = if d == a {
            b
        } else if d == b {
            a
        } else {
            panic!("DCM2_star_node::partner_bond (0x9cd2b0) of a d node that is not an end of its star gives null")
        };
        [partner, third]
    }

    /// `DCM2_scalable_freedoms::add(applies_to(h), geometry of g, false)` (0x9580f0) of the bond `h` with the end
    /// `g`. O(1).
    ///
    /// 1. Slot 19 of the geometry (`geometry`) gives null for a node that is not a geometry (the type bits
    ///    0xA703800): then only the component 0x80000 adds the type 1 with the value 1.0.
    /// 2. The position is slot 169 (`value(true)`) for a component with a position (`has_gm_value`), and the direction
    ///    slot 172 (`direction(true, true)`) for the component 1024 or an odd component, in this sequence. A line with
    ///    no cache reads its base point, then its direction.
    /// 3. The value is `internal_freedom(0, true)` (0x5bbe80, [`Self::scalable_internal_freedom`]) for the
    ///    components 2, 4, 9, 32, 514, 519, and 196640, and for the component 8 of a geometry of the type 16. Else it
    ///    is 1.0 for a component with a bit of 0x333A7, and 0.0.
    /// 4. `add(scalable_geometry_type(component, type 16), position, direction, value)`.
    fn add_scalable_end(&self, freedoms: &mut ScalableFreedoms, h: Id<Bond>, g: Id<GNode>) {
        let component = i32::try_from(self.applies_to(h).0).expect("a component of 31 bits");
        let geometry = self.geometry(g);
        if geometry.type_bit & NOT_GEOMETRY_BITS != 0 {
            if component == NOT_GEOMETRY_COMPONENT {
                let _ = freedoms.add(1, Vec2::ZERO, Vec2::ZERO, 1.0);
            }
            return;
        }
        let kind = geometry.kind.0;
        let view = self.bond_globals().view;
        let bond = self.bond_geometry(g);
        let position = if has_gm_value(component) {
            bond.value(&view)
        } else {
            Vec2::ZERO
        };
        let direction = if component == 1024 || component & 1 != 0 {
            bond.direction(&view)
        } else {
            Vec2::ZERO
        };
        let internal = matches!(component, 2 | 4 | 9 | 32 | 514 | 519 | 196_640) || (component == 8 && kind == 16);
        let value = if internal {
            self.scalable_internal_freedom(g)
        } else if component & 0x3_33A7 != 0 {
            1.0
        } else {
            0.0
        };
        let _ = freedoms.add(
            scalable_geometry_type(component, kind == 16),
            position,
            direction,
            value,
        );
    }

    /// `DCM2_geometry::internal_freedom(0, true)` (0x5bbe80) of the geometry of `g`: the radius of a circle (slot 54),
    /// the major radius of an ellipse (slot 57), the value of a pattern (the types 16 and 17, slot 86), and 0.0 for
    /// the types 0, 1, 4 to 6, 8 to 11, 13 to 15, and 22 to 24. O(1).
    ///
    /// # Panics
    ///
    /// For the types 7 (`scalable_set_scale`), 18 to 21 (slot 129), and 25 (slot 87), whose slots are not ported.
    fn scalable_internal_freedom(&self, g: Id<GNode>) -> f64 {
        let view = self.bond_globals().view;
        let bond = self.bond_geometry(g);
        match self.geometry(g).kind.0 {
            2 | 12 => bond.radius(&view),
            3 => bond.ellipse_major_radius(&view, true),
            // Slot 86 (`pattern_value(true)`) of a linear or a circular pattern.
            16 | 17 => bond.pattern_value(&view),
            kind @ (7 | 18..=21 | 25) => {
                panic!("DCM2_geometry::internal_freedom (0x5bbe80) of the type {kind} comes with task N.3")
            }
            _ => 0.0,
        }
    }

    /// `DCM2_subdiagram::variable_is_scalable(v)` (0xaa3ae0, the part of 0xaaf1f0 after the byte +552) of the
    /// variable `v`: `false` if an equation of `v` with a v record in the subdiagram (slot 103, `numeric_v`) has a
    /// term of a different node with no record (+296). The cf list (+344) of `v` holds the cf nodes of its
    /// equations and of its d node, and slot 69 of a d node gives no e node. O(e·t) in the equations and the terms.
    fn variable_is_scalable(&self, s: &Subdiagram, v: Id<GNode>) -> bool {
        let Some(public) = self.g_nodes[v].public_variable.as_ref() else {
            return true;
        };
        public.equations.iter().filter(|e| s.equations.contains(e)).all(|&e| {
            self.e_nodes[e]
                .terms
                .iter()
                .all(|t| t.variable == v || s.record_of(t.variable).is_some())
        })
    }

    /// `DCM2_subdiagram::scalable_subdiagram_resolved()` (0xaaf230): `true` if a node of the resolved list (+72) of
    /// the dimension system (+32) gives `true` for slot 224 (`scaling_distance_in_subdiagram(s)`, at +0x700). The
    /// base slot (0x277490) gives `false`. The overrides:
    ///
    /// - `DCM2_d_scalable_g_node` (0x35d760): `contains(g, true, true)` (0xaafea0) of the g node of the first bond of
    ///   the scale d node, and then of the g node of its pair.
    /// - `DCM2_r_scalable_g_node` (0x35d520): `contains(g, false, true)` of the g node of the radius bond of the scale
    ///   r node.
    /// - `DCM2_affine_g_node` (0x35d4a0): the port makes no affine g node (task N.3), thus no node of the list has
    ///   this slot.
    ///
    /// O(l·n) in the resolved list and the members.
    fn scalable_subdiagram_resolved(&self, s: &Subdiagram) -> bool {
        use crate::system::decomposition::scalable_node::ScaleNode;
        let p = self.subdiagram_partition(s);
        let resolved = self.partitions[p].resolved;
        let contains =
            |g: Id<GNode>, fixed: bool| self.contains_member(s, g) || (fixed && s.fixed.iter().any(|r| r.node == g));
        crate::model::list::nodes_of(&self.g_nodes, &self.g_lists, resolved)
            .into_iter()
            .any(|g| match self.g_nodes[g].scalable.map(|data| data.scale) {
                Some(ScaleNode::D(d)) => self.d_nodes[d]
                    .bonds
                    .iter()
                    .all(|&h| contains(self.bonds[h].g_node, true)),
                Some(ScaleNode::R(r)) => contains(self.radius_bond_owner(r), false),
                None => false,
            })
    }

    /// The member loops of `correct_fix_scaling_freedom` (0xab0e50, from 0xab1376). v57 is 0 here, thus each return
    /// of v57 gives `false`. O(n) in the members.
    ///
    /// 1. The first loop. A circle (the type 2) asks the geometry slot 59 (`allow_zero_radius`, [`Self::
    ///    allow_zero_radius`]): `true` goes to the next member, and each circle sets v58. Each other member must be
    ///    scale invariant (`DCM2_g_node::scale_invariant`, 0x591590), else the result is `true`. A circle that is not
    ///    centre only (slot 115) with a fixed radius (`fixed_type(2)`) gives `false`. The circles, the types 16 and
    ///    17, and the equal sizes (slot 267) set v55.
    /// 2. With v55 clear: a subdiagram out of the diagnostic mode (+177) with the byte +368 or v58 gives `true`, and
    ///    so does a subdiagram in the diagnostic mode, unless `scalable_subdiagram_resolved` (0xaaf230) gives `true`.
    /// 3. The second loop gives the fixed type 2 to the first component that fixes the scale, and the result is then
    ///    `true`: the radius of a circle (the types 2 and 12) with no fixed radius and no record at +112, the major
    ///    radius (+112) or the minor radius (+120) of an ellipse, the component 0 of a variable (slot 309) with the
    ///    byte +552, or the component 0 of an equal distance (slot 270) or of the type 16, after its slot 259
    ///    (`initialise_variable`). With no such member, the result is `false`.
    ///
    /// # Panics
    ///
    /// For the panics of `initialise_variable`.
    fn correct_fix_scaling_members(&mut self, s: &mut Subdiagram) -> bool {
        let mut v55 = false;
        let mut v58 = false;
        for r in &s.g {
            let g = r.node;
            let kind = self.geometry(g).kind.0;
            if kind == 2 {
                v58 = true;
                if self.allow_zero_radius(g) {
                    continue;
                }
            }
            if !self.valid_scalable_subdiagram(g) {
                return true;
            }
            if kind == 2 && !self.centre_only(g) {
                if fixed_type(r, RADIUS) != 0 {
                    return false;
                }
                v55 = true;
            } else if (16..=17).contains(&kind) || self.g_nodes[g].equal_size.is_some() {
                v55 = true;
            }
        }
        if !v55 {
            // The byte +368 is clear in the port (refer to `initialise_rigid_centres`).
            let go_on = if s.diagnostic {
                self.scalable_subdiagram_resolved(s)
            } else {
                !v58
            };
            if !go_on {
                return true;
            }
        }
        for i in 0..s.g.len() {
            let g = s.g[i].node;
            let kind = self.geometry(g).kind.0;
            match kind {
                2 | 12 if fixed_type(&s.g[i], RADIUS) == 0 => {
                    if s.g[i].radius_to == 0 {
                        super::freedoms::set_fixed(&mut s.g[i], 2, SCALE_FIXED);
                        return true;
                    }
                }
                3 => {
                    if s.g[i].radius_to == 0 {
                        super::freedoms::set_fixed(&mut s.g[i], 3, SCALE_FIXED);
                        return true;
                    }
                    if s.g[i].minor_radius_to == 0 {
                        super::freedoms::set_fixed(&mut s.g[i], 4, SCALE_FIXED);
                        return true;
                    }
                    continue;
                }
                _ => {}
            }
            if self.is_variable_g(g) {
                if self.variable_resolution_byte(g) {
                    super::freedoms::set_fixed(&mut s.g[i], 0, SCALE_FIXED);
                    return true;
                }
                continue;
            }
            if self.is_equal_dist(g) || kind == 16 {
                let free = s.g[i].fixed.first().is_none_or(|&x| x == 0);
                let in_subdiagram = |d| s.v.iter().any(|v| v.node == VNode::D(d));
                let r_in_subdiagram = |x| s.v.iter().any(|v| v.node == VNode::R(x));
                self.initialise_variable(g, free, &in_subdiagram, &r_in_subdiagram);
                super::freedoms::set_fixed(&mut s.g[i], 0, SCALE_FIXED);
                return true;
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
