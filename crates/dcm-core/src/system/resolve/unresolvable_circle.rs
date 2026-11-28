//! The test of a circle with three supports in `resolve_level` (task K.5, part n): `DCM2_unresolvable_circle`
//! (0xb65ac0), with `cp_pl_l_unresolvable` (0xb64860), `DCM2_variable_circle_set_g_g_g_root` (0x9474c0), and
//! `DCM2_g_node::add_support_relationships` (0x904cf0).
//!
//! Measured with `gdb` in `x2_comsol_model1` (step 762): the full scenario calls 0xb65ac0 and 0x9474c0 one time
//! each. The circle of the arc has a COINCIDENT of its centre point to the line 18, the TANGENT to the line 7, and a
//! COINCIDENT to the point 12. The code is 615468, `cp_pl_l_unresolvable` gives `false`, the root is 14, and the
//! result is `false`.
//!
//! Measured with `gdb` in `x2_comsol_circles` (step 1371, task L.3, part d): from the global abort count 4295, the
//! calls at 4295, 4305, 4998, 5017, and 5836 have the code 615441. The circle has a COINCIDENT of its centre point to
//! a line, a TANGENT to a circle, and a TANGENT to a line. `cp_pl_l_unresolvable` (0xb662b3) gives `false`, the root
//! is 2 (9 at 4305 and 5017), and the result is `false`. The calls before 4295 (at 2928, 3581, and 3592) have the
//! code 615468.

use dcm_frustum::app::Application;

use super::{is_circle, not_in_slice};
use crate::construct::bond::BondData;
use crate::construct::dispatch::{GeometrySolver, SolverGeometry, SupportRelationship};
use crate::model::arena::Id;
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::system::System;
use crate::system::nodes::{Bond, GNode};
use crate::system::type_classes::{GComp, TypeClass};

/// The d node type `MIDSTAR_END` (47).
const MIDSTAR_END: i32 = 47;
/// The d node type `MIDSTAR_CEN` (48).
const MIDSTAR_CEN: i32 = 48;
/// The d node type 75, which `DCM2_unresolvable_circle` tests after the midpoint stars.
const TYPE_75: i32 = 75;
/// The d node type `EQUAL_RADIUS` (12).
const EQUAL_RADIUS: i32 = 12;
/// The d node type `PARAMETER_VALUE` (46) of the third bond of `DCM2_variable_circle_set_g_g_g_root`.
const PARAMETER_VALUE: i32 = 46;
/// The alias of the curves (3): an ellipse, a parametric, a spline, or a conic.
const CURVE: i32 = 3;
/// The parts of the code of `DCM2_unresolvable_circle` for each bond to the centre of the circle
/// (`would_be_to_circle_centre`): 614656 (`stru_96100`), 1229312, and 2458624.
const TO_CENTRE: [i32; 3] = [614_656, 1_229_312, 2_458_624];

impl<F: Application> System<F> {
    /// `DCM2_unresolvable_circle(g, h1, h2, h3)` (0xb65ac0) of the circle `g` with the three bonds `h` of the stack
    /// of `resolve_level`. O(b) in the bonds of the partners, plus the root.
    ///
    /// 1. The d node types 47 and 48 (the midpoint stars) go to other paths. The type 75 of the bond 2 or 3 gives
    ///    `true`, and of the bond 1 `false`.
    /// 2. A partner that is an alias parametric (`an_alias_parametric`) goes to the path of `LABEL_10`.
    /// 3. The code is `784·a1 + 28·a2 + a3`, with a the alias of the partner of each bond (geometry slot 3). Each
    ///    bond with `would_be_to_circle_centre` adds its part of [`TO_CENTRE`].
    /// 4. A d node of the type 12 (`EQUAL_RADIUS`) gives `false`.
    /// 5. The switch of the code ([`Self::unresolvable_circle_code`]). For example, the code 615468 gives `true` if
    ///    [`Self::cp_pl_l_unresolvable`] of the bonds 3, 2, and 1 is `true`. Else `true` if
    ///    [`Self::variable_circle_set_g_g_g_root`] with the test flag gives −1. The code 615441 (0xb662a6) is the
    ///    same with the bonds 2, 3, and 1 for `cp_pl_l_unresolvable`.
    ///
    /// # Panics
    ///
    /// For the midpoint stars (task B.4), for an alias parametric partner (task B.3), and as
    /// [`Self::unresolvable_circle_code`].
    pub(super) fn unresolvable_circle(&mut self, g: Id<GNode>, h: [Id<Bond>; 3]) -> bool {
        let t = h.map(|x| self.d_nodes[self.bonds[x].d_node].kind.0);
        if t.iter().any(|&k| k == MIDSTAR_END || k == MIDSTAR_CEN) {
            not_in_slice("the midpoint stars of DCM2_unresolvable_circle", 0xb6_5ac0, "B.4");
        }
        if t[1] == TYPE_75 || t[2] == TYPE_75 {
            return true;
        }
        if t[0] == TYPE_75 {
            return false;
        }
        let o = h.map(|x| self.other_node(x));
        if o.iter().any(|&x| self.an_alias_parametric(x)) {
            not_in_slice(
                "the alias parametric partners of DCM2_unresolvable_circle (LABEL_10)",
                0xb6_5bdd,
                "B.3",
            );
        }
        let alias = |x: Id<GNode>| self.geometry(x).kind.class_alias().0;
        let mut code = alias(o[0])
            .wrapping_mul(784)
            .wrapping_add(alias(o[1]).wrapping_mul(28))
            .wrapping_add(alias(o[2]));
        for (x, part) in h.into_iter().zip(TO_CENTRE) {
            if self.would_be_to_circle_centre(x, g) {
                code = code.wrapping_add(part);
            }
        }
        if t.contains(&EQUAL_RADIUS) {
            return false;
        }
        self.unresolvable_circle_code(g, h, code, t, o)
    }

    /// The switch of `DCM2_unresolvable_circle` (0xb65ac0, the decompiled lines 236 to 453) for the code `code`, the
    /// d node types `t`, and the partners `o` of the bonds `h` of the circle `g`. O(b) in the bonds of the partners,
    /// plus the root.
    ///
    /// R is `DCM2_variable_circle_set_g_g_g_root(g, h1, h2, h3, null, true, null) == −1`
    /// ([`Self::variable_circle_set_g_g_g_root`]), and C(a, b) is `DCM2_g_node::concentric(a, b)`. With t1 to t3 the
    /// types of the three d nodes and o1 to o3 the partners:
    ///
    /// - 0: `true` if C(o1, o2), C(o1, o3), or C(o2, o3). Else R. The codes 1, 28, and 784 test only C(o1, o2),
    ///   C(o1, o3), and C(o2, o3).
    /// - A code with two bonds that are not to the centre and a bond to the centre: R if the two types agree with the
    ///   table of the code (for example 614656: t2 = t3 = 6), else `true`.
    /// - A code with a point, a line, and a line: `cp_pl_l_unresolvable`, `cp_pp_l_unresolvable`, or
    ///   `cp_ll_l_unresolvable` of the bonds in the sequence of the code. `true` if it is `true`, else R.
    /// - Each other code: R.
    ///
    /// # Panics
    ///
    /// For the codes of `cp_pp_l_unresolvable` (0xb64b60) and `cp_ll_l_unresolvable` (0xb64340), which are not
    /// ported (task K.5). As [`Self::cp_pl_l_unresolvable`] and [`Self::variable_circle_set_g_g_g_root`].
    fn unresolvable_circle_code(
        &mut self,
        g: Id<GNode>,
        h: [Id<Bond>; 3],
        code: i32,
        t: [i32; 3],
        o: [Id<GNode>; 3],
    ) -> bool {
        let [h1, h2, h3] = h;
        let [t1, t2, t3] = t;
        let pp_l = |_: [Id<Bond>; 3]| -> bool {
            not_in_slice("cp_pp_l_unresolvable of DCM2_unresolvable_circle", 0xb6_4b60, "K.5")
        };
        let ll_l = |_: [Id<Bond>; 3]| -> bool {
            not_in_slice("cp_ll_l_unresolvable of DCM2_unresolvable_circle", 0xb6_4340, "K.5")
        };
        // `true` without the root, or `false` for the root.
        let early = match code {
            0 => self.concentric(o[0], o[1]) || self.concentric(o[0], o[2]) || self.concentric(o[1], o[2]),
            1 => self.concentric(o[0], o[1]),
            28 => self.concentric(o[0], o[2]),
            784 => self.concentric(o[1], o[2]),
            614_656 => !(t3 == 6 && t2 == 6),
            614_657 => !(t2 == 6 && t3 == 7),
            614_684 => !(t3 == 6 && t2 == 7),
            615_440 => pp_l([h2, h3, h1]),
            615_441 => self.cp_pl_l_unresolvable([h2, h3, h1]),
            615_468 => self.cp_pl_l_unresolvable([h3, h2, h1]),
            615_469 => ll_l([h2, h3, h1]),
            1_229_312 => !(t1 == 6 && t3 == 6),
            1_229_313 => !(t1 == 6 && t3 == 7),
            1_229_340 => pp_l([h1, h3, h2]),
            1_229_341 => self.cp_pl_l_unresolvable([h1, h3, h2]),
            1_230_096 => !(t1 == 7 && t3 == 6),
            1_230_124 => self.cp_pl_l_unresolvable([h3, h1, h2]),
            1_230_125 => ll_l([h1, h3, h2]),
            2_458_624 => !(t2 == 6 && t1 == 6),
            2_458_625 => pp_l([h1, h2, h3]),
            2_458_652 => !(t1 == 6 && t2 == 7),
            2_458_653 => self.cp_pl_l_unresolvable([h1, h2, h3]),
            2_459_408 => !(t2 == 6 && t1 == 7),
            2_459_409 => self.cp_pl_l_unresolvable([h2, h1, h3]),
            2_459_437 => ll_l([h1, h2, h3]),
            _ => false,
        };
        early || self.variable_circle_set_g_g_g_root(g, h, true) == -1
    }

    /// `cp_pl_l_unresolvable(a1, a2, a3)` (0xb64860, a `constprop` clone with no g node) of the bonds of a point
    /// `a1`, a tangent line `a2`, and a line through the centre `a3`. O(1) for the paths of the port.
    ///
    /// 1. `false` unless `a1` has the type 6 or 7, `a2` the type 7, and `a3` the type 6.
    /// 2. `false` unless the two lines are `perpendicular`.
    /// 3. A partner of `a1` that is not a point or a circle gives `false`.
    ///
    /// # Panics
    ///
    /// For a point or a circle partner of `a1` with two perpendicular lines: the walks of its COINCIDENT and TANGENT
    /// bonds (`store_all_bonds`) come with task K.5.
    pub(super) fn cp_pl_l_unresolvable(&self, a: [Id<Bond>; 3]) -> bool {
        let kind = |x: Id<Bond>| self.d_nodes[self.bonds[x].d_node].kind.0;
        if !matches!(kind(a[0]), 6 | 7) || kind(a[1]) != 7 || kind(a[2]) != 6 {
            return false;
        }
        let (p, tangent, centre) = (self.other_node(a[0]), self.other_node(a[1]), self.other_node(a[2]));
        if !self.perpendicular(tangent, centre) {
            return false;
        }
        let k = self.geometry(p).kind;
        if k == GeometryKind::POINT {
            not_in_slice("the COINCIDENT walk of cp_pl_l_unresolvable", 0xb6_4952, "K.5");
        }
        if is_circle(k) {
            not_in_slice("the TANGENT walk of cp_pl_l_unresolvable", 0xb6_48c0, "K.5");
        }
        false
    }

    /// The root of a variable circle `g` with the three bonds `h`: `DCM2_variable_circle_set_g_g_g_root(g, h1, h2,
    /// h3, null, test, null)` (0x9474c0). O(b) in the bonds of the partners, plus the root function.
    ///
    /// 1. A third d node of the type 46 (`PARAMETER_VALUE`) goes to `var_circ_with_param_root`.
    /// 2. A solver of three bonds (the constructor `(3, null)`, 0x58a880) with the geometry of `g`
    ///    ([`GeometrySolver::set_geometry`]). Each bond comes from the loader with the node `g` and no value
    ///    ([`Self::load_into_bond_with_node`]). The star set is null, thus the copies of the geometries are not used.
    /// 3. With the aliases a of the partners: a curve (3) goes to the tests of `dont_change`, unless no alias is 3,
    ///    or the aliases are (3, 0, 0) or (0, 3, 0).
    /// 4. `add_support_relationships` ([`Self::add_support_relationships`]) for the bonds (1, 2), (1, 3), and (2, 3).
    ///    The entries go to [`GeometrySolver::support_relationships`]. An error of a pair makes that list the error:
    ///    the port then does not know the list, and the root functions of the port do not read it.
    /// 5. The root of the solver ([`GeometrySolver::root`]). The copies of the dimension data go back to the d nodes.
    ///
    /// # Panics
    ///
    /// For the type 46 and for the curves (task B.3), and as the functions of the steps.
    pub(crate) fn variable_circle_set_g_g_g_root(&mut self, g: Id<GNode>, h: [Id<Bond>; 3], test: bool) -> i32 {
        if self.d_nodes[self.bonds[h[2]].d_node].kind.0 == PARAMETER_VALUE {
            not_in_slice(
                "var_circ_with_param_root of DCM2_variable_circle_set_g_g_g_root",
                0x94_7818,
                "B.3",
            );
        }
        let bonds: Vec<BondData<'_>> = h
            .iter()
            .map(|&x| self.load_into_bond_with_node(x, g, false).0)
            .collect();
        let mut solver = GeometrySolver::new(bonds);
        solver.apply = true;
        solver.translate_only = true;
        solver.set_geometry(SolverGeometry::Other(Box::new(self.bond_geometry(g))));
        let alias = [0, 1, 2].map(|i| solver.bonds[i].gm_alias_f().0);
        let plain = !alias.contains(&CURVE) || alias == [CURVE, 0, 0] || alias == [0, CURVE, 0];
        if !plain {
            not_in_slice(
                &format!(
                    "the curve partners (the aliases {alias:?}, the test flag {test}) of \
                     DCM2_variable_circle_set_g_g_g_root"
                ),
                0x94_7798,
                "B.3",
            );
        }
        for (i, j) in [(0, 1), (0, 2), (1, 2)] {
            match self.add_support_relationships(h[i], h[j]) {
                Ok(Some((kind, value))) => {
                    if let Ok(list) = &mut solver.support_relationships {
                        for (bond, other) in [(i, j), (j, i)] {
                            list.push(SupportRelationship {
                                bond,
                                other,
                                kind,
                                value,
                            });
                        }
                    }
                }
                Ok(None) => {}
                Err(reason) => {
                    if solver.support_relationships.is_ok() {
                        solver.support_relationships = Err(reason);
                    }
                }
            }
        }
        let root = solver.root();
        let data = [0, 1, 2].map(|i| solver.bonds[i].dimension);
        for (x, d) in h.into_iter().zip(data) {
            self.store_bond_roots(x, d);
        }
        root
    }

    /// The relationship of two bonds of a node: `DCM2_g_node::add_support_relationships(h1, h2, b1, b2)` (0x904cf0).
    /// The result is the type and the value of the two entries that the original adds (`b1` gets `b2`, then `b2`
    /// gets `b1`), or `None`. O(b) in the bonds of the partners.
    ///
    /// 1. `None` unless each d node has the type 6 or 7, or is a rigid (v node +232, bit 0) DISTANCE.
    /// 2. With p1 and p2 the partners: COINCIDENT if `all_coincident_to(p1, p2)`, or if the identity class of p1
    ///    (+144) is more than 0 and is the class of p2.
    /// 3. Else TANGENT if [`Self::all_tangent_to`] of p1 and p2.
    /// 4. Else, with the two direction classes ([`Self::direction_class`]): `None` if one is null, PARALLEL for one
    ///    class, and else ANGLE with the value of the d node (slot 95, [`Self::solved_value`]) of the bond of
    ///    `DCM2_type_class::constrained(c1, c2, ANGLE, false, false, true)`, or `None` with no bond.
    ///
    /// Measured with `gdb` in `x2_comsol_model1` (step 762): the bonds (1, 3) give COINCIDENT, and the other two pairs
    /// give no entry.
    ///
    /// # Errors
    ///
    /// If step 4 reads the type classes of a make that stopped ([`Self::direction_class`]), and for the stop of
    /// `DCM2_type_class::constrained` (`offset_constrained`, task B.5).
    pub(crate) fn add_support_relationships(
        &self,
        h1: Id<Bond>,
        h2: Id<Bond>,
    ) -> Result<Option<(ConstraintKind, Option<f64>)>, String> {
        let fits = |x: Id<Bond>| {
            let d = &self.d_nodes[self.bonds[x].d_node];
            matches!(d.kind.0, 6 | 7) || (d.rigid && d.kind == ConstraintKind::DISTANCE)
        };
        if !fits(h1) || !fits(h2) {
            return Ok(None);
        }
        let (p1, p2) = (self.other_node(h1), self.other_node(h2));
        let class = self.g_nodes[p1].identity_class;
        if self.all_coincident_to(p1, p2) || (class > 0 && class == self.g_nodes[p2].identity_class) {
            return Ok(Some((ConstraintKind::COINCIDENT, None)));
        }
        if self.all_tangent_to(p1, p2) {
            return Ok(Some((ConstraintKind::TANGENT, None)));
        }
        let Some(c1) = self.direction_class(p1)? else {
            return Ok(None);
        };
        let Some(c2) = self.direction_class(p2)? else {
            return Ok(None);
        };
        if c1 == c2 {
            return Ok(Some((ConstraintKind::PARALLEL, None)));
        }
        let found = self.constrained_by(c1, c2, ConstraintKind::ANGLE.0)?;
        Ok(found.map(|x| (ConstraintKind::ANGLE, Some(self.solved_value(self.bonds[x].d_node)))))
    }

    /// `DCM2_g_node::all_tangent_to(a1, null, null)` (0x5f2710) on `g`: `true` if one TANGENT bond of `g` goes to a
    /// node in the identity class (+144) of `a1`, with a class more than 0. O(b) in the bonds of `g` and of its
    /// identical nodes.
    ///
    /// The original puts the TANGENT bonds on a stack with `store_all_bonds(7, stack, null)` (0x5ecc80,
    /// [`Self::store_all_bonds_of_kind`]). With the null arguments, it reads the stack from the bottom, and the first
    /// bond in the class gives `true`, because its d node (h +56) is not null.
    #[must_use]
    pub(crate) fn all_tangent_to(&self, g: Id<GNode>, a1: Id<GNode>) -> bool {
        let mut stack = Vec::new();
        self.store_all_bonds_of_kind(g, ConstraintKind::TANGENT, None, &mut stack);
        let class = self.g_nodes[a1].identity_class;
        stack.iter().any(|&x| {
            let c = self.g_nodes[self.other_node(x)].identity_class;
            c > 0 && c == class
        })
    }

    /// `DCM2_g_node::direction_class()` (0xb37320): the direction class of `g` in the active types table of its
    /// partition, or `None`. O(1).
    ///
    /// # Errors
    ///
    /// If the make of the types tables of the partition of `g` stopped (`TypesTables::unported`): the result is not
    /// known.
    pub(crate) fn direction_class(&self, g: Id<GNode>) -> Result<Option<Id<TypeClass>>, String> {
        let p = self.partition_of(g);
        let tt = self.active_tt(p);
        if let Some(reason) = self.type_classes.tables.get(&(p, tt)).and_then(|t| t.unported.as_ref()) {
            return Err(format!(
                "DCM2_g_node::direction_class (0xb37320) reads the type classes, but the make of the classes stopped \
                 at {reason}"
            ));
        }
        Ok(self.type_classes.type_class_unchecked(g, GComp::DIRECTION, tt))
    }
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::model::kinds::ConstraintKind;
    use crate::system::System;
    use crate::system::nodes::{Bond, GNode};
    use crate::system::test_app::{Shape, TestApp};
    use crate::system::type_classes::TypesTables;

    /// The arc of `x2_comsol_model1` (step 762): the circle 1, its centre point 2 with a CONCENTRIC, the line 3
    /// through the centre (a COINCIDENT of the centre), the tangent line 4, and the point 5 on the circle and on the
    /// line 3. The result is the system, the nodes, and the three bonds of the stack (the bond of the centre point to
    /// the line 3, the bond of the circle to the line 4, and the bond of the circle to the point 5).
    fn arc() -> (System<TestApp>, [Id<GNode>; 5], [Id<Bond>; 3]) {
        arc_with([
            Shape::Circle([1.8, 1.05], 0.6),
            Shape::Point([1.8, 1.05]),
            Shape::Line([1.8, 1.05], [0.17, 0.98]),
            Shape::Line([2.0, 0.0], [0.39, 0.92]),
            Shape::Point([1.9, 1.64]),
        ])
    }

    /// The nodes and the constraints of [`arc`] with the five shapes `shapes` (the circle 1 to the point 5).
    fn arc_with(shapes: [Shape; 5]) -> (System<TestApp>, [Id<GNode>; 5], [Id<Bond>; 3]) {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        for (a, shape) in (1..).zip(shapes) {
            s.app.shapes.insert(a, shape);
        }
        let n = [1, 2, 3, 4, 5].map(|a| s.add_g(AppPtr::from_addr(a)).expect("add_g gives a node"));
        let add = |s: &mut System<TestApp>, a: usize, kind: DType, x: Id<GNode>, y: Id<GNode>| {
            s.app.dimensions.insert(a, (kind, 0.0));
            let d = s.add_d(AppPtr::from_addr(a), x, y).expect("add_d gives a node");
            s.d_nodes[d].rows = 1;
            s.d_nodes[d].bonds[0]
        };
        let _ = add(&mut s, 10, DType::Concentric, n[0], n[1]);
        let centre = add(&mut s, 11, DType::Coincident, n[1], n[2]);
        let tangent = add(&mut s, 12, DType::Tangent, n[0], n[3]);
        let point = add(&mut s, 13, DType::Coincident, n[0], n[4]);
        let _ = add(&mut s, 14, DType::Coincident, n[4], n[2]);
        (s, n, [centre, tangent, point])
    }

    /// The arc with the line 3 of the centre on the x axis, the tangent line 4 through the origin at 45 degrees, and
    /// the point 5 at `p`. A circle with its centre (t, 0) on the line 3 and tangent to the line 4 has the radius
    /// |t|·sin 45°. Through (x, y) the condition is t²/2 − 2x·t + x² + y² = 0, with the discriminant 2x² − 2y². Thus
    /// a circle exists only if |y| ≤ |x|. The circle and its centre point have one identity class, as in
    /// `x2_comsol_model1`: thus only the bond of the centre is to the centre (+129). The roots of the three d nodes are
    /// 0, with the signs (0, 0, 1): thus the two signed distances of `DCM2_r_cp_pl_l` are 0 and do not move the circle.
    fn crossing(p: [f64; 2]) -> (System<TestApp>, [Id<GNode>; 5], [Id<Bond>; 3]) {
        let half = std::f64::consts::FRAC_1_SQRT_2;
        let (mut s, n, h) = arc_with([
            Shape::Circle([1.0, 0.0], half),
            Shape::Point([1.0, 0.0]),
            Shape::Line([0.0, 0.0], [1.0, 0.0]),
            Shape::Line([0.0, 0.0], [half, half]),
            Shape::Point(p),
        ]);
        s.g_nodes[n[0]].identity_class = 3;
        s.g_nodes[n[1]].identity_class = 3;
        for x in h {
            let d = s.bonds[x].d_node;
            s.d_nodes[d].circle_roots = [0; 2];
        }
        (s, n, h)
    }

    #[test]
    fn the_switch_gives_true_before_the_root_or_the_result_of_the_root() {
        // The root of `crossing([0.5, 0.2])` is not −1, thus R is false.
        let (mut s, n, h) = crossing([0.5, 0.2]);
        let o = h.map(|x| s.other_node(x));
        let code = |s: &mut System<TestApp>, code, t| s.unresolvable_circle_code(n[0], h, code, t, o);
        // The code 614656 needs t2 = t3 = 6 for the root.
        assert!(!code(&mut s, 614_656, [6, 6, 6]));
        assert!(code(&mut s, 614_656, [6, 7, 6]));
        assert!(code(&mut s, 2_458_624, [7, 6, 6]));
        // The codes 0 and 1 give `true` for concentric partners, else R.
        assert!(!code(&mut s, 0, [6, 7, 6]));
        assert!(!code(&mut s, 1, [6, 7, 6]));
        for x in [o[0], o[1]] {
            s.g_nodes[x].classes[1] = 5;
        }
        assert!(code(&mut s, 0, [6, 7, 6]));
        assert!(code(&mut s, 1, [6, 7, 6]));
        assert!(!code(&mut s, 784, [6, 7, 6]));
        // A code that the switch does not have gives R.
        assert!(!code(&mut s, 3, [6, 7, 6]));
    }

    #[test]
    fn the_code_615468_gives_true_only_without_a_circle() {
        // The code 615468: the centre to the line 3 (614656 + 784), the tangent line 4 (28), and the point 5 (0).
        // The lines are not perpendicular, thus `cp_pl_l_unresolvable` is false and the root decides.
        let (mut s, n, h) = crossing([0.5, 0.2]);
        assert!(s.would_be_to_circle_centre(h[0], n[0]));
        assert!(!s.would_be_to_circle_centre(h[1], n[0]) && !s.would_be_to_circle_centre(h[2], n[0]));
        assert!(!s.cp_pl_l_unresolvable([h[2], h[1], h[0]]));
        assert!(s.variable_circle_set_g_g_g_root(n[0], h, true) >= 0);
        assert!(!s.unresolvable_circle(n[0], h));
        // The point (0.5, 0.5) on the tangent line: e = 0, the discriminant is 0.125 − 0.125, thus one double root and
        // two equal centres. The root is 4 + 1 + 1 (the second centre is not farther than the first). (f1 − c) · u3 =
        // −0.5 and (m2 − f2) × u2 = √½ do not add 8 or 16.
        let (mut s, n, h) = crossing([0.5, 0.5]);
        assert_eq!(s.variable_circle_set_g_g_g_root(n[0], h, true), 6);
        assert!(!s.unresolvable_circle(n[0], h));
        // The point (0.2, 1): |y| > |x|, thus no circle, the root −1, and an unresolvable circle.
        let (mut s, n, h) = crossing([0.2, 1.0]);
        assert_eq!(s.variable_circle_set_g_g_g_root(n[0], h, true), -1);
        assert!(s.unresolvable_circle(n[0], h));
        // An EQUAL_RADIUS d node gives `false` before the code.
        let (mut s, n, h) = crossing([0.2, 1.0]);
        let d = s.bonds[h[2]].d_node;
        s.d_nodes[d].kind = ConstraintKind(12);
        assert!(!s.unresolvable_circle(n[0], h));
    }

    #[test]
    fn the_code_615441_reads_the_partner_of_the_alias_0_second() {
        // The bonds of the centre (the line 3), of the point 5, and of the tangent line 4: 614656 + 784 + 0 + 1.
        let (mut s, n, h) = crossing([0.2, 1.0]);
        let order = [h[0], h[2], h[1]];
        assert!(s.would_be_to_circle_centre(order[0], n[0]));
        assert!(!s.cp_pl_l_unresolvable([order[1], order[2], order[0]]));
        assert_eq!(s.variable_circle_set_g_g_g_root(n[0], order, true), -1);
        assert!(s.unresolvable_circle(n[0], order));
        // Through the point (0.5, 0.2), a circle exists, thus the root is not −1 and the result is `false`.
        let (mut s, n, h) = crossing([0.5, 0.2]);
        let order = [h[0], h[2], h[1]];
        assert!(s.variable_circle_set_g_g_g_root(n[0], order, true) >= 0);
        assert!(!s.unresolvable_circle(n[0], order));
    }

    #[test]
    fn the_direction_class_of_a_make_that_stopped_is_an_error() {
        let (mut s, n, _) = arc();
        assert_eq!(s.direction_class(n[2]), Ok(None));
        let p = s.partition_of(n[2]);
        let tt = s.active_tt(p);
        let tables = TypesTables {
            unported: Some("a case of the make (0x1, task X.1)".to_owned()),
            ..TypesTables::default()
        };
        s.type_classes.tables.insert((p, tt), tables);
        let reason = s.direction_class(n[2]).expect_err("the make stopped");
        assert!(
            reason.contains("direction_class (0xb37320)") && reason.contains("a case of the make (0x1, task X.1)"),
            "{reason}"
        );
    }

    #[test]
    fn the_lines_that_are_not_perpendicular_give_false() {
        let (mut s, n, h) = arc();
        assert!(!s.cp_pl_l_unresolvable([h[2], h[1], h[0]]));
        // The type of the first bond must be 6 or 7.
        assert!(!s.cp_pl_l_unresolvable([h[1], h[2], h[0]]));
        s.g_nodes[n[3]].classes[0] = 3;
        s.g_nodes[n[2]].classes[0] = -3;
        let stop = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
            s.cp_pl_l_unresolvable([h[2], h[1], h[0]])
        }));
        let text = *stop.expect_err("a panic").downcast::<String>().expect("a text");
        assert!(text.contains("the COINCIDENT walk of cp_pl_l_unresolvable"), "{text}");
    }

    #[test]
    fn a_coincident_partner_gives_a_coincident_relationship() {
        // `all_coincident_to` finds the COINCIDENT of the line 3 to the point 5 only with an identity class.
        let (mut s, n, h) = arc();
        assert!(!s.all_coincident_to(n[2], n[4]));
        s.g_nodes[n[4]].identity_class = 7;
        assert_eq!(
            s.add_support_relationships(h[0], h[2]),
            Ok(Some((ConstraintKind::COINCIDENT, None)))
        );
        // The identity class of the two partners also gives COINCIDENT.
        s.g_nodes[n[2]].identity_class = 4;
        s.g_nodes[n[3]].identity_class = 4;
        assert_eq!(
            s.add_support_relationships(h[0], h[1]),
            Ok(Some((ConstraintKind::COINCIDENT, None)))
        );
    }

    #[test]
    fn a_tangent_partner_gives_a_tangent_relationship() {
        let (mut s, n, h) = arc();
        assert!(!s.all_tangent_to(n[0], n[3]), "no identity class");
        s.g_nodes[n[3]].identity_class = 2;
        assert!(s.all_tangent_to(n[0], n[3]));
        // The point 5 has no TANGENT.
        assert!(!s.all_tangent_to(n[4], n[3]));
        // The bonds of a TANGENT and of a COINCIDENT of the circle: with the point 5 in the identity class of the
        // circle, the line 4 has a TANGENT to that class.
        s.g_nodes[n[4]].identity_class = 9;
        s.g_nodes[n[0]].identity_class = 9;
        assert_eq!(
            s.add_support_relationships(h[1], h[2]),
            Ok(Some((ConstraintKind::TANGENT, None)))
        );
    }

    #[test]
    fn a_distance_that_is_not_rigid_gives_no_relationship() {
        let (mut s, n, h) = arc();
        s.app.dimensions.insert(20, (DType::Distance, 1.0));
        let d = s.add_d(AppPtr::from_addr(20), n[0], n[1]).expect("add_d gives a node");
        let x = s.d_nodes[d].bonds[0];
        assert_eq!(s.add_support_relationships(x, h[1]), Ok(None));
        s.d_nodes[d].rigid = true;
        s.g_nodes[n[1]].identity_class = 5;
        s.g_nodes[n[3]].identity_class = 5;
        assert_eq!(
            s.add_support_relationships(x, h[1]),
            Ok(Some((ConstraintKind::COINCIDENT, None)))
        );
    }
}
