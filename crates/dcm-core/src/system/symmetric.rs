//! SYMMETRIC (9): the d node `DCM2_symmetric_d_node` of two geometries and an axis (task B.4).
//!
//! The d node has the usual two bonds on g1 and g2. The axis g3 is at +312, with a `DCM2_hx_node` at +304, not a
//! bond. The add on three geometries (0x642db0) measures the root of a new SYMMETRIC d node with
//! `set_symmetric_root_number` (0x401a30).

use dcm_frustum::app::Application;

use d3u::geom::Vec2;

use super::System;
use super::nodes::{Bond, DNode, GNode};
use super::statuses::worse_d_node_status;
use crate::construct::bond::BondData;
use crate::construct::dispatch::GeometrySolver;
use crate::model::arena::Id;
use crate::model::kinds::ConstraintKind;
use crate::model::list::nodes_of;
use crate::model::transform::Transform2d;
use crate::model::view::{ViewModelMode, view_state};

/// The bond type of a symmetry with its axis as the third end (+92 of the bond data).
const SYMMETRY_BOND: ConstraintKind = ConstraintKind(40);

impl<F: Application> System<F> {
    /// `DCM2_symmetric_d_node::activate(a1)` (slot 52, 0x4003a0). O(1).
    ///
    /// The function does not call the base `activate` (0x414b30). It counts the dimension in the global data of the
    /// partition (`count_dimension`), and then calls slot 89 (`prepare_for_resolve(a1, 0, 0)`, 0x413700) if the
    /// symmetry star (+320) is null. The port calls it as `activate(true)`: refer to
    /// [`Self::prepare_symmetric_for_resolve`].
    pub(crate) fn activate_symmetric(&mut self, d: Id<DNode>) {
        let p = self.partition_of_d(d);
        let kind = self.d_nodes[d].kind.0;
        self.partitions[p].global_data.count_dimension(kind);
        if self.d_nodes[d].star.is_none() {
            self.prepare_symmetric_for_resolve(d, true);
        }
    }

    /// `DCM2_g_node::make_constraint(g2, SYMMETRIC, list, axis, true, null, true, NOT_SPECIFIED, 3, false)`
    /// (0x5f0ff0) on `g1`: an internal SYMMETRIC d node of `g1` and `g2` with the axis `axis`, at the head of `list`.
    /// Return the d node. O(1) plus the star.
    ///
    /// 1. `DCM2_symmetric_d_node(null, g1, g2, axis, list, null, false, 3)` (0x40df50): the d node constructor with no
    ///    dimension and the next creation number ([`Self::construct_plain_d_node`]), the hx node of the axis (+304
    ///    and +312), null at +320 thru +351 (the star and the equal radii), and the component 3 at +352. The d node is
    ///    in a system dimension list, thus `DCM2_d_node::system` is true, and the axis does not get the d node as an
    ///    application d node.
    /// 2. Slot 39 (`just_constructed`, the base 0x412f50), and dd +72 gets `NOT_SPECIFIED`.
    /// 3. Slot 51 (`initialise(false, true, false)`, the base 0x414740). Its activate (slot 52, 0x4003a0) calls
    ///    `prepare_for_resolve` (0x413700), because the d node has no star: refer to
    ///    [`Self::prepare_symmetric_for_resolve`].
    /// 4. The flag word +296 has no bit 0, thus no `prune_identity_class`. The alignment is `NOT_SPECIFIED`, thus no
    ///    `DCM2_pp_alignment_handler::add_constraint`.
    ///
    /// # Panics
    ///
    /// As [`Self::prepare_symmetric_for_resolve`].
    pub(crate) fn make_symmetric_constraint(
        &mut self,
        g1: Id<GNode>,
        g2: Id<GNode>,
        axis: Id<GNode>,
        list: Id<crate::model::list::NodeList<DNode>>,
    ) -> Id<DNode> {
        let d = self.construct_plain_d_node(g1, g2, ConstraintKind::SYMMETRIC, list);
        self.d_nodes[d].extra[0] = Some(axis);
        self.just_constructed(d);
        self.initialise_d_node_with(d, Some(false));
        d
    }

    /// `DCM2_symmetric_d_node::erase_equal_radii()` (0x40e330): slot 21 (`erase`) of the internal equal radius d
    /// nodes at +328 and then +336, and null into the two fields. O(b) in the bonds of the two circles.
    ///
    /// The d nodes are in the system dimension list, thus the erase is [`Self::erase_between_fixed`].
    pub(crate) fn erase_symmetric_equal_radii(&mut self, d: Id<DNode>) {
        let Some(radii) = self.symmetric_equal_radii.remove(&d) else {
            return;
        };
        for radius in radii.into_iter().flatten() {
            self.erase_between_fixed(radius);
        }
    }

    /// `DCM2_symmetric_d_node::set_root_number(ref)` (slot 60, 0x401a30). O(1).
    ///
    /// 1. `DCM2_temp_view_model_mode(g2, globals, 0, ref == 0)` (0xb848b0): with the reference 0, the mode 0 sets
    ///    the state 11, because the manager globals byte +28 is 0. With another reference, the constructor changes
    ///    nothing. The destructor sets the old state again.
    /// 2. The bond data `DCM2_bond_data(G1, G2, dd, true, 0.0, null)` (0x2bbcb0): the geometry of the first bond
    ///    moves, and the geometry of the second bond is the partner. Then the type (+92) becomes 40, and the third end
    ///    (+48) becomes the axis (slot 287, `symmetry_axis`, gives +312).
    /// 3. `DCM2_geometry_solver(bond, null)` and `root()` (0x58def0): `root_from_one` goes to
    ///    `root_from_one_three_ended` (0x58bf00). The result is not used. A root function that calls `set_root` writes
    ///    the roots of the dimension data: lines and curves do, points and circles do not.
    ///
    /// # Panics
    ///
    /// If the d node has no axis, and for the root functions of other tasks (an ellipse: task B.3).
    pub(crate) fn set_symmetric_root_number(&mut self, d: Id<DNode>, reference: i32) {
        let axis = self.d_nodes[d].extra[0].expect("a SYMMETRIC d node has its axis at +312");
        let old = self.globals.apply_state;
        if reference == 0 {
            self.globals.apply_state = view_state(ViewModelMode(0), old, false, 0);
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let mut b = BondData::new(
            Some(self.bond_geometry(g1)),
            Some(self.bond_geometry(g2)),
            Some(self.d_nodes[d].data),
            true,
            0.0,
            None,
            self.bond_globals(),
        );
        b.kind = SYMMETRY_BOND;
        b.third = Some(self.bond_geometry(axis));
        let mut solver = GeometrySolver::new(vec![b]);
        let _ = solver.root();
        if let Some(data) = solver.bonds[0].dimension {
            self.d_nodes[d].data = data;
        }
        self.globals.apply_state = old;
    }

    /// `DCM2_symmetric_d_node::compute_output_status(s)` (slot 42, 0x401890). The result is the new public status
    /// (+216). O(1).
    ///
    /// 1. The base `DCM2_v_node::compute_output_status` (0xb85600): `DCM2_worse_d_node_status(+216, s)`.
    /// 2. With a star (+320, slot 288): the worse of the result and `DCM2_star_node::d_status` of the star
    ///    ([`star_d_status`] of its internal status).
    /// 3. The v nodes at +328 and then +336 (the internal equal radius d nodes of two circles,
    ///    [`System::symmetric_equal_radii`]) add their `dcm_status` ([`Self::d_dcm_status`]).
    #[must_use]
    pub fn symmetric_compute_output_status(&self, d: Id<DNode>, s: i32) -> i32 {
        let mut status = worse_d_node_status(self.d_nodes[d].status, s);
        if let Some(star) = self.d_nodes[d].star {
            status = worse_d_node_status(star_d_status(self.s_status(star)), status);
        }
        let radii = self.symmetric_equal_radii.get(&d).copied().unwrap_or_default();
        for radius in radii.into_iter().flatten() {
            status = worse_d_node_status(self.d_dcm_status(radius), status);
        }
        status
    }

    /// `DCM2_symmetric_d_node::satisfied(1, 0, 0)` (slot 107, 0x401960). O(1).
    ///
    /// With g1 and g2 the nodes of the two bonds and A the axis (+312): a geometry of the type 4 at g1 gives `true`.
    /// Else `DCM2_geometries_component_symmetric(g1, g2, A, +352, L, MG +96)` (0x5ca540) with the component 3 gives
    /// [`geometries_symmetric`] (0x5c9eb0) with L the linear resolution (manager globals +88) and the angular
    /// resolution (+96). Then a `true` result asks slot 183 ([`Self::symmetric_pp_alignment_satisfied`]).
    ///
    /// # Panics
    ///
    /// For a component other than 3, and for the geometry types of `DCM2_geometries_symmetric` that the port does not
    /// have (the parametric curves and the types 5 and 6): task B.4.
    #[must_use]
    pub fn symmetric_satisfied(&self, d: Id<DNode>) -> bool {
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let axis = self.d_nodes[d].extra[0].expect("a SYMMETRIC d node has its axis at +312");
        if self.geometry(g1).kind.0 == 4 {
            return true;
        }
        let (k1, k2) = (self.geometry(g1).kind, self.geometry(g2).kind);
        let view = self.bond_globals().view;
        let r = self.globals.resolutions;
        let symmetric = geometries_symmetric(
            &self.bond_geometry(g1),
            &self.bond_geometry(g2),
            &self.bond_geometry(axis),
            r.linear,
            r.angular,
            &view,
        )
        .unwrap_or_else(|| {
            panic!(
                "DCM2_geometries_symmetric (0x5c9eb0) of the types {} and {} comes with task B.4",
                k1.0, k2.0
            )
        });
        symmetric && self.symmetric_pp_alignment_satisfied(d)
    }

    /// `DCM2_symmetric_d_node::pp_alignment_satisfied()` (slot 183, 0x85bd40): `true` if the flag 0x40 (the
    /// alignment is specified) of the dimension data is clear. O(1).
    ///
    /// With the flag 0x40: the directions d1 of g1 and d2 of g2 (slot 172 with `(true, true)`), and r =
    /// `DCM2_gm_reflect_dir(d1, axis)` (slot 52 of the axis with `(true, true)`). With R the root 1 of the dimension
    /// data and m = r · d2: R − 1 < 0 gives `false`. Else with b = (R − 1) & 1, m > −A (A the angular resolution)
    /// gives `false` for b = 1, and m ≤ −A (also a NaN) gives `false` for b = 0. Else the result is `true`.
    #[must_use]
    pub fn symmetric_pp_alignment_satisfied(&self, d: Id<DNode>) -> bool {
        if self.d_nodes[d].data.flags & 0x40 == 0 {
            return true;
        }
        let view = self.bond_globals().view;
        let [h1, h2] = self.d_nodes[d].bonds;
        let d1 = self.bond_geometry(self.bonds[h1].g_node).direction(&view);
        let d2 = self.bond_geometry(self.bonds[h2].g_node).direction(&view);
        let axis = self.d_nodes[d].extra[0].expect("a SYMMETRIC d node has its axis at +312");
        let r =
            crate::construct::three_ended::reflect_dir(d1, self.bond_geometry(axis).line_direction(&view, true, true));
        let root = self.d_nodes[d].data.root(1) - 1;
        let m = r.dot(d2);
        if root < 0 {
            return false;
        }
        let odd = root & 1 != 0;
        if m > -self.globals.resolutions.angular {
            !odd
        } else {
            odd
        }
    }

    /// The alignment of a SYMMETRIC d node in `DCM2_frustum_wrapper::dimension_alignment` (0x55d590): the type 9
    /// asks `DCM_symmetry_alignment` (application frustum slot +752, 0x548740) in place of `dimension_alignment`. The
    /// result is the answer if it is 1, 2, or 3, else 0. O(1).
    ///
    /// The base `set_dimension_properties` (0x406850) sets the flag 0x2000000 for a SYMMETRIC with a line or an
    /// ellipse as its first end. Thus a SYMMETRIC of two lines asks this function in each full cache refresh.
    ///
    /// The wrapper asks a different object (the manager globals +344, slot +688) if bit 0x20 of the dimension flags
    /// (+120) is set. The port does not have that object.
    ///
    /// # Panics
    ///
    /// For bit 0x20 of the dimension flags: task B.4.
    pub(crate) fn symmetry_alignment_of(&self, ad: dcm_types::AppPtr, flags: u32) -> i32 {
        // The flag 0x20: slot 86 of the profile manager in place of the application frustum.
        let a = if flags & 0x20 != 0 {
            self.pgm_frustum_manager(0x55_d590).pgm_dimension_alignment(86, ad)
        } else {
            self.app.symmetry_alignment(ad).0
        };
        if (1..=3).contains(&a) { a } else { 0 }
    }

    /// `DCM2_g_node::store_all_bonds_h_node_query(query, stack, skip)` (0x5ea6c0). The function pushes the bonds onto
    /// `stack`: the original reads the stack from the top, thus the caller reads `stack` from its end. O(b) in the
    /// bonds of `g` and of its identical nodes.
    ///
    /// For each bond h of `g` from the head, passive bonds also, with a d node that is not `skip`:
    ///
    /// 1. If the d node has bit 0 of +296 (an identity) and one of its two bonds is active, the function recurses
    ///    into the other node of h, with the d node of h as `skip`.
    /// 2. Else, if `query` gives `true`, h goes onto the stack. But h does not go onto the stack if the identity
    ///    class of `g` (+144) is more than 0 and the other node of h has the same identity class.
    ///
    /// # Panics
    ///
    /// For a bond with no other bond (+64).
    pub fn store_all_bonds_query(
        &self,
        g: Id<GNode>,
        query: &impl Fn(&Self, Id<Bond>) -> bool,
        skip: Option<Id<DNode>>,
        stack: &mut Vec<Id<Bond>>,
    ) {
        for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[g].bonds) {
            let d = self.bonds[h].d_node;
            if skip == Some(d) {
                continue;
            }
            let pair = self.bonds[h].pair.expect("a bond of a d node has the other bond (+64)");
            let other = self.bonds[pair].g_node;
            let identity = self.d_nodes[d].flags & 1 != 0;
            if identity && !(self.bonds[h].passive && self.bonds[pair].passive) {
                self.store_all_bonds_query(other, query, Some(d), stack);
            } else if query(self, h) {
                let class = self.g_nodes[g].identity_class;
                if class <= 0 || class != self.g_nodes[other].identity_class {
                    stack.push(h);
                }
            }
        }
    }

    /// The symmetric axis of `support_propagation_transform` (0x2f90ac thru 0x2f91d8): the propagation transform `p`
    /// of a bond from `me` to `partner` keeps only the part of its translation along the axis of a symmetry. O(b) in
    /// the bonds of `me` and of its identical nodes.
    ///
    /// 1. The query `DCM2_hn_is_symmetry` (0x2f86e0, the d node type 40) of [`Self::store_all_bonds_query`] on
    ///    `me`, with no `skip`.
    /// 2. For each bond b from the top of the stack: A is slot 287 of the d node of b (`DCM2_d_node::symmetry_axis`,
    ///    0x287d00, gives slot 281, `star_third_node`). P is `DCM2_h_node::star_partner(b)` (0x61dd70): slot 277 of
    ///    the d node with the node of b.
    /// 3. The first b with an identity class (+144) of P that is more than 0 and that is the class of `partner`:
    ///    [`project_translation`] onto the direction of A (slot 52 with `(true, true)`). Then the loop stops.
    ///
    /// The caller then writes 0.0 into the two offsets of `p` and gives `true`, also if no bond agrees.
    ///
    /// # Panics
    ///
    /// For a type 40 d node that is not a star d node of a symmetry star.
    pub fn symmetric_axis_propagation(&self, me: Id<GNode>, partner: Id<GNode>, p: &mut Transform2d) {
        let mut stack = Vec::new();
        let is_symmetry = |s: &Self, h: Id<Bond>| s.d_nodes[s.bonds[h].d_node].kind == ConstraintKind::SYMMETRY;
        self.store_all_bonds_query(me, &is_symmetry, None, &mut stack);
        let class = self.g_nodes[partner].identity_class;
        for &b in stack.iter().rev() {
            let star = self
                .symmetry_star_of_d(self.bonds[b].d_node)
                .expect("a type 40 d node is a star d node of a symmetry star");
            let axis = self.star_third_node(star);
            let star_partner = self
                .star_partner_of(star, self.bonds[b].g_node)
                .expect("an end of a symmetry star has a partner (DCM2_h_node::star_partner)");
            let c = self.g_nodes[star_partner].identity_class;
            if c > 0 && c == class {
                let view = self.bond_globals().view;
                let u = self.bond_geometry(axis).line_direction(&view, true, true);
                project_translation(p, u);
                return;
            }
        }
    }
}

/// `DCM2_geometries_symmetric(a, b, axis, L, A)` (0x5c9eb0) for two lines (case 1). O(1).
///
/// The constructor `DCM2_line(b, axis, g2, MG)` (0x5c9ce0) makes the reflection R of `b`: the base point is
/// `DCM2_gm_reflect(q, axis)` with q the base point of `b` (slot 51), and the direction (+440) is
/// `DCM2_gm_reflect_dir(w, u)` with w and u the directions of `b` and of the axis (slot 52 with `(true, true)`). The
/// result is `DCM2_geometry::identical(a, R, L, A, false)` (0x5c35e0).
#[must_use]
pub fn geometries_symmetric_lines(
    a: &crate::construct::geometry::BondGeometry,
    b: &crate::construct::geometry::BondGeometry,
    axis: &crate::construct::geometry::BondGeometry,
    linear: f64,
    angular: f64,
    view: &crate::construct::geometry::ViewContext,
) -> bool {
    let point = super::rigid_star::gm_reflect(b.line_base_point(view), axis, view);
    let w = b.line_direction(view, true, true);
    let u = axis.line_direction(view, true, true);
    let direction = crate::construct::three_ended::reflect_dir(w, u);
    let reflected = crate::construct::geometry::BondGeometry::new(
        crate::model::kinds::GeometryKind::LINE,
        crate::model::geometry::GeometryValue::Line { point, direction },
    );
    super::failure::rig::identical(a, &reflected, linear, angular, view)
}

/// `DCM2_geometries_symmetric(a, b, axis, L, A)` (0x5c9eb0) for two circles (cases 2 and 12, 0x5c9f10 thru
/// 0x5c9f91). O(1).
///
/// Slot 53 (`circle_centre(true)`) of `b` comes first, then of `a`. The reflection of the centre of `a` about the axis
/// (`DCM2_gm_reflect`) minus the centre of `b` gives the vector r. If `2L > |length(r)|` (`comisd` with `ja`, thus a
/// NaN gives `false`), the result is `DCM2_equal_radii(a, b, L)` (0x5c0600, a tail jump). Else it is `false`.
///
/// Measured with `gdb` in `x2_comsol_mirror` (step 516, the SYMMETRIC d node with the creation number 45): the length
/// is 0 and |r1 − r2| is 0, thus the result is `true`.
#[must_use]
pub fn geometries_symmetric_circles(
    a: &crate::construct::geometry::BondGeometry,
    b: &crate::construct::geometry::BondGeometry,
    axis: &crate::construct::geometry::BondGeometry,
    linear: f64,
    view: &crate::construct::geometry::ViewContext,
) -> bool {
    let cb = b.value(view);
    let ca = a.value(view);
    let r = super::rigid_star::gm_reflect(ca, axis, view) - cb;
    linear + linear > r.length().abs() && crate::construct::identical::equal_radii(a, b, linear, view)
}

/// `DCM2_geometries_symmetric(a, b, axis, L, A)` (0x5c9eb0): `Some(true)` if `b` is the reflection of `a` in the
/// line `axis`, with L the linear and A the angular resolution. O(1).
///
/// Two geometries of different types (+24) give `false`, unless the two have one of the type bits 0x404. Then the
/// type of `a` selects the test:
///
/// - A point (0): the value of `b` (slot 50, `true`) first, then of `a`. The reflection of `a` about the axis
///   (`DCM2_gm_reflect`) minus `b` gives r, and the result is `2L > |r|`.
/// - A line (1): [`geometries_symmetric_lines`].
/// - A circle (2 and 12): [`geometries_symmetric_circles`].
/// - An ellipse (3): `DCM2_geometries_centre_symmetric(a, b, axis, L, A)` (0x5c84b0,
///   [`super::rigid_star::geometries_centre_symmetric`]). Then u, the direction of the axis (slot 172 with `(1, 1)`),
///   and `DCM2_geometries_angle_symmetric(a, b, u, A)` (0x5c19c0). Then `DCM2_equal_radii(a, b, L)` (0x5c0600).
/// - The other types give `false`.
///
/// The result is `None` for the types that the port does not have: the parametric curves 4, 18, and 21 (six
/// evaluations of slot 61), and the types 5 and 6 (the slots 149, 141, and 142 or 152, 156, and 158). The caller
/// stops with its name.
#[must_use]
pub fn geometries_symmetric(
    a: &crate::construct::geometry::BondGeometry,
    b: &crate::construct::geometry::BondGeometry,
    axis: &crate::construct::geometry::BondGeometry,
    linear: f64,
    angular: f64,
    view: &crate::construct::geometry::ViewContext,
) -> Option<bool> {
    use crate::model::kinds::GeometryKind;
    if a.kind != b.kind && (a.type_bit() & 0x404 == 0 || b.type_bit() & 0x404 == 0) {
        return Some(false);
    }
    let result = match a.kind {
        GeometryKind::POINT => {
            let vb = b.value(view);
            let va = a.value(view);
            let r = super::rigid_star::gm_reflect(va, axis, view) - vb;
            linear + linear > r.length()
        }
        GeometryKind::LINE => geometries_symmetric_lines(a, b, axis, linear, angular, view),
        GeometryKind::CIRCLE | GeometryKind::FIXED_RADIUS_CIRCLE => {
            geometries_symmetric_circles(a, b, axis, linear, view)
        }
        GeometryKind::ELLIPSE => {
            if !super::rigid_star::geometries_centre_symmetric(a, b, axis, linear, view) {
                return Some(false);
            }
            let u = axis.direction(view);
            // An ellipse takes the mask 0xA, which does not read the accuracy.
            geometries_angle_symmetric_dir(a, b, u, angular, 0.0, view)
                && crate::construct::identical::equal_radii(a, b, linear, view)
        }
        kind if matches!(kind.0, 4..=6 | 18 | 21) => return None,
        _ => false,
    };
    Some(result)
}

/// `DCM2_geometries_angle_symmetric(a, b, u, A)` (0x5c19c0), the overload with the direction `u` of the axis in place
/// of the axis geometry. `accuracy` is the linear accuracy of the g2 globals of `a` (+88). O(1).
///
/// The bit of the type of `a` (an unsigned compare with 12) selects the test:
///
/// - The mask 0x1005 (a point, a circle, a fixed radius circle): with the positions of `b` and `a` (slot 169, in this
///   sequence) and v = a − b: `true` if |v| is less than the accuracy (`accuracy <= |v|` is `false`, also for a
///   NaN). Else `A > |(v / |v|) % u|` (the scalar product, a division of each component).
/// - The mask 0x60 (the types 5 and 6): `true`.
/// - The mask 0xA (a line or an ellipse): with w the direction of `b` and v the direction of `a` (slot 172 with
///   `(1, 1)`, in this sequence), the result is `A > |DCM2_gm_reflect_dir(v, u) * w|` (the cross product,
///   [`crate::construct::three_ended::reflect_dir`]).
/// - Each other type: `false`.
#[must_use]
pub fn geometries_angle_symmetric_dir(
    a: &crate::construct::geometry::BondGeometry,
    b: &crate::construct::geometry::BondGeometry,
    u: Vec2,
    angular: f64,
    accuracy: f64,
    view: &crate::construct::geometry::ViewContext,
) -> bool {
    match u32::try_from(a.kind.0).unwrap_or(u32::MAX) {
        0 | 2 | 12 => {
            let vb = b.value(view);
            let v = a.value(view) - vb;
            let length = v.length();
            if crate::branch::jb(length, accuracy) {
                return true;
            }
            let unit = Vec2::new(v.x / length, v.y / length);
            angular > unit.dot(u).abs()
        }
        5 | 6 => true,
        1 | 3 => {
            let w = b.direction(view);
            let v = a.direction(view);
            let reflected = crate::construct::three_ended::reflect_dir(v, u);
            angular > reflected.cross(w).abs()
        }
        _ => false,
    }
}

/// The projection of the translation of `p` onto the unit direction `u`, from `support_propagation_transform`
/// (0x2f916c thru 0x2f91c5). O(1).
///
/// With t the translation (`DCM2_transform_2d::translation`, 0xb1a720) and `s = t % u` (`D3U_vec2::operator%`),
/// `p` becomes the pure translation `s·u` (`operator*(double, D3U_vec2)`, then `set_translation`, 0xb17e00).
pub fn project_translation(p: &mut Transform2d, u: Vec2) {
    let s = p.translation().dot(u);
    p.set_translation(Vec2::new(s * u.x, s * u.y));
}

/// `DCM2_star_node::d_status()` (0x9cd340): the public d status of an internal status of a star g node, with the
/// table `CSWTCH_288` (0xba6580, measured in the binary). A status of more than 13 gives 0. O(1).
#[must_use]
pub fn star_d_status(status: i32) -> i32 {
    const TABLE: [i32; 14] = [4, 3, 3, 3, 1, 2, 6, 7, 8, 8, 9, 11, 11, 11];
    usize::try_from(status)
        .ok()
        .and_then(|i| TABLE.get(i))
        .copied()
        .unwrap_or(0)
}

#[cfg(test)]
mod tests {
    use dcm_types::AppPtr;
    use dcm_types::enums::DType;

    use crate::model::arena::Id;
    use crate::model::kinds::ConstraintKind;
    use crate::system::System;
    use crate::system::nodes::{DNode, GNode};
    use crate::system::test_app::{Shape, TestApp};

    /// A system with the geometries 1 and 2 and the line 3 (the x axis).
    fn system(first: Shape, second: Shape) -> System<TestApp> {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.app.shapes.insert(1, first);
        s.app.shapes.insert(2, second);
        s.app.shapes.insert(3, Shape::Line([0.0, 0.0], [1.0, 0.0]));
        s.app.dimensions.insert(10, (DType::Symmetric, 0.0));
        s
    }

    #[test]
    fn two_symmetric_points_keep_the_roots_of_their_data() {
        let mut s = system(Shape::Point([0.5, 1.0]), Shape::Point([1.0, -1.5]));
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let d = s
            .add_d3(AppPtr::from_addr(10), g[0], g[1], g[2])
            .expect("two points and an axis");
        assert_eq!(s.d_nodes[d].extra, [Some(g[2]), None]);
        assert_eq!(s.d_nodes[d].data.roots, [0, 0]);
        assert_eq!(s.g_nodes[g[0]].app_d_nodes, vec![d]);
    }

    /// A SYMMETRIC d node of the points 1 and 2 about the line 3.
    fn symmetric_points() -> (System<TestApp>, Vec<Id<GNode>>, Id<DNode>) {
        let mut s = system(Shape::Point([0.5, 1.0]), Shape::Point([1.0, -1.5]));
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let d = s
            .add_d3(AppPtr::from_addr(10), g[0], g[1], g[2])
            .expect("two points and an axis");
        (s, g, d)
    }

    #[test]
    fn the_root_number_of_slot_60_is_the_symmetric_one() {
        let (mut s, _, d) = symmetric_points();
        s.d_nodes[d].data.roots = [3, 5];
        s.set_root_number(d);
        // The base function (0x4013c0) writes root(1) into the two roots. 0x401a30 writes no root for points.
        assert_eq!(s.d_nodes[d].data.roots, [3, 5]);
    }

    #[test]
    fn the_activate_of_a_symmetric_d_node_counts_it_and_makes_its_star_one_time() {
        let (mut s, _, d) = symmetric_points();
        let p = s.partition_of_d(d);
        let before = s.partitions[p].global_data.symmetric;
        s.activate(d);
        assert_eq!(s.partitions[p].global_data.symmetric, before + 1);
        let star = s.d_nodes[d].star.expect("the activate makes the star");
        s.activate(d);
        assert_eq!(s.d_nodes[d].star, Some(star), "a second activate keeps the star");
        assert_eq!(s.partitions[p].global_data.symmetric, before + 2);
    }

    #[test]
    fn the_solvability_state_with_two_fixed_ends_reads_the_axis() {
        let (mut s, g, d) = symmetric_points();
        s.fix(g[0]);
        s.fix(g[1]);
        assert_eq!(s.constraint_solvability_state(d, 0), 4, "the free axis");
        s.fix(g[2]);
        assert_eq!(s.constraint_solvability_state(d, 0), 1, "no free node and no lock");
    }

    #[test]
    fn the_star_d_status_follows_the_table_of_the_binary() {
        let statuses: Vec<i32> = (0..=16).map(super::star_d_status).collect();
        assert_eq!(statuses, [4, 3, 3, 3, 1, 2, 6, 7, 8, 8, 9, 11, 11, 11, 0, 0, 0]);
        assert_eq!(super::star_d_status(-1), 0);
    }

    #[test]
    fn the_output_status_of_a_symmetric_d_node_takes_the_status_of_its_star() {
        let (mut s, _, d) = symmetric_points();
        assert_eq!(s.symmetric_compute_output_status(d, 11), 11, "no star: the base status");
        s.prepare_symmetric_for_resolve(d, true);
        let star = s.d_nodes[d].star.expect("the star");
        s.g_nodes[star].s_status = [13; 3];
        assert_eq!(s.symmetric_compute_output_status(d, 11), 11);
        s.g_nodes[star].s_status = [6; 3];
        assert_eq!(
            s.symmetric_compute_output_status(d, 11),
            6,
            "NOT_CONSISTENT of the star is worse"
        );
    }

    #[test]
    fn two_mirror_circles_with_equal_radii_are_symmetric() {
        let mut s = system(Shape::Circle([1.0, 2.0], 0.5), Shape::Circle([1.0, -2.0], 0.5));
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let d = s
            .add_d3(AppPtr::from_addr(10), g[0], g[1], g[2])
            .expect("two circles and an axis");
        assert!(s.symmetric_satisfied(d));
        // A different radius, or a centre that is not the mirror centre, gives `false`.
        let circle = |x: f64, y: f64, radius: f64| crate::model::geometry::GeometryValue::Circle {
            centre: d3u::geom::Vec2::new(x, y),
            radius,
        };
        s.geometry_mut(g[1]).cached = Some(circle(1.0, -2.0, 0.75));
        assert!(!s.symmetric_satisfied(d));
        s.geometry_mut(g[1]).cached = Some(circle(1.5, -2.0, 0.5));
        assert!(!s.symmetric_satisfied(d));
        s.geometry_mut(g[1]).cached = Some(circle(f64::NAN, -2.0, 0.5));
        assert!(!s.symmetric_satisfied(d), "a NaN distance gives false");
    }

    #[test]
    fn a_symmetric_d_node_is_satisfied_only_for_two_mirror_points() {
        let (mut s, g, d) = symmetric_points();
        assert!(!s.symmetric_satisfied(d));
        s.geometry_mut(g[0]).cached = Some(crate::model::geometry::GeometryValue::Point {
            position: d3u::geom::Vec2::new(1.0, 1.5),
        });
        assert!(s.symmetric_satisfied(d));
        assert!(s.symmetric_pp_alignment_satisfied(d));
    }

    #[test]
    fn a_specified_alignment_reads_the_reflected_direction_and_the_root() {
        // The line (0, 1) + t (0.6, 0.8) reflects in the x axis to the direction (0.6, −0.8), which the second line
        // has: r · d2 = 1, more than −A.
        let mut s = system(
            Shape::Line([0.0, 1.0], [0.6, 0.8]),
            Shape::Line([0.0, -1.0], [0.6, -0.8]),
        );
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        let d = s
            .add_d3(AppPtr::from_addr(10), g[0], g[1], g[2])
            .expect("two lines and an axis");
        assert!(
            s.symmetric_pp_alignment_satisfied(d),
            "no specified alignment gives true"
        );
        s.d_nodes[d].data.flags |= 0x40;
        for (root, expected) in [(0, false), (1, true), (2, false), (3, true)] {
            s.d_nodes[d].data.roots = [root, root];
            assert_eq!(s.symmetric_pp_alignment_satisfied(d), expected, "the root {root}");
        }
    }

    #[test]
    fn the_solvability_state_with_a_free_end_is_four() {
        let (s, _, d) = symmetric_points();
        assert_eq!(s.constraint_solvability_state(d, 0), 4);
    }

    #[test]
    fn two_lines_are_symmetric_if_the_reflection_of_the_second_is_the_first() {
        use crate::construct::bond::tests::{globals, line};
        let view = globals().view;
        let axis = line((0.0, 0.0), (1.0, 0.0));
        let a = line((0.0, 1.0), (0.6, 0.8));
        let mirror = line((-0.75, 0.0), (0.6, -0.8));
        assert!(super::geometries_symmetric_lines(
            &a, &mirror, &axis, 1.0e-8, 1.0e-8, &view
        ));
        let inverted = line((-0.75, 0.0), (-0.6, 0.8));
        assert!(
            super::geometries_symmetric_lines(&a, &inverted, &axis, 1.0e-8, 1.0e-8, &view),
            "identical (0x5c35e0) ignores the direction sign of a line"
        );
        let shifted = line((-0.5, 0.0), (0.6, -0.8));
        assert!(!super::geometries_symmetric_lines(
            &a, &shifted, &axis, 1.0e-8, 1.0e-8, &view
        ));
    }

    #[test]
    fn the_projection_onto_the_axis_gives_the_measured_bits() {
        use crate::model::transform::Transform2d;
        // Measured with gdb in `s5_add_d3_stub` at 0x2f916c, 0x2f919e, and 0x2f91ca (step 5).
        let mut p = Transform2d {
            c: f64::from_bits(0x3fef_ffff_ff0a_a448),
            s: f64::from_bits(0x3f0f_53ec_e1b4_e80d),
            tx: f64::from_bits(0x3f41_3c13_fece_254a),
            ty: f64::from_bits(0x3f56_9fda_f5cf_1500),
            ..Transform2d::IDENTITY
        };
        let u = d3u::geom::Vec2::new(
            f64::from_bits(0x3fe1_c095_d87e_5d47),
            f64::from_bits(0x3fea_9fd5_c93c_5ce3),
        );
        super::project_translation(&mut p, u);
        assert_eq!(
            [p.c, p.s, p.tx, p.ty].map(f64::to_bits),
            [
                1.0_f64.to_bits(),
                0.0_f64.to_bits(),
                0x3f4a_307e_1e7a_4d18,
                0x3f53_a399_a754_7094
            ]
        );
    }

    #[test]
    fn the_symmetric_axis_projects_only_for_an_identical_star_partner() {
        use crate::model::transform::Transform2d;
        let (mut s, g, d) = symmetric_points();
        s.prepare_symmetric_for_resolve(d, true);
        let start = Transform2d {
            tx: 0.25,
            ty: 0.5,
            ..Transform2d::IDENTITY
        };
        let mut p = start;
        s.symmetric_axis_propagation(g[0], g[1], &mut p);
        assert_eq!(p, start, "the identity class 0 of the star partner");
        s.g_nodes[g[0]].identity_class = 1;
        s.g_nodes[g[1]].identity_class = 2;
        s.symmetric_axis_propagation(g[0], g[2], &mut p);
        assert_eq!(p, start, "the partner is not identical to the star partner");
        s.symmetric_axis_propagation(g[0], g[1], &mut p);
        assert_eq!((p.tx, p.ty), (0.25, 0.0), "the part along the axis (1, 0)");
    }

    #[test]
    fn the_bond_query_follows_an_active_identity_and_skips_an_identical_partner() {
        use crate::model::list::nodes_of;
        let (mut s, g, d) = symmetric_points();
        s.prepare_symmetric_for_resolve(d, true);
        let all = |_: &System<TestApp>, _| true;
        let bonds = |s: &System<TestApp>, x: Id<GNode>| nodes_of(&s.bonds, &s.bond_lists, s.g_nodes[x].bonds);
        let mut stack = Vec::new();
        s.store_all_bonds_query(g[0], &all, None, &mut stack);
        assert_eq!(stack, bonds(&s, g[0]), "the passive bonds also");
        s.g_nodes[g[0]].identity_class = 3;
        s.g_nodes[g[1]].identity_class = 3;
        stack.clear();
        s.store_all_bonds_query(g[0], &all, None, &mut stack);
        let [h1, h2] = s.d_nodes[d].bonds;
        assert!(!stack.contains(&h1), "the other node has the same identity class");
        s.d_nodes[d].flags |= 1;
        s.bonds[h1].passive = false;
        stack.clear();
        s.store_all_bonds_query(g[0], &all, None, &mut stack);
        let g2: Vec<_> = bonds(&s, g[1]).into_iter().filter(|&h| h != h2).collect();
        let expected: Vec<_> = bonds(&s, g[0])
            .into_iter()
            .flat_map(|h| if h == h1 { g2.clone() } else { vec![h] })
            .collect();
        assert_eq!(stack, expected, "the identity goes into the node 2 at its place");
        let kinds: Vec<_> = stack.iter().map(|&h| s.d_nodes[s.bonds[h].d_node].kind).collect();
        assert_eq!(
            kinds,
            [ConstraintKind::SYMMETRY; 2],
            "the bonds of the two star d nodes"
        );
    }

    /// Add a SYMMETRIC of two lines about the line 3, with `answer` from the alignment callbacks.
    fn symmetric_lines(answer: i32) -> (System<TestApp>, Id<DNode>) {
        let mut s = system(
            Shape::Line([0.0, 1.0], [0.6, 0.8]),
            Shape::Line([0.0, -1.0], [0.6, -0.8]),
        );
        s.app.alignment_answer = Some(answer);
        let g: Vec<_> = (1..=3).map(|a| s.add_g(AppPtr::from_addr(a)).unwrap()).collect();
        s.app.take_log();
        let d = s
            .add_d3(AppPtr::from_addr(10), g[0], g[1], g[2])
            .expect("two lines and an axis");
        (s, d)
    }

    #[test]
    fn two_symmetric_lines_ask_the_symmetry_alignment_and_keep_only_one_to_three() {
        for answer in [0, 4, -1] {
            let (s, d) = symmetric_lines(answer);
            let log = s.app.take_log();
            assert!(log.iter().any(|x| x == "symmetry_alignment(10)"), "{log:?}");
            assert!(!log.iter().any(|x| x.starts_with("dimension_alignment")));
            assert_eq!(s.d_nodes[d].data.alignments[0], 0, "the answer {answer} gives 0");
        }
    }

    #[test]
    fn a_kept_symmetry_alignment_of_free_lines_counts_in_the_pp_and_the_symmetry_counters() {
        let (s, d) = symmetric_lines(2);
        assert_eq!(s.d_nodes[d].data.alignments[0], 2);
        let counts = s.partitions[s.main].global_data.alignments;
        assert_eq!((counts.pp, counts.symmetry), (1, 1));
    }
}
