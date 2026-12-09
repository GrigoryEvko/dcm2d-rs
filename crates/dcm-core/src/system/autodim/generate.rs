//! The candidate dimensions of the auto-dimension: `DCM2_idimension_system::generate_dimensions` (0x2a5820, 0x2a55b0,
//! and 0x2a53f0), `generate_mask_dimensions` (0x2aaa70), the generate functions of the masks, the
//! `create_candidate_*` functions (0x2a4450 thru 0x2a51d0), and `check_and_add` (0x2a4300).
//!
//! Each candidate is a `DCM2_dimension` of the measured value of the model. `check_and_add` tests it with a
//! temporary d node (`DCM2_idimension_system::check`), asks the application for its weight (`autodim_weight`), and
//! puts it into the heap of the partition (+2896) as a `DCM2_heap_dimension` (0x2a6290) if the weight is not negative.
//!
//! The walk of the geometries (`DCM2_autodim_mask::get_next_g`, 0x2aaf10) goes into the member list of each set
//! (`System::autodim_walk`).

use dcm_frustum::app::Application;
use dcm_frustum::automatic::Automatic;
use dcm_types::enums::DType;

use super::super::System;
use super::super::check::NOT_POSSIBLE;
use super::super::nodes::{GNode, VNode};
use super::masks::{Mask, MaskDirection, MaskKind, SET_TYPE_BITS};
use super::{AutodimRun, S_UNDERDEFINED};
use crate::measure::dimension_points::gm_near_point;
use crate::measure::generate_dimensions::{GeneratedHelp, HelpEnd};
use crate::model::arena::Id;
use crate::model::help_parameter::{HelpParameter, ParametricLimits};
use crate::model::kinds::ConstraintKind;
use crate::model::list::{NodeList, nodes_of};

/// The key of option 10230: the angle candidates in the two directions (`create_candidate_dimensions`, 0x2a51d0).
const AUTODIM_BOTH_ANGLES: i32 = 10_230;

/// The type bits of the geometries that get candidates (`create_candidate_dimensions`, 0x2a51d0): the types 0 thru
/// 6, the fixed-radius circle (12), and the offset curves (18 thru 21).
const CANDIDATE_TYPE_BITS: u32 = 0x000F_047F;

/// `DCM2_idimension_system::generate_mask_dimensions::grtypes` (0xb88630): the geometry type of each list of the
/// radius table.
const GR_TYPES: [i32; 3] = [2, 3, 3];
/// `generate_mask_dimensions::rtypes` (0xb88640): the dimension type of each list of the radius table.
const R_TYPES: [i32; 3] = [3, 10, 11];
/// `generate_mask_dimensions::dtypes` (0xb88628): the dimension type of the flags 0 and 1 of the pair table.
const D_TYPES: [i32; 2] = [0, 1];

/// The task of the paths of the auto-dimension that have no port yet.
const TASK: &str = "C.1ff";

/// The maximum count of the pairs of `DCM2_gm_generate_dimensions(G1, G2, h1, h2, vector, 20)` (0x5af950) in
/// `create_candidate_distances` along a vector.
const VECTOR_PAIRS: usize = 20;

/// A help point of a pair of `DCM2_gm_generate_dimensions` along a vector (0x5af950): the vector of a point or of a
/// circle, or the help parameter of an ellipse or of another curve.
#[derive(Clone, Copy, Debug)]
enum VectorHelp {
    /// The help vector (slot 7, `new_vector`)
    Vector(d3u::geom::Vec2),
    /// The help parameter of an ellipse (slot 8, `new_parameter`)
    Parameter(HelpParameter),
}

/// Stop with the name, the address, and the task of a path of the auto-dimension with no port.
fn not_ported(function: &str, address: u32, part: &str) -> ! {
    panic!("{function} ({address:#x}) of the auto-dimension comes with task {TASK} ({part})")
}

/// A candidate dimension: the `DCM2_dimension` (32 bytes) that the `create_candidate_*` functions make.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct AutoDimension {
    /// The `DCM2_dimension_type` (+8)
    pub kind: ConstraintKind,
    /// The value (+16): the measured value of the model
    pub value: f64,
    /// The vector of a `DCM2_directed_dimension` of the directed type 1 (0x387ec0, its +16), or `None` for a plain
    /// `DCM2_dimension`. A directed dimension is a DISTANCE.
    pub direction: Option<[f64; 2]>,
    /// The help points of a `DCM2_help_point_dimension` (0x388080) at the index of the end: the help point 1 (+8) on
    /// the first geometry and the help point 2 (+24) on the second. Only a geometry type more than 1 gets its help
    /// point (`create_candidate_distances`, 0x2a4450): the help vector of a circle, or the help parameter of an
    /// ellipse, in the present view.
    pub help: [Option<HelpEnd>; 2],
}

impl AutoDimension {
    /// A plain `DCM2_dimension(type, value, DCM_DIMENSION_NON_RIGID)`.
    #[must_use]
    pub const fn plain(kind: ConstraintKind, value: f64) -> Self {
        Self {
            kind,
            value,
            direction: None,
            help: [None, None],
        }
    }
}

/// The `DCM_directed_type` of the directed dimension of a vector: 1 (`DCM_DIRECTED_FIXED`).
const DIRECTED_FIXED: i32 = 1;

/// A `DCM2_heap_dimension` (88 bytes, constructor 0x2a6290) of the heap of the partition.
#[derive(Clone, PartialEq, Debug)]
pub struct Candidate {
    /// The weight (+24) of `autodim_weight`
    pub weight: f64,
    /// The dimension (+32)
    pub dimension: AutoDimension,
    /// The first geometry (+40)
    pub g1: Id<GNode>,
    /// The second geometry (+48), or `None` for a radius
    pub g2: Option<Id<GNode>>,
    /// The creation number (+72): the manager counter +36 after its increment
    pub creation: i32,
    /// The v node that `add_dimension` made for the candidate (+80), or `None`
    pub node: Option<VNode>,
}

impl<F: Application + Automatic> System<F> {
    /// `DCM2_idimension_system::generate_dimensions(list)` (0x2a5820): the candidates of the geometries of
    /// "autodim_list". The result is `false` after an abort. O(n²) in the geometries, plus the checks.
    ///
    /// With no mask table, `generate_dimensions(type, list)` for the radius (3), the major radius (10), the minor
    /// radius (11), the angle (1), and the distance (0), in this sequence ([`Self::generate_type`]). Else
    /// [`Self::generate_mask_dimensions`]. An abort test with no reset comes first and last.
    pub(crate) fn generate_dimensions(&mut self, run: &mut AutodimRun) -> bool {
        if self.user_abort(false) {
            return false;
        }
        if self.partitions[run.p].autodim_masks.none() {
            for kind in [3, 10, 11, 1, 0] {
                if !self.generate_type(run, kind) {
                    return false;
                }
            }
        } else if !self.generate_mask_dimensions(run) {
            return false;
        }
        !self.user_abort(false)
    }

    /// The g nodes of the walk of `DCM2_autodim_mask::get_next_g` (0x2aaf10) on `list`, from the head. O(n + m) in
    /// the nodes and the members.
    ///
    /// A node with no set type bit (0x4000380) is in the walk. A set (slot 26, `glist`) gives the members of its
    /// member list from the head, and not the set itself: a set with no member gives nothing. After the last member
    /// (the next node is the head of the member list), the walk continues at the node after the set (`my_set`, then
    /// +16). The walk stops at the head of `list` again.
    ///
    /// # Panics
    ///
    /// For a member that is a set, and for a relative transform node: the walk of the original compares the node
    /// after a nested set with the head of `list` only, and the port keeps no member list of a relative transform node.
    fn autodim_walk(&self, list: Id<NodeList<GNode>>) -> Vec<Id<GNode>> {
        let mut walk = Vec::new();
        for g in nodes_of(&self.g_nodes, &self.g_lists, list) {
            if self.geometry(g).type_bit & SET_TYPE_BITS == 0 {
                walk.push(g);
                continue;
            }
            let Some(data) = self.g_nodes[g].app_set.as_deref() else {
                not_ported(
                    "the walk of the members of a relative transform node in DCM2_autodim_mask::get_next_g",
                    0x2a_af10,
                    "part f",
                );
            };
            for m in nodes_of(&self.g_nodes, &self.g_lists, data.members) {
                if self.geometry(m).type_bit & SET_TYPE_BITS != 0 {
                    not_ported(
                        "the walk of a set in a set in DCM2_autodim_mask::get_next_g",
                        0x2a_af10,
                        "part f",
                    );
                }
                walk.push(m);
            }
        }
        walk
    }

    /// The candidate list (+2904) of the run.
    fn run_list(run: &AutodimRun) -> Id<NodeList<GNode>> {
        run.list
            .expect("initialise_autodimensioning makes the list of the candidate geometries")
    }

    /// `DCM2_idimension_system::generate_dimensions(type, list)` (0x2a55b0). The result is `false` after an abort.
    /// O(n²) in the geometries.
    ///
    /// - The radius types (3, 10, and 11): each node of the list, from the head, with a geometry of the type (the circle
    ///   2 or 12 for the radius, the ellipse 3 for the two others), gets a candidate of its radius, with no test of
    ///   its status ([`Self::create_candidate_dimension`] has the same body).
    /// - The other types: for each node g1 but the last one, `generate_dimensions(type, g1, list, next of g1)`
    ///   ([`Self::generate_pairs`]).
    fn generate_type(&mut self, run: &mut AutodimRun, kind: i32) -> bool {
        if self.user_abort(false) {
            return false;
        }
        let nodes = nodes_of(&self.g_nodes, &self.g_lists, Self::run_list(run));
        if matches!(kind, 3 | 10 | 11) {
            for &g in &nodes {
                self.create_radius_candidate(run, kind, g);
            }
        } else {
            for i in 0..nodes.len().saturating_sub(1) {
                if !self.generate_pairs(run, kind, nodes[i], &nodes[i + 1..]) {
                    return false;
                }
            }
        }
        !self.user_abort(false)
    }

    /// `DCM2_idimension_system::generate_dimensions(type, g1, list, g2)` (0x2a53f0) for a type that is not a radius:
    /// each node g2 of `rest`, which is the list from g2 to its tail. A pair in one identity class (+144, more than
    /// 0) has no candidate. A pair with a node of the internal status 13 gets
    /// [`Self::create_candidate_dimensions`], then the abort test. The result is `false` after an abort. O(n).
    fn generate_pairs(&mut self, run: &mut AutodimRun, kind: i32, g1: Id<GNode>, rest: &[Id<GNode>]) -> bool {
        if self.user_abort(false) {
            return false;
        }
        for &g2 in rest {
            let class = self.g_nodes[g1].identity_class;
            if class <= 0 || self.g_nodes[g2].identity_class != class {
                if self.s_status(g1) == S_UNDERDEFINED || self.s_status(g2) == S_UNDERDEFINED {
                    self.create_candidate_dimensions(run, kind, g1, g2);
                }
                if self.user_abort(false) {
                    return false;
                }
            }
        }
        !self.user_abort(false)
    }

    /// `DCM2_idimension_system::generate_mask_dimensions(list)` (0x2aaa70). The result is `false` after an abort. O(m ·
    /// n²) in the masks and the geometries.
    ///
    /// An empty list gives `true` with no other step. Then each list of the radius table that is not null, in the
    /// sequence radius, major radius, minor radius: slot 26 (`generate_radii(list, grtypes[i], rtypes[i])`) of each
    /// mask from the head, then the abort test. Then each list `[g1][g2][flag]` of the pair table with g1 ≤ g2 that is
    /// not null: slot 27 (`generate_dimensions(list, g1, g2, dtypes[flag])`) of each mask, then the abort test.
    fn generate_mask_dimensions(&mut self, run: &mut AutodimRun) -> bool {
        let list = Self::run_list(run);
        if self.g_lists[list].is_empty() {
            return true;
        }
        let p = run.p;
        if let Some(radii) = self.partitions[p].autodim_masks.radii.clone() {
            for (i, masks) in radii.into_iter().enumerate() {
                let Some(masks) = masks else {
                    continue;
                };
                for mask in &masks {
                    self.mask_generate_radii(run, mask, GR_TYPES[i], R_TYPES[i]);
                }
                if self.user_abort(false) {
                    return false;
                }
            }
        }
        if let Some(pairs) = self.partitions[p].autodim_masks.pairs.clone() {
            for g1 in 0..super::masks::PAIR_TYPES {
                for g2 in g1..super::masks::PAIR_TYPES {
                    for (flag, dtype) in D_TYPES.into_iter().enumerate() {
                        let Some(masks) = &pairs[g1][g2][flag] else {
                            continue;
                        };
                        let types = [g1, g2].map(|t| i32::try_from(t).unwrap_or(0));
                        for mask in masks {
                            self.mask_generate_dimensions(run, mask, types, dtype);
                        }
                        if self.user_abort(false) {
                            return false;
                        }
                    }
                }
            }
        }
        !self.user_abort(false)
    }

    /// Slot 26 of a mask, `generate_radii(list, geometry, type)`. O(n) in the geometries.
    ///
    /// `DCM2_ad_all_mask::generate_radii` (0x2aa110): each node of the walk with the geometry type `geometry` and the
    /// internal status 13 gets [`Self::create_candidate_dimension`].
    ///
    /// # Panics
    ///
    /// For an inter-g mask (`DCM2_ad_inter_g_mask::generate_radii`, 0x2a9f90).
    fn mask_generate_radii(&mut self, run: &mut AutodimRun, mask: &Mask, geometry: i32, kind: i32) {
        if !matches!(mask.kind, MaskKind::All) {
            not_ported("DCM2_ad_inter_g_mask::generate_radii", 0x2a_9f90, "part f");
        }
        for g in self.autodim_walk(Self::run_list(run)) {
            if self.geometry(g).kind.0 == geometry && self.s_status(g) == S_UNDERDEFINED {
                self.create_candidate_dimension(run, kind, g);
            }
        }
    }

    /// Slot 27 of a mask, `generate_dimensions(list, t1, t2, type)`. O(n²) in the geometries.
    ///
    /// `DCM2_ad_all_mask::generate_dimensions` (0x2aa580): each node g1 of the walk of the type t1, with each node g2
    /// of the type t2 that comes after g1 in the walk (from the start of the walk if t1 ≠ t2), if g1 ≠ g2 and one of
    /// the two has the internal status 13, gets [`Self::mask_create_candidate_dimensions`].
    ///
    /// # Panics
    ///
    /// For the classes other than `DCM2_ad_all_mask`.
    fn mask_generate_dimensions(&mut self, run: &mut AutodimRun, mask: &Mask, types: [i32; 2], kind: i32) {
        match mask.kind {
            MaskKind::All => {}
            MaskKind::SymmetricPairs => {
                not_ported("DCM2_ad_symmetric_pairs_mask::generate_dimensions", 0x2a_a680, "part f");
            }
            MaskKind::FromG(_) => not_ported("DCM2_ad_from_g_mask::generate_dimensions", 0x2a_a470, "part f"),
            MaskKind::InterG(_) => not_ported("DCM2_ad_inter_g_mask::generate_dimensions", 0x2a_a350, "part f"),
            MaskKind::FromSymmetryAxes(_) => {
                not_ported(
                    "DCM2_ad_from_symmetry_axes_mask::generate_dimensions",
                    0x2a_a810,
                    "part f",
                );
            }
            MaskKind::BetweenPairs(_) => {
                not_ported("DCM2_ad_between_pairs_mask::generate_dimensions", 0x2a_a2d0, "part f");
            }
        }
        let [t1, t2] = types;
        let walk = self.autodim_walk(Self::run_list(run));
        for (i, &g1) in walk.iter().enumerate() {
            if self.geometry(g1).kind.0 != t1 {
                continue;
            }
            let start = if t1 == t2 { i + 1 } else { 0 };
            for &g2 in &walk[start..] {
                if self.geometry(g2).kind.0 == t2
                    && g1 != g2
                    && (self.s_status(g1) == S_UNDERDEFINED || self.s_status(g2) == S_UNDERDEFINED)
                {
                    self.mask_create_candidate_dimensions(run, mask, kind, g1, g2);
                }
            }
        }
    }

    /// `DCM2_autodim_mask::create_candidate_dimensions(type, g1, g2)` (the part 0x2aa200). O(1) plus the candidates.
    ///
    /// The angle type gives `create_candidate_dimensions(1, g1, g2)` of the partition. The distance type gives, with
    /// the direction of the mask: none, `create_candidate_dimensions(0, g1, g2)`; a vector,
    /// `create_candidate_distances(vector, g1, g2)` (0x2a4820); a line, `create_candidate_distances(direction, line,
    /// g1, g2)` (0x2a4b40). Then, if the dword +132 of the manager globals is 3, the abort flag (+264) becomes 1; the
    /// port has no writer of +132, which the constructor sets to 0. Last, the abort test with no reset.
    ///
    /// # Panics
    ///
    /// For a mask with the direction of a line: the directed candidates of a line have no port.
    fn mask_create_candidate_dimensions(
        &mut self,
        run: &mut AutodimRun,
        mask: &Mask,
        kind: i32,
        g1: Id<GNode>,
        g2: Id<GNode>,
    ) {
        match (kind, mask.direction) {
            (1, _) => self.create_candidate_dimensions(run, 1, g1, g2),
            (0, MaskDirection::None) => self.create_candidate_dimensions(run, 0, g1, g2),
            (0, MaskDirection::Vector(vector)) => self.create_candidate_vector_distances(run, vector, g1, g2),
            (0, _) => not_ported(
                "DCM2_idimension_system::create_candidate_distances(type, line, g1, g2)",
                0x2a_4b40,
                "part d",
            ),
            _ => {}
        }
        let _ = self.user_abort(false);
    }

    /// `DCM2_idimension_system::create_candidate_distances(vector, g1, g2)` (0x2a4820). O(1) plus the check.
    ///
    /// The node with the lower geometry type comes first. Two points get a `DCM2_directed_dimension(1, vector, |d|)`
    /// (0x387ec0) with d = (P1 − P2) · vector, the positions in the present view (slot 50 with `true`). Then
    /// [`Self::check_and_add`].
    ///
    /// Other geometries get the pairs (h1, h2) of `DCM2_gm_generate_dimensions(G1, G2, h1, h2, vector, 20)`
    /// (0x5af950, [`Self::vector_help_pairs`]). Each pair gives a `DCM2_directed_hp_dimension(1, vector, |d|)` with d =
    /// (h1 − h2) · vector, and the help point of each geometry with a type that is not 0. The original reads slot 3
    /// of the two help points (h2, then h1) in each pass of the loop, after the check of the last candidate.
    ///
    /// # Panics
    ///
    /// For the panics of [`Self::vector_help_pairs`].
    fn create_candidate_vector_distances(
        &mut self,
        run: &mut AutodimRun,
        vector: [f64; 2],
        g1: Id<GNode>,
        g2: Id<GNode>,
    ) {
        let (t1, t2) = (self.geometry(g1).kind.0, self.geometry(g2).kind.0);
        let (g1, g2, t1, t2) = if t1 > t2 { (g2, g1, t2, t1) } else { (g1, g2, t1, t2) };
        let u = d3u::geom::Vec2::new(vector[0], vector[1]);
        for (e1, e2) in self.vector_help_pairs(g1, g2, t1, t2, u) {
            let view = self.bond_globals().view;
            let end = |s: &Self, g: Id<GNode>, e: &VectorHelp| match e {
                VectorHelp::Vector(v) => HelpEnd::vector(*v),
                VectorHelp::Parameter(h) => HelpEnd::of(&GeneratedHelp::Parameter(*h), &s.bond_geometry(g), &view),
            };
            let h2 = end(self, g2, &e2);
            let h1 = end(self, g1, &e1);
            let (v1, v2) = (
                d3u::geom::Vec2::new(h1.point[0], h1.point[1]),
                d3u::geom::Vec2::new(h2.point[0], h2.point[1]),
            );
            let dimension = AutoDimension {
                kind: ConstraintKind::DISTANCE,
                value: (v1 - v2).dot(u).abs(),
                direction: Some(vector),
                help: [(t1 != 0).then_some(h1), (t2 != 0).then_some(h2)],
            };
            self.check_and_add(run, dimension, g1, Some(g2));
        }
    }

    /// The pairs of help points of `DCM2_gm_generate_dimensions(G1, G2, h1, h2, vector, 20)` (0x5af950) for the
    /// candidate distances along the unit vector u, with the type t1 of G1 not more than the type t2 of G2. The
    /// geometry values are in the present view (slots 50, 54, and 55 with `true`). O(1).
    ///
    /// An ellipse at an end has no extension (slots 108 and 109 are null in the port), thus it keeps the type 3. The
    /// help parameter of an ellipse gets `new_parameter` (slot 8) of t or t + π, with t = `atan2(B·u, A·u)` and A and
    /// B the vectors of `DCM2_ellipse_vectors` (0x43fbb0). A circle with the centre c and the radius r gives c + r·u
    /// and c − r·u (`operator*(r, u)`).
    ///
    /// - A point and a point (the types 0 and 0): one pair of the two positions. The caller of the original makes a
    ///   `DCM2_directed_dimension` with no help points, which the port also writes with no help ends.
    /// - A point and a circle: (p, c + r·u) and (p, c − r·u).
    /// - A point and an ellipse: (p, t) and (p, t + π).
    /// - Two circles: (c1 + r1·u, c2 + r2·u), (c1 − r1·u, c2 + r2·u), (c1 + r1·u, c2 − r2·u), and (c1 − r1·u, c2 −
    ///   r2·u).
    /// - A circle and an ellipse: (c + r·u, t), (c − r·u, t), (c + r·u, t + π), and (c − r·u, t + π).
    /// - Two ellipses: (t1, t2), (t1 + π, t2), (t1, t2 + π), and (t1 + π, t2 + π).
    /// - A point or a circle and a curve of the types 4 thru 6 or 18 thru 21: `generate_p_pa` (0x5aee50) and
    ///   `generate_c_pa` (0x5af000) with n = 20 ([`crate::measure::generate_dimensions::vector_curve_pairs`]).
    ///
    /// # Panics
    ///
    /// For the other pairs of types: `generate_e_pa` and `generate_pa_pa` of a curve with a parameter (task C.1ff).
    /// Also for the panics of the walks.
    fn vector_help_pairs(
        &self,
        g1: Id<GNode>,
        g2: Id<GNode>,
        t1: i32,
        t2: i32,
        u: d3u::geom::Vec2,
    ) -> Vec<(VectorHelp, VectorHelp)> {
        use core::f64::consts::PI;
        let globals = self.bond_globals();
        let view = globals.view;
        let (b1, b2) = (self.bond_geometry(g1), self.bond_geometry(g2));
        let circle = |b: &crate::construct::geometry::BondGeometry| {
            let (c, r) = (b.value(&view), b.radius(&view));
            (c + u * r, c - u * r)
        };
        let angle = |b: &crate::construct::geometry::BondGeometry| {
            let (a, b) = b.ellipse_vectors(&view);
            d3u::maths::atan2(b.dot(u), a.dot(u))
        };
        let param = |t: f64| {
            let mut h = HelpParameter::new(false);
            h.new_parameter(t, ParametricLimits::ELLIPSE, globals.epsilon);
            VectorHelp::Parameter(h)
        };
        let v = VectorHelp::Vector;
        match (t1, t2) {
            (0, 0) => vec![(v(b1.value(&view)), v(b2.value(&view)))],
            (0, 2 | 12) => {
                let p = b1.value(&view);
                let (plus, minus) = circle(&b2);
                vec![(v(p), v(plus)), (v(p), v(minus))]
            }
            (0, 3) => {
                let p = b1.value(&view);
                let t = angle(&b2);
                vec![(v(p), param(t)), (v(p), param(t + PI))]
            }
            (2 | 12, 2 | 12) => {
                let (p1, m1) = circle(&b1);
                let (p2, m2) = circle(&b2);
                vec![(v(p1), v(p2)), (v(m1), v(p2)), (v(p1), v(m2)), (v(m1), v(m2))]
            }
            (2 | 12, 3) => {
                let (plus, minus) = circle(&b1);
                let t = angle(&b2);
                let s = t + PI;
                vec![
                    (v(plus), param(t)),
                    (v(minus), param(t)),
                    (v(plus), param(s)),
                    (v(minus), param(s)),
                ]
            }
            (3, 3) => {
                let (x, y) = (angle(&b1), angle(&b2));
                vec![
                    (param(x), param(y)),
                    (param(x + PI), param(y)),
                    (param(x), param(y + PI)),
                    (param(x + PI), param(y + PI)),
                ]
            }
            (0 | 2 | 12, 4..=6 | 18..=21) => {
                crate::measure::generate_dimensions::vector_curve_pairs(&b1, &b2, u, VECTOR_PAIRS, &globals)
                    .into_iter()
                    .map(|(p, h)| (v(p), VectorHelp::Parameter(h)))
                    .collect()
            }
            _ => not_ported(
                &format!(
                    "DCM2_gm_generate_dimensions of the candidate distances along a vector of the types {t1} and {t2}"
                ),
                0x5a_f950,
                "part c",
            ),
        }
    }

    /// `DCM2_idimension_system::create_candidate_dimension(type, g)` (0x2a4f00) of a mask: the candidate of the
    /// radius of a circle (types 2 and 12, slot 54 of the geometry), or of the major or the minor radius of an ellipse
    /// (type 3, slots 57 and 58). Refer to [`Self::create_radius_candidate`].
    fn create_candidate_dimension(&mut self, run: &mut AutodimRun, kind: i32, g: Id<GNode>) {
        self.create_radius_candidate(run, kind, g);
    }

    /// The body of `create_candidate_dimension(type, g)` (0x2a4f00) and of the radius loop of
    /// `generate_dimensions(type, list)` (0x2a55b0): a geometry of the type of the radius gets a candidate of its
    /// radius in the present view, and `check_and_add(candidate, g, null)`. The radius (3) of a circle (the types 2
    /// and 12) reads slot 54 (`circle_radius(true)`), and the major radius (10) and the minor radius (11) of an
    /// ellipse read the slots 57 and 58 with `true`. O(1) plus the check.
    fn create_radius_candidate(&mut self, run: &mut AutodimRun, kind: i32, g: Id<GNode>) {
        let geometry = self.geometry(g).kind.0;
        let value = match kind {
            10 if geometry == 3 => self.ellipse_major_radius(g, true),
            11 if geometry == 3 => self.ellipse_minor_radius(g, true),
            3 if geometry == 2 || geometry == 12 => self.circle_radius(g, true),
            _ => return,
        };
        let dimension = AutoDimension::plain(ConstraintKind(kind), value);
        self.check_and_add(run, dimension, g, None);
    }

    /// `DCM2_idimension_system::create_candidate_dimensions(type, g1, g2)` (0x2a51d0). O(1) plus the candidates.
    ///
    /// A set g1 (the type bits 0x4000380) gives the function again for each member m of its member list, from the
    /// head, with (m, g2), if m or g2 has the internal status 13. Then a set g2 gives the same with (g1, m), if m or g2
    /// has the status 13. The two nodes must have a geometry type of the candidates ([`CANDIDATE_TYPE_BITS`]) and must
    /// not be members of one set. Then the type 1 gives [`Self::create_candidate_angle`] of (g1, g2), and of (g2, g1)
    /// if option 10230 is 1. The type 0 gives [`Self::create_candidate_distances`].
    ///
    /// # Panics
    ///
    /// For a relative transform node: the port keeps no member list of it.
    fn create_candidate_dimensions(&mut self, run: &mut AutodimRun, kind: i32, g1: Id<GNode>, g2: Id<GNode>) {
        for (index, g) in [g1, g2].into_iter().enumerate() {
            let bits = self.geometry(g).type_bit;
            if bits & SET_TYPE_BITS != 0 {
                // The members of the set (slot 26), from the head: a member with the internal status 13, or each
                // member if g2 has the status 13, takes the place of the set (0x2a5255 and 0x2a5359).
                let Some(members) = self.g_nodes[g].app_set.as_deref().map(|data| data.members) else {
                    not_ported(
                        "the members of a relative transform node in create_candidate_dimensions",
                        0x2a_51d0,
                        "part f",
                    );
                };
                for m in nodes_of(&self.g_nodes, &self.g_lists, members) {
                    if self.s_status(m) == S_UNDERDEFINED || self.s_status(g2) == S_UNDERDEFINED {
                        if index == 0 {
                            self.create_candidate_dimensions(run, kind, m, g2);
                        } else {
                            self.create_candidate_dimensions(run, kind, g1, m);
                        }
                    }
                }
                return;
            }
            if bits & CANDIDATE_TYPE_BITS == 0 {
                return;
            }
        }
        let set = self.my_set(g1);
        if set.is_some() && set == self.my_set(g2) {
            return;
        }
        match kind {
            1 => {
                self.create_candidate_angle(run, g1, g2);
                if self.globals.options.get(AUTODIM_BOTH_ANGLES) == 1 {
                    self.create_candidate_angle(run, g2, g1);
                }
            }
            0 => self.create_candidate_distances(run, g1, g2),
            _ => {}
        }
    }

    /// `DCM2_idimension_system::create_candidate_angle(g1, g2)` (0x2a5050). O(1) plus the check.
    ///
    /// Two angular geometries (`an_angular_geometry(false)`) of different offset trees (`offset_base` of the node
    /// data), not parallel and not perpendicular. If option 10230 is not 1 and the type of g1 is more than the type
    /// of g2, the two change places. Then an ANGLE of `DCM2_dm_measured_angle(g1, g2)` (0x38d830) and
    /// [`Self::check_and_add`].
    fn create_candidate_angle(&mut self, run: &mut AutodimRun, g1: Id<GNode>, g2: Id<GNode>) {
        if !self.an_angular_geometry(g1) || !self.an_angular_geometry(g2) {
            return;
        }
        if self.offset_root(g1) == self.offset_root(g2)
            || self.same_parallel_class(g1, g2)
            || self.g_perpendicular(g1, g2)
        {
            return;
        }
        let both = self.globals.options.get(AUTODIM_BOTH_ANGLES) == 1;
        let (a, b) = if !both && self.geometry(g1).kind.0 > self.geometry(g2).kind.0 {
            (g2, g1)
        } else {
            (g1, g2)
        };
        let value = self.dm_measured_angle(a, b);
        let dimension = AutoDimension::plain(ConstraintKind::ANGLE, value);
        self.check_and_add(run, dimension, a, Some(b));
    }

    /// `DCM2_idimension_system::create_candidate_distances(g1, g2)` (0x2a4450). O(1) plus the check.
    ///
    /// The node whose offset base has the lower geometry type comes first. With a type more than 1 (a curve):
    /// two nodes of one offset tree get a DISTANCE of |d2 − d1| with slot 129 of each geometry (the offset
    /// distance), and other curves get the help point candidates of [`Self::gm_generate_dimensions`]: each pair (h1,
    /// h2) gives a `DCM2_help_point_dimension` with the value |h1 − h2| (slot 3 of each help point with `true`), and
    /// the help point of each geometry with a type more than 1. Two points, a point and a line, or two parallel lines
    /// get a DISTANCE of |p − q| with `DCM2_gm_near_point(&q, G2, G1, null)` (0x5ccef0) and q = (0, 0) before the call.
    ///
    /// # Panics
    ///
    /// Where [`Self::gm_generate_dimensions`] panics.
    fn create_candidate_distances(&mut self, run: &mut AutodimRun, g1: Id<GNode>, g2: Id<GNode>) {
        let base_type = |s: &Self, g: Id<GNode>| s.geometry(s.offset_root(g)).kind.0;
        let (g1, g2) = if base_type(self, g1) > base_type(self, g2) {
            (g2, g1)
        } else {
            (g1, g2)
        };
        let (t1, t2) = (self.geometry(g1).kind.0, self.geometry(g2).kind.0);
        let (u1, u2) = (
            u32::from_ne_bytes(t1.to_ne_bytes()),
            u32::from_ne_bytes(t2.to_ne_bytes()),
        );
        if (u1 | u2) > 1 {
            if self.shares_offset_tree(g1, g2) {
                let d2 = self.slot_offset_distance(g2);
                let d1 = self.slot_offset_distance(g1);
                let dimension = AutoDimension::plain(ConstraintKind::DISTANCE, (d2 - d1).abs());
                self.check_and_add(run, dimension, g1, Some(g2));
                return;
            }
            for (r1, r2) in self.gm_generate_dimensions(g1, g2) {
                // The original reads slot 3 of the two help points (h2, then h1) in each pass of the loop, after the
                // check of the last candidate: the check can regenerate a spline (`regenerate_for_check`, 0x2dad10).
                let view = self.bond_globals().view;
                let (b1, b2) = (self.bond_geometry(g1), self.bond_geometry(g2));
                let h2 = HelpEnd::of(&r2, &b2, &view);
                let h1 = HelpEnd::of(&r1, &b1, &view);
                let (v1, v2) = (h1.point, h2.point);
                let difference = d3u::geom::Vec2::new(v1[0], v1[1]) - d3u::geom::Vec2::new(v2[0], v2[1]);
                let dimension = AutoDimension {
                    kind: ConstraintKind::DISTANCE,
                    value: difference.length(),
                    direction: None,
                    help: [(u1 > 1).then_some(h1), (u2 > 1).then_some(h2)],
                };
                self.check_and_add(run, dimension, g1, Some(g2));
            }
            return;
        }
        if (u1 & u2) == 0 || self.same_parallel_class(g1, g2) {
            let view = self.bond_globals().view;
            let linear = self.globals.resolutions.linear;
            let (p, q, _) = gm_near_point(&self.bond_geometry(g2), &self.bond_geometry(g1), &view, linear);
            let dimension = AutoDimension::plain(ConstraintKind::DISTANCE, (p - q).length());
            self.check_and_add(run, dimension, g1, Some(g2));
        }
    }

    /// `DCM2_gm_generate_dimensions(G1, G2, h1, h2, 20, false)` (0x5aca50) of the candidate distances: the pairs of
    /// help objects (h1 on G1, h2 on G2), in the present view. The function is the one that the deduce and the
    /// auto-constrain also call: refer to [`crate::measure::generate_dimensions::gm_generate_dimensions`]. The caller
    /// reads the positions of the help points later. O(1).
    ///
    /// # Panics
    ///
    /// For the pairs of types that the shared function does not have (an ellipse, the curves with turning points).
    fn gm_generate_dimensions(&self, g1: Id<GNode>, g2: Id<GNode>) -> Vec<(GeneratedHelp, GeneratedHelp)> {
        let globals = self.bond_globals();
        let (b1, b2) = (self.bond_geometry(g1), self.bond_geometry(g2));
        crate::measure::generate_dimensions::gm_generate_dimensions(&b1, &b2, 20, false, &globals)
    }

    /// `DCM2_idimension_system::check_and_add(dimension, g1, g2)` (0x2a4300). O(n) plus the check.
    ///
    /// 1. `DCM2_idimension_system::check(dimension, type, g1, g2, null, null)` (0x2dcf90,
    ///    [`Self::idim_check_with_value`]). The result 2 (`DCM_CHECK_RESULT_NOT_POSSIBLE`) deletes the dimension.
    /// 2. Slot 3 of the dimension, `autodim_weight(G1, G2)` (0x380af0): the callback `autodim_weight(type, value,
    ///    ag1, ag2, null, null, 0.0, 0.0)`. A negative weight (or NaN) deletes the dimension.
    /// 3. The counter of the manager (+36) gets 1 more, and the heap gets a `DCM2_heap_dimension` with the weight, the
    ///    dimension, the two nodes, and the new counter.
    ///
    /// One geometry (a radius) gets `check(dimension, type, g, null)` (0x2dd6c0, [`Self::idim_check_r`]) in step 1,
    /// and the weight has a null second application pointer. A directed dimension gets the weight of slot 3 of
    /// `DCM2_directed_dimension` (0x381590): `autodim_dir_weight(1, value, ag1, ag2, vector, null, null, null, 0.0,
    /// 0.0)`. A help point dimension gets slot 3 of `DCM2_help_point_dimension` (0x380e10): `set_output_vars_1` and
    /// `set_output_vars_2` give the position of the help point of a circle (slot 3 with `true`) and the parameter 0.0,
    /// and null and 0.0 for a point or a line. A `DCM2_directed_hp_dimension` (0x381cb0) gives the help points to
    /// `autodim_dir_weight` in the same manner.
    fn check_and_add(&mut self, run: &mut AutodimRun, dimension: AutoDimension, g1: Id<GNode>, g2: Option<Id<GNode>>) {
        if self.check_candidate(run.p, dimension, g1, g2) == NOT_POSSIBLE {
            return;
        }
        let apps = [Some(g1), g2].map(|g| g.map_or(dcm_types::AppPtr::NULL, |g| self.geometry(g).app));
        let (points, values) = HelpEnd::outputs(dimension.help);
        let weight = if let Some(vector) = dimension.direction {
            let kind = dcm_types::ffi::DCM_directed_type(DIRECTED_FIXED);
            let null = dcm_types::AppPtr::NULL;
            self.app
                .autodim_dir_weight(kind, dimension.value, apps, Some(vector), null, points, values)
        } else {
            let d_type = DType::try_from(dcm_types::ffi::DCM_d_type(dimension.kind.0))
                .expect("a candidate dimension has a public type");
            self.app.autodim_weight(d_type, dimension.value, apps, points, values)
        };
        if weight >= 0.0 {
            self.globals.geometry_counter = self.globals.geometry_counter.wrapping_add(1);
            let candidate = Candidate {
                weight,
                dimension,
                g1,
                g2,
                creation: self.globals.geometry_counter,
                node: None,
            };
            let heap = run.heap.as_mut().expect("initialise_autodimensioning makes the heap");
            heap.insert(candidate, |a, b| self.dim_heap_sort(a, b));
        }
    }

    /// `DCM2_idimension_system::check` of a candidate dimension: 0x2dcf90 with no application pointer and no changed
    /// flag for two g nodes ([`Self::idim_check_with_value`], with the vector of a directed dimension), 0x2dd6c0 for
    /// one ([`Self::idim_check_r`]). The result is a `DCM_check_result` value. O(n) plus the jiggles.
    pub(crate) fn check_candidate(
        &mut self,
        p: Id<super::super::Partition>,
        dimension: AutoDimension,
        g1: Id<GNode>,
        g2: Option<Id<GNode>>,
    ) -> i32 {
        use super::super::check::CheckDimension;
        let Some(second) = g2 else {
            return self.idim_check_r(p, dimension.kind, g1, dimension.value);
        };
        let check = dimension
            .direction
            .map_or(CheckDimension::Plain(dimension.kind), |[x, y]| {
                CheckDimension::Directed(d3u::geom::Vec2::new(x, y))
            });
        let help = dimension.help;
        self.idim_check_with_value(p, dimension.kind, g1, second, false, check, dimension.value, help)
    }

    /// `dim_heap_sort_fn(a, b)` (0x2a37d0), the comparison of the heap: `true` if the candidate `a` goes after `b`.
    /// The tolerance t is the angular resolution (manager globals +96, through the g node +64 of the first node of
    /// `a`). O(1), plus `relative_rank`.
    ///
    /// 1. The weights: |wa − wb| > t gives wb > wa.
    /// 2. The priority of the type (`type_priority`, 0xb88520): the distance 0, the angle 1, the minor radius 4, the
    ///    major radius 5, and the radius 6. Two nodes of one offset tree add 3 if one is the offset parent of the other
    ///    (slot 14 of the node data), else 2. The lower priority goes first.
    /// 3. The count of the lines of the nodes: the lower count goes first. The second nodes count only if `a` has
    ///    two nodes.
    /// 4. The first nodes: a node that is not fixed (+140 is not 0) goes after a fixed node. With two nodes, the same
    ///    for the second nodes, then each pair puts first its better node (`relative_rank` −1 changes the two places).
    /// 5. The ranks: the first nodes with one identity class (+144 more than 0) compare the second nodes (no compare
    ///    for one node, or for second nodes of one class), else the first nodes compare. A rank that is not 0 gives
    ///    `rank == −1`.
    /// 6. The values: |va − vb| > t gives va > vb.
    /// 7. The creation numbers: the same first node compares the second nodes (slot 22), and the same nodes compare
    ///    the creation numbers of the candidates (+72): the newer candidate goes after.
    pub(crate) fn dim_heap_sort(&self, a: &Candidate, b: &Candidate) -> bool {
        /// `type_priority` (0xb88520) for the types 0 thru 12: −1 for the types with no candidate.
        const TYPE_PRIORITY: [i32; 13] = [0, 1, -1, 6, -1, -1, -1, -1, -1, -1, 5, 4, -1];
        let tolerance = self.globals.resolutions.angular;
        if (a.weight - b.weight).abs() > tolerance {
            return b.weight > a.weight;
        }
        let priority = |c: &Candidate| {
            let mut p = usize::try_from(c.dimension.kind.0)
                .ok()
                .and_then(|k| TYPE_PRIORITY.get(k))
                .copied()
                .unwrap_or(-1);
            if let Some(g2) = c.g2
                && self.shares_offset_tree(c.g1, g2)
            {
                let parent =
                    self.g_nodes[c.g1].offset_parent == Some(g2) || self.g_nodes[g2].offset_parent == Some(c.g1);
                p += if parent { 3 } else { 2 };
            }
            p
        };
        let (pa, pb) = (priority(a), priority(b));
        if pa != pb {
            return pa < pb;
        }
        let line = |g: Id<GNode>| i32::from(self.geometry(g).kind == crate::model::kinds::GeometryKind::LINE);
        let (mut la, mut lb) = (line(a.g1), line(b.g1));
        if let Some(a2) = a.g2 {
            la += line(a2);
            lb += b.g2.map_or(0, line);
        }
        if la != lb {
            return la < lb;
        }
        let free = |g: Id<GNode>| self.g_nodes[g].fixed != super::super::nodes::FixedState::FIXED;
        if free(a.g1) != free(b.g1) {
            return free(a.g1);
        }
        let (mut a1, mut a2, mut b1, mut b2) = (a.g1, a.g2, b.g1, b.g2);
        if let Some(second) = a.g2 {
            let other =
                b.g2.expect("dim_heap_sort_fn (0x2a37d0) reads the second node of b for a second node of a");
            if free(second) != free(other) {
                return free(second);
            }
            if self.g_relative_rank(a.g1, second) == -1 {
                (a1, a2) = (second, Some(a.g1));
            }
        }
        if let Some(second) = b.g2
            && self.g_relative_rank(b.g1, second) == -1
        {
            (b1, b2) = (second, Some(b.g1));
        }
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        let same_class = |x: Id<GNode>, y: Id<GNode>| class(x) > 0 && class(x) == class(y);
        let rank = if same_class(a1, b1) {
            match (a2, b2) {
                (None, _) => 0,
                (Some(x), Some(y)) if same_class(x, y) => 0,
                (Some(x), y) => self.g_relative_rank(x, y.expect("a second node of b")),
            }
        } else {
            self.g_relative_rank(a1, b1)
        };
        if rank != 0 {
            return rank == -1;
        }
        let (va, vb) = (a.dimension.value, b.dimension.value);
        if (va - vb).abs() > tolerance {
            return va > vb;
        }
        let creation = |g: Id<GNode>| self.geometry(g).creation_number;
        if b1 == a1 {
            match (a2, b2) {
                (None, _) => b.creation < a.creation,
                (Some(x), Some(y)) if x == y => b.creation < a.creation,
                (Some(x), y) => creation(x) > creation(y.expect("a second node of b")),
            }
        } else {
            creation(a1) > creation(b1)
        }
    }
}
