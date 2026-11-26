//! `add_d` and the dimension side of the cache refresh (notes section 111).
//!
//! The d node of the slice: the constructor with its two bonds, `just_constructed`, `activate`, and
//! `update_cache` with the frustum wrappers of 111.9. Each step that the slice does not reach panics with the task
//! that ports it, so that no path gives a silent difference.

use dcm_types::AppPtr;

use dcm_frustum::app::Application;

use super::nodes::{Bond, DNode, GNode, Geometry};
use super::{Partition, System};
use crate::measure::allowed::{GeometryFacts, allowed_two, n_constraints};
use crate::model::arena::Id;
use crate::model::dimension::{DimensionData, DirectedRecord, flags};
use crate::model::kinds::{ConstraintKind, GeometryKind};
use crate::model::list::move_to_list;

/// The internal status `UNRESOLVED`.
const UNRESOLVED: i32 = 1;
/// The geometry types that `DCM2_encode_help_points` counts as curves: the mask 0x3C107C on a type of 21 or less.
const CURVE_TYPES: u32 = 0x003C_107C;
/// The types whose `requires_parameter` (slot 84) is true: the mask 0x340070.
const PARAMETER_TYPES: u32 = 0x0034_0070;
/// The types of S of `set_rigidity` up to 24: the mask 0xD0B.
const RIGID_TYPES_LOW: u64 = 0x0D0B;
/// The types of S of `set_rigidity` from 25: the mask 0x100000FBF04445D at `t − 25`.
const RIGID_TYPES_HIGH: u64 = 0x0100_000F_BF04_445D;

/// The facts of one geometry of a g node for the permitted-pair rules. A geometry of the slice is no copy and no
/// offset, thus it is its own base and parent.
struct Facts<'a> {
    geometry: &'a Geometry,
    node: Id<GNode>,
}

impl GeometryFacts for Facts<'_> {
    type Identity = Id<GNode>;
    fn kind(&self) -> GeometryKind {
        self.geometry.kind
    }
    fn identity(&self) -> Id<GNode> {
        self.node
    }
    fn copy_base(&self) -> Id<GNode> {
        self.node
    }
    fn offset_parent(&self) -> Id<GNode> {
        self.node
    }
}

/// Return `true` if a raw geometry type is a curve for `DCM2_encode_help_points`.
fn is_curve(kind: GeometryKind) -> bool {
    u32::try_from(kind.0).is_ok_and(|t| t <= 21 && CURVE_TYPES & (1 << t) != 0)
}

/// `g_can_have_half_space` (0x384d10) for the types 0, 38, and 43: the type rule on the type of `own`, with `other`
/// as the other geometry (notes sections 94.5 and 111.9). Two different geometries never have the same parent.
fn can_have_half_space(own: GeometryKind, other: GeometryKind, circle_rule: bool) -> bool {
    match own.0 {
        1 | 12 => true,
        2 => circle_rule,
        3..=6 | 18..=21 => matches!(other.0, 0 | 2 | 12),
        _ => false,
    }
}

impl<F: Application> System<F> {
    /// Add a dimension or a constraint between two geometries: `DCM2_idim_sys_manager::add_d(ad, g1, g2, false)`
    /// (0x68e830) and the partition `add_d` (0x6506a0).
    ///
    /// First, `merge` (0x6a6ed0) puts the partitions of the two nodes together (notes section 111.3). The merge
    /// occurs also for a null `ad` and for a refused pair. Then the callbacks: `dimension_type`, then
    /// `dimension_point` for each curve end of a type that can have a help point, then the full refresh of
    /// `update_d_cache`. A null `ad` or a pair that `DCM2_dm_allowed` refuses gives `None`.
    ///
    /// # Panics
    ///
    /// For each path that the slice does not reach, with the task that ports it: one geometry (`g1 == g2`), the
    /// replay commands, the types 18 to 22 and 36, and the directed distances with a line.
    pub fn add_d(&mut self, ad: AppPtr, g1: Id<GNode>, g2: Id<GNode>) -> Option<Id<DNode>> {
        assert!(g1 != g2, "add_d with one geometry (0x631200) comes with task B.3");
        let (p1, p2) = (self.partition_of(g1), self.partition_of(g2));
        let target = self.merge(p1, p2);
        let d = self.add_d_to_partition(target, ad, g1, g2);
        // The manager deletes the two checkers after each add, also after a null result.
        self.re_evaluate_checker = None;
        d
    }

    /// The partition `add_d` (0x6506a0): the part of [`Self::add_d`] in the partition `p` of the two nodes.
    fn add_d_to_partition(&mut self, p: Id<Partition>, ad: AppPtr, g1: Id<GNode>, g2: Id<GNode>) -> Option<Id<DNode>> {
        if ad.is_null() {
            return None;
        }
        let kind = ConstraintKind(self.app.dimension_type(ad) as i32);
        let allowed = allowed_two(
            kind,
            &Facts {
                geometry: &self.g_nodes[g1].geometry,
                node: g1,
            },
            &Facts {
                geometry: &self.g_nodes[g2].geometry,
                node: g2,
            },
        );
        if !allowed {
            return None;
        }
        assert!(
            !matches!(self.partitions[p].last_command, 8 | 9),
            "the replay path of add_d comes with task K.4"
        );
        assert!(
            !matches!(kind.0, 18..=22 | 36),
            "the normal and the equal derivative d nodes come with tasks B.3 and B.4"
        );
        match self.partitions[p].e_status {
            4 => {
                self.reset_partition(p, true);
                self.partitions[p].e_status = 5;
            }
            5 => {}
            _ => self.reset_partition(p, true),
        }
        let d = self.new_d_node(p, ad, g1, g2, kind);
        self.just_constructed(d);
        self.activate(d);
        self.update_d_cache(d, true);
        self.partitions[p].balance_valid = false;
        for g in [g1, g2] {
            let list = &mut self.g_nodes[g].app_d_nodes;
            if !list.contains(&d) {
                list.push(d);
            }
        }
        assert!(
            !matches!(self.d_nodes[d].data.directed.map(|r| r.kind), Some(2 | 3)),
            "a directed distance with a reference line comes with task B.4"
        );
        Some(d)
    }

    /// The d node constructor (0x405980) with its two bonds (0x61dae0) and `make_dimension_data` (0x405700).
    ///
    /// The d node goes to the head of the dimension list of the partition `p`, and each bond to the head of the
    /// bond list of its g node. The help points of the ends come from `DCM2_encode_help_points` (0x383710), with
    /// its callbacks.
    fn new_d_node(
        &mut self,
        p: Id<Partition>,
        ad: AppPtr,
        g1: Id<GNode>,
        g2: Id<GNode>,
        kind: ConstraintKind,
    ) -> Id<DNode> {
        let code = self.encode_help_points(ad, kind, g1, g2);
        let kinds = (self.g_nodes[g1].geometry.kind, self.g_nodes[g2].geometry.kind);
        let mut data = DimensionData::new(kind, true, 0.0, 0, None, Some(kinds));
        data.help_points = [code & 1 != 0, code & 2 != 0];
        self.globals.node_counter = self.globals.node_counter.wrapping_add(1);
        let creation_number = self.globals.node_counter;
        // The d node needs its bond ids, and each bond needs the d node id: the arena gives the next ids in order.
        let d = self.d_nodes.next_id();
        let h1 = self.new_bond(d, g1);
        let h2 = self.new_bond(d, g2);
        self.bonds[h1].pair = Some(h2);
        self.bonds[h2].pair = Some(h1);
        let inserted = self.d_nodes.insert(DNode {
            links: crate::model::list::Links::default(),
            app: ad,
            data,
            bonds: [h1, h2],
            kind,
            rows: 0,
            creation_number,
            s_status: [16; 3],
            help_point_class: 0,
            properties: -1,
            flags: 0,
            rigid: false,
            status: 0,
            previous_status: [0, 0],
            number: 0,
            walk: false,
        });
        debug_assert_eq!(inserted, d, "the arena gave the announced id");
        let list = self.partitions[p].dimensions;
        move_to_list(&mut self.d_nodes, &mut self.d_lists, d, Some(list), None);
        d
    }

    /// `DCM2_h_node::DCM2_h_node(d, g)` (0x61dae0): a bond at the head of the bond list of `g`. Each of the two
    /// counters of the list increases by 1.
    fn new_bond(&mut self, d: Id<DNode>, g: Id<GNode>) -> Id<Bond> {
        let list = self.g_nodes[g].bonds;
        let bond = self.bonds.insert(Bond {
            links: crate::model::list::Links::default(),
            g_node: g,
            d_node: d,
            pair: None,
        });
        move_to_list(&mut self.bonds, &mut self.bond_lists, bond, Some(list), None);
        let counts = &mut self.g_nodes[g].bond_counts.0;
        counts[0] += 1;
        counts[1] += 1;
        bond
    }

    /// `DCM2_encode_help_points(app, dim, t, G1, G2, pgm)` (0x383710): bit 0 for a help point on G1, bit 1 on
    /// G2. For the types 0, 6, 7, 18, and 38, each curve end asks `dimension_point`, G1 first.
    ///
    /// # Panics
    ///
    /// For an end that needs a parameter (task B.3), and for the types 13, 19 to 22, 36, 49 to 59, and 25
    /// (tasks B.3 and B.4).
    fn encode_help_points(&mut self, ad: AppPtr, kind: ConstraintKind, g1: Id<GNode>, g2: Id<GNode>) -> u8 {
        let (k1, k2) = (self.g_nodes[g1].geometry.kind, self.g_nodes[g2].geometry.kind);
        match kind.0 {
            0 | 6 | 7 | 18 | 38 => {}
            13 | 19..=22 | 25 | 36 | 49..=59 => {
                panic!("the help points of type {} come with tasks B.3 and B.4", kind.0)
            }
            _ => return 0,
        }
        let (c1, c2) = (is_curve(k1), is_curve(k2));
        if c1 && c2 && kind.0 == 6 {
            return 0;
        }
        let end = |g: Id<GNode>| -> u8 {
            let geometry = &self.g_nodes[g].geometry;
            let t = u32::try_from(geometry.kind.0).unwrap_or(u32::MAX);
            assert!(
                !(t <= 21 && PARAMETER_TYPES & (1 << t) != 0) && (geometry.kind.0 & !16) != 3,
                "the help parameters of curves and ellipses come with task B.3"
            );
            u8::from(self.app.dimension_point(ad, geometry.app).is_some())
        };
        let mut code = 0;
        if c1 {
            code += end(g1);
        }
        if c2 {
            code += 2 * end(g2);
        }
        code
    }

    /// `DCM2_d_node::just_constructed()` (slot 39, 0x412f50): CONCENTRIC between two points becomes COINCIDENT,
    /// the flag bits, the identity bit, the property bits, and the rows. No callback.
    fn just_constructed(&mut self, d: Id<DNode>) {
        let (k1, k2) = self.end_kinds(d);
        if self.d_nodes[d].kind == ConstraintKind::CONCENTRIC && k1 == GeometryKind::POINT && k2 == GeometryKind::POINT
        {
            self.d_nodes[d].kind = ConstraintKind::COINCIDENT;
            self.d_nodes[d].data.kind = ConstraintKind::COINCIDENT;
        }
        self.set_dimension_properties(d);
        let t = self.d_nodes[d].kind.0;
        if t == 6 {
            // `set_identity` (0x400e90): the classes of the two geometries, with 12 as 2.
            let class = |k: GeometryKind| if k.0 == 12 { 2 } else { k.0 };
            if class(k1) == class(k2) {
                self.d_nodes[d].flags |= 1;
            }
        }
        let b0 = self.d_nodes[d].flags & 1 != 0;
        let lines = k1 == GeometryKind::LINE && k2 == GeometryKind::LINE;
        let circle1 = matches!(k1.0, 2 | 12);
        let ellipse1 = k1 == GeometryKind::ELLIPSE;
        // The bits 1 and 3 with B0 need `a_concentric_geometry` and `an_alias_parametric` (task B.3): a point,
        // a line, and a circle give `false` for them.
        let p = [
            b0 || (lines && t == 0),
            t == 2,
            b0,
            matches!(t, 4 | 5),
            t == 12 || (b0 && circle1),
            t == 44 || (b0 && ellipse1),
            t == 45 || (b0 && ellipse1),
            t == 72,
        ];
        let node = &mut self.d_nodes[d];
        node.properties = p
            .into_iter()
            .enumerate()
            .filter(|&(_, on)| on)
            .fold(0, |bits, (k, _)| bits | 1 << k);
        match t {
            6 => {
                if node.flags & 1 != 0 {
                    node.flags |= 0x100;
                }
            }
            2 | 43 => node.flags |= 0x100,
            0 if lines => node.flags |= 0x100,
            _ => {}
        }
        self.set_n_constraints(d);
        self.d_nodes[d].data.initialise_roots(false);
    }

    /// `set_n_constraints()` (slot 158, 0x4028c0): the rows of `DCM2_dm_n_constraints`.
    fn set_n_constraints(&mut self, d: Id<DNode>) {
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let rows = n_constraints(
            self.d_nodes[d].kind,
            &Facts {
                geometry: &self.g_nodes[g1].geometry,
                node: g1,
            },
            &Facts {
                geometry: &self.g_nodes[g2].geometry,
                node: g2,
            },
        );
        self.d_nodes[d].rows = rows;
    }

    /// Return the geometry types of the two ends of a d node.
    fn end_kinds(&self, d: Id<DNode>) -> (GeometryKind, GeometryKind) {
        let [h1, h2] = self.d_nodes[d].bonds;
        (
            self.g_nodes[self.bonds[h1].g_node].geometry.kind,
            self.g_nodes[self.bonds[h2].g_node].geometry.kind,
        )
    }

    /// `set_dimension_properties()` (slot 41, 0x406850): the flag bits that select the query callbacks.
    fn set_dimension_properties(&mut self, d: Id<DNode>) {
        let (k1, k2) = self.end_kinds(d);
        let t = self.d_nodes[d].kind.0;
        let lin = (k1.0 & !2) == 1;
        let implies_pp = match t {
            0 => k1 == GeometryKind::LINE && k2 == GeometryKind::LINE,
            6 | 16 | 26 => (k1 == k2) && matches!(k1.0, 1 | 3),
            _ => false,
        };
        let pp = matches!(t, 4 | 5) || (lin && t == 9) || implies_pp;
        let rigid = match t {
            25 => self.globals.options.get(10330) != 0,
            0 | 1 | 31 => self.globals.options.get(10340) != 0,
            _ => false,
        };
        let f = &mut self.d_nodes[d].data.flags;
        for (bit, on) in [
            (flags::READ_PP_ALIGNMENT, pp),
            (flags::READ_TAN_ALIGNMENT, t == 7),
            (flags::READ_NORM_ALIGNMENT, false),
            (flags::READ_RIGIDITY, rigid),
            (flags::READ_ED_ALIGNMENT, matches!(t, 19..=22 | 36)),
        ] {
            if on {
                *f |= bit;
            } else {
                *f &= !bit;
            }
        }
    }

    /// `DCM2_d_node::activate(true)` (slot 52, 0x414b30) for a new d node: the rows, the status `UNRESOLVED`, and
    /// the help point class. No callback. The root steps (`set_root_number`, `set_circle_root`, and
    /// `DCM2_dynamic_root_update`) come with tasks G.5 and G.7.
    fn activate(&mut self, d: Id<DNode>) {
        self.set_n_constraints(d);
        let k = super::edit::status_slot(self.globals.apply_state.0);
        let node = &mut self.d_nodes[d];
        node.s_status[k] = UNRESOLVED;
        let status = node.s_status[k];
        node.s_status = [status; 3];
        node.data.flags &= !flags::ROOT_LOCK;
        node.data.flags &= !0xE000;
        node.flags &= !2;
        // `classify_help_point_type` (0x40b020): 0 with no help point.
        node.help_point_class = match node.data.help_points {
            [false, false] => 0,
            _ => panic!("the help point class of a d node with a help point comes with task G.7"),
        };
    }

    /// `DCM2_d_node::update_cache(full)` (slot 50, 0x4080d0) and `DCM2_dimension_data::update_cache` (0x385740):
    /// the dimension refresh with its callbacks (notes section 111.9).
    ///
    /// The full refresh asks, in this order and only with their flag bits: `directed_distance`, `dd_alignment`,
    /// `dimension_alignment`, `tangent_alignment`, `dimension_rigid`, `dimension_half_space`, `normal_alignment`, and
    /// `dimension_value`. The refresh that is not full asks only `dimension_value`.
    pub(crate) fn update_d_cache(&mut self, d: Id<DNode>, full: bool) {
        self.update_cache_status(2);
        if full {
            self.set_dimension_properties(d);
        }
        let ad = self.d_nodes[d].app;
        let t = self.d_nodes[d].kind.0;
        assert!(
            self.d_nodes[d].data.help_points == [false, false],
            "the refresh of a help point (update_hp_cache) comes with task G.7"
        );
        if full {
            self.read_directed_distance(d, ad);
            let data = &self.d_nodes[d].data;
            let f = data.flags;
            if f & flags::READ_PP_ALIGNMENT != 0 {
                let a = self.app.dimension_alignment(ad).0;
                assert!(t != 9, "the symmetry alignment comes with task B.4");
                let filtered = match t {
                    5 if matches!(a, 2 | 3) => 0,
                    5 => a,
                    _ if matches!(a, 4 | 5) => 0,
                    _ => a,
                };
                self.d_nodes[d].data.alignments[0] = filtered;
            }
            assert!(
                f & flags::READ_ED_ALIGNMENT == 0,
                "the equal derivative alignment comes with task B.3"
            );
            if f & flags::READ_TAN_ALIGNMENT != 0 {
                self.d_nodes[d].data.alignments[2] = self.app.tangent_alignment(ad).0;
            }
            if f & flags::READ_RIGIDITY != 0 {
                self.d_nodes[d].data.rigidity = self.app.dimension_rigid(ad).0;
            }
            self.read_half_spaces(d, ad);
            // F bit 0x40000000 (normal alignment) is never set for a plain d node.
        }
        let option_10430 = self.globals.options.flag(10430);
        let app = &self.app;
        self.d_nodes[d]
            .data
            .update_cached_value(full, option_10430, |_| app.dimension_value(ad));
        if full {
            self.set_rigidity(d);
            self.set_alignment(d);
            assert!(
                self.d_nodes[d].data.half_spaces == [0, 0],
                "update_roots_from_half_space (DCM2_dynamic_root_update) comes with task G.7"
            );
        }
    }

    /// `update_cached_dir_dist_data` (0x385520) and `update_cached_dd_alignment` (0x3856b0).
    fn read_directed_distance(&mut self, d: Id<DNode>, ad: AppPtr) {
        if self.d_nodes[d].data.flags & flags::CURVE_DISTANCE == 0 {
            self.d_nodes[d].data.directed = None;
        } else {
            let answer = self.app.directed_distance(ad);
            let data = &mut self.d_nodes[d].data;
            // Unsigned compares: 0 deletes, 1 to 3 keep a record, and other values keep the old record.
            match u32::try_from(answer.kind.0) {
                Ok(0) => data.directed = None,
                Ok(1) => {
                    let direction = d3u::geom::Vec2::new(answer.direction[0], answer.direction[1]);
                    data.directed = Some(DirectedRecord {
                        kind: 1,
                        direction,
                        line: None,
                    });
                }
                Ok(r @ (2 | 3)) => {
                    data.directed = Some(DirectedRecord {
                        kind: r as i32,
                        direction: d3u::geom::Vec2::ZERO,
                        line: Some(answer.line),
                    });
                }
                _ => {}
            }
        }
        let record = self.d_nodes[d].data.directed;
        let state = match record {
            Some(r) if (r.kind & !2) != 0 => {
                let a = self.app.dd_alignment(ad).0;
                match u32::try_from(a) {
                    Ok(2) => 1,
                    Ok(3) => 2,
                    Ok(0 | 1 | 4 | 5) => 0,
                    _ => 2,
                }
            }
            Some(_) => self.d_nodes[d].data.dd_alignment_state,
            None => 0,
        };
        self.d_nodes[d].data.dd_alignment_state = state;
    }

    /// `update_cached_half_spaces` (0x3850e0) for the types 0, 38, and 43: both half spaces become 0, then one
    /// `dimension_half_space` call asks for the permitted ones.
    fn read_half_spaces(&mut self, d: Id<DNode>, ad: AppPtr) {
        self.d_nodes[d].data.half_spaces = [0, 0];
        let t = self.d_nodes[d].kind.0;
        assert!(t != 13, "the half spaces of an equal distance come with task B.4");
        if !matches!(t, 0 | 38 | 43) {
            return;
        }
        let [h1, h2] = self.d_nodes[d].bonds;
        let (g1, g2) = (self.bonds[h1].g_node, self.bonds[h2].g_node);
        let (k1, k2) = (self.g_nodes[g1].geometry.kind, self.g_nodes[g2].geometry.kind);
        let options = &self.globals.options;
        let circle = options.flag(1_038_100) || options.flag(1_000_560);
        let help = self.d_nodes[d].data.help_points;
        let want = (
            can_have_half_space(k1, k2, circle || help[0]),
            can_have_half_space(k2, k1, circle || help[1]),
        );
        if !want.0 && !want.1 {
            return;
        }
        let (a1, a2) = (self.g_nodes[g1].geometry.app, self.g_nodes[g2].geometry.app);
        let (r1, r2) = self.app.dimension_half_space(ad, a1, a2, want);
        let data = &mut self.d_nodes[d].data;
        if want.0 {
            data.half_spaces[0] = r1.0;
        }
        if want.1 {
            data.half_spaces[1] = r2.0;
        }
    }

    /// `set_rigidity()` (slot 38, 0xb85df0): the rigidity bit is the answer `DCM_DIMENSION_RIGID` for a type of S.
    fn set_rigidity(&mut self, d: Id<DNode>) {
        let node = &mut self.d_nodes[d];
        let t = node.kind.0;
        let in_s = match u32::try_from(t) {
            Ok(t @ 0..=24) => RIGID_TYPES_LOW & (1 << t) != 0,
            Ok(t @ 25..=88) => RIGID_TYPES_HIGH & (1 << (t - 25)) != 0,
            _ => false,
        };
        node.rigid = in_s && node.data.rigidity == 1;
    }

    /// `set_alignment(null)` (slot 258, 0x3ff6b0).
    ///
    /// # Panics
    ///
    /// For the types 4, 5, 7, and 9: their logicals and counters come with task B.1.
    fn set_alignment(&mut self, d: Id<DNode>) {
        assert!(
            !matches!(self.d_nodes[d].kind.0, 4 | 5 | 7 | 9),
            "the alignment logicals of parallel, perpendicular, tangent, and symmetric constraints come with task B.1"
        );
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::{Shape, TestApp};
    use dcm_types::enums::DType;

    fn system(shapes: &[(usize, Shape)], dimensions: &[(usize, DType, f64)]) -> System<TestApp> {
        let mut app = TestApp::default();
        app.shapes.extend(shapes.iter().copied());
        app.dimensions.extend(dimensions.iter().map(|&(a, t, v)| (a, (t, v))));
        System::new(app, 1.0e-8, 1000.0)
    }

    fn add(s: &mut System<TestApp>, a: usize) -> Id<GNode> {
        s.add_g(AppPtr::from_addr(a)).expect("a geometry")
    }

    #[test]
    fn a_point_point_distance_asks_the_measured_callbacks() {
        let mut s = system(
            &[(1, Shape::Point([0.0, 0.0])), (2, Shape::Point([3.0, 4.0]))],
            &[(9, DType::Distance, 10.0)],
        );
        let (g1, g2) = (add(&mut s, 1), add(&mut s, 2));
        s.app.take_log();
        let d = s.add_d(AppPtr::from_addr(9), g1, g2).expect("a distance");
        // Measured (notes 111.12 a): type, directed_distance, rigid, value.
        assert_eq!(
            s.app.take_log(),
            [
                "dimension_type(9)",
                "directed_distance(9)",
                "dimension_rigid(9)",
                "dimension_value(9)"
            ]
        );
        let node = &s.d_nodes[d];
        assert_eq!((node.rows, node.creation_number, node.data.value), (1, 1, 10.0));
        assert_eq!(s.g_nodes[g1].bond_counts.0, [1, 1]);
        assert_eq!(s.g_nodes[g2].app_d_nodes, [d]);
    }

    #[test]
    fn a_point_line_distance_asks_one_half_space() {
        let mut s = system(
            &[(1, Shape::Point([0.0, 1.0])), (2, Shape::Line([0.0, 0.0], [1.0, 0.0]))],
            &[(9, DType::Distance, 2.0)],
        );
        let (g1, g2) = (add(&mut s, 1), add(&mut s, 2));
        s.app.take_log();
        s.add_d(AppPtr::from_addr(9), g1, g2).expect("a distance");
        // Measured (notes 111.12 b): no directed_distance, and the half space between the rigidity and the value.
        assert_eq!(
            s.app.take_log(),
            [
                "dimension_type(9)",
                "dimension_rigid(9)",
                "dimension_half_space(9, 1, 2, (false, true))",
                "dimension_value(9)"
            ]
        );
    }

    #[test]
    fn a_coincidence_of_two_points_asks_the_type_only_and_concentric_becomes_coincident() {
        let mut s = system(
            &[(1, Shape::Point([0.0, 0.0])), (2, Shape::Point([1.0, 0.0]))],
            &[(8, DType::Coincident, 0.0), (9, DType::Concentric, 0.0)],
        );
        let (g1, g2) = (add(&mut s, 1), add(&mut s, 2));
        s.app.take_log();
        let c = s.add_d(AppPtr::from_addr(8), g1, g2).expect("a coincidence");
        assert_eq!(s.app.take_log(), ["dimension_type(8)"]);
        assert_eq!(s.d_nodes[c].rows, 2);
        let k = s.add_d(AppPtr::from_addr(9), g1, g2).expect("a concentric constraint");
        assert_eq!(s.d_nodes[k].kind, ConstraintKind::COINCIDENT);
        // The new d node is at the head of the dimension list.
        let list = s.partitions[s.main].dimensions;
        assert_eq!(crate::model::list::nodes_of(&s.d_nodes, &s.d_lists, list), [k, c]);
    }
}
