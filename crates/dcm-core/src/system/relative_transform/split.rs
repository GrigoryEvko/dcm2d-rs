//! The resolve of a relative transform node (task C.1jj): `DCM2_instance_set_split_data` (0x28 bytes, constructor
//! 0x664220) and the slots 165 (`resolvable`, 0x94b990), 174 (`resolve`, 0x94bef0), and 178 (`mark_resolved`,
//! 0x94ba00) of `DCM2_relative_transform_node`.
//!
//! Each of the three slots makes a split data on the stack. Its constructor copies the two qwords +56 and +64 of the
//! node (the global data and the manager globals) and calls `determine_resolve_level` (0x664070). The split data has
//! the node (+16), the s index value (+24), the level (+32), and the code (+36).
//!
//! # The measured path (`gdb` in the API models of the seeds 1691, 2510, 1101, 1247, 2679, and 4474)
//!
//! The bond list of the node holds the bonds of the type 65 star d nodes of its EQUAL_RELATIVE_TRANSFORM stars
//! (`EQUAL_RELATIVE_TRANSFORM_CEN`). With two unresolved star d nodes, `two_point_splittable` (0x663da0) gives `true`
//! and the code 29. Slot 178 then gives the level of the split data, and slot 174 calls `split_off_two_point`
//! (0x6642a0). In each measured model `virtual_bond_type` (0x663b20) of the two points gives 0, and the centre path
//! makes a `DCM2_inst_marker_equal_distance_d_node` (0x464430). The model of the seed 2679 also has one unresolved
//! star d node: the code 28 and `split_off_one_point` (0x663c50).

use dcm_frustum::app::Application;

use crate::model::arena::Id;
use crate::model::list::{NodeList, nodes_of};
use crate::model::status::TStatus;
use crate::model::transform::Transform2d;
use crate::system::nodes::{Bond, DNode, GNode};
use crate::system::resolve::RESOLVED;
use crate::system::{Partition, System};

/// The internal status `NOT_RESOLVABLE` (2) of an s node.
const NOT_RESOLVABLE: i32 = 2;
/// The code of a node that resolves with no split (`determine_resolve_level`, `LABEL_3`).
pub const CODE_PLAIN: i32 = 4;
/// The code of the split of one point (`split_off_one_point`).
pub const CODE_ONE_POINT: i32 = 28;
/// The code of the split of two points (`split_off_two_point`).
pub const CODE_TWO_POINT: i32 = 29;
/// The geometry types of the one-point split: the set bits of 0x3C107F for the types 0 thru 21 (`unk_3C107F`).
const ONE_POINT_TYPES: u64 = 0x3C_107F;
/// The bit of the d node flag word +296 that `set_transients` (0x94cfc0) sets on a transient d node.
const TRANSIENT: u32 = 0x2_0000;
/// The s index value 2.0 of the split data (the qword 0x4000000000000000).
const S_VALUE: f64 = 2.0;
/// The geometry type of a line.
const LINE: i32 = 1;
/// The geometry type of a circle.
const CIRCLE: i32 = 2;
/// The geometry type 12, which `two_point_splittable` takes as a point or a circle.
const TYPE_12: i32 = 12;

/// The result of `DCM2_instance_set_split_data::determine_resolve_level` (0x664070).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InstanceSplitData {
    /// The s index value (+24): 0.0 from the constructor, 2.0 for the codes 4 and 28, and the value of
    /// `two_point_splittable` for the code 29
    pub s_value: f64,
    /// The resolve level (+32)
    pub level: i32,
    /// The code (+36): 0 (no resolve), 4, 28, or 29
    pub code: i32,
}

/// An instance marker: `DCM2_two_point_instance_marker` (0x230 bytes, constructor 0x6558d0, vtable 0xde4a20) or
/// `DCM2_one_point_instance_marker` (constructor 0x655840). The g node of the marker is a `DCM2_marker_g_node` of the
/// type `NOT_GEOMETRY` in the resolved list.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct InstanceMarker {
    /// The relative transform node (+536)
    pub node: Id<GNode>,
    /// The bonds of the star d nodes (+544, +552): the second is `None` for the one-point marker
    pub bonds: [Option<Id<Bond>>; 2],
}

impl InstanceSplitData {
    /// `true` for the codes 4, 28, and 29 (the test `v == 4 || v - 28 <= 1` of the three slots).
    #[must_use]
    pub const fn resolves(&self) -> bool {
        matches!(self.code, CODE_PLAIN | CODE_ONE_POINT | CODE_TWO_POINT)
    }
}

impl<F: Application> System<F> {
    /// `DCM2_instance_set_split_data(node)` (0x664220) with `determine_resolve_level` (0x664070). O(b) in the active
    /// bonds of the node.
    ///
    /// 1. A node that is fixed or frozen (+140 is not more than 1, an unsigned compare) gives the code 4 with no
    ///    active bond (the count +16 of the list +168), and else the code 0.
    /// 2. Else the walk of the active bonds from the head counts the d nodes whose status is not 11 (`RESOLVED`). The
    ///    first two are U1 and U2. After a bond with a next bond, the count 3 gives the code 0.
    /// 3. No such d node: the level 1, the code 4, and the s value 2.0. One: if U1 does not have the status 2,
    ///    the level 1, and for the type of `star_orig_gact` (slot 282) in the mask 0x3C107F also the code 28 and the
    ///    s value 2.0. Two: [`Self::two_point_splittable`] of U1 and U2, and with `true` the code 29 and its value.
    ///    Three gives the code 0.
    ///
    /// # Panics
    ///
    /// If `node` is not a relative transform node, and for a d node with no star (`DCM2_d_node::star_orig_gact`
    /// gives null, and the original stops with `BUG`).
    pub fn instance_split_data(&self, node: Id<GNode>) -> InstanceSplitData {
        assert!(
            self.g_nodes[node].relative_transform.is_some(),
            "DCM2_instance_set_split_data (0x664220) of a node that is not a relative transform"
        );
        let mut data = InstanceSplitData {
            s_value: 0.0,
            level: 0,
            code: 0,
        };
        let plain = InstanceSplitData {
            s_value: S_VALUE,
            level: 1,
            code: CODE_PLAIN,
        };
        let count = self.g_nodes[node].bond_counts.0[0];
        let free = u32::try_from(self.g_nodes[node].fixed.0).map_or(true, |f| f > 1);
        if !free {
            return if count == 0 { plain } else { data };
        }
        if count <= 0 {
            return plain;
        }
        let bonds = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[node].bonds);
        let mut unresolved: Vec<Id<DNode>> = Vec::new();
        let n = usize::try_from(count).unwrap_or(0);
        for (i, &h) in bonds.iter().take(n).enumerate() {
            let d = self.bonds[h].d_node;
            if self.d_status(d) != RESOLVED {
                unresolved.push(d);
            }
            if i + 1 < n && unresolved.len() == 3 {
                return data;
            }
        }
        match unresolved[..] {
            [] => plain,
            [d] => {
                if self.d_status(d) != NOT_RESOLVABLE {
                    let g = self.star_orig_gact(d);
                    data.level = 1;
                    let kind = self.geometry(g).kind.0;
                    if u32::try_from(kind).is_ok_and(|k| k <= 21 && ONE_POINT_TYPES >> k & 1 == 1) {
                        data.code = CODE_ONE_POINT;
                        data.s_value = S_VALUE;
                    }
                }
                data
            }
            [d1, d2] => {
                let (splittable, level, s) = self.two_point_splittable(d1, d2);
                if let Some(level) = level {
                    data.level = level;
                }
                if splittable {
                    data.code = CODE_TWO_POINT;
                    data.s_value = s;
                }
                data
            }
            _ => data,
        }
    }

    /// `DCM2_star_d_node::star_orig_gact()` (slot 282, 0x9cadf0): `gact_node` of the star of the star d node `d`.
    /// O(1).
    ///
    /// # Panics
    ///
    /// For a d node that is not a star d node: the base function (0x269310) gives null, and each caller of the
    /// relative transform split stops with `BUG`.
    #[must_use]
    pub fn star_orig_gact(&self, d: Id<DNode>) -> Id<GNode> {
        let star = (self.star_of_d(d))
            .unwrap_or_else(|| panic!("star_orig_gact (0x269310) of the d node {d:?} with no star gives null (BUG)"));
        self.gact_node(star)
    }

    /// `DCM2_star_d_node::star_orig_goth()` (slot 283, 0x9cae40): `goth_node` of the star of `d`. O(1).
    ///
    /// # Panics
    ///
    /// As [`Self::star_orig_gact`].
    #[must_use]
    pub fn star_orig_goth(&self, d: Id<DNode>) -> Id<GNode> {
        let star = (self.star_of_d(d))
            .unwrap_or_else(|| panic!("star_orig_goth (0x287960) of the d node {d:?} with no star gives null (BUG)"));
        self.goth_node(star)
    }

    /// `DCM2_instance_set_split_data::two_point_splittable(d1, d2, &level, &s)` (0x663da0). The results are the
    /// result, the level that the function writes (`None` if it returns before the write), and the s value. O(1).
    ///
    /// A status 2 of d1 or d2 gives `false` with no write. Else the level 1 and the value 2.0, with a1 and a2 the
    /// gact nodes (slot 282) and o1 and o2 the goth nodes (slot 283) of d1 and d2:
    ///
    /// - a1 a point, a circle, or the type 12: a line a2 gives `true`, and a2 of another type that is not a point,
    ///   a circle, or the type 12 gives `false`. Else (two points) `true` if the partition of a1 is not in a
    ///   localised mode (4 or 5), and in a localised mode `common_parametric_bond` decides (task K.5).
    /// - a1 a line and a2 a line: `false` if o1 and o2 are parallel (`DCM2_g_node::parallel`, the class +148). Else
    ///   `true`, and if |dir(a1) × dir(a2)| is less than the angular resolution A, the level 2 and that value.
    /// - a1 a line and a2 not a line: `true` for the types 0 and 2, and else the type 12.
    /// - a1 of another type: `false`.
    ///
    /// # Panics
    ///
    /// For two points in a localised mode (task K.5), and as [`Self::star_orig_gact`].
    #[must_use]
    pub fn two_point_splittable(&self, d1: Id<DNode>, d2: Id<DNode>) -> (bool, Option<i32>, f64) {
        if self.d_status(d1) == NOT_RESOLVABLE || self.d_status(d2) == NOT_RESOLVABLE {
            return (false, None, 0.0);
        }
        let (a1, a2) = (self.star_orig_gact(d1), self.star_orig_gact(d2));
        let (o1, o2) = (self.star_orig_goth(d1), self.star_orig_goth(d2));
        let (t1, t2) = (self.geometry(a1).kind.0, self.geometry(a2).kind.0);
        let point_like = |t: i32| matches!(t, 0 | CIRCLE | TYPE_12);
        if t1 != LINE {
            if !point_like(t1) {
                return (false, Some(1), S_VALUE);
            }
            if t2 == LINE {
                return (true, Some(1), S_VALUE);
            }
            if !point_like(t2) {
                return (false, Some(1), S_VALUE);
            }
            let p = self.partition_of(a1);
            assert!(
                !matches!(self.partitions[p].mode, 4 | 5),
                "common_parametric_bond (two_point_splittable, 0x663da0) in a localised mode comes with task K.5"
            );
            return (true, Some(1), S_VALUE);
        }
        if t2 != LINE {
            return (point_like(t2), Some(1), S_VALUE);
        }
        if self.g_parallel(o1, o2) {
            return (false, Some(1), S_VALUE);
        }
        let view = self.bond_globals().view;
        let (v1, v2) = (
            self.bond_geometry(a1).direction(&view),
            self.bond_geometry(a2).direction(&view),
        );
        // `D3U_vec2::operator*` is the cross product. `comisd` with `ja`: a NaN gives no level 2.
        let c = v1.cross(v2).abs();
        if self.globals.resolutions.angular > c {
            return (true, Some(2), c);
        }
        (true, Some(1), S_VALUE)
    }

    /// `DCM2_relative_transform_node::resolvable(&alt, …)` (slot 165, 0x94b990). The resolvable type (+288) becomes
    /// 0, then the code of the split data for the codes 4, 28, and 29. The result is the code. O(b).
    pub fn relative_transform_resolvable(&mut self, node: Id<GNode>) -> i32 {
        self.g_nodes[node].resolvable_type = 0;
        let data = self.instance_split_data(node);
        if data.resolves() {
            self.g_nodes[node].resolvable_type = data.code;
        }
        data.code
    }

    /// `DCM2_relative_transform_node::mark_resolved(&alt, want, prune)` (slot 178, 0x94ba00). For the codes 4, 28,
    /// and 29: `set_s_index_by_value` (0x901ee0) with the value of the split data, the resolvable type (+288) gets the
    /// code, and the result is the level. Else the result is 0 and the node does not change. O(b).
    pub fn relative_transform_mark_resolved(&mut self, node: Id<GNode>) -> i32 {
        let data = self.instance_split_data(node);
        if !data.resolves() {
            return 0;
        }
        self.set_s_index_by_value(node, data.s_value);
        self.g_nodes[node].resolvable_type = data.code;
        data.level
    }

    /// `DCM2_g_node::set_s_index_by_value(value)` (0x901ee0): the value, the case of `set_case_from_value`, and the
    /// bit 29 of +488 (`S_INDEX_SET`). O(1).
    pub(crate) fn set_s_index_by_value(&mut self, g: Id<GNode>, value: f64) {
        let node = &mut self.g_nodes[g];
        let mut s = crate::resolve::s_index::SIndex {
            value,
            case: node.s_index_case,
        };
        s.set_case_from_value();
        (node.s_index, node.s_index_case) = (s.value, s.case);
        node.flags |= crate::system::resolve::S_INDEX_SET;
    }

    /// `DCM2_relative_transform_node::resolve(R, U, D)` (slot 174, 0x94bef0). The result is `true` if the node
    /// resolves. O(b) and the cost of the split.
    ///
    /// 1. The code 0 gives `false`.
    /// 2. The code 4: `resolve_common(R)` (0x902ef0), slot 181 (`passify_all_active`), slot 176 (`move_supports`
    ///    on U), and slot 213 (`passify_transient_bonds`, 0x94ba80): the transient bonds (+536, +544, the count +552)
    ///    become passive. The result is `true`.
    /// 3. The codes 28 and 29: `suspend_graph_depths` (0x35c070, no state in the port: the collection of partial
    ///    resolving is not allowed), then `split_instance` (0x664e70): `split_off_one_point` for 28 and
    ///    [`Self::instance_split_off_two_point`] for 29. With `false`, slot 214 (`activate_transient_bonds`, 0x94bac0)
    ///    activates the transient bonds, and the count becomes 0.
    ///
    /// # Panics
    ///
    /// For the panics of the split.
    pub fn relative_transform_resolve(
        &mut self,
        p: Id<Partition>,
        node: Id<GNode>,
        unknown: Id<NodeList<GNode>>,
    ) -> bool {
        let data = self.instance_split_data(node);
        match data.code {
            0 => false,
            CODE_PLAIN => {
                self.chain_resolve_common(p, node);
                self.passify_all_active(node);
                self.move_supports(p, node, unknown);
                self.passify_transient_bonds(node);
                true
            }
            code => {
                let split = match code {
                    CODE_ONE_POINT => self.instance_split_off_one_point(p, node, unknown),
                    CODE_TWO_POINT => self.instance_split_off_two_point(p, node, unknown),
                    _ => false,
                };
                if !split {
                    self.activate_transient_bonds(node);
                    self.relative_transform_data_mut(node).transient_count = 0;
                }
                split
            }
        }
    }

    /// The data of the relative transform node `node`. O(1).
    ///
    /// # Panics
    ///
    /// If `node` is not a relative transform node.
    fn relative_transform_data_mut(&mut self, node: Id<GNode>) -> &mut super::RelativeTransformData {
        self.g_nodes[node]
            .relative_transform
            .as_deref_mut()
            .expect("a relative transform node has its data (+528 thru +555)")
    }

    /// `DCM2_relative_transform_node::passify_transient_bonds()` (slot 213, 0x94ba80): the first `count` (+552)
    /// transient bonds become passive (`DCM2_h_node::passify`). O(1).
    pub fn passify_transient_bonds(&mut self, node: Id<GNode>) {
        let data = *self.relative_transform_data_mut(node);
        for h in data
            .transients
            .iter()
            .take(usize::try_from(data.transient_count).unwrap_or(0))
        {
            if let Some(h) = *h {
                self.passify_bond(h);
            }
        }
    }

    /// `DCM2_relative_transform_node::activate_transient_bonds()` (slot 214, 0x94bac0): the first `count` (+552)
    /// transient bonds become active (`DCM2_h_node::activate`). O(1).
    pub fn activate_transient_bonds(&mut self, node: Id<GNode>) {
        let data = *self.relative_transform_data_mut(node);
        for h in data
            .transients
            .iter()
            .take(usize::try_from(data.transient_count).unwrap_or(0))
        {
            if let Some(h) = *h {
                self.activate_bond(h);
            }
        }
    }

    /// `DCM2_relative_transform_node::set_transients(d1, d2)` (0x94cfc0): the first bond (+120) of each d node that
    /// is not null goes into the transients (+536, then +544), the count (+552) is the number of these d nodes, and
    /// each d node gets the bit 0x20000 of +296. O(1).
    pub fn set_transients(&mut self, node: Id<GNode>, d1: Option<Id<DNode>>, d2: Option<Id<DNode>>) {
        let mut transients = [None, None];
        let mut count = 0;
        for d in [d1, d2].into_iter().flatten() {
            transients[count] = Some(self.d_nodes[d].bonds[0]);
            self.d_nodes[d].flags |= TRANSIENT;
            count += 1;
        }
        let data = self.relative_transform_data_mut(node);
        data.transients = transients;
        data.transient_count = i32::try_from(count).unwrap_or(0);
    }

    /// `DCM2_instance_set_split_data::split_off_two_point(R, U, D)` (0x6642a0). O(b) and the cost of the split.
    ///
    /// 1. The first two bonds of the list +168 of the node, from the head, active or passive, give the d nodes d1
    ///    and d2. `set_transients(d1, d2)`.
    /// 2. a1 and a2 are the gact nodes (slot 282), o1 and o2 the goth nodes (slot 283) of d1 and d2.
    ///    `virtual_bond_type(a1, a2)` ([`Self::virtual_bond_type`]) gives the path: the types 1, 4, and 5 the angle
    ///    path, the types 0, 6, and 7 the centre path, and each other type the result `false`.
    ///
    /// 3. The centre path with the two active centres (`instance_centre_split` of this module) can give `false`. Else
    ///    the marker (`two_point_instance_marker` of this module) and the result `true`.
    ///
    /// # Panics
    ///
    /// For the angle path (the equal angle d node, task C.1jj), and where the steps panic.
    pub fn instance_split_off_two_point(
        &mut self,
        p: Id<Partition>,
        node: Id<GNode>,
        unknown: Id<NodeList<GNode>>,
    ) -> bool {
        let (h1, h2) = self.first_two_bonds(node);
        let (d1, d2) = (self.bonds[h1].d_node, self.bonds[h2].d_node);
        self.set_transients(node, Some(d1), Some(d2));
        let (a1, a2) = (self.star_orig_gact(d1), self.star_orig_gact(d2));
        let (o1, o2) = (self.star_orig_goth(d1), self.star_orig_goth(d2));
        match self.virtual_bond_type(a1, a2) {
            1 | 4 | 5 => {
                // The label 13: with the two active angles (slot 296, `active_angle`) the original makes a
                // `DCM2_equal_angle_d_node` (0x4645a0) before the marker.
                assert!(
                    !(self.active_angle_component(d1) && self.active_angle_component(d2)),
                    "the equal angle d node of split_off_two_point (0x6642a0, 0x4645a0) comes with task C.1jj"
                );
                self.two_point_instance_marker(p, node, [h1, h2], unknown)
            }
            0 | 6 | 7 => {
                let centres = self.active_centre_component(d1) && self.active_centre_component(d2);
                if centres && !self.instance_centre_split(p, [a1, a2, o1, o2]) {
                    return false;
                }
                self.two_point_instance_marker(p, node, [h1, h2], unknown)
            }
            _ => false,
        }
    }

    /// The centre path of `split_off_two_point` (0x6642a0, the decompiled lines 216 thru 349) with the two active
    /// centres. `[a1, a2, o1, o2]` are the gact and the goth nodes of d1 and d2. The result is `false` for the label 38
    /// (the split returns `false`), and `true` for the path to the marker. O(1) and the cost of the slot 89 of the new
    /// d node.
    ///
    /// 1. A circle (the types 2 and 12) of the four nodes becomes its concentric point (`a_concentric_point(D, true,
    ///    stack)`, 0x5f1a40). The port has no measured model of this step.
    /// 2. If the identity classes (+144) of a1 and o2 are more than 0 and equal, and those of a2 and o1 also, the
    ///    result is `false`.
    /// 3. A line a1 and o1 with the points a2 and o2, or a line a2 and o2 with the points a1 and o1, give the test of
    ///    the sides: with the line L, its base point b and its direction u, and the point q, the value (q − b) × u for
    ///    each pair. If the two values are not less than the linear resolution in absolute value and they are on the
    ///    two sides of it, the result is `false`.
    /// 4. Else a `DCM2_inst_marker_equal_distance_d_node(a1, a2, o1, o2, h1, h2, D)` (0x464430) in the system dimension
    ///    list (+144): an EQUAL_DISTANCE d node between a1 and a2 with o1 and o2 as its third and fourth geometries
    ///    (hx nodes at +304 and +360, no application d node because the d node is in a system list), and its internal
    ///    dimension data (`new_dd_from_hps`, +328). Its class differs from `DCM2_equal_distance_d_node` only in the
    ///    slots of the export and slot 248. Then `just_constructed`, slot 51 (`initialise(false, true, false)`,
    ///    0x4655e0), slot 89 (`prepare_for_resolve(true, null, null)`, 0x4664b0), slot 375 of its equal size
    ///    (`initialise_value`), and `count_dimension(13)`. `collection_of_partial_resolving_allowed` is `false`.
    /// 5. With `collect_constraint_loops(2)`, a `DCM2_constraint_loop` of d1, d2, the stack, and the new d node as an
    ///    implied d node (task C.1jj).
    ///
    /// # Panics
    ///
    /// For a circle (step 1) and for the constraint loop of step 5: the port has no measured model of these steps.
    fn instance_centre_split(&mut self, p: Id<Partition>, nodes: [Id<GNode>; 4]) -> bool {
        assert!(
            nodes
                .iter()
                .all(|&g| !matches!(self.geometry(g).kind.0, CIRCLE | TYPE_12)),
            "a_concentric_point (0x5f1a40) of a circle in split_off_two_point (0x6642a0) comes with task C.1jj"
        );
        let [a1, a2, o1, o2] = nodes;
        let class = |g: Id<GNode>| self.g_nodes[g].identity_class;
        if class(a1) > 0 && class(a1) == class(o2) && class(a2) > 0 && class(a2) == class(o1) {
            return false;
        }
        let kind = |g: Id<GNode>| self.geometry(g).kind.0;
        let sides = if kind(a1) == LINE {
            (kind(o1) == LINE && kind(a2) == 0 && kind(o2) == 0).then_some([a1, a2, o1, o2])
        } else {
            (kind(a2) == LINE && kind(o2) == LINE && kind(a1) == 0 && kind(o1) == 0).then_some([a2, a1, o2, o1])
        };
        if let Some([l1, q1, l2, q2]) = sides {
            let view = self.bond_globals().view;
            let side = |line: Id<GNode>, point: Id<GNode>| {
                let l = self.bond_geometry(line);
                let q = self.bond_geometry(point).value(&view);
                // `D3U_vec2::operator*` is the cross product.
                (q - l.value(&view)).cross(l.direction(&view))
            };
            let (v1, v2) = (side(l1, q1), side(l2, q2));
            let r = self.globals.resolutions.linear;
            if r <= v1.abs() && r <= v2.abs() && ((v1 > r && r > v2) || (r > v1 && v2 > r)) {
                return false;
            }
        }
        let list = self.partitions[p].system_dimensions;
        let d = self.construct_plain_d_node(a1, a2, crate::model::kinds::ConstraintKind::EQUAL_DISTANCE, list);
        self.d_nodes[d].extra = [Some(o1), Some(o2)];
        let internal = self.new_dd_from_hps(
            dcm_types::AppPtr::NULL,
            crate::model::kinds::ConstraintKind::EQUAL_DISTANCE,
            o1,
            o2,
        );
        self.d_nodes[d].internal = Some(Box::new(internal));
        self.just_constructed(d);
        self.initialise_d_node_with(d, Some(false));
        self.prepare_equal_distance_for_resolve(d, true);
        let size = self
            .equal_size_of_d(d)
            .expect("slot 89 of an EQUAL_DISTANCE d node makes its equal size");
        self.initialise_equal_dist_value(size);
        self.partitions[p].global_data.count_dimension(13);
        assert!(
            !self.collect_constraint_loops(p, 2),
            "the constraint loop of split_off_two_point (0x6642a0, collect_constraint_loops(2)) comes with task C.1jj"
        );
        true
    }

    /// The label 18 of `split_off_two_point` (0x6642a0): the `DCM2_two_point_instance_marker(node, h1, h2, R)`
    /// (0x6558d0) and the steps after it, refer to [`Self::new_instance_marker`]. Then slot 177
    /// (`move_now_resolvable_to_unknown_list`) of the star of d1 (slot 296) and of the star of d2. The result is
    /// `true`. O(b) and the cost of the second resolve.
    fn two_point_instance_marker(
        &mut self,
        p: Id<Partition>,
        node: Id<GNode>,
        [h1, h2]: [Id<Bond>; 2],
        unknown: Id<NodeList<GNode>>,
    ) -> bool {
        self.new_instance_marker(p, node, [Some(h1), Some(h2)], unknown);
        for d in [self.bonds[h1].d_node, self.bonds[h2].d_node] {
            if let Some(star) = self.star_of_d(d) {
                let _ = self.move_now_resolvable_to_unknown_list(p, star, unknown);
            }
        }
        true
    }

    /// The first two bonds of the list +168 of `node`, from the head, active or passive (`*(list + 8)` and its next
    /// +16). O(b).
    ///
    /// # Panics
    ///
    /// For a node with less than two bonds.
    fn first_two_bonds(&self, node: Id<GNode>) -> (Id<crate::system::nodes::Bond>, Id<crate::system::nodes::Bond>) {
        let bonds = nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[node].bonds);
        let (Some(&h1), Some(&h2)) = (bonds.first(), bonds.get(1)) else {
            panic!("split_off_two_point (0x6642a0) of a relative transform node with less than two bonds");
        };
        (h1, h2)
    }

    /// The constructor of an instance marker and the steps of the split after it (the two-point marker 0x6558d0 in
    /// `split_off_two_point`, the one-point marker 0x655840 in `split_off_one_point` 0x663c50). O(b) and the cost of
    /// the second resolve.
    ///
    /// 1. `DCM2_marker_g_node(R, false, …)` (0x6af890): a g node of the type `NOT_GEOMETRY` at the head of the
    ///    resolved list. The node (+536) and the bonds (+544, +552) of the marker, and the computing object (+304) of
    ///    the relative transform node becomes the marker (`set_computing_object`, 0x5e53a0).
    /// 2. Slot 181 of the node (`passify_all_active`), slot 176 (`move_supports` on U), and slot 174 of the node
    ///    again ([`Self::relative_transform_resolve`]): the d nodes of the bonds have the status 11 now, thus the
    ///    code 4 resolves the node with no split.
    fn new_instance_marker(
        &mut self,
        p: Id<Partition>,
        node: Id<GNode>,
        bonds: [Option<Id<crate::system::nodes::Bond>>; 2],
        unknown: Id<NodeList<GNode>>,
    ) -> Id<GNode> {
        let marker = self.new_marker_g_node(p);
        self.split_nodes
            .instance_markers
            .insert(marker, InstanceMarker { node, bonds });
        self.g_nodes[node].computing_object = Some(marker);
        self.passify_all_active(node);
        self.move_supports(p, node, unknown);
        let _ = self.relative_transform_resolve(p, node, unknown);
        marker
    }

    /// `DCM2_instance_set_split_data::split_off_one_point(R, U, D)` (0x663c50). The result is `true`. O(b) and the
    /// cost of the second resolve.
    ///
    /// The head bond of the list +168 of the node, active or passive, gives the d node d1. `set_transients(d1,
    /// null)`, then the `DCM2_one_point_instance_marker(node, h1, R)` (0x655840) and the steps of
    /// `new_instance_marker` of this module.
    pub fn instance_split_off_one_point(
        &mut self,
        p: Id<Partition>,
        node: Id<GNode>,
        unknown: Id<NodeList<GNode>>,
    ) -> bool {
        let h1 = self.bond_lists[self.g_nodes[node].bonds]
            .head()
            .expect("split_off_one_point (0x663c50) of a relative transform node with a bond");
        let d1 = self.bonds[h1].d_node;
        self.set_transients(node, Some(d1), None);
        self.new_instance_marker(p, node, [Some(h1), None], unknown);
        true
    }

    /// `true` if `g` is an instance marker (`DCM2_marker_g_node::instance_marker`, 0x655f50). O(log n).
    #[must_use]
    pub fn is_instance_marker(&self, g: Id<GNode>) -> bool {
        self.split_nodes.instance_markers.contains_key(&g)
    }

    /// `DCM2_instance_marker::compute(args)` (slot 185, 0x6554c0) of the marker `marker`. The result is the result of
    /// slot 368 (`compute_transform`). O(1).
    ///
    /// 1. T from the identity: slot 368 (`instance_compute_transform` of this module).
    /// 2. The node N (+536): slot 187 (`restore_subgraphs`) if the byte 3 of the arguments is clear, slot 186
    ///    (`restore_graph`), and slot 214 (`activate_transient_bonds`).
    /// 3. With the result `true`: R is the relative transform of N (`DCM2_geometry::relative_transform(true)`),
    ///    `set_inverse(R, E)` gives I, `T.apply(I)` gives T ∘ I, and slot 38 of the geometry of N
    ///    (`DCM2_relative_transform::apply_transform(T ∘ I, false)`, which is `DCM2_geometry::apply_transform`) writes
    ///    it into the slot of the state. The t status is 2. With `false`, N gets the status 8 (`set_status(8, 0)`), and
    ///    the t status is 0.
    /// 4. With the byte 2 of the arguments, `mark_incremental` of the marker. Then `set_worst_t_status` of the marker
    ///    and of N.
    ///
    /// # Panics
    ///
    /// If `marker` is not an instance marker, and where slot 368 panics.
    pub fn instance_marker_compute(&mut self, marker: Id<GNode>, args: &crate::compute::ComputeArgs) -> bool {
        let m = self.split_nodes.instance_markers[&marker];
        let (ok, t) = self.instance_compute_transform(&m);
        let node = m.node;
        if !args.status_only {
            self.restore_subgraphs(node);
        }
        self.restore_graph(node);
        self.activate_transient_bonds(node);
        let status = if ok {
            let view = self.bond_globals().view;
            let r = self.relative_transform_of(node);
            let mut inverse = Transform2d::IDENTITY;
            let _ = inverse.set_inverse(&r, view.epsilon);
            t.compose_onto(&mut inverse, view.angular, view.epsilon, false);
            self.geometry_mut(node)
                .slots
                .apply(view.state, &inverse, false, view.angular, view.epsilon, view.renorm);
            TStatus::Exact
        } else {
            self.set_node_status(node, 8);
            TStatus::Failed
        };
        if args.incremental {
            self.mark_incremental(marker);
        }
        self.set_worst_t_status(marker, status);
        self.set_worst_t_status(node, status);
        ok
    }

    /// Slot 368 of an instance marker (`compute_transform(&T)`): the result and T. O(1).
    ///
    /// R is the relative transform of the node (`DCM2_geometry::relative_transform(true)`). For each bond i, Ai and
    /// Oi are the gact and the goth nodes of the star d node di (slots 282 and 283). T starts as R. U is the result of
    /// `DCM2_gm_align(U, …, rotate true)` from the identity, and T becomes U ∘ T.
    ///
    /// - The two-point marker (0x655bc0): the copies C1 and C2 of A1 and A2 (`DCM2_copy_geometry`, whose transforms
    ///   are the identity with the offset 1 of each slot) get R. If d1 does not have the two active components
    ///   (slots 303 and 304), `gm_align(C2, O2, C1, O1)` and the result 1. Else if d2 does not have them,
    ///   `gm_align(C1, O1, C2, O2)` and the result 1. Else `gm_align(C1, O1, C2, O2)` and its result.
    /// - The one-point marker (0x655990): the copy C1 of A1 with the transforms of A1 (`copy_transforms_from`, the
    ///   manager globals byte +19 is 0) gets R. Then `gm_align(C1, O1)` and its result.
    ///
    /// # Panics
    ///
    /// For a d node with no star (`BUG` in the original), and where [`Self::gm_align_geometries`] panics.
    fn instance_compute_transform(&self, m: &InstanceMarker) -> (bool, Transform2d) {
        let view = self.bond_globals().view;
        let node = m.node;
        let r = self.relative_transform_of(node);
        let mut t = Transform2d::IDENTITY;
        r.compose_onto(&mut t, view.angular, view.epsilon, false);
        let d = |h: Id<crate::system::nodes::Bond>| self.bonds[h].d_node;
        let (u, ok) = match m.bonds {
            [Some(h1), Some(h2)] => {
                let (d1, d2) = (d(h1), d(h2));
                let copy = |a: Id<GNode>| {
                    let mut c = crate::construct::geometry::BondGeometry {
                        copy: true,
                        ..self.bond_geometry(a)
                    };
                    for slot in &mut c.slots.slots {
                        let offset = slot.offset_1;
                        slot.set_identity();
                        slot.offset_1 = offset;
                    }
                    c.apply_transform(&r, &view);
                    c
                };
                let (c1, c2) = (copy(self.star_orig_gact(d1)), copy(self.star_orig_gact(d2)));
                let o1 = self.bond_geometry(self.star_orig_goth(d1));
                let o2 = self.bond_geometry(self.star_orig_goth(d2));
                let full = |d: Id<DNode>| self.active_angle_component(d) && self.active_centre_component(d);
                if !full(d1) {
                    (self.gm_align_geometries(&c2, &o2, Some((&c1, &o1)), true).0, true)
                } else if !full(d2) {
                    (self.gm_align_geometries(&c1, &o1, Some((&c2, &o2)), true).0, true)
                } else {
                    self.gm_align_geometries(&c1, &o1, Some((&c2, &o2)), true)
                }
            }
            [Some(h1), None] => {
                let d1 = d(h1);
                let c1 = self.relative_transform_copy(node, self.star_orig_gact(d1));
                let o1 = self.bond_geometry(self.star_orig_goth(d1));
                self.gm_align_geometries(&c1, &o1, None, true)
            }
            _ => panic!("an instance marker has its first bond"),
        };
        u.compose_onto(&mut t, view.angular, view.epsilon, false);
        (ok, t)
    }

    /// `DCM2_instance_set_split_data::virtual_bond_type(a1, a2)` (0x663b20). O(b) in the bonds of `a1`.
    ///
    /// 1. If slot 94 (`DCM2_g_node::unmovable(null)`) of a1 and of a2 is true: the first bond of a1, from the head
    ///    (active or passive), whose d node has the bit 2 of +296 (between fixed), is not an equivalence
    ///    (`DCM2_d_node::equivalence`), and has a2 at its other end gives the type of its d node (+236).
    /// 2. Else a line a1 and a line a2 give 5 if the two lines are perpendicular, and else 1. The test is
    ///    `DCM2_geometries_perpendicular` with the angular resolution if the two are unmovable, else
    ///    `DCM2_g_node::perpendicular` (the classes +148). Each other pair gives 0.
    ///
    /// Measured with `gdb` in the API model of the seed 1691: two fixed points give 0.
    #[must_use]
    pub fn virtual_bond_type(&self, a1: Id<GNode>, a2: Id<GNode>) -> i32 {
        let unmovable = self.unmovable(a1) && self.unmovable(a2);
        if unmovable {
            for h in nodes_of(&self.bonds, &self.bond_lists, self.g_nodes[a1].bonds) {
                let d = self.bonds[h].d_node;
                if self.d_nodes[d].flags & 2 != 0 && !self.equivalence(d) && self.bond_partner_g(h) == a2 {
                    return self.d_nodes[d].kind.0;
                }
            }
        }
        if self.geometry(a1).kind.0 != LINE || self.geometry(a2).kind.0 != LINE {
            return 0;
        }
        let perpendicular = if unmovable {
            let view = self.bond_globals().view;
            crate::system::failure::rig::geometries_perpendicular(
                &self.bond_geometry(a1),
                &self.bond_geometry(a2),
                self.globals.resolutions.angular,
                &view,
            )
        } else {
            self.g_perpendicular(a1, a2)
        };
        if perpendicular { 5 } else { 1 }
    }
}
