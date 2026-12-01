//! The masks of the auto-dimension: `DCM2_idimension_system::add_autodimension_mask` (0x2abe80), the two forms of
//! `create_mask_objects` (0x2ab970 and 0x2ab3d0), the constructors of the mask classes, and `delete_autodim_masks`
//! (0x630eb0).
//!
//! A partition keeps two tables of mask lists (`DCM2_autodim_mask_list`):
//!
//! - The pair table (+2928): 7 × 7 × 2 lists, one for each geometry type g1 (0 thru 6), each geometry type g2 (0
//!   thru 6), and the flag 0 (a distance) or 1 (an angle). The address of a list is `112·g1 + 16·g2 + 8·flag`. The
//!   function makes the table at the first mask of a pair.
//! - The radius table (+2936): three lists, for the radius (index 0, the circle), the major radius (index 1, the
//!   ellipse), and the minor radius (index 2, the ellipse). The function makes the table at the first mask of a radius.
//!
//! A list exists only after the first `create_mask_objects` that needs it. A mask goes to the head of its list (the
//! constructor of `DCM2_node`, 0x730330, with no position), thus the walk of a list gives the newest mask first.

use dcm_frustum::app::Application;

use super::super::nodes::GNode;
use super::super::{Partition, System};
use crate::model::arena::Id;

/// The value of `DCM_ADG_ALL` (`DCM_autodim_g_type`).
pub const ADG_ALL: i32 = 7;
/// The value of `DCM_ADD_DISTANCE` (`DCM_autodim_d_type`).
pub const ADD_DISTANCE: i32 = 0;
/// The value of `DCM_ADD_ANGLE`.
pub const ADD_ANGLE: i32 = 1;
/// The value of `DCM_ADD_DIRECTED_PARALLEL`.
pub const ADD_DIRECTED_PARALLEL: i32 = 6;
/// The value of `DCM_ADD_DIRECTED_PERPENDICULAR`.
pub const ADD_DIRECTED_PERPENDICULAR: i32 = 7;
/// The value of `DCM_ADD_ALL`.
pub const ADD_ALL: i32 = 8;

/// The geometry types of the pair table: 0 (point) thru 6 (conic).
pub const PAIR_TYPES: usize = 7;

/// `CSWTCH_129` (0xb88620): the second geometry types (minus 1) that an angle mask permits, for the types 1 thru 6.
/// The circle (type 2) has no angle.
const ANGLE_SECOND: [bool; 6] = [true, false, true, true, true, true];

/// The type bits of a set geometry (`DCM2_geometry` +28): the scalable sets (7, 8, 9) and the set (10).
pub const SET_TYPE_BITS: u32 = 0x0400_0380;

/// The direction of the dimensions of a mask (mask +52, +56, and +72): the constructor of `DCM2_autodim_mask`
/// (0x2aad80) writes them for the directed types.
#[derive(Clone, Copy, PartialEq, Debug, Default)]
pub enum MaskDirection {
    /// The value 0: no direction
    #[default]
    None,
    /// The value 1: the fixed vector +56. A directed parallel gets (y, −x) of the vector of the application, a
    /// directed perpendicular the vector itself.
    Vector([f64; 2]),
    /// The value 2: perpendicular to the line +72 (a directed perpendicular with a g node)
    Perpendicular(Id<GNode>),
    /// The value 3: parallel to the line +72 (a directed parallel with a g node)
    Parallel(Id<GNode>),
}

/// The class of a mask and the geometries that its constructor keeps.
#[derive(Clone, PartialEq, Debug)]
pub enum MaskKind {
    /// `DCM2_ad_all_mask` (`DCM_ADM_ALL`): each pair of geometries of the two types
    All,
    /// `DCM2_ad_symmetric_pairs_mask` (`DCM_ADM_SYMMETRIC_PAIRS`, 0x2ab0d0)
    SymmetricPairs,
    /// `DCM2_ad_from_g_mask` (`DCM_ADM_FROM_G`, 0x2ab1c0): the listed geometries of the two types (+88, count +80)
    FromG(Vec<Id<GNode>>),
    /// `DCM2_ad_inter_g_mask` (`DCM_ADM_INTER_G`, 0x2ab5e0 and the radius form 0x2ab2c0): the listed geometries of
    /// the types (+88, count +80)
    InterG(Vec<Id<GNode>>),
    /// `DCM2_ad_from_symmetry_axes_mask` (`DCM_ADM_FROM_SYMMETRY_AXES`, 0x2ab6e0): the listed lines (+88, count +80).
    /// The constructor also keeps the dimension list of the partition (+96).
    FromSymmetryAxes(Vec<Id<GNode>>),
    /// `DCM2_ad_between_pairs_mask` (`DCM_ADM_BETWEEN_PAIRS`, 0x2ab7f0): the listed pairs of the two types (+88 and
    /// +96, count +80)
    BetweenPairs(Vec<(Id<GNode>, Id<GNode>)>),
}

/// One mask: a `DCM2_autodim_mask` (80 bytes, or more for the classes with lists).
#[derive(Clone, PartialEq, Debug)]
pub struct Mask {
    /// The class and its geometries
    pub kind: MaskKind,
    /// The direction (+52, +56, +72)
    pub direction: MaskDirection,
}

/// The lists of the pair table: the index is `[g1][g2][flag]`.
pub type PairTable = [[[Option<Vec<Mask>>; 2]; PAIR_TYPES]; PAIR_TYPES];

/// The two mask tables of a partition (+2928 and +2936). `None` is a null table.
#[derive(Clone, Debug, Default)]
pub struct Masks {
    /// The pair table (+2928)
    pub pairs: Option<Box<PairTable>>,
    /// The radius table (+2936): the radius, the major radius, and the minor radius
    pub radii: Option<[Option<Vec<Mask>>; 3]>,
}

impl Masks {
    /// Return `true` if the two tables are null: `generate_dimensions` (0x2a5820) then makes the candidates of all
    /// geometries. O(1).
    #[must_use]
    pub const fn none(&self) -> bool {
        self.pairs.is_none() && self.radii.is_none()
    }
}

/// The arguments of `DCM_add_autodimension_mask`, as the core gets them.
#[derive(Clone, PartialEq, Debug)]
pub struct MaskRequest {
    /// The first `DCM_autodim_g_type`
    pub g_type1: i32,
    /// The second `DCM_autodim_g_type`
    pub g_type2: i32,
    /// The `DCM_autodim_d_type`
    pub d_type: i32,
    /// The `DCM_autodim_mask_option`
    pub option: i32,
    /// The count `n` of the two lists. The functions test it before they read the lists.
    pub n: i32,
    /// The first list (`n` g nodes, or empty for a null array)
    pub nodes1: Vec<Id<GNode>>,
    /// The second list (`n` g nodes, or empty for a null array)
    pub nodes2: Vec<Id<GNode>>,
    /// The vector of a directed type, or `None` for a null pointer
    pub vector: Option<[f64; 2]>,
    /// The line of a directed type, or `None`
    pub line: Option<Id<GNode>>,
}

/// Return the direction of the constructor of `DCM2_autodim_mask` (0x2aad80) for the type `d_type`. O(1).
///
/// # Panics
///
/// For a directed type with no vector and no line. `create_mask_objects` refuses that case before the constructor.
fn direction(d_type: i32, vector: Option<[f64; 2]>, line: Option<Id<GNode>>) -> MaskDirection {
    let vector = || vector.expect("create_mask_objects refuses a directed type with no vector and no line");
    match (d_type, line) {
        (ADD_DIRECTED_PARALLEL, Some(g)) => MaskDirection::Parallel(g),
        (ADD_DIRECTED_PARALLEL, None) => {
            let [x, y] = vector();
            MaskDirection::Vector([y, -x])
        }
        (ADD_DIRECTED_PERPENDICULAR, Some(g)) => MaskDirection::Perpendicular(g),
        (ADD_DIRECTED_PERPENDICULAR, None) => MaskDirection::Vector(vector()),
        _ => MaskDirection::None,
    }
}

impl<F: Application> System<F> {
    /// `DCM2_idim_sys_manager::add_autodimension_mask` (0x6966f0): the two checkers go, then
    /// [`Self::partition_add_autodimension_mask`] on the main partition (manager +16). O(t) in the types of the
    /// request, plus the lists.
    pub fn add_autodimension_mask(&mut self, request: &MaskRequest) {
        self.re_evaluate_checker = None;
        self.dynamic_checker = None;
        let main = self.main;
        self.partition_add_autodimension_mask(main, request);
    }

    /// `DCM2_idimension_system::add_autodimension_mask` (0x2abe80). O(t) in the types, plus the lists.
    ///
    /// 1. A radius type (`DCM_ADD_RADIUS` thru `DCM_ADD_RADII`, and `DCM_ADD_ALL`) makes the radius table if it is
    ///    null, then `create_mask_objects(g1, type, option, n, gns1)` (0x2ab3d0) for the radius (3) with the types 2,
    ///    5, and 8, for the major radius (10) with 3, 5, and 8, and for the minor radius (11) with 4, 5, and 8.
    /// 2. The other types and `DCM_ADD_ALL` make the pair table if it is null. The first types g1 are `g_type1` or 0
    ///    thru 6 for `DCM_ADG_ALL`, and the second types g2 are `g_type2` or 0 thru 6. With the two types
    ///    `DCM_ADG_ALL`, only the pairs g1 ≤ g2 count. Each pair gives the lower type first. A type that is not an
    ///    angle gives `create_mask_objects(lo, hi, 0, type, ...)`, and `DCM_ADD_ANGLE` or `DCM_ADD_ALL` gives
    ///    `create_mask_objects(lo, hi, 1, DCM_ADD_ANGLE, ..., null, null)` after it.
    ///
    /// The decompiled text of the second step has many copies of the loop, one for each combination of the tests;
    /// they make the same calls in the same sequence.
    pub fn partition_add_autodimension_mask(&mut self, p: Id<Partition>, request: &MaskRequest) {
        let d = request.d_type;
        let all = d == ADD_ALL;
        let pair_type = !(2..=5).contains(&d) && !all;
        if !pair_type {
            let masks = &mut self.partitions[p].autodim_masks;
            if masks.radii.is_none() {
                masks.radii = Some([None, None, None]);
            }
            // The bit test of 0xfffffffffffffedb (−293) at 0x2ac9d6: the bits 2, 5, and 8 are clear.
            if matches!(d, 2 | 5 | 8) {
                self.create_radius_masks(p, request.g_type1, 3, request);
            }
            if matches!(d, 3 | 5) || all {
                self.create_radius_masks(p, request.g_type1, 10, request);
            }
            if matches!(d, 4 | 5) || all {
                self.create_radius_masks(p, request.g_type1, 11, request);
            }
            if !all {
                return;
            }
        }
        let masks = &mut self.partitions[p].autodim_masks;
        if masks.pairs.is_none() {
            masks.pairs = Some(Box::default());
        }
        let range = |t: i32| if t == ADG_ALL { 0..=6 } else { t..=t };
        let both_all = request.g_type1 == ADG_ALL && request.g_type2 == ADG_ALL;
        for g1 in range(request.g_type1) {
            for g2 in range(request.g_type2) {
                if both_all && g1 > g2 {
                    continue;
                }
                let (lo, hi) = (g1.min(g2), g1.max(g2));
                if d != ADD_ANGLE {
                    self.create_pair_masks(p, [lo, hi], 0, d, request, true);
                }
                if d == ADD_ANGLE || all {
                    self.create_pair_masks(p, [lo, hi], 1, ADD_ANGLE, request, false);
                }
            }
        }
    }

    /// `DCM2_idimension_system::create_mask_objects(g1, g2, flag, type, option, n, gns1, gns2, vector, g)` (0x2ab970)
    /// for the pair `types` of the pair table. `directed` tells if the vector and the line of the request go to the
    /// constructor: the angle masks get null for the two. O(n) in the listed nodes.
    ///
    /// 1. The type: `DCM_ADD_ALL` and `DCM_ADD_DISTANCE` pass. A directed type needs exactly one of the vector and the
    ///    line, and no line geometry (type 1) in the pair. `DCM_ADD_ANGLE` needs g1 in 1 or 3 thru 6, and g2 in the
    ///    permitted second types (`CSWTCH_129`, 0xb88620). The other types make nothing.
    /// 2. The option: `DCM_ADM_SYMMETRIC_PAIRS` needs g1 = g2, `DCM_ADM_FROM_G`, `DCM_ADM_INTER_G`, and
    ///    `DCM_ADM_BETWEEN_PAIRS` need `n` not 0, and `DCM_ADM_FROM_SYMMETRY_AXES` needs a line in the pair and a type
    ///    that is not directed. An unknown option makes nothing.
    /// 3. The list `[g1][g2][flag]` is made if it is null, and the mask goes to its head.
    fn create_pair_masks(
        &mut self,
        p: Id<Partition>,
        types: [i32; 2],
        flag: usize,
        d_type: i32,
        request: &MaskRequest,
        directed: bool,
    ) {
        let [g1, g2] = types;
        let (vector, line) = if directed {
            (request.vector, request.line)
        } else {
            (None, None)
        };
        let passes = match d_type {
            ADD_ALL | ADD_DISTANCE => true,
            ADD_DIRECTED_PARALLEL | ADD_DIRECTED_PERPENDICULAR => {
                vector.is_some() != line.is_some() && g1 != 1 && g2 != 1
            }
            ADD_ANGLE => {
                (g1 == 1 || (3..=6).contains(&g1))
                    && usize::try_from(g2 - 1)
                        .ok()
                        .and_then(|i| ANGLE_SECOND.get(i))
                        .copied()
                        .unwrap_or(false)
            }
            _ => false,
        };
        if !passes {
            return;
        }
        let of_types = |g: Id<GNode>, s: &Self| {
            let t = s.geometry(g).kind.0;
            t == g1 || t == g2
        };
        let n = request.n;
        let listed = |nodes: &[Id<GNode>]| -> Vec<Id<GNode>> {
            if n > 0 {
                nodes.iter().copied().filter(|&g| of_types(g, self)).collect()
            } else {
                Vec::new()
            }
        };
        let kind = match request.option {
            0 => MaskKind::All,
            1 if g1 == g2 => MaskKind::SymmetricPairs,
            2 if n != 0 => MaskKind::FromG(listed(&request.nodes1)),
            3 if n != 0 => MaskKind::InterG(listed(&request.nodes1)),
            4 if (g1 == 1 || g2 == 1) && !matches!(d_type, ADD_DIRECTED_PARALLEL | ADD_DIRECTED_PERPENDICULAR) => {
                let lines = if n > 0 {
                    let nodes = &request.nodes1;
                    nodes
                        .iter()
                        .copied()
                        .filter(|&g| self.geometry(g).kind.0 == 1)
                        .collect()
                } else {
                    Vec::new()
                };
                MaskKind::FromSymmetryAxes(lines)
            }
            5 if n != 0 => {
                let pairs = if n > 0 {
                    request
                        .nodes1
                        .iter()
                        .zip(&request.nodes2)
                        .map(|(&a, &b)| (a, b))
                        .filter(|&(a, b)| {
                            let (ta, tb) = (self.geometry(a).kind.0, self.geometry(b).kind.0);
                            (ta == g1 && tb == g2) || (ta == g2 && tb == g1)
                        })
                        .collect()
                } else {
                    Vec::new()
                };
                MaskKind::BetweenPairs(pairs)
            }
            _ => return,
        };
        // The symmetric pairs and the symmetry axes masks have their own constructors, which keep no direction for a
        // symmetry axes mask (0x2ab6e0). The other classes call the constructor of `DCM2_autodim_mask`.
        let direction = match kind {
            MaskKind::FromSymmetryAxes(_) => MaskDirection::None,
            _ => direction(d_type, vector, line),
        };
        let table = self.partitions[p]
            .autodim_masks
            .pairs
            .as_mut()
            .expect("add_autodimension_mask makes the pair table before the masks");
        let (i, j) = (usize::try_from(g1).unwrap_or(0), usize::try_from(g2).unwrap_or(0));
        table[i][j][flag]
            .get_or_insert_with(Vec::new)
            .insert(0, Mask { kind, direction });
    }

    /// `DCM2_idimension_system::create_mask_objects(g1, type, option, n, gns1)` (0x2ab3d0) for the radius table.
    /// O(n) in the listed nodes.
    ///
    /// The radius (3) needs `DCM_ADG_CIRCLE` or `DCM_ADG_ALL`, and the major radius (10) and the minor radius (11) need
    /// `g1 & ~4` = 3 (`DCM_ADG_ELLIPSE` or `DCM_ADG_ALL`). Then the list of the type is made if it is null. The option
    /// `DCM_ADM_ALL` puts a mask with no direction at its head. The options `DCM_ADM_FROM_G` and `DCM_ADM_INTER_G` with
    /// `n` > 0 put a `DCM2_ad_inter_g_mask` (0x2ab2c0) with the listed geometries of the geometry type (2 for the
    /// radius, 3 for the two radii of the ellipse). The other options make only the list.
    fn create_radius_masks(&mut self, p: Id<Partition>, g_type: i32, dimension: i32, request: &MaskRequest) {
        let (index, geometry) = match dimension {
            10 | 11 => {
                if g_type & !4 != 3 {
                    return;
                }
                (if dimension == 10 { 1 } else { 2 }, 3)
            }
            _ => {
                if g_type != 2 && g_type != ADG_ALL {
                    return;
                }
                (0, 2)
            }
        };
        let mask = match request.option {
            0 => Some(Mask {
                kind: MaskKind::All,
                direction: MaskDirection::None,
            }),
            2 | 3 if request.n > 0 => {
                let nodes = &request.nodes1;
                let listed = nodes
                    .iter()
                    .copied()
                    .filter(|&g| self.geometry(g).kind.0 == geometry)
                    .collect();
                Some(Mask {
                    kind: MaskKind::InterG(listed),
                    direction: MaskDirection::None,
                })
            }
            _ => None,
        };
        let table = self.partitions[p]
            .autodim_masks
            .radii
            .as_mut()
            .expect("add_autodimension_mask makes the radius table before the masks");
        let list = table[index].get_or_insert_with(Vec::new);
        if let Some(mask) = mask {
            list.insert(0, mask);
        }
    }

    /// `DCM2_idimension_system::delete_autodim_masks()` (0x630eb0): the lists of the radius table and of the pair
    /// table go (`DCM2_autodim_mask_list::erase_list`, 0x2acc30), and the two tables become null. O(1).
    pub fn delete_autodim_masks(&mut self, p: Id<Partition>) {
        self.partitions[p].autodim_masks = Masks::default();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::TestApp;

    fn request(g1: i32, g2: i32, d_type: i32) -> MaskRequest {
        MaskRequest {
            g_type1: g1,
            g_type2: g2,
            d_type,
            option: 0,
            n: 0,
            nodes1: Vec::new(),
            nodes2: Vec::new(),
            vector: None,
            line: None,
        }
    }

    fn count(table: &PairTable) -> Vec<(usize, usize, usize, usize)> {
        let mut out = Vec::new();
        for (i, row) in table.iter().enumerate() {
            for (j, pair) in row.iter().enumerate() {
                for (k, list) in pair.iter().enumerate() {
                    if let Some(list) = list {
                        out.push((i, j, k, list.len()));
                    }
                }
            }
        }
        out
    }

    #[test]
    fn an_angle_of_all_types_makes_the_lists_of_the_angular_pairs_only() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.add_autodimension_mask(&request(ADG_ALL, ADG_ALL, ADD_ANGLE));
        let main = s.main;
        let masks = &s.partitions[main].autodim_masks;
        assert!(masks.radii.is_none());
        let lists = count(masks.pairs.as_deref().expect("the pair table"));
        let pairs: Vec<(usize, usize)> = lists.iter().map(|&(i, j, _, _)| (i, j)).collect();
        assert_eq!(
            pairs,
            [
                (1, 1),
                (1, 3),
                (1, 4),
                (1, 5),
                (1, 6),
                (3, 3),
                (3, 4),
                (3, 5),
                (3, 6),
                (4, 4),
                (4, 5),
                (4, 6),
                (5, 5),
                (5, 6),
                (6, 6)
            ]
        );
        assert!(lists.iter().all(|&(_, _, k, n)| k == 1 && n == 1));
    }

    #[test]
    fn all_dimensions_make_the_three_radius_lists_and_the_two_flags() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.add_autodimension_mask(&request(ADG_ALL, 0, ADD_ALL));
        let main = s.main;
        let masks = &s.partitions[main].autodim_masks;
        let radii = masks.radii.as_ref().expect("the radius table");
        assert!(radii.iter().all(|list| list.as_ref().is_some_and(|l| l.len() == 1)));
        let lists = count(masks.pairs.as_deref().expect("the pair table"));
        // The pairs (g, 0) with the lower type first: (0, 0) thru (0, 6). Only the angular pairs get an angle, and
        // the point has none.
        assert!(lists.iter().all(|&(i, _, k, _)| i == 0 && k == 0));
        assert_eq!(lists.len(), 7);
    }

    #[test]
    fn a_directed_mask_needs_one_of_the_vector_and_the_line() {
        let mut s = System::new(TestApp::default(), 1.0e-8, 1000.0);
        s.add_autodimension_mask(&request(0, 0, ADD_DIRECTED_PARALLEL));
        let main = s.main;
        assert!(count(s.partitions[main].autodim_masks.pairs.as_deref().expect("the table")).is_empty());
        let mut with_vector = request(0, 2, ADD_DIRECTED_PARALLEL);
        with_vector.vector = Some([1.0, 0.0]);
        s.add_autodimension_mask(&with_vector);
        let table = s.partitions[main].autodim_masks.pairs.as_deref().expect("the table");
        let list = table[0][2][0].as_ref().expect("the list of the pair");
        assert_eq!(list[0].direction, MaskDirection::Vector([0.0, -1.0]));
        s.delete_autodim_masks(main);
        assert!(s.partitions[main].autodim_masks.none());
    }
}
