//! The drag positions cache of the PGM: `DCM2_drag_positions_cache` (32 bytes, manager +2456) and its entries, the
//! subclasses of `DCM2_drag_to_position`.
//!
//! # The original
//!
//! The slots 53 thru 56 of the interface (`cache_drag_positions`, 0x80fd70, 0x80fe00, 0x80fe90, 0x80ff20) call
//! `DCM2_idim_sys_manager::cache_drag_positions` (0x8227e0, 0x822950, 0x822ac0, 0x822c30). The manager deletes the old
//! cache. Without the manager globals byte +24, each partition puts its help objects and its geometries into the
//! positions of the positions caches of the PGM: the previous positions for the `DCM2_evaluate_type` 4, else the
//! initial positions (the module `pgm::place`). Then the constructor of the cache makes one entry for each dragged
//! g node, and the objects go back into their current positions. The result is 1.
//!
//! The cache (`DCM2_drag_positions_cache`):
//!
//! | Offset | Field |
//! |---|---|
//! | +0 | the `DCM_dragging_option` |
//! | +4 | the byte "one transform": 1 for slot 53, else 0 |
//! | +8 | the `DCM2_evaluate_type` |
//! | +12 | the count of the entries |
//! | +16 | the count of the links (`add_drag_links`, slot 57) |
//! | +24 | the array of the entries |
//!
//! `create_drag_position(g, type, link)` (0x42b940) makes an entry of the class of the geometry type: a point (0x78
//! bytes, vtable 0xd8ee10), a line (0x98, 0xd8ee48), a circle (the types 2 and 12, 0x98, 0xd8ee80), an ellipse (0xb0,
//! 0xd8eeb8), a parametric curve (the types 4 thru 6, 0x70, 0xd8eef0), a set (the types 7 thru 10, 0x90, 0xd8ef60), or
//! an offset curve (the types 18 thru 21, 0x60, 0xd8ef28). Each other type gives null, and the constructor of the cache
//! then ends with the entries before it. The base constructor (`DCM2_drag_to_position`, 0x42b670) writes the g node
//! (+8), the drag type (+16), the byte +20 = 0, the identity transform (+24), and the link (+80). It makes the drag
//! data of the g node (`ensure_drag_data`, 0x42f220), and a node with the drag status 0 gets the status 3.
//!
//! `set_drag_position(T, r1, r2)` (slot 2 of the entry) keeps T (+24) and clears the byte +20, or with no T sets the
//! byte +20. The entry also keeps a copy of the geometry (`DCM2_pos_2d`, `DCM2_ray_2d`, `DCM2_cir_2d`, `DCM2_ell_2d`
//! at +88) with T applied. A circle and an ellipse keep their radii there, which `get_drag_radius` (slot 3) and
//! `get_drag_radius2` (slot 4) read.
//!
//! # The port
//!
//! The cache is [`DragCache`] in [`super::Pgm::drag`]: plain data that the PGM owns, with the g nodes as ids of the
//! arenas of the system. An entry ([`DragPosition`]) keeps the fields that the readers of the cache use: the g node,
//! the drag type, the transform, the link, and the radii. The other values of the copies of the geometry (+88 thru
//! +135) have no reader: `drag_transform` (0x42cd70) reads the transform and the link, and `drag_radius` (0x42d5e0) and
//! `drag_radius2` (0x42d630) the radii.

use d3u::geom::Vec2;
use dcm_frustum::app::Application;

use super::not_ported;
use super::place::Place;
use crate::model::arena::Id;
use crate::model::transform::Transform2d;
use crate::system::System;
use crate::system::nodes::GNode;

/// The `DCM2_evaluate_type` of a move: the cache then uses the previous positions of the positions caches.
const MOVE: i32 = 4;

/// The drag type of no drag (`DCM2_drag_type` 9): the default of `determine_drag_type`.
const NO_DRAG: i32 = 9;

/// The class of an entry of the drag positions cache: the subclass of `DCM2_drag_to_position`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum DragClass {
    /// `DCM2_drag_point_position` (the type 0)
    Point,
    /// `DCM2_drag_line_position` (the type 1)
    Line,
    /// `DCM2_drag_circle_position` (the types 2 and 12)
    Circle,
    /// `DCM2_drag_set_position` (the types 7 thru 10)
    Set,
    /// `DCM2_drag_offset_position` (the types 18 thru 21)
    Offset,
}

/// One entry of the drag positions cache (refer to the module documentation).
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct DragPosition {
    /// The class of the entry
    pub class: DragClass,
    /// The dragged g node (+8)
    pub g: Id<GNode>,
    /// The drag type (+16)
    pub kind: i32,
    /// The transform (+24), or `None` for the byte +20 (no transform)
    pub transform: Option<Transform2d>,
    /// The link (+80): the g node of `add_drag_links` (slot 57), else `None`
    pub link: Option<Id<GNode>>,
    /// The radius that `get_drag_radius` (slot 3) gives: a circle +136, an offset curve +88, each other class 0
    pub radius: f64,
}

/// The drag positions cache (refer to the module documentation).
#[derive(Clone, PartialEq, Debug)]
pub struct DragCache {
    /// The `DCM_dragging_option` (+0)
    pub option: i32,
    /// The byte +4: the cache of slot 53, with one transform for all entries
    pub one_transform: bool,
    /// The `DCM2_evaluate_type` (+8)
    pub kind: i32,
    /// The count of the links (+16)
    pub links: usize,
    /// The entries (+24, the count +12). `add_drag_links` makes room for its links with null entries first, and a
    /// failure leaves them null.
    pub positions: Vec<Option<DragPosition>>,
}

/// The form of the arguments of a slot of `cache_drag_positions`.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum DragForm {
    /// Slot 53 (0x42c5a0): one matrix (or a null pointer) for all g nodes
    One,
    /// Slot 54 (0x42c810): one matrix (or a null pointer) for each g node
    Each,
    /// Slot 55 (0x42bd60): one matrix for each g node and a second array of values
    Radii,
    /// Slot 56 (0x42cad0): one matrix for each g node and a `DCM_dragging_transformation` for each
    Transformations,
}

/// One dragged g node of the arguments of a slot of `cache_drag_positions`.
#[derive(Clone, Copy, PartialEq, Debug)]
pub struct DragInput {
    /// The g node
    pub g: Id<GNode>,
    /// The matrix of the g node (slot 53: the one matrix), or `None` for a null pointer
    pub matrix: Option<[[f64; 3]; 3]>,
    /// The value of the g node, or `None` for a null array
    pub value: Option<f64>,
    /// The second value of slot 55, or `None` for a null array
    pub value_2: Option<f64>,
    /// The `DCM_dragging_transformation` of slot 56 (0 for the other slots)
    pub transformation: i32,
}

/// `DCM2_drag_positions_cache::form_transform(T, m, type, tol)` (0x42c4a0): from the matrix `m` (the identity for a
/// null pointer), the drag type 1 gives the translation (m02, m12). Each other type gives the rotation about the origin
/// with the sine part m01 and the cosine part m00 (`set_rotation`, with the linear resolution `tol`), and then the
/// translation (`then_translate`). The constructor of slot 55 has the second form inline. O(1).
///
/// # Panics
///
/// For a matrix whose first row is shorter than `tol` (the short rotation of `set_rotation`).
fn form_transform(m: Option<&[[f64; 3]; 3]>, kind: i32, tol: f64) -> Transform2d {
    let (c, s, tx, ty) = m.map_or((1.0, 0.0, 0.0, 0.0), |m| (m[0][0], m[0][1], m[0][2], m[1][2]));
    let mut t = Transform2d::IDENTITY;
    if kind == 1 {
        t.set_translation(Vec2::new(tx, ty));
    } else {
        t.set_rotation_about(Vec2::ZERO, s, c, tol);
        t.then_translate(Vec2::new(tx, ty));
    }
    t
}

/// The new radius of a circle entry for the value `v`, with the linear resolution `linear`: `v` if `linear <= |v|`,
/// else 0. The caller tests `v > −linear` first. O(1).
fn radius_value(v: f64, linear: f64) -> f64 {
    if linear <= v.abs() { v } else { 0.0 }
}

impl DragCache {
    /// `drag_gnode(i)` (0x42d680): the g node of the entry `i`, or `None` for a null entry. O(1).
    #[must_use]
    pub fn drag_gnode(&self, i: usize) -> Option<Id<GNode>> {
        self.positions.get(i).copied().flatten().map(|p| p.g)
    }

    /// `drag_type(i)` (0x42d6a0): the drag type of the entry `i`, or 9 for a null entry. O(1).
    #[must_use]
    pub fn drag_type(&self, i: usize) -> i32 {
        self.positions.get(i).copied().flatten().map_or(NO_DRAG, |p| p.kind)
    }

    /// `drag_radius(i)` (0x42d5e0): slot 3 of the entry `i`, or 0 for a null entry. O(1).
    #[must_use]
    pub fn drag_radius(&self, i: usize) -> f64 {
        self.positions.get(i).copied().flatten().map_or(0.0, |p| p.radius)
    }
}

/// `DCM2_transform_2d::right_multiply(B, tolA, tolE)` (0xb1ab30) of `a`: a copy of `b` (`operator=` into a new
/// identity), then `a.apply(copy, tolA, tolE, false)`, thus `a ∘ b`. O(1).
fn right_multiply(a: &Transform2d, b: &Transform2d, tol_a: f64, tol_e: f64) -> Transform2d {
    let mut r = Transform2d::IDENTITY;
    r.copy_from(b);
    a.compose_onto(&mut r, tol_a, tol_e, false);
    r
}

/// `DCM2_transform_2d::pow(−1, L, A, E, Lg)` (0xb1ac90) of `t`: `set_inverse(t, E)` into a new identity. O(1).
fn inverse_of(t: &Transform2d, tol_e: f64) -> Transform2d {
    let mut r = Transform2d::IDENTITY;
    let _ = r.set_inverse(t, tol_e);
    r
}

impl<F: Application> System<F> {
    /// `DCM2_drag_positions_cache::drag_transform(i, T)` (0x42cd70) of the drag positions cache: the transform of the
    /// entry `i`, and the result of the original. A null entry gives the identity and `false`. O(1).
    ///
    /// An entry with no link gives its transform (+24) and `true`, or the identity and `false` with the byte +20. An
    /// entry with a link gives `true`. With a link L, the function
    /// reads slot 72 of the entries of the positions caches of its g node G and of L with their initial positions:
    /// G1 = G(1), G0 = G(0), L1 = L(1), L0 = L(0), and T the transform of the entry (the identity with the byte +20).
    /// With the `DCM2_evaluate_type` 4 of the cache the result is T ∘ L1⁻¹ ∘ L0⁻¹ ∘ G0 ∘ G1, else T ∘ L0⁻¹ ∘ G0
    /// (`right_multiply` with the angular and the relative resolution, and `pow(−1)`, which is `set_inverse` with the
    /// relative resolution).
    ///
    /// # Panics
    ///
    /// For a g node or a link with no entry of the positions caches (the original calls through a null pointer), and
    /// for the stops of [`Self::entry_transform`].
    pub(crate) fn drag_cache_transform(&mut self, i: usize) -> (Transform2d, bool) {
        let mut identity = Transform2d::IDENTITY;
        identity.set_identity();
        let Some(cache) = self.pgm.drag.as_ref() else {
            return (identity, false);
        };
        let kind = cache.kind;
        let Some(position) = cache.positions.get(i).copied().flatten() else {
            return (identity, false);
        };
        let Some(link) = position.link else {
            return position.transform.map_or((identity, false), |t| (t, true));
        };
        let entry = |s: &Self, g: Id<GNode>| {
            s.geometry(g).position_cache.unwrap_or_else(|| {
                not_ported(
                    "drag_transform of a dragged node or a link with no entry of the positions caches",
                    0x42_cd70,
                )
            })
        };
        let g = position.g;
        let (n, m) = (entry(self, g), entry(self, link));
        self.use_g2(self.partition_of(g));
        let g1 = self.entry_transform(g, n, 1, false);
        let g0 = self.entry_transform(g, n, 0, false);
        let t = position.transform.unwrap_or(identity);
        self.use_g2(self.partition_of(link));
        let l1 = self.entry_transform(link, m, 1, false);
        let l0 = self.entry_transform(link, m, 0, false);
        let r = self.globals.resolutions;
        let (a, e) = (r.angular, r.relative);
        let transform = if kind == MOVE {
            let x = right_multiply(&t, &inverse_of(&l1, e), a, e);
            let x = right_multiply(&x, &inverse_of(&l0, e), a, e);
            let x = right_multiply(&x, &g0, a, e);
            right_multiply(&x, &g1, a, e)
        } else {
            let x = right_multiply(&t, &inverse_of(&l0, e), a, e);
            right_multiply(&x, &g0, a, e)
        };
        (transform, true)
    }

    /// `DCM2_idim_sys_manager::cache_drag_positions(n, gs, ms, values, …, option, type)` (0x8227e0, 0x822950,
    /// 0x822ac0, 0x822c30) of the slots 53 thru 56. The result is `true`. O(n) in the nodes of the partitions, plus the
    /// regenerates.
    ///
    /// 1. The old cache goes.
    /// 2. Without the manager globals byte +24 ([`super::Pgm::internal_evaluate`]): each partition of the list, from
    ///    the head, puts its help objects and then its geometries into their previous positions for the type 4, else
    ///    into their initial positions.
    /// 3. The constructor of the cache (`new_drag_cache`).
    /// 4. Without the byte +24: each partition puts its help objects and its geometries back into their current
    ///    positions.
    ///
    /// The original reads the apply state of the g2 globals of each geometry. The port uses the g2 globals of each
    /// partition for its walks, and of the partition of each dragged g node for its entry.
    ///
    /// # Panics
    ///
    /// For the stops of the walks and of the constructor.
    pub fn pgm_cache_drag_positions(&mut self, form: DragForm, drags: &[DragInput], option: i32, kind: i32) -> bool {
        self.pgm.drag = None;
        let walk = !self.pgm.internal_evaluate;
        if walk {
            let place = if kind == MOVE { Place::Previous } else { Place::Initial };
            for p in self.partition_list.clone() {
                self.use_g2(p);
                self.place_help_points(p, place);
                self.place_geometries(p, place);
            }
        }
        let cache = self.new_drag_cache(form, drags, option, kind);
        self.pgm.drag = Some(cache);
        if walk {
            for p in self.partition_list.clone() {
                self.use_g2(p);
                self.place_help_points(p, Place::Current);
                self.place_geometries(p, Place::Current);
            }
        }
        true
    }

    /// The constructors of `DCM2_drag_positions_cache` (slot 53 0x42c5a0, slot 54 0x42c810, slot 55 0x42bd60, slot 56
    /// 0x42cad0). O(n) in the drags.
    ///
    /// For each drag in sequence: the drag type, the entry (`create_drag_position(g, type, null)`), and its
    /// `set_drag_position` ([`Self::set_cached_drag_position`]). A geometry type with no entry class ends the cache: the
    /// original decreases the count until it is the index of the drag.
    ///
    /// - Slot 53 and slot 54: a circle (the types 2 and 12) with a value more than the linear resolution gets the drag
    ///   type 2 with no matrix, 8 with a matrix (slot 53: the one matrix), else 9. Slot 53 always forms the transform
    ///   ([`form_transform`], the identity matrix for a null pointer). Slot 54 forms it only with a matrix. The
    ///   second value is null.
    /// - Slot 55: the drag type 9, the transform only with a matrix, and the two values.
    /// - Slot 56: the `DCM_dragging_transformation` 1 thru 6 is the drag type, each other value gives 9. The transform
    ///   only with a matrix, and the second value is the value for the type 4, else null.
    fn new_drag_cache(&mut self, form: DragForm, drags: &[DragInput], option: i32, kind: i32) -> DragCache {
        let mut positions = Vec::with_capacity(drags.len());
        for d in drags {
            let p = self.partition_of(d.g);
            self.use_g2(p);
            let linear = self.globals.resolutions.linear;
            let circle = matches!(self.geometry(d.g).kind.0, 2 | 12);
            let drag_type = match form {
                DragForm::One | DragForm::Each => {
                    if circle && d.value.is_some_and(|v| v > linear) {
                        if d.matrix.is_some() { 8 } else { 2 }
                    } else {
                        NO_DRAG
                    }
                }
                DragForm::Radii => NO_DRAG,
                DragForm::Transformations => {
                    if (1..=6).contains(&d.transformation) {
                        d.transformation
                    } else {
                        NO_DRAG
                    }
                }
            };
            let Some(mut position) = self.create_drag_position(d.g, drag_type, None) else {
                break;
            };
            let t = match form {
                DragForm::One => Some(form_transform(d.matrix.as_ref(), drag_type, linear)),
                DragForm::Each | DragForm::Transformations => {
                    d.matrix.as_ref().map(|m| form_transform(Some(m), drag_type, linear))
                }
                DragForm::Radii => d.matrix.as_ref().map(|m| form_transform(Some(m), NO_DRAG, linear)),
            };
            let value_2 = match form {
                DragForm::Radii => d.value_2,
                DragForm::Transformations if drag_type == 4 => d.value,
                _ => None,
            };
            self.set_cached_drag_position(&mut position, t.as_ref(), d.value, value_2);
            positions.push(Some(position));
        }
        DragCache {
            option,
            one_transform: form == DragForm::One,
            kind,
            links: 0,
            positions,
        }
    }

    /// `DCM2_drag_positions_cache::create_drag_position(g, type, link)` (0x42b940): the entry of the class of the
    /// geometry type of `g`, or `None` for a type with no class. The base constructor (0x42b670) makes the drag data
    /// of `g` (`ensure_drag_data`, 0x42f220), and with the drag status 0 (`being_dragged_directly(false)`, 0x42ecb0,
    /// is `false`) the status becomes 3. O(1).
    ///
    /// # Panics
    ///
    /// For an ellipse (`DCM2_drag_ellipse_position`: the radii of `DCM2_ell_2d` in the present view) and for a
    /// parametric curve (`DCM2_drag_parametric_position`: `DCM2_a_parametric_parameter` and the evaluator).
    fn create_drag_position(&mut self, g: Id<GNode>, kind: i32, link: Option<Id<GNode>>) -> Option<DragPosition> {
        let class = match self.geometry(g).kind.0 {
            0 => DragClass::Point,
            1 => DragClass::Line,
            2 | 12 => DragClass::Circle,
            3 => not_ported(
                "the drag position of an ellipse (DCM2_drag_ellipse_position, the radii of DCM2_ell_2d in the present \
                 view)",
                0x42_b3e0,
            ),
            4..=6 => not_ported(
                "the drag position of a parametric curve (DCM2_drag_parametric_position)",
                0x42_af30,
            ),
            7..=10 => DragClass::Set,
            18..=21 => DragClass::Offset,
            _ => return None,
        };
        let data = self.g_nodes[g]
            .drag
            .get_or_insert(crate::system::drag_plan::DragData::NEW);
        if data.status == 0 {
            data.status = 3;
        }
        Some(DragPosition {
            class,
            g,
            kind,
            transform: None,
            link,
            radius: 0.0,
        })
    }

    /// `set_drag_position(T, r1, r2)` (slot 2) of the entry `position`. O(1).
    ///
    /// Each class keeps `t` (the byte +20 is 0 and +24 is T), or with no `t` sets the byte +20. The base class
    /// (0x42b7d0), the point (0x42ad90), the line (0x42b070), and the set (0x42aed0) keep nothing more.
    ///
    /// - A circle (0x42b1c0) keeps its radius in the present view (`DCM2_cir_2d(geometry, true)`, +136). The drag
    ///   types 2, 8, and 9 with a value r1 more than the negative linear resolution write r1 into the radius, or 0 if
    ///   |r1| is less than the linear resolution.
    /// - An offset curve (0x42ad40) keeps r1 as its radius (+88), or 0 with no r1.
    ///
    /// The second value r2 is read only by the ellipse.
    fn set_cached_drag_position(
        &mut self,
        position: &mut DragPosition,
        t: Option<&Transform2d>,
        value: Option<f64>,
        _value_2: Option<f64>,
    ) {
        match position.class {
            DragClass::Circle => {
                let globals = self.bond_globals();
                position.radius = self.bond_geometry(position.g).radius(&globals.view);
                let linear = self.globals.resolutions.linear;
                if matches!(position.kind, 2 | 8 | 9)
                    && let Some(v) = value
                    && v > -linear
                {
                    position.radius = radius_value(v, linear);
                }
            }
            DragClass::Offset => position.radius = value.unwrap_or(0.0),
            DragClass::Point | DragClass::Line | DragClass::Set => {}
        }
        position.transform = t.map(|t| {
            let mut kept = Transform2d::IDENTITY;
            kept.copy_from(t);
            kept
        });
    }

    /// `DCM2_idim_sys_manager::add_drag_links(n, gs, links)` (0x818220) of slot 57: with no drag positions cache the
    /// result is `false`. Else `DCM2_drag_positions_cache::add_drag_links` (0x42c110; the decompiled text has no loop,
    /// thus the steps come from the disassembly). O(n·m) in the links and the entries.
    ///
    /// The counts +12 and +16 grow by n, and the n new entries at the end are null at first. With B the count of the
    /// entries before the links (+12 − +16), each link i in sequence: the first of the B entries whose g node is the
    /// link (0x42c257) gives its index j and its drag type, else j = B (0 for B = 0) and the type 9. The new entry
    /// `create_drag_position(gs[i], type, links[i])` goes to the index C + i, with C the count before the call; null
    /// gives the result `false`. Then T is the transform of the entry j (the identity if it has none), r is its slot 3
    /// (`get_drag_radius`, called twice), and the new entry gets `set_drag_position(T, r, r)`. The result is `true`.
    ///
    /// # Panics
    ///
    /// For the stops of `create_drag_position` (an ellipse and a parametric curve), for an entry j that is null (the original reads through the
    /// null pointer), and for a circle or an offset curve that is its own entry j: its slot 3 then reads memory that
    /// the constructor of the entry does not write (undefined behaviour of the original).
    pub fn pgm_add_drag_links(&mut self, nodes: &[Id<GNode>], links: &[Option<Id<GNode>>]) -> bool {
        let Some(mut cache) = self.pgm.drag.take() else {
            return false;
        };
        let n = nodes.len().min(links.len());
        let count = cache.positions.len();
        let base = count - cache.links;
        cache.links += n;
        cache.positions.resize(count + n, None);
        let mut ok = true;
        for i in 0..n {
            let link = links[i];
            let (j, kind) = cache.positions[..base]
                .iter()
                .enumerate()
                .find_map(|(j, p)| p.filter(|p| Some(p.g) == link).map(|p| (j, p.kind)))
                .unwrap_or((base, NO_DRAG));
            let p = self.partition_of(nodes[i]);
            self.use_g2(p);
            let Some(mut position) = self.create_drag_position(nodes[i], kind, link) else {
                ok = false;
                break;
            };
            cache.positions[count + i] = Some(position);
            let Some(linked) = cache.positions[j] else {
                not_ported(
                    "add_drag_links with a null entry of the drag positions cache (a read through the null pointer)",
                    0x42_c110,
                );
            };
            if j == count + i && matches!(linked.class, DragClass::Circle | DragClass::Offset) {
                // Undefined behaviour of the original: the new entry is its own linked entry, and slot 3 of a circle
                // (+136) or an offset entry (+88) reads memory that `create_drag_position` (0x42b940) does not write.
                not_ported(
                    "add_drag_links of a circle or an offset curve with a link that is not in the cache (slot 3 of the \
                     new entry reads memory that its constructor does not write)",
                    0x42_c110,
                );
            }
            let t = linked.transform.unwrap_or(Transform2d::IDENTITY);
            let r = linked.radius;
            self.set_cached_drag_position(&mut position, Some(&t), Some(r), Some(r));
            cache.positions[count + i] = Some(position);
        }
        self.pgm.drag = Some(cache);
        ok
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_translation_type_keeps_only_the_translation_of_the_matrix() {
        let m = [[0.0, -1.0, 2.0], [1.0, 0.0, 3.0], [0.0, 0.0, 1.0]];
        let t = form_transform(Some(&m), 1, 1.0e-8);
        assert_eq!((t.c, t.s, t.tx, t.ty), (1.0, 0.0, 2.0, 3.0));
        let r = form_transform(Some(&m), 0, 1.0e-8);
        assert_eq!(
            (r.c.to_bits(), r.s.to_bits()),
            (0.0_f64.to_bits(), (-1.0_f64).to_bits())
        );
        assert_eq!((r.tx, r.ty), (2.0, 3.0));
        let identity = form_transform(None, 9, 1.0e-8);
        assert_eq!((identity.c, identity.s, identity.tx, identity.ty), (1.0, 0.0, 0.0, 0.0));
    }

    #[test]
    fn a_small_radius_value_gives_zero() {
        assert_eq!(radius_value(0.5, 1.0e-8), 0.5);
        assert_eq!(radius_value(1.0e-9, 1.0e-8).to_bits(), 0.0_f64.to_bits());
        assert_eq!(radius_value(-2.0, 1.0e-8), -2.0);
    }
}
