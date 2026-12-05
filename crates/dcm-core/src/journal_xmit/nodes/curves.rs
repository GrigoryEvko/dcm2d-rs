//! The spline and conic writers of `DCM2_debug_xmit`: `write_spline` (0x345f00) and `write_conic` (0x347f80).
//!
//! The two writers read the node data and the geometry directly, with no frustum read for the curve itself. The
//! control points that are g nodes, and the scaling centre, ask the application.

use dcm_frustum::app::Application;
use dcm_types::texts;

use super::{Tagged, Writer, not_ported, text_or_stop};
use crate::model::arena::Id;
use crate::model::kinds::GeometryKind;
use crate::system::nodes::GNode;
use crate::system::spline::bits::{CP_G_NODES, DEPENDENCE, INTERP_N, PARAMETERISATION, RATIONALITY, SOLVING_MODE};

/// The mask bits that `write_spline` clears if the mask has `DCM_BS_INTERP_N` and the spline has no condition: the
/// interpolation bits 0x4000 thru 0x800000 (`v195 &= 0xFF003FFF`).
const NO_CONDITION_MASK: u32 = 0xFF00_3FFF;
/// The `DCM_bs_iduration` 2 (`CREATION_ONLY`): `DCM2_ic_node::measured_vector` (0x620a70) gives its vector.
const MEASURED_DURATION: i32 = 2;
/// The mask bit `DCM_CONIC_CP_G_NODES` (0x20) of the conic data.
const CONIC_CP_G_NODES: u32 = 0x20;
/// The `DCM_scaling_centre_return` 2: the application gives a geometry as the scaling centre.
const CENTRE_GEOMETRY: i32 = 2;

/// `DCM2_enum_to_string(DCM_bs_data_mask)` (0x653e50): the name of one bit, or `(unknown)`.
const fn bs_mask_name(bit: u32) -> &'static str {
    match bit {
        0x1 => "DCM_BS_RIGIDITY",
        0x2 => "DCM_BS_PERIODICITY",
        0x4 => "DCM_BS_RATIONALITY",
        0x8 => "DCM_BS_DEPENDENCE",
        0x10 => "DCM_BS_SOLVING_MODE",
        0x20 => "DCM_BS_PARAMETERISATION",
        0x40 => "DCM_BS_DEGREE",
        0x80 => "DCM_BS_KNOT_VECTOR",
        0x100 => "DCM_BS_CP_N",
        0x200 => "DCM_BS_CP_G_NODES",
        0x400 => "DCM_BS_CP_VECTORS",
        0x800 => "DCM_BS_CP_WEIGHTS",
        0x1000 => "DCM_BS_CP_FREEDOMS",
        0x2000 => "DCM_BS_INTERP_N",
        0x4000 => "DCM_BS_INTERP_G_NODES",
        0x8000 => "DCM_BS_INTERP_V_NODES",
        0x1_0000 => "DCM_BS_INTERP_VECTORS",
        0x2_0000 => "DCM_BS_INTERP_PARAMETERS",
        0x4_0000 => "DCM_BS_INTERP_TYPES",
        0x8_0000 => "DCM_BS_INTERP_WEIGHTS",
        0x10_0000 => "DCM_BS_INTERP_DURATIONS",
        0x20_0000 => "DCM_BS_INTERP_STATUSES",
        0x40_0000 => "DCM_BS_INTERP_CON_BAL",
        0x80_0000 => "DCM_BS_INTERP_D_STATUSES",
        0x100_0000 => "DCM_BS_SCALE_DIRECTION",
        _ => "(unknown)",
    }
}

/// `DCM2_enum_to_string(DCM_conic_data_mask)` (0x6541f0): the name of one of the 11 bits.
fn conic_mask_name(bit: u32) -> &'static str {
    i32::try_from(bit)
        .ok()
        .and_then(texts::DCM_conic_data_mask)
        .unwrap_or("(unknown)")
}

/// The mask text of `DCM_mask_string` (0x997c60, 25 bits) and `DCM2_conic_mask_string` (0x309ce0, 11 bits): the
/// names of the set bits with `|` between them. The count starts at 0 and adds 1 for each `|` and the length of each
/// name. If the count becomes more than 79, the text gets `\n ` before the name, and the count becomes the length of
/// the name plus 1. O(bits).
fn mask_text(mask: u32, bits: u32, name: impl Fn(u32) -> &'static str) -> String {
    let mut text = String::new();
    let mut count = 0_usize;
    let mut first = true;
    for i in 0..bits {
        let bit = 1_u32 << i;
        if mask & bit != bit {
            continue;
        }
        if !first {
            count += 1;
            text.push('|');
        }
        let part = name(bit);
        count += part.len();
        if count > 0x4F {
            text.push_str("\n ");
            count = part.len() + 1;
        }
        text.push_str(part);
        first = false;
    }
    text
}

/// The `CLASS` line of an interpolation condition in `write_spline` (the switch on `DCM2_ic_node::type`). The other
/// types write no class line.
const fn condition_class(kind: i32) -> Option<&'static str> {
    match kind {
        0 | 1 => Some("CLASS SPLINE_COINCIDENT"),
        2 => Some("CLASS SPLINE_DERIV1"),
        3 => Some("CLASS SPLINE_DERIV2"),
        4 => Some("CLASS SPLINE_CURVATURE"),
        5 => Some("CLASS SPLINE_TANGENT"),
        6 => Some("CLASS SPLINE_TANGENT_MAGNITUDE"),
        _ => None,
    }
}

impl<F: Application> Writer<'_, '_, F> {
    /// The tag of the part parent of the original (slot 62) of `g`, or 0: the lookup of the tag list in the curve
    /// writers.
    fn original_tag(&self, g: Id<GNode>) -> i32 {
        self.g_tag(self.s.split_original(g))
    }

    /// An enum line of the curve writers: the name, a space, the text, and `\n` with no space before it.
    fn bare_entry(&mut self, name: &str, text: &'static str) {
        self.lines.raw(name);
        self.lines.raw(" ");
        self.lines.raw(text);
        self.lines.raw("\n");
        if self.lines.flush {
            let _ = self.lines.out.flush();
        }
    }

    /// The end of the curve writers: `DCM2_spline_g_node_data::get_centre` (0x989xxx) and
    /// `DCM2_conic_g_node_data::get_centre` with the manager globals byte +146 set. `get_scaling_centre` (0x560ed0)
    /// gives 0 with no callback for a system node (slot 55), else it asks the application (`DCM_scaling_centre`). The
    /// code 2 with a geometry writes `FSCALING_CENTRE TAG`.
    ///
    /// # Panics
    ///
    /// For the code 2 with a geometry: the g node of the application pointer has no port (task B.7, part b).
    fn scaling_centre(&mut self, g: Id<GNode>) {
        if self.s.system_node(g) {
            return;
        }
        let (code, centre) = self.s.app.scaling_centre(self.s.geometry(g).app);
        if code.0 == CENTRE_GEOMETRY && !centre.is_null() {
            not_ported("the FSCALING_CENTRE TAG of a curve with a scaling centre geometry");
        }
    }

    /// `write_spline(g, &position, &geometry_tag, &node_tag, globals)` (0x345f00): the `CLASS SPLINE_GEOMETRY` with
    /// the mask, the scalar fields, the knots, the control points, the weights, the freedoms, and the interpolation
    /// lists, a class for each interpolation condition, the `CLASS BOUNDED_SPLINE`, a `CLASS SPLINE_WEIGHT` for each
    /// control g node of a rational spline, a `CLASS SPLINE_FREEDOM` for each control g node with a freedom, and the
    /// scaling centre. The result is the tag of the geometry and the tag of the node (for
    /// `write_offsets_and_copies`). O(n + m) in the control points and the conditions.
    ///
    /// The control vectors come from the "computed" copy +3528 of the spline (the byte +175 of the writer is clear for
    /// `DCM_debug_xmit`), its array +384 of the application points. A control point that is a g node, and not a
    /// system node (slot 55), gives slot 50 of its geometry (`point_value(true)`), which asks the application.
    ///
    /// # Panics
    ///
    /// For a periodic spline, a weight that is not 1.0 in the array +384, the vector of a condition with the duration
    /// `CREATION_ONLY`, the scale direction of a uni- or a bi-scalable spline, and a scaling centre geometry (task B.7,
    /// part b).
    pub(super) fn spline_node(&mut self, g: Id<GNode>) -> (i32, i32) {
        let spline = self.s.spline(g).clone();
        if !spline.limits.limited {
            not_ported("write_spline (0x345f00) of a periodic spline");
        }
        let n = spline.curve.points.len();
        let order = spline.curve.degree + 1;
        let conditions = spline.conditions.len();
        let mut mask = spline.mask;
        if conditions == 0 && mask & INTERP_N != 0 {
            mask &= NO_CONDITION_MASK;
        }
        let geometry_tag = self.next_tag();
        self.lines.entry_int("CLASS SPLINE_GEOMETRY", geometry_tag);
        self.lines.entry_int("FIS_PERIODIC", 0);
        self.lines.entry_text("MASK", &mask_text(mask, 25, bs_mask_name));
        let rigidity = text_or_stop(
            texts::DCM_bs_rigidity(spline.rigidity),
            "DCM_bs_rigidity",
            spline.rigidity,
        );
        self.bare_entry("RIGIDITY", rigidity);
        self.bare_entry("PERIODICITY", "DCM_BS_PERIODICITY_NON_PER");
        if mask & RATIONALITY != 0 {
            let value = i32::from(spline.rational);
            let text = text_or_stop(texts::DCM_bs_rationality(value), "DCM_bs_rationality", value);
            self.bare_entry("RATIONALITY", text);
        }
        if mask & DEPENDENCE != 0 {
            let value = spline.dependence;
            let text = text_or_stop(texts::DCM_bs_dependence(value), "DCM_bs_dependence", value);
            self.bare_entry("DEPENDENCE", text);
        }
        if mask & SOLVING_MODE != 0 {
            let value = spline.solving_mode;
            let text = text_or_stop(texts::DCM_bs_solving_mode(value), "DCM_bs_solving_mode", value);
            self.bare_entry("SOLVING_MODE", text);
        }
        if mask & PARAMETERISATION != 0 {
            let value = spline.parameterisation;
            let text = text_or_stop(texts::DCM_bs_parameterisation(value), "DCM_bs_parameterisation", value);
            self.bare_entry("PARAMETERIZATION", text);
        }
        let to_int = |value: usize| i32::try_from(value).unwrap_or(i32::MAX);
        self.lines.entry_int("DEGREE", to_int(spline.curve.degree));
        // Slot 144 (`spline_knot(i, false)`) of the knots 0 thru n + p.
        self.lines.list_head("KNOT_VECTOR");
        for &knot in spline.curve.knots.iter().take(n + order) {
            self.lines.list_double(knot);
        }
        self.lines.list_end();
        self.lines.entry_int("N_CPOINTS", to_int(n));
        self.lines.list_head("CP_VECTORS");
        let computed = &spline.computed[0];
        let mut vectors = Vec::with_capacity(n);
        for i in 0..n {
            let node = self.s.control_point(g, i).filter(|&cp| !self.s.system_node(cp));
            let vector = match node {
                Some(cp) => {
                    if self.s.geometry(cp).kind != GeometryKind::POINT {
                        not_ported("a control g node of a spline that is not a point (write_spline, 0x345f00)");
                    }
                    let p = self.point(cp);
                    [p.x, p.y]
                }
                None => {
                    let [x, y, w] = computed.points[i];
                    if w != 1.0 {
                        not_ported("the control point +384 of a rational spline in write_spline (0x345f00)");
                    }
                    [x, y]
                }
            };
            vectors.push(vector);
        }
        for vector in vectors {
            self.lines.list_vector(vector);
        }
        // Slot 143 (`spline_weight(i, false)`) of each control point.
        self.lines.list_head("CP_WEIGHTS");
        for point in &spline.curve.points {
            self.lines.list_double(point[2]);
        }
        self.lines.list_end();
        self.lines.list_head("CP_FREEDOMS");
        for i in 0..n {
            let freedom = self.specified_freedom(g, i);
            let text = text_or_stop(texts::DCM_bs_cp_freedom(freedom), "DCM_bs_cp_freedom", freedom);
            self.lines.list_text(text);
        }
        self.lines.list_end();
        self.lines.entry_int("N_IPOINTS", to_int(conditions));
        if conditions != 0 {
            self.condition_lists(g);
        }
        if matches!(spline.rigidity, 2 | 4) {
            not_ported("the SCALE_DIRECTION of a uni- or a bi-scalable spline (write_spline, 0x345f00)");
        }
        self.lines.separator();
        let mut condition_tags = Vec::with_capacity(conditions);
        for c in &spline.conditions {
            let tag = self.next_tag();
            condition_tags.push(tag);
            if let Some(class) = condition_class(c.kind) {
                self.lines.entry_int(class, tag);
            }
            let position = self.next_position();
            self.lines.entry_int("POSITION", position);
            self.lines.entry_int("VISIBLE", 2);
            self.lines.entry_int("FVIS", 1);
            let picking = self.next_picking();
            self.lines.entry_int("PICKING_TAG", picking);
            // `DCM2_ic_node::gnode` (+104). The port makes no v node of a condition (+112, +120).
            if let Some(node) = c.g_node {
                self.lines.entry_int("GEOMETRY_TAG", self.original_tag(node));
            }
            self.lines.separator();
        }
        let node_tag = self.tag;
        self.set_tag(Tagged::G(g), node_tag);
        let tag = self.next_tag();
        self.lines.entry_int("CLASS BOUNDED_SPLINE", tag);
        let position = self.next_position();
        self.write_bgeom(g, position);
        self.lines.entry_int("FPARAMETRIC TAG", geometry_tag);
        self.lines.entry_int("FREGENERATED", 1);
        self.lines.entry_int("FADD_CONSTRAINTS", 0);
        if mask & CP_G_NODES != 0 {
            self.lines.list_head("CONTROL VERTICES");
            for i in 0..n {
                let tag = match self.s.control_point(g, i) {
                    Some(cp) if !self.s.geometry_internal(cp) => self.original_tag(cp),
                    _ => 0,
                };
                self.lines.list_int(tag);
            }
            self.lines.list_end();
        }
        if conditions != 0 {
            self.lines.list_head("SPLINE_CONSTRAINTS");
            for &tag in &condition_tags {
                self.lines.list_int(tag);
            }
            self.lines.list_end();
        }
        self.write_curve_common(g);
        if spline.rational {
            for i in 0..n {
                let Some(cp) = self.s.control_point(g, i) else {
                    continue;
                };
                if self.s.system_node(cp) {
                    continue;
                }
                let tag = self.next_tag();
                self.lines.entry_int("CLASS SPLINE_WEIGHT", tag);
                let position = self.next_position();
                self.lines.entry_int("POSITION", position);
                self.lines.entry_int("VISIBLE", 2);
                self.lines.entry_int("FVIS", 1);
                let picking = self.next_picking();
                self.lines.entry_int("PICKING_TAG", picking);
                self.lines.entry_double("WEIGHT", spline.curve.points[i][2]);
                self.lines.entry_int("MY CONTROL VERTEX TAG", self.original_tag(cp));
                self.lines.entry_int("MY SPLINE TAG", self.original_tag(g));
                self.lines.entry("OFFSET 0 -10");
                self.lines.separator();
            }
        }
        for i in 0..n {
            let Some(cp) = self.s.control_point(g, i) else {
                continue;
            };
            let original = self.s.split_original(cp);
            if self.s.system_node(original) {
                continue;
            }
            let freedom = self.specified_freedom(g, i);
            if freedom == 0 {
                continue;
            }
            let tag = self.next_tag();
            self.lines.entry_int("CLASS SPLINE_FREEDOM", tag);
            let position = self.next_position();
            self.lines.entry_int("POSITION", position);
            self.lines.entry_int("VISIBLE", 2);
            self.lines.entry_int("FVIS", 1);
            let picking = self.next_picking();
            self.lines.entry_int("PICKING_TAG", picking);
            let text = text_or_stop(texts::DCM_bs_cp_freedom(freedom), "DCM_bs_cp_freedom", freedom);
            self.lines.entry_text("FREEDOM", text);
            self.lines.entry_int("VERTEX_TAG", self.original_tag(original));
            self.lines.entry_int("SPLINE_TAG", self.original_tag(g));
            self.lines.separator();
        }
        self.scaling_centre(g);
        (geometry_tag, node_tag)
    }

    /// `DCM2_spline_g_node_data::specified_control_point_freedom(i)` (0x990d40): 0 for a spline that interpolates
    /// its conditions (slot 52, the dependence +40 is 1), else the freedom of the control point info i (+16 of the
    /// infos +320). The add of the port stops for `CP_FREEDOMS`, thus each info has the freedom of its constructor, 0.
    fn specified_freedom(&self, g: Id<GNode>, i: usize) -> i32 {
        let _ = (g, i);
        0
    }

    /// The interpolation lists of `write_spline` for the conditions of the list +344 (each condition has the byte
    /// +218 clear: the port makes no internal condition): the vectors, the parameters, the types, the weights, the
    /// durations, the statuses (+200), and the d statuses (+212). O(m).
    ///
    /// The vector is `DCM2_ic_node::vector` (0x620000) for the durations 0, 1, and 3, and (0, 0) for each other
    /// duration.
    ///
    /// # Panics
    ///
    /// For the duration `CREATION_ONLY` (`measured_vector`, 0x620a70).
    fn condition_lists(&mut self, g: Id<GNode>) {
        let conditions = self.s.spline(g).conditions.clone();
        self.lines.list_head("INTERP_VECTORS");
        for c in &conditions {
            if c.duration == MEASURED_DURATION {
                not_ported("DCM2_ic_node::measured_vector (0x620a70) of write_spline (0x345f00)");
            }
            let vector = if (0..4).contains(&c.duration) {
                self.s.interp_vector(c, false)
            } else {
                [0.0, 0.0]
            };
            self.lines.list_vector(vector);
        }
        self.lines.list_head("INTERP_PARAMETERS");
        for c in &conditions {
            self.lines.list_double(c.parameter);
        }
        self.lines.list_end();
        self.lines.list_head("INTERP_TYPES");
        for c in &conditions {
            self.lines
                .list_text(text_or_stop(texts::DCM_bs_itype(c.kind), "DCM_bs_itype", c.kind));
        }
        self.lines.list_end();
        self.lines.list_head("INTERP_WEIGHTS");
        for c in &conditions {
            self.lines.list_double(c.weight);
        }
        self.lines.list_end();
        self.lines.list_head("INTERP_DURATIONS");
        for c in &conditions {
            let text = text_or_stop(texts::DCM_bs_iduration(c.duration), "DCM_bs_iduration", c.duration);
            self.lines.list_text(text);
        }
        self.lines.list_end();
        self.lines.list_head("INTERP_STATUSES");
        for c in &conditions {
            self.lines.list_text(text_or_stop(
                texts::DCM_bs_istatus(c.status),
                "DCM_bs_istatus",
                c.status,
            ));
        }
        self.lines.list_end();
        self.lines.list_head("INTERP_D_STATUSES");
        for c in &conditions {
            let text = text_or_stop(texts::d_node_status(c.solve_status), "d_node_status", c.solve_status);
            self.lines.list_text(text);
        }
        self.lines.list_end();
    }

    /// The end of the bounded block of a spline and of a conic: the integer of the node, the number of its partition,
    /// its handle, and the separator.
    fn write_curve_common(&mut self, g: Id<GNode>) {
        self.write_common(g);
        self.lines.separator();
    }

    /// `write_conic(g, &position, &geometry_tag, &node_tag, globals)` (0x347f80): the `CLASS CONIC_GEOMETRY` with the
    /// mask, the type, the shape, the rigidity, the rho of a Bezier conic, and the control points of the "computed"
    /// copy (+1256), then the `CLASS CONIC` with the tags of the control g nodes and the scaling centre. The result is
    /// the tag of the geometry and the tag of the node.
    ///
    /// The type and the shape are slots 151 and 153 of "app-con". The Bezier test is `DCM2_con_2d::bezier_conic` of
    /// "app-con" (the type is 2 or less), and the rho and the count of the control points are of the active cache.
    ///
    /// # Panics
    ///
    /// For a scaling centre geometry (task B.7, part b).
    pub(super) fn conic_node(&mut self, g: Id<GNode>) -> (i32, i32) {
        let conic = self.s.conic(g).clone();
        let geometry_tag = self.next_tag();
        self.lines.entry_int("CLASS CONIC_GEOMETRY", geometry_tag);
        self.lines.entry_int("FIS_PERIODIC", 0);
        self.lines
            .entry_text("MASK", &mask_text(conic.mask, 11, conic_mask_name));
        let kind = conic.kind();
        self.bare_entry(
            "TYPE",
            text_or_stop(texts::DCM_conic_type(kind), "DCM_conic_type", kind),
        );
        let shape = conic.shape();
        self.bare_entry(
            "SHAPE",
            text_or_stop(texts::DCM_conic_shape(shape), "DCM_conic_shape", shape),
        );
        let rigidity = conic.rigidity;
        let text = text_or_stop(texts::DCM_conic_rigidity(rigidity), "DCM_conic_rigidity", rigidity);
        self.bare_entry("RIGIDITY", text);
        if u32::try_from(conic.app.kind).is_ok_and(|kind| kind <= 2) {
            self.lines.entry_double("BEZIER RHO", conic.rho());
        }
        let n = conic.n_points();
        self.lines.entry_int("CP_N", i32::try_from(n).unwrap_or(i32::MAX));
        self.lines.list_head("CP_VECTORS");
        let computed = &conic.copies[crate::system::conic::COMPUTED].curve;
        for i in 0..n {
            let p = computed.conic_control_point(i);
            self.lines.list_vector([p.x, p.y]);
        }
        self.lines.separator();
        let node_tag = self.tag;
        self.set_tag(Tagged::G(g), node_tag);
        let tag = self.next_tag();
        self.lines.entry_int("CLASS CONIC", tag);
        let position = self.next_position();
        self.write_bgeom(g, position);
        self.lines.entry_int("FPARAMETRIC TAG", geometry_tag);
        self.lines.entry_int("FREGENERATED", 1);
        self.lines.entry_int("FADD_CONSTRAINTS", 0);
        if conic.mask & CONIC_CP_G_NODES != 0 {
            self.lines.list_head("CONTROL VERTICES");
            for i in 0..n {
                let tag = match conic.control_nodes.get(i).copied().flatten() {
                    Some(cp) if !self.s.geometry_internal(cp) => self.original_tag(cp),
                    _ => 0,
                };
                self.lines.list_int(tag);
            }
            self.lines.list_end();
        }
        self.write_curve_common(g);
        self.scaling_centre(g);
        (geometry_tag, node_tag)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_mask_text_breaks_after_the_column_79() {
        assert_eq!(
            mask_text(0x5c7, 25, bs_mask_name),
            "DCM_BS_RIGIDITY|DCM_BS_PERIODICITY|DCM_BS_RATIONALITY|DCM_BS_DEGREE|\n DCM_BS_KNOT_VECTOR|DCM_BS_CP_N|\
             DCM_BS_CP_VECTORS"
        );
        assert_eq!(
            mask_text(0x5d, 11, conic_mask_name),
            "DCM_CONIC_TYPE|DCM_CONIC_RIGIDITY|DCM_CONIC_BEZIER_RHO|DCM_CONIC_CP_N|\n DCM_CONIC_CP_VECTORS"
        );
    }
}
