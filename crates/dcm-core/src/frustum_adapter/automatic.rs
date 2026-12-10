//! The adapter of the callbacks of auto-constrain, auto-dimension, and deduce (tasks CB.A1 to CB.A12).
//!
//! Each method takes the journal line number of its callback, as each other callback of the adapter does (refer to
//! [`AppFrustum::unported`]): the port has no form of their journal lines yet. A field with no default and no function
//! of the application stops the process with a named panic, because the original then calls the null field after the
//! message "unregistered frustum function" (notes, section 12.3). The core has no caller yet: `dcm-capi` gives
//! `DCM_autoconstrain`, `DCM_autodimension`, and the deduce functions as stubs.

use dcm_frustum::app::Application;
use dcm_frustum::automatic::{Automatic, Unregistered, Vector};
use dcm_types::enums::DType;
use dcm_types::handles::GNode;
use dcm_types::{AppPtr, ffi};

use super::AppFrustum;

/// Stop the process for the field `name` with no function, at the point where the original calls the null field.
///
/// # Panics
///
/// Always.
fn unregistered(name: &str) -> ! {
    panic!(
        "the application has no function for {name}, which has no default: the original sends \"unregistered frustum \
         function\" and then calls the null field (notes, section 12.3)"
    )
}

/// The tokens of a proposed or a deduced constraint in the journal lines of its callback (for example
/// `DCM2_application_frustum::deduced_constraint`, 0x54acd0): the `DCM_d_type`, the value if the callback has one,
/// the library pointer of each g node (`NULL` for none), the application pointers, each help point with `vector2`
/// (0xb6d990: `&( x y )`, or `NULL`), and the two values.
struct ConstraintTokens<'a> {
    /// The type of the constraint
    d_type: DType,
    /// The value of a dimension, or `None` for a callback with no value
    value: Option<f64>,
    /// The journal pointers of the g nodes, 0 for none
    nodes: Vec<usize>,
    /// The application pointers
    apps: &'a [AppPtr],
    /// The help points and the two values, or `None` for a callback with no help points
    help: Option<([Vector; 2], [f64; 2])>,
}

impl ConstraintTokens<'_> {
    /// Write the tokens. O(n) in the nodes.
    fn write(&self, l: &mut d3u::journal::Line<'_>) {
        let kind = ffi::DCM_d_type::from(self.d_type).0;
        l.enumeration(dcm_types::texts::DCM_d_type(kind), kind);
        if let Some(value) = self.value {
            l.double(value);
        }
        for &pointer in &self.nodes {
            l.pointer(pointer);
        }
        for app in self.apps {
            l.pointer(app.addr());
        }
        if let Some((points, values)) = self.help {
            for point in points {
                match point {
                    Some(point) => l.vector(&point),
                    None => l.pointer(0),
                };
            }
            l.double(values[0]).double(values[1]);
        }
    }
}

/// The journal wrappers of [`Automatic`]. The trait implementation of the adapter calls them.
impl<F: Application + Automatic> AppFrustum<F> {
    /// The journal pointers of the g nodes of a callback: 0 (`NULL`) for none. O(n).
    fn g_pointers(&self, nodes: &[Option<GNode>]) -> Vec<usize> {
        nodes
            .iter()
            .map(|g| g.map_or(0, |g| self.journal_node_pointer(dcm_types::handles::AnyNode::G(g))))
            .collect()
    }

    /// Write the two equal lines of a constraint callback with no result around `run`.
    fn constraint_lines(&self, name: &'static str, tokens: &ConstraintTokens<'_>, run: impl FnOnce()) {
        self.same_lines(name, |l| tokens.write(l), run);
    }

    /// The lines of a weight callback: the tokens, the comment of the default, then the tokens and `: weight`.
    fn weight_lines(&self, name: &'static str, tokens: &ConstraintTokens<'_>, run: impl FnOnce() -> f64) -> f64 {
        let mut call = self.frustum(name);
        call.line(|l| tokens.write(l));
        self.default_comment(&call, &name[4..]);
        let weight = run();
        call.line(|l| {
            tokens.write(l);
            l.returning().double(weight);
        });
        weight
    }

    /// `DCM2_application_frustum::autodim_weight` (0x549e00): `( TYPE value %a1 %a2 p1 p2 v1 v2 )`, the comment of the
    /// default, then the same tokens and `: weight`.
    pub(crate) fn autodim_weight(
        &self,
        d_type: DType,
        value: f64,
        apps: [AppPtr; 2],
        points: [Vector; 2],
        values: [f64; 2],
    ) -> f64 {
        let tokens = ConstraintTokens {
            d_type,
            value: Some(value),
            nodes: Vec::new(),
            apps: &apps,
            help: Some((points, values)),
        };
        self.weight_lines("DCM_autodim_weight", &tokens, || {
            self.app.autodim_weight(d_type, value, apps, points, values)
        })
    }

    #[expect(clippy::too_many_arguments, reason = "the arguments of the C field")]
    pub(crate) fn autodim_dir_weight(
        &self,
        kind: ffi::DCM_directed_type,
        value: f64,
        apps: [AppPtr; 2],
        direction: Vector,
        line: AppPtr,
        points: [Vector; 2],
        values: [f64; 2],
    ) -> f64 {
        // `DCM2_application_frustum::autodim_dir_weight` (0x54a0e0): `( TYPE value %a1 %a2 direction %line p1 p2 v1 v2
        // )`, the comment of the default, then the same tokens and `: weight`.
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.enumeration(dcm_types::texts::DCM_directed_type(kind.0), kind.0)
                .double(value)
                .pointer(apps[0].addr())
                .pointer(apps[1].addr());
            let vector = |l: &mut d3u::journal::Line<'_>, v: Vector| {
                match v {
                    Some(point) => l.vector(&point),
                    None => l.pointer(0),
                };
            };
            vector(l, direction);
            l.pointer(line.addr());
            vector(l, points[0]);
            vector(l, points[1]);
            l.double(values[0]).double(values[1]);
        };
        let mut call = self.frustum("DCM_autodim_dir_weight");
        call.line(write);
        self.default_comment(&call, "autodim_dir_weight");
        let weight = self
            .app
            .autodim_dir_weight(kind, value, apps, direction, line, points, values);
        call.line(|l| {
            write(l);
            l.returning().double(weight);
        });
        weight
    }

    pub(crate) fn automatic_dimension(
        &self,
        d_type: DType,
        value: f64,
        nodes: [Option<GNode>; 2],
        apps: [AppPtr; 2],
        points: [Vector; 2],
        values: [f64; 2],
    ) {
        // `DCM2_application_frustum::automatic_dimension` (0x54c0f0): `( TYPE value %g1 %g2 %a1 %a2 p1 p2 v1 v2 )` in
        // the two lines.
        let tokens = ConstraintTokens {
            d_type,
            value: Some(value),
            nodes: self.g_pointers(&nodes),
            apps: &apps,
            help: Some((points, values)),
        };
        self.constraint_lines("DCM_automatic_dimension", &tokens, || {
            self.app
                .automatic_dimension(d_type, value, nodes, apps, points, values)
                .unwrap_or_else(|Unregistered| unregistered("DCM_automatic_dimension"));
        });
    }

    #[expect(clippy::too_many_arguments, reason = "the arguments of the C field")]
    pub(crate) fn automatic_dir_dimension(
        &self,
        kind: ffi::DCM_directed_type,
        value: f64,
        nodes: [Option<GNode>; 2],
        apps: [AppPtr; 2],
        direction: Vector,
        line: (Option<GNode>, AppPtr),
        points: [Vector; 2],
        values: [f64; 2],
    ) {
        // `DCM2_application_frustum::automatic_dir_dimension` (0x54c420): `( TYPE value %g1 %g2 %a1 %a2 direction %gl
        // %al p1 p2 v1 v2 )` in the two lines, with `vector2` (0xb6d990) for the three vectors.
        let g_pointers = self.g_pointers(&nodes);
        let line_pointer = self.g_pointers(&[line.0])[0];
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.enumeration(dcm_types::texts::DCM_directed_type(kind.0), kind.0)
                .double(value);
            for &pointer in &g_pointers {
                l.pointer(pointer);
            }
            for app in &apps {
                l.pointer(app.addr());
            }
            let vector = |l: &mut d3u::journal::Line<'_>, v: Vector| {
                match v {
                    Some(point) => l.vector(&point),
                    None => l.pointer(0),
                };
            };
            vector(l, direction);
            l.pointer(line_pointer).pointer(line.1.addr());
            vector(l, points[0]);
            vector(l, points[1]);
            l.double(values[0]).double(values[1]);
        };
        self.same_lines("DCM_automatic_dir_dimension", write, || {
            self.app
                .automatic_dir_dimension(kind, value, nodes, apps, direction, line, points, values)
                .unwrap_or_else(|Unregistered| unregistered("DCM_automatic_dir_dimension"));
        });
    }

    pub(crate) fn autocon_weight(
        &self,
        d_type: DType,
        nodes: [Option<GNode>; 2],
        apps: [AppPtr; 2],
        points: [Vector; 2],
        values: [f64; 2],
    ) -> f64 {
        // `DCM2_application_frustum::autocon_weight` (0x54ba60): `( TYPE %g1 %g2 %a1 %a2 p1 p2 v1 v2 )`, the comment of
        // the default, then the same tokens and `: weight`. The two points are copies of the arguments.
        let tokens = ConstraintTokens {
            d_type,
            value: None,
            nodes: self.g_pointers(&nodes),
            apps: &apps,
            help: Some((points, values)),
        };
        self.weight_lines("DCM_autocon_weight", &tokens, || {
            self.app.autocon_weight(d_type, nodes, apps, points, values)
        })
    }

    /// `DCM2_application_frustum::autocon_weight(type, g1, g2, g3, a1, a2, a3)` (0x54a410, the field
    /// `DCM_autocon_weight3`): `( TYPE %g1 %g2 %g3 %a1 %a2 %a3 )`, the comment of the default, then the same tokens
    /// and `: weight`.
    pub(crate) fn autocon_weight3(&self, d_type: DType, nodes: [Option<GNode>; 3], apps: [AppPtr; 3]) -> f64 {
        let tokens = ConstraintTokens {
            d_type,
            value: None,
            nodes: self.g_pointers(&nodes),
            apps: &apps,
            help: None,
        };
        self.weight_lines("DCM_autocon_weight3", &tokens, || {
            self.app.autocon_weight3(d_type, nodes, apps)
        })
    }

    /// `DCM2_application_frustum::automatic_class` (0x54a6b0): the two lines of [`Self::deduced_class`], with the
    /// name `DCM_automatic_class`. The function has no default. O(n) in the nodes.
    pub(crate) fn automatic_class(&self, d_type: DType, nodes: &[GNode], apps: &[AppPtr]) {
        self.class_lines("DCM_automatic_class", d_type, nodes, apps, || {
            self.app
                .automatic_class(d_type, nodes, apps)
                .unwrap_or_else(|Unregistered| unregistered("DCM_automatic_class"));
        });
    }

    pub(crate) fn automatic_constraint(
        &self,
        d_type: DType,
        nodes: [Option<GNode>; 2],
        apps: [AppPtr; 2],
        points: [Vector; 2],
        values: [f64; 2],
    ) {
        // `DCM2_application_frustum::automatic_constraint` (0x54bdf0): `( TYPE %g1 %g2 %a1 %a2 p1 p2 v1 v2 )` in the
        // two lines.
        let tokens = ConstraintTokens {
            d_type,
            value: None,
            nodes: self.g_pointers(&nodes),
            apps: &apps,
            help: Some((points, values)),
        };
        self.constraint_lines("DCM_automatic_constraint", &tokens, || {
            self.app
                .automatic_constraint(d_type, nodes, apps, points, values)
                .unwrap_or_else(|Unregistered| unregistered("DCM_automatic_constraint"));
        });
    }

    /// `DCM2_application_frustum::automatic_constraint(type, g1, g2, g3, a1, a2, a3)` (0x54a8a0, the field
    /// `DCM_automatic_constraint3`): `( TYPE %g1 %g2 %g3 %a1 %a2 %a3 )` in the two lines. The function has no default.
    pub(crate) fn automatic_constraint3(&self, d_type: DType, nodes: [Option<GNode>; 3], apps: [AppPtr; 3]) {
        let tokens = ConstraintTokens {
            d_type,
            value: None,
            nodes: self.g_pointers(&nodes),
            apps: &apps,
            help: None,
        };
        self.constraint_lines("DCM_automatic_constraint3", &tokens, || {
            self.app
                .automatic_constraint3(d_type, nodes, apps)
                .unwrap_or_else(|Unregistered| unregistered("DCM_automatic_constraint3"));
        });
    }

    /// `DCM2_application_frustum::deduced_class` (0x54aae0): two equal lines `( TYPE n [ %g ... ] [ %a ... ] )`, with
    /// `operator<<(D3U_jarray_void_cptr)` for the two arrays. The function has no default. O(n) in the nodes.
    pub(crate) fn deduced_class(&self, d_type: DType, nodes: &[GNode], apps: &[AppPtr]) {
        self.class_lines("DCM_deduced_class", d_type, nodes, apps, || {
            self.app
                .deduced_class(d_type, nodes, apps)
                .unwrap_or_else(|Unregistered| unregistered("DCM_deduced_class"));
        });
    }

    /// The two equal lines of a class callback `name` (`deduced_class` and `automatic_class`) around `run`:
    /// `( TYPE n [ %g ... ] [ %a ... ] )`. O(n) in the nodes.
    fn class_lines(&self, name: &'static str, d_type: DType, nodes: &[GNode], apps: &[AppPtr], run: impl FnOnce()) {
        let pointers: Vec<usize> = nodes
            .iter()
            .map(|&g| self.journal_node_pointer(dcm_types::handles::AnyNode::G(g)))
            .collect();
        let kind = ffi::DCM_d_type::from(d_type).0;
        let write = |l: &mut d3u::journal::Line<'_>| {
            l.enumeration(dcm_types::texts::DCM_d_type(kind), kind)
                .int(i32::try_from(nodes.len()).unwrap_or(i32::MAX))
                .token("[");
            for &pointer in &pointers {
                l.pointer(pointer);
            }
            l.token("]").token("[");
            for app in apps {
                l.pointer(app.addr());
            }
            l.token("]");
        };
        self.same_lines(name, write, run);
    }

    pub(crate) fn deduced_constraint(
        &self,
        d_type: DType,
        nodes: [Option<GNode>; 3],
        apps: [AppPtr; 3],
        points: [Vector; 2],
        values: [f64; 2],
    ) {
        // `DCM2_application_frustum::deduced_constraint` (0x54acd0): `( TYPE %g1 %g2 %g3 %a1 %a2 %a3 p1 p2 v1 v2 )` in
        // the two lines.
        let tokens = ConstraintTokens {
            d_type,
            value: None,
            nodes: self.g_pointers(&nodes),
            apps: &apps,
            help: Some((points, values)),
        };
        self.constraint_lines("DCM_deduced_constraint", &tokens, || {
            self.app
                .deduced_constraint(d_type, nodes, apps, points, values)
                .unwrap_or_else(|Unregistered| unregistered("DCM_deduced_constraint"));
        });
    }

    /// `DCM2_application_frustum::deduced_constraint4` (0x54af90): `( TYPE %g1 %g2 %g3 %g4 %a1 %a2 %a3 %a4 )` in the
    /// two lines.
    pub(crate) fn deduced_constraint4(&self, d_type: DType, nodes: [Option<GNode>; 4], apps: [AppPtr; 4]) {
        let tokens = ConstraintTokens {
            d_type,
            value: None,
            nodes: self.g_pointers(&nodes),
            apps: &apps,
            help: None,
        };
        self.constraint_lines("DCM_deduced_constraint4", &tokens, || {
            self.app
                .deduced_constraint4(d_type, nodes, apps)
                .unwrap_or_else(|Unregistered| unregistered("DCM_deduced_constraint4"));
        });
    }
}

/// Each method calls the journal wrapper of the adapter with the same name. A method of a type has priority over a
/// trait method, thus the core calls the wrapper also with only [`Automatic`] in scope.
impl<F: Application + Automatic> Automatic for AppFrustum<F> {
    fn autodim_weight(
        &self,
        d_type: DType,
        value: f64,
        apps: [AppPtr; 2],
        points: [Vector; 2],
        values: [f64; 2],
    ) -> f64 {
        Self::autodim_weight(self, d_type, value, apps, points, values)
    }

    fn autodim_dir_weight(
        &self,
        kind: ffi::DCM_directed_type,
        value: f64,
        apps: [AppPtr; 2],
        direction: Vector,
        line: AppPtr,
        points: [Vector; 2],
        values: [f64; 2],
    ) -> f64 {
        Self::autodim_dir_weight(self, kind, value, apps, direction, line, points, values)
    }

    fn automatic_dimension(
        &self,
        d_type: DType,
        value: f64,
        nodes: [Option<GNode>; 2],
        apps: [AppPtr; 2],
        points: [Vector; 2],
        values: [f64; 2],
    ) -> Result<(), Unregistered> {
        Self::automatic_dimension(self, d_type, value, nodes, apps, points, values);
        Ok(())
    }

    fn automatic_dir_dimension(
        &self,
        kind: ffi::DCM_directed_type,
        value: f64,
        nodes: [Option<GNode>; 2],
        apps: [AppPtr; 2],
        direction: Vector,
        line: (Option<GNode>, AppPtr),
        points: [Vector; 2],
        values: [f64; 2],
    ) -> Result<(), Unregistered> {
        Self::automatic_dir_dimension(self, kind, value, nodes, apps, direction, line, points, values);
        Ok(())
    }

    fn autocon_weight(
        &self,
        d_type: DType,
        nodes: [Option<GNode>; 2],
        apps: [AppPtr; 2],
        points: [Vector; 2],
        values: [f64; 2],
    ) -> f64 {
        Self::autocon_weight(self, d_type, nodes, apps, points, values)
    }

    fn autocon_weight3(&self, d_type: DType, nodes: [Option<GNode>; 3], apps: [AppPtr; 3]) -> f64 {
        Self::autocon_weight3(self, d_type, nodes, apps)
    }

    fn automatic_class(&self, d_type: DType, nodes: &[GNode], apps: &[AppPtr]) -> Result<(), Unregistered> {
        Self::automatic_class(self, d_type, nodes, apps);
        Ok(())
    }

    fn automatic_constraint(
        &self,
        d_type: DType,
        nodes: [Option<GNode>; 2],
        apps: [AppPtr; 2],
        points: [Vector; 2],
        values: [f64; 2],
    ) -> Result<(), Unregistered> {
        Self::automatic_constraint(self, d_type, nodes, apps, points, values);
        Ok(())
    }

    fn automatic_constraint3(
        &self,
        d_type: DType,
        nodes: [Option<GNode>; 3],
        apps: [AppPtr; 3],
    ) -> Result<(), Unregistered> {
        Self::automatic_constraint3(self, d_type, nodes, apps);
        Ok(())
    }

    fn deduced_class(&self, d_type: DType, nodes: &[GNode], apps: &[AppPtr]) -> Result<(), Unregistered> {
        Self::deduced_class(self, d_type, nodes, apps);
        Ok(())
    }

    fn deduced_constraint(
        &self,
        d_type: DType,
        nodes: [Option<GNode>; 3],
        apps: [AppPtr; 3],
        points: [Vector; 2],
        values: [f64; 2],
    ) -> Result<(), Unregistered> {
        Self::deduced_constraint(self, d_type, nodes, apps, points, values);
        Ok(())
    }

    fn deduced_constraint4(
        &self,
        d_type: DType,
        nodes: [Option<GNode>; 4],
        apps: [AppPtr; 4],
    ) -> Result<(), Unregistered> {
        Self::deduced_constraint4(self, d_type, nodes, apps);
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::system::test_app::TestApp;

    /// The application of the tests has no function for the fields, but `automatic_dimension`, which writes the type
    /// and the value into the log (the tests of the auto-dimension read it).
    impl Automatic for TestApp {
        fn automatic_dimension(
            &self,
            d_type: DType,
            value: f64,
            _nodes: [Option<GNode>; 2],
            _apps: [AppPtr; 2],
            _points: [Vector; 2],
            _values: [f64; 2],
        ) -> Result<(), Unregistered> {
            self.log
                .borrow_mut()
                .push(format!("automatic_dimension {d_type:?} {value}"));
            Ok(())
        }
    }

    #[test]
    fn each_method_of_the_trait_has_a_wrapper_of_the_adapter() {
        let trait_text = include_str!("../../../dcm-frustum/src/automatic.rs");
        let adapter = include_str!("automatic.rs");
        let body = trait_text.split("#[cfg(test)]").next().unwrap_or(trait_text);
        let names: Vec<&str> = body
            .lines()
            .filter_map(|line| line.strip_prefix("    fn "))
            .map(|rest| rest.split(['(', '<']).next().unwrap_or(rest))
            .collect();
        assert_eq!(names.len(), 12, "{names:?}");
        let missing: Vec<&&str> = names
            .iter()
            .filter(|name| {
                !adapter.contains(&format!("    pub(crate) fn {name}("))
                    || !adapter.contains(&format!("\n    fn {name}("))
            })
            .collect();
        assert!(
            missing.is_empty(),
            "the adapter has no wrapper or no trait method for {missing:?}"
        );
    }

    #[test]
    #[should_panic(expected = "has no function for DCM_deduced_class")]
    fn a_field_with_no_default_and_no_function_stops_by_name() {
        let adapter = AppFrustum::new(TestApp::default());
        adapter.deduced_class(DType::Parallel, &[], &[]);
    }

    #[test]
    fn the_weights_with_no_function_give_the_default_of_the_original() {
        let adapter = AppFrustum::new(TestApp::default());
        let weight = adapter.autocon_weight(DType::Coincident, [None; 2], [AppPtr::NULL; 2], [None; 2], [0.0; 2]);
        assert_eq!(weight.to_bits(), 0);
        let directed = ffi::DCM_directed_type(1);
        let null = [AppPtr::NULL; 2];
        let weight =
            Automatic::autodim_dir_weight(&adapter, directed, 2.0, null, None, AppPtr::NULL, [None; 2], [0.0; 2]);
        assert_eq!(weight.to_bits(), 0);
    }
}
