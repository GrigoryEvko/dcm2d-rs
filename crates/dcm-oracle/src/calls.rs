//! The step `call`: one step kind for the C functions that have no step kind of their own (task T.4).
//!
//! # The format
//!
//! A step `{ "op": "call", "function": "DCM_enquire_transform", "args": [{ "node": 2 }] }` calls one C function of
//! the table [`CALLS`]. The table gives the parameters of each function in the C order, after the system. Each
//! [`Param`] is one of three types:
//!
//! - An input takes the next [`Arg`] of the step: a node id, the null node, an application pointer, an integer, a
//!   double, an enum value, or a list.
//! - A count ([`Param::Count`]) takes no argument. Its value is the length of the list of the next argument. A count
//!   after its list ([`Param::CountAfter`]) is the length of the list of the previous argument.
//! - An output takes no argument. The runner gives a buffer that holds [`OUT_SENTINEL`] at the start, and the return
//!   entry of the log gives the values of each output, in the sequence of the parameters.
//!
//! # Why one step kind and one table
//!
//! About 90 functions of the C interface have no step kind. One step kind for each family needs a new variant, a new
//! validation, and a new binding on each runner for each family. With one table, the validation, the runner of the
//! original, the port runner, and the generator of scenarios read one description of each function. To add a function,
//! add one row to [`CALLS`]: a unit test compares each row with `spec/capi.json`.
//!
//! Each row also declares the class of each word of the call (`p` for a pointer, `i` for a C `int`, `d` for a
//! `double`). The macro makes a typed function pointer from the classes, thus each call uses the exact signature of
//! the C function. A unit test makes sure that the classes agree with the parameters.
//!
//! # The runners
//!
//! The runner of the original finds each function of the table by its C name when it is made, and it calls the
//! function through the typed signature. A library that does not export a function gives an error entry at the step.
//!
//! The port has no implementation of a stub of `dcm-capi`: a function of `generated/stubs.rs` that stops the process
//! (refer to [`capi_stubs`]). For such a function, the port runner stops before the call, with the name of the
//! function in the cause. The runner of a library of this project (refer to `Runner::stop_at_stubs`) also stops before
//! the call, because the stub stops the process. Thus the C path and the C++ path do not call a stub. The C++ path of
//! a `call` step calls the C function of the library, because the drop-in `libdcu2d.so` exports no C++ method of these
//! functions. On the original, `Runner::cpp_calls` gives the steps the C++ methods of [`crate::cpp::CALL_METHODS`].

use std::collections::{BTreeSet, HashMap};
use std::ffi::{CString, c_int, c_void};
use std::sync::OnceLock;

use dcm_types::ffi;
use serde::{Deserialize, Serialize};

use crate::loader::{Error, Library};
use crate::log::Value;
use crate::model::{Model, Node, app_pointer};
use crate::scenario::{EnumValue, OUT_SENTINEL};

/// The generated stubs of `dcm-capi`. The function [`capi_stubs`] reads the names of the stubs from this text, thus the
/// list of the stubs is in one place: the file that `cargo xtask gen` writes.
const CAPI_STUBS_RS: &str = include_str!(concat!(
    env!("CARGO_MANIFEST_DIR"),
    "/../dcm-capi/src/generated/stubs.rs"
));

/// The text before the name of the function in each stub of [`CAPI_STUBS_RS`].
const STUB_MARK: &str = "crate::not_implemented(\"";

/// The number of entries after the end of each output buffer. They hold [`OUT_SENTINEL`]. A function that writes one of
/// them gives an error entry, because the size of the output in [`CALLS`] is too small.
pub const GUARD: usize = 8;

/// The number of values of the output buffer of `DCM_spline_discontinuities`: `cp_n + degree + 1` of the largest
/// generated spline, thus more than the number of its distinct inner knots. The recorded cases of the profile `api`
/// log a buffer of this size.
pub const DISCONTINUITY_BUFFER: usize = 24;

/// Return the names of the C functions that are stubs of `dcm-capi`: each function of `generated/stubs.rs` that calls
/// `not_implemented`. A stub stops the process. O(n) in the text at the first call.
#[must_use]
pub fn capi_stubs() -> &'static BTreeSet<&'static str> {
    static STUBS: OnceLock<BTreeSet<&'static str>> = OnceLock::new();
    STUBS.get_or_init(|| {
        CAPI_STUBS_RS
            .split(STUB_MARK)
            .skip(1)
            .filter_map(|rest| rest.split_once('"').map(|(name, _)| name))
            .collect()
    })
}

/// Return `true` if the C function `name` is a stub of `dcm-capi` (refer to [`capi_stubs`]). O(log n).
#[must_use]
pub fn is_capi_stub(name: &str) -> bool {
    capi_stubs().contains(name)
}

/// Return the cause of a stop before a call of the stub `name`, for the port runner and for the runner of a library of
/// this project.
#[must_use]
pub fn stub_cause(name: &str) -> String {
    format!("{name} has no port: dcm-capi gives it as a stub that stops the process")
}

/// The class of one word of a call, which gives its type in the C signature.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Class {
    /// A pointer: a node, an application pointer, an array, or an output
    Pointer,
    /// A C `int`: an integer, an enum value, or a count
    Int,
    /// A `double`
    Double,
}

/// One parameter of a C function of [`CALLS`], after the system. Refer to the module documentation.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Param {
    /// A node of the kind of the letter: `g`, `d`, `r`, `v`, `e`, or `p`. The argument is [`Arg::Node`] or
    /// [`Arg::Null`]. The letter `d` also accepts a dimension on one geometry, as the runner passes an r node as a d
    /// node
    Node(char),
    /// An application pointer: [`Arg::App`]
    App,
    /// A C `int`: [`Arg::Int`]
    Int,
    /// A `double`: [`Arg::F64`] or [`Arg::Int`]
    Double,
    /// A value of the enum with this name in `spec/enums.json`: [`Arg::Enum`]
    Enum(&'static str),
    /// The length of the list of the next argument. It takes no argument
    Count,
    /// An array of nodes of the kind of the letter: [`Arg::Nodes`]. An empty list gives a null array
    Nodes(char),
    /// An array of application pointers, `void **`: [`Arg::Apps`]. An empty list gives a null array
    Apps,
    /// An array of doubles: [`Arg::Doubles`]. An empty list gives a null array
    Doubles,
    /// One 3×3 transform in row order, `double (*)[3]`: [`Arg::Matrix`]
    Matrix,
    /// An array of pointers to 3×3 transforms, `double (**)[3]`: [`Arg::Matrices`]. An empty list gives a null array
    Matrices,
    /// An array of values of the enum with this name: [`Arg::Enums`]. An empty list gives a null array
    Enums(&'static str),
    /// An output `int` or enum value. It takes no argument
    OutInt,
    /// An output array of this number of doubles. It takes no argument
    OutDoubles(usize),
    /// The length of the list of the previous argument, for a function that gives each list before its count. It takes
    /// no argument
    CountAfter,
    /// One vector of two doubles, `double *`: [`Arg::Doubles`] with two values, or with no value for a null array. A
    /// count does not apply to it
    Vector,
    /// An output array of this number of doubles whose values the log does not give, because the library can write a
    /// value of memory that it did not set (refer to `DCM_help_parameters`). The log gives 1 for each value that the
    /// function writes and 0 for each value that it does not write. It takes no argument
    OutWritten(usize),
}

impl Param {
    /// Return the class of the word of this parameter in the C signature.
    #[must_use]
    pub const fn class(self) -> Class {
        match self {
            Self::Int | Self::Enum(_) | Self::Count | Self::CountAfter => Class::Int,
            Self::Double => Class::Double,
            _ => Class::Pointer,
        }
    }

    /// Return `true` if the parameter takes an argument of the step.
    #[must_use]
    pub const fn takes_argument(self) -> bool {
        !matches!(
            self,
            Self::Count | Self::CountAfter | Self::OutInt | Self::OutDoubles(_) | Self::OutWritten(_)
        )
    }
}

/// The class of the return value of a C function of [`CALLS`].
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Ret {
    /// No value
    Void,
    /// A C `int` or an enum value
    Int,
    /// A C `unsigned int`
    Unsigned,
    /// A `double`
    Double,
    /// A node pointer
    Node,
}

/// One argument of a step `call`, in JSON with one key: for example `{ "node": 3 }`, `{ "f64": 0.5 }`, or `"null"`.
#[derive(Clone, PartialEq, Debug, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Arg {
    /// The null node
    Null,
    /// The node of a scenario id
    Node(u32),
    /// The application pointer of a scenario id
    App(u32),
    /// A C `int`
    Int(i32),
    /// A `double`
    F64(f64),
    /// An enum value: an integer, or the name of a member
    Enum(EnumValue),
    /// The nodes of a list of scenario ids
    Nodes(Vec<u32>),
    /// The application pointers of a list of scenario ids
    Apps(Vec<u32>),
    /// A list of doubles
    Doubles(Vec<f64>),
    /// One 3×3 transform in row order
    Matrix([[f64; 3]; 3]),
    /// A list of 3×3 transforms in row order
    Matrices(Vec<[[f64; 3]; 3]>),
    /// A list of enum values
    Enums(Vec<EnumValue>),
    /// A list of C++ `bool` values, for the senses of the edges of the step `pgm`
    Bools(Vec<bool>),
}

impl Arg {
    /// Return the length of a list argument, or `None` for an argument that is not a list.
    #[must_use]
    pub fn list_length(&self) -> Option<usize> {
        match self {
            Self::Nodes(list) | Self::Apps(list) => Some(list.len()),
            Self::Doubles(list) => Some(list.len()),
            Self::Matrices(list) => Some(list.len()),
            Self::Enums(list) => Some(list.len()),
            Self::Bools(list) => Some(list.len()),
            _ => None,
        }
    }
}

/// One word of a call in the C order: a pointer, a C `int`, or a `double`.
#[derive(Clone, Copy, Debug)]
pub enum Word {
    /// A pointer
    P(*mut c_void),
    /// A C `int`
    I(c_int),
    /// A `double`
    D(f64),
}

impl Word {
    /// Return the pointer of a word of the class [`Class::Pointer`].
    const fn p(self) -> Option<*mut c_void> {
        match self {
            Self::P(pointer) => Some(pointer),
            _ => None,
        }
    }

    /// Return the integer of a word of the class [`Class::Int`].
    const fn i(self) -> Option<c_int> {
        match self {
            Self::I(value) => Some(value),
            _ => None,
        }
    }

    /// Return the double of a word of the class [`Class::Double`].
    const fn d(self) -> Option<f64> {
        match self {
            Self::D(value) => Some(value),
            _ => None,
        }
    }
}

/// The return value of a call.
#[derive(Clone, Copy, Debug)]
pub enum Returned {
    /// No value
    Void,
    /// An integer, an enum value, or an unsigned integer
    Int(i64),
    /// A `double`
    Double(f64),
    /// A node pointer
    Pointer(*mut c_void),
}

/// A C function of a library with no type. [`CallSpec`] gives it its typed signature.
pub type RawFn = unsafe extern "C" fn();

/// The typed call of one row of [`CALLS`]: the function, the system, and the words after the system. `None` if the
/// words do not agree with the classes of the row.
type Invoke = unsafe fn(RawFn, *mut ffi::dimension_system, &[Word]) -> Option<Returned>;

/// One C function of [`CALLS`].
#[derive(Clone, Copy, Debug)]
pub struct CallSpec {
    /// The C name, for example `DCM_enquire_transform`
    pub name: &'static str,
    /// The parameters after the system, in the C order
    pub params: &'static [Param],
    /// The class of each word of the typed signature after the system, as the row declares it
    pub classes: &'static [Class],
    /// The return value
    pub ret: Ret,
    /// The typed call
    invoke: Invoke,
}

/// The type of the word of a class in a typed signature.
macro_rules! word_type {
    (p) => { *mut c_void };
    (i) => { c_int };
    (d) => { f64 };
}

/// The [`Class`] of a class token.
macro_rules! class_of {
    (p) => {
        Class::Pointer
    };
    (i) => {
        Class::Int
    };
    (d) => {
        Class::Double
    };
}

/// The type of a return value of a typed signature.
macro_rules! return_type {
    (Void) => { () };
    (Int) => { c_int };
    (Unsigned) => { u32 };
    (Double) => { f64 };
    (Node) => { *mut c_void };
}

/// The [`Returned`] value of a typed call.
macro_rules! returned {
    (Void, $value:expr) => {{
        let () = $value;
        Returned::Void
    }};
    (Int, $value:expr) => {
        Returned::Int(i64::from($value))
    };
    (Unsigned, $value:expr) => {
        Returned::Int(i64::from($value))
    };
    (Double, $value:expr) => {
        Returned::Double($value)
    };
    (Node, $value:expr) => {
        Returned::Pointer($value)
    };
}

/// Define [`CALLS`] and the typed call of each row from a list of C names, parameters with the classes of their words,
/// and return classes.
macro_rules! calls {
    ($($(#[$doc:meta])* $name:ident($($arg:ident: $class:ident = $param:expr),* $(,)?) -> $ret:ident;)*) => {
        /// The typed calls of the rows of [`CALLS`], by C name.
        #[allow(non_snake_case)]
        mod typed {
            use super::*;
            $(
                $(#[$doc])*
                ///
                /// # Safety
                ///
                /// `function` must be the C function of this name, and each word must be a correct argument of it.
                pub(super) unsafe fn $name(
                    function: RawFn,
                    ds: *mut ffi::dimension_system,
                    words: &[Word],
                ) -> Option<Returned> {
                    let [$($arg),*] = words else {
                        return None;
                    };
                    $(let $arg = $arg.$class()?;)*
                    // SAFETY: the caller gives the C function of this name. The signature is the signature of the
                    // function in `spec/capi.json`: the unit test of the table compares the classes.
                    let typed = unsafe {
                        std::mem::transmute::<
                            RawFn,
                            unsafe extern "C" fn(*mut ffi::dimension_system $(, word_type!($class))*) -> return_type!($ret),
                        >(function)
                    };
                    // SAFETY: the caller gives correct arguments.
                    Some(returned!($ret, unsafe { typed(ds $(, $arg)*) }))
                }
            )*
        }

        /// The C functions that a step `call` can call, with their parameters. Refer to the module documentation.
        pub const CALLS: &[CallSpec] = &[$(
            CallSpec {
                name: stringify!($name),
                params: &[$($param),*],
                classes: &[$(class_of!($class)),*],
                ret: Ret::$ret,
                invoke: typed::$name,
            },
        )*];
    };
}

use Param::{Double, Enum, Node as N, OutDoubles, OutInt};

calls! {
    /// `DCM_enquire_transform(ds, g, mat, v1, v2, v3)` (0x39a930): the transform of the geometry in the last
    /// evaluation, and three values (`DCM2_idimension_system::transform`, 0x631560, writes one value to each)
    DCM_enquire_transform(g: p = N('g'), matrix: p = OutDoubles(9), v1: p = OutDoubles(1), v2: p = OutDoubles(1),
        v3: p = OutDoubles(1)) -> Int;
    /// `DCM_enquire_transform2(ds, g, mat, v1, v2, v3, v4)`: as `DCM_enquire_transform`, with a fourth value
    DCM_enquire_transform2(g: p = N('g'), matrix: p = OutDoubles(9), v1: p = OutDoubles(1), v2: p = OutDoubles(1),
        v3: p = OutDoubles(1), v4: p = OutDoubles(1)) -> Int;
    /// `DCM_enquire_transform_from_initial(ds, g, mat, v1, v2, v3)`: the transform from the initial position
    DCM_enquire_transform_from_initial(g: p = N('g'), matrix: p = OutDoubles(9), v1: p = OutDoubles(1),
        v2: p = OutDoubles(1), v3: p = OutDoubles(1)) -> Int;
    /// `DCM_enquire_transform_from_initial2(ds, g, mat, v1, v2, v3, v4)`: as
    /// `DCM_enquire_transform_from_initial`, with a fourth value
    DCM_enquire_transform_from_initial2(g: p = N('g'), matrix: p = OutDoubles(9), v1: p = OutDoubles(1),
        v2: p = OutDoubles(1), v3: p = OutDoubles(1), v4: p = OutDoubles(1)) -> Int;
    /// `DCM_underdefined_dof(ds, g, &n1, &n2, &n3, &n4, &type1, values1, &type2, values2)`: the freedoms of an
    /// under-defined geometry, and two `DCM_dof_info_type` values with a point or a direction each
    DCM_underdefined_dof(g: p = N('g'), n1: p = OutInt, n2: p = OutInt, n3: p = OutInt, n4: p = OutInt,
        type1: p = OutInt, values1: p = OutDoubles(2), type2: p = OutInt, values2: p = OutDoubles(2)) -> Int;
    /// `DCM_pattern_value(ds, g)` (0x39aa00): the value of a linear or a circular pattern
    DCM_pattern_value(g: p = N('g')) -> Double;
    /// `DCM_pattern_2d_value(ds, g, &v1, &v2)`: the two values of a 2D pattern
    DCM_pattern_2d_value(g: p = N('g'), v1: p = OutDoubles(1), v2: p = OutDoubles(1)) -> Void;
    /// `DCM_query_copy_transform(ds, g, mat)` (0x39a9e0): the transform of a copy node
    DCM_query_copy_transform(g: p = N('g'), matrix: p = OutDoubles(9)) -> Int;
    /// `DCM_help_point(ds, g, d, point)`: the help point of the dimension on the geometry
    DCM_help_point(g: p = N('g'), d: p = N('d'), point: p = OutDoubles(2)) -> Void;
    /// `DCM_equal_distance_help_point(ds, g1, g2, d, point)`: the help point of an equal distance on two geometries
    DCM_equal_distance_help_point(g1: p = N('g'), g2: p = N('g'), d: p = N('d'), point: p = OutDoubles(2)) -> Void;
    /// `DCM_equal_distance_help_parameter(ds, g1, g2, d, &value)`: the help parameter of an equal distance
    DCM_equal_distance_help_parameter(g1: p = N('g'), g2: p = N('g'), d: p = N('d'), value: p = OutDoubles(1))
        -> Int;
    /// `DCM_check_type(ds, type, g1, g2, g3, g4)`: can a dimension of the type go on the geometries (a
    /// `DCM_check_result`). A null node is a missing geometry
    DCM_check_type(d_type: i = Enum("DCM_d_type"), g1: p = N('g'), g2: p = N('g'), g3: p = N('g'), g4: p = N('g'))
        -> Int;
    /// `DCM_check_dimension(ds, app, g1, g2, g3, g4)`: as `DCM_check_type`, for the dimension of an application
    /// pointer, which the callbacks of the dimension describe
    DCM_check_dimension(app: p = Param::App, g1: p = N('g'), g2: p = N('g'), g3: p = N('g'), g4: p = N('g')) -> Int;
    /// `DCM_deduce_constraints0(ds, linear, angular, type)`: the number of constraints of the type that the model
    /// deduces with the two tolerances
    DCM_deduce_constraints0(linear: d = Double, angular: d = Double, d_type: i = Enum("DCM_d_type")) -> Int;
    /// `DCM_deduce_constraints1(ds, linear, angular, type, g)`: as `DCM_deduce_constraints0`, on one geometry
    DCM_deduce_constraints1(linear: d = Double, angular: d = Double, d_type: i = Enum("DCM_d_type"), g: p = N('g'))
        -> Int;
    /// `DCM_deduce_constraints2(ds, linear, angular, type, g1, g2)`: on two geometries
    DCM_deduce_constraints2(linear: d = Double, angular: d = Double, d_type: i = Enum("DCM_d_type"), g1: p = N('g'),
        g2: p = N('g')) -> Int;
    /// `DCM_deduce_constraints3(ds, linear, angular, type, g1, g2, g3)`: on three geometries
    DCM_deduce_constraints3(linear: d = Double, angular: d = Double, d_type: i = Enum("DCM_d_type"), g1: p = N('g'),
        g2: p = N('g'), g3: p = N('g')) -> Int;
    /// `DCM_deduce_constraints4(ds, linear, angular, type, g1, g2, g3, g4)`: on four geometries
    DCM_deduce_constraints4(linear: d = Double, angular: d = Double, d_type: i = Enum("DCM_d_type"), g1: p = N('g'),
        g2: p = N('g'), g3: p = N('g'), g4: p = N('g')) -> Int;
    /// `DCM_autoconstrain(ds, linear, angular, mask, gns1, n1, ..., gns6, n6)`: the auto-constrain of six lists of
    /// geometries with two tolerances (a `DCM_autocon_result`). Each count comes after its list: the journal writer of
    /// `dimension_system::autoconstrain` (0x3b4360) writes the mask, then each list and its count, and
    /// `DCM2_idimension_system::autoconstrain` (0x2a22d0) keeps each list with the count after it. The bits 1 thru 512
    /// of the mask select the types of the table at 0xb883a0: `IDENTICAL`, `SYMMETRIC`, `COINCIDENT`, `CONCENTRIC`,
    /// `PARALLEL`, `PERPENDICULAR`, `TANGENT`, `EQUAL_RADIUS`, `NORMAL`, and `EQUAL_DISTANCE`. The function tries each
    /// selected type that the geometries of the first list can have. `SYMMETRIC` needs a fourth list, and
    /// `EQUAL_DISTANCE` a sixth list
    DCM_autoconstrain(linear: d = Double, angular: d = Double, mask: i = Param::Int, gns1: p = Param::Nodes('g'),
        n1: i = Param::CountAfter, gns2: p = Param::Nodes('g'), n2: i = Param::CountAfter, gns3: p = Param::Nodes('g'),
        n3: i = Param::CountAfter, gns4: p = Param::Nodes('g'), n4: i = Param::CountAfter, gns5: p = Param::Nodes('g'),
        n5: i = Param::CountAfter, gns6: p = Param::Nodes('g'), n6: i = Param::CountAfter) -> Int;
    /// `DCM_autodimension(ds)`: the autodimensioning of the model (a `DCM_autodim_status`). With no mask of
    /// `DCM_add_autodimension_mask`, the result is `DCM_AUTODIM_NOT_EVALUATED` with no callback (measured)
    DCM_autodimension() -> Int;
    /// `DCM_add_autodimension_mask(ds, g_type1, g_type2, d_type, option, n, gns1, gns2, values, gn)`: add a mask that
    /// tells the auto-dimension which dimensions to propose. The journal writer of
    /// `dimension_system::add_autodimension_mask` (0x3b33d0) writes the `n` entries of each list, two values of
    /// `values` (`vector2`), and the g node
    DCM_add_autodimension_mask(g_type1: i = Enum("DCM_autodim_g_type"), g_type2: i = Enum("DCM_autodim_g_type"),
        d_type: i = Enum("DCM_autodim_d_type"), option: i = Enum("DCM_autodim_mask_option"), n: i = Param::Count,
        gns1: p = Param::Nodes('g'), gns2: p = Param::Nodes('g'), values: p = Param::Vector, gn: p = N('g')) -> Void;
    /// `DCM_change_chirality(ds, d, g)` (`change_chirality(d, g, NULL)`): change the side of the dimension on the
    /// geometry (a `DCM_chirality_status`)
    DCM_change_chirality(d: p = N('d'), g: p = N('g')) -> Int;
    /// `DCM_change_chirality_ex(ds, d, g1, g2)`: as `DCM_change_chirality`, with a second geometry
    DCM_change_chirality_ex(d: p = N('d'), g1: p = N('g'), g2: p = N('g')) -> Int;
    /// `DCM_move_and_evaluate(ds, n, gns, mats, values1, values2, mode)`: move the geometries with the transforms, then
    /// solve (a `DCM_m_and_e_outcome`). The two value arrays have one value for each geometry
    DCM_move_and_evaluate(n: i = Param::Count, gns: p = Param::Nodes('g'), mats: p = Param::Matrices,
        values1: p = Param::Doubles, values2: p = Param::Doubles, mode: i = Enum("DCM_solving_mode")) -> Int;
    /// `DCM_evaluate_mode(ds, n, gns, mode)`: `evaluate(n, gns, mode)` (a `DCM_evaluation_type`)
    DCM_evaluate_mode(n: i = Param::Count, gns: p = Param::Nodes('g'), mode: i = Enum("DCM_solving_mode")) -> Int;
    /// `DCM_evaluate_sr(ds, n, gns)`: `evaluate(n, gns, DCM_STANDARD_SOLVE)`
    DCM_evaluate_sr(n: i = Param::Count, gns: p = Param::Nodes('g')) -> Int;
    /// `DCM_re_evaluate_mode(ds, n1, gns, n2, mode)`: `re_evaluate(n1, gns, n2, mode)`
    DCM_re_evaluate_mode(n1: i = Param::Count, gns: p = Param::Nodes('g'), n2: i = Param::Int,
        mode: i = Enum("DCM_solving_mode")) -> Int;
    /// `DCM_re_evaluate_sr(ds, n1, gns, n2)`: `re_evaluate(n1, gns, n2, DCM_STANDARD_SOLVE)`
    DCM_re_evaluate_sr(n1: i = Param::Count, gns: p = Param::Nodes('g'), n2: i = Param::Int) -> Int;
    /// `DCM_next_re_evaluate_type_mode(ds, n, gns, mode)`: the type of the next incremental evaluation
    DCM_next_re_evaluate_type_mode(n: i = Param::Count, gns: p = Param::Nodes('g'),
        mode: i = Enum("DCM_solving_mode")) -> Int;
    /// `DCM_old_re_evaluate(ds, n)`: the incremental evaluation of the previous interface
    DCM_old_re_evaluate(n: i = Param::Int) -> Int;
    /// `DCM_old_re_evaluate_mode(ds, n1, gns, n2, mode)`
    DCM_old_re_evaluate_mode(n1: i = Param::Count, gns: p = Param::Nodes('g'), n2: i = Param::Int,
        mode: i = Enum("DCM_solving_mode")) -> Int;
    /// `DCM_old_re_evaluate_sr(ds, n1, gns, n2)`
    DCM_old_re_evaluate_sr(n1: i = Param::Count, gns: p = Param::Nodes('g'), n2: i = Param::Int) -> Int;
    /// `DCM_evaluate_partitions(ds, n1, partitions, n2, gns, mode)`: the evaluation of the partitions of the listed
    /// nodes. The C type of the partition list is `void **`, but `get_active_partitions` (0x6892f0) reads each entry as
    /// a node (`DCM2_node *`) and asks it for its partition. Thus the list holds g nodes
    DCM_evaluate_partitions(n1: i = Param::Count, partitions: p = Param::Nodes('g'), n2: i = Param::Count,
        gns: p = Param::Nodes('g'), mode: i = Enum("DCM_solving_mode")) -> Int;
    /// `DCM_re_evaluate_partitions(ds, n1, partitions, n2, gns, n3, mode)`: the partition list as for
    /// `DCM_evaluate_partitions`
    DCM_re_evaluate_partitions(n1: i = Param::Count, partitions: p = Param::Nodes('g'), n2: i = Param::Count,
        gns: p = Param::Nodes('g'), n3: i = Param::Int, mode: i = Enum("DCM_solving_mode")) -> Int;
    /// `DCM_undo_evaluation_partitions(ds, n, partitions, mode)`: the partition list as for `DCM_evaluate_partitions`
    DCM_undo_evaluation_partitions(n: i = Param::Count, partitions: p = Param::Nodes('g'),
        mode: i = Enum("DCM_undo_mode")) -> Void;
    /// `DCM_dynamic_evaluate_partitionsg(ds, n1, partitions, n2, gns, mats, values, transformations, &result, option,
    /// mode)` (0x39ada0): `DCM_dynamic_evaluateg` on the partitions of the listed nodes (the partition list as for
    /// `DCM_evaluate_partitions`)
    DCM_dynamic_evaluate_partitionsg(n1: i = Param::Count, partitions: p = Param::Nodes('g'), n2: i = Param::Count,
        gns: p = Param::Nodes('g'), mats: p = Param::Matrices, values: p = Param::Doubles,
        transformations: p = Param::Enums("DCM_dragging_transformation"), result: p = OutInt,
        option: i = Enum("DCM_dragging_option"), mode: i = Enum("DCM_solving_mode")) -> Int;
    /// `DCM_old_transform_and_evaluate(ds, n, gns, mat, values, option, &result)` (0x39ad20): the drag of the previous
    /// interface with one transform for all geometries, in the mode `DCM_MINIMUM_MOVE_SOLVE`
    DCM_old_transform_and_evaluate(n: i = Param::Count, gns: p = Param::Nodes('g'), mat: p = Param::Matrix,
        values: p = Param::Doubles, option: i = Enum("DCM_dragging_option"), result: p = OutInt) -> Int;
    /// `DCM_old_transform_and_evaluate_mode(ds, n, gns, mat, values, option, &result, mode)` (0x39ad40)
    DCM_old_transform_and_evaluate_mode(n: i = Param::Count, gns: p = Param::Nodes('g'), mat: p = Param::Matrix,
        values: p = Param::Doubles, option: i = Enum("DCM_dragging_option"), result: p = OutInt,
        mode: i = Enum("DCM_solving_mode")) -> Int;
    /// `DCM_old_transform_and_evaluate2(ds, n, gns, mats, values, option, &result)` (0x39ad50): one transform for each
    /// geometry, in the mode `DCM_MINIMUM_MOVE_SOLVE`
    DCM_old_transform_and_evaluate2(n: i = Param::Count, gns: p = Param::Nodes('g'), mats: p = Param::Matrices,
        values: p = Param::Doubles, option: i = Enum("DCM_dragging_option"), result: p = OutInt) -> Int;
    /// `DCM_old_transform_and_eval2_mode(ds, n, gns, mats, values, option, &result, mode)` (0x39ad70)
    DCM_old_transform_and_eval2_mode(n: i = Param::Count, gns: p = Param::Nodes('g'), mats: p = Param::Matrices,
        values: p = Param::Doubles, option: i = Enum("DCM_dragging_option"), result: p = OutInt,
        mode: i = Enum("DCM_solving_mode")) -> Int;
    /// `DCM_old_transform_and_evaluate3(ds, n, gns, mats, values, transformations, option, &result, mode)` (0x39ad80)
    DCM_old_transform_and_evaluate3(n: i = Param::Count, gns: p = Param::Nodes('g'), mats: p = Param::Matrices,
        values: p = Param::Doubles, transformations: p = Param::Enums("DCM_dragging_transformation"),
        option: i = Enum("DCM_dragging_option"), result: p = OutInt, mode: i = Enum("DCM_solving_mode")) -> Int;
    /// `DCM_set_non_algebraic(ds, n)` (0x39ad10): `set_option2(10030, n != 0)` with no result
    DCM_set_non_algebraic(n: i = Param::Int) -> Void;
    /// `DCM_transform_spline(ds, g, mat)`: apply a transform to a spline (a `DCM_bs_status`)
    DCM_transform_spline(g: p = N('g'), matrix: p = Param::Matrix) -> Int;
    /// `DCM_update_extensions(ds, g)`
    DCM_update_extensions(g: p = N('g')) -> Unsigned;
    /// `DCM_move_to_set(ds, g, set)` (0x39a8c0): put the geometry `g` into the set `set` (the geometry types 7 thru 10)
    DCM_move_to_set(g: p = N('g'), set: p = N('g')) -> Int;
    /// `DCM_changed_g(ds, g, longevity)` (0x39ac60): mark the geometry as changed. The next solve reads its data
    /// again. A `DCM_changed_longevity` other than 0 and 1 is an internal state, thus do not give it
    DCM_changed_g(g: p = N('g'), longevity: i = Enum("DCM_changed_longevity")) -> Void;
    /// `DCM_changed_d(ds, d, longevity)` (0x39ac70): as `DCM_changed_g`, for a d node
    DCM_changed_d(d: p = N('d'), longevity: i = Enum("DCM_changed_longevity")) -> Void;
    /// `DCM_changed_r(ds, r, longevity)` (0x39ac80): as `DCM_changed_g`, for an r node
    DCM_changed_r(r: p = N('r'), longevity: i = Enum("DCM_changed_longevity")) -> Void;
    /// `DCM_changed_e(ds, e, longevity)` (0x39ac90): as `DCM_changed_g`, for an e node
    DCM_changed_e(e: p = N('e'), longevity: i = Enum("DCM_changed_longevity")) -> Void;
    /// `DCM_check_directed(ds, g1, g2, direction)` (0x39a900): can a distance with the fixed direction go on the two
    /// geometries (a `DCM_check_result`). The direction is an input of two values, or null for a distance with no
    /// direction. Do not give the zero vector
    DCM_check_directed(g1: p = N('g'), g2: p = N('g'), direction: p = Param::Vector) -> Int;
    /// `DCM_conic_evaluator(ds, g, t, n, values)` (0x39a790): the point and the first n derivatives of a conic at the
    /// parameter t, 2 (n + 1) values (a `DCM_conic_status`). Give n from 0 to 3: the output has room for 8 values
    DCM_conic_evaluator(g: p = N('g'), t: d = Double, n: i = Param::Int, values: p = OutDoubles(8)) -> Int;
    /// `DCM_transform_conic(ds, g, mat)` (0x39a780): move a conic with the rotation and the translation of the transform
    /// (a `DCM_conic_status`)
    DCM_transform_conic(g: p = N('g'), matrix: p = Param::Matrix) -> Int;
    /// `DCM_spline_parameter_limits(ds, g, &low, &high)` (0x39a720): the limits of the parameter of a spline (a
    /// `DCM_bs_status`)
    DCM_spline_parameter_limits(g: p = N('g'), low: p = OutDoubles(1), high: p = OutDoubles(1)) -> Int;
    /// `DCM_spline_discontinuities(ds, g, n, &count, values)` (0x39a740): the parameters of the discontinuities of the
    /// derivative n of a spline, 1 ≤ n ≤ degree (a `DCM_bs_status`; the other values give `DCM_BS_STATUS_BAD_DATA`). The
    /// output has room for [`DISCONTINUITY_BUFFER`] values: `cp_n + degree + 1` of the splines of the generator
    DCM_spline_discontinuities(g: p = N('g'), n: i = Param::Int, count: p = OutInt,
        values: p = OutDoubles(DISCONTINUITY_BUFFER)) -> Int;
    /// `DCM_query_offset_distance(ds, g, &side)` (0x39a9d0): the distance and the `DCM_offset_side` of an offset curve.
    /// A null node crashes the original. A different geometry gives 0 and the side −1
    DCM_query_offset_distance(g: p = N('g'), side: p = OutInt) -> Double;
    /// `DCM_autodimension2(ds, options)` (0x39b2b0): `DCM_autodimension` with a `DCM_autodim_options` of two C `int`
    /// values: the `DCM_autodim_version` and the `DCM_autodim_block_singular`. The list gives the two values in this
    /// sequence
    DCM_autodimension2(options: p = Param::Enums("DCM_autodim_version")) -> Int;
    /// `DCM_add_e_value(ds, k)` (0x39a840): a linear equation with the constant k and no application pointer. The
    /// library calls no callback of it. The runner does not keep the node
    DCM_add_e_value(constant: d = Double) -> Node;
    /// `DCM_add_e_pointer_value(ds, app, k)` (0x39a850): an equation with the constant k. The library asks
    /// `equation_type` of the application pointer, thus give the pointer of an equation of the scenario with a linear
    /// type. The runner does not keep the node
    DCM_add_e_pointer_value(app: p = Param::App, constant: d = Double) -> Node;
    /// `DCM_add_v_to_e_value(ds, c, e, v)` (0x39a870): add the variable to the equation with the coefficient c and no
    /// application pointer. The result is 1, or 0 for a variable that is in the equation
    DCM_add_v_to_e_value(coefficient: d = Double, e: p = N('e'), v: p = N('v')) -> Int;
    /// `DCM_help_parameters(ds, d, values)` (0x39ab10): the two help parameters of a dimension. For a dimension with
    /// one help parameter, `DCM2_d_node::enquire_help_parameters` (0x4076f0) writes a field of the dimension data that
    /// the dimension does not set: two runs gave a different value of the heap. Thus the log gives only which values
    /// the function writes. The step `help_parameters` gives the values
    DCM_help_parameters(d: p = N('d'), values: p = Param::OutWritten(2)) -> Int;
    /// `DCM_add_dv(ds, app, g, v)` (0x39a7b0): a dimension between a geometry and a variable. The original accepts only
    /// `DCM_DEPENDENCE` and `DCM_SIMPLE_DEPENDENCE` on a parametric curve or a spline, and gives null for each other
    /// case. The runner does not keep the node
    DCM_add_dv(app: p = Param::App, g: p = N('g'), v: p = N('v')) -> Node;
}

/// The rows of [`CALLS`] that call a frustum function with no default, which the recording application of
/// [`crate::frustum`] does not have. Without that function, the original stops the process at the call.
///
/// The test host has the fields of auto-constrain, auto-dimension, and deduce (tasks CB.A1 to CB.A12). A scenario
/// registers them in its `callbacks`, and [`validate_callbacks`] makes sure that it does.
pub const MISSING_CALLBACKS: &[(&str, &str)] = &[];

/// The fields with no default of auto-constrain: `DCM2_autocon_output_equiv_class` (0x298ee0) calls `automatic_class`,
/// and `DCM2_dimension::output_auto_constraint` (0x380d40, 0x387bf0) calls the other two.
const AUTOCON_OUTPUTS: &[&str] = &["automatic_class", "automatic_constraint", "automatic_constraint3"];

/// The fields with no default of auto-dimension: `DCM2_dimension::output_auto_dimension` (0x380ba0) and the directed
/// form (0x381720).
const AUTODIM_OUTPUTS: &[&str] = &["automatic_dimension", "automatic_dir_dimension"];

/// The fields with no default of deduce: `DCM2_deduce::output_equivalence_classes` (0x34d660) and
/// `DCM2_deduce::output_deduced_constraint` (0x34d970).
const DEDUCE_OUTPUTS: &[&str] = &["deduced_class", "deduced_constraint", "deduced_constraint4"];

/// The rows of [`CALLS`] that can call a frustum function with no default, and these functions. A scenario with a
/// step `call` of such a row must register each of the functions, because the original stops the process at a call of
/// a function with no registration (notes, section 12.3). Measured on the original with a model of points and a line:
/// each row calls one of its functions at its first call.
pub const NEEDED_CALLBACKS: &[(&str, &[&str])] = &[
    ("DCM_autoconstrain", AUTOCON_OUTPUTS),
    ("DCM_autodimension", AUTODIM_OUTPUTS),
    ("DCM_deduce_constraints0", DEDUCE_OUTPUTS),
    ("DCM_deduce_constraints1", DEDUCE_OUTPUTS),
    ("DCM_deduce_constraints2", DEDUCE_OUTPUTS),
    ("DCM_deduce_constraints3", DEDUCE_OUTPUTS),
    ("DCM_deduce_constraints4", DEDUCE_OUTPUTS),
];

/// Make sure that a scenario with a step `call` of `function` registers each frustum function of [`NEEDED_CALLBACKS`]
/// for it. `registers(name)` tells if the scenario registers the field `name`. O(n) in the rows.
///
/// # Errors
///
/// If the scenario does not register a function of the row. The error names the functions to add to `callbacks`.
pub fn validate_callbacks(function: &str, registers: impl Fn(&str) -> bool) -> Result<(), Error> {
    let Some((_, needed)) = NEEDED_CALLBACKS.iter().find(|(name, _)| *name == function) else {
        return Ok(());
    };
    let missing: Vec<&str> = needed.iter().copied().filter(|name| !registers(name)).collect();
    if missing.is_empty() {
        return Ok(());
    }
    Err(Error::new(format!(
        "the step call of {function} needs the frustum functions {missing:?}, which have no default: the original \
         stops the process at a call of one of them. Add them to the \"callbacks\" of the scenario"
    )))
}

/// Return the frustum function with no default that a call of `function` needs and that [`crate::frustum`] does not
/// have, or `None`. Refer to [`MISSING_CALLBACKS`]. O(n) in the list.
#[must_use]
pub fn missing_callback(function: &str) -> Option<&'static str> {
    MISSING_CALLBACKS
        .iter()
        .find(|(name, _)| *name == function)
        .map(|(_, callback)| *callback)
}

/// Return the row of [`CALLS`] with the C name `name`. O(n) in the rows.
#[must_use]
pub fn find(name: &str) -> Option<&'static CallSpec> {
    CALLS.iter().find(|spec| spec.name == name)
}

/// The kinds of the nodes of the model that a node parameter with the letter `letter` accepts.
fn accepts(letter: char, node: &Node) -> bool {
    match node {
        Node::Geometry(_) | Node::Pattern(_) => letter == 'g',
        Node::Dimension(_) => matches!(letter, 'd' | 'r'),
        Node::Variable(_) => letter == 'v',
        Node::Parameter(_) => letter == 'p',
        Node::Equation(_) => letter == 'e',
        Node::Term(_) => false,
    }
}

/// Make sure that a step `call` names a row of [`CALLS`], and that its arguments agree with the parameters of the
/// row: one argument of the correct type for each input, and each node id of the correct kind in the model. O(n) in
/// the arguments and the ids.
///
/// # Errors
///
/// If the function is not in the table, or an argument does not agree with its parameter.
pub fn validate(function: &str, args: &[Arg], model: &Model) -> Result<(), Error> {
    let spec = find(function).ok_or_else(|| {
        Error::new(format!(
            "the step call names {function}, which is not in dcm_oracle::calls::CALLS. Add a row for it, or use a \
             different function"
        ))
    })?;
    if let Some(callback) = missing_callback(function) {
        return Err(Error::new(format!(
            "the step call of {function} cannot run: the original calls the frustum function {callback}, which has no \
             default and no C callback in dcm_oracle::frustum. Add the callback first"
        )));
    }
    let inputs: Vec<Param> = spec
        .params
        .iter()
        .copied()
        .filter(|param| param.takes_argument())
        .collect();
    if inputs.len() != args.len() {
        return Err(Error::new(format!(
            "the step call of {function} has {} arguments, but the function takes {}: {inputs:?}",
            args.len(),
            inputs.len()
        )));
    }
    let node = |id: u32, letter: char| -> Result<(), Error> {
        match model.node(id) {
            Some(node) if accepts(letter, node) => Ok(()),
            Some(_) => Err(Error::new(format!(
                "the step call of {function} gives the node {id}, which is not a node of the kind {letter}"
            ))),
            None => Err(Error::new(format!(
                "the step call of {function} refers to {id}, but the scenario has no node {id}"
            ))),
        }
    };
    for (index, (param, arg)) in inputs.iter().zip(args).enumerate() {
        let agrees = match (param, arg) {
            (Param::Node(_), Arg::Null) | (Param::Int, Arg::Int(_)) | (Param::Double, Arg::F64(_) | Arg::Int(_)) => {
                true
            }
            (Param::Node(letter), Arg::Node(id)) => node(*id, *letter).map(|()| true)?,
            (Param::App, Arg::App(id)) => model.node(*id).is_some() || *id == 0,
            (Param::Enum(name), Arg::Enum(value)) => value.resolve_int(name).map(|_| true)?,
            (Param::Nodes(letter), Arg::Nodes(ids)) => {
                ids.iter().try_for_each(|id| node(*id, *letter))?;
                true
            }
            (Param::Enums(name), Arg::Enums(values)) => {
                values
                    .iter()
                    .try_for_each(|value| value.resolve_int(name).map(|_| ()))?;
                true
            }
            (Param::Apps, Arg::Apps(ids)) => ids.iter().all(|id| model.node(*id).is_some()),
            (Param::Doubles, Arg::Doubles(_))
            | (Param::Matrix, Arg::Matrix(_))
            | (Param::Matrices, Arg::Matrices(_)) => true,
            (Param::Vector, Arg::Doubles(values)) => matches!(values.len(), 0 | 2),
            _ => false,
        };
        if !agrees {
            return Err(Error::new(format!(
                "the argument {index} of the step call of {function} is {arg:?}, but the parameter is {param:?}"
            )));
        }
    }
    validate_lengths(spec, args)
}

/// Make sure that each count of the row `spec` is before a list, that each count after its list ([`Param::CountAfter`])
/// is after a list, and that each other list with no count before it has the length of the list of the last count: the
/// function reads that number of entries from it. O(n) in the parameters.
fn validate_lengths(spec: &CallSpec, args: &[Arg]) -> Result<(), Error> {
    let mut args = args.iter();
    let mut counted: Option<usize> = None;
    let mut after_count = false;
    let mut after_list = false;
    for (index, param) in spec.params.iter().enumerate() {
        if *param == Param::Count {
            after_count = true;
            continue;
        }
        if *param == Param::CountAfter {
            if !after_list || after_count {
                return Err(Error::new(format!(
                    "the row of {} in CALLS has a count after its list that is not after a list. Correct the row",
                    spec.name
                )));
            }
            after_list = false;
            continue;
        }
        let taken = param.takes_argument().then(|| args.next()).flatten();
        let Some(arg) = taken.filter(|_| *param != Param::Vector) else {
            if after_count {
                return Err(Error::new(format!(
                    "the row of {} in CALLS has a count that is not before a list. Correct the row",
                    spec.name
                )));
            }
            after_list = false;
            continue;
        };
        after_list = arg.list_length().is_some();
        if after_list && spec.params.get(index + 1) == Some(&Param::CountAfter) {
            // The count after the list is the length of this list.
            after_count = false;
            continue;
        }
        match (arg.list_length(), after_count) {
            (Some(length), true) => counted = Some(length),
            (Some(length), false) if counted.is_some_and(|count| count != length) => {
                return Err(Error::new(format!(
                    "the step call of {} gives a list of {length} entries for {param:?}, but the count is {}. Give \
                     each list of the count the same length",
                    spec.name,
                    counted.unwrap_or_default()
                )));
            }
            (None, true) => {
                return Err(Error::new(format!(
                    "the row of {} in CALLS has a count that is not before a list. Correct the row",
                    spec.name
                )));
            }
            _ => {}
        }
        after_count = false;
    }
    if after_count {
        return Err(Error::new(format!(
            "the row of {} in CALLS ends with a count. Correct the row",
            spec.name
        )));
    }
    Ok(())
}

/// The C functions of the steps of the API profile that have no row in [`CALLS`], because a struct or a second system
/// is in their arguments (refer to `runner/api_steps.rs`). [`CallAddresses::load`] finds them with the rows.
pub const STEP_FUNCTIONS: &[&str] = &[
    "DCM_autoconstrain2",
    "DCM_enquire_spline",
    "DCM_enquire_conic",
    "DCM_dimension_system",
    "DCM_dimension_system2",
    "DCM_dimension_system4",
    "DCM_register_thread",
    "DCM_unregister_thread",
    "DCM_enquire_frustum_functions",
    "DCM_register_maths_frustum_functions",
    "DCM_enquire_maths_frustum_functions",
    "DCM_journal",
    "DCM_journal2",
    "DCM_journal_by_ptr",
    "DCM_debug_xmit",
    "DCM_debug_xmit_opts",
];

/// The addresses of the functions of [`CALLS`] in one library, by C name.
#[derive(Clone, Debug, Default)]
pub struct CallAddresses(HashMap<&'static str, RawFn>);

impl CallAddresses {
    /// Find each function of [`CALLS`] and of [`STEP_FUNCTIONS`] in `library` by its C name, and each C++ function of
    /// the steps `backdoor` and `cpp_object` by its mangled name. A function that the library does not export is not in
    /// the table. O(n) in the rows.
    #[must_use]
    pub fn load(library: &Library) -> Self {
        use crate::runner::backdoors::{BACKDOORS, CLASSES};
        let mangled = BACKDOORS
            .iter()
            .map(|(symbol, ..)| *symbol)
            .chain(CLASSES.iter().flat_map(|(_, symbols)| symbols.iter().copied()))
            .filter_map(|symbol| symbol.to_str().ok());
        Self(
            CALLS
                .iter()
                .map(|spec| spec.name)
                .chain(STEP_FUNCTIONS.iter().copied())
                .chain(mangled)
                .filter_map(|name| {
                    let symbol = CString::new(name).ok()?;
                    let address = library.symbol(&symbol).ok()?;
                    // SAFETY: the address is an exported function of the library. The typed call of the row, or the
                    // step of `runner/api_steps.rs`, gives it its signature before a call.
                    Some((name, unsafe {
                        std::mem::transmute::<*mut c_void, RawFn>(address.as_ptr())
                    }))
                })
                .collect(),
        )
    }

    /// Replace the address of the function `name` with `function`, for a table of C++ methods. O(1).
    pub fn replace(&mut self, name: &'static str, function: RawFn) {
        self.0.insert(name, function);
    }

    /// Return the address of the function `name`, if the library exports it.
    #[must_use]
    pub fn get(&self, name: &str) -> Option<RawFn> {
        self.0.get(name).copied()
    }
}

/// The owned buffers of one call. The words of [`Prepared`] point into them.
#[derive(Debug)]
#[expect(
    dead_code,
    reason = "the buffers own the memory that the words point to, and only the C function reads it"
)]
enum Buffer {
    /// An array of node pointers, or of pointers to transforms
    Pointers(Vec<*mut c_void>),
    /// An array of doubles, or the values of transforms
    Doubles(Vec<f64>),
    /// An array of C `int` values
    Ints(Vec<c_int>),
}

/// One output buffer of a call: the values, and the number of them that the log gives. The entries after them are the
/// guard.
#[derive(Debug)]
enum Output {
    /// Output `int` values
    Ints(Vec<c_int>, usize),
    /// Output doubles
    Doubles(Vec<f64>, usize),
    /// Output doubles of which the log gives only the written state (refer to [`Param::OutWritten`])
    Written(Vec<f64>, usize),
}

/// The arguments of one call of a row of [`CALLS`] on a library: the words in the C order, the log values of the
/// inputs, and the buffers that the words point to. The buffers live as long as the value.
#[derive(Debug)]
pub struct Prepared {
    /// The words after the system, in the C order
    words: Vec<Word>,
    /// The log values of the inputs and the counts, in the sequence of the parameters
    pub inputs: Vec<Value>,
    /// The input buffers
    buffers: Vec<Buffer>,
    /// The output buffers, in the sequence of the parameters
    outputs: Vec<Output>,
}

/// The double that each output buffer holds at the start. A value that the function does not write shows in the log as
/// this value.
pub const DOUBLE_SENTINEL: f64 = OUT_SENTINEL as f64;

/// Make the arguments of a call of `spec` with the arguments `args` of a valid step (refer to [`validate`]).
/// `node(id, letter)` gives the node pointer of a scenario id, and `value(pointer)` gives the log value of a pointer.
/// O(n) in the arguments and the list entries.
///
/// # Errors
///
/// If `node` gives an error for an id, or an enum value has no member. The error is the cause for the log.
pub fn prepare(
    spec: &CallSpec,
    args: &[Arg],
    node: &mut dyn FnMut(u32, char) -> Result<*mut c_void, String>,
    value: &mut dyn FnMut(*const c_void) -> Value,
) -> Result<Prepared, String> {
    let mut prepared = Prepared {
        words: Vec::with_capacity(spec.params.len()),
        inputs: Vec::new(),
        buffers: Vec::new(),
        outputs: Vec::new(),
    };
    let mut next = args.iter().peekable();
    let mut previous: Option<&Arg> = None;
    for param in spec.params {
        if matches!(param, Param::Count | Param::CountAfter) {
            let list = if *param == Param::Count {
                next.peek().copied()
            } else {
                previous
            };
            let count = list.and_then(Arg::list_length).unwrap_or(0);
            let count = c_int::try_from(count).map_err(|_| format!("the list of {count} entries is too long"))?;
            prepared.words.push(Word::I(count));
            prepared.inputs.push(Value::Int(count.into()));
            continue;
        }
        if !param.takes_argument() {
            prepared.output(*param);
            continue;
        }
        let arg = next
            .next()
            .ok_or_else(|| format!("{} has too few arguments", spec.name))?;
        prepared.input(*param, arg, node, value)?;
        previous = Some(arg);
    }
    Ok(prepared)
}

impl Prepared {
    /// Add the word and the log value of one input.
    fn input(
        &mut self,
        param: Param,
        arg: &Arg,
        node: &mut dyn FnMut(u32, char) -> Result<*mut c_void, String>,
        value: &mut dyn FnMut(*const c_void) -> Value,
    ) -> Result<(), String> {
        let enum_value = |name: &str, item: &EnumValue| item.resolve_int(name).map_err(|error| error.to_string());
        match (param, arg) {
            (Param::Node(_), Arg::Null) => {
                self.words.push(Word::P(std::ptr::null_mut()));
                self.inputs.push(Value::Null);
            }
            (Param::Node(letter), Arg::Node(id)) => {
                let pointer = node(*id, letter)?;
                self.words.push(Word::P(pointer));
                self.inputs.push(value(pointer));
            }
            (Param::App, Arg::App(id)) => {
                self.words.push(Word::P(app_pointer(*id)));
                self.inputs.push(Value::App(*id));
            }
            (Param::Int, Arg::Int(number)) => {
                self.words.push(Word::I(*number));
                self.inputs.push(Value::Int((*number).into()));
            }
            (Param::Double, Arg::F64(number)) => self.double(*number),
            (Param::Double, Arg::Int(number)) => self.double(f64::from(*number)),
            (Param::Enum(name), Arg::Enum(item)) => {
                let number = enum_value(name, item)?;
                self.words.push(Word::I(number));
                self.inputs.push(Value::Int(number.into()));
            }
            (Param::Nodes(letter), Arg::Nodes(ids)) => {
                let mut pointers = Vec::with_capacity(ids.len());
                for id in ids {
                    let pointer = node(*id, letter)?;
                    self.inputs.push(value(pointer));
                    pointers.push(pointer);
                }
                self.pointers(pointers);
            }
            (Param::Apps, Arg::Apps(ids)) => {
                self.inputs.extend(ids.iter().map(|id| Value::App(*id)));
                self.pointers(ids.iter().map(|id| app_pointer(*id)).collect());
            }
            (Param::Doubles | Param::Vector, Arg::Doubles(values)) => {
                self.inputs.push(Value::doubles(values));
                self.doubles(values.clone());
            }
            (Param::Matrix, Arg::Matrix(matrix)) => {
                let values = matrix.as_flattened().to_vec();
                self.inputs.push(Value::doubles(&values));
                self.doubles(values);
            }
            (Param::Matrices, Arg::Matrices(matrices)) => {
                let mut values = matrices.as_flattened().as_flattened().to_vec();
                self.inputs.push(Value::doubles(&values));
                // Each pointer points to the first row of one transform. The values do not move, because the vector
                // goes into the buffers with no change.
                let pointers = values
                    .chunks_exact_mut(9)
                    .map(|chunk| chunk.as_mut_ptr().cast())
                    .collect();
                self.buffers.push(Buffer::Doubles(values));
                self.pointers(pointers);
            }
            (Param::Enums(name), Arg::Enums(items)) => {
                let mut numbers = Vec::with_capacity(items.len());
                for item in items {
                    let number = enum_value(name, item)?;
                    self.inputs.push(Value::Int(number.into()));
                    numbers.push(number);
                }
                let pointer = if numbers.is_empty() {
                    std::ptr::null_mut()
                } else {
                    numbers.as_mut_ptr().cast()
                };
                self.buffers.push(Buffer::Ints(numbers));
                self.words.push(Word::P(pointer));
            }
            _ => {
                return Err(format!(
                    "the argument {arg:?} does not agree with the parameter {param:?}"
                ));
            }
        }
        Ok(())
    }

    /// Add the word and the log value of a `double`.
    fn double(&mut self, number: f64) {
        self.words.push(Word::D(number));
        self.inputs.push(Value::F64(number.into()));
    }

    /// Add an array of pointers as a buffer and its word. An empty array gives a null pointer.
    fn pointers(&mut self, mut pointers: Vec<*mut c_void>) {
        let pointer = if pointers.is_empty() {
            std::ptr::null_mut()
        } else {
            pointers.as_mut_ptr().cast()
        };
        self.buffers.push(Buffer::Pointers(pointers));
        self.words.push(Word::P(pointer));
    }

    /// Add an array of doubles as a buffer and its word. An empty array gives a null pointer.
    fn doubles(&mut self, mut values: Vec<f64>) {
        let pointer = if values.is_empty() {
            std::ptr::null_mut()
        } else {
            values.as_mut_ptr().cast()
        };
        self.buffers.push(Buffer::Doubles(values));
        self.words.push(Word::P(pointer));
    }

    /// Add the buffer and the word of one output, with [`GUARD`] more entries.
    fn output(&mut self, param: Param) {
        let (output, pointer) = match param {
            Param::OutDoubles(count) => {
                let mut values = vec![DOUBLE_SENTINEL; count + GUARD];
                let pointer = values.as_mut_ptr().cast();
                (Output::Doubles(values, count), pointer)
            }
            Param::OutWritten(count) => {
                let mut values = vec![DOUBLE_SENTINEL; count + GUARD];
                let pointer = values.as_mut_ptr().cast();
                (Output::Written(values, count), pointer)
            }
            _ => {
                let mut values = vec![OUT_SENTINEL; 1 + GUARD];
                let pointer = values.as_mut_ptr().cast();
                (Output::Ints(values, 1), pointer)
            }
        };
        self.outputs.push(output);
        self.words.push(Word::P(pointer));
    }

    /// Return the words after the system, in the C order.
    #[must_use]
    pub fn words(&self) -> &[Word] {
        &self.words
    }

    /// Call the function `function` of the row `spec` with the system `ds` and these words. `None` if the words do not
    /// agree with the classes of the row, which is an error of the table.
    ///
    /// # Safety
    ///
    /// `function` must be the C function of `spec`, `ds` must be an active system of its library, and each node pointer
    /// of the words must be an active node of `ds`.
    #[must_use]
    pub unsafe fn invoke(&self, spec: &CallSpec, function: RawFn, ds: *mut ffi::dimension_system) -> Option<Returned> {
        // SAFETY: the caller guarantees the function and the system. Each pointer of the words is null, a node of the
        // system, or a buffer of this value with the size of its parameter plus the guard.
        unsafe { (spec.invoke)(function, ds, &self.words) }
    }

    /// Return the log values of the outputs, in the sequence of the parameters.
    ///
    /// # Errors
    ///
    /// If the call wrote an entry of the guard of an output. The error gives the output and what to change.
    pub fn outputs(&self, name: &str) -> Result<Vec<Value>, String> {
        self.outputs
            .iter()
            .enumerate()
            .map(|(index, output)| {
                let (guard_ok, value) = match output {
                    Output::Ints(values, count) => (
                        values[*count..].iter().all(|v| *v == OUT_SENTINEL),
                        Value::Int(values[0].into()),
                    ),
                    Output::Doubles(values, count) => (
                        values[*count..]
                            .iter()
                            .all(|v| v.to_bits() == DOUBLE_SENTINEL.to_bits()),
                        Value::doubles(&values[..*count]),
                    ),
                    Output::Written(values, count) => (
                        values[*count..]
                            .iter()
                            .all(|v| v.to_bits() == DOUBLE_SENTINEL.to_bits()),
                        Value::doubles(
                            &values[..*count]
                                .iter()
                                .map(|v| f64::from(u8::from(v.to_bits() != DOUBLE_SENTINEL.to_bits())))
                                .collect::<Vec<f64>>(),
                        ),
                    ),
                };
                if guard_ok {
                    Ok(value)
                } else {
                    Err(format!(
                        "{name} wrote more values than the size of its output {index}. Give the output a larger size \
                         in dcm_oracle::calls::CALLS"
                    ))
                }
            })
            .collect()
    }

    /// Return the number of input buffers. A test uses it.
    #[must_use]
    pub fn buffer_count(&self) -> usize {
        self.buffers.len()
    }
}

/// Return the log value of the return value of a call: `None` for no value.
#[must_use]
pub fn returned_value(returned: Returned, pointer: &mut dyn FnMut(*const c_void) -> Value) -> Option<Value> {
    match returned {
        Returned::Void => None,
        Returned::Int(number) => Some(Value::Int(number)),
        Returned::Double(number) => Some(Value::F64(number.into())),
        Returned::Pointer(node) => Some(pointer(node)),
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::scenario::Scenario;

    /// The C interface of the workspace.
    const CAPI_JSON: &str = include_str!(concat!(env!("CARGO_MANIFEST_DIR"), "/../../spec/capi.json"));

    #[test]
    fn the_stub_list_has_the_stubs_of_dcm_capi_only() {
        let stubs = capi_stubs();
        assert!(!stubs.contains("DCM_autodimension") && !stubs.contains("DCM_add_autodimension_mask"));
        assert!(!stubs.contains("DCM_add_conic_g") && !stubs.contains("DCM_conic_evaluator"));
        assert!(!stubs.contains("DCM_add_offset_g") && !stubs.contains("DCM_query_offset_distance"));
        assert!(!stubs.contains("DCM_enquire_transform") && !stubs.contains("DCM_evaluate_mode"));
        assert!(!stubs.contains("DCM_change_chirality") && !stubs.contains("DCM_help_point"));
        assert!(!stubs.contains("DCM_add_g") && !stubs.contains("DCM_help_parameters"));
        assert!(!stubs.contains("DCM_deduce_constraints0") && !stubs.contains("DCM_deduce_constraints4"));
        assert!(!stubs.contains("DCM_autoconstrain") && !stubs.contains("DCM_autoconstrain2"));
        // Each C function of the original has a port: the generated stub file has no stub.
        assert!(stubs.is_empty(), "{stubs:?}");
        assert!(!is_capi_stub("DCM_autodimension") && !is_capi_stub("DCM_evaluate"));
    }

    /// Return the class of a parameter or a return type of `spec/capi.json`.
    fn spec_class(value: &serde_json::Value) -> Class {
        let pointer = value["ptr"].as_u64().unwrap_or(0) > 0 || value["array"].is_array();
        match (pointer, value["base"].as_str()) {
            (true, _) => Class::Pointer,
            (false, Some("double")) => Class::Double,
            _ => Class::Int,
        }
    }

    #[test]
    fn each_row_agrees_with_the_specification() {
        let spec: Vec<serde_json::Value> = serde_json::from_str(CAPI_JSON).unwrap();
        for row in CALLS {
            let function = spec
                .iter()
                .find(|function| function["name"] == row.name)
                .unwrap_or_else(|| panic!("spec/capi.json has no {}", row.name));
            let params = function["params"].as_array().unwrap();
            assert_eq!(params[0]["base"], "dimension_system", "{}", row.name);
            let classes: Vec<Class> = params[1..].iter().map(spec_class).collect();
            assert_eq!(classes, row.classes, "the words of {}", row.name);
            let declared: Vec<Class> = row.params.iter().map(|param| param.class()).collect();
            assert_eq!(declared, row.classes, "the parameters of {}", row.name);
            let ret = &function["return"];
            let expected = match (spec_class(ret), ret["base"].as_str()) {
                (_, Some("void")) if ret["ptr"].as_u64() == Some(0) => Ret::Void,
                (Class::Pointer, _) => Ret::Node,
                (Class::Double, _) => Ret::Double,
                (Class::Int, Some("unsigned int")) => Ret::Unsigned,
                (Class::Int, _) => Ret::Int,
            };
            assert_eq!(row.ret, expected, "the return of {}", row.name);
        }
    }

    #[test]
    fn each_name_is_in_the_table_one_time() {
        let names: BTreeSet<&str> = CALLS.iter().map(|row| row.name).collect();
        assert_eq!(names.len(), CALLS.len());
        assert_eq!(find("DCM_pattern_value").map(|row| row.ret), Some(Ret::Double));
        assert!(find("DCM_add_g").is_none());
    }

    /// A model with two points, a distance, and a variable.
    fn model() -> Model {
        let text = r#"{ "name": "c", "geometry": [ { "id": 1, "point": [0.0, 0.0] }, { "id": 2, "point": [1.0, 0.0] } ],
            "dimensions": [ { "id": 3, "type": "DCM_DISTANCE", "value": 1.0, "geometry": [1, 2] } ],
            "variables": [ { "id": 4 } ],
            "steps": [ { "op": "call", "function": "DCM_help_point", "args": [ { "node": 2 }, { "node": 3 } ] } ] }"#;
        Model::from_scenario(&Scenario::from_json(text).unwrap()).unwrap()
    }

    #[test]
    fn the_validation_rejects_a_wrong_argument() {
        let model = model();
        let g = |id| Arg::Node(id);
        assert!(validate("DCM_help_point", &[g(2), g(3)], &model).is_ok());
        assert!(validate("DCM_help_point", &[g(2)], &model).is_err());
        assert!(validate("DCM_help_point", &[g(3), g(3)], &model).is_err());
        assert!(validate("DCM_help_point", &[g(9), g(3)], &model).is_err());
        assert!(validate("DCM_help_point", &[Arg::Null, g(3)], &model).is_ok());
        assert!(validate("DCM_help_point", &[Arg::Int(2), g(3)], &model).is_err());
        assert!(validate("DCM_no_such_function", &[], &model).is_err());
        let check = |name: &str| {
            [
                Arg::Enum(EnumValue::Name(name.to_owned())),
                g(1),
                g(2),
                Arg::Null,
                Arg::Null,
            ]
        };
        assert!(validate("DCM_check_type", &check("DCM_DISTANCE"), &model).is_ok());
        assert!(validate("DCM_check_type", &check("NO_SUCH_TYPE"), &model).is_err());
        let deduce = [Arg::F64(1e-6), Arg::Int(0), Arg::Enum(EnumValue::Int(0))];
        assert!(validate("DCM_deduce_constraints0", &deduce, &model).is_ok());
        assert_eq!(missing_callback("DCM_autodimension"), None);
        assert_eq!(missing_callback("DCM_help_point"), None);
        assert!(MISSING_CALLBACKS.iter().all(|(name, _)| find(name).is_some()));
    }

    #[test]
    fn a_call_needs_the_registration_of_its_frustum_functions_with_no_default() {
        let error = validate_callbacks("DCM_deduce_constraints0", |name| name == "deduced_class").unwrap_err();
        let text = error.to_string();
        assert!(
            text.contains("deduced_constraint")
                && text.contains("deduced_constraint4")
                && !text.contains("\"deduced_class\""),
            "{text}"
        );
        assert!(validate_callbacks("DCM_deduce_constraints4", |name| DEDUCE_OUTPUTS.contains(&name)).is_ok());
        assert!(validate_callbacks("DCM_autodimension", |_| false).is_err());
        assert!(validate_callbacks("DCM_help_point", |_| false).is_ok());
        for (function, needed) in NEEDED_CALLBACKS {
            assert!(find(function).is_some(), "{function} has no row");
            assert!(
                needed.iter().all(|name| crate::frustum::CALLBACKS
                    .iter()
                    .any(|info| info.name == *name && info.optional)),
                "the test host has no optional callback for each of {needed:?}"
            );
        }
    }

    #[test]
    fn each_list_of_a_count_has_the_length_of_the_count() {
        let model = model();
        let matrix = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
        let mode = Arg::Enum(EnumValue::Name("DCM_STANDARD_SOLVE".to_owned()));
        let moved = |values: Vec<f64>| {
            [
                Arg::Nodes(vec![2]),
                Arg::Matrices(vec![matrix]),
                Arg::Doubles(values.clone()),
                Arg::Doubles(values),
                mode.clone(),
            ]
        };
        assert!(validate("DCM_move_and_evaluate", &moved(vec![0.0]), &model).is_ok());
        let error = validate("DCM_move_and_evaluate", &moved(Vec::new()), &model).unwrap_err();
        assert!(error.to_string().contains("the count is 1"), "{error}");
        let parts = [Arg::Nodes(vec![0]), Arg::Nodes(vec![1, 2]), mode.clone()];
        assert!(validate("DCM_evaluate_partitions", &parts, &model).is_err());
        let parts = [Arg::Apps(vec![1]), Arg::Nodes(vec![1, 2]), mode.clone()];
        assert!(validate("DCM_evaluate_partitions", &parts, &model).is_err());
        let parts = [Arg::Nodes(vec![1]), Arg::Nodes(vec![1, 2]), mode];
        assert!(validate("DCM_evaluate_partitions", &parts, &model).is_ok());
        for row in CALLS {
            let args: Vec<Arg> = row
                .params
                .iter()
                .filter(|param| param.takes_argument())
                .map(|param| match param {
                    Param::Nodes(_) | Param::Apps => Arg::Nodes(Vec::new()),
                    _ => Arg::Null,
                })
                .collect();
            let error = validate_lengths(row, &args).err().map(|error| error.to_string());
            assert!(
                !error.is_some_and(|text| text.contains("Correct the row")),
                "{}",
                row.name
            );
        }
    }

    #[test]
    fn a_call_step_reads_and_writes_its_json() {
        let text = r#"{ "name": "c", "geometry": [ { "id": 1, "point": [0.0, 0.0] } ], "steps": [
            { "op": "call", "function": "DCM_check_type",
              "args": [ { "enum": "DCM_DISTANCE" }, { "node": 1 }, "null", "null", "null" ] } ] }"#;
        let scenario = Scenario::from_json(text).unwrap();
        let back = Scenario::from_json(&serde_json::to_string(&scenario).unwrap()).unwrap();
        assert_eq!(back, scenario);
        let text = r#"{ "name": "c", "geometry": [], "steps": [ { "op": "call", "function": "DCM_x", "args": [ { "node": 1, "int": 2 } ] } ] }"#;
        assert!(Scenario::from_json(text).is_err());
    }

    #[test]
    fn the_prepared_call_gives_the_words_the_inputs_and_the_outputs() {
        let spec = find("DCM_underdefined_dof").unwrap();
        let mut node = |id: u32, letter: char| {
            assert_eq!(letter, 'g');
            Ok(app_pointer(id))
        };
        let mut value = |pointer: *const c_void| Value::Ptr(u32::try_from(pointer.addr() % 1000).unwrap());
        let prepared = prepare(spec, &[Arg::Node(2)], &mut node, &mut value).unwrap();
        assert_eq!(prepared.words().len(), 9);
        assert_eq!(prepared.inputs.len(), 1);
        let outputs = prepared.outputs(spec.name).unwrap();
        assert_eq!(outputs[0], Value::Int(OUT_SENTINEL.into()));
        assert_eq!(outputs[5], Value::doubles(&[DOUBLE_SENTINEL; 2]));
        // A write of the third value of the first point (the word after the geometry, four counts, and a type) breaks
        // the guard of the output 5.
        let Word::P(values) = prepared.words()[6] else {
            panic!("the word of an output is a pointer");
        };
        // SAFETY: the buffer has 2 + GUARD doubles.
        unsafe { values.cast::<f64>().add(2).write(1.0) };
        assert!(prepared.outputs(spec.name).unwrap_err().contains("output 5"));
    }

    /// A C function with the signature of `DCM_enquire_transform`: it writes the identity with a translation of the
    /// address of the g node, and 7.0 to each value, and returns 1.
    unsafe extern "C" fn fake_transform(
        _: *mut ffi::dimension_system,
        g: *mut c_void,
        matrix: *mut [f64; 3],
        v1: *mut f64,
        v2: *mut f64,
        v3: *mut f64,
    ) -> c_int {
        let rows = [
            [1.0, 0.0, f64::from(u32::try_from(g.addr() % 100).unwrap())],
            [0.0, 1.0, 0.0],
            [0.0, 0.0, 1.0],
        ];
        // SAFETY: the caller gives a matrix of three rows and three values.
        unsafe {
            matrix.cast::<[[f64; 3]; 3]>().write(rows);
            for value in [v1, v2, v3] {
                value.write(7.0);
            }
        }
        1
    }

    #[test]
    fn the_typed_call_gives_the_return_and_the_outputs() {
        let spec = find("DCM_enquire_transform").unwrap();
        let mut node = |_: u32, _: char| Ok(std::ptr::without_provenance_mut::<c_void>(42));
        let mut value = |_: *const c_void| Value::Ptr(1);
        let prepared = prepare(spec, &[Arg::Node(2)], &mut node, &mut value).unwrap();
        // SAFETY: a fn pointer type with no arguments has the size of the typed fn pointer, and the row gives it the
        // typed signature again before the call.
        let function = unsafe {
            std::mem::transmute::<
                unsafe extern "C" fn(
                    *mut ffi::dimension_system,
                    *mut c_void,
                    *mut [f64; 3],
                    *mut f64,
                    *mut f64,
                    *mut f64,
                ) -> c_int,
                RawFn,
            >(fake_transform)
        };
        // SAFETY: the function has the signature of the row, and it reads no node.
        let returned = unsafe { prepared.invoke(spec, function, std::ptr::null_mut()) }.unwrap();
        assert!(matches!(returned, Returned::Int(1)));
        let outputs = prepared.outputs(spec.name).unwrap();
        assert_eq!(
            outputs[0],
            Value::doubles(&[1.0, 0.0, 42.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0])
        );
        assert_eq!(
            outputs[1..],
            [Value::doubles(&[7.0]), Value::doubles(&[7.0]), Value::doubles(&[7.0])]
        );
        let library = Library::open(std::path::Path::new("libc.so.6")).unwrap();
        let addresses = CallAddresses::load(&library);
        assert!(addresses.get("DCM_enquire_transform").is_none());
    }

    /// A typed call that calls nothing, for a row of a test.
    unsafe fn no_call(_: RawFn, _: *mut ffi::dimension_system, _: &[Word]) -> Option<Returned> {
        None
    }

    #[test]
    fn a_count_is_the_length_of_the_next_list() {
        const ROW: CallSpec = CallSpec {
            name: "test",
            params: &[Param::Count, Param::Nodes('g'), Param::Count, Param::Matrices],
            classes: &[Class::Int, Class::Pointer, Class::Int, Class::Pointer],
            ret: Ret::Void,
            invoke: no_call,
        };
        let mut node = |id: u32, _: char| Ok(app_pointer(id));
        let mut value = |_: *const c_void| Value::Null;
        let args = [Arg::Nodes(vec![1, 2, 3]), Arg::Matrices(Vec::new())];
        let prepared = prepare(&ROW, &args, &mut node, &mut value).unwrap();
        assert!(matches!(prepared.words()[0], Word::I(3)));
        assert!(matches!(prepared.words()[2], Word::I(0)));
        assert!(matches!(prepared.words()[3], Word::P(pointer) if pointer.is_null()));
        assert_eq!(prepared.buffer_count(), 3);
        assert_eq!(returned_value(Returned::Int(4), &mut value), Some(Value::Int(4)));
        assert_eq!(returned_value(Returned::Void, &mut value), None);
    }

    #[test]
    fn a_count_after_its_list_is_the_length_of_the_previous_list() {
        let spec = find("DCM_autoconstrain").unwrap();
        let mut node = |id: u32, _: char| Ok(app_pointer(id));
        let mut value = |pointer: *const c_void| Value::App(crate::model::app_id(pointer).unwrap_or(0));
        let lists = [vec![1, 2, 3], vec![], vec![4], vec![], vec![], vec![]];
        let mut args = vec![Arg::F64(1e-3), Arg::F64(1e-3), Arg::Int(1023)];
        args.extend(lists.iter().map(|ids| Arg::Nodes(ids.clone())));
        let prepared = prepare(spec, &args, &mut node, &mut value).unwrap();
        let words: Vec<String> = prepared
            .words()
            .iter()
            .map(|word| match word {
                Word::I(count) => count.to_string(),
                Word::D(_) => "d".to_owned(),
                Word::P(pointer) if pointer.is_null() => "null".to_owned(),
                Word::P(_) => "list".to_owned(),
            })
            .collect();
        assert_eq!(
            words,
            [
                "d", "d", "1023", "list", "3", "null", "0", "list", "1", "null", "0", "null", "0", "null", "0"
            ]
        );
        assert_eq!(
            prepared.inputs[3..7],
            [Value::App(1), Value::App(2), Value::App(3), Value::Int(3)]
        );
        const WRONG: CallSpec = CallSpec {
            name: "wrong",
            params: &[Param::Int, Param::CountAfter],
            classes: &[Class::Int, Class::Int],
            ret: Ret::Void,
            invoke: no_call,
        };
        let error = validate_lengths(&WRONG, &[Arg::Int(1)]).unwrap_err();
        assert!(error.to_string().contains("not after a list"), "{error}");
    }
}
