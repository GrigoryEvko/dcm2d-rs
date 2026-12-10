//! The import of a journal of the original DCM into a scenario of the oracle (task X.2).
//!
//! The original writes a journal of each API call and each callback, with all inputs, all answers of the application,
//! and all results (notes, sections 78 and 125). [`import`] reads the journal of one dimension system of an
//! application, and makes a [`Scenario`] that gives the same API calls to the original. The answers of the callbacks
//! give the shapes, the dimensions, their changes, and the answers of the query callbacks. [`normal_form`] gives a
//! text of a journal with no pointer values and no times, thus two journals of the same calls agree line by line.
//!
//! # How to record a COMSOL session
//!
//! The commands use the directory `/tmp/x2` and the COMSOL 6.4 of `/home/grigory/comsol`. Do not change a file of
//! COMSOL. Use the batch mode only.
//!
//! 1. Make the preload shim (its source has the full description):
//!    `cc -shared -fPIC -O2 -Wall -Wextra -o /tmp/x2/libdcmjournal.so crates/dcm-oracle/tools/comsol_journal_shim.c -ldl`
//! 2. Write the model as a Java class with a `run` and a `main` method (for example `/tmp/x2/Model1.java`). The
//!    security preference of COMSOL blocks `getenv` in Java, thus write the values of the model to the standard
//!    output stream. Compile the class:
//!    `comsol compile -prefsdir /tmp/x2/prefs -tmpdir /tmp/x2/tmp -recoverydir /tmp/x2/rec /tmp/x2/Model1.java`
//! 3. Run the class with the original library and the shim. The variable `DCM_JOURNAL` gives the start of the file
//!    names, and `DCM_JOURNAL_OPTIONS=1` gives `DCM_JOU_OPT_ON` (the importer reads no transmit section):
//!    `DCM_JOURNAL=/tmp/x2/j_m1 DCM_JOURNAL_OPTIONS=1 LD_PRELOAD=/tmp/x2/libdcmjournal.so comsol batch -np 1
//!    -prefsdir /tmp/x2/prefs -tmpdir /tmp/x2/tmp -recoverydir /tmp/x2/rec -inputfile /tmp/x2/Model1.class -nosave`
//!    Each dimension system N of the process writes `/tmp/x2/j_m1.N.jou`. Each geometry sequence of the model has one
//!    system. The shim writes one line for each system to the standard error stream. Compare the values of the run
//!    with a run without the shim: the journal must not change the solve.
//! 4. Make the scenario. The program writes the scenario and the counts of the steps:
//!    `cargo run -p dcm-oracle --example import_journal -- scenario /tmp/x2/j_m1.0.jou x2_comsol_model1
//!    crates/dcm-oracle/scenarios/x2_comsol_model1.json "DESCRIPTION"`
//! 5. Do a check of the scenario. Play it on the original under `gdb` with a journal, and compare the two normal
//!    forms with `diff`. The `gdb` script (`/tmp/x2/play_journal.gdb`, the script below) stops at
//!    `DCM_register_frustum_functions`, and starts a journal of the play (notes, section 125.1):
//!    `gdb -q -batch -x /tmp/x2/play_journal.gdb --args target/debug/examples/play
//!    crates/dcm-oracle/scenarios/x2_comsol_model1.json`, then
//!    `cargo run -p dcm-oracle --example import_journal -- normal /tmp/x2/j_m1.0.jou > /tmp/x2/n_comsol.txt`,
//!    `cargo run -p dcm-oracle --example import_journal -- normal /tmp/x2/play.jou > /tmp/x2/n_play.txt`, and
//!    `diff /tmp/x2/n_comsol.txt /tmp/x2/n_play.txt`. Do the check again with `DCM_ORACLE_MATHS=libimf`.
//!
//!    ```text
//!    set language c
//!    set pagination off
//!    set confirm off
//!    set breakpoint pending on
//!    set debuginfod enabled off
//!    catch load libdcu2d
//!    run
//!    delete
//!    break DCM_register_frustum_functions
//!    continue
//!    set $sys = (long)$rdi
//!    call (int)DCM_journal_by_name((void*)$sys, "/tmp/x2/play.jou", 1, 0)
//!    delete
//!    continue
//!    quit
//!    ```
//! 6. Add the name to the list of [`crate::for_each_scenario`], and write the records with
//!    `DCM_ORACLE_ONLY=x2_ DCM_ORACLE_BLESS=1 cargo test -p dcm-oracle --test scenarios` (and again with
//!    `DCM_ORACLE_MATHS=libimf`). Then run `cargo test -p dcm-oracle --test port -- --nocapture`, and add the floors.
//!
//! # What the importer accepts
//!
//! The journal must start with an empty model (the shim opens it after the constructor), and it must have the
//! default resolutions. The importer makes a step for each API entry of these names: `DCM_set_option`,
//! `DCM_set_option2`, `DCM_add_g`, `DCM_add_spline_g`, `DCM_add_pattern`, `DCM_add_pattern_2d`, `DCM_add_d`,
//! `DCM_add_d3`, `DCM_add_d4`, `DCM_add_r`, `DCM_fix`, `DCM_reset`, `DCM_re_evaluate`, `DCM_constraint_balance`,
//! `DCM_undo_evaluation`, `DCM_spline_evaluator`, the `DCM_erase_*` entries of one node, and the `DCM_status_*`
//! entries. COMSOL 6.4 in batch mode calls no `DCM_spline_evaluator` in the recorded sessions. The form of its entry
//! comes from a play of `b3_comsol_spline`. The registered table gives the profile: [`Profile::ComsolBatch`] or
//! [`Profile::Comsol`]. A different entry, a different callback, or a change that the scenario format cannot express,
//! gives an error with the line number of the journal.
//!
//! COMSOL erases the nodes of a feature before it builds the feature again. Then it gives the same application
//! pointers to the new adds, and the library can give the same node pointers. The importer forgets the two pointers
//! of each `erased_node`. Thus a subsequent add of a pointer gets a new id. [`normal_form`] does the same.
//!
//! `DCM_add_spline_g` gives a [`SplineSpec`] of control points (a COMSOL `CubicBezier`) or of interpolation conditions
//! (a COMSOL `InterpolationCurve`, `DCM_BS_DEPENDENCE_INTERP`). The importer reads the fields of the mask in the
//! sequence of its bits, and the mask of the scenario must be the mask of the journal.
//!
//! A measured dimension of COMSOL (for example an `Angle` with `angleconstr` off) adds variables, an equation, and
//! terms. Thus the importer also accepts `DCM_add_v`, `DCM_add_vd`, `DCM_add_vr`, `DCM_add_e`, `DCM_add_v_to_e`,
//! `DCM_add_g_to_e`, `DCM_value`, `DCM_erase_v`, and `DCM_erase_e`. The first answer of `variable_start_value`,
//! `equation_type`, `equation_constant_value`, and `equation_coefficient_value` gives the value of the scenario, and a
//! different answer after it is an error. COMSOL gives each term the application pointer of its equation: the term
//! then gets [`TermSpec::equation_pointer`].
//!
//! Three answers of COMSOL can change between calls:
//!
//! - A help point of `dimension_point` can be different in the last bits from the last `dimension_point_update`.
//! - A help parameter of `dimension_parameter` can be different in the last bits from the last
//!   `dimension_parameter_update`.
//! - A change of the distance of a chamfer changes the answer of `equation_constant_value`.
//!
//! The importer then adds a `set_help_point`, a `set_help_parameter`, or a `set_constant` step before the call.
//!
//! A COMSOL `Array` gives `DCM_add_pattern_2d` on two direction lines, and `DCM_PATTERNED_2D` dimensions. A `Copy`
//! gives `DCM_add_pattern` on a direction line, `DCM_PATTERNED` dimensions, and distances of a fixed direction. For
//! these distances, `directed_distance` gives `DCM_FIXED_DIRECTION` ([`DimensionSpec::direction`]). A `Rotate` gives
//! `DCM_add_pattern` on a center point.
//! The first answer of `pattern_multiplier` or `pattern_2d_multipliers` gives the multipliers of the dimension, with
//! the sign rule of the application of the oracle. A different answer after it is an error. COMSOL in batch mode
//! registers no start value callback of a pattern, thus [`crate::scenario::PatternSpec::start`] stays empty.
//!
//! The importer has no rule for a `directed_distance` of a different directed type.
//!
//! The model of the importer applies each `transform` and `set_radius` of the journal with the arithmetic of the oracle
//! ([`transform_shape`]). If a geometry or a dimension value of the journal is different from the model at the
//! start of an API call, the importer adds a `set_shape` or a `set_value` step before the step of the call. A change
//! inside one call after an output callback of the same geometry is an error.

use std::collections::{BTreeMap, BTreeSet, HashMap, HashSet};
use std::fmt;

use crate::frustum::{COMSOL_BATCH_CALLBACKS, COMSOL_CALLBACKS, in_base_set};
use crate::loader::Error;
use crate::model::transform_shape;
use crate::scenario::{
    DimensionSpec, EnumValue, EquationSpec, GeometrySpec, InterpolationSpec, PatternKind, PatternSpec, Profile,
    Scenario, Shape, SplineSpec, Step, TaskOrder, TermSpec, VariableSpec,
};
use crate::spec;

/// The comment that a frustum wrapper writes when the library uses its default function.
const DEFAULT_COMMENT: &str = "No function registered - using default.";

/// The comment of `jou_init` for a journal that starts with nodes in the model.
const NOT_EMPTY_COMMENT: &str = "# The initial state of this DCM is non-empty.";

/// The API entries that set up a system: the simulated entries of the journal open, the journal calls, and the
/// registration of the callbacks. The oracle registers the callbacks at the creation of a run, thus at a different
/// position in the sequence.
const SETUP: [&str; 9] = [
    "DCM_dimension_system",
    "DCM_register_frustum_functions0",
    "DCM_register_maths_frustum_functions",
    "DCM_journal_by_name",
    "DCM_journal",
    "DCM_journal2",
    "DCM_enquire_frustum_functions",
    "DCM_register_frustum_functions",
    "DCM_delete_dimension_system",
];

/// The query callbacks that give one enum value for the node of their first argument. The answers go into the map
/// `answers` of the node (refer to [`crate::model::Model::answer`]).
const QUERIES: [&str; 8] = [
    "dd_alignment",
    "dimension_alignment",
    "symmetry_alignment",
    "tangent_alignment",
    "dimension_rigid",
    "circle_allow_zero_radius",
    "circle_allow_inversion",
    "circular_pattern_alignment",
];

/// One item of a journal entry: a token, or a group in brackets.
#[derive(Clone, PartialEq, Eq, Debug)]
pub enum Item {
    /// A token: a number, a name, a pointer `%0x...`, `NULL`, a text in quotes, or an output value such as `&14`
    Token(String),
    /// A group: the opening token (`(`, `&(`, `[`, `&[`, `{`, or `&{`) and the items before its closing token
    Group(String, Vec<Item>),
}

impl Item {
    /// Return the text of a token, or `None` for a group.
    #[must_use]
    pub fn token(&self) -> Option<&str> {
        match self {
            Self::Token(text) => Some(text),
            Self::Group(..) => None,
        }
    }

    /// Return the items of a group, or `None` for a token.
    #[must_use]
    pub fn items(&self) -> Option<&[Self]> {
        match self {
            Self::Token(_) => None,
            Self::Group(_, items) => Some(items),
        }
    }
}

impl fmt::Display for Item {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Token(text) => f.write_str(text),
            Self::Group(open, items) => {
                write!(f, "{open}")?;
                for item in items {
                    write!(f, " {item}")?;
                }
                f.write_str(match open.as_str() {
                    "[" | "&[" => " ]",
                    "{" | "&{" => " }",
                    _ => " )",
                })
            }
        }
    }
}

/// One entry of a journal: the two lines of one API call or one callback.
#[derive(Clone, PartialEq, Debug)]
pub struct Entry {
    /// The line number that the library gives to the entry
    pub number: i64,
    /// The line of the first line of the entry in the file, from 1
    pub line: usize,
    /// The system pointer of an API entry, or `None` for a callback
    pub system: Option<String>,
    /// The name, for example `DCM_add_g` or `DCM_point_point`
    pub name: String,
    /// The arguments of the first line
    pub input: Vec<Item>,
    /// The arguments of the second line, with the values of the output pointers
    pub output: Vec<Item>,
    /// The items after `:` on the second line, empty for an entry with no result
    pub result: Vec<Item>,
    /// `true` if the library used its default function (the comment `No function registered - using default.`)
    pub default: bool,
    /// The index of the entry whose call contains this entry, or `None` for an entry at the top level
    pub parent: Option<usize>,
    /// `true` if the journal has the second line of the entry
    pub complete: bool,
}

impl Entry {
    /// Return the result token, or `None` for an entry with no result or a result of more than one item.
    #[must_use]
    pub fn result_token(&self) -> Option<&str> {
        match self.result.as_slice() {
            [item] => item.token(),
            _ => None,
        }
    }
}

/// Return the lines of a journal with each wrapped line joined to its next line, with the number of the first line.
///
/// The line wrapper of the library ends a line that is too long with `\` (notes, section 125.3). The function removes
/// the `\` only, and for a comment line it also removes the `# ` at the start of the next line. The journal writer
/// uses the same joiner: `dcm_io::journal::join_wrapped_numbered`. O(n) in the text.
#[must_use]
pub fn join_lines(text: &str) -> Vec<(usize, String)> {
    dcm_io::journal::join_wrapped_numbered(text)
}

/// Split one line of a journal into tokens. A text in quotes is one token, with its escapes. O(n) in the line.
fn tokens(text: &str) -> Result<Vec<String>, String> {
    let mut result = Vec::new();
    let mut chars = text.chars().peekable();
    loop {
        while chars.next_if_eq(&' ').is_some() {}
        let Some(&first) = chars.peek() else {
            return Ok(result);
        };
        let mut token = String::new();
        if first == '"' {
            token.push(first);
            chars.next();
            loop {
                match chars.next() {
                    None => return Err(format!("a text in quotes has no end: {token}")),
                    Some('\\') => {
                        token.push('\\');
                        token.push(chars.next().ok_or("a text in quotes ends with a backslash")?);
                    }
                    Some('"') => {
                        token.push('"');
                        break;
                    }
                    Some(other) => token.push(other),
                }
            }
        } else {
            while let Some(c) = chars.next_if(|&c| c != ' ') {
                token.push(c);
            }
        }
        result.push(token);
    }
}

/// Return the closing token of an opening token, or `None` for a different token.
fn closer(token: &str) -> Option<&'static str> {
    match token {
        "(" | "&(" => Some(")"),
        "[" | "&[" => Some("]"),
        "{" | "&{" => Some("}"),
        _ => None,
    }
}

/// Read the items from `tokens[*pos]` up to the token `close` (included), or up to the end if `close` is `None`.
fn items(tokens: &[String], pos: &mut usize, close: Option<&str>) -> Result<Vec<Item>, String> {
    let mut result = Vec::new();
    loop {
        let Some(token) = tokens.get(*pos) else {
            return match close {
                Some(close) => Err(format!("the group has no closing {close}")),
                None => Ok(result),
            };
        };
        *pos += 1;
        if Some(token.as_str()) == close {
            return Ok(result);
        }
        if let Some(inner) = closer(token) {
            result.push(Item::Group(token.clone(), items(tokens, pos, Some(inner))?));
        } else if matches!(token.as_str(), ")" | "]" | "}") {
            return Err(format!("the token {token} closes no group"));
        } else {
            result.push(Item::Token(token.clone()));
        }
    }
}

/// Return `true` for the time token `(0.000012)` at the end of a second line: `dcm_io::journal::is_time_token`.
fn is_time(token: &str) -> bool {
    dcm_io::journal::is_time_token(token)
}

/// One parsed line of an entry.
struct Line {
    /// The line number of the library
    number: i64,
    /// The system pointer of an API line
    system: Option<String>,
    /// The name
    name: String,
    /// The arguments
    args: Vec<Item>,
    /// The result items
    result: Vec<Item>,
    /// `true` for a second line (with a time)
    timed: bool,
}

/// Parse one line of an entry (not a comment).
fn parse_line(text: &str) -> Result<Line, String> {
    let mut tokens = tokens(text.trim_start())?;
    let timed = tokens.last().is_some_and(|last| is_time(last));
    if timed {
        tokens.pop();
    }
    let number = tokens
        .first()
        .and_then(|token| token.parse::<i64>().ok())
        .ok_or_else(|| format!("the line does not start with a line number: {text}"))?;
    let api = tokens.len() > 2 && tokens[1].starts_with('%') && tokens[2] == "->";
    let mut pos = if api { 3 } else { 1 };
    if tokens.get(pos).is_some_and(|token| token == "[") {
        // A thread tag `[ task : n ]` (notes, section 125.3): the importer ignores it.
        pos += 1;
        items(&tokens, &mut pos, Some("]"))?;
    }
    let name = tokens.get(pos).cloned().ok_or("the line has no name")?;
    pos += 1;
    if tokens.get(pos).map(String::as_str) != Some("(") {
        return Err(format!("the name {name} has no ( after it"));
    }
    pos += 1;
    let args = items(&tokens, &mut pos, Some(")"))?;
    let result = match tokens.get(pos).map(String::as_str) {
        None => Vec::new(),
        Some(":") => {
            pos += 1;
            items(&tokens, &mut pos, None)?
        }
        Some(other) => return Err(format!("the token {other} after the arguments of {name} is not ':'")),
    };
    Ok(Line {
        number,
        system: api.then(|| tokens[1].clone()),
        name,
        args,
        result,
        timed,
    })
}

/// Read the entries of a journal, in the sequence of their first lines.
///
/// The function joins the wrapped lines, and pairs the two lines of each entry by its line number with a stack. An
/// entry between the two lines of a different entry is a callback of that call ([`Entry::parent`]). A comment line
/// other than the default comment has no effect. O(n) in the text.
///
/// # Errors
///
/// If a line is not a correct entry, or if a second line does not agree with the open entry.
pub fn parse_journal(text: &str) -> Result<Vec<Entry>, Error> {
    let mut entries: Vec<Entry> = Vec::new();
    let mut open: Vec<usize> = Vec::new();
    for (line, text) in join_lines(text) {
        let body = text.trim_start();
        if body.is_empty() {
            continue;
        }
        if let Some(comment) = body.strip_prefix('#') {
            if comment.trim() == DEFAULT_COMMENT
                && let Some(&top) = open.last()
            {
                entries[top].default = true;
            }
            continue;
        }
        let parsed = parse_line(body).map_err(|cause| Error::new(format!("journal line {line}: {cause}")))?;
        if parsed.timed {
            let top = open
                .pop()
                .ok_or_else(|| Error::new(format!("journal line {line}: a second line with no first line")))?;
            let entry = &mut entries[top];
            if entry.number != parsed.number || entry.name != parsed.name {
                return Err(Error::new(format!(
                    "journal line {line}: the second line {} {} does not agree with the open entry {} {} of line {}",
                    parsed.number, parsed.name, entry.number, entry.name, entry.line
                )));
            }
            entry.output = parsed.args;
            entry.result = parsed.result;
            entry.complete = true;
        } else {
            open.push(entries.len());
            entries.push(Entry {
                number: parsed.number,
                line,
                system: parsed.system,
                name: parsed.name,
                input: parsed.args,
                output: Vec::new(),
                result: Vec::new(),
                default: false,
                parent: open.len().checked_sub(2).map(|below| open[below]),
                complete: false,
            });
        }
    }
    Ok(entries)
}

/// The result of [`import`].
#[derive(Clone, PartialEq, Debug)]
pub struct Import {
    /// The scenario
    pub scenario: Scenario,
    /// The number of API entries of the journal that became steps
    pub api_steps: usize,
    /// The number of `set_shape` and `set_value` steps
    pub edits: usize,
    /// The number of callback entries that the importer read
    pub callbacks: usize,
    /// The number of callback entries of default functions of the library, which the oracle does not record
    pub defaults: usize,
}

/// A part of a geometry that one read callback gives.
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
enum Part {
    /// `point_point`
    Point,
    /// `line_point`
    LinePoint,
    /// `line_direction`
    LineDirection,
    /// `circle_center`
    Center,
    /// `circle_radius`
    Radius,
}

impl Part {
    /// Return the part of the read callback `name`, or `None` for a different callback.
    fn of(name: &str) -> Option<Self> {
        Some(match name {
            "point_point" => Self::Point,
            "line_point" => Self::LinePoint,
            "line_direction" => Self::LineDirection,
            "circle_center" => Self::Center,
            "circle_radius" => Self::Radius,
            _ => return None,
        })
    }

    /// Return the values of the part in `shape`, or `None` if the part does not apply to the shape.
    fn get(self, shape: &Shape) -> Option<Vec<f64>> {
        match (self, shape) {
            (Self::Point, Shape::Point(p)) | (Self::LinePoint, Shape::Line { point: p, .. }) => Some(p.to_vec()),
            (Self::LineDirection, Shape::Line { direction, .. }) => Some(direction.to_vec()),
            (Self::Center, Shape::Circle { center, .. }) => Some(center.to_vec()),
            (Self::Radius, Shape::Circle { radius, .. }) => Some(vec![*radius]),
            _ => None,
        }
    }

    /// Write `values` into the part of `shape`. The caller makes sure that the part applies to the shape.
    fn set(self, shape: &mut Shape, values: &[f64]) {
        let pair = |values: &[f64]| [values[0], values[1]];
        match (self, shape) {
            (Self::Point, Shape::Point(p)) | (Self::LinePoint, Shape::Line { point: p, .. }) => *p = pair(values),
            (Self::LineDirection, Shape::Line { direction, .. }) => *direction = pair(values),
            (Self::Center, Shape::Circle { center, .. }) => *center = pair(values),
            (Self::Radius, Shape::Circle { radius, .. }) => *radius = values[0],
            _ => {}
        }
    }
}

/// The parts of a new geometry that the callbacks of its `DCM_add_g` give.
#[derive(Default)]
struct Builder {
    /// The answer of `g_identify`
    kind: Option<String>,
    /// The values of each part
    parts: Vec<(Part, Vec<f64>)>,
    /// The answers of the query callbacks for the new geometry
    answers: Vec<(String, EnumValue)>,
}

impl Builder {
    /// Return the values of `part`, if a callback gave them.
    fn part(&self, part: Part) -> Option<[f64; 2]> {
        self.parts
            .iter()
            .find(|(known, _)| *known == part)
            .map(|(_, values)| [values[0], values.get(1).copied().unwrap_or(0.0)])
    }

    /// Make the shape from the type and the parts.
    fn shape(&self) -> Result<Shape, String> {
        let need = |part: Part| self.part(part).ok_or(format!("the add gives no {part:?}"));
        match self.kind.as_deref() {
            Some("DCM_POINT") => Ok(Shape::Point(need(Part::Point)?)),
            Some("DCM_LINE") => Ok(Shape::Line {
                point: need(Part::LinePoint)?,
                direction: need(Part::LineDirection)?,
            }),
            Some("DCM_CIRCLE") => Ok(Shape::Circle {
                center: need(Part::Center)?,
                radius: need(Part::Radius)?[0],
            }),
            Some(other) => Err(format!("the importer has no rule for the geometry type {other}")),
            None => Err("the add of the geometry gives no g_identify".to_owned()),
        }
    }
}

/// The state of one API call during the import.
#[derive(Default)]
struct Call {
    /// The id of the geometry that the call adds
    adding: Option<u32>,
    /// The parts of that geometry
    builder: Builder,
    /// The geometries that an output callback of this call changed
    touched: HashSet<u32>,
    /// The geometries that need a `set_shape` before the step, in sequence, with the shape that the reads of the call
    /// give (before the outputs of the call)
    shapes: Vec<(u32, Shape)>,
    /// The dimensions that need a `set_value` before the step, in sequence
    values: Vec<u32>,
    /// The (dimension, geometry) pairs that need a `set_help_point` before the step, with the point, in sequence
    help_points: Vec<(u32, u32, [f64; 2])>,
    /// The (dimension, geometry) pairs of a `dimension_point_update` of this call
    updated: HashSet<(u32, u32)>,
    /// The (dimension, geometry) pairs of a `dimension_point` of this call
    points_read: HashSet<(u32, u32)>,
    /// The equations that need a `set_constant` before the step, in sequence
    constants: Vec<u32>,
    /// The equations of an `equation_constant_value` of this call
    constants_read: HashSet<u32>,
    /// The (dimension, geometry) pairs that need a `set_help_parameter` before the step, with the value, in sequence
    parameters: Vec<(u32, u32, f64)>,
    /// The (dimension, geometry) pairs of a `dimension_parameter` of this call
    parameters_read: HashSet<(u32, u32)>,
    /// The (dimension, geometry) pairs of a `dimension_parameter_update` of this call
    parameters_updated: HashSet<(u32, u32)>,
}

/// The place of a node in the lists of the importer.
#[derive(Clone, Copy, Debug)]
enum Slot {
    /// An index in `geometry`
    Geometry(usize),
    /// An index in `dimensions`
    Dimension(usize),
    /// An index in `patterns`
    Pattern(usize),
}

/// The state of the import.
#[derive(Default)]
struct Importer {
    /// The id of each application pointer
    apps: HashMap<String, u32>,
    /// The id of each node pointer that an add gave
    nodes: HashMap<String, u32>,
    /// The last id
    last_id: u32,
    /// The geometries, in the sequence of their adds
    geometry: Vec<GeometrySpec>,
    /// The dimensions, in the sequence of their adds
    dimensions: Vec<DimensionSpec>,
    /// The pattern nodes, in the sequence of their adds
    patterns: Vec<PatternSpec>,
    /// The place of each id in `geometry`, `dimensions`, or `patterns`
    index: HashMap<u32, Slot>,
    /// The shape of each geometry in the model of the oracle
    shapes: HashMap<u32, Shape>,
    /// The value of each dimension in the model of the oracle, `None` before the first `dimension_value`
    values: HashMap<u32, Option<f64>>,
    /// The help points of the model of the oracle, by (dimension, geometry)
    help: HashMap<(u32, u32), [f64; 2]>,
    /// The (dimension, geometry) pairs of each `dimension_point`
    asked: HashSet<(u32, u32)>,
    /// The help parameters of the model of the oracle, by (dimension, geometry)
    parameters: HashMap<(u32, u32), f64>,
    /// The variables, in the sequence of their adds
    variables: Vec<VariableSpec>,
    /// The index of each variable id in `variables`
    variable_index: HashMap<u32, usize>,
    /// The value of each variable in the model of the oracle, `None` before the first `variable_start_value` or
    /// `variable_new_value`
    variable_values: HashMap<u32, Option<f64>>,
    /// The equations with their terms, in the sequence of their adds
    equations: Vec<EquationSpec>,
    /// The index of each equation id in `equations`
    equation_index: HashMap<u32, usize>,
    /// The index of the equation and the index of the term in that equation, for each term id
    term_index: HashMap<u32, (usize, usize)>,
    /// The (id, callback) pairs of the equations and the terms that a callback answered one time or more
    answered: HashSet<(u32, &'static str)>,
    /// The constant of each equation in the model of the oracle, after the first `equation_constant_value`
    constants: HashMap<u32, f64>,
    /// The profile of the registered table
    profile: Option<Profile>,
    /// `true` after `DCM_delete_dimension_system`
    deleted: bool,
    /// The steps
    steps: Vec<Step>,
    /// The counts of [`Import`]
    counts: [usize; 4],
}

/// Return the number of a token, or an error.
fn number(item: Option<&Item>) -> Result<f64, String> {
    let token = item.and_then(Item::token).ok_or("a number is missing")?;
    token
        .parse::<f64>()
        .map_err(|_| format!("the token {token} is not a number"))
}

/// Return the numbers of a group (for example `&( 1 2 )`), or of a group of groups (a matrix), in sequence.
fn numbers(item: Option<&Item>) -> Result<Vec<f64>, String> {
    let items = item.and_then(Item::items).ok_or("a group of numbers is missing")?;
    let mut result = Vec::new();
    for inner in items {
        match inner {
            Item::Token(_) => result.push(number(Some(inner))?),
            Item::Group(..) => result.extend(numbers(Some(inner))?),
        }
    }
    Ok(result)
}

/// Return the token of an item, or an error.
fn token<'a>(item: Option<&'a Item>, what: &str) -> Result<&'a str, String> {
    item.and_then(Item::token)
        .ok_or_else(|| format!("the {what} is missing"))
}

/// Return the names of the registered fields of a frustum table `&{ { "name" PTR } ... }`, in sequence.
fn registered(table: Option<&Item>) -> Result<Vec<String>, String> {
    let pairs = table.and_then(Item::items).ok_or("the frustum table is missing")?;
    let mut names = Vec::new();
    for pair in pairs {
        let fields = pair.items().ok_or("a field of the frustum table is not a group")?;
        let name = token(fields.first(), "field name")?.trim_matches('"');
        if token(fields.get(1), "field pointer")? != "NULL" {
            names.push(name.to_owned());
        }
    }
    Ok(names)
}

/// Return the profile whose base set is the registered fields `names`.
fn profile_of(names: &[String]) -> Result<Profile, String> {
    let set: BTreeSet<&str> = names.iter().map(String::as_str).collect();
    for (profile, base) in [
        (Profile::ComsolBatch, COMSOL_BATCH_CALLBACKS),
        (Profile::Comsol, COMSOL_CALLBACKS.as_slice()),
    ] {
        if set == base.iter().copied().collect::<BTreeSet<&str>>() {
            return Ok(profile);
        }
    }
    Err(format!(
        "the registered table ({} fields) is not the table of a profile of COMSOL: {names:?}",
        names.len()
    ))
}

impl Importer {
    /// Return a new id for the application pointer `app`.
    fn new_id(&mut self, app: &str) -> Result<u32, String> {
        if self.apps.contains_key(app) {
            return Err(format!("the application pointer {app} comes in a second add"));
        }
        self.last_id += 1;
        self.apps.insert(app.to_owned(), self.last_id);
        Ok(self.last_id)
    }

    /// Return the id of an application pointer.
    fn app(&self, item: Option<&Item>) -> Result<u32, String> {
        let pointer = token(item, "application pointer")?;
        self.apps
            .get(pointer)
            .copied()
            .ok_or_else(|| format!("the application pointer {pointer} has no add before it"))
    }

    /// Return the id of a node pointer.
    fn node(&self, item: Option<&Item>) -> Result<u32, String> {
        let pointer = token(item, "node pointer")?;
        self.nodes
            .get(pointer)
            .copied()
            .ok_or_else(|| format!("the node pointer {pointer} is not the result of an add"))
    }

    /// Return the answer map of the geometry, the dimension, or the pattern node `id`.
    fn answers(&mut self, id: u32) -> Result<&mut BTreeMap<String, EnumValue>, String> {
        match self.index.get(&id) {
            Some(&Slot::Geometry(index)) => Ok(&mut self.geometry[index].answers),
            Some(&Slot::Dimension(index)) => Ok(&mut self.dimensions[index].answers),
            Some(&Slot::Pattern(index)) => Ok(&mut self.patterns[index].answers),
            None => Err(format!("the id {id} is not a geometry, a dimension, or a pattern node")),
        }
    }

    /// Return the dimension `id`.
    fn dimension(&mut self, id: u32) -> Result<&mut DimensionSpec, String> {
        match self.index.get(&id) {
            Some(&Slot::Dimension(index)) => Ok(&mut self.dimensions[index]),
            _ => Err(format!("the id {id} is not a dimension")),
        }
    }

    /// Compare the multipliers of a `pattern_multiplier` or a `pattern_2d_multipliers` for the dimension `d` and its
    /// geometries `g1` and `g2` with the model of the oracle. For the sequence of the first two geometries of the
    /// dimension, the application of the oracle gives the multipliers of the scenario. For the opposite sequence, it
    /// gives their negative values (`multipliers` of [`crate::frustum`]). The first answer gives the multipliers of
    /// the scenario. A different answer after it is an error.
    fn multipliers(&mut self, d: u32, g1: u32, g2: u32, values: &[i32]) -> Result<(), String> {
        let dimension = self.dimension(d)?;
        let sign = match dimension.geometry.as_slice() {
            [first, second, ..] if (*first, *second) == (g1, g2) => 1,
            [first, second, ..] if (*first, *second) == (g2, g1) => -1,
            _ => {
                return Err(format!(
                    "the multipliers of the dimension {d} are for {g1} and {g2}, not its geometries"
                ));
            }
        };
        let values: Vec<i32> = values.iter().map(|m| sign * m).collect();
        if dimension.multipliers.is_empty() {
            dimension.multipliers = values;
        } else if dimension.multipliers != values {
            return Err(format!(
                "the multipliers of the dimension {d} are {values:?}, and the model has {:?}: the scenario format \
                 cannot express it",
                dimension.multipliers
            ));
        }
        Ok(())
    }

    /// Read one API entry and its callbacks, and add the steps of the entry.
    fn api(&mut self, entries: &[Entry], children: &[usize], entry: &Entry) -> Result<(), String> {
        let name = entry.name.as_str();
        let args = &entry.output;
        if self.deleted {
            return Err("an API entry after DCM_delete_dimension_system".to_owned());
        }
        match name {
            "DCM_dimension_system" => {
                let default = [Some("1e-08"), Some("999.99999999999989")];
                if [args.first(), args.get(1)].map(|item| item.and_then(Item::token)) != default {
                    return Err("the importer accepts only the default resolutions".to_owned());
                }
            }
            "DCM_register_frustum_functions" => {
                let profile = profile_of(&registered(entry.input.first())?)?;
                if self.profile.is_some_and(|known| known != profile) {
                    return Err("a second registration changes the table".to_owned());
                }
                self.profile = Some(profile);
            }
            // The runner deletes the system after the last step. Its callbacks (`erased_node`) need no step.
            "DCM_delete_dimension_system" => self.deleted = true,
            _ => {}
        }
        if SETUP.contains(&name) {
            return Ok(());
        }
        let step = match name {
            "DCM_set_option" => Some(Step::SetOption {
                option: EnumValue::Name(token(args.first(), "option")?.to_owned()),
            }),
            "DCM_set_option2" => Some(Step::SetOption2 {
                key: int(args.first())?,
                value: int(args.get(1))?,
            }),
            "DCM_add_g" => {
                let id = self.new_id(token(args.first(), "application pointer")?)?;
                self.callbacks(entries, children, Some(id))?;
                self.register_node(entry, id)?;
                Some(Step::Add { id })
            }
            "DCM_add_spline_g" => {
                let id = self.new_id(token(args.first(), "application pointer")?)?;
                let spline = self.spline_data(args.get(1))?;
                if token(args.get(2), "status")? != "&DCM_BS_STATUS_OK" {
                    return Err("the add of the spline does not give DCM_BS_STATUS_OK".to_owned());
                }
                self.callbacks(entries, children, None)?;
                self.add_geometry(id, Shape::Spline(spline), Vec::new())?;
                self.register_node(entry, id)?;
                Some(Step::Add { id })
            }
            "DCM_add_pattern" | "DCM_add_pattern_2d" => {
                let id = self.new_id(token(args.first(), "application pointer")?)?;
                let kind = if name == "DCM_add_pattern" {
                    PatternKind::Pattern
                } else {
                    PatternKind::Pattern2d
                };
                let geometry = args[1..]
                    .iter()
                    .map(|item| self.node(Some(item)))
                    .collect::<Result<Vec<_>, _>>()?;
                if geometry.len() != kind.geometry_count() {
                    return Err(format!("{name} has {} geometries", geometry.len()));
                }
                self.index.insert(id, Slot::Pattern(self.patterns.len()));
                self.patterns.push(PatternSpec {
                    id,
                    kind,
                    geometry,
                    start: Vec::new(),
                    matrix: None,
                    answers: BTreeMap::new(),
                });
                self.callbacks(entries, children, None)?;
                self.register_node(entry, id)?;
                Some(Step::Add { id })
            }
            "DCM_add_d" | "DCM_add_d3" | "DCM_add_d4" | "DCM_add_r" => {
                let id = self.new_id(token(args.first(), "application pointer")?)?;
                let geometry = args[1..]
                    .iter()
                    .map(|item| self.node(Some(item)))
                    .collect::<Result<Vec<_>, _>>()?;
                self.index.insert(id, Slot::Dimension(self.dimensions.len()));
                self.dimensions.push(DimensionSpec {
                    id,
                    d_type: EnumValue::Int(-1),
                    value: 0.0,
                    geometry,
                    answers: BTreeMap::new(),
                    multipliers: Vec::new(),
                    help_parameters: BTreeMap::new(),
                    parameters: None,
                    help_points: BTreeMap::new(),
                    direction: None,
                });
                self.values.insert(id, None);
                self.callbacks(entries, children, None)?;
                if self.dimension(id)?.d_type == EnumValue::Int(-1) {
                    return Err(format!("the add of the dimension {id} gives no dimension_type"));
                }
                self.register_node(entry, id)?;
                Some(Step::Add { id })
            }
            "DCM_fix" => Some(Step::Fix {
                id: self.node(args.first())?,
            }),
            "DCM_reset" => Some(Step::Reset {
                n: match token(args.first(), "argument")? {
                    "FALSE" => 0,
                    "TRUE" => 1,
                    other => return Err(format!("the argument {other} of DCM_reset is not TRUE or FALSE")),
                },
            }),
            "DCM_re_evaluate" => {
                let pattern: Vec<&str> = args.iter().filter_map(Item::token).collect();
                let flag = match pattern.as_slice() {
                    ["0", "NULL", "TRUE", "DCM_STANDARD_SOLVE"] => 1,
                    ["0", "NULL", "FALSE", "DCM_STANDARD_SOLVE"] => 0,
                    _ => return Err(format!("the importer has no step for DCM_re_evaluate {pattern:?}")),
                };
                Some(Step::ReEvaluate { flag })
            }
            "DCM_constraint_balance" => Some(Step::ConstraintBalance),
            "DCM_undo_evaluation" => Some(Step::UndoEvaluation {
                mode: EnumValue::Name(token(args.first(), "mode")?.to_owned()),
            }),
            _ if name.starts_with("DCM_status_") => Some(Step::Status {
                id: self.node(args.first())?,
            }),
            "DCM_add_v" | "DCM_add_vd" | "DCM_add_vr" => Some(self.add_variable(entries, children, entry)?),
            "DCM_add_e" => Some(self.add_equation(entries, children, entry)?),
            "DCM_add_v_to_e" | "DCM_add_g_to_e" => Some(self.add_term(entries, children, entry)?),
            "DCM_erase_g" | "DCM_erase_d" | "DCM_erase_r" | "DCM_erase_v" | "DCM_erase_e" | "DCM_erase_p" => {
                let id = self.node(args.first())?;
                self.nodes.retain(|_, known| *known != id);
                Some(Step::Erase { id })
            }
            "DCM_value" => Some(Step::Value {
                id: self.node(args.first())?,
            }),
            "DCM_spline_evaluator" => Some(Step::SplineEvaluator {
                geometry: self.node(args.first())?,
                parameter: number(args.get(1))?,
                derivatives: int(args.get(2))?,
                side: EnumValue::Name(token(args.get(3), "discontinuity side")?.to_owned()),
            }),
            _ => return Err(format!("the importer has no rule for the API entry {name}")),
        };
        if !matches!(
            name,
            "DCM_add_g"
                | "DCM_add_spline_g"
                | "DCM_add_pattern"
                | "DCM_add_pattern_2d"
                | "DCM_add_d"
                | "DCM_add_d3"
                | "DCM_add_d4"
                | "DCM_add_r"
                | "DCM_add_v"
                | "DCM_add_vd"
                | "DCM_add_vr"
                | "DCM_add_e"
                | "DCM_add_v_to_e"
                | "DCM_add_g_to_e"
        ) {
            self.callbacks(entries, children, None)?;
        }
        if let Some(step) = step {
            self.steps.push(step);
            self.counts[0] += 1;
        }
        Ok(())
    }

    /// Forget the node pointer and the application pointer of an `erased_node ( TYPE node app )`.
    ///
    /// COMSOL erases the nodes of a feature before it builds the feature again. Then it gives the same application
    /// pointers to the new adds, and the library can give the same node pointers. Thus a subsequent add of the
    /// pointer gets a new id, and the scenario has a new node for it.
    fn forget(&mut self, args: &[Item]) -> Result<(), String> {
        self.nodes.remove(token(args.get(1), "node pointer")?);
        self.apps.remove(token(args.get(2), "application pointer")?);
        Ok(())
    }

    /// Add the geometry `id` with its shape and the answers of the queries of its add to the scenario and to the model.
    fn add_geometry(&mut self, id: u32, shape: Shape, answers: Vec<(String, EnumValue)>) -> Result<(), String> {
        self.index.insert(id, Slot::Geometry(self.geometry.len()));
        self.geometry.push(GeometrySpec {
            id,
            shape: shape.clone(),
            answers: BTreeMap::new(),
            values: BTreeMap::new(),
        });
        self.shapes.insert(id, shape);
        for (name, value) in answers {
            self.answers(id)?.insert(name, value);
        }
        Ok(())
    }

    /// Read the `DCM_bs_data` of the second line of a `DCM_add_spline_g`. The data has the mask, the second mask (an
    /// output, which must be empty), and one item for each bit of the mask. The journal writer (0x669930) writes the
    /// items in the sequence of the bits. O(n) in the items.
    ///
    /// The result must give the same data to the runner. Thus these conditions are necessary, and a different data
    /// is an error:
    ///
    /// - The mask of [`SplineSpec::mask`] is the mask of the journal.
    /// - The rationality agrees with the weights.
    /// - Each count agrees with its arrays.
    /// - Each v node is null.
    fn spline_data(&self, item: Option<&Item>) -> Result<SplineSpec, String> {
        let items = item.and_then(Item::items).ok_or("the spline data is missing")?;
        let mask = mask_bits(items.first())?;
        let bad = mask_bits(items.get(1))?;
        if bad != 0 {
            return Err(format!("the second mask of the spline data is {bad:#x}, not 0"));
        }
        let mut fields = items.get(2..).unwrap_or_default().iter();
        let mut spline = SplineSpec {
            rigidity: EnumValue::Name("DCM_BS_RIGIDITY_RIGID".to_owned()),
            periodic: false,
            dependence: None,
            parameterisation: None,
            degree: 0,
            knots: Vec::new(),
            control_points: Vec::new(),
            control_nodes: Vec::new(),
            weights: Vec::new(),
            interpolation: Vec::new(),
            period_end: None,
        };
        let (mut rational, mut cp_n) = (false, None);
        let mut conditions = Conditions::default();
        for bit in (0..25).map(|shift| 1_u32 << shift).filter(|bit| mask & bit != 0) {
            let field = fields.next();
            let name = || token(field, "field of the spline data").map(|name| EnumValue::Name(name.to_owned()));
            match bit {
                0x1 => spline.rigidity = name()?,
                0x2 => spline.periodic = flag(field, "DCM_BS_PERIODICITY_PER", "DCM_BS_PERIODICITY_NON_PER")?,
                0x4 => rational = flag(field, "DCM_BS_RATIONALITY_RAT", "DCM_BS_RATIONALITY_NON_RAT")?,
                0x8 => spline.dependence = Some(name()?),
                0x20 => spline.parameterisation = Some(name()?),
                0x40 => spline.degree = int(field)?,
                0x80 => spline.knots = numbers(field)?,
                0x100 => cp_n = Some(count(field)?),
                0x200 => {
                    let pointers = field.and_then(Item::items).ok_or("the control nodes are missing")?;
                    spline.control_nodes = pointers.iter().map(|p| self.node(Some(p))).collect::<Result<_, _>>()?;
                }
                0x400 => spline.control_points = pairs(&numbers(field)?)?,
                0x800 => spline.weights = numbers(field)?,
                0x2000 => conditions.n = Some(count(field)?),
                0x4000 => conditions.nodes = Some(self.condition_nodes(field)?),
                0x8000 => conditions.v_nodes = Some(names(field)?),
                0x1_0000 => conditions.vectors = Some(pairs(&numbers(field)?)?),
                0x2_0000 => conditions.parameters = Some(numbers(field)?),
                0x4_0000 => conditions.types = Some(names(field)?),
                0x10_0000 => conditions.durations = Some(names(field)?),
                _ => {
                    return Err(format!(
                        "the importer has no rule for the field {bit:#x} of the spline data"
                    ));
                }
            }
        }
        if fields.next().is_some() {
            return Err("the spline data has more items than the bits of its mask".to_owned());
        }
        spline.interpolation = conditions.specs()?;
        let express = |what: &str| format!("the spline data has {what}: the scenario format cannot express it");
        if rational == spline.weights.is_empty() {
            return Err(express("a rationality that does not agree with its weights"));
        }
        if cp_n.is_some_and(|n| n != spline.control_count()) {
            return Err(express("a cp_n that does not agree with its control points"));
        }
        if spline.mask() != mask {
            return Err(express(&format!(
                "the mask {mask:#x}, and the runner gives {:#x}",
                spline.mask()
            )));
        }
        Ok(spline)
    }

    /// Return the ids of the g nodes of the interpolation conditions, with `None` for `NULL`. O(n) in the nodes.
    fn condition_nodes(&self, field: Option<&Item>) -> Result<Vec<Option<u32>>, String> {
        let pointers = field
            .and_then(Item::items)
            .ok_or("the interpolation nodes are missing")?;
        pointers
            .iter()
            .map(|p| match p.token() {
                Some("NULL") => Ok(None),
                _ => self.node(Some(p)).map(Some),
            })
            .collect()
    }

    /// Compare an answer of `dimension_parameter` for the dimension `d` on the geometry `g` with the model of the
    /// oracle. The first answer for the pair gives the help parameter of the scenario. `dimension_parameter_update`
    /// changes the model.
    ///
    /// COMSOL gives the help parameter of its feature. That value can be different in the last bits from the value of
    /// the last `dimension_parameter_update`. A different answer at the first read of the pair in a call gives a
    /// `set_help_parameter` before the step. A different answer after a read or an update of the pair in the same
    /// call is an error.
    fn help_parameter(&mut self, call: &mut Call, d: u32, g: u32, value: f64) -> Result<(), String> {
        let read_before = !call.parameters_read.insert((d, g));
        match self.parameters.get(&(d, g)).copied() {
            None => {
                self.parameters.insert((d, g), value);
                self.dimension(d)?.help_parameters.insert(g, value);
                Ok(())
            }
            Some(known) if known.to_bits() == value.to_bits() => Ok(()),
            Some(_) if !read_before && !call.parameters_updated.contains(&(d, g)) => {
                call.parameters.push((d, g, value));
                self.parameters.insert((d, g), value);
                Ok(())
            }
            Some(known) => Err(format!(
                "dimension_parameter of the dimension {d} on {g} gives {value}, and the model has {known}: the \
                 scenario format cannot express it"
            )),
        }
    }

    /// Keep the node pointer that an add gives. A null result gives no node.
    fn register_node(&mut self, entry: &Entry, id: u32) -> Result<(), String> {
        let pointer = entry.result_token().ok_or("the add has no result")?;
        if pointer != "NULL" {
            self.nodes.insert(pointer.to_owned(), id);
        }
        Ok(())
    }

    /// Read a `DCM_add_v`, `DCM_add_vd`, or `DCM_add_vr` and its callbacks, and add the variable to the scenario.
    ///
    /// The runner calls `DCM_add_vr` for a dimension on one geometry and `DCM_add_vd` for a dimension on two or more
    /// geometries. Thus a different entry for the dimension is an error.
    fn add_variable(&mut self, entries: &[Entry], children: &[usize], entry: &Entry) -> Result<Step, String> {
        let args = &entry.output;
        let id = self.new_id(token(args.first(), "application pointer")?)?;
        let dimension = if entry.name == "DCM_add_v" {
            None
        } else {
            let dimension = self.node(args.get(1))?;
            let count = self.dimension(dimension)?.geometry.len();
            let expected = if count == 1 { "DCM_add_vr" } else { "DCM_add_vd" };
            if entry.name != expected {
                return Err(format!(
                    "{} on the dimension {dimension} of {count} geometries: the runner calls {expected}",
                    entry.name
                ));
            }
            Some(dimension)
        };
        self.variable_index.insert(id, self.variables.len());
        self.variables.push(VariableSpec {
            id,
            dimension,
            value: 0.0,
            answers: BTreeMap::new(),
            values: BTreeMap::new(),
        });
        self.variable_values.insert(id, None);
        self.callbacks(entries, children, None)?;
        self.register_node(entry, id)?;
        Ok(Step::Add { id })
    }

    /// Read a `DCM_add_e` and its callbacks, and add the equation to the scenario.
    fn add_equation(&mut self, entries: &[Entry], children: &[usize], entry: &Entry) -> Result<Step, String> {
        let id = self.new_id(token(entry.output.first(), "application pointer")?)?;
        self.equation_index.insert(id, self.equations.len());
        self.equations.push(EquationSpec {
            id,
            e_type: EnumValue::Name("DCM_LINEAR_EQUATION".to_owned()),
            constant: 0.0,
            terms: Vec::new(),
            values: BTreeMap::new(),
        });
        self.callbacks(entries, children, None)?;
        self.register_node(entry, id)?;
        Ok(Step::Add { id })
    }

    /// Read a `DCM_add_v_to_e` or `DCM_add_g_to_e` and its callbacks, and add the term to its equation.
    ///
    /// COMSOL gives the term the application pointer of the equation. Then the term gets a new id with no pointer of
    /// its own, and [`TermSpec::equation_pointer`] tells the runner to use the pointer of the equation.
    fn add_term(&mut self, entries: &[Entry], children: &[usize], entry: &Entry) -> Result<Step, String> {
        let args = &entry.output;
        let pointer = token(args.first(), "application pointer")?;
        let equation = self.node(args.get(1))?;
        let node = self.node(args.get(2))?;
        let &index = self
            .equation_index
            .get(&equation)
            .ok_or_else(|| format!("the node {equation} is not an equation"))?;
        let equation_pointer = self.apps.get(pointer) == Some(&equation);
        let id = if equation_pointer {
            self.last_id += 1;
            self.last_id
        } else {
            self.new_id(pointer)?
        };
        let terms = &mut self.equations[index].terms;
        self.term_index.insert(id, (index, terms.len()));
        terms.push(TermSpec {
            id,
            node,
            coefficient: 0.0,
            equation_pointer,
        });
        self.callbacks(entries, children, None)?;
        Ok(Step::Add { id })
    }

    /// Return the equation `id`.
    fn equation(&mut self, id: u32) -> Result<&mut EquationSpec, String> {
        let &index = self
            .equation_index
            .get(&id)
            .ok_or_else(|| format!("the id {id} is not an equation"))?;
        Ok(&mut self.equations[index])
    }

    /// Return the term of the pointers of `equation_coefficient_value`, as the function `coefficient` of
    /// [`crate::frustum`] finds it: the first term among `ids`, or else the first term of an equation among `ids` whose
    /// node is among `ids`. O(n) in the terms of the equation.
    fn term_of(&mut self, ids: &[u32]) -> Result<&mut TermSpec, String> {
        let found = ids.iter().find_map(|id| self.term_index.get(id).copied()).or_else(|| {
            ids.iter().find_map(|id| {
                let &index = self.equation_index.get(id)?;
                let position = self.equations[index]
                    .terms
                    .iter()
                    .position(|term| ids.contains(&term.node))?;
                Some((index, position))
            })
        });
        let (index, position) = found.ok_or_else(|| format!("the pointers {ids:?} give no term"))?;
        Ok(&mut self.equations[index].terms[position])
    }

    /// Keep the first answer of a callback for an equation or a term, or compare a subsequent answer with it. `first`
    /// is `true` for the first answer of the callback `key.1` for the node `key.0`. `field` is the field of the
    /// scenario that the answer sets, and `same` compares two answers. A different answer is an error, because the
    /// scenario format has no step that changes an equation.
    fn equation_answer<T: fmt::Debug>(
        first: bool,
        key: (u32, &str),
        field: &mut T,
        answer: T,
        same: impl Fn(&T, &T) -> bool,
    ) -> Result<(), String> {
        if first {
            *field = answer;
            return Ok(());
        }
        if same(field, &answer) {
            return Ok(());
        }
        Err(format!(
            "{} of the node {} gives {answer:?}, and the model has {field:?}: the scenario format cannot express it",
            key.1, key.0
        ))
    }

    /// Compare an answer of `equation_constant_value` with the model of the oracle. The first answer gives the constant
    /// of the scenario. A different answer in a subsequent call gives a `set_constant` before the step, because COMSOL
    /// keeps the value of a feature (for example the distance of a chamfer) in the constant. A change inside one call
    /// is an error.
    fn constant_answer(&mut self, call: &mut Call, id: u32, value: f64) -> Result<(), String> {
        let read_before = !call.constants_read.insert(id);
        match self.constants.get(&id).copied() {
            None => {
                self.equation(id)?.constant = value;
                self.constants.insert(id, value);
                Ok(())
            }
            Some(known) if known.to_bits() == value.to_bits() => Ok(()),
            Some(_) if !read_before => {
                self.constants.insert(id, value);
                call.constants.push(id);
                Ok(())
            }
            Some(known) => Err(format!(
                "the constant of the equation {id} changes from {known} to {value} inside one call: the scenario \
                 format cannot express it"
            )),
        }
    }

    /// Compare an answer of `variable_start_value` with the model of the oracle. The first answer before an output of
    /// the variable gives the value of the scenario. A different answer after that is an error.
    fn variable_answer(&mut self, id: u32, value: f64) -> Result<(), String> {
        let known = self
            .variable_values
            .get_mut(&id)
            .ok_or_else(|| format!("variable_start_value of {id}, which is not a variable"))?;
        match *known {
            None => {
                *known = Some(value);
                self.variables[self.variable_index[&id]].value = value;
                Ok(())
            }
            Some(model) if model.to_bits() == value.to_bits() => Ok(()),
            Some(model) => Err(format!(
                "variable_start_value of the variable {id} gives {value}, and the model has {model}: the scenario \
                 format cannot express it"
            )),
        }
    }

    /// Read the callbacks of one API call. Put the edits that the call needs before its step, and add a new geometry.
    fn callbacks(&mut self, entries: &[Entry], children: &[usize], adding: Option<u32>) -> Result<(), String> {
        let mut call = Call {
            adding,
            ..Call::default()
        };
        for &child in children {
            let profile = self
                .profile
                .ok_or("a callback comes before the registration of the table")?;
            let entry = &entries[child];
            let short = entry.name.strip_prefix("DCM_").unwrap_or(&entry.name);
            if entry.default {
                if in_base_set(profile, short) {
                    return Err(format!(
                        "the library uses its default for {short}, which the profile registers"
                    ));
                }
                self.counts[3] += 1;
                continue;
            }
            if !in_base_set(profile, short) {
                return Err(format!("the callback {short} is not in the profile {profile:?}"));
            }
            self.counts[2] += 1;
            self.callback(&mut call, short, entry)
                .map_err(|cause| format!("{cause} (callback at journal line {})", entry.line))?;
        }
        if let Some(id) = adding {
            let answers = std::mem::take(&mut call.builder.answers);
            self.add_geometry(id, call.builder.shape()?, answers)?;
        }
        let edits: Vec<Step> = std::mem::take(&mut call.shapes)
            .into_iter()
            .map(|(id, shape)| Step::SetShape { id, shape })
            .chain(
                call.values
                    .iter()
                    .filter_map(|&id| self.values[&id].map(|value| Step::SetValue { id, value })),
            )
            .chain(
                call.help_points
                    .iter()
                    .map(|&(dimension, geometry, point)| Step::SetHelpPoint {
                        dimension,
                        geometry,
                        point,
                    }),
            )
            .chain(call.constants.iter().map(|&id| Step::SetConstant {
                id,
                value: self.constants[&id],
            }))
            .chain(
                call.parameters
                    .iter()
                    .map(|&(dimension, geometry, value)| Step::SetHelpParameter {
                        dimension,
                        geometry,
                        value,
                    }),
            )
            .collect();
        self.counts[1] += edits.len();
        self.steps.extend(edits);
        Ok(())
    }

    /// Read one callback of a call.
    fn callback(&mut self, call: &mut Call, name: &str, entry: &Entry) -> Result<(), String> {
        let args = &entry.output;
        let result = entry.result_token();
        if let Some(part) = Part::of(name) {
            let (values, app) = if part == Part::Radius {
                (vec![number(entry.result.first())?], args.first())
            } else {
                (numbers(args.first())?, args.get(1))
            };
            let id = self.app(app)?;
            return self.read_part(call, id, part, &values);
        }
        match name {
            "g_identify" => {
                let id = self.app(args.first())?;
                let kind = result.ok_or("g_identify has no result")?;
                if call.adding == Some(id) && !self.shapes.contains_key(&id) {
                    call.builder.kind = Some(kind.to_owned());
                }
            }
            "dimension_type" => {
                let id = self.app(args.first())?;
                let kind = EnumValue::Name(result.ok_or("dimension_type has no result")?.to_owned());
                let dimension = self.dimension(id)?;
                if dimension.d_type == EnumValue::Int(-1) {
                    dimension.d_type = kind;
                } else if dimension.d_type != kind {
                    return Err(format!("the type of the dimension {id} changes"));
                }
            }
            "dimension_value" => {
                let id = self.app(args.first())?;
                let value = number(entry.result.first())?;
                match self
                    .values
                    .get(&id)
                    .copied()
                    .ok_or("dimension_value of a node that is not a dimension")?
                {
                    None => {
                        self.values.insert(id, Some(value));
                        self.dimension(id)?.value = value;
                    }
                    Some(known) if known.to_bits() == value.to_bits() => {}
                    Some(_) if call.values.contains(&id) => {
                        return Err(format!("the value of the dimension {id} changes inside one call"));
                    }
                    Some(_) => {
                        self.values.insert(id, Some(value));
                        call.values.push(id);
                    }
                }
            }
            "dimension_point" => self.help_point(call, entry)?,
            "dimension_point_update" => {
                let (d, g) = (self.app(args.get(1))?, self.app(args.get(2))?);
                let point = numbers(args.first())?;
                if let Some(known) = self.help.get_mut(&(d, g)) {
                    *known = [point[0], point[1]];
                    call.updated.insert((d, g));
                }
            }
            "transform" => {
                let m: [f64; 9] = numbers(args.first())?
                    .try_into()
                    .map_err(|_| "the transform has not nine values")?;
                let id = self.app(args.get(1))?;
                let shape = self.shapes.get_mut(&id).ok_or("a transform of a node with no shape")?;
                transform_shape(shape, &m);
                call.touched.insert(id);
            }
            "set_radius" => {
                let value = number(args.first())?;
                let id = self.app(args.get(1))?;
                match self.shapes.get_mut(&id) {
                    Some(Shape::Circle { radius, .. }) => *radius = value,
                    _ => return Err(format!("set_radius of {id}, which is not a circle")),
                }
                call.touched.insert(id);
            }
            "variable_start_value" => {
                let id = self.app(args.first())?;
                self.variable_answer(id, number(entry.result.first())?)?;
            }
            "variable_new_value" => {
                let id = self.app(args.get(1))?;
                let value = number(args.first())?;
                *self
                    .variable_values
                    .get_mut(&id)
                    .ok_or_else(|| format!("variable_new_value of {id}, which is not a variable"))? = Some(value);
            }
            "equation_type" => {
                let key = (self.app(args.first())?, "equation_type");
                let kind = EnumValue::Name(result.ok_or("equation_type has no result")?.to_owned());
                let first = self.answered.insert(key);
                let field = &mut self.equation(key.0)?.e_type;
                Self::equation_answer(first, key, field, kind, |a, b| a == b)?;
            }
            "equation_constant_value" => {
                let id = self.app(args.first())?;
                self.constant_answer(call, id, number(entry.result.first())?)?;
            }
            "equation_coefficient_value" => {
                let ids: Vec<u32> = args.iter().filter_map(|item| self.app(Some(item)).ok()).collect();
                let value = number(entry.result.first())?;
                let key = (self.term_of(&ids)?.id, "equation_coefficient_value");
                let first = self.answered.insert(key);
                let field = &mut self.term_of(&ids)?.coefficient;
                Self::equation_answer(first, key, field, value, |a, b| a.to_bits() == b.to_bits())?;
            }
            "erased_node" => self.forget(args)?,
            "dimension_parameter" => {
                let (d, g) = (self.app(args.first())?, self.app(args.get(1))?);
                self.help_parameter(call, d, g, number(entry.result.first())?)?;
            }
            "dimension_parameter_update" => {
                let value = number(args.first())?;
                let (d, g) = (self.app(args.get(1))?, self.app(args.get(2))?);
                self.parameters.insert((d, g), value);
                call.parameters_updated.insert((d, g));
            }
            // The application of the oracle keeps no data of a spline of nodes. The library moves its nodes.
            "spline_changed" => {}
            "pattern_multiplier" => {
                let (d, g1, g2) = (self.app(args.first())?, self.app(args.get(1))?, self.app(args.get(2))?);
                self.multipliers(d, g1, g2, &[int(entry.result.first())?])?;
            }
            "pattern_2d_multipliers" => {
                let (d, g1, g2) = (self.app(args.first())?, self.app(args.get(1))?, self.app(args.get(2))?);
                let out = |item: Option<&Item>| {
                    let text = token(item, "multiplier")?;
                    let value = Item::Token(text.trim_start_matches('&').to_owned());
                    int(Some(&value))
                };
                self.multipliers(d, g1, g2, &[out(args.get(3))?, out(args.get(4))?])?;
            }
            // The application of the oracle records the solved values of a pattern, and keeps no value.
            "pattern_value_update" | "pattern_2d_value_update" => {}
            "directed_distance" => {
                let id = self.app(args.first())?;
                let direction = match result {
                    Some("DCM_NOT_DIRECTED") => None,
                    Some("DCM_FIXED_DIRECTION") => Some(
                        pairs(&numbers(args.get(1))?)?
                            .first()
                            .copied()
                            .ok_or("directed_distance gives DCM_FIXED_DIRECTION with no direction")?,
                    ),
                    _ => {
                        return Err(format!(
                            "the importer has no rule for directed_distance with {result:?}"
                        ));
                    }
                };
                let first = self.answered.insert((id, "directed_distance"));
                let field = &mut self.dimension(id)?.direction;
                Self::equation_answer(first, (id, "directed_distance"), field, direction, |a, b| {
                    a.map(|v| v.map(f64::to_bits)) == b.map(|v| v.map(f64::to_bits))
                })?;
            }
            "abort_dcm" if result == Some("FALSE") => {}
            // The library gives a null output for a geometry with no half space, for example a point.
            "dimension_half_space"
                if args.get(3..).is_some_and(|outputs| {
                    outputs
                        .iter()
                        .all(|item| matches!(item.token(), Some("&DCM_HALF_SPACE_NOT_SPECIFIED" | "NULL")))
                }) => {}
            _ if QUERIES.contains(&name) => {
                let id = self.app(args.first())?;
                let answer = EnumValue::Name(result.ok_or("the query has no result")?.to_owned());
                if call.adding == Some(id) && !self.shapes.contains_key(&id) {
                    call.builder.answers.push((name.to_owned(), answer));
                    return Ok(());
                }
                let answers = self.answers(id)?;
                match answers.get(name) {
                    Some(known) if *known != answer => {
                        return Err(format!("the answer of {name} for the node {id} changes"));
                    }
                    Some(_) => {}
                    None => {
                        answers.insert(name.to_owned(), answer);
                    }
                }
            }
            _ => {
                return Err(format!(
                    "the importer has no rule for the callback {name} with the result {result:?}"
                ));
            }
        }
        Ok(())
    }

    /// Read one `dimension_point` callback: keep a help point of its first `DCM_TRUE`.
    ///
    /// COMSOL gives the help point of its feature. That point can be different in the last bits from the point of the
    /// last `dimension_point_update`. A different point of a subsequent call gives a `set_help_point` before the step.
    /// A change inside one call after an update of the same pair is an error.
    fn help_point(&mut self, call: &mut Call, entry: &Entry) -> Result<(), String> {
        let args = &entry.output;
        let (d, g) = (self.app(args.get(1))?, self.app(args.get(2))?);
        let known = self.help.get(&(d, g)).copied();
        let first = self.asked.insert((d, g));
        let read_before = !call.points_read.insert((d, g));
        let same = |point: [f64; 2], values: &[f64]| {
            values.len() == 2 && values.iter().zip(point).all(|(a, b)| a.to_bits() == b.to_bits())
        };
        match (entry.result_token(), known) {
            (Some("FALSE"), None) => Ok(()),
            (Some("TRUE"), Some(point)) if same(point, &numbers(args.first())?) => Ok(()),
            (Some("TRUE"), None) if first => {
                let values = numbers(args.first())?;
                let point = [values[0], values[1]];
                self.help.insert((d, g), point);
                self.dimension(d)?.help_points.insert(g, point);
                Ok(())
            }
            (Some("TRUE"), _) if !read_before && !call.updated.contains(&(d, g)) => {
                let values = numbers(args.first())?;
                let point: [f64; 2] = values.try_into().map_err(|_| "the help point has not two values")?;
                if call.help_points.iter().any(|&(d2, g2, _)| (d2, g2) == (d, g)) {
                    return Err(format!(
                        "the help point of the dimension {d} on {g} changes two times inside one call"
                    ));
                }
                call.help_points.push((d, g, point));
                self.help.insert((d, g), point);
                Ok(())
            }
            (result, _) => Err(format!(
                "dimension_point of the dimension {d} on {g} gives {result:?}, and the model has {known:?}: the \
                 scenario format cannot express it"
            )),
        }
    }

    /// Compare one part of a geometry with the model, and keep a change for a `set_shape` before the step.
    fn read_part(&mut self, call: &mut Call, id: u32, part: Part, values: &[f64]) -> Result<(), String> {
        if call.adding == Some(id) && !self.shapes.contains_key(&id) {
            call.builder.parts.push((part, values.to_vec()));
            return Ok(());
        }
        let shape = self
            .shapes
            .get_mut(&id)
            .ok_or_else(|| format!("{part:?} of {id}, which is not a geometry"))?;
        let known = part
            .get(shape)
            .ok_or_else(|| format!("{part:?} does not apply to the geometry {id}"))?;
        let same = known.len() == values.len() && known.iter().zip(values).all(|(a, b)| a.to_bits() == b.to_bits());
        if same {
            return Ok(());
        }
        if call.touched.contains(&id) {
            return Err(format!(
                "the geometry {id} changes inside one call after an output: the scenario format cannot express it"
            ));
        }
        part.set(shape, values);
        match call.shapes.iter_mut().find(|(known, _)| *known == id) {
            Some((_, edited)) => *edited = shape.clone(),
            None => call.shapes.push((id, shape.clone())),
        }
        Ok(())
    }
}

/// Return the integer of a token, or an error.
fn int(item: Option<&Item>) -> Result<i32, String> {
    let token = token(item, "integer")?;
    token
        .parse::<i32>()
        .map_err(|_| format!("the token {token} is not an integer"))
}

/// Return the count of a token: an integer that is not negative.
fn count(item: Option<&Item>) -> Result<usize, String> {
    let value = int(item)?;
    usize::try_from(value).map_err(|_| format!("the count {value} is negative"))
}

/// Return `true` for the token `yes` and `false` for the token `no`, or an error for a different token.
fn flag(item: Option<&Item>, yes: &str, no: &str) -> Result<bool, String> {
    match token(item, "flag")? {
        value if value == yes => Ok(true),
        value if value == no => Ok(false),
        other => Err(format!("the token {other} is not {yes} or {no}")),
    }
}

/// Return the tokens of a group, for example the names of `[ DCM_BS_ITYPE_G_COI DCM_BS_ITYPE_G_COI ]`.
fn names(item: Option<&Item>) -> Result<Vec<String>, String> {
    let items = item.and_then(Item::items).ok_or("a group of names is missing")?;
    items
        .iter()
        .map(|inner| token(Some(inner), "name").map(str::to_owned))
        .collect()
}

/// Return the (x, y) pairs of a flat sequence of values. O(n) in the values.
fn pairs(values: &[f64]) -> Result<Vec<[f64; 2]>, String> {
    if values.len() % 2 != 0 {
        return Err(format!("{} values are not (x, y) pairs", values.len()));
    }
    Ok(values.chunks_exact(2).map(|pair| [pair[0], pair[1]]).collect())
}

/// Return the bits of a `DCM_bs_data_mask` group: the member names with `|` between them, for example
/// `[ DCM_BS_RIGIDITY | DCM_BS_DEGREE ]`. An empty group gives 0. O(n) in the names.
fn mask_bits(item: Option<&Item>) -> Result<u32, String> {
    let items = item.and_then(Item::items).ok_or("a mask is missing")?;
    let mut mask = 0;
    for name in items.iter().filter_map(Item::token).filter(|name| *name != "|") {
        let value = spec::value_of("DCM_bs_data_mask", name).map_err(|error| error.to_string())?;
        mask |= u32::try_from(value).map_err(|_| format!("the mask member {name} is not a bit"))?;
    }
    Ok(mask)
}

/// The interpolation arrays of a `DCM_bs_data`, as the journal gives them: one array for each mask bit.
#[derive(Default)]
struct Conditions {
    /// `interp_n`
    n: Option<usize>,
    /// The g nodes, `None` for `NULL`
    nodes: Option<Vec<Option<u32>>>,
    /// The v nodes: two for each condition
    v_nodes: Option<Vec<String>>,
    /// The vectors: one (x, y) pair for each condition
    vectors: Option<Vec<[f64; 2]>>,
    /// The parameters
    parameters: Option<Vec<f64>>,
    /// The `DCM_bs_itype` names
    types: Option<Vec<String>>,
    /// The `DCM_bs_iduration` names
    durations: Option<Vec<String>>,
}

impl Conditions {
    /// Return the conditions of the arrays. No `interp_n` gives no conditions. O(n) in the conditions.
    ///
    /// The runner gives all six arrays and two null v nodes for each condition. Thus a missing array is an error. A
    /// count that does not agree and a v node that is not null are also errors.
    fn specs(self) -> Result<Vec<InterpolationSpec>, String> {
        let Some(n) = self.n else {
            return Ok(Vec::new());
        };
        let express = |what: &str| format!("the interpolation data has {what}: the scenario format cannot express it");
        let (Some(nodes), Some(v_nodes), Some(vectors), Some(parameters), Some(types), Some(durations)) = (
            self.nodes,
            self.v_nodes,
            self.vectors,
            self.parameters,
            self.types,
            self.durations,
        ) else {
            return Err(express("not all six arrays of the runner"));
        };
        let counts = [
            nodes.len(),
            vectors.len(),
            parameters.len(),
            types.len(),
            durations.len(),
        ];
        if counts.iter().any(|&len| len != n) || v_nodes.len() != 2 * n {
            return Err(express(&format!(
                "counts {counts:?} and {} v nodes for {n} conditions",
                v_nodes.len()
            )));
        }
        if v_nodes.iter().any(|v| v != "NULL") {
            return Err(express("a v node that is not NULL"));
        }
        let conditions = nodes
            .into_iter()
            .zip(vectors)
            .zip(parameters)
            .zip(types.into_iter().zip(durations));
        Ok(conditions
            .map(|(((node, vector), parameter), (kind, duration))| InterpolationSpec {
                node,
                vector,
                parameter,
                kind: EnumValue::Name(kind),
                duration: EnumValue::Name(duration),
            })
            .collect())
    }
}

/// Make a scenario from the journal `text` of one dimension system.
///
/// The ids of the scenario are the sequence of the adds, from 1. O(n) in the entries, plus O(m) for each read of a
/// geometry with m parts.
///
/// # Errors
///
/// If the journal is not correct, if it starts with a model that is not empty, or if it has an entry or a change
/// that the scenario format cannot express. The text gives the line of the journal.
pub fn import(text: &str, name: &str, description: &str) -> Result<Import, Error> {
    if text.lines().any(|line| line.trim_end() == NOT_EMPTY_COMMENT) {
        return Err(Error::new(
            "the journal starts with nodes in the model: open it before the first add",
        ));
    }
    let entries = parse_journal(text)?;
    let mut children: Vec<Vec<usize>> = vec![Vec::new(); entries.len()];
    for (index, entry) in entries.iter().enumerate() {
        match entry.parent {
            Some(parent) if entries[parent].parent.is_some() => {
                return Err(Error::new(format!(
                    "journal line {}: a callback inside a callback",
                    entry.line
                )));
            }
            Some(parent) => children[parent].push(index),
            None if entry.system.is_none() => {
                return Err(Error::new(format!(
                    "journal line {}: a callback outside an API call",
                    entry.line
                )));
            }
            None => {}
        }
    }
    let mut importer = Importer::default();
    for (index, entry) in entries.iter().enumerate() {
        if entry.parent.is_some() {
            continue;
        }
        if !entry.complete {
            return Err(Error::new(format!(
                "journal line {}: the entry {} has no second line",
                entry.line, entry.name
            )));
        }
        importer
            .api(&entries, &children[index], entry)
            .map_err(|cause| Error::new(format!("journal line {} ({}): {cause}", entry.line, entry.name)))?;
    }
    let profile = importer
        .profile
        .ok_or_else(|| Error::new("the journal has no DCM_register_frustum_functions"))?;
    let [api_steps, edits, callbacks, defaults] = importer.counts;
    Ok(Import {
        scenario: Scenario {
            name: name.to_owned(),
            description: description.to_owned(),
            resolutions: None,
            profile,
            callbacks: Vec::new(),
            geometry: importer.geometry,
            patterns: importer.patterns,
            dimensions: importer.dimensions,
            variables: importer.variables,
            parameters: Vec::new(),
            equations: importer.equations,
            loops: Vec::new(),
            steps: importer.steps,
            all_numerical: false,
            task_order: TaskOrder::default(),
        },
        api_steps,
        edits,
        callbacks,
        defaults,
    })
}

/// Return the normal form of a journal: one line for each entry after the setup entries (the simulated entries of the
/// open, the journal calls, the registration, and the delete), with no line numbers, no times, and no pointer values.
///
/// An application pointer becomes `app#k`, with k the sequence of its add from 1. A node pointer becomes `node#k`, with
/// k the sequence of the add that gives it. After an `erased_node` callback, its two pointers have no number. Thus a
/// subsequent add that gives the same pointers to a new node gives new numbers, as the play of the scenario does. A
/// different pointer (the system and the output buffers) becomes `%OUT`, and a text in quotes becomes `"TEXT"`. A
/// callback line starts with two spaces, and the line of a default function of the library ends with `[default]`. Thus
/// the journal of COMSOL and the journal of a play of its scenario agree line by line. O(n) in the entries.
#[must_use]
pub fn normal_form(entries: &[Entry]) -> Vec<String> {
    let mut apps: HashMap<&str, usize> = HashMap::new();
    let mut nodes: HashMap<&str, usize> = HashMap::new();
    let (mut app_count, mut node_count) = (0, 0);
    let mut lines = Vec::new();
    let mut skip: HashSet<usize> = HashSet::new();
    for (index, entry) in entries.iter().enumerate() {
        if entry.parent.is_some_and(|parent| skip.contains(&parent)) {
            skip.insert(index);
            continue;
        }
        if entry.parent.is_none() && SETUP.contains(&entry.name.as_str()) {
            skip.insert(index);
            continue;
        }
        if entry.parent.is_none() && entry.name.starts_with("DCM_add_") {
            if let Some(app) = entry.input.first().and_then(Item::token)
                && !apps.contains_key(app)
            {
                app_count += 1;
                apps.insert(app, app_count);
            }
            if let Some(node) = entry.result_token().filter(|node| node.starts_with('%'))
                && !nodes.contains_key(node)
            {
                node_count += 1;
                nodes.insert(node, node_count);
            }
        }
        let rename = |text: &str| -> String {
            if let Some(&k) = apps.get(text) {
                format!("app#{k}")
            } else if let Some(&k) = nodes.get(text) {
                format!("node#{k}")
            } else if text.starts_with('%') {
                "%OUT".to_owned()
            } else if text.starts_with('"') {
                "\"TEXT\"".to_owned()
            } else {
                text.to_owned()
            }
        };
        let mut line = String::new();
        if entry.parent.is_some() {
            line.push_str("  ");
        }
        line.push_str(&entry.name);
        line.push_str(" (");
        let write = |items: &[Item], line: &mut String| {
            for item in items {
                line.push(' ');
                line.push_str(&normal_item(item, &rename));
            }
        };
        let args = if entry.complete { &entry.output } else { &entry.input };
        write(args, &mut line);
        line.push_str(" )");
        if !entry.result.is_empty() {
            line.push_str(" :");
            write(&entry.result, &mut line);
        }
        if entry.default {
            line.push_str(" [default]");
        }
        if !entry.complete {
            line.push_str(" [no second line]");
        }
        lines.push(line);
        if entry.name == "DCM_erased_node"
            && let [_, node, app] = args.as_slice()
        {
            nodes.remove(node.token().unwrap_or_default());
            apps.remove(app.token().unwrap_or_default());
        }
    }
    lines
}

/// Return the text of an item with each token renamed by `rename`.
fn normal_item(item: &Item, rename: &dyn Fn(&str) -> String) -> String {
    match item {
        Item::Token(text) => rename(text),
        Item::Group(open, items) => {
            let inner: Vec<Item> = items
                .iter()
                .map(|item| Item::Token(normal_item(item, rename)))
                .collect();
            Item::Group(open.clone(), inner).to_string()
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A small journal in the form of COMSOL: the open, the options, the registration of the batch table, a point and a
    /// line with a coincidence, a solve with a transform, and an edit of the point.
    fn journal() -> String {
        let fields: Vec<String> = crate::frustum::CALLBACKS
            .iter()
            .map(|info| {
                let pointer = if COMSOL_BATCH_CALLBACKS.contains(&info.name) {
                    "%0x7f00aa"
                } else {
                    "NULL"
                };
                format!("{{ \"{}\" {pointer} }}", info.name)
            })
            .collect();
        let table = fields.join(" ");
        format!(
            "# DCM journal file. Copyright 2025 Siemens.\n\
             0 %0x7f01 -> DCM_dimension_system ( 1e-08 999.99999999999989 %0x7f02 )\n\
             0 %0x7f01 -> DCM_dimension_system ( 1e-08 999.99999999999989 %0x7f02 ) (0.000002)\n\
             4 %0x7f01 -> DCM_set_option ( DCM_OP_CHAIN_SOLVING_ON )\n\
             4 %0x7f01 -> DCM_set_option ( DCM_OP_CHAIN_SOLVING_ON ) (0.000007)\n\
             5 %0x7f01 -> DCM_set_option2 ( 17703 0 )\n\
             5 %0x7f01 -> DCM_set_option2 ( 17703 0 ) : DCM_SET_OPT_OK_CHANGE (0.000002)\n\
             6 %0x7f01 -> DCM_register_frustum_functions ( &{{ {table} }} )\n\
             6 %0x7f01 -> DCM_register_frustum_functions ( &{{ {table} }} ) : TRUE (0.000016)\n\
             7 %0x7f01 -> DCM_add_g ( %0xa1 )\n\
             \x20   8 DCM_g_identify ( %0xa1 )\n\
             \x20   8 DCM_g_identify ( %0xa1 ) : DCM_POINT (0.000001)\n\
             \x20   9 DCM_point_point ( %0x7ffe %0xa1 )\n\
             \x20   9 DCM_point_point ( &( 0.10000000000000001 -0.5 ) %0xa1 ) (0.000002)\n\
             7 %0x7f01 -> DCM_add_g ( %0xa1 ) : %0xb1 (0.000051)\n\
             10 %0x7f01 -> DCM_add_g ( %0xa2 )\n\
             \x20   11 DCM_g_identify ( %0xa2 )\n\
             \x20   11 DCM_g_identify ( %0xa2 ) : DCM_LINE (0.000001)\n\
             \x20   12 DCM_line_point ( %0x7ffe %0xa2 )\n\
             \x20   12 DCM_line_point ( &( 0 0 ) %0xa2 ) (0.000003)\n\
             \x20   13 DCM_line_direction ( %0x7ffe %0xa2 )\n\
             \x20   13 DCM_line_direction ( &( 1 0 ) %0xa2 ) (0.000002)\n\
             10 %0x7f01 -> DCM_add_g ( %0xa2 ) : %0xb2 (0.000021)\n\
             14 %0x7f01 -> DCM_add_d ( %0xa3 %0xb1 %0xb2 )\n\
             \x20   15 DCM_dimension_type ( %0xa3 )\n\
             \x20   15 DCM_dimension_type ( %0xa3 ) : DCM_COINCIDENT (0.000001)\n\
             \x20   16 DCM_dimension_point ( %0x7ffd %0xa3 %0xa1 )\n\
             \x20   16 DCM_dimension_point ( &( 0 0 ) %0xa3 %0xa1 ) : TRUE (0.000001)\n\
             14 %0x7f01 -> DCM_add_d ( %0xa3 %0xb1 %0xb2 ) : %0xb3 (0.000044)\n\
             17 %0x7f01 -> DCM_re_evaluate ( 0 NULL TRUE DCM_STANDARD_SOLVE )\n\
             \x20   18 DCM_g_status ( G_UNKNOWN G_FIXED %0xa1 )\n\
             \x20   # No function registered - using default.\n\
             \x20   18 DCM_g_status ( G_UNKNOWN G_FIXED %0xa1 ) (0.000001)\n\
             \x20   19 DCM_transform ( [ [ 1 0 -0.10000000000000001 ] [ 0 1 0.5 ] [ 0 0 1 ] ] %0xa1 )\n\
             \x20   19 DCM_transform ( [ [ 1 0 -0.10000000000000001 ] [ 0 1 0.5 ] [ 0 0 1 ] ] %0xa1 ) (0.000001)\n\
             17 %0x7f01 -> DCM_re_evaluate ( 0 NULL TRUE DCM_STANDARD_SOLVE ) : DCM_FULL_EVAL \\\n\
             (0.001546)\n\
             20 %0x7f01 -> DCM_re_evaluate ( 0 NULL TRUE DCM_STANDARD_SOLVE )\n\
             \x20   21 DCM_point_point ( %0x7ffe %0xa1 )\n\
             \x20   21 DCM_point_point ( &( 2 0 ) %0xa1 ) (0.000002)\n\
             \x20   23 DCM_transform ( [ [ 1 0 1 ] [ 0 1 0 ] [ 0 0 1 ] ] %0xa1 )\n\
             \x20   23 DCM_transform ( [ [ 1 0 1 ] [ 0 1 0 ] [ 0 0 1 ] ] %0xa1 ) (0.000001)\n\
             20 %0x7f01 -> DCM_re_evaluate ( 0 NULL TRUE DCM_STANDARD_SOLVE ) : DCM_FULL_EVAL (0.001546)\n\
             22 %0x7f01 -> DCM_status_g ( %0xb1 )\n\
             22 %0x7f01 -> DCM_status_g ( %0xb1 ) : G_WELL_DEFINED (0.000005)\n"
        )
    }

    #[test]
    fn join_lines_removes_the_backslash_and_the_comment_mark() {
        let lines = join_lines("1 a ( b \\\nc ) (0.1)\n# x \\\n# y\nend");
        assert_eq!(
            lines,
            [
                (1, "1 a ( b c ) (0.1)".to_owned()),
                (3, "# x y".to_owned()),
                (5, "end".to_owned())
            ]
        );
    }

    #[test]
    fn tokens_keep_a_text_in_quotes() {
        assert_eq!(
            tokens(r#"3 %0x1 -> DCM_journal_by_name ( "/tmp/a b\"c" [ DCM_JOU_OPT_ON ] 0 )"#).unwrap()[5],
            r#""/tmp/a b\"c""#
        );
        assert!(tokens(r#"1 x ( "no end )"#).is_err());
        assert!(is_time("(0.000012)") && !is_time("(") && !is_time("(x)"));
    }

    #[test]
    fn parse_journal_pairs_the_lines_and_finds_the_callbacks() {
        let entries = parse_journal(&journal()).unwrap();
        let add = entries.iter().position(|entry| entry.name == "DCM_add_g").unwrap();
        assert_eq!(entries[add].result_token(), Some("%0xb1"));
        assert_eq!(entries[add + 1].parent, Some(add));
        assert_eq!(entries[add + 2].output[0].to_string(), "&( 0.10000000000000001 -0.5 )");
        let status = entries.iter().find(|entry| entry.name == "DCM_g_status").unwrap();
        assert!(status.default && status.complete);
        let solve = entries.iter().find(|entry| entry.name == "DCM_re_evaluate").unwrap();
        assert_eq!(solve.result_token(), Some("DCM_FULL_EVAL"));
        assert!(parse_journal("1 %0x1 -> DCM_a ( )\n2 %0x1 -> DCM_b ( ) (0.1)\n").is_err());
        assert!(parse_journal("1 x ( ] )\n").is_err());
    }

    #[test]
    fn import_makes_the_steps_the_shapes_and_the_edits() {
        let import = import(&journal(), "t", "d").unwrap();
        let scenario = &import.scenario;
        assert_eq!(scenario.profile, Profile::ComsolBatch);
        assert_eq!(scenario.geometry[0].shape, Shape::Point([0.1, -0.5]));
        assert_eq!(scenario.geometry[1].shape.values(), vec![0.0, 0.0, 1.0, 0.0]);
        assert_eq!(scenario.dimensions[0].geometry, [1, 2]);
        assert_eq!(
            scenario.dimensions[0].d_type,
            EnumValue::Name("DCM_COINCIDENT".to_owned())
        );
        assert_eq!(scenario.dimensions[0].help_points[&1], [0.0, 0.0]);
        let expected = [
            Step::SetOption {
                option: EnumValue::Name("DCM_OP_CHAIN_SOLVING_ON".to_owned()),
            },
            Step::SetOption2 { key: 17703, value: 0 },
            Step::Add { id: 1 },
            Step::Add { id: 2 },
            Step::Add { id: 3 },
            Step::ReEvaluate { flag: 1 },
            // The transform moved the point to (0, 0). The journal then gives (2, 0): an edit before the step. The
            // edit keeps (2, 0), not the shape after the transform of the same call.
            Step::SetShape {
                id: 1,
                shape: Shape::Point([2.0, 0.0]),
            },
            Step::ReEvaluate { flag: 1 },
            Step::Status { id: 1 },
        ];
        assert_eq!(scenario.steps, expected);
        assert_eq!(
            (import.api_steps, import.edits, import.callbacks, import.defaults),
            (8, 1, 10, 1)
        );
        assert!(Model::from_scenario(scenario).is_ok());
    }

    use crate::model::Model;

    #[test]
    fn import_gives_errors_with_the_journal_line() {
        let wrong = journal().replace("DCM_status_g ( %0xb1 )", "DCM_status_g ( %0xb9 )");
        let error = import(&wrong, "t", "d").unwrap_err().to_string();
        assert!(error.contains("journal line") && error.contains("%0xb9"), "{error}");
        let wrong = journal().replace("DCM_status_g", "DCM_enquire_spline");
        assert!(import(&wrong, "t", "d").unwrap_err().to_string().contains("no rule"));
        let not_empty = format!("{NOT_EMPTY_COMMENT}\n{}", journal());
        assert!(import(&not_empty, "t", "d").is_err());
        let inside = journal().replace(
            "    21 DCM_point_point ( %0x7ffe %0xa1 )",
            "    30 DCM_transform ( [ [ 1 0 0 ] [ 0 1 0 ] [ 0 0 1 ] ] %0xa1 )\n    \
             30 DCM_transform ( [ [ 1 0 0 ] [ 0 1 0 ] [ 0 0 1 ] ] %0xa1 ) (0.1)\n    21 DCM_point_point ( %0x7ffe %0xa1 )",
        );
        let error = import(&inside, "t", "d").unwrap_err().to_string();
        assert!(error.contains("inside one call"), "{error}");
    }

    /// The journal of [`journal`], then the entries of a measured dimension of COMSOL: a free variable, a variable of
    /// the coincidence, an equation, two terms (the first with the pointer of the equation), a solve with an output of
    /// the variable, a value, and the erase of the equation.
    fn journal_with_variables() -> String {
        journal()
            + "24 %0x7f01 -> DCM_add_v ( %0xa4 )\n\
               \x20   25 DCM_variable_start_value ( %0xa4 )\n\
               \x20   25 DCM_variable_start_value ( %0xa4 ) : 1.5 (0.000001)\n\
               24 %0x7f01 -> DCM_add_v ( %0xa4 ) : %0xb4 (0.000010)\n\
               26 %0x7f01 -> DCM_add_vd ( %0xa5 %0xb3 )\n\
               26 %0x7f01 -> DCM_add_vd ( %0xa5 %0xb3 ) : %0xb5 (0.000009)\n\
               27 %0x7f01 -> DCM_add_e ( %0xa6 )\n\
               \x20   28 DCM_equation_type ( %0xa6 )\n\
               \x20   28 DCM_equation_type ( %0xa6 ) : DCM_RIGID_LINEAR_EQUATION (0.000002)\n\
               \x20   29 DCM_equation_constant_value ( %0xa6 )\n\
               \x20   29 DCM_equation_constant_value ( %0xa6 ) : 0.25 (0.000002)\n\
               27 %0x7f01 -> DCM_add_e ( %0xa6 ) : %0xb6 (0.000028)\n\
               30 %0x7f01 -> DCM_add_v_to_e ( %0xa6 %0xb6 %0xb4 )\n\
               \x20   31 DCM_equation_coefficient_value ( %0xa6 %0xa4 %0xa6 )\n\
               \x20   31 DCM_equation_coefficient_value ( %0xa6 %0xa4 %0xa6 ) : -2 (0.000003)\n\
               30 %0x7f01 -> DCM_add_v_to_e ( %0xa6 %0xb6 %0xb4 ) : TRUE (0.000030)\n\
               32 %0x7f01 -> DCM_add_v_to_e ( %0xa7 %0xb6 %0xb5 )\n\
               \x20   33 DCM_equation_coefficient_value ( %0xa6 %0xa5 %0xa7 )\n\
               \x20   33 DCM_equation_coefficient_value ( %0xa6 %0xa5 %0xa7 ) : 1 (0.000003)\n\
               32 %0x7f01 -> DCM_add_v_to_e ( %0xa7 %0xb6 %0xb5 ) : TRUE (0.000030)\n\
               34 %0x7f01 -> DCM_re_evaluate ( 0 NULL TRUE DCM_STANDARD_SOLVE )\n\
               \x20   35 DCM_variable_new_value ( 3 %0xa4 )\n\
               \x20   35 DCM_variable_new_value ( 3 %0xa4 ) (0.000003)\n\
               \x20   36 DCM_variable_start_value ( %0xa4 )\n\
               \x20   36 DCM_variable_start_value ( %0xa4 ) : 3 (0.000001)\n\
               \x20   37 DCM_equation_coefficient_value ( %0xa6 %0xa4 %0xa6 )\n\
               \x20   37 DCM_equation_coefficient_value ( %0xa6 %0xa4 %0xa6 ) : -2 (0.000003)\n\
               34 %0x7f01 -> DCM_re_evaluate ( 0 NULL TRUE DCM_STANDARD_SOLVE ) : DCM_FULL_EVAL (0.001546)\n\
               38 %0x7f01 -> DCM_value ( %0xb4 )\n\
               38 %0x7f01 -> DCM_value ( %0xb4 ) : 3 (0.000002)\n\
               39 %0x7f01 -> DCM_erase_e ( %0xb6 )\n\
               \x20   40 DCM_erased_node ( DCM_E_NODE %0xb6 %0xa6 )\n\
               \x20   40 DCM_erased_node ( DCM_E_NODE %0xb6 %0xa6 ) (0.000002)\n\
               39 %0x7f01 -> DCM_erase_e ( %0xb6 ) (0.000127)\n\
               41 %0x7f01 -> DCM_status_v ( %0xb4 )\n\
               41 %0x7f01 -> DCM_status_v ( %0xb4 ) : G_UNDER_DEFINED (0.000001)\n"
    }

    #[test]
    fn import_makes_the_variables_the_equations_and_their_terms() {
        let import = import(&journal_with_variables(), "t", "d").unwrap();
        let scenario = &import.scenario;
        assert_eq!(
            scenario.variables,
            [
                VariableSpec {
                    id: 4,
                    dimension: None,
                    value: 1.5,
                    answers: BTreeMap::new(),
                    values: BTreeMap::new(),
                },
                VariableSpec {
                    id: 5,
                    dimension: Some(3),
                    value: 0.0,
                    answers: BTreeMap::new(),
                    values: BTreeMap::new(),
                },
            ]
        );
        let terms = vec![
            TermSpec {
                id: 7,
                node: 4,
                coefficient: -2.0,
                equation_pointer: true,
            },
            TermSpec {
                id: 8,
                node: 5,
                coefficient: 1.0,
                equation_pointer: false,
            },
        ];
        assert_eq!(
            scenario.equations,
            [EquationSpec {
                id: 6,
                e_type: EnumValue::Name("DCM_RIGID_LINEAR_EQUATION".to_owned()),
                constant: 0.25,
                terms,
                values: BTreeMap::new(),
            }]
        );
        let last = [4, 5, 6, 7, 8].map(|id| Step::Add { id }).into_iter().chain([
            Step::ReEvaluate { flag: 1 },
            Step::Value { id: 4 },
            Step::Erase { id: 6 },
            Step::Status { id: 4 },
        ]);
        assert!(scenario.steps.ends_with(&last.collect::<Vec<_>>()));
        let model = Model::from_scenario(scenario).unwrap();
        assert_eq!(model.term(7).unwrap().pointer, 6);
        assert_eq!(model.term(8).unwrap().pointer, 8);
    }

    #[test]
    fn import_rejects_a_changed_answer_and_a_wrong_variable_add() {
        let changed = journal_with_variables().replace(
            "37 DCM_equation_coefficient_value ( %0xa6 %0xa4 %0xa6 ) : -2",
            "37 DCM_equation_coefficient_value ( %0xa6 %0xa4 %0xa6 ) : -3",
        );
        let error = import(&changed, "t", "d").unwrap_err().to_string();
        assert!(
            error.contains("cannot express") && error.contains("journal line"),
            "{error}"
        );
        let changed = journal_with_variables().replace(
            "36 DCM_variable_start_value ( %0xa4 ) : 3",
            "36 DCM_variable_start_value ( %0xa4 ) : 1.5",
        );
        let error = import(&changed, "t", "d").unwrap_err().to_string();
        assert!(error.contains("variable_start_value"), "{error}");
        let wrong = journal_with_variables().replace("DCM_add_vd", "DCM_add_vr");
        let error = import(&wrong, "t", "d").unwrap_err().to_string();
        assert!(error.contains("the runner calls DCM_add_vd"), "{error}");
    }

    #[test]
    fn a_different_constant_of_a_subsequent_call_gives_a_set_constant() {
        let read = "    37 DCM_equation_coefficient_value ( %0xa6 %0xa4 %0xa6 )\n";
        let constant = "    42 DCM_equation_constant_value ( %0xa6 )\n    \
                        42 DCM_equation_constant_value ( %0xa6 ) : 0.5 (0.000001)\n";
        let changed = journal_with_variables().replace(read, &format!("{constant}{read}"));
        let scenario = import(&changed, "t", "d").unwrap().scenario;
        assert_eq!(scenario.equations[0].constant.to_bits(), 0.25_f64.to_bits());
        let edit = Step::SetConstant { id: 6, value: 0.5 };
        let index = scenario
            .steps
            .iter()
            .position(|step| *step == edit)
            .expect("the edit is in the steps");
        assert_eq!(scenario.steps[index + 1], Step::ReEvaluate { flag: 1 });
        let other = constant.replace("0.5", "0.75");
        let twice = journal_with_variables().replace(read, &format!("{constant}{other}{read}"));
        let error = import(&twice, "t", "d").unwrap_err().to_string();
        assert!(error.contains("inside one call"), "{error}");
    }

    #[test]
    fn a_different_help_point_of_a_subsequent_call_gives_a_set_help_point() {
        let read = "    21 DCM_point_point ( %0x7ffe %0xa1 )";
        let point = "    24 DCM_dimension_point ( %0x7ffd %0xa3 %0xa1 )\n    \
                     24 DCM_dimension_point ( &( 0 1e-17 ) %0xa3 %0xa1 ) : TRUE (0.000001)\n";
        let changed = journal().replace(read, &format!("{point}{read}"));
        let steps = import(&changed, "t", "d").unwrap().scenario.steps;
        let edit = Step::SetHelpPoint {
            dimension: 3,
            geometry: 1,
            point: [0.0, 1e-17],
        };
        let index = steps
            .iter()
            .position(|step| *step == edit)
            .expect("the edit is in the steps");
        assert_eq!(steps[index + 1], Step::ReEvaluate { flag: 1 });
        let update = "    25 DCM_dimension_point_update ( &( 0 2 ) %0xa3 %0xa1 )\n    \
                      25 DCM_dimension_point_update ( &( 0 2 ) %0xa3 %0xa1 ) (0.000001)\n";
        let updated = journal().replace(read, &format!("{update}{point}{read}"));
        let error = import(&updated, "t", "d").unwrap_err().to_string();
        assert!(error.contains("cannot express"), "{error}");
        let same = "    26 DCM_dimension_point ( %0x7ffd %0xa3 %0xa1 )\n    \
                    26 DCM_dimension_point ( &( 0 0 ) %0xa3 %0xa1 ) : TRUE (0.000001)\n";
        let twice = journal().replace(read, &format!("{same}{point}{read}"));
        assert!(import(&twice, "t", "d").is_err());
    }

    /// The journal of [`journal`], then an erase of the point (with its coincidence), and an add of a new point with
    /// the same application pointer and the same node pointer, as COMSOL does when it builds a feature again.
    fn journal_with_erase() -> String {
        journal()
            + "50 %0x7f01 -> DCM_erase_g ( %0xb1 )\n\
               \x20   51 DCM_erased_node ( DCM_D_NODE %0xb3 %0xa3 )\n\
               \x20   51 DCM_erased_node ( DCM_D_NODE %0xb3 %0xa3 ) (0.000001)\n\
               \x20   52 DCM_erased_node ( DCM_G_NODE %0xb1 %0xa1 )\n\
               \x20   52 DCM_erased_node ( DCM_G_NODE %0xb1 %0xa1 ) (0.000001)\n\
               50 %0x7f01 -> DCM_erase_g ( %0xb1 ) (0.000060)\n\
               53 %0x7f01 -> DCM_add_g ( %0xa1 )\n\
               \x20   54 DCM_g_identify ( %0xa1 )\n\
               \x20   54 DCM_g_identify ( %0xa1 ) : DCM_POINT (0.000001)\n\
               \x20   55 DCM_point_point ( %0x7ffe %0xa1 )\n\
               \x20   55 DCM_point_point ( &( 5 6 ) %0xa1 ) (0.000002)\n\
               53 %0x7f01 -> DCM_add_g ( %0xa1 ) : %0xb1 (0.000051)\n\
               56 %0x7f01 -> DCM_status_g ( %0xb1 )\n\
               56 %0x7f01 -> DCM_status_g ( %0xb1 ) : G_UNKNOWN (0.000005)\n"
    }

    #[test]
    fn an_add_after_an_erase_gives_a_new_id_and_new_numbers() {
        let scenario = import(&journal_with_erase(), "t", "d").unwrap().scenario;
        let last = [Step::Erase { id: 1 }, Step::Add { id: 4 }, Step::Status { id: 4 }];
        assert!(scenario.steps.ends_with(&last), "{:?}", scenario.steps);
        assert_eq!(scenario.geometry[2].id, 4);
        assert_eq!(scenario.geometry[2].shape, Shape::Point([5.0, 6.0]));
        assert!(Model::from_scenario(&scenario).is_ok());
        let lines = normal_form(&parse_journal(&journal_with_erase()).unwrap());
        assert!(lines.contains(&"  DCM_erased_node ( DCM_G_NODE node#1 app#1 )".to_owned()));
        assert!(lines.contains(&"DCM_add_g ( app#4 ) : node#4".to_owned()));
        assert_eq!(lines.last().unwrap(), "DCM_status_g ( node#4 ) : G_UNKNOWN");
        let live = journal().replace("10 %0x7f01 -> DCM_add_g ( %0xa2 )", "10 %0x7f01 -> DCM_add_g ( %0xa1 )");
        let error = import(&live, "t", "d").unwrap_err().to_string();
        assert!(error.contains("second add"), "{error}");
    }

    /// The mask of an interpolating spline of COMSOL.
    const INTERP_MASK: &str = "[ DCM_BS_RIGIDITY | DCM_BS_PERIODICITY | DCM_BS_RATIONALITY | DCM_BS_DEPENDENCE | \
        DCM_BS_PARAMETERISATION | DCM_BS_DEGREE | DCM_BS_INTERP_N | DCM_BS_INTERP_G_NODES | DCM_BS_INTERP_V_NODES | \
        DCM_BS_INTERP_VECTORS | DCM_BS_INTERP_PARAMETERS | DCM_BS_INTERP_TYPES | DCM_BS_INTERP_DURATIONS ]";

    /// The journal of [`journal`], then a point, an interpolating spline through the two points, a coincidence of the
    /// first point with the spline, and two solves: the first changes the help parameter, and the second reads a
    /// value that is different in the last bits, as COMSOL does.
    fn journal_with_spline() -> String {
        let fields = "DCM_BS_RIGIDITY_FLEXIBLE DCM_BS_PERIODICITY_NON_PER DCM_BS_RATIONALITY_NON_RAT \
            DCM_BS_DEPENDENCE_INTERP DCM_BS_PARAMETERISATION_CHORD_LENGTH 3 2 [ %0xb1 %0xb8 ] [ NULL NULL NULL NULL ] \
            [ 0 0 0 0 ] [ 0 1 ] [ DCM_BS_ITYPE_G_COI DCM_BS_ITYPE_G_COI ] \
            [ DCM_BS_IDURATION_ALWAYS DCM_BS_IDURATION_ALWAYS ]";
        journal()
            + &format!(
                "60 %0x7f01 -> DCM_add_g ( %0xa8 )\n\
                 \x20   61 DCM_g_identify ( %0xa8 )\n\
                 \x20   61 DCM_g_identify ( %0xa8 ) : DCM_POINT (0.000001)\n\
                 \x20   62 DCM_point_point ( %0x7ffe %0xa8 )\n\
                 \x20   62 DCM_point_point ( &( 3 4 ) %0xa8 ) (0.000002)\n\
                 60 %0x7f01 -> DCM_add_g ( %0xa8 ) : %0xb8 (0.000051)\n\
                 63 %0x7f01 -> DCM_add_spline_g ( %0xa9 &( {INTERP_MASK} {fields} ) %0x7ffc )\n\
                 63 %0x7f01 -> DCM_add_spline_g ( %0xa9 &( {INTERP_MASK} [ ] {fields} ) &DCM_BS_STATUS_OK ) : %0xb9 \
                 (0.000056)\n\
                 65 %0x7f01 -> DCM_add_d ( %0xaa %0xb1 %0xb9 )\n\
                 \x20   66 DCM_dimension_type ( %0xaa )\n\
                 \x20   66 DCM_dimension_type ( %0xaa ) : DCM_COINCIDENT (0.000001)\n\
                 \x20   67 DCM_dimension_parameter ( %0xaa %0xa9 )\n\
                 \x20   67 DCM_dimension_parameter ( %0xaa %0xa9 ) : 0.25 (0.000001)\n\
                 65 %0x7f01 -> DCM_add_d ( %0xaa %0xb1 %0xb9 ) : %0xba (0.000044)\n\
                 68 %0x7f01 -> DCM_re_evaluate ( 0 NULL TRUE DCM_STANDARD_SOLVE )\n\
                 \x20   69 DCM_dimension_parameter_update ( 0.5 %0xaa %0xa9 )\n\
                 \x20   69 DCM_dimension_parameter_update ( 0.5 %0xaa %0xa9 ) (0.000001)\n\
                 \x20   70 DCM_spline_changed ( %0xa9 )\n\
                 \x20   70 DCM_spline_changed ( %0xa9 ) (0.000001)\n\
                 68 %0x7f01 -> DCM_re_evaluate ( 0 NULL TRUE DCM_STANDARD_SOLVE ) : DCM_FULL_EVAL (0.001)\n\
                 71 %0x7f01 -> DCM_re_evaluate ( 0 NULL TRUE DCM_STANDARD_SOLVE )\n\
                 \x20   72 DCM_dimension_parameter ( %0xaa %0xa9 )\n\
                 \x20   72 DCM_dimension_parameter ( %0xaa %0xa9 ) : 0.50000000000000011 (0.000001)\n\
                 71 %0x7f01 -> DCM_re_evaluate ( 0 NULL TRUE DCM_STANDARD_SOLVE ) : DCM_FULL_EVAL (0.001)\n"
            )
    }

    #[test]
    fn import_reads_an_interpolating_spline_and_its_help_parameters() {
        let scenario = import(&journal_with_spline(), "t", "d").unwrap().scenario;
        let Shape::Spline(spline) = &scenario.geometry[3].shape else {
            panic!("the geometry is not a spline: {:?}", scenario.geometry[3]);
        };
        assert_eq!(
            (scenario.geometry[3].id, spline.mask(), spline.degree),
            (5, 0x17_e06f, 3)
        );
        let nodes: Vec<Option<u32>> = spline.interpolation.iter().map(|c| c.node).collect();
        assert_eq!(nodes, [Some(1), Some(4)]);
        assert_eq!(spline.interpolation[1].parameter, 1.0);
        assert_eq!(scenario.dimensions[1].help_parameters[&5], 0.25);
        let edit = Step::SetHelpParameter {
            dimension: 6,
            geometry: 5,
            value: 0.500_000_000_000_000_1,
        };
        assert!(
            scenario
                .steps
                .ends_with(&[Step::ReEvaluate { flag: 1 }, edit, Step::ReEvaluate { flag: 1 }])
        );
        assert!(Model::from_scenario(&scenario).is_ok());
    }

    #[test]
    fn import_reads_a_spline_evaluator_as_its_step() {
        let evaluator = "80 %0x7f01 -> DCM_spline_evaluator ( %0xb9 0.25 2 DCM_DS_LOWER %0x7ff0 )\n\
                         80 %0x7f01 -> DCM_spline_evaluator ( %0xb9 0.25 2 DCM_DS_LOWER [ 1 2 3 4 5 6 ] ) : \\\n\
                         DCM_BS_STATUS_OK (0.000004)\n";
        let scenario = import(&(journal_with_spline() + evaluator), "t", "d").unwrap().scenario;
        let step = Step::SplineEvaluator {
            geometry: 5,
            parameter: 0.25,
            derivatives: 2,
            side: EnumValue::Name("DCM_DS_LOWER".to_owned()),
        };
        assert_eq!(scenario.steps.last(), Some(&step));
    }

    #[test]
    fn import_rejects_spline_data_that_the_runner_cannot_give() {
        let cases = [
            ("[ NULL NULL NULL NULL ]", "[ NULL %0xb1 NULL NULL ]", "v node"),
            ("[ 0 1 ] [", "[ 0 1 0.5 ] [", "counts"),
            (
                "DCM_BS_INTERP_TYPES | DCM_BS_INTERP_DURATIONS ]",
                "DCM_BS_INTERP_TYPES ]",
                "more items",
            ),
            ("&DCM_BS_STATUS_OK", "&DCM_BS_STATUS_BAD_DATA", "STATUS_OK"),
        ];
        for (from, to, cause) in cases {
            let error = import(&journal_with_spline().replace(from, to), "t", "d")
                .unwrap_err()
                .to_string();
            assert!(error.contains(cause), "{cause}: {error}");
        }
        let twice = journal_with_spline().replace(
            "    72 DCM_dimension_parameter ( %0xaa %0xa9 ) : 0.50000000000000011 (0.000001)\n",
            "    72 DCM_dimension_parameter ( %0xaa %0xa9 ) : 0.50000000000000011 (0.000001)\n    \
             73 DCM_dimension_parameter ( %0xaa %0xa9 )\n    \
             73 DCM_dimension_parameter ( %0xaa %0xa9 ) : 0.75 (0.000001)\n",
        );
        let error = import(&twice, "t", "d").unwrap_err().to_string();
        assert!(error.contains("cannot express"), "{error}");
        assert_eq!(mask_bits(Some(&Item::Group("[".to_owned(), Vec::new()))), Ok(0));
        assert_eq!(pairs(&[1.0, 2.0, 3.0, 4.0]), Ok(vec![[1.0, 2.0], [3.0, 4.0]]));
        assert!(pairs(&[1.0]).is_err() && count(Some(&Item::Token("-1".to_owned()))).is_err());
        assert_eq!(flag(Some(&Item::Token("Y".to_owned())), "Y", "N"), Ok(true));
    }

    /// The journal of [`journal`], then a point, a pattern and a 2D pattern on the line, a patterned dimension and a
    /// 2D patterned dimension of the two points, and a distance of a fixed direction, as COMSOL gives them for an
    /// `Array` and a `Copy`.
    fn journal_with_patterns() -> String {
        journal()
            + "80 %0x7f01 -> DCM_add_g ( %0xc1 )\n\
               \x20   81 DCM_g_identify ( %0xc1 )\n\
               \x20   81 DCM_g_identify ( %0xc1 ) : DCM_POINT (0.000001)\n\
               \x20   82 DCM_point_point ( %0x7ffe %0xc1 )\n\
               \x20   82 DCM_point_point ( &( 5 0 ) %0xc1 ) (0.000002)\n\
               80 %0x7f01 -> DCM_add_g ( %0xc1 ) : %0xd1 (0.000051)\n\
               83 %0x7f01 -> DCM_add_pattern ( %0xc2 %0xb2 )\n\
               \x20   84 DCM_pattern_start_value ( %0x7ffa %0xc2 )\n\
               \x20   # No function registered - using default.\n\
               \x20   84 DCM_pattern_start_value ( %0x7ffa %0xc2 ) : DCM_PATTERN_START_VALUE_DEFAULT (0.000002)\n\
               83 %0x7f01 -> DCM_add_pattern ( %0xc2 %0xb2 ) : %0xd2 (0.000005)\n\
               85 %0x7f01 -> DCM_add_d3 ( %0xc3 %0xb1 %0xd1 %0xd2 )\n\
               \x20   86 DCM_dimension_type ( %0xc3 )\n\
               \x20   86 DCM_dimension_type ( %0xc3 ) : DCM_PATTERNED (0.000001)\n\
               \x20   87 DCM_pattern_multiplier ( %0xc3 %0xc1 %0xa1 )\n\
               \x20   87 DCM_pattern_multiplier ( %0xc3 %0xc1 %0xa1 ) : -2 (0.000001)\n\
               85 %0x7f01 -> DCM_add_d3 ( %0xc3 %0xb1 %0xd1 %0xd2 ) : %0xd3 (0.000007)\n\
               88 %0x7f01 -> DCM_add_pattern_2d ( %0xc4 %0xb2 %0xb2 )\n\
               88 %0x7f01 -> DCM_add_pattern_2d ( %0xc4 %0xb2 %0xb2 ) : %0xd4 (0.000006)\n\
               89 %0x7f01 -> DCM_add_d3 ( %0xc5 %0xb1 %0xd1 %0xd4 )\n\
               \x20   90 DCM_dimension_type ( %0xc5 )\n\
               \x20   90 DCM_dimension_type ( %0xc5 ) : DCM_PATTERNED_2D (0.000001)\n\
               \x20   91 DCM_pattern_2d_multipliers ( %0xc5 %0xa1 %0xc1 %0x7ff4 %0x7ff8 )\n\
               \x20   91 DCM_pattern_2d_multipliers ( %0xc5 %0xa1 %0xc1 &1 &3 ) (0.000001)\n\
               89 %0x7f01 -> DCM_add_d3 ( %0xc5 %0xb1 %0xd1 %0xd4 ) : %0xd5 (0.000009)\n\
               92 %0x7f01 -> DCM_add_d ( %0xc6 %0xb1 %0xd1 )\n\
               \x20   93 DCM_dimension_type ( %0xc6 )\n\
               \x20   93 DCM_dimension_type ( %0xc6 ) : DCM_DISTANCE (0.000001)\n\
               \x20   94 DCM_directed_distance ( %0xc6 %0x7ff0 %0x7ff8 )\n\
               \x20   94 DCM_directed_distance ( %0xc6 &( 0 1 ) %0x7ff8 ) : DCM_FIXED_DIRECTION (0.000001)\n\
               \x20   95 DCM_dimension_value ( %0xc6 )\n\
               \x20   95 DCM_dimension_value ( %0xc6 ) : 0.7 (0.000001)\n\
               92 %0x7f01 -> DCM_add_d ( %0xc6 %0xb1 %0xd1 ) : %0xd6 (0.000012)\n\
               96 %0x7f01 -> DCM_re_evaluate ( 0 NULL TRUE DCM_STANDARD_SOLVE )\n\
               \x20   97 DCM_pattern_multiplier ( %0xc3 %0xa1 %0xc1 )\n\
               \x20   97 DCM_pattern_multiplier ( %0xc3 %0xa1 %0xc1 ) : 2 (0.000001)\n\
               \x20   98 DCM_pattern_value_update ( %0xc2 1.5 )\n\
               \x20   98 DCM_pattern_value_update ( %0xc2 1.5 ) (0.000001)\n\
               96 %0x7f01 -> DCM_re_evaluate ( 0 NULL TRUE DCM_STANDARD_SOLVE ) : DCM_FULL_EVAL (0.001)\n"
    }

    #[test]
    fn import_reads_the_patterns_their_multipliers_and_a_fixed_direction() {
        let scenario = import(&journal_with_patterns(), "t", "d").unwrap().scenario;
        let patterns: Vec<(u32, PatternKind, Vec<u32>)> = scenario
            .patterns
            .iter()
            .map(|p| (p.id, p.kind, p.geometry.clone()))
            .collect();
        assert_eq!(
            patterns,
            [
                (5, PatternKind::Pattern, vec![2]),
                (7, PatternKind::Pattern2d, vec![2, 2])
            ]
        );
        let dimension = |id: u32| scenario.dimensions.iter().find(|d| d.id == id).unwrap();
        assert_eq!(
            (dimension(6).geometry.clone(), dimension(6).multipliers.clone()),
            (vec![1, 4, 5], vec![2])
        );
        assert_eq!(dimension(8).multipliers, [1, 3]);
        assert_eq!(
            (dimension(9).direction, dimension(3).direction),
            (Some([0.0, 1.0]), None)
        );
        assert!(
            scenario
                .steps
                .ends_with(&[Step::Add { id: 9 }, Step::ReEvaluate { flag: 1 }])
        );
        assert!(Model::from_scenario(&scenario).is_ok());
        let changed = journal_with_patterns().replace("( %0xc3 %0xa1 %0xc1 ) : 2", "( %0xc3 %0xa1 %0xc1 ) : 3");
        let error = import(&changed, "t", "d").unwrap_err().to_string();
        assert!(
            error.contains("multipliers") && error.contains("cannot express"),
            "{error}"
        );
        let wrong = journal_with_patterns().replace("( %0xc3 %0xc1 %0xa1 )", "( %0xc3 %0xc1 %0xa2 )");
        assert!(
            import(&wrong, "t", "d")
                .unwrap_err()
                .to_string()
                .contains("not its geometries")
        );
        let undirected = journal_with_patterns().replace(
            "&( 0 1 ) %0x7ff8 ) : DCM_FIXED_DIRECTION",
            "%0x7ff0 %0x7ff8 ) : DCM_PERPENDICULAR_TO_LINE",
        );
        assert!(
            import(&undirected, "t", "d")
                .unwrap_err()
                .to_string()
                .contains("no rule for directed_distance")
        );
    }

    #[test]
    fn normal_form_has_no_pointers_no_times_and_no_setup() {
        let entries = parse_journal(&journal()).unwrap();
        let lines = normal_form(&entries);
        assert_eq!(lines[0], "DCM_set_option ( DCM_OP_CHAIN_SOLVING_ON )");
        assert!(lines.contains(&"  DCM_point_point ( &( 0.10000000000000001 -0.5 ) app#1 )".to_owned()));
        assert!(lines.contains(&"DCM_add_d ( app#3 node#1 node#2 ) : node#3".to_owned()));
        assert!(lines.contains(&"  DCM_g_status ( G_UNKNOWN G_FIXED app#1 ) [default]".to_owned()));
        assert!(lines.contains(&"  DCM_dimension_point ( &( 0 0 ) app#3 app#1 ) : TRUE".to_owned()));
        assert!(
            lines
                .iter()
                .all(|line| !line.contains("0x") && !line.contains("register"))
        );
        let moved = journal().replace("%0xa1", "%0xc7").replace("%0xb1", "%0xd7");
        assert_eq!(normal_form(&parse_journal(&moved).unwrap()), lines);
    }
}
