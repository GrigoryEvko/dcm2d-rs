//! The model of the specification files in `spec/`.
//!
//! The analysis tool `dcu2d/spec.py` writes these files from the two builds of the original
//! library. Each record has a basis field that tells the source of its facts.

use serde::Deserialize;
use std::fs;
use std::path::Path;

/// One type of the interface.
#[derive(Deserialize, Debug, Clone)]
pub struct Type {
    /// The type as the source wrote it
    pub source: String,
    /// The type without pointers, references, and `const`
    pub base: String,
    /// `basic`, `enum`, `struct`, `class`, `union`, or `unknown`
    pub kind: String,
    /// The number of pointer and reference levels
    pub ptr: u32,
    /// True if the value that the innermost pointer points to is `const`
    #[serde(rename = "const")]
    pub constant: bool,
    /// The length of the array that the pointers point to, for example 3 in `double (*)[3]`
    pub array: Option<u32>,
}

/// One named argument.
#[derive(Deserialize, Debug, Clone)]
pub struct Param {
    /// The name. The library has no argument names, thus the names are ours
    pub name: String,
    /// The type
    #[serde(flatten)]
    pub ty: Type,
}

/// One exported C function.
#[derive(Deserialize, Debug)]
pub struct CFunction {
    /// The exported name
    pub name: String,
    /// `ok`, `review`, or `excluded`
    pub status: String,
    /// The arguments, in the position order
    #[serde(default)]
    pub params: Vec<Param>,
    /// The return type, or `None` if it is not known
    #[serde(rename = "return", default)]
    pub ret: Option<Type>,
    /// The source of the return type
    #[serde(default)]
    pub return_basis: Option<String>,
    /// The method of `dimension_system` that the function calls
    #[serde(default)]
    pub wraps: Option<Wraps>,
    /// The method arguments that the function fixes to a constant
    #[serde(default)]
    pub fixed: Vec<Fixed>,
    /// The source of the argument order
    #[serde(default)]
    pub order_basis: Option<String>,
}

/// The method that a C function calls.
#[derive(Deserialize, Debug)]
pub struct Wraps {
    /// The demangled name of the method
    pub method: String,
}

/// A method argument that the C function fixes to a constant.
#[derive(Deserialize, Debug)]
pub struct Fixed {
    /// The position of the argument in the method call. Position 0 is the object
    pub slot: u32,
    /// The value
    pub value: serde_json::Value,
    /// The type of the argument
    #[serde(rename = "type", default)]
    pub ty: Option<Type>,
}

/// One enum.
#[derive(Deserialize, Debug)]
pub struct Enum {
    /// The C name
    pub name: String,
    /// True if the interface uses the enum
    pub public: bool,
    /// The known members
    pub members: Vec<Member>,
    /// The source of the members
    pub members_basis: String,
    /// The source of the kind
    pub kind_basis: String,
    /// The values whose members come from the code, not from `enum_to_string`
    #[serde(default)]
    pub added_from_code: Vec<i64>,
}

/// One member of an enum.
#[derive(Deserialize, Debug)]
pub struct Member {
    /// The C name
    pub name: String,
    /// The value
    pub value: i64,
}

/// The two callback tables.
#[derive(Deserialize, Debug)]
pub struct Frustum {
    /// The size of `DCM_frustum_functions` in bytes
    pub size: usize,
    /// The source of the size
    pub size_basis: String,
    /// The fields of `DCM_frustum_functions`
    pub fields: Vec<Field>,
    /// `DCM_maths_frustum_functions`
    pub maths: Maths,
}

/// One field of `DCM_frustum_functions`.
#[derive(Deserialize, Debug)]
pub struct Field {
    /// The position in the table
    pub index: usize,
    /// The byte offset
    pub offset: usize,
    /// The name without the `DCM_` prefix
    pub name: Option<String>,
    /// `ok` or `review`
    pub status: String,
    /// The default function of the library
    pub default: Option<String>,
    /// The callback type
    #[serde(rename = "type")]
    pub ty: Option<Callback>,
}

/// The type of one callback.
#[derive(Deserialize, Debug)]
pub struct Callback {
    /// The return type
    #[serde(rename = "return")]
    pub ret: Option<Type>,
    /// The source of the return type
    pub return_basis: String,
    /// The arguments
    pub params: Vec<Param>,
    /// The source of the argument types
    pub params_basis: String,
    /// The source of the argument order
    pub order_basis: String,
}

/// `DCM_maths_frustum_functions`.
#[derive(Deserialize, Debug)]
pub struct Maths {
    /// The four fields
    pub fields: Vec<MathsField>,
}

/// One field of `DCM_maths_frustum_functions`.
#[derive(Deserialize, Debug)]
pub struct MathsField {
    /// The byte offset
    pub offset: usize,
    /// The name
    pub name: String,
    /// The callback type
    #[serde(rename = "type")]
    pub ty: Callback,
}

/// One structure or class of the interface.
#[derive(Deserialize, Debug)]
pub struct TypeInfo {
    /// The C name
    pub name: String,
    /// `struct` or `class`
    pub kind: String,
    /// `opaque`, `known`, or `fields known`
    pub status: String,
    /// The size in bytes, if it is known
    pub size: Option<usize>,
    /// The source of the layout
    pub basis: String,
    /// The fields, if the layout is known
    #[serde(default)]
    pub fields: Vec<LayoutField>,
}

/// One field of a structure with a known layout.
#[derive(Deserialize, Debug)]
pub struct LayoutField {
    /// The name. The library has no field names, thus the names are ours
    pub name: String,
    /// The byte offset
    pub offset: usize,
    /// The C type
    #[serde(rename = "type")]
    pub ty: String,
}

/// One exported variable.
#[derive(Deserialize, Debug)]
pub struct Variable {
    /// The exported name
    pub name: String,
    /// The size in bytes
    pub size: usize,
    /// The type, or `None` if it is not known
    #[serde(rename = "type")]
    pub ty: Option<Type>,
    /// The source of the type
    pub basis: String,
}

/// All specification files.
#[derive(Debug)]
pub struct Spec {
    /// `capi.json`
    pub capi: Vec<CFunction>,
    /// `enums.json`
    pub enums: Vec<Enum>,
    /// `frustum.json`
    pub frustum: Frustum,
    /// `types.json`
    pub types: Vec<TypeInfo>,
    /// `variables.json`
    pub variables: Vec<Variable>,
}

impl Spec {
    /// Read the specification files of a directory.
    ///
    /// # Errors
    ///
    /// If a file is missing or does not agree with the model.
    pub fn load(dir: &Path) -> Result<Self, String> {
        Ok(Self {
            capi: read(&dir.join("capi.json"))?,
            enums: read(&dir.join("enums.json"))?,
            frustum: read(&dir.join("frustum.json"))?,
            types: read(&dir.join("types.json"))?,
            variables: read(&dir.join("variables.json"))?,
        })
    }

    /// Return the enums that the interface uses.
    pub fn public_enums(&self) -> impl Iterator<Item = &Enum> {
        self.enums.iter().filter(|e| e.public)
    }
}

/// Read and parse one JSON file.
fn read<T: serde::de::DeserializeOwned>(path: &Path) -> Result<T, String> {
    let text = fs::read_to_string(path).map_err(|e| {
        format!(
            "cannot read {}: {e}. Run dcu2d/spec.py to make the specification.",
            path.display()
        )
    })?;
    serde_json::from_str(&text).map_err(|e| format!("{} does not agree with the model of xtask: {e}", path.display()))
}
