//! The mapping from a type of the specification to Rust and to C.

use crate::spec::{Callback, Param, Type};

/// Return the Rust type of a basic C type without pointers.
fn basic_rust(base: &str) -> Result<&'static str, String> {
    Ok(match base {
        "void" => "core::ffi::c_void",
        "bool" => "bool",
        "char" => "core::ffi::c_char",
        "signed char" => "core::ffi::c_schar",
        "unsigned char" => "core::ffi::c_uchar",
        "short" => "core::ffi::c_short",
        "unsigned short" => "core::ffi::c_ushort",
        "int" => "core::ffi::c_int",
        "unsigned int" => "core::ffi::c_uint",
        "long" => "core::ffi::c_long",
        "unsigned long" => "core::ffi::c_ulong",
        "long long" => "core::ffi::c_longlong",
        "unsigned long long" => "core::ffi::c_ulonglong",
        "float" => "f32",
        "double" => "f64",
        other => {
            return Err(format!(
                "the basic type {other:?} has no Rust mapping. Add it to xtask/src/types.rs"
            ));
        }
    })
}

/// Return true if a type is `void` with no pointer.
pub fn is_void(t: &Type) -> bool {
    t.base == "void" && t.ptr == 0 && t.array.is_none()
}

/// Return the Rust spelling of a type, with the C ABI types of `dcm_types::ffi`.
///
/// `prefix` goes before the names of enums and structures, for example `crate::ffi::`.
///
/// # Errors
///
/// If the type has an unknown kind or an unknown basic type.
pub fn rust(t: &Type, prefix: &str) -> Result<String, String> {
    let base = match t.kind.as_str() {
        "basic" => basic_rust(&t.base)?.to_owned(),
        "enum" | "struct" | "class" => format!("{prefix}{}", t.base),
        other => {
            return Err(format!(
                "the type {:?} has the kind {other:?}. The generator cannot map it",
                t.source
            ));
        }
    };
    let mut out = match t.array {
        Some(n) => format!("[{base}; {n}]"),
        None => base,
    };
    for level in 0..t.ptr {
        let pointer = if level == 0 && t.constant { "*const" } else { "*mut" };
        out = format!("{pointer} {out}");
    }
    Ok(out)
}

/// Return the Rust return clause of a type: empty for `void`, else ` -> T`.
///
/// # Errors
///
/// If the type cannot be mapped.
pub fn rust_return(t: &Type, prefix: &str) -> Result<String, String> {
    if is_void(t) {
        Ok(String::new())
    } else {
        Ok(format!(" -> {}", rust(t, prefix)?))
    }
}

/// Return the Rust argument list of a function: `name: T, ...`.
///
/// # Errors
///
/// If a type cannot be mapped.
pub fn rust_params(params: &[Param], prefix: &str) -> Result<String, String> {
    params
        .iter()
        .map(|p| Ok(format!("{}: {}", p.name, rust(&p.ty, prefix)?)))
        .collect::<Result<Vec<_>, String>>()
        .map(|v| v.join(", "))
}

/// Return the Rust type of a callback field: `Option<unsafe extern "C" fn(...) -> R>`.
///
/// # Errors
///
/// If a type cannot be mapped, or the callback has no return type.
pub fn rust_callback(cb: &Callback, prefix: &str) -> Result<String, String> {
    let ret = cb.ret.as_ref().ok_or("a callback has no return type")?;
    Ok(format!(
        "Option<unsafe extern \"C\" fn({}){}>",
        rust_params(&cb.params, prefix)?,
        rust_return(ret, prefix)?
    ))
}

/// Return the C declaration of a name with a type, for example `double (*mat)[3]` or `const char *text`.
pub fn c_decl(t: &Type, name: &str) -> String {
    let base = if t.constant {
        format!("const {}", t.base)
    } else {
        t.base.clone()
    };
    let stars = "*".repeat(t.ptr as usize);
    match t.array {
        Some(n) => format!("{base} ({stars}{name})[{n}]"),
        None if t.ptr > 0 => format!("{base} {stars}{name}"),
        None if name.is_empty() => base,
        None => format!("{base} {name}"),
    }
}

/// Return the C argument list of a function, or `void` if it has no arguments.
pub fn c_params(params: &[Param]) -> String {
    if params.is_empty() {
        "void".to_owned()
    } else {
        params
            .iter()
            .map(|p| c_decl(&p.ty, &p.name))
            .collect::<Vec<_>>()
            .join(", ")
    }
}

/// Split a C name into words at the underscores, and join them in upper camel case.
pub fn camel(words: &[&str]) -> String {
    words
        .iter()
        .filter(|w| !w.is_empty())
        .map(|w| {
            let lower = w.to_ascii_lowercase();
            let mut chars = lower.chars();
            chars
                .next()
                .map(|c| c.to_ascii_uppercase().to_string() + chars.as_str())
                .unwrap_or_default()
        })
        .collect()
}

/// Return the Rust enum name of a C enum: `DCM_solving_mode` gives `SolvingMode`.
pub fn rust_enum_name(c_name: &str) -> String {
    let stem = c_name
        .strip_prefix("DCM2_")
        .or_else(|| c_name.strip_prefix("DCM_"))
        .unwrap_or(c_name);
    camel(&stem.split('_').collect::<Vec<_>>())
}

/// Return the Rust variant names of the C members of one enum. O(members * words).
///
/// The function removes the words that all members share at their start, and it keeps at
/// least one word of each member. `DCM_DRAG_POSSIBLE` and `DCM_DRAG_SPECIFIC` give `Possible`
/// and `Specific`.
pub fn variant_names(members: &[&str]) -> Vec<String> {
    let words: Vec<Vec<&str>> = members.iter().map(|m| m.split('_').collect()).collect();
    let mut shared = 0;
    if words.len() > 1 {
        while words
            .iter()
            .all(|w| w.len() > shared + 1 && w[shared] == words[0][shared])
        {
            shared += 1;
        }
    } else if words[0].len() > 1 && words[0][0] == "DCM" {
        shared = 1;
    }
    let mut out: Vec<String> = Vec::with_capacity(members.len());
    for (n, w) in words.iter().enumerate() {
        let mut name = camel(&w[shared..]);
        if name.is_empty() {
            name = format!("Value{n}");
        }
        if name.starts_with(|c: char| c.is_ascii_digit()) || name == "Self" {
            name = format!("V{name}");
        }
        while out.contains(&name) {
            name.push('_');
        }
        out.push(name);
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn shared_words_go() {
        assert_eq!(
            variant_names(&["DCM_DRAG_POSSIBLE", "DCM_DRAG_SPECIFIC"]),
            ["Possible", "Specific"]
        );
        assert_eq!(variant_names(&["DCM_A", "DCM_A_B"]), ["A", "AB"]);
        assert_eq!(variant_names(&["DCM_X_1", "DCM_X_2"]), ["V1", "V2"]);
    }

    #[test]
    fn enum_names_lose_the_prefix() {
        assert_eq!(rust_enum_name("DCM_solving_mode"), "SolvingMode");
        assert_eq!(rust_enum_name("d_node_status"), "DNodeStatus");
    }
}
