//! The telescope config as a TOML file: one table per field group, units and reboot flags in
//! trailing comments.

use std::collections::BTreeMap;
use std::fmt::Write as _;

use starfinder_proto::Config;
use toml_edit::{DocumentMut, Item, Value as TomlValue};

use crate::config_fields::{Field, Kind, Value, field, fields};

/// The file format version written to and required from `starfinder_config`.
pub const FORMAT_VERSION: i64 = 1;

/// Why a config cannot be written to a file or read from one.
#[derive(Debug, PartialEq, Eq, thiserror::Error)]
pub enum ConfigFileError {
    #[error("exported `{exported}`: {error}")]
    ExportTime { exported: String, error: String },
    /// A value TOML cannot hold.
    #[error("{path}: {why}")]
    Value { path: &'static str, why: String },
    #[error("not valid TOML: {0}")]
    Toml(String),
    #[error("not a starfinder config file")]
    NotAConfig,
    #[error("config file is version {0}, this reader understands up to version {FORMAT_VERSION}")]
    TooNew(i64),
}

/// What a file held: the values it set and one line per entry it could not use.
#[derive(Debug, PartialEq)]
pub struct Imported {
    pub values: BTreeMap<&'static str, Value>,
    pub skipped: Vec<String>,
}

/// A float's shortest text, with a `.` so TOML reads it back as a float.
fn float_text(shown: String) -> String {
    if shown.contains(['.', 'e', 'E']) {
        shown
    } else {
        format!("{shown}.0")
    }
}

fn toml_text(f: &Field, value: Value) -> Result<String, ConfigFileError> {
    let error = |why: String| ConfigFileError::Value { path: f.path, why };
    let finite = |ok: bool, shown: String| {
        if ok {
            Ok(float_text(shown))
        } else {
            Err(error(format!("{shown} cannot be written to a file")))
        }
    };
    match value {
        Value::F64(v) => finite(v.is_finite(), v.to_string()),
        Value::F32(v) => finite(v.is_finite(), v.to_string()),
        Value::U32(v) => Ok(v.to_string()),
        Value::U64(v) => i64::try_from(v)
            .map(|v| v.to_string())
            .map_err(|_| error(format!("{v} is too large for a TOML integer"))),
        Value::Bool(v) => Ok(v.to_string()),
        Value::Enum(n) => match f.kind {
            Kind::Enum(names) => names
                .iter()
                .find(|(_, v)| *v == n)
                .map(|(name, _)| format!("\"{name}\""))
                .ok_or_else(|| error(format!("{n} is not a known name"))),
            _ => Err(error("not an enum".into())),
        },
    }
}

/// The config as TOML text. `exported` is an RFC 3339 UTC time.
///
/// Fails when `exported` is not a datetime, or on a value TOML cannot hold (a `u64` above
/// `i64::MAX`, NaN, infinity).
pub fn export(config: &Config, exported: &str) -> Result<String, ConfigFileError> {
    let exported: toml_edit::Datetime =
        exported
            .parse()
            .map_err(
                |e: toml_edit::DatetimeParseError| ConfigFileError::ExportTime {
                    exported: exported.into(),
                    error: e.to_string(),
                },
            )?;
    let mut out = format!("starfinder_config = {FORMAT_VERSION}\nexported = {exported}\n");
    let mut group = "";
    for f in fields() {
        let Some(value) = (f.get)(config) else {
            continue;
        };
        let text = toml_text(f, value)?;
        if f.group != group {
            group = f.group;
            let _ = write!(out, "\n[{group}]\n");
        }
        let comment = [f.unit, if f.reboot { "reboot" } else { "" }]
            .iter()
            .filter(|s| !s.is_empty())
            .copied()
            .collect::<Vec<_>>()
            .join(", ");
        let _ = write!(out, "{} = {text}", f.label);
        if !comment.is_empty() {
            let _ = write!(out, " # {comment}");
        }
        out.push('\n');
    }
    Ok(out)
}

fn read_value(f: &Field, v: &TomlValue) -> Result<Value, String> {
    let float = || match v {
        TomlValue::Float(x) => Ok(*x.value()),
        TomlValue::Integer(x) => Ok(*x.value() as f64),
        _ => Err(format!("expected a number, got {}", v.type_name())),
    };
    let whole = |max: u64| match v {
        TomlValue::Integer(x) => u64::try_from(*x.value())
            .ok()
            .filter(|n| *n <= max)
            .ok_or_else(|| format!("{} is out of range, expected 0 to {max}", x.value())),
        _ => Err(format!("expected a whole number, got {}", v.type_name())),
    };
    match f.kind {
        Kind::F64 => {
            let x = float()?;
            x.is_finite()
                .then_some(Value::F64(x))
                .ok_or_else(|| "expected a finite number".to_string())
        }
        Kind::F32 => {
            let x = float()? as f32;
            x.is_finite()
                .then_some(Value::F32(x))
                .ok_or_else(|| "expected a finite number".to_string())
        }
        Kind::U32 => whole(u64::from(u32::MAX)).map(|n| Value::U32(n as u32)),
        Kind::U64 => whole(i64::MAX as u64).map(Value::U64),
        Kind::Bool => match v {
            TomlValue::Boolean(x) => Ok(Value::Bool(*x.value())),
            _ => Err(format!("expected true or false, got {}", v.type_name())),
        },
        Kind::Enum(names) => {
            let list = || names.iter().map(|(n, _)| *n).collect::<Vec<_>>().join(", ");
            match v {
                TomlValue::String(s) => names
                    .iter()
                    .find(|(name, _)| *name == s.value())
                    .map(|(_, n)| Value::Enum(*n))
                    .ok_or_else(|| format!("`{}` is not one of {}", s.value(), list())),
                _ => Err(format!("expected one of {}", list())),
            }
        }
    }
}

fn visit(path: &str, item: &Item, out: &mut Imported) {
    let mut leaf = |value: &TomlValue| match field(path) {
        None => out.skipped.push(format!("{path}: unknown field")),
        Some(f) => match read_value(f, value) {
            Ok(v) => {
                out.values.insert(f.path, v);
            }
            Err(why) => out.skipped.push(format!("{path}: {why}")),
        },
    };
    match item {
        Item::Table(t) => {
            for (key, child) in t {
                visit(&format!("{path}.{key}"), child, out);
            }
        }
        Item::Value(TomlValue::InlineTable(t)) => {
            for (key, child) in t {
                let child = Item::Value(child.clone());
                visit(&format!("{path}.{key}"), &child, out);
            }
        }
        Item::Value(v) => leaf(v),
        _ => out.skipped.push(format!("{path}: unknown field")),
    }
}

/// Read the values a config file sets. Entries that do not fit the field table are listed in
/// `skipped`; a file that is not a starfinder config, or is newer than this reader, is an error.
pub fn import(text: &str) -> Result<Imported, ConfigFileError> {
    let doc: DocumentMut = text
        .parse()
        .map_err(|e: toml_edit::TomlError| ConfigFileError::Toml(e.to_string()))?;
    let version = doc
        .get("starfinder_config")
        .and_then(Item::as_integer)
        .ok_or(ConfigFileError::NotAConfig)?;
    if version > FORMAT_VERSION {
        return Err(ConfigFileError::TooNew(version));
    }
    let mut out = Imported {
        values: BTreeMap::new(),
        skipped: Vec::new(),
    };
    for (key, item) in doc.as_table() {
        if key != "starfinder_config" && key != "exported" {
            visit(key, item, &mut out);
        }
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::config_fields::{diff, partial_config};

    const WHEN: &str = "2026-12-23T21:04:00Z";

    fn sample(kind: Kind, n: usize) -> Value {
        match kind {
            Kind::F64 => Value::F64(100.0 + n as f64 * 0.25),
            Kind::F32 => Value::F32(0.1 + n as f32),
            Kind::U32 => Value::U32(n as u32 + 1),
            Kind::U64 => Value::U64(250_000 + n as u64),
            Kind::Bool => Value::Bool(n.is_multiple_of(2)),
            Kind::Enum(_) => Value::Enum(3),
        }
    }

    fn full() -> Config {
        let edits = fields()
            .iter()
            .enumerate()
            .map(|(n, f)| (f.path, sample(f.kind, n)))
            .collect();
        partial_config(&edits)
    }

    fn full_with(overrides: &[(&'static str, Value)]) -> Config {
        let mut c = full();
        for (path, v) in overrides {
            (field(path).unwrap().set)(&mut c, *v);
        }
        c
    }

    #[test]
    fn export_then_import_round_trips_every_field() {
        let c = full();
        let imported = import(&export(&c, WHEN).unwrap()).unwrap();
        assert!(imported.skipped.is_empty());
        assert_eq!(imported.values, diff(&Config::default(), &c));
        assert_eq!(imported.values.len(), fields().len());
    }

    #[test]
    fn export_writes_header_groups_and_comments() {
        let text = export(
            &full_with(&[
                ("az.gear_ratio", Value::F64(100.0)),
                ("log_forwarder.min_level", Value::Enum(3)),
            ]),
            WHEN,
        )
        .unwrap();
        assert!(text.starts_with("starfinder_config = 1\nexported = 2026-12-23T21:04:00Z\n"));
        assert!(text.contains("[az.pid]\n"));
        assert!(text.contains("gear_ratio = 100.0 # reboot\n"));
        assert!(text.contains("min_level = \"INFO\" # reboot\n"));
        assert!(text.contains("hold_band_deg = ") && text.contains(" # °\n"));
        assert!(text.contains(" # µs, reboot\n") || text.contains(" # µs\n"));
        let order = |h: &str| text.find(h).unwrap();
        assert!(order("[az.feedback]") < order("[az.pid]"));
        assert!(order("[az.pid]") < order("[az.output]"));
        assert!(order("[az.output]") < order("[az]\n"));
    }

    #[test]
    fn export_accepts_fractional_seconds() {
        let text = export(&Config::default(), "2026-12-23T21:04:00.123Z").unwrap();
        assert!(text.contains("exported = 2026-12-23T21:04:00.123Z\n"));
        assert!(export(&Config::default(), "yesterday").is_err());
    }

    #[test]
    fn export_refuses_a_u64_above_i64_max() {
        let c = partial_config(&BTreeMap::from([(
            "az.feedback.stale_timeout_us",
            Value::U64(u64::MAX),
        )]));
        assert!(
            export(&c, WHEN)
                .unwrap_err()
                .to_string()
                .contains("az.feedback.stale_timeout_us")
        );
    }

    #[test]
    fn import_of_a_partial_file_returns_only_its_fields() {
        let i = import("starfinder_config = 1\n[az.pid]\nkp = 0.8\n").unwrap();
        assert_eq!(i.values, BTreeMap::from([("az.pid.kp", Value::F64(0.8))]));
    }

    #[test]
    fn import_skips_unknown_wrong_type_and_negative() {
        let i = import(
            "starfinder_config = 1\n[az.pid]\nkq = 1.0\nkp = \"x\"\n[az.output]\ncenter_us = -5\n[log_forwarder]\nmin_level = \"LOUD\"\n",
        )
        .unwrap();
        assert!(i.values.is_empty());
        assert_eq!(i.skipped.len(), 4);
        assert!(i.skipped.iter().any(|s| s.starts_with("az.pid.kq: ")));
    }

    #[test]
    fn import_skips_out_of_range_and_non_finite() {
        let i = import(
            "starfinder_config = 1\n[az.output]\ncenter_us = 4294967296\n[az.pid]\nkp = nan\n",
        )
        .unwrap();
        assert!(i.values.is_empty());
        assert_eq!(i.skipped.len(), 2);
    }

    #[test]
    fn import_accepts_an_integer_for_a_float() {
        let i = import("starfinder_config = 1\n[az]\ngear_ratio = 100\n").unwrap();
        assert_eq!(i.values["az.gear_ratio"], Value::F64(100.0));
    }

    #[test]
    fn import_reads_dotted_and_inline_keys() {
        let i =
            import("starfinder_config = 1\naz.pid.kp = 0.5\nel = { pid = { ki = 2 } }\n").unwrap();
        assert_eq!(i.values["az.pid.kp"], Value::F64(0.5));
        assert_eq!(i.values["el.pid.ki"], Value::F64(2.0));
    }

    #[test]
    fn import_refuses_missing_or_newer_version_and_bad_syntax() {
        assert_eq!(
            import("[az.pid]\nkp = 0.8\n").unwrap_err(),
            ConfigFileError::NotAConfig
        );
        let newer = import("starfinder_config = 2\n").unwrap_err().to_string();
        assert!(newer.contains('2') && newer.contains('1'));
        assert!(import("starfinder_config = 1\n[az\n").is_err());
    }
}
