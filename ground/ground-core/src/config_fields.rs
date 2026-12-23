//! The editable configuration as a table of fields.
//!
//! One [`Field`] per leaf of `Config` in `config.proto`, in proto order. The table carries only
//! what the laptop needs to show, parse and move a value: type, unit, and whether the telescope
//! applies it only at the next boot. Bounds and cross-field rules stay on the telescope.

use std::collections::BTreeMap;
use std::sync::LazyLock;

use starfinder_proto::Config;

/// One field's value, typed as in the proto.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Value {
    F64(f64),
    F32(f32),
    U32(u32),
    U64(u64),
    Bool(bool),
    /// An enum's number; [`Kind::Enum`] names it.
    Enum(i32),
}

/// A field's type. `Enum` carries the names the laptop offers.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Kind {
    F64,
    F32,
    U32,
    U64,
    Bool,
    Enum(&'static [(&'static str, i32)]),
}

/// `LogLevel`'s values without the `LOG_LEVEL_` prefix; `UNSPECIFIED` is not offered.
pub const LOG_LEVELS: &[(&str, i32)] = &[
    ("ERROR", 1),
    ("WARN", 2),
    ("INFO", 3),
    ("DEBUG", 4),
    ("VERBOSE", 5),
];

/// One row of the table.
pub struct Field {
    /// Dotted proto path, e.g. `az.pid.kp`.
    pub path: &'static str,
    /// The path without its last segment, e.g. `az.pid`.
    pub group: &'static str,
    /// The last path segment, e.g. `kp`.
    pub label: &'static str,
    /// Display unit from the name's suffix, or `""`.
    pub unit: &'static str,
    pub kind: Kind,
    /// The telescope applies this only at its next boot.
    pub reboot: bool,
    pub get: fn(&Config) -> Option<Value>,
    /// Panics if the value's variant does not match `kind`.
    pub set: fn(&mut Config, Value),
}

fn unit_of(label: &str) -> &'static str {
    const UNITS: [(&str, &str); 6] = [
        ("_deg", "°"),
        ("_dps", "°/s"),
        ("_dps2", "°/s²"),
        ("_us", "µs"),
        ("_g", "g"),
        ("_hz", "Hz"),
    ];
    UNITS
        .iter()
        .find(|(suffix, _)| label.ends_with(suffix))
        .map_or("", |(_, unit)| unit)
}

fn field_row(
    path: &'static str,
    kind: Kind,
    reboot: bool,
    get: fn(&Config) -> Option<Value>,
    set: fn(&mut Config, Value),
) -> Field {
    let (group, label) = path.rsplit_once('.').expect("a field path has a group");
    Field {
        path,
        group,
        label,
        unit: unit_of(label),
        kind,
        reboot,
        get,
        set,
    }
}

/// One row: `path`, kind, reboot flag, the `Value` variant, the message fields leading to the
/// leaf, and the leaf.
macro_rules! row {
    ($path:expr, $kind:expr, $reboot:expr, $var:ident, [$($mid:ident),*], $leaf:ident) => {
        field_row(
            $path,
            $kind,
            $reboot,
            |c| {
                $( let c = c.$mid.as_ref()?; )*
                c.$leaf.map(Value::$var)
            },
            |c, v| {
                $( let c = c.$mid.get_or_insert_with(Default::default); )*
                match v {
                    Value::$var(x) => c.$leaf = Some(x),
                    other => panic!("{}: {other:?} does not match its kind", $path),
                }
            },
        )
    };
}

/// The rows of one axis, written once.
macro_rules! axis_rows {
    ($ax:ident, $v:ident) => {{
        macro_rules! p {
            ($rest:literal) => {
                concat!(stringify!($ax), ".", $rest)
            };
        }
        $v.extend([
            row!(
                p!("feedback.duty_min"),
                Kind::F64,
                true,
                F64,
                [$ax, feedback],
                duty_min
            ),
            row!(
                p!("feedback.duty_max"),
                Kind::F64,
                true,
                F64,
                [$ax, feedback],
                duty_max
            ),
            row!(
                p!("feedback.period_min_us"),
                Kind::U32,
                false,
                U32,
                [$ax, feedback],
                period_min_us
            ),
            row!(
                p!("feedback.period_max_us"),
                Kind::U32,
                false,
                U32,
                [$ax, feedback],
                period_max_us
            ),
            row!(
                p!("feedback.stale_timeout_us"),
                Kind::U64,
                false,
                U64,
                [$ax, feedback],
                stale_timeout_us
            ),
            row!(
                p!("feedback.max_shaft_speed_dps"),
                Kind::F64,
                false,
                F64,
                [$ax, feedback],
                max_shaft_speed_dps
            ),
            row!(p!("pid.kp"), Kind::F64, false, F64, [$ax, pid], kp),
            row!(p!("pid.ki"), Kind::F64, false, F64, [$ax, pid], ki),
            row!(p!("pid.kd"), Kind::F64, false, F64, [$ax, pid], kd),
            row!(
                p!("pid.integral_limit"),
                Kind::F64,
                false,
                F64,
                [$ax, pid],
                integral_limit
            ),
            row!(
                p!("pid.derivative_filter_us"),
                Kind::U64,
                false,
                U64,
                [$ax, pid],
                derivative_filter_us
            ),
            row!(
                p!("output.center_us"),
                Kind::U32,
                false,
                U32,
                [$ax, output],
                center_us
            ),
            row!(
                p!("output.deadband_us"),
                Kind::U32,
                false,
                U32,
                [$ax, output],
                deadband_us
            ),
            row!(
                p!("output.max_offset_us"),
                Kind::U32,
                false,
                U32,
                [$ax, output],
                max_offset_us
            ),
            row!(
                p!("output.min_speed_dps"),
                Kind::F64,
                false,
                F64,
                [$ax, output],
                min_speed_dps
            ),
            row!(
                p!("output.max_speed_dps"),
                Kind::F64,
                false,
                F64,
                [$ax, output],
                max_speed_dps
            ),
            row!(p!("gear_ratio"), Kind::F64, true, F64, [$ax], gear_ratio),
            row!(p!("reversed"), Kind::Bool, true, Bool, [$ax], reversed),
            row!(
                p!("hold_band_deg"),
                Kind::F64,
                false,
                F64,
                [$ax],
                hold_band_deg
            ),
            row!(
                p!("settle_tolerance_deg"),
                Kind::F64,
                false,
                F64,
                [$ax],
                settle_tolerance_deg
            ),
            row!(
                p!("max_rate_dps"),
                Kind::F64,
                false,
                F64,
                [$ax],
                max_rate_dps
            ),
            row!(
                p!("max_accel_dps2"),
                Kind::F64,
                false,
                F64,
                [$ax],
                max_accel_dps2
            ),
        ]);
    }};
}

static FIELDS: LazyLock<Vec<Field>> = LazyLock::new(|| {
    let mut v = Vec::new();
    axis_rows!(az, v);
    axis_rows!(el, v);
    axis_rows!(focus, v);
    v.extend([
        row!(
            "supervisor.horizon_limit_deg",
            Kind::F64,
            false,
            F64,
            [supervisor],
            horizon_limit_deg
        ),
        row!(
            "supervisor.horizon_hysteresis_deg",
            Kind::F64,
            false,
            F64,
            [supervisor],
            horizon_hysteresis_deg
        ),
        row!(
            "supervisor.imu_implausible_timeout_us",
            Kind::U64,
            false,
            U64,
            [supervisor],
            imu_implausible_timeout_us
        ),
        row!(
            "supervisor.settle_timeout_us",
            Kind::U64,
            false,
            U64,
            [supervisor],
            settle_timeout_us
        ),
        row!(
            "imu.gravity_tolerance_g",
            Kind::F64,
            false,
            F64,
            [imu],
            gravity_tolerance_g
        ),
        row!(
            "imu.filter_time_constant_us",
            Kind::U64,
            false,
            U64,
            [imu],
            filter_time_constant_us
        ),
        row!(
            "imu.stale_timeout_us",
            Kind::U64,
            false,
            U64,
            [imu],
            stale_timeout_us
        ),
        row!(
            "network.telemetry_rate_hz",
            Kind::F32,
            true,
            F32,
            [network],
            telemetry_rate_hz
        ),
        row!(
            "network.link_silence_timeout_us",
            Kind::U64,
            true,
            U64,
            [network],
            link_silence_timeout_us
        ),
        row!(
            "gps.stale_timeout_us",
            Kind::U64,
            true,
            U64,
            [gps],
            stale_timeout_us
        ),
        row!(
            "log_forwarder.min_level",
            Kind::Enum(LOG_LEVELS),
            true,
            Enum,
            [log_forwarder],
            min_level
        ),
        row!(
            "log_forwarder.lines_per_step",
            Kind::U32,
            true,
            U32,
            [log_forwarder],
            lines_per_step
        ),
    ]);
    v
});

/// Every editable field, in proto order.
pub fn fields() -> &'static [Field] {
    &FIELDS
}

/// The field at a dotted path.
pub fn field(path: &str) -> Option<&'static Field> {
    fields().iter().find(|f| f.path == path)
}

/// A `Config` carrying only the given values: the payload of a `ConfigSet`.
///
/// Panics on a path outside the table or a value of the wrong type.
pub fn partial_config(edits: &BTreeMap<&'static str, Value>) -> Config {
    let mut config = Config::default();
    for (path, value) in edits {
        let f = field(path).unwrap_or_else(|| panic!("{path} is not a config field"));
        (f.set)(&mut config, *value);
    }
    config
}

/// Every field where `to` has a value and `from` has a different one or none.
pub fn diff(from: &Config, to: &Config) -> BTreeMap<&'static str, Value> {
    fields()
        .iter()
        .filter_map(|f| {
            let new = (f.get)(to)?;
            ((f.get)(from) != Some(new)).then_some((f.path, new))
        })
        .collect()
}

/// Parse a user's text as the field's type. Unsigned integers take decimal digits only.
pub fn parse(field: &Field, text: &str) -> Result<Value, String> {
    let text = text.trim();
    let expected = |what: &str| format!("expected {what}, got `{text}`");
    let digits = |what: &str| {
        if !text.is_empty() && text.bytes().all(|b| b.is_ascii_digit()) {
            Ok(())
        } else {
            Err(expected(what))
        }
    };
    match field.kind {
        Kind::F64 => text
            .parse::<f64>()
            .ok()
            .filter(|v| v.is_finite())
            .map(Value::F64)
            .ok_or_else(|| expected("a finite number")),
        Kind::F32 => text
            .parse::<f32>()
            .ok()
            .filter(|v| v.is_finite())
            .map(Value::F32)
            .ok_or_else(|| expected("a finite number")),
        Kind::U32 => {
            digits("a whole number, 0 or more")?;
            text.parse()
                .map(Value::U32)
                .map_err(|_| expected("a whole number up to 4294967295"))
        }
        Kind::U64 => {
            digits("a whole number, 0 or more")?;
            text.parse()
                .map(Value::U64)
                .map_err(|_| expected("a whole number that fits 64 bits"))
        }
        Kind::Bool => match text {
            "true" => Ok(Value::Bool(true)),
            "false" => Ok(Value::Bool(false)),
            _ => Err(expected("true or false")),
        },
        Kind::Enum(names) => names
            .iter()
            .find(|(name, _)| *name == text)
            .map(|(_, n)| Value::Enum(*n))
            .ok_or_else(|| {
                let list: Vec<&str> = names.iter().map(|(name, _)| *name).collect();
                expected(&format!("one of {}", list.join(", ")))
            }),
    }
}

/// A value as text that [`parse`] reads back to the same value.
pub fn format(value: Value, kind: Kind) -> String {
    match value {
        Value::F64(v) => v.to_string(),
        Value::F32(v) => v.to_string(),
        Value::U32(v) => v.to_string(),
        Value::U64(v) => v.to_string(),
        Value::Bool(v) => v.to_string(),
        Value::Enum(n) => match kind {
            Kind::Enum(names) => names
                .iter()
                .find(|(_, v)| *v == n)
                .map(|(name, _)| (*name).to_string()),
            _ => None,
        }
        .unwrap_or_else(|| n.to_string()),
    }
}

#[cfg(test)]
mod tests {
    use std::collections::BTreeSet;

    use super::*;

    fn sample(kind: Kind) -> Value {
        match kind {
            Kind::F64 => Value::F64(1.25),
            Kind::F32 => Value::F32(2.5),
            Kind::U32 => Value::U32(7),
            Kind::U64 => Value::U64(9),
            Kind::Bool => Value::Bool(true),
            Kind::Enum(_) => Value::Enum(2),
        }
    }

    fn kind_name(kind: Kind) -> &'static str {
        match kind {
            Kind::F64 => "F64",
            Kind::F32 => "F32",
            Kind::U32 => "U32",
            Kind::U64 => "U64",
            Kind::Bool => "Bool",
            Kind::Enum(_) => "Enum",
        }
    }

    fn walk(
        msg: &prost_types::DescriptorProto,
        all: &[prost_types::DescriptorProto],
        prefix: &str,
        out: &mut BTreeMap<String, &'static str>,
    ) {
        use prost_types::field_descriptor_proto::Type;
        for f in &msg.field {
            let path = format!("{prefix}{}", f.name());
            match f.r#type() {
                Type::Message => {
                    let name = f.type_name().rsplit('.').next().unwrap();
                    let inner = all.iter().find(|m| m.name() == name).unwrap();
                    walk(inner, all, &format!("{path}."), out);
                }
                Type::Double => drop(out.insert(path, "F64")),
                Type::Float => drop(out.insert(path, "F32")),
                Type::Uint32 => drop(out.insert(path, "U32")),
                Type::Uint64 => drop(out.insert(path, "U64")),
                Type::Bool => drop(out.insert(path, "Bool")),
                Type::Enum => drop(out.insert(path, "Enum")),
                other => panic!("{path}: unmapped proto type {other:?}"),
            }
        }
    }

    #[test]
    fn table_matches_config_proto() {
        let set = protox::compile(
            ["config.proto"],
            [concat!(env!("CARGO_MANIFEST_DIR"), "/../../proto")],
        )
        .unwrap();
        let file = &set.file[0];
        let config = file
            .message_type
            .iter()
            .find(|m| m.name() == "Config")
            .unwrap();
        let mut proto_leaves = BTreeMap::new();
        walk(config, &file.message_type, "", &mut proto_leaves);
        let table_leaves: BTreeMap<String, &str> = fields()
            .iter()
            .map(|f| (f.path.to_string(), kind_name(f.kind)))
            .collect();
        assert_eq!(proto_leaves, table_leaves);
    }

    #[test]
    fn every_field_round_trips_through_get_and_set() {
        for f in fields() {
            let mut c = Config::default();
            assert_eq!((f.get)(&c), None, "{}", f.path);
            let v = sample(f.kind);
            (f.set)(&mut c, v);
            assert_eq!((f.get)(&c), Some(v), "{}", f.path);
        }
    }

    #[test]
    fn partial_config_carries_only_the_edits() {
        let edits = BTreeMap::from([
            ("az.pid.kp", Value::F64(0.8)),
            ("log_forwarder.min_level", Value::Enum(2)),
        ]);
        let c = partial_config(&edits);
        assert_eq!(c.az.as_ref().unwrap().pid.as_ref().unwrap().kp, Some(0.8));
        assert_eq!(c.az.as_ref().unwrap().pid.as_ref().unwrap().ki, None);
        assert_eq!(c.el, None);
        assert_eq!(c.log_forwarder.as_ref().unwrap().min_level, Some(2));
    }

    #[test]
    fn diff_lists_only_changed_fields() {
        let a = partial_config(&BTreeMap::from([
            ("az.pid.kp", Value::F64(0.8)),
            ("gps.stale_timeout_us", Value::U64(5)),
        ]));
        let b = partial_config(&BTreeMap::from([
            ("az.pid.kp", Value::F64(0.9)),
            ("gps.stale_timeout_us", Value::U64(5)),
        ]));
        assert_eq!(
            diff(&a, &b),
            BTreeMap::from([("az.pid.kp", Value::F64(0.9))])
        );
    }

    #[test]
    fn diff_lists_fields_absent_from_the_old_config() {
        let b = partial_config(&BTreeMap::from([("az.reversed", Value::Bool(true))]));
        assert_eq!(
            diff(&Config::default(), &b),
            BTreeMap::from([("az.reversed", Value::Bool(true))])
        );
        assert!(diff(&b, &Config::default()).is_empty());
    }

    #[test]
    fn reboot_flags_are_the_config_store_list() {
        let reboot: BTreeSet<&str> = fields()
            .iter()
            .filter(|f| f.reboot)
            .map(|f| f.path)
            .collect();
        let mut expected = BTreeSet::from([
            "network.telemetry_rate_hz",
            "network.link_silence_timeout_us",
            "gps.stale_timeout_us",
            "log_forwarder.min_level",
            "log_forwarder.lines_per_step",
        ]);
        for ax in ["az", "el", "focus"] {
            for leaf in [
                "gear_ratio",
                "reversed",
                "feedback.duty_min",
                "feedback.duty_max",
            ] {
                expected.insert(Box::leak(format!("{ax}.{leaf}").into_boxed_str()));
            }
        }
        assert_eq!(reboot.len(), 17);
        assert_eq!(reboot, expected);
    }

    #[test]
    fn groups_and_labels_split_the_path() {
        let f = field("az.pid.kp").unwrap();
        assert_eq!((f.group, f.label), ("az.pid", "kp"));
        let f = field("az.reversed").unwrap();
        assert_eq!((f.group, f.label), ("az", "reversed"));
        assert!(fields().iter().all(|f| !f.group.is_empty()));
    }

    #[test]
    fn units_follow_the_name_suffix() {
        assert_eq!(field("az.max_accel_dps2").unwrap().unit, "°/s²");
        assert_eq!(field("az.feedback.stale_timeout_us").unwrap().unit, "µs");
        assert_eq!(field("imu.gravity_tolerance_g").unwrap().unit, "g");
        assert_eq!(field("az.pid.kp").unwrap().unit, "");
    }

    #[test]
    fn parse_checks_type_sign_and_finiteness() {
        let kp = field("az.pid.kp").unwrap();
        let center = field("az.output.center_us").unwrap();
        assert_eq!(parse(kp, " 1e-3 "), Ok(Value::F64(0.001)));
        assert!(
            parse(kp, "1,5").is_err() && parse(kp, "nan").is_err() && parse(kp, "inf").is_err()
        );
        assert!(
            parse(center, "-3").is_err()
                && parse(center, "+3").is_err()
                && parse(center, "1.5").is_err()
        );
        assert_eq!(
            parse(field("az.reversed").unwrap(), "true"),
            Ok(Value::Bool(true))
        );
        assert_eq!(
            parse(field("log_forwarder.min_level").unwrap(), "WARN"),
            Ok(Value::Enum(2))
        );
        assert!(parse(field("log_forwarder.min_level").unwrap(), "UNSPECIFIED").is_err());
    }

    #[test]
    fn format_round_trips_floats() {
        let kp = field("az.pid.kp").unwrap();
        let v = Value::F64(0.1 + 0.2);
        assert_eq!(parse(kp, &format(v, kp.kind)), Ok(v));
    }

    #[test]
    fn format_names_enums() {
        let lvl = field("log_forwarder.min_level").unwrap();
        assert_eq!(format(Value::Enum(4), lvl.kind), "DEBUG");
    }
}
