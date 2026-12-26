//! Times as the app writes them, always in UTC.

use chrono::{DateTime, SecondsFormat, Utc};
use std::time::SystemTime;

/// `YYYY-MM-DDTHH:MM:SS.mmmZ`
pub fn iso8601(at: SystemTime) -> String {
    DateTime::<Utc>::from(at).to_rfc3339_opts(SecondsFormat::Millis, true)
}

/// `{prefix}-YYYYMMDD-HHMMSS`
pub fn stamped_name(prefix: &str, at: SystemTime) -> String {
    let stamp = DateTime::<Utc>::from(at).format("%Y%m%d-%H%M%S");
    format!("{prefix}-{stamp}")
}

/// `HH:MM:SS`
pub fn time_of_day(at: SystemTime) -> String {
    DateTime::<Utc>::from(at).format("%H:%M:%S").to_string()
}

/// `HH:MM`
pub fn hour_minute(at: SystemTime) -> String {
    DateTime::<Utc>::from(at).format("%H:%M").to_string()
}

/// `YYYY-MM-DD HH:MM:SS` from Unix milliseconds; "—" for a time no calendar holds.
pub fn date_time(unix_ms: i64) -> String {
    DateTime::from_timestamp_millis(unix_ms).map_or("—".into(), |at| {
        at.format("%Y-%m-%d %H:%M:%S").to_string()
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{Duration, UNIX_EPOCH};

    #[test]
    fn times_are_written_in_utc() {
        // 2028-02-29T23:05:09.0478Z: a leap day, and milliseconds cut rather than rounded.
        let at = UNIX_EPOCH + Duration::from_micros(1_835_478_309_047_800);
        assert_eq!(iso8601(at), "2028-02-29T23:05:09.047Z");
        assert_eq!(stamped_name("log", at), "log-20280229-230509");
        assert_eq!(time_of_day(at), "23:05:09");
        assert_eq!(hour_minute(at), "23:05");
        assert_eq!(date_time(1_835_478_309_047), "2028-02-29 23:05:09");
        assert_eq!(date_time(i64::MAX), "—");
    }
}
