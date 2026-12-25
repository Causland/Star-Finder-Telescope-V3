//! Saves a photo as a JPEG with a JSON sidecar of when, where and how it was taken.

use super::Photo;
use chrono::{DateTime, Local, SecondsFormat, Utc};
use serde_json::json;
use std::fs::File;
use std::io::Write;
use std::path::{Path, PathBuf};
use std::time::SystemTime;

/// What the sidecar records.
#[derive(Clone, Debug, PartialEq)]
pub struct PhotoMeta {
    pub utc: SystemTime,
    /// The tracked target's name.
    pub target: Option<String>,
    /// The az and el axis angles, from the telescope's own zero; not sky coordinates.
    pub az_el_deg: Option<(f64, f64)>,
    /// Apparent right ascension and declination of the tracked target, from the Earth's
    /// centre.
    pub ra_dec_deg: Option<(f64, f64)>,
    pub focus: Option<f64>,
    pub auto_exposure: bool,
    pub exposure_us: u32,
    pub gain: f32,
    pub capture_id: u32,
    pub firmware_version: String,
}

#[derive(Debug, thiserror::Error)]
pub enum SaveError {
    #[error("cannot save the photo in {}: {error}", dir.display())]
    Photo { dir: PathBuf, error: std::io::Error },
    /// The photo itself is saved.
    #[error("saved {}, but not its details: {error}", photo.display())]
    Sidecar {
        photo: PathBuf,
        error: std::io::Error,
    },
}

/// Saves `photo` in `dir`, which must exist, as `YYYY-MM-DD_HH-MM-SS_<target>.jpg` in local
/// time (`untracked` without a target), with `meta` beside it as `.json`. A name already
/// taken gets `-2`, `-3` and so on. Returns the JPEG's path.
///
/// Both files are written under a temporary name (`.part`) and renamed once complete, so a
/// partial file never looks finished. Blocks on the disk.
pub fn save(dir: &Path, photo: &Photo, meta: &PhotoMeta) -> Result<PathBuf, SaveError> {
    let path = free_path(dir, &stem(meta));
    write_whole(&path, &photo.jpeg).map_err(|error| SaveError::Photo {
        dir: dir.to_path_buf(),
        error,
    })?;
    match write_whole(&path.with_extension("json"), sidecar(meta).as_bytes()) {
        Ok(()) => Ok(path),
        Err(error) => Err(SaveError::Sidecar { photo: path, error }),
    }
}

fn stem(meta: &PhotoMeta) -> String {
    let local: DateTime<Local> = meta.utc.into();
    let target: String = meta
        .target
        .as_deref()
        .filter(|name| !name.is_empty())
        .unwrap_or("untracked")
        .chars()
        .map(|c| match c {
            c if c.is_ascii_alphanumeric() || c == '-' => c,
            _ => '_',
        })
        .collect();
    format!("{}_{target}", local.format("%Y-%m-%d_%H-%M-%S"))
}

/// The first of `stem.jpg`, `stem-2.jpg`, … for which neither the photo nor its sidecar
/// exists.
fn free_path(dir: &Path, stem: &str) -> PathBuf {
    let taken = |path: &PathBuf| path.exists() || path.with_extension("json").exists();
    std::iter::once(format!("{stem}.jpg"))
        .chain((2u32..).map(|n| format!("{stem}-{n}.jpg")))
        .map(|name| dir.join(name))
        .find(|path| !taken(path))
        .expect("some number is free")
}

/// Writes `path` under a temporary name, then renames it. On failure nothing is left.
fn write_whole(path: &Path, bytes: &[u8]) -> std::io::Result<()> {
    let mut part = path.as_os_str().to_owned();
    part.push(".part");
    let part = PathBuf::from(part);
    let written = File::create(&part).and_then(|mut file| {
        file.write_all(bytes)?;
        file.sync_all()
    });
    let result = written.and_then(|()| std::fs::rename(&part, path));
    if result.is_err() {
        let _ = std::fs::remove_file(&part);
    }
    result
}

fn sidecar(meta: &PhotoMeta) -> String {
    let utc: DateTime<Utc> = meta.utc.into();
    // Without the digits an f32 gains on its way to JSON's f64 (2.2 → 2.200000047…).
    let gain = (f64::from(meta.gain) * 1000.0).round() / 1000.0;
    let details = json!({
        "utc": utc.to_rfc3339_opts(SecondsFormat::Millis, true),
        "target": meta.target,
        "az_axis_deg": meta.az_el_deg.map(|(az, _)| az),
        "el_axis_deg": meta.az_el_deg.map(|(_, el)| el),
        "ra_deg": meta.ra_dec_deg.map(|(ra, _)| ra),
        "dec_deg": meta.ra_dec_deg.map(|(_, dec)| dec),
        "focus_deg": meta.focus,
        "auto_exposure": meta.auto_exposure,
        "exposure_us": meta.exposure_us,
        "gain": gain,
        "capture_id": meta.capture_id,
        "firmware_version": meta.firmware_version,
    });
    format!("{details:#}\n")
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::time::{Duration, UNIX_EPOCH};

    fn photo() -> Photo {
        Photo {
            capture_id: 4,
            jpeg: vec![0xFF, 0xD8, 1, 2, 3, 0xFF, 0xD9],
        }
    }

    fn meta(target: Option<&str>) -> PhotoMeta {
        PhotoMeta {
            utc: UNIX_EPOCH + Duration::from_millis(1_798_146_273_500),
            target: target.map(Into::into),
            az_el_deg: Some((181.5, 42.25)),
            ra_dec_deg: Some((83.0, -5.5)),
            focus: Some(12.5),
            auto_exposure: false,
            exposure_us: 2000,
            gain: 2.5,
            capture_id: 4,
            firmware_version: "v1.2".into(),
        }
    }

    /// The expected name, without its extension, in this computer's local time.
    fn stem(target: &str) -> String {
        let local: DateTime<Local> = meta(None).utc.into();
        format!("{}_{target}", local.format("%Y-%m-%d_%H-%M-%S"))
    }

    fn names(dir: &Path) -> Vec<String> {
        let mut names: Vec<String> = std::fs::read_dir(dir)
            .unwrap()
            .map(|entry| entry.unwrap().file_name().into_string().unwrap())
            .collect();
        names.sort();
        names
    }

    #[test]
    fn save_writes_jpeg_and_sidecar() {
        let dir = tempfile::tempdir().unwrap();
        let path = save(dir.path(), &photo(), &meta(Some("Moon"))).unwrap();
        let stem = stem("Moon");
        assert_eq!(path, dir.path().join(format!("{stem}.jpg")));
        assert_eq!(std::fs::read(&path).unwrap(), photo().jpeg);
        assert_eq!(
            names(dir.path()),
            [format!("{stem}.jpg"), format!("{stem}.json")],
            "no temporary file is left"
        );
        let sidecar: serde_json::Value =
            serde_json::from_slice(&std::fs::read(path.with_extension("json")).unwrap()).unwrap();
        assert_eq!(
            sidecar,
            json!({
                "utc": "2026-12-24T21:04:33.500Z",
                "target": "Moon",
                "az_axis_deg": 181.5,
                "el_axis_deg": 42.25,
                "ra_deg": 83.0,
                "dec_deg": -5.5,
                "focus_deg": 12.5,
                "auto_exposure": false,
                "exposure_us": 2000,
                "gain": 2.5,
                "capture_id": 4,
                "firmware_version": "v1.2",
            })
        );
    }

    #[test]
    fn save_collision_and_unwritable() {
        let dir = tempfile::tempdir().unwrap();
        let name = |path: PathBuf| path.file_name().unwrap().to_str().unwrap().to_string();
        let stem = stem("untracked");
        let save_one = || name(save(dir.path(), &photo(), &meta(None)).unwrap());
        assert_eq!(save_one(), format!("{stem}.jpg"));
        assert_eq!(save_one(), format!("{stem}-2.jpg"));
        assert_eq!(save_one(), format!("{stem}-3.jpg"));

        let missing = dir.path().join("missing");
        let error = save(&missing, &photo(), &meta(None)).unwrap_err();
        assert!(error.to_string().contains("missing"), "{error}");
        assert!(!missing.exists());
    }

    #[test]
    fn save_reports_a_sidecar_that_could_not_be_written() {
        let dir = tempfile::tempdir().unwrap();
        // A folder in the way of the sidecar's temporary file.
        let blocker = format!("{}.json.part", stem("untracked"));
        std::fs::create_dir(dir.path().join(blocker)).unwrap();
        let error = save(dir.path(), &photo(), &meta(None)).unwrap_err();
        let SaveError::Sidecar { photo: path, .. } = &error else {
            panic!("{error:?}");
        };
        assert_eq!(std::fs::read(path).unwrap(), photo().jpeg);
    }

    #[test]
    fn save_sanitizes_target() {
        let dir = tempfile::tempdir().unwrap();
        for (target, expected) in [
            ("../Sgr A*", "___Sgr_A_"),
            ("M31 (Andromeda)", "M31__Andromeda_"),
            ("", "untracked"),
        ] {
            let path = save(dir.path(), &photo(), &meta(Some(target))).unwrap();
            assert_eq!(path, dir.path().join(format!("{}.jpg", stem(expected))));
        }
    }
}
