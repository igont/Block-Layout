use std::ffi::OsStr;
use std::fs::{self, File, OpenOptions};
use std::io::{BufWriter, ErrorKind, Write};
use std::path::{Path, PathBuf};
use std::sync::atomic::{AtomicU64, Ordering};

use serde_json::Value;

pub(super) fn publish_json(path: &Path, mut value: Value) -> Result<(), String> {
    fb_layout::precision::normalize_result(&mut value);
    publish_normalized(path, &value)
}

pub(super) fn publish_normalized(path: &Path, value: &Value) -> Result<(), String> {
    let parent = path
        .parent()
        .ok_or_else(|| "result path has no parent".to_string())?;
    fs::create_dir_all(parent).map_err(|e| format!("{}: {e}", parent.display()))?;

    let (temporary, file) = create_temporary(parent, path.file_name())?;
    let published = write_json(file, value)
        .map_err(|e| format!("write JSON for {}: {e}", path.display()))
        .and_then(|()| {
            fs::rename(&temporary, path).map_err(|e| format!("replace {}: {e}", path.display()))
        });

    if let Err(error) = published {
        if let Err(cleanup) = fs::remove_file(&temporary) {
            if cleanup.kind() != ErrorKind::NotFound {
                return Err(format!(
                    "{error}\nremove {}: {cleanup}",
                    temporary.display()
                ));
            }
        }
        return Err(error);
    }
    Ok(())
}

fn create_temporary(parent: &Path, destination: Option<&OsStr>) -> Result<(PathBuf, File), String> {
    static SEQUENCE: AtomicU64 = AtomicU64::new(0);
    let id = std::process::id();
    loop {
        let number = SEQUENCE.fetch_add(1, Ordering::Relaxed);
        let name = format!(".fb-layout-{id}-{number}.tmp");
        if destination.is_some_and(|destination| destination.eq_ignore_ascii_case(&name)) {
            continue;
        }
        let path = parent.join(name);
        match OpenOptions::new().write(true).create_new(true).open(&path) {
            Ok(file) => return Ok((path, file)),
            Err(error) if error.kind() == ErrorKind::AlreadyExists => continue,
            Err(error) => return Err(format!("create {}: {error}", path.display())),
        }
    }
}

fn write_json(file: File, value: &Value) -> std::io::Result<()> {
    let mut writer = BufWriter::new(file);
    serde_json::to_writer(&mut writer, value)?;
    writer.flush()?;
    writer.get_ref().sync_all()
}
