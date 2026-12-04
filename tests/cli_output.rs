use std::fs;
use std::io::ErrorKind;
use std::path::{Path, PathBuf};
use std::process::{Command, Output};
use std::sync::atomic::{AtomicU64, Ordering};

const REQUEST: &str = r#"{
    "format":"fb-product-codes/1",
    "request_id":{"source_mm":1.234},
    "blocks":[{"id":{"offset_mm":-0.004},"source_nominal_mm":640,"length_mm":640,"cuts":[]}]
}"#;

struct WorkDir(PathBuf);

impl WorkDir {
    fn new() -> Self {
        static SEQUENCE: AtomicU64 = AtomicU64::new(0);
        loop {
            let id = std::process::id();
            let number = SEQUENCE.fetch_add(1, Ordering::Relaxed);
            let path = std::env::temp_dir().join(format!("fb-layout-cli-test-{id}-{number}"));
            match fs::create_dir(&path) {
                Ok(()) => {
                    let dir = Self(path);
                    fs::write(dir.0.join("request.json"), REQUEST).unwrap();
                    return dir;
                }
                Err(error) if error.kind() == ErrorKind::AlreadyExists => continue,
                Err(error) => panic!("{}: {error}", path.display()),
            }
        }
    }

    fn run(&self, extra: &[&str]) -> Output {
        let profile = Path::new(env!("CARGO_MANIFEST_DIR")).join("profiles/banya-prototype.json");
        Command::new(env!("CARGO_BIN_EXE_fb-layout"))
            .current_dir(&self.0)
            .args(["--request", "request.json", "--profile"])
            .arg(profile)
            .args(["--result", "result.json"])
            .args(extra)
            .output()
            .unwrap()
    }

    fn files(&self) -> Vec<String> {
        let mut files: Vec<_> = fs::read_dir(&self.0)
            .unwrap()
            .map(|entry| entry.unwrap().file_name().into_string().unwrap())
            .collect();
        files.sort();
        files
    }
}

impl Drop for WorkDir {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

#[test]
fn candidate_option_requires_a_path() {
    let dir = WorkDir::new();
    for extra in [
        &["--candidate"][..],
        &["--candidate", "--physical", "physical.json"][..],
    ] {
        let output = dir.run(extra);
        assert_eq!(output.status.code(), Some(2));
        assert!(String::from_utf8(output.stderr)
            .unwrap()
            .contains("missing value for \"--candidate\""));
        assert_eq!(dir.files(), ["request.json"]);
    }
}

#[test]
fn failed_publish_cleans_own_temporary_and_can_retry() {
    let dir = WorkDir::new();
    let result = dir.0.join("result.json");
    let foreign_temporary = dir.0.join("result.json.tmp");
    let backup = dir.0.join("backup");
    fs::create_dir(&result).unwrap();
    fs::write(result.join("data"), "existing destination data").unwrap();
    fs::write(&foreign_temporary, "foreign temporary data").unwrap();

    let output = dir.run(&[]);
    assert_eq!(output.status.code(), Some(2));
    assert!(String::from_utf8(output.stderr)
        .unwrap()
        .contains("replace result.json"));
    assert_eq!(
        dir.files(),
        ["request.json", "result.json", "result.json.tmp"]
    );
    assert_eq!(
        fs::read(result.join("data")).unwrap(),
        b"existing destination data"
    );
    assert_eq!(
        fs::read(&foreign_temporary).unwrap(),
        b"foreign temporary data"
    );

    fs::rename(&result, &backup).unwrap();
    fs::write(&result, "previous result").unwrap();
    let output = dir.run(&[]);
    assert!(output.status.success(), "{:?}", output);
    assert_eq!(
        dir.files(),
        ["backup", "request.json", "result.json", "result.json.tmp"]
    );
    assert_eq!(
        fs::read(&foreign_temporary).unwrap(),
        b"foreign temporary data"
    );
    assert_eq!(
        fs::read(result).unwrap(),
        r#"{"blocks":[{"code1":"П640","code2":"П640","id":{"offset_mm":0.0},"nominal_length_mm":640.0}],"format":"fb-product-codes/1","request_id":{"source_mm":1.23}}"#.as_bytes()
    );
}
