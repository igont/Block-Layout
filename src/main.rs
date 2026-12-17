mod output;

use std::collections::BTreeMap;
use std::ffi::OsStr;
use std::fs::File;
use std::io::BufReader;
use std::path::{Path, PathBuf};

use fb_layout::api::{ApiFailure, LayoutRequest};
use fb_layout::exchange::{self, ExchangeRequest};
use fb_layout::layout::Profile;
use serde_json::Value;

struct Arguments {
    request: PathBuf,
    profile: PathBuf,
    result: PathBuf,
    candidate: Option<PathBuf>,
    physical: Option<PathBuf>,
    codes_only: bool,
}

impl Arguments {
    fn read() -> Result<Self, String> {
        let mut values = BTreeMap::new();
        let mut args = std::env::args_os().skip(1);
        while let Some(key) = args.next() {
            let value = args
                .next()
                .filter(|value| {
                    !matches!(
                        value.to_str(),
                        Some(
                            "--request"
                                | "--profile"
                                | "--result"
                                | "--candidate"
                                | "--physical"
                                | "--codes-only"
                        )
                    )
                })
                .ok_or_else(|| format!("missing value for {key:?}"))?;
            values.entry(key).or_insert(value);
        }
        let mut take = |name: &str| values.remove(OsStr::new(name)).map(PathBuf::from);
        let required = |value: Option<PathBuf>, name: &str| {
            value.ok_or_else(|| format!("missing {name}; usage: fb-layout --request input.json --profile catalog.json --result result.json"))
        };
        Ok(Self {
            request: required(take("--request"), "--request")?,
            profile: required(take("--profile"), "--profile")?,
            result: required(take("--result"), "--result")?,
            candidate: take("--candidate"),
            physical: take("--physical"),
            codes_only: take("--codes-only").as_deref() == Some(Path::new("true")),
        })
    }
}

fn read_json<T: serde::de::DeserializeOwned>(path: &Path) -> Result<T, String> {
    let file = File::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
    serde_json::from_reader(BufReader::new(file)).map_err(|e| format!("{}: {e}", path.display()))
}

fn publish_failure(
    path: &Path,
    request: &ExchangeRequest,
    diagnostics: &[ApiFailure],
) -> Result<bool, String> {
    output::publish_normalized(path, &exchange::failure_result(request, diagnostics))?;
    Ok(false)
}

fn export_saved_lamellas(
    path: &Path,
    request: &ExchangeRequest,
    profile: &Profile,
) -> Result<bool, String> {
    let result = match fb_layout::lamella_saved::export(request, profile) {
        Ok(value) => value,
        Err(error) => return publish_failure(path, request, &[error]),
    };
    output::publish_normalized(path, &result)?;
    println!(
        "lamellas={} output=lamellas saved_blocks_unchanged=true",
        result["lamellas"].as_array().map_or(0, Vec::len)
    );
    Ok(true)
}

fn run() -> Result<bool, String> {
    let args = Arguments::read()?;
    if args.request == args.result {
        return Err("request and result must be different files".into());
    }
    let profile: Profile = read_json(&args.profile)?;
    let input: Value = read_json(&args.request)?;
    if input["format"] == "fb-product-codes/1" {
        let result = fb_layout::code_result::selected_codes(&input)?;
        output::publish_json(&args.result, result)?;
        return Ok(true);
    }
    let (request, standard) = if input.get("format").is_some() {
        let standard: ExchangeRequest = serde_json::from_value(input).map_err(|e| e.to_string())?;
        if standard.kind == "lamella_layout_request" {
            return export_saved_lamellas(&args.result, &standard, &profile);
        }
        let converted = standard
            .to_layout_request()
            .and_then(|r| standard.validate_profile(&profile).map(|_| r));
        match converted {
            Ok(request) => (request, standard),
            Err(error) => return publish_failure(&args.result, &standard, &[error]),
        }
    } else {
        // Явный локальный адаптер сохранённых снимков; публичный результат нейтрален.
        let request: LayoutRequest = serde_json::from_value(input).map_err(|e| e.to_string())?;
        let request = request.normalized();
        let standard = exchange::from_layout_request(&request, &profile).map_err(|e| e.message)?;
        (request, standard)
    };
    let mut candidate = fb_layout::inspect_request(&request, &profile);
    let candidate_start = std::time::Instant::now();
    if let Some(path) = args.candidate {
        let view = serde_json::to_value(&candidate).map_err(|e| e.to_string())?;
        output::publish_json(&path, view)?;
    }
    let candidate_ms = candidate_start.elapsed().as_millis();
    if !candidate.is_success() {
        return publish_failure(&args.result, &standard, &candidate.diagnostics);
    }
    let blocks_only = standard.kind == "blocks_layout_request";
    if blocks_only || args.codes_only {
        let export = if blocks_only {
            fb_layout::code_result::export_blocks
        } else {
            fb_layout::code_result::export_codes
        };
        let export_start = std::time::Instant::now();
        let mut result = match export(
            &standard,
            &request,
            &profile,
            &candidate.blocks,
            &candidate.diagnostics,
        ) {
            Ok(value) => value,
            Err(error) => return publish_failure(&args.result, &standard, &[error]),
        };
        if !candidate.opening_layouts.is_empty() {
            result["opening_layouts"] = Value::Array(candidate.opening_layouts);
        }
        let export_ms = export_start.elapsed().as_millis();
        let publish_start = std::time::Instant::now();
        output::publish_normalized(&args.result, &result)?;
        let publish_ms = publish_start.elapsed().as_millis();
        println!(
            "blocks={} warnings={} layout_ms={} output=codes candidate_ms={candidate_ms} export_ms={export_ms} publish_ms={publish_ms}",
            candidate.blocks.len(),
            candidate.diagnostics.len(),
            candidate.elapsed_ms
        );
        return Ok(true);
    }
    let geometry_started = std::time::Instant::now();
    let materialized =
        match fb_layout::materialize::materialize(&request, &candidate.blocks, &profile) {
            Ok(value) => value,
            Err(error) => {
                candidate.diagnostics.push(error);
                return publish_failure(&args.result, &standard, &candidate.diagnostics);
            }
        };
    candidate.diagnostics.extend(materialized.diagnostics);
    let geometry_ms = geometry_started.elapsed().as_millis();
    if let Some(path) = args.physical {
        let mut view = serde_json::to_value(&materialized.physical).map_err(|e| e.to_string())?;
        view["warnings"] =
            serde_json::to_value(&candidate.diagnostics).map_err(|e| e.to_string())?;
        view["layout_elapsed_ms"] = serde_json::json!(candidate.elapsed_ms);
        view["geometry_elapsed_ms"] = serde_json::json!(geometry_ms);
        output::publish_json(&path, view)?;
    }
    let result = exchange::success_result_with_warnings(
        &standard,
        materialized.exchange_blocks,
        fb_layout::effective_geometry::beam_adjustments(&request),
        &candidate.diagnostics,
    );
    output::publish_normalized(&args.result, &result)?;
    println!(
        "blocks={} warnings={} layout_ms={} geometry_ms={}",
        candidate.blocks.len(),
        candidate.diagnostics.len(),
        candidate.elapsed_ms,
        geometry_ms
    );
    Ok(true)
}

fn main() {
    match run() {
        Ok(true) => {}
        Ok(false) => std::process::exit(1),
        Err(error) => {
            eprintln!("fb-layout: {error}");
            std::process::exit(2);
        }
    }
}
