//! Коды, положение и факты обработки для SUP. Геометрию изделия строит SUP.
use crate::api::{ApiFailure, LayoutRequest};
use crate::exchange::{self, ExchangeRequest};
use crate::layout_model::{Block, Profile};
use serde_json::{json, Value};

fn issue(block: &Block, message: &str) -> ApiFailure {
    ApiFailure::new("INVALID_PRODUCT_CODE", message, Some(block.id.clone()))
}
use crate::product_code::export_block;
pub use crate::product_code::selected_codes;
pub fn export_codes(
    standard: &ExchangeRequest,
    request: &LayoutRequest,
    profile: &Profile,
    blocks: &[Block],
    warnings: &[ApiFailure],
) -> Result<Value, ApiFailure> {
    export_internal(standard, request, profile, blocks, warnings, true)
}

pub fn export_blocks(
    standard: &ExchangeRequest,
    request: &LayoutRequest,
    profile: &Profile,
    blocks: &[Block],
    warnings: &[ApiFailure],
) -> Result<Value, ApiFailure> {
    export_internal(standard, request, profile, blocks, warnings, false)
}

fn export_internal(
    standard: &ExchangeRequest,
    request: &LayoutRequest,
    profile: &Profile,
    blocks: &[Block],
    warnings: &[ApiFailure],
    include_lamellas: bool,
) -> Result<Value, ApiFailure> {
    let normalized = request.normalized();
    let request = &normalized;
    let prepared = crate::offcut_plan::prepare(request, profile, blocks)?;
    let mut ordered: Vec<_> = prepared.blocks.iter().collect();
    ordered.sort_by(|a, b| a.id.cmp(&b.id));
    let mut previous = None;
    let mut values = Vec::with_capacity(ordered.len());
    for block in ordered {
        if previous.replace(&block.id) == Some(&block.id) {
            return Err(issue(block, "Повторный идентификатор детали"));
        }
        let mut value = export_block(request, profile, block)?;
        prepared.annotate(&mut value);
        values.push(value);
    }
    let lamella_plan = if include_lamellas {
        crate::lamella::calculate(request, profile, prepared.blocks)?
    } else {
        crate::lamella::LamellaPlan {
            lamellas: Vec::new(),
            warnings: Vec::new(),
        }
    };
    if include_lamellas {
        crate::lamella::add_recesses(
            &mut values,
            prepared.blocks,
            &lamella_plan.lamellas,
            request,
        );
    }
    let mut all_warnings = warnings.to_vec();
    all_warnings.extend(lamella_plan.warnings);
    let mut result = exchange::success_result_with_warnings(
        standard,
        values,
        crate::effective_geometry::beam_adjustments(request),
        &all_warnings,
    );
    result["format"] = json!("fb-layout-codes/1");
    result["lamellas"] = serde_json::to_value(lamella_plan.lamellas)
        .map_err(|e| ApiFailure::new("LAMELLA_EXPORT_FAILED", e.to_string(), None))?;
    crate::precision::normalize_result(&mut result["lamellas"]);
    Ok(result)
}
