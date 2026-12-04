//! Independent lamella calculation reads the saved course grid.
//! It never calls the block solver or publishes block changes.
use crate::api::{ApiFailure, LayoutRequest};
use crate::domain::WallRun;
use crate::exchange::ExchangeRequest;
use crate::lamella::{Lamella, LamellaPlan};
use crate::layout::Profile;
use crate::solid_geometry::Mesh;
use serde::{Deserialize, Serialize};
use serde_json::{json, Value};
use std::collections::{BTreeSet, HashMap, HashSet};

const EPS: f64 = 1e-7;

#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SavedPlacement {
    pub origin_mm: [f64; 3],
    pub x_axis: [f64; 3],
    pub y_axis: [f64; 3],
    pub z_axis: [f64; 3],
}
#[derive(Clone, Debug, Serialize, Deserialize)]
#[serde(deny_unknown_fields)]
pub struct SavedBlock {
    pub id: String,
    pub placement: SavedPlacement,
    pub length_mm: f64,
    pub width_mm: f64,
    pub height_mm: f64,
    pub course_index: i64,
    pub wall_ids: Vec<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub solids: Vec<Mesh>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub grid_start_mm: Option<[f64; 3]>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub grid_end_mm: Option<[f64; 3]>,
}

struct GridBlock<'a> {
    id: &'a str,
    origin_mm: [f64; 3],
    x_axis: [f64; 3],
    width_mm: f64,
    height_mm: f64,
    course_index: i64,
    wall_ids: &'a [String],
    start_mm: [f64; 3],
    end_mm: [f64; 3],
}

impl<'a> GridBlock<'a> {
    fn from_saved(block: &'a SavedBlock, coordinate: impl Fn(f64) -> f64) -> Self {
        let origin_mm = block.placement.origin_mm.map(&coordinate);
        let x_axis = block.placement.x_axis;
        let start_mm = block
            .grid_start_mm
            .map_or(origin_mm, |p| p.map(&coordinate));
        let end_mm = block.grid_end_mm.map_or_else(
            || {
                let length = coordinate(block.length_mm);
                std::array::from_fn(|i| origin_mm[i] + x_axis[i] * length)
            },
            |p| p.map(&coordinate),
        );
        Self {
            id: &block.id,
            origin_mm,
            x_axis,
            width_mm: coordinate(block.width_mm),
            height_mm: coordinate(block.height_mm),
            course_index: block.course_index,
            wall_ids: &block.wall_ids,
            start_mm,
            end_mm,
        }
    }
}

pub(crate) struct SavedGrid<'a> {
    blocks: Vec<GridBlock<'a>>,
    by_wall: HashMap<&'a str, Vec<usize>>,
    without_wall: Vec<usize>,
}

impl<'a> SavedGrid<'a> {
    fn new(blocks: Vec<GridBlock<'a>>) -> Self {
        let mut by_wall: HashMap<&str, Vec<usize>> = HashMap::new();
        let mut without_wall = Vec::new();
        for (i, block) in blocks.iter().enumerate() {
            if block.wall_ids.is_empty() {
                without_wall.push(i);
            }
            for wall in block.wall_ids {
                let indices = by_wall.entry(wall).or_default();
                if indices.last() != Some(&i) {
                    indices.push(i);
                }
            }
        }
        Self {
            blocks,
            by_wall,
            without_wall,
        }
    }

    fn for_run<'b>(&'b self, run: &'b WallRun) -> impl Iterator<Item = &'b GridBlock<'a>> + 'b {
        let mut seen = HashSet::new();
        self.without_wall
            .iter()
            .copied()
            .chain(
                run.sources
                    .iter()
                    .filter_map(|source| self.by_wall.get(source.wall_id.as_str()))
                    .flatten()
                    .copied()
                    .filter(move |&index| run.sources.len() == 1 || seen.insert(index)),
            )
            .map(|i| &self.blocks[i])
    }
}

fn dot(a: [f64; 3], b: [f64; 3]) -> f64 {
    (0..3).map(|i| a[i] * b[i]).sum()
}
fn delta(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    std::array::from_fn(|i| a[i] - b[i])
}
fn invalid(id: &str, message: &str) -> ApiFailure {
    ApiFailure::new("INVALID_SAVED_BLOCK", message, Some(id.to_owned()))
}

fn normalized_blocks(blocks: &[SavedBlock]) -> Result<Vec<GridBlock<'_>>, ApiFailure> {
    let mut ids = BTreeSet::new();
    let mut normalized = Vec::with_capacity(blocks.len());
    for b in blocks {
        if b.id.trim().is_empty() || !ids.insert(&b.id) {
            return Err(invalid(&b.id, "Пустой или повторный ID сохранённого блока"));
        }
        let p = &b.placement;
        let axes = [p.x_axis, p.y_axis, p.z_axis];
        if p.origin_mm
            .iter()
            .chain(axes.iter().flatten())
            .chain([b.length_mm, b.width_mm, b.height_mm].iter())
            .any(|v| !v.is_finite())
            || [b.length_mm, b.width_mm, b.height_mm]
                .iter()
                .any(|v| *v <= 0.0)
            || axes.iter().any(|a| (dot(*a, *a) - 1.0).abs() > 1e-6)
            || dot(axes[0], axes[1]).abs() > 1e-6
            || dot(axes[0], axes[2]).abs() > 1e-6
            || dot(axes[1], axes[2]).abs() > 1e-6
            || p.z_axis != [0.0, 0.0, 1.0]
        {
            return Err(invalid(
                &b.id,
                "Некорректное положение или габариты сохранённого блока",
            ));
        }
        if b.grid_start_mm.is_some() != b.grid_end_mm.is_some()
            || b.grid_start_mm
                .iter()
                .chain(b.grid_end_mm.iter())
                .flatten()
                .any(|v| !v.is_finite())
        {
            return Err(invalid(
                &b.id,
                "Сохранённые точки сетки должны быть парой конечных координат",
            ));
        }
        normalized.push(GridBlock::from_saved(b, crate::precision::mm));
    }
    Ok(normalized)
}

/// Continue whole saved modules, not the cut ends beside a beam. If a course
/// has no whole module, its nearest saved course supplies the bonded phase.
pub(crate) fn seams(
    grid: &SavedGrid<'_>,
    run: &WallRun,
    bottom: f64,
    top: f64,
    course_index: i64,
    profile: &Profile,
    [low, high]: [f64; 2],
) -> Option<Vec<f64>> {
    let module = profile.ordinary_length_centimm as f64 / 100.0;
    let o = [run.start.x as f64 / 100.0, run.start.y as f64 / 100.0];
    let d = [
        (run.end.x - run.start.x) as f64 / 100.0,
        (run.end.y - run.start.y) as f64 / 100.0,
    ];
    let len = d[0].hypot(d[1]);
    let u = [d[0] / len, d[1] / len];
    let v = [-u[1], u[0]];
    let mut references = Vec::new();
    let mut matching_saved = false;
    for b in grid.for_run(run) {
        if (b.x_axis[0] * u[0] + b.x_axis[1] * u[1]).abs() < 1.0 - 1e-6 {
            continue;
        }
        if b.wall_ids.is_empty()
            && ((b.origin_mm[0] - o[0]) * v[0] + (b.origin_mm[1] - o[1]) * v[1]).abs() > 0.01
        {
            continue;
        }
        matching_saved = true;
        let a = b.start_mm;
        let z = b.end_mm;
        let start = (a[0] - o[0]) * u[0] + (a[1] - o[1]) * u[1];
        let end = (z[0] - o[0]) * u[0] + (z[1] - o[1]) * u[1];
        // Nominal endpoints exclude corner stock extensions. A short remnant
        // does not establish a new facade joint at the end of the beam.
        let nominal = (end - start).abs();
        if nominal < module - 10.0 - 0.01 || nominal > module + 0.01 {
            continue;
        }
        let same_course = b.origin_mm[2] < top - EPS && b.origin_mm[2] + b.height_mm > bottom + EPS;
        let distance = if same_course {
            0
        } else {
            b.course_index.abs_diff(course_index)
        };
        let shift = if same_course {
            0.0
        } else {
            (b.course_index.rem_euclid(2) != course_index.rem_euclid(2)) as u8 as f64 * module / 2.0
        };
        let begin = start.min(end);
        references.push((distance, begin + shift, begin + module + shift));
    }
    if references.is_empty() {
        if !matching_saved {
            return None;
        }
        let residue = crate::layout::ordinary_residue(run, course_index, profile)? as f64 / 100.0;
        let begin = residue + ((low - residue) / module).floor() * module;
        let mut result = Vec::new();
        let mut at = begin;
        while at < high + module - EPS {
            result.push(at);
            at += module;
        }
        return Some(result);
    }
    let nearest = references.iter().map(|r| r.0).min()?;
    let mut joints: Vec<f64> = references
        .into_iter()
        .filter(|r| r.0 == nearest)
        .flat_map(|r| [r.1, r.2])
        .collect();
    joints.sort_by(f64::total_cmp);
    joints.dedup_by(|a, b| (*a - *b).abs() < EPS);
    let first = joints[0];
    let last = joints[joints.len() - 1];
    let mut at = first - module;
    while at > low - module - EPS {
        joints.push(at);
        at -= module;
    }
    let mut at = last + module;
    while at < high + module + EPS {
        joints.push(at);
        at += module;
    }
    joints.sort_by(f64::total_cmp);
    let mut result = Vec::new();
    for pair in joints.windows(2) {
        result.push(pair[0]);
        let mut at = pair[0] + module;
        while at < pair[1] - EPS {
            result.push(at);
            at += module;
        }
    }
    result.push(*joints.last()?);
    Some(result)
}

pub fn calculate(standard: &ExchangeRequest, profile: &Profile) -> Result<LamellaPlan, ApiFailure> {
    let request = standard.to_layout_request()?;
    calculate_request(standard, &request, profile)
}

fn calculate_request(
    standard: &ExchangeRequest,
    request: &LayoutRequest,
    profile: &Profile,
) -> Result<LamellaPlan, ApiFailure> {
    standard.validate_profile(profile)?;
    let saved = standard.model.saved_blocks.as_deref().ok_or_else(|| {
        ApiFailure::new(
            "INVALID_EXCHANGE",
            "Не передана сетка сохранённых блоков",
            None,
        )
    })?;
    let grid = SavedGrid::new(normalized_blocks(saved)?);
    let mut plan = crate::lamella::calculate_from_saved(request, profile, &grid)?;
    assign_recesses(&mut plan.lamellas, &grid.blocks);
    Ok(plan)
}

pub fn assign_grid_recesses(lamellas: &mut [Lamella], blocks: &[SavedBlock]) {
    let blocks: Vec<_> = blocks
        .iter()
        .map(|block| GridBlock::from_saved(block, |v| v))
        .collect();
    assign_recesses(lamellas, &blocks);
}

fn assign_recesses(lamellas: &mut [Lamella], blocks: &[GridBlock<'_>]) {
    if lamellas.is_empty() {
        return;
    }
    let mut by_course: HashMap<_, Vec<_>> = HashMap::new();
    for block in blocks {
        by_course.entry(block.course_index).or_default().push(block);
    }
    let quantum = crate::precision::QUANTUM_MM;
    for lamella in lamellas {
        lamella.recess_block_ids.clear();
        let Some(blocks) = by_course.get(&lamella.course_index) else {
            continue;
        };
        let axis = lamella.placement.x_axis;
        let start = dot(lamella.grid_start_mm, axis);
        let end = dot(lamella.grid_end_mm, axis);
        for block in blocks {
            if dot(block.x_axis, axis).abs() < 1.0 - 1e-6
                || (!block.wall_ids.is_empty()
                    && !block
                        .wall_ids
                        .iter()
                        .any(|id| lamella.wall_ids.contains(id)))
                || dot(
                    delta(block.origin_mm, lamella.grid_start_mm),
                    lamella.placement.y_axis,
                )
                .abs()
                    > block.width_mm / 2.0 + quantum
            {
                continue;
            }
            let a = dot(block.start_mm, axis);
            let b = dot(block.end_mm, axis);
            if lamella.recess_limits[0].is_some_and(|limit| a.min(b) < limit - quantum)
                || lamella.recess_limits[1].is_some_and(|limit| a.max(b) > limit + quantum)
            {
                continue;
            }
            if end.max(start).min(a.max(b)) - end.min(start).max(a.min(b)) > quantum {
                lamella.recess_block_ids.insert(block.id.to_owned());
            }
        }
    }
}

pub fn export(standard: &ExchangeRequest, profile: &Profile) -> Result<Value, ApiFailure> {
    let request = standard.to_layout_request()?;
    let plan = calculate_request(standard, &request, profile)?;
    let mut result = crate::exchange::success_result_with_warnings(
        standard,
        vec![],
        crate::effective_geometry::beam_adjustments(&request),
        &plan.warnings,
    );
    result["format"] = json!("fb-layout-codes/1");
    result["lamellas"] = json!(plan.lamellas);
    crate::precision::normalize_result(&mut result);
    Ok(result)
}
