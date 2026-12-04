//! Детерминированная раскладка по курсовым ребрам; координаты в 0,01 мм.

use crate::constraints::{
    Constraints, Exclusion, Interval, LintelCandidate, MaskCoverage, MaskSource, SolidBox,
};
use crate::domain::{CourseEdge, Point, Topology};
use crate::end_state::{CutSource, EndStates};
use crate::grid::joint_residue;
use crate::node_assembly::{assemble_node, NodeKind};

use std::collections::{BTreeMap, BTreeSet};

use crate::layout_model::LINTEL_REVIEW_REQUIRED;
pub use crate::layout_model::{
    Block, BlockArm, CandidateCalculation, Diagnostic, DiagnosticCode, Layout, NodeSpec,
    ObstacleEnd, Profile, RayLength,
};
mod finishing;
pub use finishing::finalize_parts;
pub(crate) use finishing::finish_stock;
mod assembly;
mod nodes;
#[cfg(test)]
use nodes::node_joint_evidence;
use nodes::select_nodes;
use nodes::validate_vertical_plan;
mod tiling;
use tiling::choose_pieces;
use tiling::choose_pieces_on_span;
use tiling::choose_pieces_with_roof_ends;
use tiling::first_offgrid_joint;
pub(crate) use tiling::ordinary_residue;
use tiling::roof_clips_end;
mod lintels;
pub(crate) use lintels::console_node_at_root;
use lintels::lintel_course_has_wall_height;
use lintels::lintel_groups;
use lintels::lintel_segments;
use lintels::merge_t_lintels;
use lintels::merge_t_lintels_at_offset;
use lintels::preserve_upper_lintel_rows;
mod lintel_plan;

const LINTEL_REVIEW_PLACEHOLDER: &str = "lintel_review_required:missing_material:";
const MAX_CONSOLE_LINTEL_CENTIMM: i64 = 267_500;

fn mask_source(source: &MaskSource) -> String {
    match source {
        MaskSource::Opening(id) => format!("opening:{id}"),
        MaskSource::Beam(id) => format!("beam:{id}"),
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
struct Span {
    start: i64,
    end: i64,
}

impl Span {
    fn len(self) -> i64 {
        self.end - self.start
    }
    fn intersects(self, other: Self) -> bool {
        self.start < other.end && other.start < self.end
    }
}

fn diagnostic(
    code: DiagnosticCode,
    message: impl Into<String>,
    edge: Option<&CourseEdge>,
    course: Option<i64>,
) -> Diagnostic {
    Diagnostic {
        code,
        message: message.into(),
        wall_id: edge.map(|e| e.wall_id.clone()),
        edge_id: edge.map(|e| e.edge_id.clone()),
        course_index: course,
        occurrences: 1,
        source_ids: Vec::new(),
    }
}

fn aggregate_errors(errors: Vec<Diagnostic>) -> Vec<Diagnostic> {
    let mut groups: BTreeMap<(DiagnosticCode, String, Option<String>), Diagnostic> =
        BTreeMap::new();
    for item in errors {
        let key = (
            item.code.clone(),
            item.message.clone(),
            item.wall_id.clone(),
        );
        if let Some(previous) = groups.get_mut(&key) {
            previous.occurrences = previous.occurrences.saturating_add(item.occurrences);
            previous.source_ids.extend(item.source_ids);
            previous.source_ids.sort();
            previous.source_ids.dedup();
        } else {
            groups.insert(key, item);
        }
    }
    groups.into_values().collect()
}

type Incident = BTreeMap<Point, Vec<(usize, bool, (i128, i128))>>;
fn edge_length(edge: &CourseEdge, tolerance: i64) -> Result<i64, Box<Diagnostic>> {
    let dx = i128::from(edge.end.x) - i128::from(edge.start.x);
    let dy = i128::from(edge.end.y) - i128::from(edge.start.y);
    let ax = dx.abs();
    let ay = dy.abs();
    if ax == 0 && ay == 0 {
        return Err(diagnostic(
            DiagnosticCode::UnsupportedGeometry,
            "Нулевое ребро",
            Some(edge),
            None,
        )
        .into());
    }
    if ax != 0 && ay != 0 && (ax - ay).abs() > i128::from(tolerance) {
        return Err(diagnostic(
            DiagnosticCode::UnsupportedGeometry,
            "Допустимы осевые и локальные 45° ребра",
            Some(edge),
            None,
        )
        .into());
    }
    let squared = dx
        .checked_mul(dx)
        .and_then(|v| dy.checked_mul(dy).and_then(|w| v.checked_add(w)))
        .ok_or_else(|| {
            diagnostic(
                DiagnosticCode::UnsupportedGeometry,
                "Переполнение длины",
                Some(edge),
                None,
            )
        })?;
    let estimate = (squared as f64).sqrt().round();
    if !estimate.is_finite() || estimate > i64::MAX as f64 {
        return Err(diagnostic(
            DiagnosticCode::UnsupportedGeometry,
            "Длина вне диапазона",
            Some(edge),
            None,
        )
        .into());
    }
    Ok(estimate as i64)
}

fn classify_candidate(
    topology: &Topology,
    constraints: &Constraints,
    course: &crate::domain::Course,
    edge: &CourseEdge,
    span: Span,
    profile: &Profile,
) -> Result<Exclusion, Box<Diagnostic>> {
    if constraints.evidence.is_empty() {
        return Ok(Exclusion::None);
    }
    let run = course
        .runs
        .iter()
        .find(|r| r.id == edge.edge_id)
        .ok_or_else(|| {
            diagnostic(
                DiagnosticCode::UnsupportedGeometry,
                "Нет run для проверки 3D-объёма",
                Some(edge),
                Some(course.index),
            )
        })?;
    let thickness = run
        .sources
        .iter()
        .filter_map(|s| {
            topology
                .walls
                .iter()
                .find(|w| w.id == s.wall_id)
                .map(|w| w.thickness)
        })
        .collect::<BTreeSet<_>>();
    if thickness.len() != 1 {
        return Err(diagnostic(
            DiagnosticCode::UnsupportedGeometry,
            "Невозможно определить единую толщину run для 3D-проверки",
            Some(edge),
            Some(course.index),
        )
        .into());
    }
    let Some(&width) = thickness.first() else {
        unreachable!()
    };
    let box_volume = SolidBox {
        u: Interval {
            start: span.start,
            end: span.end,
        },
        v: Interval {
            start: -width / 2,
            end: width - width / 2,
        },
        z: Interval {
            start: course.z,
            end: course.z + profile.index_centimm,
        },
    };
    constraints
        .classify_assembly_box(&run.id, course.index, box_volume)
        .map_err(|e| {
            diagnostic(
                DiagnosticCode::UnsupportedGeometry,
                format!("3D-проверка {}: {}", e.source_id, e.message),
                Some(edge),
                Some(course.index),
            )
            .into()
        })
}

fn point_at(edge: &CourseEdge, offset: i64, length: i64) -> Point {
    if offset == 0 {
        return edge.start;
    }
    if offset == length {
        return edge.end;
    }
    let t = offset as f64 / length as f64;
    Point {
        x: (edge.start.x as f64 + (edge.end.x as f64 - edge.start.x as f64) * t).round() as i64,
        y: (edge.start.y as f64 + (edge.end.y as f64 - edge.start.y as f64) * t).round() as i64,
    }
}

fn subtract(solid: Vec<Span>, void: Span) -> Vec<Span> {
    let mut result = Vec::new();
    for span in solid {
        if !span.intersects(void) {
            result.push(span);
            continue;
        }
        if span.start < void.start {
            result.push(Span {
                start: span.start,
                end: void.start,
            });
        }
        if void.end < span.end {
            result.push(Span {
                start: void.end,
                end: span.end,
            });
        }
    }
    result
}

fn is_straight(directions: &[(i128, i128)]) -> bool {
    directions.len() == 2
        && directions[0].0 * directions[1].1 == directions[0].1 * directions[1].0
        && directions[0].0 * directions[1].0 + directions[0].1 * directions[1].1 < 0
}

fn direction_deg(v: (i128, i128)) -> u16 {
    match (v.0.signum(), v.1.signum()) {
        (1, 0) => 0,
        (1, 1) => 45,
        (0, 1) => 90,
        (-1, 1) => 135,
        (-1, 0) => 180,
        (-1, -1) => 225,
        (0, -1) => 270,
        (1, -1) => 315,
        _ => 999,
    }
}

fn free_spans(
    run: &crate::domain::WallRun,
    course_index: i64,
    constraints: &Constraints,
    left: i64,
    right: i64,
) -> Vec<Span> {
    let mut solid = vec![Span {
        start: 0,
        end: run.length,
    }];
    for mask in constraints.masks.iter().filter(|m| {
        m.course_index == course_index
            && m.run_id == run.id
            && m.coverage == MaskCoverage::FullSectionVoid
    }) {
        solid = subtract(
            solid,
            Span {
                start: mask.interval.start,
                end: mask.interval.end,
            },
        );
    }
    for lintel in constraints
        .lintel_candidates
        .iter()
        .filter(|l| l.course_index == course_index && l.run_id == run.id)
    {
        if constraints.opening_axis(&lintel.opening_id).is_some() {
            continue;
        }
        if let (Some(a), Some(b)) = (lintel.left_support, lintel.right_support) {
            solid = subtract(
                solid,
                Span {
                    start: a.start,
                    end: b.end,
                },
            );
        }
    }
    solid
        .into_iter()
        .filter_map(|s| {
            let start = s.start.max(left);
            let end = s.end.min(run.length - right);
            (end > start).then_some(Span { start, end })
        })
        .collect()
}

fn block(
    edge: &CourseEdge,
    (course, z): (i64, i64),
    span: Span,
    length: i64,
    kind: &str,
    cuts: Vec<String>,
    sources: Vec<String>,
) -> Block {
    let bridge = kind == "bridge";
    Block {
        id: format!(
            "c{course}:{}:{}-{}:{kind}",
            edge.edge_id, span.start, span.end
        ),
        wall_id: edge.wall_id.clone(),
        edge_id: edge.edge_id.clone(),
        course_index: course,
        z_centimm: z,
        start: point_at(edge, span.start, length),
        end: point_at(edge, span.end, length),
        length_centimm: span.len(),
        kind: kind.to_string(),
        product_key: None,
        catalog_status: "length_only".into(),
        rotation_deg: direction_deg((
            i128::from(edge.end.x) - i128::from(edge.start.x),
            i128::from(edge.end.y) - i128::from(edge.start.y),
        )),
        local_origin: None,
        local_rotation_deg: None,
        is_bridge: bridge,
        ends: EndStates::stock(
            !cuts.iter().any(|v| v == "left"),
            !cuts.iter().any(|v| v == "right"),
            span.len(),
        ),
        cuts,
        source_ids: sources,
        arms: Vec::new(),
        catalog_nominal_centimm: None,
        components: Vec::new(),
        rectangular_cuts: Vec::new(),
    }
}

fn validate_inputs(topology: &Topology, profile: &Profile) -> Result<(), Vec<Diagnostic>> {
    if profile.profile_id.trim().is_empty()
        || profile.revision.trim().is_empty()
        || profile.catalog_version.trim().is_empty()
        || profile.phase_count <= 0
        || !profile.lintel_support_mm.is_finite()
        || profile.lintel_support_mm <= 0.0
        || !profile.assembly_clearance_mm.is_finite()
        || profile.assembly_clearance_mm < 0.0
        || profile.ordinary_length_centimm <= 0
        || profile
            .maximum_ordinary_blank_centimm
            .is_some_and(|v| v < profile.ordinary_length_centimm)
        || profile
            .maximum_special_blank_centimm
            .is_some_and(|v| v < profile.ordinary_length_centimm)
        || !(1..=2).contains(&profile.max_ordinary_cuts_per_free_span)
        || profile.minimum_cut_centimm <= 0
        || profile.minimum_cut_centimm > profile.ordinary_length_centimm
        || profile.index_centimm != 6300
        || profile.coordinate_tolerance_centimm < 0
        || profile
            .node_assembly_family
            .as_deref()
            .is_some_and(|v| v != "forestbrick_legacy_observed")
        || profile
            .world_joint_policy
            .as_deref()
            .is_some_and(|v| v != "affine_checkerboard_v1")
    {
        return Err(vec![diagnostic(DiagnosticCode::UnsupportedCatalog,
            "Профиль требует версии каталога, длины ordinary, допустимого реза и общего индекса 63 мм", None, None)]);
    }
    if profile.world_joint_policy.is_some() {
        for course in &topology.courses {
            for run in &course.runs {
                if let Err(error) = joint_residue(course.index, run) {
                    return Err(vec![diagnostic(
                        DiagnosticCode::UnsupportedGeometry,
                        format!("Мировой руст для run {}: {:?}", run.id, error),
                        None,
                        Some(course.index),
                    )]);
                }
            }
        }
    }
    if profile
        .bridge_nominal_lengths_centimm
        .iter()
        .any(|v| *v <= 0)
        || profile.ordinary_nominal_lengths_centimm.is_empty()
        || profile
            .ordinary_nominal_lengths_centimm
            .iter()
            .any(|v| *v <= 0 || *v > profile.ordinary_length_centimm)
        || !profile
            .ordinary_nominal_lengths_centimm
            .contains(&profile.ordinary_length_centimm)
        || profile.nodes.iter().any(|n| {
            n.kind.is_empty()
                || n.phase < 0
                || n.phase >= profile.phase_count
                || n.variant.as_deref().is_some_and(|v| v != "t0_short")
                || (n.variant.as_deref() == Some("t0_short")
                    && (n.kind != "T" || n.phase != 0 || n.rays.len() != 3))
                || n.rays.is_empty()
                || n.rays.iter().any(|r| {
                    r.length_centimm <= 0 || r.direction_deg > 315 || r.direction_deg % 45 != 0
                })
                || n.rays
                    .iter()
                    .map(|r| r.direction_deg)
                    .collect::<BTreeSet<_>>()
                    .len()
                    != n.rays.len()
        })
    {
        return Err(vec![diagnostic(
            DiagnosticCode::UnsupportedCatalog,
            "Некорректные размеры, фазы или направления каталожного профиля",
            None,
            None,
        )]);
    }
    Ok(())
}
/// Производственный расчёт: любая диагностика кандидата запрещает выпуск.
pub fn calculate(
    topology: &Topology,
    constraints: &Constraints,
    profile: &Profile,
) -> Result<Layout, Vec<Diagnostic>> {
    let candidate = calculate_candidate(topology, constraints, profile)?;
    if candidate.diagnostics.is_empty() {
        Ok(candidate.layout)
    } else {
        Err(candidate.diagnostics)
    }
}

/// Возвращает полный физический кандидат. Неподдержанная геометрия и непокрытый solid — ошибка;
/// подтверждённые нарушения перевязки сохраняются отдельно от геометрии.
pub fn calculate_candidate(
    topology: &Topology,
    constraints: &Constraints,
    profile: &Profile,
) -> Result<CandidateCalculation, Vec<Diagnostic>> {
    validate_inputs(topology, profile)?;
    let mut errors = Vec::new();
    let selected_nodes = select_nodes(topology, constraints, profile)?;
    let mut blocks = Vec::new();
    let mut courses: Vec<_> = topology.courses.iter().collect();
    courses.sort_by_key(|c| (c.index, c.z));
    for course in courses {
        assembly::assemble_course(
            course,
            topology,
            constraints,
            profile,
            &selected_nodes,
            &mut blocks,
            &mut errors,
        )?;
    }
    let completed_t = merge_t_lintels(&mut blocks, topology, constraints, profile);
    let mut support_warnings = Vec::new();
    errors.retain(|issue| {
        if issue.code==DiagnosticCode::InvalidSupport {
            let affected: Vec<_> = constraints.lintel_candidates.iter().filter(|l|
                Some(l.course_index) == issue.course_index && Some(&l.run_id) == issue.edge_id.as_ref()).collect();
            if !affected.is_empty() && affected.iter().all(|l| completed_t.contains(&(l.course_index, l.opening_id.clone()))) {
                return false;
            }
            let mut warning=issue.clone();
            warning.source_ids.extend(affected.iter().map(|l| format!("opening:{}", l.opening_id)));
            if let Some(run) = topology.courses.iter().find(|c| Some(c.index) == issue.course_index)
                .and_then(|c| c.runs.iter().find(|r| Some(&r.id) == issue.edge_id.as_ref())) {
                warning.source_ids.push(run.id.clone());
                warning.source_ids.extend(run.sources.iter().map(|s| format!("wall:{}", s.wall_id)));
            }
            warning.source_ids.sort(); warning.source_ids.dedup();
            warning.message=format!("Перемычка требует уточнения: {}. Доступные ряды сохранены; нарушения верхних перемычек указаны отдельно",warning.message);
            support_warnings.push(warning);false
        } else {true}
    });
    if !errors.is_empty() {
        let mut provenance: BTreeMap<String, Vec<String>> = BTreeMap::new();
        for course in &topology.courses {
            for run in &course.runs {
                let ids = provenance.entry(run.id.clone()).or_default();
                for source in &run.sources {
                    ids.push(format!("wall:{}", source.wall_id));
                    ids.push(format!("edge:{}", source.edge_id));
                }
                ids.sort();
                ids.dedup();
            }
        }
        for error in &mut errors {
            if let Some(run) = error.edge_id.as_ref().and_then(|id| provenance.get(id)) {
                error.source_ids.extend(run.iter().cloned());
            }
        }
        return Err(aggregate_errors(errors));
    }
    let mut vertical_errors = validate_vertical_plan(topology, &blocks, profile);
    if vertical_errors
        .iter()
        .any(|issue| issue.code != DiagnosticCode::VerticalJointConflict)
    {
        return Err(aggregate_errors(vertical_errors));
    }
    blocks.sort_by(|a, b| {
        (&a.course_index, &a.wall_id, &a.edge_id, &a.id).cmp(&(
            &b.course_index,
            &b.wall_id,
            &b.edge_id,
            &b.id,
        ))
    });
    let mut ids = BTreeSet::new();
    if blocks.iter().any(|b| !ids.insert(b.id.clone())) {
        return Err(vec![diagnostic(
            DiagnosticCode::UncoveredSolid,
            "Дублированный ID блока",
            None,
            None,
        )]);
    }
    vertical_errors.extend(support_warnings);
    for part in blocks.iter().filter(|part| part.is_bridge) {
        if let Some(reason) = part.catalog_status.strip_prefix(LINTEL_REVIEW_REQUIRED) {
            let reason = reason.strip_prefix("missing_material:").unwrap_or(reason);
            let mut warning = diagnostic(
                DiagnosticCode::LintelReviewRequired,
                format!(
                    "Верхняя перемычка в венце {} сохранена с нарушением: {reason}",
                    part.course_index
                ),
                None,
                Some(part.course_index),
            );
            warning.source_ids = part.source_ids.clone();
            warning.source_ids.push(part.id.clone());
            vertical_errors.push(warning);
        }
    }
    for (&(course, _), node) in &selected_nodes {
        for arm in &node.geometry.arms {
            if !arm
                .cut_source_ids
                .iter()
                .any(|source| source.starts_with("wall-boundary:"))
            {
                continue;
            }
            let actual = arm
                .active_interval
                .map(|interval| interval.end - interval.start)
                .unwrap_or(0);
            let mut warning = diagnostic(DiagnosticCode::NodeDistalWallTrim,
                format!("Плечо узла подрезано по границе стены на {:.2} мм. Длина детали {:.2} мм, заготовка {:.2} мм. Фиксированный стык сохранён.",
                    (arm.nominal_length_centimm - actual) as f64 / 100.0,
                    actual as f64 / 100.0, arm.nominal_length_centimm as f64 / 100.0), None, Some(course));
            warning.edge_id = Some(arm.run_id.clone());
            warning.source_ids = arm.cut_source_ids.clone();
            vertical_errors.push(warning);
        }
    }
    Ok(CandidateCalculation {
        layout: Layout { blocks },
        diagnostics: aggregate_errors(vertical_errors),
    })
}

#[cfg(test)]
mod tests;
