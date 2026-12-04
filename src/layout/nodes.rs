//! Node alternatives, joint evidence and compatibility between courses.
use super::{
    aggregate_errors, assemble_node, choose_pieces, choose_pieces_on_span, classify_candidate,
    diagnostic, direction_deg, first_offgrid_joint, free_spans, is_straight, mask_source,
    ordinary_residue, point_at, BTreeMap, BTreeSet, Block, BlockArm, Constraints, CourseEdge,
    Diagnostic, DiagnosticCode, EndStates, Exclusion, Interval, MaskCoverage, NodeKind, Point,
    Profile, Span, Topology,
};
use crate::choice::{self, BinaryConstraint, Problem, SolveError, UnaryConstraint, Variable};
use crate::node_geometry::{
    active_rays, resolve_node, NodeArmInput, NodeGeometry, NodeGeometryError, NodeRayInput,
};
use crate::vertical::{self, JointEvidence, VerticalError, VerticalVerdict};
fn node_error(error: NodeGeometryError, edges: &[CourseEdge], course: i64) -> Diagnostic {
    let (code, run_id, source_id, interval, reason) = match error {
        NodeGeometryError::InvalidMask {
            run_id,
            source_id,
            interval,
        } => (
            DiagnosticCode::InvalidMask,
            run_id,
            source_id,
            interval,
            "Некорректная маска узла",
        ),
        NodeGeometryError::UnsupportedNodeCut {
            run_id,
            source_id,
            interval,
            reason,
        } => (
            DiagnosticCode::UnsupportedNodeCut,
            run_id,
            source_id,
            interval,
            reason,
        ),
    };
    let edge = edges.iter().find(|e| e.edge_id == run_id);
    let mut result = diagnostic(
        code,
        format!(
            "{reason}: {source_id} run {run_id} [{}, {})",
            interval.start, interval.end
        ),
        edge,
        Some(course),
    );
    result.source_ids.push(source_id);
    result.source_ids.push(run_id);
    result
}

fn node_masks(
    topology: &Topology,
    constraints: &Constraints,
    course: &crate::domain::Course,
    edges: &[CourseEdge],
    rays: &[NodeRayInput],
    nominals: Option<&BTreeMap<u16, i64>>,
    profile: &Profile,
) -> Result<Vec<crate::constraints::Mask>, Box<Diagnostic>> {
    let mut selected = Vec::new();
    for ray in rays {
        let Some(edge) = edges.iter().find(|e| e.edge_id == ray.run_id) else {
            continue;
        };
        let reach = nominals
            .and_then(|n| n.get(&ray.direction_deg))
            .copied()
            .unwrap_or(1)
            .min(ray.run_length_centimm);
        let arm = if ray.at_start {
            Span {
                start: 0,
                end: reach,
            }
        } else {
            Span {
                start: ray.run_length_centimm - reach,
                end: ray.run_length_centimm,
            }
        };
        for mask in constraints
            .masks
            .iter()
            .filter(|m| m.course_index == course.index && m.run_id == ray.run_id)
        {
            let part = Span {
                start: arm.start.max(mask.interval.start),
                end: arm.end.min(mask.interval.end),
            };
            if part.len() <= 0 {
                continue;
            }
            let mut copy = mask.clone();
            copy.interval = Interval {
                start: part.start,
                end: part.end,
            };
            if mask.coverage == MaskCoverage::PartialDepth && !constraints.evidence.is_empty() {
                match classify_candidate(topology, constraints, course, edge, part, profile)? {
                    Exclusion::None => continue,
                    Exclusion::FullVoid { .. } => copy.coverage = MaskCoverage::FullSectionVoid,
                    Exclusion::Partial { .. } => {}
                }
            }
            selected.push(copy);
        }
    }
    Ok(selected)
}

#[derive(Clone)]
pub(super) struct NodeChoice {
    pub(super) kind: String,
    pub(super) phase: i64,
    pub(super) variant: Option<String>,
    pub(super) rotation_deg: u16,
    pub(super) geometry: NodeGeometry,
}

type NodeSpecVariant = (String, i64, Option<String>, u16, BTreeMap<u16, i64>);
fn candidate_specs(profile: &Profile, wanted: &BTreeSet<u16>) -> Vec<NodeSpecVariant> {
    let mut result = Vec::new();
    for spec in &profile.nodes {
        if spec.rays.len() != wanted.len() {
            continue;
        }
        for rotation in (0..360).step_by(45) {
            let map: BTreeMap<u16, i64> = spec
                .rays
                .iter()
                .map(|r| {
                    (
                        ((usize::from(r.direction_deg) + rotation) % 360) as u16,
                        r.length_centimm,
                    )
                })
                .collect();
            if map.keys().copied().collect::<BTreeSet<_>>() == *wanted {
                let item = (
                    spec.kind.clone(),
                    spec.phase,
                    spec.variant.clone(),
                    rotation as u16,
                    map,
                );
                if !result.contains(&item) {
                    result.push(item);
                }
            }
        }
    }
    result.sort_by(|a, b| (&a.1, &a.0, &a.2, &a.3, &a.4).cmp(&(&b.1, &b.0, &b.2, &b.3, &b.4)));
    result
}

fn choice_arm(choice: &NodeChoice, run_id: &str) -> i64 {
    choice
        .geometry
        .arms
        .iter()
        .filter(|a| a.run_id == run_id)
        .filter_map(|a| a.active_interval.map(|v| v.end - v.start))
        .sum()
}

fn tilable_between(
    run: &crate::domain::WallRun,
    course_index: i64,
    constraints: &Constraints,
    profile: &Profile,
    left: i64,
    right: i64,
    phase: i64,
) -> bool {
    if left < 0 || right < 0 || left + right > run.length {
        return false;
    }
    let residue = ordinary_residue(run, course_index, profile);
    free_spans(run, course_index, constraints, left, right)
        .into_iter()
        .all(|s| choose_pieces_on_span(s.start, s.end, profile, phase, residue).is_some())
}

fn choice_products(
    choice: &NodeChoice,
    point: Point,
    course: &crate::domain::Course,
) -> Option<Vec<Block>> {
    let kind = match choice.kind.as_str() {
        "L" => NodeKind::L,
        "T" => NodeKind::T,
        "X" => NodeKind::X,
        "Y" => NodeKind::Y,
        _ => return None,
    };
    let sources = course
        .runs
        .iter()
        .map(|run| {
            (
                run.id.clone(),
                run.sources.iter().map(|s| s.wall_id.clone()).collect(),
            )
        })
        .collect();
    let parts = assemble_node(
        kind,
        u8::try_from(choice.phase).ok()?,
        choice.rotation_deg,
        point,
        &choice.geometry.arms,
        &sources,
    )
    .ok()?;
    parts
        .into_iter()
        .enumerate()
        .map(|(i, part)| {
            let arms = part
                .covered_arms
                .iter()
                .map(|arm| {
                    let run = course.runs.iter().find(|run| run.id == arm.run_id)?;
                    let at = |offset: i64| Point {
                        x: run.start.x + (run.end.x - run.start.x) * offset / run.length,
                        y: run.start.y + (run.end.y - run.start.y) * offset / run.length,
                    };
                    Some(BlockArm {
                        wall_id: run.sources.first()?.wall_id.clone(),
                        edge_id: run.id.clone(),
                        start: at(arm.interval.start),
                        end: at(arm.interval.end),
                        length_centimm: arm.interval.end - arm.interval.start,
                    })
                })
                .collect::<Option<Vec<_>>>()?;
            Some(Block {
                id: format!("{}:{}:{i}", point.x, point.y),
                wall_id: arms.first()?.wall_id.clone(),
                edge_id: arms.first()?.edge_id.clone(),
                course_index: course.index,
                z_centimm: course.z,
                start: part.world_origin,
                end: part.world_origin,
                length_centimm: part.nominal_length_centimm,
                kind: format!("node_{}", choice.kind),
                product_key: Some(format!("{:?}", part.product)),
                catalog_status: format!("{:?}", part.catalog_status),
                rotation_deg: part.world_rotation_deg,
                local_origin: Some(part.local_origin),
                local_rotation_deg: Some(part.local_rotation_deg),
                is_bridge: false,
                ends: EndStates::factory(),
                cuts: part
                    .cuts
                    .iter()
                    .map(|cut| {
                        format!(
                            "{:?}:x{}:y{}:{}",
                            cut.cut.product,
                            cut.cut.x,
                            cut.cut.y,
                            cut.source_run_ids.join(",")
                        )
                    })
                    .collect(),
                source_ids: part.source_ids,
                arms,
                catalog_nominal_centimm: Some(part.nominal_length_centimm),
                components: Vec::new(),
                rectangular_cuts: Vec::new(),
            })
        })
        .collect()
}

pub(super) fn paired_tilable_between(
    run: &crate::domain::WallRun,
    course: &crate::domain::Course,
    constraints: &Constraints,
    profile: &Profile,
    left: &NodeChoice,
    right: &NodeChoice,
) -> bool {
    let a = choice_arm(left, &run.id);
    let b = choice_arm(right, &run.id);
    if tilable_between(run, course.index, constraints, profile, a, b, left.phase) {
        return true;
    }
    if profile.node_assembly_family.as_deref() != Some("forestbrick_legacy_observed")
        || run.length > 64_000
        || a + b <= run.length
    {
        return false;
    }
    // A full-section void cannot be covered by shared stock.
    if constraints.masks.iter().any(|m| {
        m.course_index == course.index
            && m.run_id == run.id
            && m.coverage == MaskCoverage::FullSectionVoid
    }) {
        return false;
    }
    let Some(left) = choice_products(left, run.start, course) else {
        return false;
    };
    let Some(right) = choice_products(right, run.end, course) else {
        return false;
    };
    left.iter()
        .filter(|p| p.arms.iter().any(|a| a.edge_id == run.id))
        .any(|a| {
            right
                .iter()
                .filter(|p| p.arms.iter().any(|a| a.edge_id == run.id))
                .any(|b| crate::node_compound::compose(a, b, run.start, run.end, 64_000).is_some())
        })
}

fn grid_issue_for_choice(
    run: &crate::domain::WallRun,
    course_index: i64,
    constraints: &Constraints,
    profile: &Profile,
    left: i64,
    right: i64,
    phase: i64,
) -> Diagnostic {
    let residue = ordinary_residue(run, course_index, profile);
    let free = free_spans(run, course_index, constraints, left, right);
    let bad = free.iter().find(|span| {
        choose_pieces_on_span(span.start, span.end, profile, phase, residue).is_none()
    });
    let example = bad.and_then(|span| {
        residue.and_then(|value| {
            choose_pieces(span.len(), profile, phase)
                .and_then(|pieces| first_offgrid_joint(span.start, &pieces, value))
        })
    });
    let edge = CourseEdge {
        edge_id: run.id.clone(),
        wall_id: run.id.clone(),
        start: run.start,
        end: run.end,
    };
    let mut issue = diagnostic(DiagnosticCode::WorldGridIncompatible,
        format!("Несовместимые ordinary-русты на run {} длина {}, плечи left={} right={} phase={}, свободные интервалы {:?}, residue {:?}, пример недопустимого руста {:?}",
            run.id,run.length,left,right,phase,free,residue,example),
        Some(&edge),Some(course_index));
    issue.source_ids = run
        .sources
        .iter()
        .map(|s| format!("wall:{}", s.wall_id))
        .collect();
    issue
}

fn node_var(course: i64, point: Point) -> String {
    format!("c{course}:v:{}:{}", point.x, point.y)
}

fn irreducible_conflict(
    problem: &Problem,
    component: &choice::ConflictComponent,
) -> Option<Problem> {
    if component.unary_constraint_indices.len() + component.binary_constraint_indices.len() > 128 {
        return None;
    }
    let ids: BTreeSet<&str> = component.variables.iter().map(String::as_str).collect();
    let mut core = Problem {
        variables: problem
            .variables
            .iter()
            .filter(|v| ids.contains(v.id.as_str()))
            .cloned()
            .collect(),
        unary: component
            .unary_constraint_indices
            .iter()
            .map(|&i| problem.unary[i].clone())
            .collect(),
        binary: component
            .binary_constraint_indices
            .iter()
            .map(|&i| problem.binary[i].clone())
            .collect(),
        max_states: problem.max_states,
    };
    if choice::solve(&core) != Err(SolveError::Unsat) {
        return None;
    }
    let mut index = core.binary.len();
    while index > 0 {
        index -= 1;
        let mut smaller = core.clone();
        smaller.binary.remove(index);
        if choice::solve(&smaller) == Err(SolveError::Unsat) {
            core = smaller;
        }
    }
    let mut index = core.unary.len();
    while index > 0 {
        index -= 1;
        let mut smaller = core.clone();
        smaller.unary.remove(index);
        if choice::solve(&smaller) == Err(SolveError::Unsat) {
            core = smaller;
        }
    }
    Some(core)
}

pub(super) fn joint_sources(course: &crate::domain::Course) -> BTreeMap<String, Vec<String>> {
    course
        .runs
        .iter()
        .map(|run| {
            (
                run.id.clone(),
                run.sources
                    .iter()
                    .map(|s| format!("wall:{}", s.wall_id))
                    .collect(),
            )
        })
        .collect()
}
pub(super) fn node_joint_evidence(
    sources: &BTreeMap<String, Vec<String>>,
    choice: &NodeChoice,
    point: Point,
    course: &crate::domain::Course,
    constraints: &Constraints,
    profile: &Profile,
) -> Result<JointEvidence, String> {
    let missing = || "Нет подтверждённого физического каталога узла".to_string();
    if profile.node_assembly_family.as_deref() != Some("forestbrick_legacy_observed") {
        return Err(missing());
    }
    let kind = match choice.kind.as_str() {
        "L" => NodeKind::L,
        "T" => NodeKind::T,
        "X" => NodeKind::X,
        "Y" => NodeKind::Y,
        _ => return Err(missing()),
    };
    let phase = u8::try_from(choice.phase).map_err(|_| missing())?;
    let parts = assemble_node(
        kind,
        phase,
        choice.rotation_deg,
        point,
        &choice.geometry.arms,
        sources,
    )
    .map_err(|error| {
        format!(
            "Не собран физический узел ({},{}): {error:?}; плечи {:?}",
            point.x,
            point.y,
            choice
                .geometry
                .arms
                .iter()
                .map(|a| (
                    &a.run_id,
                    a.nominal_length_centimm,
                    a.active_interval,
                    a.cut_at_distal_end,
                    &a.cut_source_ids
                ))
                .collect::<Vec<_>>()
        )
    })?;
    let mut evidence = vertical::extract_node_evidence(point, &parts, &course.runs)
        .map_err(|error| format!("Не извлечены швы узла: {error:?}"))?;
    // На distal-конце узла шов существует лишь при соседнем solid.
    // Короткий сегмент представляет только факт контакта с другой деталью;
    // окончательная проверка ниже использует опубликованные ordinary целиком.
    for arm in &choice.geometry.arms {
        let Some(interval) = arm.active_interval else {
            continue;
        };
        let Some(run) = course.runs.iter().find(|run| run.id == arm.run_id) else {
            continue;
        };
        let (left, right) = if arm.at_start {
            (interval.end, 0)
        } else {
            (0, run.length - interval.start)
        };
        for span in free_spans(run, course.index, constraints, left, right) {
            let touching = if arm.at_start && span.start == interval.end {
                Some(Interval {
                    start: span.start,
                    end: (span.start + 1).min(span.end),
                })
            } else if !arm.at_start && span.end == interval.start {
                Some(Interval {
                    start: (span.end - 1).max(span.start),
                    end: span.end,
                })
            } else {
                None
            };
            let Some(touching) = touching else { continue };
            let edge = CourseEdge {
                edge_id: run.id.clone(),
                wall_id: run.id.clone(),
                start: run.start,
                end: run.end,
            };
            evidence.segments.push(
                vertical::material_segment(
                    run,
                    point_at(&edge, touching.start, run.length),
                    point_at(&edge, touching.end, run.length),
                    parts.len() + evidence.segments.len(),
                    std::slice::from_ref(&run.id),
                )
                .map_err(|error| format!("Не доказан node→ordinary контакт: {error:?}"))?,
            );
        }
    }
    vertical::extract_segments_evidence(evidence.segments)
        .map_err(|error| format!("Не извлечены междетальные швы: {error:?}"))
}

fn vertical_diagnostic(verdict: VerticalVerdict, course: i64) -> Option<Diagnostic> {
    match verdict {
        VerticalVerdict::Clear => None,
        VerticalVerdict::Conflict {
            lower_at,
            upper_at,
            lower_source_ids,
            upper_source_ids,
            ..
        } => {
            let mut issue = diagnostic(DiagnosticCode::VerticalJointConflict,
                format!("Междетальные швы соседних венцов {} и {} совпадают или недостаточно смещены: ({},{}) / ({},{})",
                    course, course + 1, lower_at.x, lower_at.y, upper_at.x, upper_at.y), None, Some(course));
            issue.source_ids = lower_source_ids
                .into_iter()
                .chain(upper_source_ids)
                .collect();
            issue.source_ids.sort();
            issue.source_ids.dedup();
            Some(issue)
        }
        VerticalVerdict::MissingEvidence { reason } => Some(diagnostic(
            DiagnosticCode::NodeVerticalRuleMissing,
            reason,
            None,
            Some(course),
        )),
    }
}

pub(super) fn validate_vertical_plan(
    topology: &Topology,
    blocks: &[Block],
    profile: &Profile,
) -> Vec<Diagnostic> {
    if profile.node_assembly_family.as_deref() != Some("forestbrick_legacy_observed") {
        return Vec::new();
    }
    let mut evidence = BTreeMap::new();
    let mut errors = Vec::new();
    for course in &topology.courses {
        let mut segments = Vec::new();
        for (part_index, block) in blocks.iter().enumerate().filter(|(_, b)| {
            b.course_index == course.index && (!b.is_bridge || b.lintel_is_valid())
        }) {
            let arms: Vec<_> = if block.arms.is_empty() {
                vec![(block.edge_id.as_str(), block.start, block.end)]
            } else {
                block
                    .arms
                    .iter()
                    .map(|a| (a.edge_id.as_str(), a.start, a.end))
                    .collect()
            };
            for (run_id, start, end) in arms {
                let Some(run) = course.runs.iter().find(|r| r.id == run_id) else {
                    errors.push(diagnostic(
                        DiagnosticCode::NodeVerticalRuleMissing,
                        format!("Нет run {run_id} для физической детали {}", block.id),
                        None,
                        Some(course.index),
                    ));
                    continue;
                };
                match vertical::material_segment(run, start, end, part_index, &block.source_ids) {
                    Ok(segment) => segments.push(segment),
                    Err(VerticalError::MissingEvidence { reason, .. }) => errors.push(diagnostic(
                        DiagnosticCode::NodeVerticalRuleMissing,
                        reason,
                        None,
                        Some(course.index),
                    )),
                }
            }
        }
        if segments.is_empty() {
            continue;
        }
        match vertical::extract_segments_evidence(segments) {
            Ok(value) => {
                evidence.insert(course.index, value);
            }
            Err(VerticalError::MissingEvidence { reason, .. }) => errors.push(diagnostic(
                DiagnosticCode::NodeVerticalRuleMissing,
                reason,
                None,
                Some(course.index),
            )),
        }
    }
    for (&index, lower) in &evidence {
        let Some(upper_index) = index.checked_add(1) else {
            continue;
        };
        let Some(upper) = evidence.get(&upper_index) else {
            continue;
        };
        let verdict = vertical::check_adjacent_plans(
            lower,
            upper,
            profile.coordinate_tolerance_centimm.max(1),
        );
        if let Some(issue) = vertical_diagnostic(verdict, index) {
            errors.push(issue);
        }
    }
    errors
}

struct Alternatives {
    choices: BTreeMap<String, NodeChoice>,
    joints: BTreeMap<String, Result<JointEvidence, String>>,
    domains: BTreeMap<(i64, Point), Vec<String>>,
}
struct Compatibility {
    problem: Problem,
    grid_blocker: Option<Diagnostic>,
    unary_witness: Vec<String>,
    unary_short: Vec<Option<Diagnostic>>,
}

fn enumerate_nodes(
    topology: &Topology,
    constraints: &Constraints,
    profile: &Profile,
) -> Result<Alternatives, Vec<Diagnostic>> {
    let mut choices = BTreeMap::<String, NodeChoice>::new();
    let mut joints = BTreeMap::new();
    let mut domains = BTreeMap::<(i64, Point), Vec<String>>::new();
    let mut errors = Vec::new();
    for course in &topology.courses {
        let sources = joint_sources(course);
        let edges: Vec<CourseEdge> = course
            .runs
            .iter()
            .map(|r| CourseEdge {
                edge_id: r.id.clone(),
                wall_id: r.id.clone(),
                start: r.start,
                end: r.end,
            })
            .collect();
        let mut incident: super::Incident = BTreeMap::new();
        for (i, e) in edges.iter().enumerate() {
            let dx = i128::from(e.end.x) - i128::from(e.start.x);
            let dy = i128::from(e.end.y) - i128::from(e.start.y);
            incident
                .entry(e.start)
                .or_default()
                .push((i, true, (dx, dy)));
            incident
                .entry(e.end)
                .or_default()
                .push((i, false, (-dx, -dy)));
        }
        for (point, entries) in incident {
            if entries.len() < 2 {
                continue;
            }
            let dirs: Vec<_> = entries.iter().map(|e| e.2).collect();
            if is_straight(&dirs) {
                continue;
            }
            let rays: Vec<NodeRayInput> = entries
                .iter()
                .map(|(i, at_start, dir)| NodeRayInput {
                    run_id: edges[*i].edge_id.clone(),
                    direction_deg: direction_deg(*dir),
                    at_start: *at_start,
                    run_length_centimm: course
                        .runs
                        .iter()
                        .find(|r| r.id == edges[*i].edge_id)
                        .map(|r| r.length)
                        .unwrap_or(0),
                })
                .collect();
            let pre = match node_masks(topology, constraints, course, &edges, &rays, None, profile)
            {
                Ok(v) => v,
                Err(e) => {
                    errors.push(*e);
                    continue;
                }
            };
            let wanted = match active_rays(course.index, &rays, &pre) {
                Ok(v) => v,
                Err(e) => {
                    errors.push(node_error(e, &edges, course.index));
                    continue;
                }
            };
            if wanted.len() <= 1
                || (wanted.len() == 2
                    && wanted
                        .iter()
                        .next()
                        .is_some_and(|a| wanted.contains(&((a + 180) % 360))))
            {
                continue;
            }
            let mut domain = Vec::new();
            let mut first_error = None;
            let mut candidate_rejections = BTreeSet::new();
            for (option_index, (kind, phase, variant, rotation, map)) in
                candidate_specs(profile, &wanted).into_iter().enumerate()
            {
                let mut arms = Vec::new();
                let mut invalid = false;
                let short_stem = if variant.as_deref() == Some("t0_short") {
                    map.keys()
                        .copied()
                        .find(|direction| !map.contains_key(&((direction + 180) % 360)))
                } else {
                    None
                };
                if variant.as_deref() == Some("t0_short")
                    && short_stem.and_then(|direction| map.get(&direction).copied()) != Some(32_000)
                {
                    candidate_rejections
                        .insert(format!("{kind}/p{phase}/r{rotation}/t0_short: нет stem320"));
                    continue;
                }
                for ray in &rays {
                    if !wanted.contains(&ray.direction_deg) {
                        continue;
                    }
                    let length = map.get(&ray.direction_deg).copied().unwrap_or(0);
                    if short_stem == Some(ray.direction_deg) && ray.run_length_centimm != 32_000 {
                        candidate_rejections.insert(format!(
                            "{kind}/p{phase}/r{rotation}/t0_short: stem run {} длина {}, требуется ровно 32000",
                            ray.run_id,ray.run_length_centimm));
                        invalid = true;
                        break;
                    }
                    let wall_distal_trim = profile.node_assembly_family.as_deref()
                        == Some("forestbrick_legacy_observed")
                        && (length == 64_000 || length == 32_000)
                        && (ray.run_length_centimm >= 32_000
                            || course.vertices.iter().any(|v| {
                                v.point != point
                                    && v.rays.len() >= 2
                                    && (course.runs.iter().any(|r| {
                                        r.id == ray.run_id
                                            && (r.start == v.point || r.end == v.point)
                                    }))
                            }));
                    if length <= 0 || (length > ray.run_length_centimm && !wall_distal_trim) {
                        candidate_rejections.insert(format!(
                            "{kind}/p{phase}/r{rotation}: луч {} длина {} вне run {} длина {}",
                            ray.direction_deg, length, ray.run_id, ray.run_length_centimm
                        ));
                        invalid = true;
                        break;
                    }
                    arms.push(NodeArmInput {
                        ray: ray.clone(),
                        nominal_length_centimm: length.min(ray.run_length_centimm),
                    });
                }
                if invalid {
                    continue;
                }
                let masks = match node_masks(
                    topology,
                    constraints,
                    course,
                    &edges,
                    &rays,
                    Some(&map),
                    profile,
                ) {
                    Ok(v) => v,
                    Err(e) => {
                        first_error.get_or_insert(*e);
                        continue;
                    }
                };
                let mut geometry = match resolve_node(course.index, &arms, &masks) {
                    Ok(v) => v,
                    Err(e) => {
                        first_error.get_or_insert(node_error(e, &edges, course.index));
                        continue;
                    }
                };
                for resolved in &mut geometry.arms {
                    let Some(&nominal) = map.get(&resolved.direction_deg) else {
                        continue;
                    };
                    let Some(ray) = rays.iter().find(|ray| ray.run_id == resolved.run_id) else {
                        continue;
                    };
                    if nominal > ray.run_length_centimm {
                        resolved.nominal_length_centimm = nominal;
                        resolved.cut_at_distal_end = resolved.active_interval.is_some();
                        let source = format!("wall-boundary:{}", resolved.run_id);
                        resolved.cut_source_ids.push(source.clone());
                        geometry.source_ids.push(source);
                        geometry
                            .cuts
                            .push(format!("arm:{}:distal", resolved.run_id));
                    }
                }
                geometry.source_ids.sort();
                geometry.source_ids.dedup();
                let id = format!(
                    "{}:o{}:p{}:r{}:{kind}",
                    node_var(course.index, point),
                    option_index,
                    phase,
                    rotation
                );
                let candidate = NodeChoice {
                    kind,
                    phase,
                    variant,
                    rotation_deg: rotation,
                    geometry,
                };
                let evidence =
                    node_joint_evidence(&sources, &candidate, point, course, constraints, profile);
                if profile.node_assembly_family.as_deref() == Some("forestbrick_legacy_observed") {
                    if let Err(reason) = evidence {
                        let mut issue = diagnostic(
                            DiagnosticCode::UnsupportedNodeCut,
                            reason,
                            None,
                            Some(course.index),
                        );
                        issue.source_ids = candidate.geometry.source_ids.clone();
                        first_error.get_or_insert(issue);
                        continue;
                    }
                }
                joints.insert(id.clone(), evidence);
                choices.insert(id.clone(), candidate);
                domain.push(id);
            }
            if domain.is_empty() {
                errors.push(first_error.unwrap_or_else(|| {
                    diagnostic(
                        DiagnosticCode::UnsupportedCatalog,
                        format!(
                            "Нет допустимого каталожного паттерна узла ({},{}) для лучей {:?}; причины: {:?}",
                            point.x, point.y, wanted, candidate_rejections
                        ),
                        None,
                        Some(course.index),
                    )
                }));
            } else {
                domains.insert((course.index, point), domain);
            }
        }
    }
    if !errors.is_empty() {
        return Err(aggregate_errors(errors));
    }
    Ok(Alternatives {
        choices,
        joints,
        domains,
    })
}

fn horizontal_compatibility(
    topology: &Topology,
    constraints: &Constraints,
    profile: &Profile,
    alternatives: &Alternatives,
) -> Compatibility {
    let Alternatives {
        choices, domains, ..
    } = alternatives;
    let mut problem = Problem {
        variables: domains
            .iter()
            .map(|(&(course, point), ids)| Variable {
                id: node_var(course, point),
                values: ids.clone(),
            })
            .collect(),
        unary: Vec::new(),
        binary: Vec::new(),
        max_states: usize::MAX,
    };
    let mut without_grid = profile.clone();
    without_grid.world_joint_policy = None;
    let mut grid_blocker = None;
    let mut unary_witness = Vec::<String>::new();
    let mut unary_short = Vec::<Option<Diagnostic>>::new();
    for course in &topology.courses {
        for run in &course.runs {
            let left = domains.get(&(course.index, run.start));
            let right = domains.get(&(course.index, run.end));
            match (left, right) {
                (Some(a), Some(b)) => {
                    let mut allowed = Vec::new();
                    for x in a {
                        for y in b {
                            if paired_tilable_between(
                                run,
                                course,
                                constraints,
                                profile,
                                &choices[x],
                                &choices[y],
                            ) {
                                allowed.push((x.clone(), y.clone()));
                            }
                        }
                    }
                    if allowed.is_empty() && profile.world_joint_policy.is_some() {
                        for x in a {
                            for y in b {
                                let lx = choice_arm(&choices[x], &run.id);
                                let ry = choice_arm(&choices[y], &run.id);
                                if paired_tilable_between(
                                    run,
                                    course,
                                    constraints,
                                    &without_grid,
                                    &choices[x],
                                    &choices[y],
                                ) {
                                    grid_blocker.get_or_insert_with(|| {
                                        grid_issue_for_choice(
                                            run,
                                            course.index,
                                            constraints,
                                            profile,
                                            lx,
                                            ry,
                                            choices[x].phase,
                                        )
                                    });
                                    break;
                                }
                            }
                        }
                    }
                    problem.binary.push(BinaryConstraint {
                        left: node_var(course.index, run.start),
                        right: node_var(course.index, run.end),
                        allowed,
                    });
                }
                (Some(a), None) | (None, Some(a)) => {
                    let at_start = left.is_some();
                    let allowed = a
                        .iter()
                        .filter(|id| {
                            let arm = choice_arm(&choices[*id], &run.id);
                            tilable_between(
                                run,
                                course.index,
                                constraints,
                                profile,
                                if at_start { arm } else { 0 },
                                if at_start { 0 } else { arm },
                                choices[*id].phase,
                            )
                        })
                        .cloned()
                        .collect::<Vec<_>>();
                    if allowed.is_empty() && profile.world_joint_policy.is_some() {
                        for id in a {
                            let arm = choice_arm(&choices[id], &run.id);
                            let lx = if at_start { arm } else { 0 };
                            let ry = if at_start { 0 } else { arm };
                            if tilable_between(
                                run,
                                course.index,
                                constraints,
                                &without_grid,
                                lx,
                                ry,
                                choices[id].phase,
                            ) {
                                grid_blocker.get_or_insert_with(|| {
                                    grid_issue_for_choice(
                                        run,
                                        course.index,
                                        constraints,
                                        profile,
                                        lx,
                                        ry,
                                        choices[id].phase,
                                    )
                                });
                                break;
                            }
                        }
                    }
                    let witness = if allowed.is_empty() {
                        let candidates = a
                            .iter()
                            .map(|id| {
                                let arm = choice_arm(&choices[id], &run.id);
                                let lx = if at_start { arm } else { 0 };
                                let ry = if at_start { 0 } else { arm };
                                format!(
                                    "{} p{} {:?} grid={} no-grid={}",
                                    id,
                                    choices[id].phase,
                                    free_spans(run, course.index, constraints, lx, ry),
                                    tilable_between(
                                        run,
                                        course.index,
                                        constraints,
                                        profile,
                                        lx,
                                        ry,
                                        choices[id].phase
                                    ),
                                    tilable_between(
                                        run,
                                        course.index,
                                        constraints,
                                        &without_grid,
                                        lx,
                                        ry,
                                        choices[id].phase
                                    )
                                )
                            })
                            .collect::<Vec<_>>();
                        let masks = constraints
                            .masks
                            .iter()
                            .filter(|mask| {
                                mask.course_index == course.index && mask.run_id == run.id
                            })
                            .map(|mask| {
                                format!(
                                    "{} [{}, {}) {:?}",
                                    mask_source(&mask.source),
                                    mask.interval.start,
                                    mask.interval.end,
                                    mask.coverage
                                )
                            })
                            .collect::<Vec<_>>();
                        format!(
                            "run {} length={} at_start={} residue={:?} candidates={:?} masks={:?}",
                            run.id,
                            run.length,
                            at_start,
                            ordinary_residue(run, course.index, profile),
                            candidates,
                            masks
                        )
                    } else {
                        String::new()
                    };
                    unary_witness.push(witness);
                    let short = if allowed.is_empty() {
                        let tiny = a
                            .iter()
                            .map(|id| {
                                let arm = choice_arm(&choices[id], &run.id);
                                let lx = if at_start { arm } else { 0 };
                                let ry = if at_start { 0 } else { arm };
                                free_spans(run, course.index, constraints, lx, ry)
                                    .into_iter()
                                    .find(|span| span.len() < profile.minimum_cut_centimm)
                            })
                            .collect::<Vec<_>>();
                        if !tiny.is_empty() && tiny.iter().all(Option::is_some) {
                            let span = tiny[0].unwrap();
                            let edge = CourseEdge {
                                edge_id: run.id.clone(),
                                wall_id: run.id.clone(),
                                start: run.start,
                                end: run.end,
                            };
                            let mut issue=diagnostic(DiagnosticCode::MinimumOrdinarySpan,
                                format!("Свободный solid [{}, {}) длиной {} на run {} меньше минимальной детали {}",
                                    span.start,span.end,span.len(),run.id,profile.minimum_cut_centimm),
                                Some(&edge),Some(course.index));
                            issue.source_ids = run
                                .sources
                                .iter()
                                .map(|s| format!("wall:{}", s.wall_id))
                                .chain(
                                    constraints
                                        .masks
                                        .iter()
                                        .filter(|mask| {
                                            mask.course_index == course.index
                                                && mask.run_id == run.id
                                                && (mask.interval.end == span.start
                                                    || mask.interval.start == span.end)
                                        })
                                        .map(|mask| mask_source(&mask.source)),
                                )
                                .collect();
                            issue.source_ids.sort();
                            issue.source_ids.dedup();
                            Some(issue)
                        } else {
                            None
                        }
                    } else {
                        None
                    };
                    unary_short.push(short);
                    problem.unary.push(UnaryConstraint {
                        variable: node_var(
                            course.index,
                            if at_start { run.start } else { run.end },
                        ),
                        allowed,
                    });
                }
                _ => {}
            }
        }
    }
    Compatibility {
        problem,
        grid_blocker,
        unary_witness,
        unary_short,
    }
}

/// The vertical restrictions may be relaxed only with evidence for every pair.
fn add_vertical_rules(
    profile: &Profile,
    alternatives: &Alternatives,
    compatibility: &mut Compatibility,
) -> Result<bool, Vec<Diagnostic>> {
    let Alternatives {
        choices,
        joints,
        domains,
    } = alternatives;
    let Compatibility {
        problem,
        unary_witness,
        unary_short,
        ..
    } = compatibility;
    let horizontal_unary_count = problem.unary.len();
    // Не навязываем вертикальную фазу варианту, уже исключённому покрытием,
    // масками или горизонтальной связью. AC3 не расходует бюджет перебора.
    let horizontal_domains = choice::viable_domains(problem).ok();
    if profile.world_joint_policy.as_deref() == Some("affine_checkerboard_v1") {
        if let Some(horizontal_domains) = &horizontal_domains {
            for &(course_index, point) in domains.keys() {
                // На каталожной полусетке фазу определяют реальные швы.
                // Некратные точки требуют обычных компенсаторов, а не сдвига сетки.
                if point.x.rem_euclid(32_000) != 0 || point.y.rem_euclid(32_000) != 0 {
                    continue;
                }
                let variable = node_var(course_index, point);
                let Some(ids) = horizontal_domains.get(&variable) else {
                    continue;
                };
                let allowed: Vec<_> = ids
                    .iter()
                    .filter(|id| {
                        joints[*id].as_ref().is_ok_and(|evidence| {
                            evidence.joints.iter().all(|joint| {
                                let direction = match (joint.axis.dx, joint.axis.dy) {
                                    (1, 0) => 0,
                                    (0, 1) => 90,
                                    (1, 1) => 45,
                                    (1, -1) => 315,
                                    _ => return false,
                                };
                                crate::grid::is_world_joint(course_index, joint.at, direction)
                                    .is_ok_and(|on_grid| on_grid != Some(false))
                            })
                        })
                    })
                    .cloned()
                    .collect();
                // Отсутствующая каталожная фаза не запрещает физический кандидат.
                if !allowed.is_empty() && allowed.len() < ids.len() {
                    problem.unary.push(UnaryConstraint { variable, allowed });
                    unary_short.push(None);
                    unary_witness.push("Мировая фаза реальных междетальных швов узла".into());
                }
            }
        }
    }
    // После выбора доступной мировой фазы пересчитываем поддержку значений:
    // несовместимая обязательная пара не должна обнулить независимые связи.
    let horizontal_domains = if problem.unary.len() == horizontal_unary_count {
        horizontal_domains
    } else {
        choice::viable_domains(problem).ok()
    };
    let mut vertical_evidence_complete = true;
    // Ограничения относятся к реальным швам разных физических деталей.
    // Плечи coalesced Type6/Type7_1 не создают шов в вершине.
    for &(course_index, point) in domains.keys() {
        let Some(horizontal_domains) = &horizontal_domains else {
            break;
        };
        let Some(upper_index) = course_index.checked_add(1) else {
            continue;
        };
        let Some(lower_ids) = horizontal_domains.get(&node_var(course_index, point)) else {
            continue;
        };
        let Some(upper_ids) = horizontal_domains.get(&node_var(upper_index, point)) else {
            continue;
        };
        let mut allowed = Vec::new();
        let mut first_issue = None;
        for lower_id in lower_ids {
            for upper_id in upper_ids {
                let below = &joints[lower_id];
                let above = &joints[upper_id];
                let issue = match (below, above) {
                    (Ok(below), Ok(above)) => vertical_diagnostic(
                        vertical::check_adjacent_nodes(
                            below,
                            above,
                            profile.coordinate_tolerance_centimm.max(1),
                        ),
                        course_index,
                    ),
                    (Err(reason), _) | (_, Err(reason)) => Some(diagnostic(
                        DiagnosticCode::NodeVerticalRuleMissing,
                        reason.clone(),
                        None,
                        Some(course_index),
                    )),
                };
                if let Some(mut issue) = issue {
                    if issue.code == DiagnosticCode::NodeVerticalRuleMissing {
                        vertical_evidence_complete = false;
                        issue.message = format!(
                            "{}: {} p{} {:?} / {} p{} {:?}",
                            issue.message,
                            choices[lower_id].kind,
                            choices[lower_id].phase,
                            choices[lower_id].variant,
                            choices[upper_id].kind,
                            choices[upper_id].phase,
                            choices[upper_id].variant
                        );
                    }
                    if issue.source_ids.is_empty() {
                        issue.source_ids = choices[lower_id]
                            .geometry
                            .arms
                            .iter()
                            .chain(&choices[upper_id].geometry.arms)
                            .map(|arm| arm.run_id.clone())
                            .collect();
                        issue.source_ids.sort();
                        issue.source_ids.dedup();
                    }
                    first_issue.get_or_insert(issue);
                } else {
                    allowed.push(((*lower_id).clone(), (*upper_id).clone()));
                }
            }
        }
        if allowed.is_empty() {
            if let Some(mut issue) = first_issue {
                if issue.code == DiagnosticCode::NodeVerticalRuleMissing {
                    issue.message = format!("{}; узел ({},{})", issue.message, point.x, point.y);
                    return Err(vec![issue]);
                }
            }
            // Все структурно допустимые пары имеют доказанную коллизию.
            // Остальные вертикальные связи сохраняются; финальный план
            // обязательно отдаст диагностику этого вынужденного шва.
            continue;
        }
        problem.binary.push(BinaryConstraint {
            left: node_var(course_index, point),
            right: node_var(upper_index, point),
            allowed,
        });
    }
    Ok(vertical_evidence_complete)
}

pub(super) fn select_nodes(
    topology: &Topology,
    constraints: &Constraints,
    profile: &Profile,
) -> Result<BTreeMap<(i64, Point), NodeChoice>, Vec<Diagnostic>> {
    let alternatives = enumerate_nodes(topology, constraints, profile)?;
    let mut compatibility = horizontal_compatibility(topology, constraints, profile, &alternatives);
    let horizontal_binary_count = compatibility.problem.binary.len();
    let horizontal_unary_count = compatibility.problem.unary.len();
    let vertical_evidence_complete =
        add_vertical_rules(profile, &alternatives, &mut compatibility)?;
    let Compatibility {
        mut problem,
        grid_blocker,
        unary_witness,
        unary_short,
    } = compatibility;
    let Alternatives {
        mut choices,
        domains,
        joints,
    } = alternatives;
    drop(joints);
    let constrained = choice::solve(&problem);
    let structural = match constrained {
        Err(SolveError::Unsat)
            if vertical_evidence_complete
                && (problem.binary.len() > horizontal_binary_count
                    || problem.unary.len() > horizontal_unary_count) =>
        {
            // Кандидат сохраняет тот же CSP и все ограничения покрытия/масок.
            // Только перевязка становится диагностикой полного физического плана.
            problem.binary.truncate(horizontal_binary_count);
            match choice::solve(&problem) {
                Err(SolveError::Unsat) if problem.unary.len() > horizontal_unary_count => {
                    problem.unary.truncate(horizontal_unary_count);
                    choice::solve(&problem)
                }
                result => result,
            }
        }
        result => result,
    };
    let solution = structural.map_err(|e| {
        vec![match e {
            SolveError::Invalid(message) => {
                diagnostic(DiagnosticCode::UnsupportedGeometry, message, None, None)
            }
            SolveError::Unsat => {
                let conflict=choice::first_unsat_component(&problem);
                let short=conflict.as_ref().ok().and_then(Option::as_ref)
                    .and_then(|component|component.unary_constraint_indices.iter()
                        .find_map(|&index|unary_short[index].clone()));
                short.or_else(||grid_blocker.clone()).unwrap_or_else(|| {
                let component = match conflict {
                    Ok(Some(component)) => {
                        let core=irreducible_conflict(&problem,&component);
                        let witness = core.as_ref().map(|core| core.variables.iter()
                            .filter(|v| core.unary.iter().any(|u| u.variable == v.id)
                                || core.binary.iter().any(|b| b.left == v.id || b.right == v.id))
                            .take(4).map(|v| (&v.id, v.values.iter().take(6).map(|id| {
                                let c = &choices[id];
                                format!("{} {} p{} r{} arms={:?}", id, c.kind, c.phase, c.rotation_deg,
                                    c.geometry.arms.iter().map(|a| (&a.run_id, a.active_interval)).collect::<Vec<_>>())
                            }).collect::<Vec<_>>())).collect::<Vec<_>>());
                        let empty_witness=component.unary_constraint_indices.iter()
                            .filter(|&&index|problem.unary[index].allowed.is_empty())
                            .map(|&index|unary_witness[index].as_str()).take(2).collect::<Vec<_>>();
                        format!("первая несовместимая компонента: {} узлов, {} unary, {} run-связей; неустранимое ядро: {:?}; пустые unary: {:?}; варианты ядра: {:?}",
                            component.variables.len(),component.unary_constraint_indices.len(),
                            component.binary_constraint_indices.len(),
                            core.as_ref().map(|core| (core.unary.iter().map(|u|format!("unary {} allowed={:?}",u.variable,u.allowed)).collect::<Vec<_>>(),
                                core.binary.iter().map(|b|format!("{} <-> {} allowed={:?}",b.left,b.right,b.allowed)).collect::<Vec<_>>())),
                            empty_witness, witness)
                    },
                    Ok(None) => "компонента не локализована".into(),
                    Err(error) => format!("локализация компоненты: {:?}",error),
                };
                diagnostic(DiagnosticCode::PhaseConflict,
                    format!("Нет совместимого выбора узлов и ordinary-рустов внутри курсов; {component}"),
                    None,None)
                })
            },
            SolveError::Exhausted {
                budget,
                states_examined,
            } => diagnostic(
                DiagnosticCode::SearchExhausted,
                format!("Поиск вариантов узлов исчерпан: {states_examined}/{budget}"),
                None,
                None,
            ),
        }]
    })?;
    let selected: BTreeMap<(i64, Point), NodeChoice> = domains
        .into_keys()
        .filter_map(|key| {
            let id = solution.assignment.get(&node_var(key.0, key.1))?;
            choices.remove(id).map(|value| (key, value))
        })
        .collect();
    Ok(selected)
}
