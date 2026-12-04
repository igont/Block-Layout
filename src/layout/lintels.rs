use super::{
    block, edge_length, lintel_plan, point_at, BTreeSet, Block, Constraints, CourseEdge, EndStates,
    LintelCandidate, Point, Profile, Span, Topology, LINTEL_REVIEW_PLACEHOLDER,
    LINTEL_REVIEW_REQUIRED, MAX_CONSOLE_LINTEL_CENTIMM,
};
use crate::machining::{CutLocation, NodeCut};
/// Узкий простенок включается в общую перемычку. Разрез разрешён только
/// в центре достаточно широкого простенка и вдали от шва нижнего венца.
pub(super) fn lintel_groups<'a>(
    constraints: &'a Constraints,
    run: &str,
    course: i64,
) -> Vec<Vec<&'a LintelCandidate>> {
    let mut candidates: Vec<_> = constraints
        .lintel_candidates
        .iter()
        .filter(|v| v.course_index == course && v.run_id == run)
        .collect();
    candidates.sort_by_key(|v| (v.span.start, v.span.end));
    let mut groups: Vec<Vec<&LintelCandidate>> = Vec::new();
    for candidate in candidates {
        if constraints.console_axes.contains_key(&candidate.opening_id) {
            groups.push(vec![candidate]);
            continue;
        }
        if let Some(group) = groups.last_mut() {
            if !constraints.console_axes.contains_key(&group[0].opening_id)
                && candidate.span.start - group.last().unwrap().span.end <= 64_000
            {
                group.push(candidate);
                continue;
            }
        }
        groups.push(vec![candidate]);
    }
    groups
}

pub(super) fn lintel_segments(
    group: &[&LintelCandidate],
    bridge: Span,
    maximum: i64,
    below: &[Block],
    edge: &CourseEdge,
    course: i64,
) -> Option<Vec<Span>> {
    let mut joints = Vec::new();
    for pair in group.windows(2) {
        let center = pair[0].span.end + (pair[1].span.start - pair[0].span.end) / 2;
        let (Some(left), Some(right)) = (pair[0].right_support, pair[1].left_support) else {
            continue;
        };
        if center < left.end || center > right.start {
            continue;
        }
        let point = point_at(edge, center, edge_length(edge, 1).ok()?);
        let supported = below
            .iter()
            .filter(|b| b.course_index == course - 1 && b.edge_id == edge.edge_id)
            .any(|b| {
                let distance = |a: Point| ((a.x - point.x) as f64).hypot((a.y - point.y) as f64);
                distance(b.start) > 15_000.0
                    && distance(b.end) > 15_000.0
                    && (distance(b.start) + distance(b.end) - b.length_centimm as f64).abs() < 2.0
            });
        if supported {
            joints.push(center);
        }
    }
    let mut result = Vec::new();
    let mut start = bridge.start;
    while bridge.end - start > maximum {
        let end = joints
            .iter()
            .copied()
            .filter(|v| *v > start && *v - start <= maximum)
            .max()?;
        result.push(Span { start, end });
        start = end;
    }
    result.push(Span {
        start,
        end: bridge.end,
    });
    Some(result)
}

/// Стыки склейки допустимы только на уже существующем торце детали
/// внутри простенка с минимальным опиранием для обоих соседних проёмов.
fn glued_lintel_segments(
    selected: &[(usize, Span)],
    openings: &[(String, Span)],
    maximum: i64,
    support: i64,
) -> Option<Vec<Span>> {
    let mut start = selected.first()?.1.start;
    let end = selected.last()?.1.end;
    if maximum <= 0 {
        return None;
    }
    let joints: Vec<_> = selected
        .windows(2)
        .map(|pair| pair[0].1.end)
        .filter(|joint| {
            openings.windows(2).any(|pair| {
                *joint - pair[0].1.end >= support && pair[1].1.start - *joint >= support
            })
        })
        .collect();
    let mut segments = Vec::new();
    while end - start > maximum {
        let joint = joints
            .iter()
            .copied()
            .filter(|joint| *joint > start && *joint - start <= maximum)
            .max()?;
        segments.push(Span { start, end: joint });
        start = joint;
    }
    segments.push(Span { start, end });
    Some(segments)
}

/// Совместный подбор фаз соседних наборов сохраняет максимум корректных рядов.
pub(super) fn merge_t_lintels(
    blocks: &mut Vec<Block>,
    topology: &Topology,
    constraints: &Constraints,
    profile: &Profile,
) -> BTreeSet<(i64, String)> {
    lintel_plan::merge(blocks, topology, constraints, profile)
}

/// Верхний ряд остаётся видимым при конструктивном нарушении. Его материал
/// не участвует в оценке корректных рядов и не забирается у выбранных перемычек.
pub(super) fn preserve_upper_lintel_rows(
    blocks: &mut Vec<Block>,
    topology: &Topology,
    constraints: &Constraints,
    profile: &Profile,
    offset: i64,
) {
    let mut missing = constraints.clone();
    missing.lintel_candidates.retain(|candidate| {
        !blocks.iter().any(|part| {
            part.is_bridge
                && part.course_index == candidate.course_index + offset
                && (part.source_ids.contains(&candidate.opening_id)
                    || part
                        .source_ids
                        .contains(&format!("opening:{}", candidate.opening_id)))
        })
    });
    if missing.lintel_candidates.is_empty() {
        return;
    }
    let constraints = &missing;
    let placed = merge_t_lintels_at_offset_policy(
        blocks,
        constraints,
        profile,
        offset,
        &mut BTreeSet::new(),
        &mut false,
        true,
    );
    for candidate in &constraints.lintel_candidates {
        if placed.contains(&(candidate.course_index, candidate.opening_id.clone())) {
            continue;
        }
        let Some((a, b)) = constraints.opening_axis(&candidate.opening_id) else {
            continue;
        };
        let (dx, dy) = (b.x_mm - a.x_mm, b.y_mm - a.y_mm);
        let width = dx.hypot(dy);
        if width <= 0. {
            continue;
        }
        let (ux, uy) = (dx / width, dy / width);
        let support = (profile.lintel_support_mm.max(150.) * 100.).round() as i64;
        let required = Span {
            start: -support,
            end: (width * 100.).round() as i64 + support,
        };
        let project = |p: Point| {
            ((p.x as f64 - a.x_mm * 100.) * ux + (p.y as f64 - a.y_mm * 100.) * uy).round() as i64
        };
        let on_axis = |p: Point| {
            ((p.x as f64 - a.x_mm * 100.) * uy - (p.y as f64 - a.y_mm * 100.) * ux).abs() <= 1.
        };
        let course = candidate.course_index + offset;
        let status = format!("{LINTEL_REVIEW_REQUIRED}для верхнего ряда нет непрерывного материала с требуемым опиранием и допустимыми узлами");
        let mut retained = false;
        for part in blocks
            .iter_mut()
            .filter(|part| part.course_index == course && !part.is_bridge)
        {
            let points: Vec<_> = if part.arms.is_empty() {
                vec![part.start, part.end]
            } else {
                part.arms
                    .iter()
                    .flat_map(|arm| [arm.start, arm.end])
                    .collect()
            };
            if !points.iter().all(|point| on_axis(*point)) {
                continue;
            }
            let span = Span {
                start: points.iter().map(|p| project(*p)).min().unwrap_or(0),
                end: points.iter().map(|p| project(*p)).max().unwrap_or(0),
            };
            if span.len() <= 0 || !span.intersects(required) {
                continue;
            }
            part.is_bridge = true;
            part.catalog_status = status.clone();
            part.source_ids.push(candidate.opening_id.clone());
            part.source_ids.sort();
            part.source_ids.dedup();
            retained = true;
        }
        if retained {
            continue;
        }
        // A missing upper wall course still needs a diagnostic placement. Source
        // identity comes from the opening's original run, never from another wall.
        let Some(reference) = topology
            .courses
            .iter()
            .min_by_key(|c| (c.index - candidate.course_index).abs())
        else {
            continue;
        };
        let source = topology
            .courses
            .iter()
            .flat_map(|c| &c.runs)
            .find(|run| run.id == candidate.run_id);
        let wall_id = source
            .and_then(|run| run.sources.first())
            .map(|s| s.wall_id.clone())
            .unwrap_or_else(|| candidate.run_id.clone());
        let point = |u: i64| Point {
            x: (a.x_mm * 100. + u as f64 * ux).round() as i64,
            y: (a.y_mm * 100. + u as f64 * uy).round() as i64,
        };
        let edge = CourseEdge {
            edge_id: candidate.run_id.clone(),
            wall_id: wall_id.clone(),
            start: point(required.start),
            end: point(required.end),
        };
        let length = required.len();
        let mut part = block(
            &edge,
            (
                course,
                reference.z + (course - reference.index) * profile.index_centimm,
            ),
            Span {
                start: 0,
                end: length,
            },
            length,
            "bridge",
            Vec::new(),
            vec![candidate.opening_id.clone(), format!("wall:{wall_id}")],
        );
        part.id = format!("c{course}:lintel:{}:review", candidate.opening_id);
        part.catalog_status = format!("{LINTEL_REVIEW_PLACEHOLDER}в выбранном венце отсутствует материал верхней перемычки; размещение может пересекать препятствие");
        part.catalog_nominal_centimm = profile
            .bridge_nominal_lengths_centimm
            .iter()
            .copied()
            .filter(|nominal| *nominal >= length)
            .min();
        blocks.push(part);
    }
}

/// Height availability comes from the source walls, before beams, joints or
/// other construction constraints remove or divide their material.
pub(super) fn lintel_course_has_wall_height(
    topology: &Topology,
    constraints: &Constraints,
    candidate: &LintelCandidate,
    profile: &Profile,
    offset: i64,
) -> bool {
    // Consoles use their existing Type6 root/penetration geometry and never
    // shift. The opening-with-two-supports contract does not apply to them.
    if constraints.console_axes.contains_key(&candidate.opening_id) {
        return true;
    }
    let Some(course) = topology
        .courses
        .iter()
        .find(|c| c.index == candidate.course_index)
    else {
        return true;
    };
    let Some(run) = course.runs.iter().find(|run| run.id == candidate.run_id) else {
        return true;
    };
    let Some((a, b)) = constraints.opening_axis(&candidate.opening_id) else {
        return true;
    };
    let walls: Vec<_> = topology
        .walls
        .iter()
        .filter(|wall| run.sources.iter().any(|source| source.wall_id == wall.id))
        .collect();
    // Without source geometry we cannot classify a failed placement as height.
    if walls.is_empty() {
        return true;
    }
    let (dx, dy) = ((b.x_mm - a.x_mm) * 100., (b.y_mm - a.y_mm) * 100.);
    let width = dx.hypot(dy);
    if width <= 0. {
        return true;
    }
    let (ux, uy) = (dx / width, dy / width);
    let projection = |point: Point| {
        (point.x as f64 - a.x_mm * 100.) * ux + (point.y as f64 - a.y_mm * 100.) * uy
    };
    let bottom = (course.z + offset * profile.index_centimm) as f64;
    let top = bottom + profile.index_centimm as f64;
    let mut material = Vec::new();
    for wall in walls {
        let mut from: f64 = 0.;
        let mut to: f64 = 1.;
        // Clip the wall's axis to where a complete target course exists.
        for (start, end, boundary, above) in [
            (
                wall.bottom_start as f64,
                wall.bottom_end as f64,
                bottom,
                false,
            ),
            (wall.top_start as f64, wall.top_end as f64, top, true),
        ] {
            let (start, end, boundary) = if above {
                (start, end, boundary)
            } else {
                (-start, -end, -boundary)
            };
            if (end - start).abs() < 0.000001 {
                if start + 0.01 < boundary {
                    to = -1.;
                }
            } else {
                let intersection = (boundary - start) / (end - start);
                if end > start {
                    from = from.max(intersection);
                } else {
                    to = to.min(intersection);
                }
            }
        }
        if from > to + 0.000001 {
            continue;
        }
        let start = projection(wall.start);
        let delta = projection(wall.end) - start;
        let lo = start + delta * from;
        let hi = start + delta * to;
        material.push((lo.min(hi), lo.max(hi)));
    }
    material.sort_by(|left, right| left.0.total_cmp(&right.0));
    let support = profile.lintel_support_mm.max(150.) * 100.;
    let mut covered = -support;
    for (start, end) in material {
        if end < covered {
            continue;
        }
        if start > covered + 0.01 {
            return false;
        }
        covered = covered.max(end);
        if covered + 0.01 >= width + support {
            return true;
        }
    }
    false
}

pub(crate) fn console_node_at_root(
    part: &Block,
    root: crate::domain::RawPoint,
    tip: crate::domain::RawPoint,
) -> bool {
    if part.product_key.as_deref() != Some("Type6")
        && !part.cuts.iter().any(|cut| cut.starts_with("Type6:"))
    {
        return false;
    }
    let (dx, dy) = (tip.x_mm - root.x_mm, tip.y_mm - root.y_mm);
    let length = dx.hypot(dy);
    if length == 0.0 {
        return false;
    }
    let (ux, uy) = (dx / length, dy / length);
    let mut span = Span {
        start: i64::MAX,
        end: i64::MIN,
    };
    for point in part.arms.iter().flat_map(|arm| [arm.start, arm.end]) {
        let (x, y) = (
            point.x as f64 - root.x_mm * 100.0,
            point.y as f64 - root.y_mm * 100.0,
        );
        if (x * uy - y * ux).abs() > 1.0 {
            return false;
        }
        let u = (x * ux + y * uy).round() as i64;
        span.start = span.start.min(u);
        span.end = span.end.max(u);
    }
    span.start <= 0 && span.end >= 0
}

fn console_glueable_profiles(part: &Block) -> bool {
    // A factory corner/end profile cannot become an interior profile of a
    // longer bar. Keep that whole node intact as a boundary of penetration.
    // Type6 face profiles and Type7_1 are the native interior profiles.
    part.cuts
        .iter()
        .filter(|cut| cut.starts_with("Type"))
        .all(|cut| {
            NodeCut::parse(cut).is_ok_and(|cut| {
                cut.sources.is_some()
                    && (cut.key == "Type7_1"
                        || cut.key == "Type6" && matches!(cut.legacy_face(), 1 | 3))
            })
        })
}

/// Extend each chain toward the wall only at the existing stock joints.
fn console_available_segments(
    coverage: &[(usize, Span)],
    tip: i64,
    maximum: i64,
) -> (Vec<(usize, Span)>, Vec<Span>) {
    let mut chains: Vec<Vec<(usize, Span)>> = Vec::new();
    for part in coverage {
        if chains
            .last()
            .and_then(|chain| chain.last())
            .is_some_and(|last| last.1.end == part.1.start)
        {
            chains.last_mut().unwrap().push(*part);
        } else {
            chains.push(vec![*part]);
        }
    }
    let mut selected = Vec::new();
    let mut segments = Vec::new();
    for chain in chains {
        if !chain
            .iter()
            .any(|(_, span)| span.intersects(Span { start: 0, end: tip }))
        {
            continue;
        }
        let mut segment: Option<Span> = None;
        let mut used = Vec::new();
        for part in chain.iter().rev() {
            let mut end = segment.map_or(part.1.end, |span| span.end);
            if end - part.1.start > maximum {
                if let Some(span) = segment.take() {
                    segments.push(span);
                    selected.append(&mut used);
                }
                if part.1.end <= 0 {
                    break;
                }
                if part.1.len() > maximum {
                    continue;
                }
                end = part.1.end;
            }
            segment = Some(Span {
                start: part.1.start,
                end: part.1.end.max(end),
            });
            used.push(*part);
        }
        if let Some(span) = segment {
            segments.push(span);
            selected.append(&mut used);
        }
    }
    selected.sort_by_key(|(_, span)| span.start);
    segments.sort_by_key(|span| span.start);
    (selected, segments)
}

pub(super) fn merge_t_lintels_at_offset(
    blocks: &mut Vec<Block>,
    constraints: &Constraints,
    profile: &Profile,
    offset: i64,
    eligible: &mut BTreeSet<(i64, String)>,
    conflict: &mut bool,
) -> BTreeSet<(i64, String)> {
    merge_t_lintels_at_offset_policy(
        blocks,
        constraints,
        profile,
        offset,
        eligible,
        conflict,
        false,
    )
}

fn merge_t_lintels_at_offset_policy(
    blocks: &mut Vec<Block>,
    constraints: &Constraints,
    profile: &Profile,
    offset: i64,
    eligible: &mut BTreeSet<(i64, String)>,
    conflict: &mut bool,
    preserve_invalid: bool,
) -> BTreeSet<(i64, String)> {
    let mut completed = BTreeSet::new();
    let mut visited = BTreeSet::new();
    let catalog_maximum = profile
        .bridge_nominal_lengths_centimm
        .iter()
        .copied()
        .max()
        .unwrap_or(0);
    'candidate: for candidate in &constraints.lintel_candidates {
        if !visited.insert((candidate.course_index, candidate.opening_id.clone())) {
            continue;
        }
        let Some((a, b)) = constraints.opening_axis(&candidate.opening_id) else {
            continue;
        };
        let dx = b.x_mm - a.x_mm;
        let dy = b.y_mm - a.y_mm;
        let width = dx.hypot(dy);
        if width <= 0.0 {
            continue;
        }
        let (ux, uy) = (dx / width, dy / width);
        let project = |p: Point| {
            ((p.x as f64 - a.x_mm * 100.0) * ux + (p.y as f64 - a.y_mm * 100.0) * uy).round() as i64
        };
        let on_axis = |p: Point| {
            ((p.x as f64 - a.x_mm * 100.0) * uy - (p.y as f64 - a.y_mm * 100.0) * ux).abs() <= 1.0
        };
        let console = constraints.console_axes.contains_key(&candidate.opening_id);
        let maximum = if console {
            catalog_maximum.min(MAX_CONSOLE_LINTEL_CENTIMM)
        } else {
            catalog_maximum
        };
        if console
            && !blocks.iter().any(|part| {
                // With a flush beam the root can be part of a continuous wall.
                // Select the same alternating courses by the stock spanning the root.
                if part.course_index == candidate.course_index
                    && part.kind == "ordinary"
                    && on_axis(part.start)
                    && on_axis(part.end)
                {
                    let (a, b) = (project(part.start), project(part.end));
                    if a.min(b) < 0 && a.max(b) > 0 {
                        return true;
                    }
                }
                part.course_index.rem_euclid(profile.phase_count)
                    == candidate.course_index.rem_euclid(profile.phase_count)
                    && console_node_at_root(part, a, b)
            })
        {
            continue;
        }
        let group = lintel_groups(constraints, &candidate.run_id, candidate.course_index)
            .into_iter()
            .find(|group| {
                group
                    .iter()
                    .any(|item| item.opening_id == candidate.opening_id)
            })
            .unwrap_or_else(|| vec![candidate]);
        let support = (profile.lintel_support_mm.max(150.0) * 100.0).round() as i64;
        let mut openings = Vec::new();
        for item in &group {
            let Some((left, right)) = constraints.opening_axis(&item.opening_id) else {
                continue 'candidate;
            };
            let position = |point: crate::domain::RawPoint| {
                project(Point {
                    x: (point.x_mm * 100.0).round() as i64,
                    y: (point.y_mm * 100.0).round() as i64,
                })
            };
            let (left, right) = (position(left), position(right));
            openings.push((
                item.opening_id.clone(),
                Span {
                    start: left.min(right),
                    end: left.max(right),
                },
            ));
        }
        openings.sort_by_key(|(_, span)| span.start);
        let required = if console {
            Span {
                start: 0,
                end: (width * 100.0).round() as i64,
            }
        } else {
            Span {
                start: openings.first().map(|(_, span)| span.start).unwrap_or(0) - support,
                end: openings.last().map(|(_, span)| span.end).unwrap_or(0) + support,
            }
        };
        if maximum <= 0
            || blocks.iter().any(|part| {
                part.course_index == candidate.course_index
                    && part.is_bridge
                    && part.source_ids.contains(&candidate.opening_id)
            })
        {
            continue;
        }
        let mut review_reasons = Vec::new();
        type Placement = (i64, Vec<(usize, Span)>, Span, Vec<Span>);
        let mut placement: Option<Placement> = None;
        for offset in std::iter::once(offset) {
            if console && offset != 0 {
                continue;
            }
            let course = candidate.course_index + offset;
            let mut coverage = Vec::new();
            for (index, part) in blocks
                .iter()
                .enumerate()
                .filter(|(_, p)| p.course_index == course)
            {
                let points: Vec<_> = if part.arms.is_empty() {
                    vec![part.start, part.end]
                } else {
                    part.arms
                        .iter()
                        .flat_map(|arm| [arm.start, arm.end])
                        .collect()
                };
                if points.iter().all(|p| on_axis(*p)) {
                    let start = points.iter().map(|p| project(*p)).min().unwrap_or(0);
                    let end = points.iter().map(|p| project(*p)).max().unwrap_or(0);
                    if end > start {
                        coverage.push((index, Span { start, end }));
                    }
                }
            }
            let mut selected: Vec<_> = coverage
                .into_iter()
                .filter(|(index, span)| {
                    let part = &blocks[*index];
                    if console {
                        span.start < required.end
                            && !part.is_bridge
                            && console_glueable_profiles(part)
                    } else {
                        span.intersects(required) && (!preserve_invalid || !part.is_bridge)
                    }
                })
                .collect();
            selected.sort_by_key(|(_, part_span)| part_span.start);
            if console {
                let (console_parts, segments) =
                    console_available_segments(&selected, required.end, maximum);
                if let (Some((_, first)), Some((_, last))) =
                    (console_parts.first(), console_parts.last())
                {
                    placement = Some((
                        course,
                        console_parts.clone(),
                        Span {
                            start: first.start,
                            end: last.end,
                        },
                        segments,
                    ));
                }
                continue;
            }
            let (Some((_, first)), Some((_, last))) = (selected.first(), selected.last()) else {
                continue;
            };
            let span = Span {
                start: first.start,
                end: last.end,
            };
            let insufficient_support = span.start > required.start || span.end < required.end;
            let gap = selected
                .windows(2)
                .any(|pair| pair[0].1.end != pair[1].1.start);
            if !preserve_invalid && (insufficient_support || gap) {
                continue;
            }
            if insufficient_support {
                let left = openings.first().unwrap().1.start - span.start;
                let right = span.end - openings.last().unwrap().1.end;
                review_reasons.push(format!(
                    "опирание {:.2}/{:.2} мм при требуемых {:.2} мм",
                    left as f64 / 100.,
                    right as f64 / 100.,
                    support as f64 / 100.
                ));
            }
            if gap {
                review_reasons.push("материал разделён вырезом под препятствие".into());
            }
            for item in &group {
                eligible.insert((item.course_index, item.opening_id.clone()));
            }
            // A neighbouring opening may already own a whole stock block in
            // the pier, even when a T node split their source runs. This is a
            // structural collision of packets, not an unavailable layer.
            if selected.iter().any(|(i, _)| blocks[*i].is_bridge) {
                *conflict = true;
                continue;
            }
            let transverse_blocked = blocks
                .iter()
                .filter(|part| part.course_index == course && part.kind == "node_T")
                .any(|part| {
                    part.arms
                        .iter()
                        .any(|arm| !on_axis(arm.start) || !on_axis(arm.end))
                        && part
                            .arms
                            .iter()
                            .flat_map(|arm| [arm.start, arm.end])
                            .any(|p| on_axis(p) && project(p) > span.start && project(p) < span.end)
                        && part.product_key.as_deref() != Some("Type5_1")
                });
            if transverse_blocked {
                if !preserve_invalid {
                    *conflict = true;
                    continue;
                }
                review_reasons
                    .push("внутри перемычки находится запрещённый поперечный узел".into());
            }
            let segments = if preserve_invalid {
                // Retain actual material and its existing joints. Beam gaps remain
                // gaps, and another opening's selected bridge keeps its stock.
                let mut segments: Vec<Span> = Vec::new();
                for (_, part) in &selected {
                    if let Some(last) = segments
                        .last_mut()
                        .filter(|last| last.end == part.start && part.end - last.start <= maximum)
                    {
                        last.end = part.end;
                    } else {
                        segments.push(*part);
                    }
                }
                segments
            } else {
                let Some(segments) = glued_lintel_segments(&selected, &openings, maximum, support)
                else {
                    if group.len() > 1 {
                        *conflict = true;
                    }
                    continue;
                };
                segments
            };
            placement = Some((course, selected, span, segments));
        }
        let Some((course, selected, _, segments)) = placement else {
            continue;
        };
        let point = |u: i64| Point {
            x: (a.x_mm * 100.0 + u as f64 * ux).round() as i64,
            y: (a.y_mm * 100.0 + u as f64 * uy).round() as i64,
        };
        let oriented_ends = |part: &Block| {
            let rotation = f64::from(part.rotation_deg).to_radians();
            if rotation.cos() * ux + rotation.sin() * uy < 0.0 {
                part.ends.reversed(part.length_centimm)
            } else {
                part.ends.clone()
            }
        };
        let mut bridges = Vec::new();
        for span in segments {
            let selected: Vec<_> = selected
                .iter()
                .copied()
                .filter(|(_, part)| part.intersects(span))
                .collect();
            let first_block = &blocks[selected[0].0];
            let mut merged = block(
                &CourseEdge {
                    edge_id: first_block.edge_id.clone(),
                    wall_id: first_block.wall_id.clone(),
                    start: point(span.start),
                    end: point(span.end),
                },
                (course, first_block.z_centimm),
                Span {
                    start: 0,
                    end: span.len(),
                },
                span.len(),
                "bridge",
                Vec::new(),
                openings
                    .iter()
                    .filter(|(_, opening)| opening.intersects(span))
                    .map(|(id, _)| id.clone())
                    .collect(),
            );
            let (last_index, last_span) = selected[selected.len() - 1];
            merged.ends = EndStates::outer(
                &oriented_ends(first_block),
                &oriented_ends(&blocks[last_index]),
                last_span.start - span.start,
            );
            merged.id = format!(
                "c{course}:lintel:{}:{}-{}",
                candidate.opening_id, span.start, span.end
            );
            if preserve_invalid {
                let reason = if review_reasons.is_empty() {
                    "ряд не вошёл в корректный вариант из-за общей заготовки, каталога или высоты стены".into()
                } else {
                    review_reasons.join("; ")
                };
                merged.catalog_status = format!("{LINTEL_REVIEW_REQUIRED}{reason}");
            }
            let mut cuts_valid = true;
            for (i, used) in &selected {
                let part = &blocks[*i];
                merged.source_ids.extend(part.source_ids.iter().cloned());
                for cut in &part.cuts {
                    if !cut.starts_with("Type") {
                        if cut.starts_with("opening_volume:") || cut.starts_with("beam_volume:") {
                            merged.cuts.push(cut.clone());
                        }
                        continue;
                    }
                    let Ok(cut) = NodeCut::parse(cut) else {
                        cuts_valid = false;
                        break;
                    };
                    let Some(local_position) = cut.position_centimm() else {
                        cuts_valid = false;
                        break;
                    };
                    let rotation = f64::from(part.rotation_deg).to_radians();
                    let cut_point = Point {
                        x: (part.start.x as f64 + local_position as f64 * rotation.cos()).round()
                            as i64,
                        y: (part.start.y as f64 + local_position as f64 * rotation.sin()).round()
                            as i64,
                    };
                    if project(cut_point) < used.start || project(cut_point) > used.end {
                        continue;
                    }
                    let position = project(cut_point) - span.start;
                    let Some(sources) =
                        cut.sources.filter(|_| (0..=span.len()).contains(&position))
                    else {
                        cuts_valid = false;
                        break;
                    };
                    let coordinate = CutLocation::on_slot_if_aligned(position);
                    let face = cut.oriented_face(rotation.cos() * ux + rotation.sin() * uy < 0.0);
                    merged
                        .cuts
                        .push(format!("{}:{coordinate}:y{face}:{sources}", cut.key));
                }
            }
            if !cuts_valid {
                continue 'candidate;
            }
            merged.cuts.sort();
            merged.cuts.dedup();
            merged.source_ids.sort();
            merged.source_ids.dedup();
            merged.catalog_nominal_centimm = profile
                .bridge_nominal_lengths_centimm
                .iter()
                .copied()
                .chain(console.then_some(maximum))
                .filter(|n| *n >= span.len() && *n <= maximum)
                .min();
            bridges.push(merged);
        }
        let removed: BTreeSet<_> = selected.iter().map(|(index, _)| *index).collect();
        let mut index = 0;
        blocks.retain(|_| {
            let keep = !removed.contains(&index);
            index += 1;
            keep
        });
        blocks.extend(bridges);
        for item in group {
            completed.insert((item.course_index, item.opening_id.clone()));
            visited.insert((item.course_index, item.opening_id.clone()));
        }
    }
    completed
}
