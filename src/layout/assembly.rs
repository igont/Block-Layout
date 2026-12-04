//! Reserve node stock before filling the remaining runs, course by course.
use super::{
    assemble_node, block, choose_pieces, choose_pieces_with_roof_ends, classify_candidate,
    diagnostic, edge_length, first_offgrid_joint, is_straight, lintel_groups, lintel_segments,
    mask_source, nodes, ordinary_residue, point_at, roof_clips_end, subtract, BTreeMap, Block,
    BlockArm, Constraints, CourseEdge, CutSource, Diagnostic, DiagnosticCode, EndStates, Exclusion,
    MaskCoverage, NodeKind, Point, Profile, Span, Topology,
};
type SelectedNodes = BTreeMap<(i64, Point), nodes::NodeChoice>;
struct CourseStock {
    edges: Vec<CourseEdge>,
    lengths: Vec<i64>,
    arms: Vec<(i64, i64)>,
    source_map: BTreeMap<String, Vec<String>>,
    node_blocks: Vec<Block>,
}

fn reserve_nodes(
    course: &crate::domain::Course,
    profile: &Profile,
    selected_nodes: &SelectedNodes,
    errors: &mut Vec<Diagnostic>,
) -> CourseStock {
    let mut edges: Vec<CourseEdge> = course
        .runs
        .iter()
        .map(|r| CourseEdge {
            edge_id: r.id.clone(),
            wall_id: r.id.clone(),
            start: r.start,
            end: r.end,
        })
        .collect();
    let run_lengths: BTreeMap<_, _> = course
        .runs
        .iter()
        .map(|r| (r.id.clone(), r.length))
        .collect();
    let source_map: BTreeMap<_, _> = course
        .runs
        .iter()
        .map(|r| {
            let mut ids = Vec::new();
            for s in &r.sources {
                ids.push(format!("wall:{}", s.wall_id));
                ids.push(format!("edge:{}", s.edge_id));
            }
            ids.sort();
            ids.dedup();
            (r.id.clone(), ids)
        })
        .collect();
    let end_sources = |sources: &[String]| {
        sources
            .iter()
            .flat_map(|source| {
                if let Some(run) = source.strip_prefix("wall-boundary:") {
                    source_map
                        .get(run)
                        .into_iter()
                        .flatten()
                        .filter(|s| s.starts_with("wall:"))
                        .cloned()
                        .collect::<Vec<_>>()
                } else {
                    vec![source.clone()]
                }
            })
            .collect::<Vec<_>>()
    };
    let assembly_sources: BTreeMap<_, _> = course
        .runs
        .iter()
        .map(|r| {
            let mut ids: Vec<String> = r.sources.iter().map(|s| s.wall_id.clone()).collect();
            ids.sort();
            ids.dedup();
            (r.id.clone(), ids)
        })
        .collect();
    edges.sort_by(|a, b| {
        (&a.wall_id, &a.edge_id, a.start, a.end).cmp(&(&b.wall_id, &b.edge_id, b.start, b.end))
    });
    let mut incident: super::Incident = BTreeMap::new();
    let mut lengths = Vec::new();
    for (i, edge) in edges.iter().enumerate() {
        match edge_length(edge, profile.coordinate_tolerance_centimm) {
            Ok(calculated)
                if run_lengths.get(&edge.edge_id).is_some_and(|v| {
                    (v - calculated).abs() <= profile.coordinate_tolerance_centimm.max(1)
                }) =>
            {
                lengths.push(run_lengths[&edge.edge_id])
            }
            Ok(_) => {
                errors.push(diagnostic(
                    DiagnosticCode::UnsupportedGeometry,
                    "Длина run не совпадает с канонической геометрией",
                    Some(edge),
                    Some(course.index),
                ));
                lengths.push(0);
                continue;
            }
            Err(mut err) => {
                err.course_index = Some(course.index);
                errors.push(*err);
                lengths.push(0);
                continue;
            }
        }
        let dx = i128::from(edge.end.x) - i128::from(edge.start.x);
        let dy = i128::from(edge.end.y) - i128::from(edge.start.y);
        incident
            .entry(edge.start)
            .or_default()
            .push((i, true, (dx, dy)));
        incident
            .entry(edge.end)
            .or_default()
            .push((i, false, (-dx, -dy)));
    }
    let mut arms = vec![(0_i64, 0_i64); edges.len()];
    let mut node_blocks = Vec::new();
    for (point, entries) in &incident {
        if entries.len() < 2 {
            continue;
        }
        let dirs: Vec<_> = entries.iter().map(|e| e.2).collect();
        if is_straight(&dirs) {
            continue;
        }
        let Some(choice) = selected_nodes.get(&(course.index, *point)) else {
            continue;
        };
        let kind = &choice.kind;
        let geometry = &choice.geometry;
        let mut node_arms = Vec::new();
        let mut hide_left = false;
        let mut hide_right = false;
        for resolved in &geometry.arms {
            let Some(interval) = resolved.active_interval else {
                continue;
            };
            let Some(idx) = edges.iter().position(|e| e.edge_id == resolved.run_id) else {
                continue;
            };
            let span = Span {
                start: interval.start,
                end: interval.end,
            };
            let slot = &mut arms[idx];
            if resolved.at_start {
                slot.0 = span.len();
            } else {
                slot.1 = span.len();
            }
            if resolved.cut_at_distal_end {
                if resolved.at_start {
                    hide_right = true;
                } else {
                    hide_left = true;
                }
            }
            node_arms.push(BlockArm {
                wall_id: edges[idx].wall_id.clone(),
                edge_id: edges[idx].edge_id.clone(),
                start: point_at(&edges[idx], span.start, lengths[idx]),
                end: point_at(&edges[idx], span.end, lengths[idx]),
                length_centimm: span.len(),
            });
        }
        node_arms.sort_by(|a, b| (&a.wall_id, &a.edge_id).cmp(&(&b.wall_id, &b.edge_id)));
        if let Some(first) = node_arms.first() {
            if profile.node_assembly_family.as_deref() == Some("forestbrick_legacy_observed") {
                let node_kind = match kind.as_str() {
                    "L" => Some(NodeKind::L),
                    "T" => Some(NodeKind::T),
                    "X" => Some(NodeKind::X),
                    "Y" => Some(NodeKind::Y),
                    _ => None,
                };
                let Some(node_kind) = node_kind else {
                    errors.push(diagnostic(
                        DiagnosticCode::UnsupportedCatalog,
                        format!("Нет физического типа узла {kind}"),
                        None,
                        Some(course.index),
                    ));
                    continue;
                };
                let Ok(phase) = u8::try_from(choice.phase) else {
                    errors.push(diagnostic(
                        DiagnosticCode::UnsupportedCatalog,
                        "Фаза физического узла вне диапазона",
                        None,
                        Some(course.index),
                    ));
                    continue;
                };
                let parts = match assemble_node(
                    node_kind,
                    phase,
                    choice.rotation_deg,
                    *point,
                    &geometry.arms,
                    &assembly_sources,
                ) {
                    Ok(v) => v,
                    Err(e) => {
                        errors.push(diagnostic(
                            DiagnosticCode::UnsupportedCatalog,
                            format!("Не собран физический узел ({},{}): {e:?}", point.x, point.y),
                            None,
                            Some(course.index),
                        ));
                        continue;
                    }
                };
                let mut expected: Vec<_> = geometry
                    .arms
                    .iter()
                    .filter_map(|a| {
                        a.active_interval
                            .map(|v| (a.run_id.clone(), v.start, v.end))
                    })
                    .collect();
                let mut actual: Vec<_> = parts
                    .iter()
                    .flat_map(|p| {
                        p.covered_arms
                            .iter()
                            .map(|a| (a.run_id.clone(), a.interval.start, a.interval.end))
                    })
                    .collect();
                expected.sort();
                actual.sort();
                if expected != actual {
                    errors.push(diagnostic(
                        DiagnosticCode::UncoveredSolid,
                        "Физические детали узла не покрывают ровно выбранные плечи",
                        None,
                        Some(course.index),
                    ));
                    continue;
                }
                for (part_index, part) in parts.into_iter().enumerate() {
                    let angle = f64::from(part.world_rotation_deg).to_radians();
                    let (axis_x, axis_y) = (angle.cos(), angle.sin());
                    let mut part_ends = EndStates::factory();
                    for resolved in geometry.arms.iter().filter(|arm| arm.cut_at_distal_end) {
                        if !part
                            .covered_arms
                            .iter()
                            .any(|arm| arm.run_id == resolved.run_id)
                        {
                            continue;
                        }
                        let Some(idx) = edges
                            .iter()
                            .position(|edge| edge.edge_id == resolved.run_id)
                        else {
                            continue;
                        };
                        let edge = &edges[idx];
                        let direction = if resolved.at_start { 1.0 } else { -1.0 };
                        let dot = direction
                            * ((edge.end.x - edge.start.x) as f64 * axis_x
                                + (edge.end.y - edge.start.y) as f64 * axis_y);
                        if dot.abs() > 1.0 {
                            // A distal cut belongs only to this covered axial arm.
                            // A perpendicular arm can trim another catalog part,
                            // but cannot remove this part's end profile.
                            let left = dot < 0.0;
                            let plane = if left { 0 } else { part.nominal_length_centimm };
                            let causes = end_sources(&resolved.cut_source_ids);
                            for cause in causes.iter().filter(|source| {
                                source.starts_with("wall:")
                                    || source.starts_with("opening:")
                                    || source.starts_with("beam:")
                            }) {
                                part_ends
                                    .record_cut(left, plane, CutSource::from_obstacle(cause))
                                    .expect("node arm causes share the same distal plane");
                            }
                            if causes.is_empty() {
                                part_ends
                                    .record_cut(left, plane, CutSource::Stock)
                                    .expect("node arm cut has one distal plane");
                            }
                        }
                    }
                    let mut part_arms = Vec::new();
                    for arm in &part.covered_arms {
                        let Some(idx) = edges.iter().position(|e| e.edge_id == arm.run_id) else {
                            continue;
                        };
                        part_arms.push(BlockArm {
                            wall_id: edges[idx].wall_id.clone(),
                            edge_id: arm.run_id.clone(),
                            start: point_at(&edges[idx], arm.interval.start, lengths[idx]),
                            end: point_at(&edges[idx], arm.interval.end, lengths[idx]),
                            length_centimm: arm.interval.end - arm.interval.start,
                        });
                    }
                    let mut sources: Vec<String> = part
                        .source_ids
                        .iter()
                        .map(|id| {
                            if id.starts_with("beam:")
                                || id.starts_with("opening:")
                                || id.starts_with("wall-boundary:")
                            {
                                id.clone()
                            } else {
                                format!("wall:{id}")
                            }
                        })
                        .collect();
                    sources.extend(geometry.source_ids.iter().cloned());
                    // Manufacturing cuts belong to the entire incident node,
                    // including the perpendicular wall that creates the cut.
                    for &(edge_index, _, _) in entries {
                        if let Some(ids) = source_map.get(&edges[edge_index].edge_id) {
                            sources.extend(ids.iter().cloned());
                        }
                    }
                    sources.sort();
                    sources.dedup();
                    let cuts = part
                        .cuts
                        .iter()
                        .map(|c| {
                            format!(
                                "{:?}:x{}:y{}:{}",
                                c.cut.product,
                                c.cut.x,
                                c.cut.y,
                                c.source_run_ids.join(",")
                            )
                        })
                        .chain(geometry.cuts.iter().cloned())
                        .collect();
                    node_blocks.push(Block {
                        id: format!(
                            "c{}:node:{}:{}:{kind}:part{part_index}",
                            course.index, point.x, point.y
                        ),
                        wall_id: part_arms
                            .first()
                            .map(|a| a.wall_id.clone())
                            .unwrap_or_default(),
                        edge_id: part_arms
                            .first()
                            .map(|a| a.edge_id.clone())
                            .unwrap_or_default(),
                        course_index: course.index,
                        z_centimm: course.z,
                        start: part.world_origin,
                        end: part.world_origin,
                        length_centimm: part.nominal_length_centimm,
                        kind: format!("node_{kind}"),
                        product_key: Some(format!("{:?}", part.product)),
                        catalog_status: format!("{:?}", part.catalog_status),
                        rotation_deg: part.world_rotation_deg,
                        local_origin: Some(part.local_origin),
                        local_rotation_deg: Some(part.local_rotation_deg),
                        is_bridge: false,
                        ends: part_ends,
                        cuts,
                        source_ids: sources,
                        arms: part_arms,
                        catalog_nominal_centimm: Some(part.nominal_length_centimm),
                        components: Vec::new(),
                        rectangular_cuts: Vec::new(),
                    });
                }
            } else {
                node_blocks.push(Block {
                    id: format!("c{}:node:{}:{}:{kind}", course.index, point.x, point.y),
                    wall_id: first.wall_id.clone(),
                    edge_id: first.edge_id.clone(),
                    course_index: course.index,
                    z_centimm: course.z,
                    start: *point,
                    end: *point,
                    length_centimm: geometry
                        .arms
                        .iter()
                        .map(|a| a.nominal_length_centimm)
                        .max()
                        .unwrap_or(0),
                    kind: format!("node_{kind}"),
                    product_key: None,
                    catalog_status: "unverified".into(),
                    rotation_deg: choice.rotation_deg,
                    local_origin: None,
                    local_rotation_deg: None,
                    is_bridge: false,
                    ends: EndStates::factory_cuts(
                        hide_left,
                        hide_right,
                        geometry
                            .arms
                            .iter()
                            .map(|a| a.nominal_length_centimm)
                            .max()
                            .unwrap_or(0),
                        &end_sources(&geometry.source_ids),
                    ),
                    cuts: geometry.cuts.clone(),
                    source_ids: geometry.source_ids.clone(),
                    arms: node_arms,
                    catalog_nominal_centimm: None,
                    components: Vec::new(),
                    rectangular_cuts: Vec::new(),
                });
            }
        }
    }
    for (i, edge) in edges.iter().enumerate() {
        if lengths[i] > 64_000
            || arms[i].0 == 0
            || arms[i].1 == 0
            || arms[i].0 + arms[i].1 <= lengths[i]
        {
            continue;
        }
        // As in paired_tilable_between, shared stock resolves overlapping
        // reservations only. Touching parts retain their selected joint.
        let candidates: Vec<_> = node_blocks
            .iter()
            .enumerate()
            .filter(|(_, part)| part.arms.iter().any(|a| a.edge_id == edge.edge_id))
            .map(|(index, _)| index)
            .collect();
        let combined = candidates.iter().enumerate().find_map(|(n, &a)| {
            candidates[n + 1..].iter().find_map(|&b| {
                crate::node_compound::compose(
                    &node_blocks[a],
                    &node_blocks[b],
                    edge.start,
                    edge.end,
                    64_000,
                )
                .map(|part| (a, b, part))
            })
        });
        if let Some((a, b, part)) = combined {
            node_blocks.remove(b);
            node_blocks.remove(a);
            node_blocks.push(part);
            // Shared stock covers this run exactly once, independently of
            // the two nominal node-arm reservations used during selection.
            arms[i] = (lengths[i], 0);
        }
    }

    CourseStock {
        edges,
        lengths,
        arms,
        source_map,
        node_blocks,
    }
}

pub(super) fn assemble_course(
    course: &crate::domain::Course,
    topology: &Topology,
    constraints: &Constraints,
    profile: &Profile,
    selected_nodes: &SelectedNodes,
    blocks: &mut Vec<Block>,
    errors: &mut Vec<Diagnostic>,
) -> Result<(), Vec<Diagnostic>> {
    let CourseStock {
        edges,
        lengths,
        arms,
        source_map,
        node_blocks,
    } = reserve_nodes(course, profile, selected_nodes, errors);
    let first_block = blocks.len();
    for (i, edge) in edges.iter().enumerate() {
        let length = lengths[i];
        if length == 0 {
            continue;
        }
        let (start_arm, end_arm) = arms[i];
        if start_arm + end_arm > length {
            errors.push(diagnostic(
                DiagnosticCode::NodeCollision,
                "Фиксированные узлы перекрываются",
                Some(edge),
                Some(course.index),
            ));
            continue;
        }
        let mut voids = Vec::new();
        for mask in constraints
            .masks
            .iter()
            .filter(|m| m.course_index == course.index && m.run_id == edge.edge_id)
        {
            let span = Span {
                start: mask.interval.start,
                end: mask.interval.end,
            };
            if span.start < 0 || span.end > length || span.len() <= 0 {
                errors.push(diagnostic(
                    DiagnosticCode::InvalidMask,
                    format!(
                        "Маска {} [{}, {}) выходит за run {} [0, {})",
                        mask_source(&mask.source),
                        span.start,
                        span.end,
                        edge.edge_id,
                        length
                    ),
                    Some(edge),
                    Some(course.index),
                ));
                continue;
            }
            match mask.coverage {
                MaskCoverage::FullSectionVoid => voids.push(span),
                MaskCoverage::PartialDepth => {
                    if constraints.evidence.is_empty() {
                        errors.push(diagnostic(DiagnosticCode::UnsupportedGeometry,
                                format!("Частичное 3D-пересечение {} на run {} [{}, {}) без точной геометрии",
                                    mask_source(&mask.source),edge.edge_id,span.start,span.end),
                                Some(edge),Some(course.index)));
                    }
                }
            }
        }
        voids.sort_by_key(|v| (v.start, v.end));
        let mut solid = vec![Span {
            start: 0,
            end: length,
        }];
        for v in &voids {
            solid = subtract(solid, *v);
        }
        let mut expected_solid = solid.clone();
        let mut placed = Vec::new();
        for group in lintel_groups(constraints, &edge.edge_id, course.index) {
            if constraints.console_axes.contains_key(&group[0].opening_id) {
                continue;
            }
            if group
                .iter()
                .all(|candidate| constraints.opening_axis(&candidate.opening_id).is_some())
            {
                errors.push(diagnostic(
                    DiagnosticCode::InvalidSupport,
                    "Не найдено склеиваемых деталей с достаточным опиранием",
                    Some(edge),
                    Some(course.index),
                ));
                continue;
            }
            let first = group[0];
            let last = group[group.len() - 1];
            let Some(left) = first.left_support else {
                errors.push(diagnostic(
                    DiagnosticCode::InvalidSupport,
                    "Нет левой опоры перемычки",
                    Some(edge),
                    Some(course.index),
                ));
                continue;
            };
            let Some(right) = last.right_support else {
                errors.push(diagnostic(
                    DiagnosticCode::InvalidSupport,
                    "Нет правой опоры перемычки",
                    Some(edge),
                    Some(course.index),
                ));
                continue;
            };
            let minimum_support = (profile.lintel_support_mm.max(150.0) * 100.0).round() as i64;
            let bridge = Span {
                start: left.start.min(first.span.start - minimum_support),
                end: right.end.max(last.span.end + minimum_support),
            };
            if left.end != first.span.start
                || right.start != last.span.end
                || bridge.start < start_arm
                || bridge.end > length - end_arm
                || bridge.len() <= 0
                || voids.iter().any(|v| v.intersects(bridge))
            {
                errors.push(diagnostic(
                    DiagnosticCode::InvalidSupport,
                    "Опоры перемычки должны быть сплошными и вне фиксированных узлов",
                    Some(edge),
                    Some(course.index),
                ));
                continue;
            }
            let maximum = profile
                .bridge_nominal_lengths_centimm
                .iter()
                .copied()
                .max()
                .unwrap_or(0);
            let Some(segments) = (maximum > 0)
                .then(|| lintel_segments(&group, bridge, maximum, blocks, edge, course.index))
                .flatten()
            else {
                errors.push(diagnostic(
                    DiagnosticCode::InvalidSupport,
                    "Нет допустимых стыков на простенках в пределах максимальной длины перемычки",
                    Some(edge),
                    Some(course.index),
                ));
                continue;
            };
            if !solid
                .iter()
                .any(|s| s.start <= bridge.start && s.end >= bridge.end)
            {
                errors.push(diagnostic(
                    DiagnosticCode::InvalidSupport,
                    "Перемычка пересекает уже занятый участок",
                    Some(edge),
                    Some(course.index),
                ));
                continue;
            }
            match classify_candidate(topology, constraints, course, edge, bridge, profile) {
                Ok(Exclusion::None) => {}
                Ok(Exclusion::Partial { .. }) => {}
                Ok(Exclusion::FullVoid { source_ids }) => {
                    errors.push(diagnostic(
                        DiagnosticCode::InvalidSupport,
                        format!("Перемычка пересекает 3D-пустоту {:?}", source_ids),
                        Some(edge),
                        Some(course.index),
                    ));
                    continue;
                }
                Err(error) => {
                    errors.push(*error);
                    continue;
                }
            }
            solid = subtract(solid, bridge);
            placed.push(bridge);
            for bridge in segments {
                let nominal = profile
                    .bridge_nominal_lengths_centimm
                    .iter()
                    .copied()
                    .filter(|v| *v >= bridge.len())
                    .min()
                    .unwrap_or(maximum);
                let cuts = if nominal > bridge.len() {
                    vec!["right".into()]
                } else {
                    Vec::new()
                };
                let mut item = block(
                    edge,
                    (course.index, course.z),
                    bridge,
                    length,
                    "bridge",
                    cuts,
                    group.iter().map(|v| v.opening_id.clone()).collect(),
                );
                item.catalog_nominal_centimm = Some(nominal);
                blocks.push(item);
            }
        }
        for node_span in [
            Span {
                start: 0,
                end: start_arm,
            },
            Span {
                start: length - end_arm,
                end: length,
            },
        ] {
            if node_span.len() == 0 {
                continue;
            }
            if let Some(mask) = constraints.masks.iter().find(|m| {
                m.course_index == course.index
                    && m.run_id == edge.edge_id
                    && m.coverage == MaskCoverage::FullSectionVoid
                    && node_span.intersects(Span {
                        start: m.interval.start,
                        end: m.interval.end,
                    })
            }) {
                errors.push(diagnostic(
                    DiagnosticCode::InvalidMask,
                    format!(
                        "Маска {} [{}, {}) пересекает фиксированный узел у {} на run {} [{}, {})",
                        mask_source(&mask.source),
                        mask.interval.start,
                        mask.interval.end,
                        if node_span.start == 0 {
                            format!("({},{})", edge.start.x, edge.start.y)
                        } else {
                            format!("({},{})", edge.end.x, edge.end.y)
                        },
                        edge.edge_id,
                        node_span.start,
                        node_span.end
                    ),
                    Some(edge),
                    Some(course.index),
                ));
                continue;
            }
            placed.push(node_span);
        }
        for span in solid {
            let run = Span {
                start: span.start.max(start_arm),
                end: span.end.min(length - end_arm),
            };
            if run.len() <= 0 {
                continue;
            }
            let phase = selected_nodes
                .get(&(course.index, edge.start))
                .or_else(|| selected_nodes.get(&(course.index, edge.end)))
                .map(|n| n.phase)
                .unwrap_or(0);
            let run_geometry = course.runs.iter().find(|item| item.id == edge.edge_id);
            let residue =
                run_geometry.and_then(|item| ordinary_residue(item, course.index, profile));
            let roof_start = run_geometry.is_some_and(|geometry| {
                roof_clips_end(
                    topology,
                    course,
                    geometry,
                    point_at(edge, run.start, length),
                    profile,
                )
            });
            let roof_end = run_geometry.is_some_and(|geometry| {
                roof_clips_end(
                    topology,
                    course,
                    geometry,
                    point_at(edge, run.end, length),
                    profile,
                )
            });
            let Some(pieces) = choose_pieces_with_roof_ends(
                run.start, run.end, profile, phase, residue, roof_start, roof_end,
            ) else {
                let loose = choose_pieces(run.len(), profile, phase);
                let conflicting_joint = residue.and_then(|value| {
                    loose
                        .as_ref()
                        .and_then(|parts| first_offgrid_joint(run.start, parts, value))
                });
                let code = if residue.is_some() && loose.is_some() {
                    DiagnosticCode::WorldGridIncompatible
                } else {
                    DiagnosticCode::SearchExhausted
                };
                errors.push(diagnostic(
                        code,
                        format!(
                            "Нет раскладки ordinary с двумя краевыми компенсаторами для run {} [{}, {}), мировой residue {:?}, пример недопустимого руста {:?}",
                            edge.edge_id, run.start, run.end, residue, conflicting_joint
                        ),
                        Some(edge),
                        Some(course.index),
                    ));
                continue;
            };
            let mut cursor = run.start;
            let piece_count = pieces.len();
            for (piece_index, (piece, is_cut)) in pieces.into_iter().enumerate() {
                let current = Span {
                    start: cursor,
                    end: cursor + piece,
                };
                if piece < 2_000
                    && ((roof_start && piece_index == 0)
                        || (roof_end && piece_index + 1 == piece_count))
                {
                    expected_solid = subtract(expected_solid, current);
                    cursor += piece;
                    continue;
                }
                let mut volume_sources = Vec::new();
                match classify_candidate(topology, constraints, course, edge, current, profile) {
                    Ok(Exclusion::None) => {}
                    Ok(Exclusion::Partial { source_ids }) => volume_sources = source_ids,
                    Ok(Exclusion::FullVoid { .. }) => {
                        // Точная объёмная проверка доказала, что материал
                        // полностью занят препятствием. Он исключается и
                        // из эталона покрытия, а не становится пустой деталью.
                        expected_solid = subtract(expected_solid, current);
                        cursor += piece;
                        continue;
                    }
                    Err(error) => {
                        errors.push(*error);
                        cursor += piece;
                        continue;
                    }
                }
                let cuts = if is_cut {
                    vec![if piece_index == 0 && piece_count > 1 {
                        "left".to_string()
                    } else {
                        "right".to_string()
                    }]
                } else {
                    Vec::new()
                };
                let mut item = block(
                    edge,
                    (course.index, course.z),
                    current,
                    length,
                    "ordinary",
                    cuts,
                    Vec::new(),
                );
                for source in volume_sources {
                    if let Some(id) = source.strip_prefix("opening:") {
                        item.cuts.push(format!("opening_volume:{id}"));
                        item.source_ids.push(source);
                    } else if let Some(id) = source.strip_prefix("beam:") {
                        item.cuts.push(format!("beam_volume:{id}"));
                        item.source_ids.push(source);
                    }
                }
                if profile.world_joint_policy.as_deref() == Some("affine_checkerboard_v1")
                    && matches!(item.rotation_deg, 0 | 90 | 180 | 270)
                {
                    let factory = |point: Point| {
                        (i128::from(point.x) + i128::from(point.y)).rem_euclid(32_000) == 0
                    };
                    item.ends = EndStates::stock(
                        factory(item.start),
                        factory(item.end),
                        item.length_centimm,
                    );
                }
                // Даже каталожный блок у точной грани проёма имеет
                // спиленные шипы: наличие продольной подрезки не требуется.
                for mask in constraints
                    .masks
                    .iter()
                    .filter(|m| m.course_index == course.index && m.run_id == edge.edge_id)
                {
                    if current.start == mask.interval.end {
                        item.ends.record_cut(true, 0, CutSource::from_obstacle(&mask_source(&mask.source)))
                                .map_err(|e| vec![diagnostic(DiagnosticCode::UnsupportedGeometry,
                                    format!("Деталь {}: записанная плоскость торца {} отличается от новой {} (0,01 мм)", item.id, e.recorded_centimm, e.requested_centimm),
                                    Some(edge), Some(course.index))])?;
                        item.source_ids.push(mask_source(&mask.source));
                    }
                    if current.end == mask.interval.start {
                        item.ends.record_cut(false, item.length_centimm, CutSource::from_obstacle(&mask_source(&mask.source)))
                                .map_err(|e| vec![diagnostic(DiagnosticCode::UnsupportedGeometry,
                                    format!("Деталь {}: записанная плоскость торца {} отличается от новой {} (0,01 мм)", item.id, e.recorded_centimm, e.requested_centimm),
                                    Some(edge), Some(course.index))])?;
                        item.source_ids.push(mask_source(&mask.source));
                    }
                }
                if profile.world_joint_policy.is_none() {
                    item.catalog_status = "length_only_grid_unverified".into();
                }
                item.catalog_nominal_centimm = if piece > profile.ordinary_length_centimm
                    && profile.maximum_special_blank_centimm.is_some()
                {
                    item.kind = "special_ordinary".into();
                    item.catalog_status = "special_product_required".into();
                    item.product_key = Some(format!("SpecialP{}", piece as f64 / 100.0));
                    Some(piece)
                } else if is_cut {
                    let selected = profile
                        .ordinary_nominal_lengths_centimm
                        .iter()
                        .copied()
                        .filter(|v| *v >= piece)
                        .min();
                    selected.or_else(|| {
                        profile
                            .ordinary_nominal_lengths_centimm
                            .iter()
                            .copied()
                            .max()
                    })
                } else {
                    Some(piece)
                };
                blocks.push(item);
                placed.push(current);
                cursor += piece;
            }
        }
        placed.sort_by_key(|v| (v.start, v.end));
        let mut merged = Vec::<Span>::new();
        for span in placed {
            if let Some(last) = merged.last_mut() {
                if last.end == span.start {
                    last.end = span.end;
                    continue;
                }
            }
            merged.push(span);
        }
        if merged != expected_solid {
            errors.push(diagnostic(
                DiagnosticCode::UncoveredSolid,
                "Блоки не дают однократного полного покрытия solid",
                Some(edge),
                Some(course.index),
            ));
        }
    }
    blocks.extend(node_blocks);
    for item in &mut blocks[first_block..] {
        if let Some(ids) = source_map.get(&item.edge_id) {
            item.source_ids.extend(ids.iter().cloned());
        }
        for arm in &item.arms {
            if let Some(ids) = source_map.get(&arm.edge_id) {
                item.source_ids.extend(ids.iter().cloned());
            }
        }
        item.source_ids.sort();
        item.source_ids.dedup();
        if !item.arms.is_empty() {
            for source in &item.source_ids {
                if let Some(id) = source.strip_prefix("beam:") {
                    let cut = format!("beam_volume:{id}");
                    if !item.cuts.contains(&cut) {
                        item.cuts.push(cut);
                    }
                }
            }
        }
    }
    Ok(())
}
