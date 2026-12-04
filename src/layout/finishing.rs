//! Finish stock against obstacles. Nominal geometry and common opening reveals
//! share one index, built on actual block elevations (including subassemblies).
use super::{subtract, Block, CutSource, Point, Profile, Span, LINTEL_REVIEW_PLACEHOLDER};
use crate::api::{ApiFailure, Beam, LayoutRequest, Volume};
use crate::domain::NormalizedWall;
use std::collections::{BTreeMap, HashMap};

struct Slab<'a> {
    beams: Vec<&'a Beam>,
    openings: Vec<(usize, &'a Volume)>,
    walls: Vec<&'a Volume>,
}

impl<'a> Slab<'a> {
    fn new(request: &'a LayoutRequest, z: i64, height: i64) -> Self {
        let bottom = z as f64 / 100.;
        let top = bottom + height as f64 / 100.;
        let active = |v: &Volume| {
            top > v.start_bottom_zmm.min(v.end_bottom_zmm)
                && bottom < v.start_top_zmm.max(v.end_top_zmm)
        };
        Self {
            beams: request
                .beams
                .iter()
                .filter(|b| {
                    if crate::effective_geometry::inclined_beam(b) {
                        return false;
                    }
                    let far = if (b.end_zmm - b.start_zmm).abs() > 1e-7 {
                        b.end_zmm
                    } else {
                        b.start_zmm + b.geometry.height_mm * b.geometry.height_direction_z
                    };
                    top > b.start_zmm.min(far) && bottom < b.start_zmm.max(far)
                })
                .collect(),
            openings: request
                .opening_volumes
                .iter()
                .enumerate()
                .filter(|(_, o)| active(o) && crate::effective_geometry::is_fb_opening(o))
                .collect(),
            walls: request.wall_volumes.iter().filter(|w| active(w)).collect(),
        }
    }
}

struct FinishIndex<'a> {
    slabs: BTreeMap<i64, Slab<'a>>,
    widths: HashMap<&'a str, (usize, f64)>,
    walls: &'a [NormalizedWall],
}

/// Public boundary for supplied stock. Bound recursive nesting before Clone.
pub fn finalize_parts(
    request: &LayoutRequest,
    profile: &Profile,
    blocks: &[Block],
) -> Result<Vec<Block>, ApiFailure> {
    let walls = crate::topology::normalize_building(request.raw_building())
        .map_err(|message| ApiFailure::new("INVALID_WALL_PROFILE", message, None))?
        .walls;
    finish_stock(request, profile, blocks, &walls)
}

pub(crate) fn finish_stock(
    request: &LayoutRequest,
    profile: &Profile,
    blocks: &[Block],
    walls: &[NormalizedWall],
) -> Result<Vec<Block>, ApiFailure> {
    let mut index = FinishIndex {
        slabs: BTreeMap::new(),
        walls,
        widths: request
            .wall_volumes
            .iter()
            .enumerate()
            .map(|(i, w)| (w.guid.as_str(), (i, w.thickness_mm)))
            .collect(),
    };
    let mut pending: Vec<_> = blocks.iter().map(|b| (b, 0)).collect();
    while let Some((part, depth)) = pending.pop() {
        if depth > 16 {
            return Err(ApiFailure::new(
                "GEOMETRY_LIMIT",
                "Превышена глубина вложенности сборки",
                Some(part.id.clone()),
            ));
        }
        index
            .slabs
            .entry(part.z_centimm)
            .or_insert_with(|| Slab::new(request, part.z_centimm, profile.index_centimm));
        pending.extend(part.components.iter().map(|child| (child, depth + 1)));
    }
    let nominal = finalize_parts_inner(&index, profile, blocks, &[])?;
    let reveals = finished_opening_reveals(&index, profile, &nominal);
    if reveals.is_empty() {
        return Ok(nominal);
    }
    // A reveal can only move a saw-cut end on a shorter part. Carry all
    // other finished stock forward, including its original machining facts.
    let longest = reveals.iter().map(|r| r.2).max().unwrap_or(0);
    let mut finished = Vec::with_capacity(nominal.len());
    for part in nominal {
        if part.components.is_empty()
            && (part.length_centimm >= longest
                || (part.natural_end_left() && part.natural_end_right()))
        {
            finished.push(part);
        } else {
            finished.extend(finalize_parts_inner(
                &index,
                profile,
                std::slice::from_ref(&part),
                &reveals,
            )?);
        }
    }
    Ok(finished)
}

/// Натуральные скрытые торцы задают общую готовую плоскость обсады.
/// Длина опорной детали позволяет подгонять только более короткие фрагменты.
fn finished_opening_reveals(
    index: &FinishIndex,
    profile: &Profile,
    blocks: &[Block],
) -> Vec<(usize, bool, i64)> {
    let mut reveals: Vec<(usize, bool, i64)> = Vec::new();
    let mut pending: Vec<_> = blocks.iter().collect();
    while let Some(part) = pending.pop() {
        pending.extend(part.components.iter());
        let bottom = part.z_centimm as f64 / 100.0;
        let top = bottom + profile.index_centimm as f64 / 100.0;
        let angle = f64::from(part.rotation_deg).to_radians();
        for &(index, opening) in &index.slabs[&part.z_centimm].openings {
            if !matches!(opening.opening_type.as_str(), "OPENING" | "WINDOW" | "DOOR")
                || top <= opening.start_bottom_zmm.min(opening.end_bottom_zmm) + 1e-7
                || bottom >= opening.start_top_zmm.max(opening.end_top_zmm) - 1e-7
            {
                continue;
            }
            let dx = opening.end_xmm - opening.start_xmm;
            let dy = opening.end_ymm - opening.start_ymm;
            if (dx * angle.sin() - dy * angle.cos()).abs() > 0.02 {
                continue;
            }
            for (is_start, x, y) in [
                (true, opening.start_xmm, opening.start_ymm),
                (false, opening.end_xmm, opening.end_ymm),
            ] {
                let matches = [
                    (part.start, part.natural_end_left(), part.hide_spikes_left()),
                    (part.end, part.natural_end_right(), part.hide_spikes_right()),
                ]
                .iter()
                .any(|(point, natural, hidden)| {
                    *natural
                        && *hidden
                        && (point.x as f64 / 100.0 - x).abs() < 0.02
                        && (point.y as f64 / 100.0 - y).abs() < 0.02
                });
                if !matches {
                    continue;
                }
                if let Some((_, _, size)) = reveals
                    .iter_mut()
                    .find(|(i, side, _)| *i == index && *side == is_start)
                {
                    *size = (*size).max(part.length_centimm);
                } else {
                    reveals.push((index, is_start, part.length_centimm));
                }
            }
        }
    }
    reveals
}

fn finalize_parts_inner(
    index: &FinishIndex,
    profile: &Profile,
    blocks: &[Block],
    reveals: &[(usize, bool, i64)],
) -> Result<Vec<Block>, crate::api::ApiFailure> {
    let mut result = Vec::with_capacity(blocks.len());
    for original in blocks {
        if (!original.natural_end_left() && !original.hide_spikes_left())
            || (!original.natural_end_right() && !original.hide_spikes_right())
        {
            return Err(crate::api::ApiFailure::new(
                "INVALID_END_STATE",
                "Искусственный торец не может иметь шипы",
                Some(original.id.clone()),
            ));
        }
        if original.length_centimm <= 0 {
            continue;
        }
        // A diagnostic placement explicitly records absent material. Cutting it
        // away again would silently lose the upper row requested by the user.
        if original.is_bridge
            && original
                .catalog_status
                .starts_with(LINTEL_REVIEW_PLACEHOLDER)
        {
            result.push(original.clone());
            continue;
        }
        let angle = f64::from(original.rotation_deg).to_radians();
        let (ux, uy) = (angle.cos(), angle.sin());
        let origin = (
            original.start.x as f64 / 100.0,
            original.start.y as f64 / 100.0,
        );
        let length = original.length_centimm as f64 / 100.0;
        let owns_wall = |id: &str| {
            original
                .wall_id
                .strip_prefix("wall:")
                .unwrap_or(&original.wall_id)
                == id
                || original
                    .source_ids
                    .iter()
                    .any(|source| source.strip_prefix("wall:").unwrap_or(source) == id)
                || original
                    .arms
                    .iter()
                    .any(|arm| arm.wall_id.strip_prefix("wall:").unwrap_or(&arm.wall_id) == id)
        };
        let slab = &index.slabs[&original.z_centimm];
        let width = std::iter::once(&original.wall_id)
            .chain(&original.source_ids)
            .chain(original.arms.iter().map(|arm| &arm.wall_id))
            .filter_map(|id| index.widths.get(id.strip_prefix("wall:").unwrap_or(id)))
            .min_by_key(|(order, _)| order)
            .map_or(193.0, |(_, w)| *w);
        let project = |x: f64, y: f64| {
            let (x, y) = (x - origin.0, y - origin.1);
            (x * ux + y * uy, -x * uy + y * ux)
        };
        let bottom = original.z_centimm as f64 / 100.0;
        let top = bottom + profile.index_centimm as f64 / 100.0;
        let mut exclusions = Vec::<(i64, i64, String)>::new();
        let mut pockets = Vec::new();
        let [leading, trailing] = crate::node_shapes::corner_extensions(original);
        for beam in &slab.beams {
            let (dx, dy) = (beam.end_xmm - beam.start_xmm, beam.end_ymm - beam.start_ymm);
            let column = dx.hypot(dy) <= 1e-7 && (beam.end_zmm - beam.start_zmm).abs() > 1e-7;
            let other_z = if column {
                beam.end_zmm
            } else {
                beam.start_zmm + beam.geometry.height_mm * beam.geometry.height_direction_z
            };
            if top <= beam.start_zmm.min(other_z) + 1e-7
                || bottom >= beam.start_zmm.max(other_z) - 1e-7
            {
                continue;
            }
            let (a, av) = project(beam.start_xmm, beam.start_ymm);
            let (end_x, end_y) = if column {
                (
                    beam.start_xmm + beam.geometry.height_direction_x * beam.geometry.height_mm,
                    beam.start_ymm + beam.geometry.height_direction_y * beam.geometry.height_mm,
                )
            } else {
                (beam.end_xmm, beam.end_ymm)
            };
            let beam_length = (end_x - beam.start_xmm).hypot(end_y - beam.start_ymm);
            if beam_length <= 1e-7 {
                continue;
            }
            let (b, bv) = project(end_x, end_y);
            let axial = (b - a) / beam_length;
            let across = (bv - av) / beam_length;
            let half = beam.geometry.width_mm / 2.0;
            let pocket = if column {
                None
            } else {
                crate::rectangular_cut::BlindBeamEnd::project((a, av), (b, bv), width / 2.0)
            };
            if let Some(end) = pocket {
                let centimm = |v| crate::precision::centimm(v) as i64;
                let start_x = centimm(a - half).max(-leading);
                let end_x = centimm(a + half).min(original.length_centimm + trailing);
                let bottom_z = centimm(beam.start_zmm.min(other_z) - bottom).max(0);
                let top_z =
                    centimm(beam.start_zmm.max(other_z) - bottom).min(profile.index_centimm);
                let depth = centimm(end.depth);
                if start_x < end_x && bottom_z < top_z && depth > 0 {
                    pockets.push(crate::rectangular_cut::RectangularCut {
                        side: end.side,
                        offset_centimm: start_x,
                        width_centimm: end_x - start_x,
                        bottom_centimm: bottom_z,
                        height_centimm: top_z - bottom_z,
                        depth_centimm: depth,
                        source_beam_id: beam.guid.clone(),
                    });
                }
                continue;
            }
            let corners = [
                (a - across * half, av + axial * half),
                (a + across * half, av - axial * half),
                (b - across * half, bv + axial * half),
                (b + across * half, bv - axial * half),
            ];
            // SAT: касание прямоугольников не удаляет материал соседней детали.
            let intersects = [(1.0, 0.0), (0.0, 1.0), (axial, across), (-across, axial)]
                .into_iter()
                .all(|(x, y)| {
                    let beam_min = corners
                        .iter()
                        .map(|p| p.0 * x + p.1 * y)
                        .fold(f64::INFINITY, f64::min);
                    let beam_max = corners
                        .iter()
                        .map(|p| p.0 * x + p.1 * y)
                        .fold(f64::NEG_INFINITY, f64::max);
                    let block_min = (length * x).min(0.0) - width / 2.0 * y.abs();
                    let block_max = (length * x).max(0.0) + width / 2.0 * y.abs();
                    if y.abs() < 1e-7 && (x.abs() - 1.0).abs() < 1e-7 {
                        beam_max >= block_min - 1e-7 && block_max >= beam_min - 1e-7
                    } else {
                        beam_max > block_min + 1e-7 && block_max > beam_min + 1e-7
                    }
                });
            if !intersects {
                continue;
            }
            let (mut low, mut high) = if !column && across.abs() > axial.abs() {
                let center = a - av * (b - a) / (bv - av);
                (center - half, center + half)
            } else {
                (
                    corners.iter().map(|p| p.0).fold(f64::INFINITY, f64::min),
                    corners
                        .iter()
                        .map(|p| p.0)
                        .fold(f64::NEG_INFINITY, f64::max),
                )
            };
            if !column
                && profile.world_joint_policy.as_deref() == Some("affine_checkerboard_v1")
                && matches!(original.rotation_deg, 0 | 90 | 180 | 270)
                && across.abs() < 1e-7
                && av.abs() < 1e-7
                && bv.abs() < 1e-7
            {
                let sign = if ux + uy >= 0.0 { 1.0 } else { -1.0 };
                let residue = -(origin.0 + origin.1) * 100.0 * sign;
                let normalized = crate::constraints::nominal_axis_bounds(
                    (low * 100.0, high * 100.0),
                    (a.min(b) * 100.0, a.max(b) * 100.0),
                    residue,
                );
                low = normalized.0 / 100.0;
                high = normalized.1 / 100.0;
            }
            exclusions.push((
                (low * 100.0).round() as i64,
                (high * 100.0).round() as i64,
                format!("beam:{}", beam.guid),
            ));
        }
        for &(opening_index, opening) in &slab.openings {
            let (a, av) = project(opening.start_xmm, opening.start_ymm);
            let (b, bv) = project(opening.end_xmm, opening.end_ymm);
            let Some((mut low, mut high)) = crate::effective_geometry::opening_course_interval(
                opening,
                (a, av),
                (b, bv),
                width / 2.0,
                [bottom, top],
            ) else {
                continue;
            };
            for &(index, is_start, reference_length) in reveals {
                if index != opening_index || original.length_centimm >= reference_length {
                    continue;
                }
                let boundary = ((if is_start { a } else { b }) * 100.0).round() as i64;
                if !original.natural_end_right()
                    && boundary == original.length_centimm
                    && boundary == low
                {
                    low -= 500;
                }
                if !original.natural_end_left() && boundary == 0 && boundary == high {
                    high += 500;
                }
            }
            exclusions.push((low, high, format!("opening:{}", opening.guid)));
        }
        let mut spans = vec![Span {
            start: 0,
            end: original.length_centimm,
        }];
        let mut wall_boundaries = Vec::new();
        if original.kind.starts_with("node_") {
            let axial_walls: Vec<_> = index
                .walls
                .iter()
                .filter(|wall| owns_wall(&wall.id))
                .filter(|wall| {
                    let (_, av) = project(wall.start.x as f64 / 100.0, wall.start.y as f64 / 100.0);
                    let (_, bv) = project(wall.end.x as f64 / 100.0, wall.end.y as f64 / 100.0);
                    (bv - av).abs() < 0.02
                })
                .collect();
            if !axial_walls.is_empty() {
                let mut allowed: Vec<_> = axial_walls
                    .into_iter()
                    .filter_map(|wall| {
                        crate::topology::wall_course_axis(wall, original.z_centimm)
                            .map(|axis| (wall, axis))
                    })
                    .map(|(wall, (a, b))| {
                        let a = project(a.x as f64 / 100.0, a.y as f64 / 100.0).0;
                        let b = project(b.x as f64 / 100.0, b.y as f64 / 100.0).0;
                        let start = (a.min(b) * 100.0).round() as i64;
                        let end = (a.max(b) * 100.0).round() as i64;
                        wall_boundaries.push((start, end, wall.id.clone()));
                        Span {
                            start: start.max(0),
                            end: end.min(original.length_centimm),
                        }
                    })
                    .filter(|span| span.len() > 0)
                    .collect();
                allowed.sort_by_key(|span| span.start);
                spans.clear();
                for span in allowed {
                    if let Some(last) = spans.last_mut().filter(|last| last.end >= span.start) {
                        last.end = last.end.max(span.end);
                    } else {
                        spans.push(span);
                    }
                }
            }
        }
        for &(start, end, _) in &exclusions {
            spans = subtract(spans, Span { start, end });
        }
        for span in spans {
            if span.len() <= 0 {
                continue;
            }
            let mut part = original.clone();
            let split = span.start != 0 || span.end != original.length_centimm;
            if split {
                crate::node_shapes::relocate_node_cuts(&mut part, span.start, span.end)?;
                part.id = format!("{}:part:{}-{}", original.id, span.start, span.end);
            }
            part.start = Point {
                x: original.start.x + (span.start as f64 * ux).round() as i64,
                y: original.start.y + (span.start as f64 * uy).round() as i64,
            };
            part.end = Point {
                x: original.start.x + (span.end as f64 * ux).round() as i64,
                y: original.start.y + (span.end as f64 * uy).round() as i64,
            };
            part.length_centimm = span.len();
            part.arms = original
                .arms
                .iter()
                .filter_map(|arm| {
                    let a =
                        project(arm.start.x as f64 / 100.0, arm.start.y as f64 / 100.0).0 * 100.0;
                    let b = project(arm.end.x as f64 / 100.0, arm.end.y as f64 / 100.0).0 * 100.0;
                    let (from, to) = if (b - a).abs() < 1e-7 {
                        if a < span.start as f64 - 1e-7 || a > span.end as f64 + 1e-7 {
                            return None;
                        }
                        (0.0, 1.0)
                    } else {
                        let left = (span.start as f64 - a) / (b - a);
                        let right = (span.end as f64 - a) / (b - a);
                        (left.min(right).max(0.0), left.max(right).min(1.0))
                    };
                    if to - from <= 1e-7 {
                        return None;
                    }
                    let point = |t: f64| Point {
                        x: arm.start.x + ((arm.end.x - arm.start.x) as f64 * t).round() as i64,
                        y: arm.start.y + ((arm.end.y - arm.start.y) as f64 * t).round() as i64,
                    };
                    let mut clipped = arm.clone();
                    clipped.start = point(from);
                    clipped.end = point(to);
                    clipped.length_centimm =
                        (arm.length_centimm as f64 * (to - from)).round() as i64;
                    (clipped.length_centimm > 0).then_some(clipped)
                })
                .collect();
            let cut_source = |left| {
                exclusions
                    .iter()
                    .find_map(|(start, end, source)| {
                        ((left && *end == span.start) || (!left && *start == span.end))
                            .then(|| CutSource::from_obstacle(source))
                    })
                    .or_else(|| {
                        wall_boundaries.iter().find_map(|(start, end, id)| {
                            ((left && *start == span.start) || (!left && *end == span.end))
                                .then(|| CutSource::Wall(id.clone()))
                        })
                    })
                    .unwrap_or(CutSource::Stock)
            };
            part.ends = original.ends.slice(
                span.start,
                span.end,
                original.length_centimm,
                cut_source(true),
                cut_source(false),
            );
            let free_end = |point: Point| {
                let mut own_endpoints = Vec::new();
                for wall in &slab.walls {
                    let px = point.x as f64 / 100.0;
                    let py = point.y as f64 / 100.0;
                    // Conservative bounds include both 0.02 mm local tolerances.
                    if px < wall.start_xmm.min(wall.end_xmm) - 0.04
                        || px > wall.start_xmm.max(wall.end_xmm) + 0.04
                        || py < wall.start_ymm.min(wall.end_ymm) - 0.04
                        || py > wall.start_ymm.max(wall.end_ymm) + 0.04
                    {
                        continue;
                    }
                    let dx = wall.end_xmm - wall.start_xmm;
                    let dy = wall.end_ymm - wall.start_ymm;
                    let size = dx.hypot(dy);
                    if size <= 1e-7 {
                        continue;
                    }
                    let u = ((px - wall.start_xmm) * dx + (py - wall.start_ymm) * dy) / size;
                    let v = ((px - wall.start_xmm) * dy - (py - wall.start_ymm) * dx) / size;
                    if v.abs() > 0.02 || u < -0.02 || u > size + 0.02 {
                        continue;
                    }
                    let t = (u / size).clamp(0.0, 1.0);
                    let wall_bottom =
                        wall.start_bottom_zmm + (wall.end_bottom_zmm - wall.start_bottom_zmm) * t;
                    let wall_top = wall.start_top_zmm + (wall.end_top_zmm - wall.start_top_zmm) * t;
                    if top <= wall_bottom + 1e-7 || bottom >= wall_top - 1e-7 {
                        continue;
                    }
                    if !owns_wall(&wall.guid) {
                        return None;
                    }
                    if u.abs() > 0.02 && (u - size).abs() > 0.02 {
                        return None;
                    }
                    own_endpoints.push(wall.guid.clone());
                }
                (own_endpoints.len() == 1).then(|| own_endpoints.remove(0))
            };
            let plane_conflict = |left: bool, mismatch: crate::end_state::CutPlaneMismatch| {
                crate::api::ApiFailure::new("CUT_PLANE_CONFLICT",
                    format!("Для детали {} торец {} уже спилен в плоскости {}, новая причина указывает {} (0,01 мм)",
                        part.id, if left { "слева" } else { "справа" }, mismatch.recorded_centimm, mismatch.requested_centimm),
                    Some(part.id.clone()))
            };
            // A physical operation adds a cut; retained outside ends keep their recorded state.
            if let Some(wall_id) = free_end(part.start) {
                part.ends
                    .record_cut(true, 0, CutSource::Wall(wall_id))
                    .map_err(|e| plane_conflict(true, e))?;
            }
            if let Some(wall_id) = free_end(part.end) {
                part.ends
                    .record_cut(false, part.length_centimm, CutSource::Wall(wall_id))
                    .map_err(|e| plane_conflict(false, e))?;
            }
            part.cuts.retain(|cut| {
                !cut.starts_with("beam_volume:")
                    && !cut.starts_with("opening_volume:")
                    && !cut.starts_with("opening_slope:")
                    && cut != "left"
                    && cut != "right"
                    && !(cut.starts_with("arm:") && cut.ends_with(":distal"))
            });
            // Причина открытого торца переживает разделение и экспорт. Короткая
            // длина сама по себе не разрешает использовать деталь как добор.
            for (start, end, source) in &exclusions {
                for (left, adjacent) in [(true, *end == span.start), (false, *start == span.end)] {
                    if adjacent {
                        part.ends
                            .record_cut(
                                left,
                                if left { 0 } else { part.length_centimm },
                                CutSource::from_obstacle(source),
                            )
                            .map_err(|e| plane_conflict(left, e))?;
                        if !part.source_ids.contains(source) {
                            part.source_ids.push(source.clone());
                        }
                    }
                }
            }
            part.catalog_nominal_centimm = Some(part.length_centimm);
            if split
                && part.kind.starts_with("node_")
                && !part.cuts.iter().any(|cut| cut.starts_with("Type"))
            {
                part.kind = "ordinary".into();
                part.catalog_status = "length_only".into();
                part.local_origin = None;
                part.local_rotation_deg = None;
                part.arms.clear();
            }
            if !part.kind.starts_with("node_") {
                part.product_key = None;
            }
            // A nominal obstacle remainder can consist entirely of a removed natural spike.
            // Ordinary parts without arms/components have no material outside their axial span.
            let removed_ends = i64::from(part.natural_end_left() && part.hide_spikes_left())
                + i64::from(part.natural_end_right() && part.hide_spikes_right());
            if part.kind == "ordinary"
                && part.arms.is_empty()
                && original.components.is_empty()
                && part.length_centimm <= removed_ends * 500
            {
                continue;
            }
            let [leading, trailing] = if split {
                crate::node_shapes::corner_extensions(&part)
            } else {
                [leading, trailing]
            };
            let finished_start = span.start - leading;
            let finished_end = span.end + trailing;
            part.rectangular_cuts = pockets
                .iter()
                .filter_map(|cut| {
                    let start = cut.offset_centimm.max(finished_start);
                    let end = (cut.offset_centimm + cut.width_centimm).min(finished_end);
                    (end > start).then(|| crate::rectangular_cut::RectangularCut {
                        offset_centimm: start - finished_start,
                        width_centimm: end - start,
                        ..cut.clone()
                    })
                })
                .collect();
            if (leading > 0 || trailing > 0) && !part.rectangular_cuts.is_empty() {
                // Угловой выступ имеет каталожный профиль. Его габарит сам
                // по себе не доказывает наличие древесины под чашкой.
                let stock = crate::block_geometry::stock(&part, width)?;
                let mut cuts = std::mem::take(&mut part.rectangular_cuts);
                cuts.retain(|cut| {
                    let planes = crate::block_geometry::pocket_planes(&part, width, cut);
                    stock
                        .iter()
                        .any(|piece| crate::block_geometry::intersects_pocket(piece, &planes))
                });
                part.rectangular_cuts = cuts;
            }
            part.rectangular_cuts.sort();
            part.rectangular_cuts.dedup();
            for cut in &part.rectangular_cuts {
                let source = format!("beam:{}", cut.source_beam_id);
                if !part.source_ids.contains(&source) {
                    part.source_ids.push(source);
                }
            }
            if !original.components.is_empty() {
                let components =
                    finalize_parts_inner(index, profile, &original.components, reveals)?;
                part.components = components
                    .into_iter()
                    .filter(|child| {
                        let a = project(child.start.x as f64 / 100.0, child.start.y as f64 / 100.0)
                            .0
                            * 100.0;
                        let b = project(child.end.x as f64 / 100.0, child.end.y as f64 / 100.0).0
                            * 100.0;
                        a.min(b) < span.end as f64 && a.max(b) > span.start as f64
                    })
                    .collect();
            }
            result.push(part);
        }
    }
    Ok(result)
}
