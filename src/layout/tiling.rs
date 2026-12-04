use super::{joint_residue, Point, Profile, Topology};
use std::collections::HashSet;
pub(crate) fn ordinary_residue(
    run: &crate::domain::WallRun,
    course_index: i64,
    profile: &Profile,
) -> Option<i64> {
    if profile.world_joint_policy.as_deref() != Some("affine_checkerboard_v1") {
        return None;
    }
    match joint_residue(course_index, run) {
        Ok(Some(residue)) => Some(residue),
        Ok(None) => Some((32_000_i64 * (course_index.rem_euclid(2) + 1)).rem_euclid(64_000)),
        Err(_) => None,
    }
}

pub(super) fn choose_pieces_on_span(
    start: i64,
    end: i64,
    profile: &Profile,
    phase: i64,
    residue: Option<i64>,
) -> Option<Vec<(i64, bool)>> {
    choose_pieces_with_roof_ends(start, end, profile, phase, residue, false, false)
}

pub(super) fn choose_pieces_with_roof_ends(
    start: i64,
    end: i64,
    profile: &Profile,
    phase: i64,
    residue: Option<i64>,
    roof_start: bool,
    roof_end: bool,
) -> Option<Vec<(i64, bool)>> {
    if end <= start {
        return Some(Vec::new());
    }
    let Some(residue) = residue else {
        return choose_pieces(end.checked_sub(start)?, profile, phase);
    };
    if let Some(special_limit) = profile.maximum_special_blank_centimm {
        let cycle = profile.ordinary_length_centimm;
        if cycle <= 0 {
            return None;
        }
        let residue = residue.rem_euclid(cycle);
        let mut result: Vec<(i64, bool)> = Vec::new();
        let mut at = start;
        while at < end {
            let remaining = end.checked_sub(at)?;
            let mut distance = (residue - at.rem_euclid(cycle)).rem_euclid(cycle);
            if distance == 0 {
                distance = cycle;
            }
            let piece = distance.min(remaining);
            if piece > special_limit {
                return None;
            }
            // Сращиваются только два коротких фрагмента. Соседняя длинная
            // деталь сохраняет руст; на фронтоне сращивание запрещено.
            if !roof_start
                && !roof_end
                && piece < profile.minimum_cut_centimm
                && result
                    .last()
                    .is_some_and(|last| last.0 < profile.minimum_cut_centimm)
            {
                if let Some(last) = result.last_mut() {
                    last.0 += piece;
                    last.1 = !profile.ordinary_nominal_lengths_centimm.contains(&last.0);
                }
            } else {
                result.push((
                    piece,
                    !profile.ordinary_nominal_lengths_centimm.contains(&piece),
                ));
            }
            at += piece;
        }
        if result.iter().filter(|(_, cut)| *cut).count() > profile.max_ordinary_cuts_per_free_span {
            return None;
        }
        return Some(result);
    }
    let blank = profile
        .maximum_ordinary_blank_centimm
        .unwrap_or(profile.ordinary_length_centimm);
    let residue = residue.rem_euclid(64_000);
    let mut cursor = start;
    let mut pieces = Vec::new();
    let mut cuts = 0;
    while cursor < end {
        let remaining = end.checked_sub(cursor)?;
        let piece = if remaining <= blank {
            remaining
        } else {
            let mut distance = (residue - cursor.rem_euclid(64_000)).rem_euclid(64_000);
            if distance == 0 {
                distance = 64_000;
            }
            if distance < profile.minimum_cut_centimm {
                distance += 64_000;
            }
            if distance > blank {
                return None;
            }
            distance
        };
        let nominal = profile.ordinary_nominal_lengths_centimm.contains(&piece);
        let cut = !nominal;
        if cut && (piece < profile.minimum_cut_centimm || piece > blank) {
            return None;
        }
        cuts += usize::from(cut);
        if cuts > profile.max_ordinary_cuts_per_free_span {
            return None;
        }
        pieces.push((piece, cut));
        cursor += piece;
    }
    Some(pieces)
}

/// Наклонный верх обрывает run внутри исходной стены в текущем венце.
/// Настоящий торец стены и нижние венцы сохраняют обычные правила подрезки.
pub(super) fn roof_clips_end(
    topology: &Topology,
    course: &crate::domain::Course,
    run: &crate::domain::WallRun,
    point: Point,
    profile: &Profile,
) -> bool {
    if point != run.start && point != run.end {
        return false;
    }
    run.sources.iter().any(|source| {
        let Some(wall) = topology.walls.iter().find(|w| w.id == source.wall_id) else {
            return false;
        };
        if wall.top_start == wall.top_end {
            return false;
        }
        let dx = (i128::from(wall.end.x) - i128::from(wall.start.x)) as f64;
        let dy = (i128::from(wall.end.y) - i128::from(wall.start.y)) as f64;
        let axis_squared = dx * dx + dy * dy;
        if axis_squared <= 0.0 {
            return false;
        }
        let t = ((i128::from(point.x) - i128::from(wall.start.x)) as f64 * dx
            + (i128::from(point.y) - i128::from(wall.start.y)) as f64 * dy)
            / axis_squared;
        if !(0.0 < t && t < 1.0) {
            return false;
        }
        let top = wall.top_start as f64
            + (i128::from(wall.top_end) - i128::from(wall.top_start)) as f64 * t;
        let tolerance = profile.coordinate_tolerance_centimm as f64 + 1e-7;
        top >= course.z as f64 - tolerance && top < (course.z + profile.index_centimm) as f64 - 1e-7
    })
}

pub(super) fn first_offgrid_joint(start: i64, pieces: &[(i64, bool)], residue: i64) -> Option<i64> {
    let mut joint = start;
    for &(length, _) in pieces.iter().take(pieces.len().saturating_sub(1)) {
        joint += length;
        if joint.rem_euclid(64_000) != residue {
            return Some(joint);
        }
    }
    None
}

pub(super) fn choose_pieces(
    length: i64,
    profile: &Profile,
    phase: i64,
) -> Option<Vec<(i64, bool)>> {
    if length < 0 {
        return None;
    }
    if length == 0 {
        return Some(Vec::new());
    }
    struct Frame {
        remaining: i64,
        next_count: i64,
    }
    let mut nominals = profile.ordinary_nominal_lengths_centimm.clone();
    nominals.sort_unstable_by(|a, b| b.cmp(a));
    nominals.dedup();
    if nominals.last().is_some_and(|&nominal| nominal <= 0) {
        return None;
    }
    let frame = |remaining, index: usize| Frame {
        remaining,
        next_count: nominals
            .get(index)
            .map_or(0, |&nominal| remaining / nominal),
    };
    let cut_range = profile.minimum_cut_centimm..=profile.ordinary_length_centimm;
    let shortest_possible_piece = nominals
        .last()
        .copied()
        .unwrap_or(profile.minimum_cut_centimm)
        .min(profile.minimum_cut_centimm);
    let mut stack = vec![frame(length, 0)];
    let mut failed = HashSet::new();
    let cut = loop {
        let index = stack.len().checked_sub(1)?;
        let current = &mut stack[index];
        match nominals.get(index) {
            Some(&nominal) if current.next_count >= 0 => {
                let remaining = current.remaining - current.next_count * nominal;
                current.next_count -= 1;
                if remaining == 0 {
                    break 0;
                }
                if remaining >= shortest_possible_piece && !failed.contains(&(index + 1, remaining))
                {
                    stack.push(frame(remaining, index + 1));
                }
            }
            None if cut_range.contains(&current.remaining) => break current.remaining,
            _ => {
                failed.insert((index, current.remaining));
                stack.pop();
            }
        }
    };

    // Каждый кадр хранит следующий вариант. Принятое количество на единицу больше.
    let choices = stack.iter().zip(&nominals);
    let count = choices.clone().fold(i64::from(cut > 0), |sum, (frame, _)| {
        sum + frame.next_count + 1
    });
    let mut pieces = Vec::new();
    pieces
        .try_reserve_exact(usize::try_from(count).ok()?)
        .ok()?;
    let cut_first = cut > 0 && phase.rem_euclid(2) != 0;
    if cut_first {
        pieces.push((cut, true));
    }
    for (frame, &nominal) in choices {
        pieces.resize(
            pieces.len() + (frame.next_count + 1) as usize,
            (nominal, false),
        );
    }
    if cut > 0 && !cut_first {
        pieces.push((cut, true));
    }
    Some(pieces)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn profile() -> Profile {
        serde_json::from_str(include_str!("../../profiles/banya-prototype.json")).unwrap()
    }

    #[test]
    fn large_unsorted_catalog_keeps_largest_nominal_counts_and_cut_side() {
        let mut profile = profile();
        profile.ordinary_length_centimm = 100;
        profile.minimum_cut_centimm = 20;
        profile.ordinary_nominal_lengths_centimm = (75..=100).collect();
        profile.ordinary_nominal_lengths_centimm.push(100);
        assert_eq!(
            choose_pieces(201, &profile, 0),
            Some(vec![(100, false), (81, false), (20, true)])
        );
        assert_eq!(
            choose_pieces(201, &profile, 1),
            Some(vec![(20, true), (100, false), (81, false)])
        );
        assert_eq!(
            choose_pieces(200, &profile, 1),
            Some(vec![(100, false), (100, false)])
        );
    }

    #[test]
    fn long_spans_keep_all_pieces_in_every_grid_mode() {
        let mut profile = profile();
        let count = 100_001;
        let nominal = profile.ordinary_length_centimm;
        let length = count * nominal;
        for (residue, special_limit) in [(None, None), (Some(0), None), (Some(0), Some(nominal))] {
            profile.maximum_special_blank_centimm = special_limit;
            let pieces = choose_pieces_on_span(0, length, &profile, 0, residue).unwrap();
            assert_eq!(pieces.len(), count as usize);
            assert!(pieces.iter().all(|&piece| piece == (nominal, false)));
        }
    }

    #[test]
    fn exact_fill_is_found_after_many_unsuitable_larger_nominals() {
        let mut profile = profile();
        profile.ordinary_length_centimm = 2_000;
        profile.minimum_cut_centimm = 2_000;
        profile.ordinary_nominal_lengths_centimm = (1_000..=2_000).step_by(2).collect();
        profile.ordinary_nominal_lengths_centimm.push(999);
        assert_eq!(
            choose_pieces(3_999, &profile, 0),
            Some(vec![(2_000, false), (1_000, false), (999, false)])
        );
    }

    #[test]
    fn non_positive_nominals_and_grid_period_are_rejected() {
        let mut profile = profile();
        profile.ordinary_nominal_lengths_centimm.push(0);
        assert!(choose_pieces(64_500, &profile, 0).is_none());

        profile.maximum_special_blank_centimm = Some(64_000);
        profile.ordinary_length_centimm = 0;
        assert!(choose_pieces_on_span(0, 64_500, &profile, 0, Some(0)).is_none());
    }
}
