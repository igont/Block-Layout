use super::*;
use crate::constraints::{Interval, LintelCandidate, Mask};
use crate::domain::{Course, RunSource, WallRun};
use crate::vertical::{self, VerticalVerdict};
fn calculate(t: &Topology, c: &Constraints, p: &Profile) -> Result<Layout, Vec<Diagnostic>> {
    super::calculate(t, c, p)
}

fn profile() -> Profile {
    Profile {
        profile_id: "test".into(),
        revision: "1".into(),
        catalog_version: "test".into(),
        node_assembly_family: None,
        world_joint_policy: None,
        lintel_support_mm: 50.0,
        longitudinal_full_wall_thickness: false,
        full_course_clearance: false,
        assembly_clearance_mm: 0.0,
        ordinary_length_centimm: 64_000,
        maximum_ordinary_blank_centimm: None,
        maximum_special_blank_centimm: None,
        ordinary_nominal_lengths_centimm: vec![32_000, 64_000],
        max_ordinary_cuts_per_free_span: 1,
        minimum_cut_centimm: 1_000,
        index_centimm: 6_300,
        coordinate_tolerance_centimm: 0,
        phase_count: 1,
        nodes: vec![NodeSpec {
            kind: "T".into(),
            phase: 0,
            variant: None,
            rays: vec![
                RayLength {
                    direction_deg: 0,
                    length_centimm: 5_000,
                },
                RayLength {
                    direction_deg: 90,
                    length_centimm: 5_000,
                },
                RayLength {
                    direction_deg: 180,
                    length_centimm: 5_000,
                },
            ],
        }],
        bridge_nominal_lengths_centimm: vec![30_000],
    }
}
fn edge(id: &str, wall: &str, a: (i64, i64), b: (i64, i64)) -> CourseEdge {
    CourseEdge {
        edge_id: id.into(),
        wall_id: wall.into(),
        start: Point { x: a.0, y: a.1 },
        end: Point { x: b.0, y: b.1 },
    }
}
fn topology(edges: Vec<CourseEdge>, index: i64) -> Topology {
    let runs = edges
        .iter()
        .map(|e| WallRun {
            id: e.edge_id.clone(),
            start: e.start,
            end: e.end,
            length: edge_length(e, 0).unwrap(),
            sources: vec![RunSource {
                wall_id: e.wall_id.clone(),
                edge_id: e.edge_id.clone(),
                start: e.start,
                end: e.end,
                start_offset: 0,
                end_offset: edge_length(e, 0).unwrap(),
            }],
        })
        .collect();
    Topology {
        z0: 0,
        walls: Vec::new(),
        vertices: Vec::new(),
        edges: Vec::new(),
        courses: vec![Course {
            index,
            z: index * 6300,
            edges,
            runs,
            vertices: Vec::new(),
        }],
        vertical_links: Vec::new(),
    }
}
fn local_topology(mut edges: Vec<CourseEdge>, index: i64) -> Topology {
    for edge in &mut edges {
        edge.start.x += 1;
        edge.start.y += 1;
        edge.end.x += 1;
        edge.end.y += 1;
    }
    topology(edges, index)
}
fn covered(blocks: &[Block], edge_id: &str) -> i64 {
    blocks
        .iter()
        .map(|b| {
            if b.arms.is_empty() {
                if b.edge_id == edge_id {
                    b.length_centimm
                } else {
                    0
                }
            } else {
                b.arms
                    .iter()
                    .filter(|a| a.edge_id == edge_id)
                    .map(|a| a.length_centimm)
                    .sum()
            }
        })
        .sum()
}
#[test]
fn upper_course_is_placed_at_global_height() {
    let t = topology(vec![edge("e", "upper", (0, 0), (130_000, 0))], 42);
    let result = calculate(&t, &Constraints::default(), &profile()).unwrap();
    assert_eq!(covered(&result.blocks, "e"), 130_000);
    assert!(result
        .blocks
        .iter()
        .all(|b| b.course_index == 42 && b.z_centimm == 264_600));
}
#[test]
fn order_and_reversal_do_not_change_output() {
    let a = edge("a", "a", (0, 0), (100_000, 0));
    let b = edge("b", "b", (0, 20_000), (100_000, 20_000));
    let one = calculate(
        &topology(vec![a.clone(), b.clone()], 0),
        &Constraints::default(),
        &profile(),
    )
    .unwrap();
    let two = calculate(
        &topology(vec![b, a], 0),
        &Constraints::default(),
        &profile(),
    )
    .unwrap();
    assert_eq!(one, two);
}
#[test]
fn diagonal_uses_local_length_and_exact_terminal_point() {
    let t = topology(vec![edge("d", "diagonal", (0, 0), (45_255, 45_255))], 0);
    let result = calculate(&t, &Constraints::default(), &profile()).unwrap();
    assert_eq!(result.blocks.len(), 1);
    assert_eq!(
        result.blocks[0].end,
        Point {
            x: 45_255,
            y: 45_255
        }
    );
}
#[test]
fn t_node_uses_fixed_arms_once_per_edge() {
    let t = local_topology(
        vec![
            edge("a", "a", (-50_000, 0), (0, 0)),
            edge("b", "b", (0, 0), (50_000, 0)),
            edge("c", "c", (0, 0), (0, 50_000)),
        ],
        0,
    );
    let result = calculate(&t, &Constraints::default(), &profile()).unwrap();
    assert_eq!(
        result.blocks.iter().filter(|b| b.kind == "node_T").count(),
        1
    );
    for id in ["a", "b", "c"] {
        assert_eq!(covered(&result.blocks, id), 50_000);
    }
}
#[test]
fn full_void_cuts_node_arm_and_keeps_nominal() {
    let t = local_topology(
        vec![
            edge("w", "w", (-50_000, 0), (0, 0)),
            edge("e", "e", (0, 0), (50_000, 0)),
            edge("n", "n", (0, 0), (0, 50_000)),
        ],
        0,
    );
    let mask = Mask {
        run_id: "e".into(),
        course_index: 0,
        interval: Interval {
            start: 3_000,
            end: 6_000,
        },
        source: MaskSource::Beam("beam".into()),
        coverage: MaskCoverage::FullSectionVoid,
    };
    let result = calculate(
        &t,
        &Constraints {
            masks: vec![mask],
            ..Default::default()
        },
        &profile(),
    )
    .unwrap();
    let node = result.blocks.iter().find(|b| b.kind == "node_T").unwrap();
    assert_eq!(node.length_centimm, 5_000);
    assert!(node
        .arms
        .iter()
        .any(|a| a.edge_id == "e" && a.length_centimm == 3_000));
    assert!(node.cuts.iter().any(|v| v.contains("distal")));
    assert!(node.source_ids.iter().any(|v| v == "beam:beam"));
    assert_eq!(covered(&result.blocks, "e"), 47_000);
}
#[test]
fn partial_depth_beam_never_becomes_full_void() {
    let t = local_topology(
        vec![
            edge("w", "w", (-50_000, 0), (0, 0)),
            edge("e", "e", (0, 0), (50_000, 0)),
            edge("n", "n", (0, 0), (0, 50_000)),
        ],
        0,
    );
    let mask = Mask {
        run_id: "e".into(),
        course_index: 0,
        interval: Interval {
            start: 3_000,
            end: 6_000,
        },
        source: MaskSource::Beam("beam".into()),
        coverage: MaskCoverage::PartialDepth,
    };
    let errors = calculate(
        &t,
        &Constraints {
            masks: vec![mask],
            ..Default::default()
        },
        &profile(),
    )
    .unwrap_err();
    assert!(errors
        .iter()
        .any(|d| d.code == DiagnosticCode::UnsupportedGeometry && d.message.contains("beam:beam")));
}
#[test]
fn non_640_length_is_covered_by_cut_ordinary() {
    let t = topology(vec![edge("e", "wall", (0, 0), (70_000, 0))], 0);
    let result = calculate(&t, &Constraints::default(), &profile()).unwrap();
    assert_eq!(covered(&result.blocks, "e"), 70_000);
    assert!(result
        .blocks
        .iter()
        .any(|b| b.hide_spikes_right() && !b.hide_spikes_left()));
}
#[test]
fn straight_split_is_one_physical_run_without_i_node() {
    let a = edge("a", "wall", (0, 0), (32_000, 0));
    let b = edge("b", "wall", (32_000, 0), (64_000, 0));
    let mut t = topology(vec![a.clone(), b.clone()], 0);
    t.courses[0].runs = vec![WallRun {
        id: "run".into(),
        start: a.start,
        end: b.end,
        length: 64_000,
        sources: vec![
            RunSource {
                wall_id: "wall".into(),
                edge_id: "a".into(),
                start: a.start,
                end: a.end,
                start_offset: 0,
                end_offset: 32_000,
            },
            RunSource {
                wall_id: "wall".into(),
                edge_id: "b".into(),
                start: b.start,
                end: b.end,
                start_offset: 32_000,
                end_offset: 64_000,
            },
        ],
    }];
    let result = calculate(&t, &Constraints::default(), &profile()).unwrap();
    assert_eq!(result.blocks.len(), 1);
    assert_eq!(result.blocks[0].kind, "ordinary");
    assert_eq!(result.blocks[0].start, Point { x: 0, y: 0 });
    assert_eq!(result.blocks[0].end, Point { x: 64_000, y: 0 });
    assert!(result.blocks[0].source_ids.contains(&"edge:a".into()));
    assert!(result.blocks[0].source_ids.contains(&"edge:b".into()));
}
#[test]
fn short_tail_uses_one_catalog_bounded_compensator() {
    let p = profile();
    assert_eq!(
        choose_pieces(64_500, &p, 0),
        Some(vec![(32_000, false), (32_500, true)])
    );
    assert_eq!(
        choose_pieces(64_500, &p, 1),
        Some(vec![(32_500, true), (32_000, false)])
    );
}
#[test]
fn equal_vertex_phase_can_still_collide_across_a_run() {
    let mut p = profile();
    p.phase_count = 2;
    p.nodes = vec![NodeSpec {
        kind: "L".into(),
        phase: 0,
        variant: None,
        rays: vec![
            RayLength {
                direction_deg: 0,
                length_centimm: 32_000,
            },
            RayLength {
                direction_deg: 90,
                length_centimm: 64_000,
            },
        ],
    }];
    let t = local_topology(
        vec![
            edge("main", "main", (0, 0), (64_000, 0)),
            edge("left", "left", (0, 0), (0, 100_000)),
            edge("right", "right", (64_000, 0), (64_000, 100_000)),
        ],
        0,
    );
    let errors = calculate(&t, &Constraints::default(), &p).unwrap_err();
    assert!(errors
        .iter()
        .any(|d| d.code == DiagnosticCode::PhaseConflict));
    p.nodes.push(NodeSpec {
        kind: "L".into(),
        phase: 1,
        variant: None,
        rays: vec![
            RayLength {
                direction_deg: 0,
                length_centimm: 64_000,
            },
            RayLength {
                direction_deg: 90,
                length_centimm: 32_000,
            },
        ],
    });
    let resolved = calculate(&t, &Constraints::default(), &p).unwrap();
    assert_eq!(covered(&resolved.blocks, "main"), 64_000);
}
#[test]
fn world_grid_checks_ordinary_joints_without_changing_catalog_arms() {
    let mut p = profile();
    p.world_joint_policy = Some("affine_checkerboard_v1".into());
    p.phase_count = 1;
    p.nodes = vec![NodeSpec {
        kind: "L".into(),
        phase: 0,
        variant: None,
        rays: vec![
            RayLength {
                direction_deg: 0,
                length_centimm: 32_000,
            },
            RayLength {
                direction_deg: 90,
                length_centimm: 64_000,
            },
        ],
    }];
    for (x, k) in [(0, 0), (32_000, 0), (0, 41)] {
        let t = topology(
            vec![
                edge("east", "east", (x, 0), (x + 100_000, 0)),
                edge("north", "north", (x, 0), (x, 100_000)),
            ],
            k,
        );
        let selected = select_nodes(&t, &Constraints::default(), &p).unwrap();
        let node = &selected[&(k, Point { x, y: 0 })];
        let length = |direction| {
            node.geometry
                .arms
                .iter()
                .find(|arm| arm.direction_deg == direction)
                .unwrap()
                .nominal_length_centimm
        };
        assert_eq!(length(0), 32_000);
        assert_eq!(length(90), 64_000);
    }
    assert_eq!(
        choose_pieces_on_span(0, 64_500, &p, 0, Some(32_000)),
        Some(vec![(32_000, false), (32_500, true)])
    );
    assert_eq!(choose_pieces_on_span(0, 64_500, &p, 0, Some(0)), None);
}
#[test]
fn world_grid_reports_real_incompatible_ordinary_joint() {
    let mut p = profile();
    p.world_joint_policy = Some("affine_checkerboard_v1".into());
    let t = topology(vec![edge("run", "wall", (0, 0), (64_500, 0))], 1);
    let errors = calculate(&t, &Constraints::default(), &p).unwrap_err();
    assert!(errors
        .iter()
        .any(|d| d.code == DiagnosticCode::WorldGridIncompatible
            && d.message.contains("32000")
            && d.edge_id.as_deref() == Some("run")));
}
#[test]
fn two_edge_compensators_keep_all_internal_joints_on_world_grid() {
    let mut p = profile();
    p.world_joint_policy = Some("affine_checkerboard_v1".into());
    p.max_ordinary_cuts_per_free_span = 2;
    assert_eq!(
        choose_pieces_on_span(212_000, 414_600, &p, 0, Some(32_000)),
        Some(vec![
            (12_000, true),
            (64_000, false),
            (64_000, false),
            (62_600, true)
        ])
    );
    let t = topology(vec![edge("run", "wall", (0, 0), (500_000, 0))], 0);
    let constraints = Constraints {
        masks: vec![
            Mask {
                run_id: "run".into(),
                course_index: 0,
                interval: Interval {
                    start: 0,
                    end: 212_000,
                },
                source: MaskSource::Opening("left".into()),
                coverage: MaskCoverage::FullSectionVoid,
            },
            Mask {
                run_id: "run".into(),
                course_index: 0,
                interval: Interval {
                    start: 414_600,
                    end: 500_000,
                },
                source: MaskSource::Opening("right".into()),
                coverage: MaskCoverage::FullSectionVoid,
            },
        ],
        ..Default::default()
    };
    let layout = calculate(&t, &constraints, &p).unwrap();
    let ordinary: Vec<_> = layout
        .blocks
        .iter()
        .filter(|b| b.kind == "ordinary")
        .collect();
    assert_eq!(ordinary.len(), 4);
    assert!(ordinary[0].hide_spikes_left() && !ordinary[0].hide_spikes_right());
    assert!(ordinary[3].hide_spikes_right() && !ordinary[3].hide_spikes_left());
    assert_eq!(
        ordinary.iter().map(|b| b.length_centimm).sum::<i64>(),
        202_600
    );
}
#[test]
fn roof_tail_discards_tiny_piece_while_lower_courses_keep_rust() {
    let mut p = profile();
    p.world_joint_policy = Some("affine_checkerboard_v1".into());
    p.maximum_special_blank_centimm = Some(128_000);
    p.max_ordinary_cuts_per_free_span = 2;
    let mut t = topology(vec![edge("run", "wall", (0, 0), (192_015, 0))], 1);
    t.walls.push(crate::domain::NormalizedWall {
        id: "wall".into(),
        start: Point { x: 0, y: 0 },
        end: Point { x: 256_000, y: 0 },
        bottom_start: -100_000,
        bottom_end: -100_000,
        top_start: 198_315,
        top_end: -57_685,
        thickness: 20_000,
    });
    let mut roof = calculate(&t, &Constraints::default(), &p).unwrap();
    roof.blocks.sort_by_key(|b| b.start.x);
    assert_eq!(
        roof.blocks
            .iter()
            .map(|b| b.length_centimm)
            .collect::<Vec<_>>(),
        vec![64_000, 64_000, 64_000]
    );

    for (tail, expected_count) in [(1_999, 3), (2_000, 4)] {
        let mut boundary = topology(vec![edge("run", "wall", (0, 0), (192_000 + tail, 0))], 1);
        let mut wall = t.walls[0].clone();
        wall.top_start = 192_000 + tail + 6_300;
        wall.top_end = wall.top_start - 256_000;
        boundary.walls.push(wall);
        let output = calculate(&boundary, &Constraints::default(), &p).unwrap();
        assert_eq!(output.blocks.len(), expected_count);
        if tail == 2_000 {
            assert!(output
                .blocks
                .iter()
                .any(|block| block.length_centimm == 2_000));
        }
    }

    // Та же стена в нижнем венце: верх не подрезает текущий материал.
    t.courses[0].z = 0;
    let mut lower = calculate(&t, &Constraints::default(), &p).unwrap();
    lower.blocks.sort_by_key(|b| b.start.x);
    assert_eq!(
        lower
            .blocks
            .iter()
            .map(|b| b.length_centimm)
            .collect::<Vec<_>>(),
        vec![64_000, 64_000, 64_000, 15]
    );
    assert!(lower.blocks.last().unwrap().hide_spikes_right());

    // Независимая короткая торцевая деталь продолжает снимать правый шип.
    let plain = topology(vec![edge("run", "wall", (0, 0), (15, 0))], 1);
    let ordinary = calculate(&plain, &Constraints::default(), &p).unwrap();
    assert_eq!(ordinary.blocks[0].length_centimm, 15);
    assert!(ordinary.blocks[0].hide_spikes_right());
}

#[test]
fn roof_start_discards_short_fragment_without_absorbing_next_module() {
    let mut p = profile();
    p.world_joint_policy = Some("affine_checkerboard_v1".into());
    p.maximum_special_blank_centimm = Some(128_000);
    p.max_ordinary_cuts_per_free_span = 2;
    let mut t = topology(vec![edge("run", "wall", (0, 31_985), (192_015, 31_985))], 0);
    t.walls.push(crate::domain::NormalizedWall {
        id: "wall".into(),
        start: Point {
            x: -64_000,
            y: 31_985,
        },
        end: Point {
            x: 256_000,
            y: 31_985,
        },
        bottom_start: -100_000,
        bottom_end: -100_000,
        top_start: -64_000,
        top_end: 256_000,
        thickness: 20_000,
    });
    let roof = calculate(&t, &Constraints::default(), &p).unwrap();
    assert_eq!(
        roof.blocks
            .iter()
            .map(|b| b.length_centimm)
            .collect::<Vec<_>>(),
        vec![64_000, 64_000, 64_000]
    );
    assert!(!roof.blocks[0].hide_spikes_left() && !roof.blocks[0].hide_spikes_right());
    t.walls[0].top_start = 300_000;
    t.walls[0].top_end = 300_000;
    let flat = calculate(&t, &Constraints::default(), &p).unwrap();
    assert_eq!(
        flat.blocks
            .iter()
            .map(|b| b.length_centimm)
            .collect::<Vec<_>>(),
        vec![15, 64_000, 64_000, 64_000]
    );
    assert!(flat.blocks[0].hide_spikes_left());
}

#[test]
fn catalog_blank_absorbs_sub_minimum_grid_residuals() {
    let mut p = profile();
    p.world_joint_policy = Some("affine_checkerboard_v1".into());
    p.maximum_ordinary_blank_centimm = Some(65_000);
    assert_eq!(
        choose_pieces_on_span(0, 192_015, &p, 0, Some(15)),
        Some(vec![(64_015, true), (64_000, false), (64_000, false)])
    );
    assert_eq!(
        choose_pieces_on_span(32_000, 192_273, &p, 0, Some(0)),
        Some(vec![(32_000, false), (64_000, false), (64_273, true)])
    );
    let t = topology(vec![edge("run", "wall", (0, 0), (64_273, 0))], 1);
    let output = calculate(&t, &Constraints::default(), &p).unwrap();
    assert_eq!(output.blocks.len(), 1);
    assert_eq!(output.blocks[0].catalog_nominal_centimm, Some(64_000));
    assert!(output.blocks[0].hide_spikes_right());
}
#[test]
fn repeated_node_without_verified_vertical_rule_is_typed_refusal() {
    let mut p = profile();
    p.nodes = vec![NodeSpec {
        kind: "L".into(),
        phase: 0,
        variant: None,
        rays: vec![
            RayLength {
                direction_deg: 0,
                length_centimm: 5_000,
            },
            RayLength {
                direction_deg: 90,
                length_centimm: 7_000,
            },
        ],
    }];
    let edges = vec![
        edge("east", "east", (1, 1), (30_001, 1)),
        edge("north", "north", (1, 1), (1, 30_001)),
    ];
    let mut t = topology(edges.clone(), 0);
    t.courses.extend(topology(edges, 1).courses);
    let errors = calculate(&t, &Constraints::default(), &p).unwrap_err();
    assert!(errors
        .iter()
        .any(|d| d.code == DiagnosticCode::NodeVerticalRuleMissing
            && d.course_index == Some(0)
            && d.source_ids.iter().any(|id| id == "east")));
    assert!(calculate_candidate(&t, &Constraints::default(), &p).is_err());
}

#[test]
fn full_physical_plan_reports_coincident_ordinary_and_node_boundaries() {
    let mut p = profile();
    p.node_assembly_family = Some("forestbrick_legacy_observed".into());
    let e = edge("run", "wall", (0, 0), (100_000, 0));
    let mut t = topology(vec![e.clone()], 0);
    t.courses.extend(topology(vec![e.clone()], 1).courses);
    let blocks: Vec<_> = (0..2)
        .flat_map(|course| {
            [
                block(
                    &e,
                    (course, course * 6300),
                    Span {
                        start: 0,
                        end: 32_000,
                    },
                    100_000,
                    "node_L",
                    vec![],
                    vec!["wall:wall".into()],
                ),
                block(
                    &e,
                    (course, course * 6300),
                    Span {
                        start: 32_000,
                        end: 100_000,
                    },
                    100_000,
                    "ordinary",
                    vec![],
                    vec!["wall:wall".into()],
                ),
            ]
        })
        .collect();
    let errors = validate_vertical_plan(&t, &blocks, &p);
    assert_eq!(errors.len(), 1);
    assert_eq!(errors[0].code, DiagnosticCode::VerticalJointConflict);
    assert_eq!(errors[0].course_index, Some(0));
    assert_eq!(errors[0].source_ids, vec!["wall:wall"]);
}

#[test]
fn physical_l_candidates_alternate_real_distal_joints() {
    let mut p = profile();
    p.node_assembly_family = Some("forestbrick_legacy_observed".into());
    p.nodes = (0..2)
        .map(|phase| NodeSpec {
            kind: "L".into(),
            phase,
            variant: None,
            rays: vec![
                RayLength {
                    direction_deg: 0,
                    length_centimm: if phase == 0 { 32_000 } else { 64_000 },
                },
                RayLength {
                    direction_deg: 90,
                    length_centimm: if phase == 0 { 64_000 } else { 32_000 },
                },
            ],
        })
        .collect();
    let edges = vec![
        edge("east", "east", (0, 0), (100_000, 0)),
        edge("north", "north", (0, 0), (0, 100_000)),
    ];
    let mut t = topology(edges.clone(), 0);
    t.courses.extend(topology(edges, 1).courses);
    let selected = select_nodes(&t, &Constraints::default(), &p).unwrap();
    let point = Point { x: 0, y: 0 };
    let below = node_joint_evidence(
        &nodes::joint_sources(&t.courses[0]),
        &selected[&(0, point)],
        point,
        &t.courses[0],
        &Constraints::default(),
        &p,
    )
    .unwrap();
    let above = node_joint_evidence(
        &nodes::joint_sources(&t.courses[1]),
        &selected[&(1, point)],
        point,
        &t.courses[1],
        &Constraints::default(),
        &p,
    )
    .unwrap();
    assert_eq!(below.joints.len(), 2);
    assert_eq!(above.joints.len(), 2);
    assert_eq!(
        vertical::check_adjacent_nodes(&below, &above, 1),
        VerticalVerdict::Clear
    );
    assert_ne!(selected[&(0, point)].phase, selected[&(1, point)].phase);
}

#[test]
fn candidate_keeps_complete_geometry_with_real_warning_while_strict_refuses() {
    let mut p = profile();
    p.node_assembly_family = Some("forestbrick_legacy_observed".into());
    p.ordinary_length_centimm = 64_000;
    p.ordinary_nominal_lengths_centimm = vec![64_000];
    let edges = vec![edge("straight", "wall", (0, 0), (128_000, 0))];
    let mut t = topology(edges.clone(), 0);
    t.courses.extend(topology(edges, 1).courses);
    let candidate = calculate_candidate(&t, &Constraints::default(), &p).unwrap();
    assert_eq!(candidate.layout.blocks.len(), 4);
    assert_eq!(candidate.diagnostics.len(), 1);
    assert_eq!(
        candidate.diagnostics[0].code,
        DiagnosticCode::VerticalJointConflict
    );
    assert_eq!(candidate.diagnostics[0].course_index, Some(0));
    assert!(candidate.diagnostics[0]
        .message
        .contains("(64000,0) / (64000,0)"));
    assert_eq!(
        calculate(&t, &Constraints::default(), &p).unwrap_err(),
        candidate.diagnostics
    );
}

#[test]
fn candidate_relaxes_only_vertical_constraints_and_keeps_node_geometry() {
    let mut p = profile();
    p.node_assembly_family = Some("forestbrick_legacy_observed".into());
    p.nodes = vec![NodeSpec {
        kind: "L".into(),
        phase: 0,
        variant: None,
        rays: vec![
            RayLength {
                direction_deg: 0,
                length_centimm: 32_000,
            },
            RayLength {
                direction_deg: 90,
                length_centimm: 64_000,
            },
        ],
    }];
    let edges = vec![
        edge("east", "east", (0, 0), (100_000, 0)),
        edge("north", "north", (0, 0), (0, 100_000)),
    ];
    let mut t = topology(edges.clone(), 0);
    t.courses.extend(topology(edges, 1).courses);
    let candidate = calculate_candidate(&t, &Constraints::default(), &p).unwrap();
    assert_eq!(
        candidate
            .layout
            .blocks
            .iter()
            .filter(|block| block.kind == "node_L")
            .count(),
        4
    );
    assert!(!candidate.diagnostics.is_empty());
    assert!(candidate
        .diagnostics
        .iter()
        .all(|issue| issue.code == DiagnosticCode::VerticalJointConflict));
    assert!(calculate(&t, &Constraints::default(), &p).is_err());
}

#[test]
fn forced_t_joint_does_not_discard_independent_l_alternation() {
    let mut p = profile();
    p.phase_count = 2;
    p.ordinary_length_centimm = 64_000;
    p.ordinary_nominal_lengths_centimm = vec![32_000, 64_000];
    p.minimum_cut_centimm = 20_000;
    p.node_assembly_family = Some("forestbrick_legacy_observed".into());
    p.nodes = (0..2)
        .map(|phase| NodeSpec {
            kind: "L".into(),
            phase,
            variant: None,
            rays: vec![
                RayLength {
                    direction_deg: 0,
                    length_centimm: if phase == 0 { 32_000 } else { 64_000 },
                },
                RayLength {
                    direction_deg: 90,
                    length_centimm: if phase == 0 { 64_000 } else { 32_000 },
                },
            ],
        })
        .collect();
    p.nodes.push(NodeSpec {
        kind: "T".into(),
        phase: 0,
        variant: None,
        rays: vec![
            RayLength {
                direction_deg: 0,
                length_centimm: 32_000,
            },
            RayLength {
                direction_deg: 90,
                length_centimm: 64_000,
            },
            RayLength {
                direction_deg: 180,
                length_centimm: 32_000,
            },
        ],
    });
    p.nodes.push(NodeSpec {
        kind: "T".into(),
        phase: 1,
        variant: None,
        rays: vec![
            RayLength {
                direction_deg: 0,
                length_centimm: 64_000,
            },
            RayLength {
                direction_deg: 90,
                length_centimm: 32_000,
            },
            RayLength {
                direction_deg: 180,
                length_centimm: 64_000,
            },
        ],
    });
    let edges = vec![
        edge("l-east", "l-east", (0, 0), (100_000, 0)),
        edge("l-north", "l-north", (0, 0), (0, 100_000)),
        edge("t-west", "t-west", (100_000, 200_000), (200_000, 200_000)),
        edge("t-east", "t-east", (200_000, 200_000), (300_000, 200_000)),
        edge("t-stem", "t-stem", (200_000, 200_000), (200_000, 280_000)),
    ];
    let mut t = topology(edges.clone(), 0);
    t.courses.extend(topology(edges, 1).courses);
    let selected = select_nodes(&t, &Constraints::default(), &p).unwrap();
    let l_point = Point { x: 0, y: 0 };
    assert_ne!(selected[&(0, l_point)].phase, selected[&(1, l_point)].phase);
    let t_point = Point {
        x: 200_000,
        y: 200_000,
    };
    assert_eq!(selected[&(0, t_point)].phase, 1);
    assert_eq!(selected[&(1, t_point)].phase, 1);
    let candidate = calculate_candidate(&t, &Constraints::default(), &p).unwrap();
    assert!(!candidate.diagnostics.is_empty());
    assert!(candidate.diagnostics.iter().all(|issue| issue
        .source_ids
        .iter()
        .all(|id| !id.contains("l-east") && !id.contains("l-north"))));
}

#[test]
fn t_distal_joint_respects_world_phase_and_does_not_repeat_ordinary_joint_above() {
    let mut p = profile();
    p.phase_count = 2;
    p.node_assembly_family = Some("forestbrick_legacy_observed".into());
    p.world_joint_policy = Some("affine_checkerboard_v1".into());
    p.ordinary_length_centimm = 64_000;
    p.ordinary_nominal_lengths_centimm = vec![32_000, 64_000];
    p.nodes = vec![
        NodeSpec {
            kind: "T".into(),
            phase: 0,
            variant: None,
            rays: vec![
                RayLength {
                    direction_deg: 0,
                    length_centimm: 32_000,
                },
                RayLength {
                    direction_deg: 90,
                    length_centimm: 64_000,
                },
                RayLength {
                    direction_deg: 180,
                    length_centimm: 32_000,
                },
            ],
        },
        NodeSpec {
            kind: "T".into(),
            phase: 1,
            variant: None,
            rays: vec![
                RayLength {
                    direction_deg: 0,
                    length_centimm: 64_000,
                },
                RayLength {
                    direction_deg: 90,
                    length_centimm: 32_000,
                },
                RayLength {
                    direction_deg: 180,
                    length_centimm: 64_000,
                },
            ],
        },
    ];
    let edges = vec![
        edge("west", "west", (224_000, 672_000), (320_000, 672_000)),
        edge("east", "east", (320_000, 672_000), (416_000, 672_000)),
        edge("stem", "stem", (320_000, 672_000), (320_000, 768_000)),
    ];
    let mut t = topology(edges.clone(), 0);
    t.courses.extend(topology(edges, 1).courses);
    let candidate = calculate_candidate(&t, &Constraints::default(), &p).unwrap();
    assert!(
        candidate.diagnostics.is_empty(),
        "{:?}",
        candidate.diagnostics
    );
    let node = Point {
        x: 320_000,
        y: 672_000,
    };
    let selected = select_nodes(&t, &Constraints::default(), &p).unwrap();
    assert_eq!(selected[&(0, node)].phase, 1);
    assert_eq!(selected[&(1, node)].phase, 0);
    assert!(calculate(&t, &Constraints::default(), &p).is_ok());

    // Скос верхней стены режет только distal-конец 640-мм заготовки.
    // Номинал и фиксированный стык остаются теми же; фаза не блокируется.
    let upper_edges = vec![
        edge("west", "west", (224_000, 672_000), (320_000, 672_000)),
        edge("east", "east", (320_000, 672_000), (416_000, 672_000)),
        edge("stem", "stem", (320_000, 672_000), (320_000, 732_149)),
    ];
    t.courses[1] = topology(upper_edges, 1).courses.remove(0);
    let clipped = calculate_candidate(&t, &Constraints::default(), &p).unwrap();
    assert!(clipped
        .diagnostics
        .iter()
        .any(|issue| issue.code == DiagnosticCode::NodeDistalWallTrim));
    assert!(clipped
        .diagnostics
        .iter()
        .all(|issue| issue.code != DiagnosticCode::VerticalJointConflict));
    let stem = clipped
        .layout
        .blocks
        .iter()
        .find(|block| block.course_index == 1 && block.product_key.as_deref() == Some("Type5_1"))
        .unwrap();
    assert_eq!(stem.catalog_nominal_centimm, Some(64_000));
    assert_eq!(stem.arms[0].length_centimm, 60_149);
    assert_eq!(stem.product_key.as_deref(), Some("Type5_1"));
    assert!(stem.cuts.iter().any(|cut| cut.starts_with("Type5_1:")));
    let selected = select_nodes(&t, &Constraints::default(), &p).unwrap();
    assert_eq!(selected[&(0, node)].phase, 1);
    assert_eq!(selected[&(1, node)].phase, 0);
}
#[test]
fn t0_short_stem_requires_original_320_run() {
    let mut p = profile();
    p.nodes = vec![
        NodeSpec {
            kind: "T".into(),
            phase: 0,
            variant: None,
            rays: vec![
                RayLength {
                    direction_deg: 0,
                    length_centimm: 32_000,
                },
                RayLength {
                    direction_deg: 90,
                    length_centimm: 64_000,
                },
                RayLength {
                    direction_deg: 180,
                    length_centimm: 32_000,
                },
            ],
        },
        NodeSpec {
            kind: "T".into(),
            phase: 0,
            variant: Some("t0_short".into()),
            rays: vec![
                RayLength {
                    direction_deg: 0,
                    length_centimm: 32_000,
                },
                RayLength {
                    direction_deg: 90,
                    length_centimm: 32_000,
                },
                RayLength {
                    direction_deg: 180,
                    length_centimm: 32_000,
                },
            ],
        },
    ];
    let make = |stem: i64| {
        local_topology(
            vec![
                edge("west", "west", (-100_000, 0), (0, 0)),
                edge("east", "east", (0, 0), (100_000, 0)),
                edge("stem", "stem", (0, 0), (0, stem)),
            ],
            0,
        )
    };
    let t = make(32_000);
    let selected = select_nodes(&t, &Constraints::default(), &p).unwrap();
    assert_eq!(
        selected[&(0, Point { x: 1, y: 1 })].variant.as_deref(),
        Some("t0_short")
    );
    let errors = match select_nodes(&make(33_000), &Constraints::default(), &p) {
        Err(errors) => errors,
        Ok(_) => panic!("short stem was accepted off 320"),
    };
    assert!(errors
        .iter()
        .any(|d| d.code == DiagnosticCode::UnsupportedCatalog
            && d.message.contains("требуется ровно 32000")));
}
#[test]
fn overlapping_opening_and_beam_are_subtracted_once() {
    let t = topology(vec![edge("e", "wall", (0, 0), (100_000, 0))], 0);
    let masks = vec![
        Mask {
            run_id: "e".into(),
            course_index: 0,
            interval: Interval {
                start: 20_000,
                end: 40_000,
            },
            source: MaskSource::Opening("o".into()),
            coverage: MaskCoverage::FullSectionVoid,
        },
        Mask {
            run_id: "e".into(),
            course_index: 0,
            interval: Interval {
                start: 30_000,
                end: 50_000,
            },
            source: MaskSource::Beam("b".into()),
            coverage: MaskCoverage::FullSectionVoid,
        },
    ];
    let result = calculate(
        &t,
        &Constraints {
            masks,
            ..Default::default()
        },
        &profile(),
    )
    .unwrap();
    assert_eq!(covered(&result.blocks, "e"), 70_000);
    assert!(result
        .blocks
        .iter()
        .all(|b| !((b.start.x < 50_000) && (b.end.x > 20_000))));
}
#[test]
fn lintel_requires_both_solid_supports_and_catalog_length() {
    let t = topology(vec![edge("e", "wall", (0, 0), (100_000, 0))], 0);
    let lintel = LintelCandidate {
        opening_id: "opening".into(),
        run_id: "e".into(),
        course_index: 0,
        span: Interval {
            start: 40_000,
            end: 60_000,
        },
        left_support: Some(Interval {
            start: 35_000,
            end: 40_000,
        }),
        right_support: Some(Interval {
            start: 60_000,
            end: 65_000,
        }),
    };
    let constraints = Constraints {
        lintel_candidates: vec![lintel.clone()],
        ..Default::default()
    };
    let mut p = profile();
    p.bridge_nominal_lengths_centimm = vec![64_000];
    let result = calculate(&t, &constraints, &p).unwrap();
    assert_eq!(covered(&result.blocks, "e"), 100_000);
    assert_eq!(result.blocks.iter().filter(|b| b.is_bridge).count(), 1);
    let mut bad = lintel;
    bad.right_support = None;
    let err = calculate(
        &t,
        &Constraints {
            lintel_candidates: vec![bad],
            ..Default::default()
        },
        &p,
    )
    .unwrap_err();
    assert!(err.iter().any(|d| d.code == DiagnosticCode::InvalidSupport));
}

fn lintel_packet_fixture(
    available: i64,
) -> (Vec<Block>, Constraints, Profile, CourseEdge, Topology) {
    use crate::constraints::{build_constraints, RawOpening};
    use crate::domain::{NormalizedWall, RawPoint};
    let e = edge("packet", "wall", (0, 0), (320_000, 0));
    let mut t = topology(vec![e.clone()], 0);
    t.walls.push(NormalizedWall {
        id: "wall".into(),
        start: e.start,
        end: e.end,
        bottom_start: 0,
        bottom_end: 0,
        top_start: (available + 1) * 6300,
        top_end: (available + 1) * 6300,
        thickness: 19_300,
    });
    let template = t.courses[0].clone();
    t.courses = (0..=available)
        .map(|index| {
            let mut course = template.clone();
            course.index = index;
            course.z = index * 6300;
            course
        })
        .collect();
    let constraints = build_constraints(
        &t,
        &[RawOpening {
            id: "opening".into(),
            start: RawPoint {
                x_mm: 1200.,
                y_mm: 0.,
            },
            end: RawPoint {
                x_mm: 2000.,
                y_mm: 0.,
            },
            bottom_start_mm: 0.,
            bottom_end_mm: 0.,
            top_start_mm: 63.,
            top_end_mm: 63.,
        }],
        &[],
        63.,
        200.,
    )
    .unwrap();
    let mut parts = Vec::new();
    for course in 1..=available {
        for (start, end) in [
            (96_000, 128_000),
            (128_000, 160_000),
            (160_000, 192_000),
            (192_000, 224_000),
        ] {
            parts.push(block(
                &e,
                (course, course * 6300),
                Span { start, end },
                320_000,
                "ordinary",
                Vec::new(),
                Vec::new(),
            ));
        }
    }
    let mut p = profile();
    p.lintel_support_mm = 200.;
    p.bridge_nominal_lengths_centimm = vec![128_000];
    (parts, constraints, p, e, t)
}

fn block_lintel_packet_course(parts: &mut Vec<Block>, e: &CourseEdge, course: i64) {
    let mut stem = block(
        e,
        (course, course * 6300),
        Span {
            start: 160_000,
            end: 192_000,
        },
        320_000,
        "node_T",
        Vec::new(),
        Vec::new(),
    );
    stem.product_key = Some("Type10_1".into());
    stem.start = Point { x: 160_000, y: 0 };
    stem.end = stem.start;
    stem.arms.push(BlockArm {
        edge_id: "stem".into(),
        wall_id: "stem".into(),
        start: stem.start,
        end: Point {
            x: 160_000,
            y: 32_000,
        },
        length_centimm: 32_000,
    });
    parts.push(stem);
}

#[test]
fn short_wall_keeps_valid_courses_and_preserves_the_upper_review_row() {
    for (available, expected) in [(4, vec![1, 3]), (5, vec![1, 3, 5])] {
        let (mut parts, constraints, p, _, t) = lintel_packet_fixture(available);
        assert_eq!(
            constraints
                .lintel_candidates
                .iter()
                .map(|c| c.course_index)
                .collect::<Vec<_>>(),
            expected
        );
        merge_t_lintels(&mut parts, &t, &constraints, &p);
        let courses: Vec<_> = parts
            .iter()
            .filter(|b| b.lintel_is_valid())
            .map(|b| b.course_index)
            .collect();
        assert_eq!(courses, expected);
        assert_eq!(
            parts
                .iter()
                .filter(|b| !b.is_bridge && b.course_index == 4)
                .count(),
            4
        );
    }
}

#[test]
fn shorter_upper_lintel_span_does_not_move_a_valid_packet() {
    let (mut parts, constraints, p, e, t) = lintel_packet_fixture(5);
    parts.retain(|b| b.course_index != 2);
    for (start, end) in [(100_000, 140_000), (140_000, 180_000), (180_000, 220_000)] {
        parts.push(block(
            &e,
            (2, 12_600),
            Span { start, end },
            320_000,
            "ordinary",
            Vec::new(),
            Vec::new(),
        ));
    }
    merge_t_lintels(&mut parts, &t, &constraints, &p);
    assert_eq!(
        parts
            .iter()
            .filter(|b| b.lintel_is_valid())
            .map(|b| b.course_index)
            .collect::<Vec<_>>(),
        vec![1, 3, 5]
    );
    assert_eq!(parts.iter().filter(|b| b.course_index == 2).count(), 3);
}

#[test]
fn isolated_opening_moves_all_rows_for_fewer_cuts_or_shorter_total_length() {
    for prefer_fewer_cuts in [true, false] {
        let (mut parts, constraints, p, e, t) = lintel_packet_fixture(6);
        let shorter_course = if prefer_fewer_cuts { 1 } else { 2 };
        parts.retain(|b| b.course_index != shorter_course);
        for (start, end) in [(100_000, 140_000), (140_000, 180_000), (180_000, 220_000)] {
            let cuts = match (start == 140_000, prefer_fewer_cuts) {
                (true, true) => vec!["Type5_1:x1:y2:run:stem:0".into()],
                (true, false) => vec![
                    "Type5_1:x1:y2:run:stem:0".into(),
                    "Type5_1:x1:y2:run:other-stem:0".into(),
                ],
                (false, _) => Vec::new(),
            };
            parts.push(block(
                &e,
                (shorter_course, shorter_course * 6300),
                Span { start, end },
                320_000,
                "ordinary",
                cuts,
                Vec::new(),
            ));
        }
        if !prefer_fewer_cuts {
            parts
                .iter_mut()
                .find(|b| b.course_index == 1)
                .unwrap()
                .cuts
                .push("Type5_1:x1:y2:run:stem:0".into());
        }

        assert_eq!(merge_t_lintels(&mut parts, &t, &constraints, &p).len(), 3);
        let bridges: Vec<_> = parts.iter().filter(|b| b.lintel_is_valid()).collect();
        assert_eq!(
            bridges.iter().map(|b| b.course_index).collect::<Vec<_>>(),
            [2, 4, 6]
        );
        assert_eq!(
            bridges.iter().map(|b| b.length_centimm).sum::<i64>(),
            if prefer_fewer_cuts { 384_000 } else { 376_000 }
        );
    }
}

#[test]
fn one_real_conflict_moves_all_existing_lintel_layers_together() {
    for (available, expected) in [(4, vec![2, 4]), (6, vec![2, 4, 6])] {
        let (mut parts, constraints, p, e, t) = lintel_packet_fixture(available);
        block_lintel_packet_course(&mut parts, &e, 1);
        let lower_row: Vec<_> = parts
            .iter()
            .filter(|part| part.course_index == 1)
            .cloned()
            .collect();
        let completed = merge_t_lintels(&mut parts, &t, &constraints, &p);
        let expected_completed = expected
            .iter()
            .map(|course| (course - 1, "opening".into()))
            .collect();
        assert_eq!(completed, expected_completed);
        assert_eq!(
            parts
                .iter()
                .filter(|b| b.lintel_is_valid())
                .map(|b| b.course_index)
                .collect::<Vec<_>>(),
            expected
        );
        assert_eq!(
            parts
                .iter()
                .filter(|b| !b.is_bridge && b.course_index == 3)
                .count(),
            4
        );
        assert_eq!(
            parts
                .iter()
                .filter(|part| part.course_index == 1)
                .cloned()
                .collect::<Vec<_>>(),
            lower_row,
            "Moving lintels up must preserve the entire lower row"
        );
    }
}

#[test]
fn packet_shift_retains_the_upper_layer_above_local_wall_height_for_review() {
    let (mut parts, constraints, p, e, mut t) = lintel_packet_fixture(5);
    block_lintel_packet_course(&mut parts, &e, 1);
    // Another wall can supply a global upper course, but not material here.
    let mut upper = t.courses.last().unwrap().clone();
    upper.index = 6;
    upper.z = 37_800;
    t.courses.push(upper);
    let upper_original: Vec<_> = parts
        .iter()
        .filter(|part| part.course_index == 5)
        .cloned()
        .collect();
    let completed = merge_t_lintels(&mut parts, &t, &constraints, &p);
    assert_eq!(
        completed,
        BTreeSet::from([(1, "opening".into()), (3, "opening".into())])
    );
    assert_eq!(
        parts
            .iter()
            .filter(|part| part.lintel_is_valid())
            .map(|part| part.course_index)
            .collect::<Vec<_>>(),
        vec![2, 4]
    );
    assert_eq!(
        serde_json::to_value(
            parts
                .iter()
                .filter(|part| part.course_index == 5)
                .collect::<Vec<_>>()
        )
        .unwrap(),
        serde_json::to_value(&upper_original).unwrap()
    );
}

#[test]
fn packet_shift_keeps_valid_rows_when_another_row_conflicts() {
    let (mut parts, constraints, p, e, t) = lintel_packet_fixture(6);
    block_lintel_packet_course(&mut parts, &e, 1);
    block_lintel_packet_course(&mut parts, &e, 4);
    let completed = merge_t_lintels(&mut parts, &t, &constraints, &p);
    assert_eq!(
        completed,
        BTreeSet::from([(1, "opening".into()), (5, "opening".into())])
    );
    assert_eq!(
        parts
            .iter()
            .filter(|part| part.lintel_is_valid())
            .map(|part| part.course_index)
            .collect::<Vec<_>>(),
        vec![2, 6]
    );
    assert!(parts
        .iter()
        .any(|part| part.is_bridge && !part.lintel_is_valid() && part.course_index == 4));
}

#[test]
fn packet_shift_checks_sloped_wall_height_over_the_supports() {
    let (mut parts, constraints, p, e, mut t) = lintel_packet_fixture(6);
    t.walls[0].top_start = 50_000;
    t.walls[0].top_end = 41_350;
    // Target course 6 fits above the opening itself, but not over its
    // right support. Existing target blocks must not override wall height.
    let upper = constraints
        .lintel_candidates
        .iter()
        .find(|candidate| candidate.course_index == 5)
        .unwrap();
    assert!(!lintel_course_has_wall_height(
        &t,
        &constraints,
        upper,
        &p,
        1
    ));
    block_lintel_packet_course(&mut parts, &e, 1);
    merge_t_lintels(&mut parts, &t, &constraints, &p);
    assert_eq!(
        parts
            .iter()
            .filter(|part| part.lintel_is_valid())
            .map(|part| part.course_index)
            .collect::<Vec<_>>(),
        vec![2, 4]
    );
}

#[test]
fn upper_row_with_insufficient_wall_height_is_retained_in_place() {
    let (mut parts, constraints, p, _, mut t) = lintel_packet_fixture(5);
    t.walls[0].top_start = 35_000;
    t.walls[0].top_end = 35_000;
    let original: Vec<_> = parts
        .iter()
        .filter(|part| part.course_index == 5)
        .cloned()
        .collect();
    merge_t_lintels(&mut parts, &t, &constraints, &p);
    assert_eq!(
        parts
            .iter()
            .filter(|part| part.lintel_is_valid())
            .map(|part| part.course_index)
            .collect::<Vec<_>>(),
        vec![1, 3]
    );
    assert_eq!(
        parts
            .iter()
            .filter(|part| part.course_index == 5)
            .map(|part| part.length_centimm)
            .sum::<i64>(),
        original.iter().map(|part| part.length_centimm).sum::<i64>()
    );
    assert!(parts
        .iter()
        .any(|part| part.course_index == 5 && part.is_bridge && !part.lintel_is_valid()));
}

#[test]
fn packet_shift_keeps_an_upper_gap_for_review_without_losing_other_rows() {
    let (mut parts, constraints, p, e, t) = lintel_packet_fixture(6);
    parts.retain(|part| !(part.course_index == 4 && part.start.x == 128_000));
    block_lintel_packet_course(&mut parts, &e, 1);
    let completed = merge_t_lintels(&mut parts, &t, &constraints, &p);
    assert_eq!(
        completed,
        BTreeSet::from([(1, "opening".into()), (5, "opening".into())])
    );
    assert_eq!(
        parts
            .iter()
            .filter(|part| part.lintel_is_valid())
            .map(|part| part.course_index)
            .collect::<Vec<_>>(),
        vec![2, 6]
    );
    assert!(parts
        .iter()
        .any(|part| part.is_bridge && !part.lintel_is_valid() && part.course_index == 4));
}

#[test]
fn console_preserves_factory_corner_nodes_and_glues_available_three_courses() {
    use crate::domain::RawPoint;
    let e = edge("console", "wall", (-160_000, 0), (109_650, 0));
    let mut p = profile();
    p.bridge_nominal_lengths_centimm = vec![160_000, 275_000];
    let mut constraints = Constraints::default();
    constraints.console_axes.insert(
        "console".into(),
        (
            RawPoint { x_mm: 0., y_mm: 0. },
            RawPoint {
                x_mm: 1096.5,
                y_mm: 0.,
            },
        ),
    );
    let mut parts = Vec::new();
    for course in [58, 60, 62] {
        constraints.lintel_candidates.push(LintelCandidate {
            opening_id: "console".into(),
            run_id: "console".into(),
            course_index: course,
            span: Interval {
                start: 0,
                end: 109_650,
            },
            left_support: None,
            right_support: None,
        });
        for (index, (start, end)) in [
            (0, 64_000),
            (64_000, 128_000),
            (128_000, 192_000),
            (192_000, 269_650),
        ]
        .into_iter()
        .enumerate()
        {
            let mut part = block(
                &e,
                (course, course * 6300),
                Span { start, end },
                269_650,
                "ordinary",
                Vec::new(),
                vec![format!("native-{index}")],
            );
            if index < 2 {
                part.cuts.push(format!(
                    "{}:x{}:y1:native",
                    if index == 0 { "Type8" } else { "Type8_1" },
                    if index == 0 { 3 } else { 1 }
                ));
            } else if index == 2 {
                part.product_key = Some("Type6".into());
                part.cuts.push("Type6:x2:y1:native".into());
                part.arms.push(BlockArm {
                    edge_id: e.edge_id.clone(),
                    wall_id: e.wall_id.clone(),
                    start: part.start,
                    end: part.end,
                    length_centimm: end - start,
                });
            }
            parts.push(part);
        }
    }
    let preserved = parts
        .iter()
        .filter(|part| part.cuts.iter().any(|cut| cut.starts_with("Type8")))
        .map(|part| (part.id.clone(), serde_json::to_value(part).unwrap()))
        .collect::<BTreeMap<_, _>>();
    let completed = merge_t_lintels_at_offset(
        &mut parts,
        &constraints,
        &p,
        0,
        &mut BTreeSet::new(),
        &mut false,
    );
    assert_eq!(completed.len(), 3);
    let bridges: Vec<_> = parts.iter().filter(|part| part.is_bridge).collect();
    assert_eq!(
        bridges
            .iter()
            .map(|part| part.course_index)
            .collect::<Vec<_>>(),
        vec![58, 60, 62]
    );
    assert!(bridges.iter().all(|part| part.start.x == -32_000
        && part.end.x == 109_650
        && part.length_centimm == 141_650
        && part.cuts == vec!["Type6:x2:y1:native"]));
    for (id, value) in preserved {
        assert_eq!(
            serde_json::to_value(parts.iter().find(|part| part.id == id).unwrap()).unwrap(),
            value
        );
    }
}

#[test]
fn t_lintel_replaces_longitudinal_parts_and_shifts_away_from_type10_1() {
    use crate::constraints::{build_constraints, RawOpening};
    use crate::domain::{NormalizedWall, RawPoint};
    let e = edge("e", "wall", (0, 0), (320_000, 0));
    let mut t = topology(vec![e.clone()], 0);
    t.walls.push(NormalizedWall {
        id: "wall".into(),
        start: e.start,
        end: e.end,
        bottom_start: 0,
        bottom_end: 0,
        top_start: 25_200,
        top_end: 25_200,
        thickness: 19_300,
    });
    let template = t.courses[0].clone();
    t.courses = (0..4)
        .map(|index| {
            let mut c = template.clone();
            c.index = index;
            c.z = index * 6_300;
            c
        })
        .collect();
    let c = build_constraints(
        &t,
        &[RawOpening {
            id: "o".into(),
            start: RawPoint {
                x_mm: 1200.0,
                y_mm: 0.0,
            },
            end: RawPoint {
                x_mm: 2000.0,
                y_mm: 0.0,
            },
            bottom_start_mm: 0.0,
            bottom_end_mm: 0.0,
            top_start_mm: 63.0,
            top_end_mm: 63.0,
        }],
        &[],
        63.0,
        200.0,
    )
    .unwrap();
    let mut p = profile();
    p.lintel_support_mm = 200.0;
    p.bridge_nominal_lengths_centimm = vec![128_000];
    let parts = |course, stem: &str| {
        let mut parts = Vec::new();
        for (index, (start, end)) in [
            (96_000, 128_000),
            (128_000, 160_000),
            (160_000, 192_000),
            (192_000, 224_000),
        ]
        .into_iter()
        .enumerate()
        {
            let mut part = block(
                &e,
                (course, course * 6_300),
                Span { start, end },
                320_000,
                "ordinary",
                Vec::new(),
                vec![format!("source-{index}")],
            );
            if index == 1 || index == 2 {
                part.kind = "node_T".into();
                part.product_key = Some("Type6".into());
                part.arms.push(BlockArm {
                    edge_id: "e".into(),
                    wall_id: "wall".into(),
                    start: part.start,
                    end: part.end,
                    length_centimm: end - start,
                });
                part.cuts.push(format!(
                    "Type6:x{}:y{}:e",
                    if index == 1 { 2 } else { 1 },
                    if index == 1 { 1 } else { 3 }
                ));
            }
            parts.push(part);
        }
        let mut stem_part = block(
            &e,
            (course, course * 6_300),
            Span {
                start: 160_000,
                end: 192_000,
            },
            320_000,
            "node_T",
            Vec::new(),
            vec!["stem-source".into()],
        );
        stem_part.product_key = Some(stem.into());
        stem_part.start = Point { x: 160_000, y: 0 };
        stem_part.end = stem_part.start;
        stem_part.arms.push(BlockArm {
            edge_id: "stem".into(),
            wall_id: "stem".into(),
            start: stem_part.start,
            end: Point {
                x: 160_000,
                y: 32_000,
            },
            length_centimm: 32_000,
        });
        parts.push(stem_part);
        parts
    };
    let mut blocked = parts(1, "Type10_1");
    assert!(merge_t_lintels(&mut blocked, &t, &c, &p).is_empty());
    assert!(blocked.iter().all(|b| !b.lintel_is_valid()));
    for offset in [0, 1] {
        let mut blocks = if offset == 0 {
            parts(1, "Type5_1")
        } else {
            let mut blocks = parts(1, "Type10_1");
            blocks.extend(parts(2, "Type5_1"));
            blocks
        };
        let completed = merge_t_lintels(&mut blocks, &t, &c, &p);
        assert!(completed.contains(&(1, "o".into())));
        let bridge = blocks.iter().find(|b| b.is_bridge).unwrap();
        assert_eq!(bridge.course_index, 1 + offset);
        assert_eq!(
            (bridge.start.x, bridge.end.x, bridge.length_centimm),
            (96_000, 224_000, 128_000)
        );
        assert!(bridge.cuts.contains(&"Type6:x3:y1:e".into()));
        assert!(bridge.cuts.contains(&"Type6:x3:y3:e".into()));
        assert_eq!(bridge.source_ids.len(), 5);
        assert_eq!(
            blocks
                .iter()
                .filter(|b| b.course_index == bridge.course_index)
                .count(),
            2
        );
        assert!(blocks.iter().any(|b| b.course_index == bridge.course_index
            && b.product_key.as_deref() == Some("Type5_1")));
        if offset == 1 {
            assert_eq!(blocks.iter().filter(|b| b.course_index == 1).count(), 5);
        }
    }
    // 149 мм недостаточно: склеивается ещё одна деталь с каждой стороны.
    // Ровно 150 мм допустимо даже при ошибочно малом профильном минимуме.
    p.lintel_support_mm = 50.0;
    p.bridge_nominal_lengths_centimm = vec![256_000];
    let chain = |course, boundaries: &[i64]| -> Vec<Block> {
        boundaries
            .windows(2)
            .map(|pair| {
                block(
                    &e,
                    (course, course * 6_300),
                    Span {
                        start: pair[0],
                        end: pair[1],
                    },
                    320_000,
                    "ordinary",
                    Vec::new(),
                    Vec::new(),
                )
            })
            .collect()
    };
    for (boundaries, expected) in [
        (vec![73_100, 105_100, 214_900, 246_900], (73_100, 246_900)),
        (vec![73_000, 105_000, 215_000, 247_000], (105_000, 215_000)),
    ] {
        let mut blocks = chain(1, &boundaries);
        assert!(merge_t_lintels(&mut blocks, &t, &c, &p).contains(&(1, "o".into())));
        let bridge = blocks.iter().find(|b| b.is_bridge).unwrap();
        assert_eq!((bridge.start.x, bridge.end.x), expected);
    }
    let mut blocks = chain(1, &[73_100, 105_100, 214_900, 246_900]);
    blocks.extend(chain(2, &[73_000, 105_000, 215_000, 247_000]));
    merge_t_lintels(&mut blocks, &t, &c, &p);
    let bridge = blocks.iter().find(|b| b.is_bridge).unwrap();
    assert_eq!(bridge.course_index, 2);
    assert_eq!(bridge.length_centimm, 110_000);

    let mut too_high = chain(3, &[105_000, 215_000]);
    let mut first_candidate = c.clone();
    first_candidate
        .lintel_candidates
        .retain(|candidate| candidate.course_index == 1);
    assert!(!merge_t_lintels(&mut too_high, &t, &first_candidate, &p).contains(&(1, "o".into())));
    assert!(too_high
        .iter()
        .all(|part| !part.lintel_is_valid() || part.course_index != 1));

    // Обычная перемычка проходит тот же путь склейки после раскладки.
    let output = calculate_candidate(&t, &c, &p).unwrap();
    let bridge = output
        .layout
        .blocks
        .iter()
        .find(|b| b.lintel_is_valid())
        .unwrap();
    assert!(bridge.start.x <= 105_000 && bridge.end.x >= 215_000);
    assert!(bridge.length_centimm > 110_000);

    let nearby = build_constraints(
        &t,
        &[("left", 1200.0, 1400.0), ("right", 1600.0, 1800.0)].map(|(id, start, end)| RawOpening {
            id: id.into(),
            start: RawPoint {
                x_mm: start,
                y_mm: 0.0,
            },
            end: RawPoint {
                x_mm: end,
                y_mm: 0.0,
            },
            bottom_start_mm: 0.0,
            bottom_end_mm: 0.0,
            top_start_mm: 63.0,
            top_end_mm: 63.0,
        }),
        &[],
        63.0,
        150.0,
    )
    .unwrap();
    let output = calculate_candidate(&t, &nearby, &p).unwrap();
    let bridges: Vec<_> = output
        .layout
        .blocks
        .iter()
        .filter(|block| block.lintel_is_valid())
        .collect();
    assert!(!bridges.is_empty());
    assert!(bridges
        .iter()
        .all(|block| block.source_ids.contains(&"left".into())
            && block.source_ids.contains(&"right".into())));
}

#[test]
fn adjacent_packets_across_runs_choose_complementary_phases_independently_of_ids_and_order() {
    use crate::constraints::{build_constraints, RawOpening};
    use crate::domain::{NormalizedWall, RawPoint};
    let e = edge("axis", "wall", (0, 0), (1_280_000, 0));
    let mut t = topology(vec![e.clone()], 0);
    t.walls.push(NormalizedWall {
        id: "wall".into(),
        start: e.start,
        end: e.end,
        bottom_start: 0,
        bottom_end: 0,
        top_start: 69_300,
        top_end: 69_300,
        thickness: 19_300,
    });
    let template = t.courses[0].clone();
    t.courses = (0..=10)
        .map(|index| {
            let mut course = template.clone();
            course.index = index;
            course.z = index * 6300;
            course
        })
        .collect();
    let mut p = profile();
    p.lintel_support_mm = 150.;
    p.bridge_nominal_lengths_centimm = vec![192_000, 275_000];
    for (left_id, right_id, reverse) in [
        ("left", "right", false),
        ("left", "right", true),
        ("z-left", "a-right", false),
        ("z-left", "a-right", true),
    ] {
        let mut constraints = build_constraints(
            &t,
            &[(left_id, 9146., 10240.), (right_id, 10880., 11840.)].map(|(id, start, end)| {
                RawOpening {
                    id: id.into(),
                    start: RawPoint {
                        x_mm: start,
                        y_mm: 0.,
                    },
                    end: RawPoint {
                        x_mm: end,
                        y_mm: 0.,
                    },
                    bottom_start_mm: 0.,
                    bottom_end_mm: 0.,
                    top_start_mm: 63.,
                    top_end_mm: 63.,
                }
            }),
            &[],
            63.,
            150.,
        )
        .unwrap();
        for candidate in &mut constraints.lintel_candidates {
            candidate.run_id = if candidate.opening_id == left_id {
                "left-run"
            } else {
                "right-run"
            }
            .into();
        }
        let mut parts = Vec::new();
        for course in 1..=10 {
            let boundaries = if course % 2 == 1 {
                vec![896_000, 960_000, 1_024_000, 1_088_000, 1_152_000, 1_216_000]
            } else {
                vec![
                    864_000, 928_000, 992_000, 1_056_000, 1_120_000, 1_184_000, 1_248_000,
                ]
            };
            parts.extend(boundaries.windows(2).map(|pair| {
                block(
                    &e,
                    (course, course * 6300),
                    Span {
                        start: pair[0],
                        end: pair[1],
                    },
                    1_280_000,
                    "ordinary",
                    Vec::new(),
                    Vec::new(),
                )
            }));
        }
        let before: BTreeMap<_, _> = (1..=10)
            .map(|course| {
                (
                    course,
                    parts
                        .iter()
                        .filter(|part| part.course_index == course)
                        .map(|part| part.length_centimm)
                        .sum::<i64>(),
                )
            })
            .collect();
        if reverse {
            parts.reverse();
            constraints.lintel_candidates.reverse();
        }
        assert_eq!(merge_t_lintels(&mut parts, &t, &constraints, &p).len(), 8);
        for (id, expected) in [(left_id, vec![1, 3, 5, 7, 9]), (right_id, vec![2, 4, 6])] {
            let mut bridges: Vec<_> = parts
                .iter()
                .filter(|part| part.is_bridge && part.source_ids.contains(&id.into()))
                .collect();
            bridges.sort_by_key(|part| part.course_index);
            assert_eq!(
                bridges
                    .iter()
                    .map(|part| part.course_index)
                    .collect::<Vec<_>>(),
                expected
            );
        }
        for (course, length) in before {
            assert_eq!(
                parts
                    .iter()
                    .filter(|part| part.course_index == course)
                    .map(|part| part.length_centimm)
                    .sum::<i64>(),
                length
            );
            let bridges: Vec<_> = parts
                .iter()
                .filter(|part| part.is_bridge && part.course_index == course)
                .collect();
            for left in &bridges {
                for right in &bridges {
                    if left.id != right.id {
                        assert!(left.end.x <= right.start.x || right.end.x <= left.start.x);
                    }
                }
            }
        }
    }
}

#[test]
fn real_640_pier_optimizes_independent_sets_without_splitting_shared_stock() {
    use crate::constraints::{build_constraints, RawOpening};
    use crate::domain::{NormalizedWall, RawPoint};
    let e = edge("e", "wall", (1_408_000, 576_000), (1_408_000, 992_000));
    let mut t = topology(vec![e.clone()], 38);
    t.courses[0].z = 214_200;
    let mut below = t.courses[0].clone();
    below.index = 37;
    below.z = 207_900;
    t.courses.push(below);
    let mut next = t.courses[0].clone();
    next.index = 39;
    next.z = 220_500;
    t.courses.push(next);
    t.walls.push(NormalizedWall {
        id: "wall".into(),
        start: e.start,
        end: e.end,
        bottom_start: -25_200,
        bottom_end: -25_200,
        top_start: 300_000,
        top_end: 300_000,
        thickness: 19_300,
    });
    let constraints = build_constraints(
        &t,
        &[("lower", 7040.0, 6066.0), ("upper", 8654.0, 7680.0)].map(|(id, start, end)| {
            RawOpening {
                id: id.into(),
                start: RawPoint {
                    x_mm: 14080.0,
                    y_mm: start,
                },
                end: RawPoint {
                    x_mm: 14080.0,
                    y_mm: end,
                },
                bottom_start_mm: 0.0,
                bottom_end_mm: 0.0,
                top_start_mm: 2142.0,
                top_end_mm: 2142.0,
            }
        }),
        &[],
        63.0,
        150.0,
    )
    .unwrap();
    assert_eq!(constraints.lintel_candidates.len(), 2);
    let parts = |course, boundaries: &[i64]| -> Vec<Block> {
        boundaries
            .windows(2)
            .map(|pair| {
                block(
                    &e,
                    (course, course * 6_300 - 25_200),
                    Span {
                        start: pair[0] - 576_000,
                        end: pair[1] - 576_000,
                    },
                    416_000,
                    "ordinary",
                    Vec::new(),
                    Vec::new(),
                )
            })
            .collect()
    };
    let mut p = profile();
    p.lintel_support_mm = 150.0;
    p.bridge_nominal_lengths_centimm = vec![275_000];
    let mut current = parts(
        38,
        &[
            576_000, 640_000, 704_000, 768_000, 832_000, 896_000, 960_000, 992_000,
        ],
    );
    assert_eq!(merge_t_lintels(&mut current, &t, &constraints, &p).len(), 1);
    assert_eq!(
        current
            .iter()
            .filter(|block| block.lintel_is_valid())
            .count(),
        1
    );
    let mut blocks = parts(
        38,
        &[
            576_000, 640_000, 704_000, 768_000, 832_000, 896_000, 960_000, 992_000,
        ],
    );
    blocks.extend(parts(
        39,
        &[
            576_000, 608_000, 672_000, 736_000, 800_000, 864_000, 928_000, 992_000,
        ],
    ));
    let completed = merge_t_lintels(&mut blocks, &t, &constraints, &p);
    assert_eq!(
        completed,
        BTreeSet::from([(38, "lower".into()), (38, "upper".into())])
    );
    let bridges: Vec<_> = blocks
        .iter()
        .filter(|block| block.lintel_is_valid())
        .collect();
    assert_eq!(bridges.len(), 2);
    assert_eq!(
        bridges
            .iter()
            .map(|block| block.course_index)
            .collect::<BTreeSet<_>>(),
        BTreeSet::from([38, 39])
    );
    assert_eq!(
        blocks
            .iter()
            .filter(|part| part.course_index <= 39)
            .map(|part| part.length_centimm)
            .sum::<i64>(),
        832_000
    );
}

#[test]
fn narrow_pier_is_included_once_and_unavailable_maximum_is_a_warning() {
    let t = topology(vec![edge("e", "wall", (0, 0), (140_000, 0))], 0);
    let candidate = |id: &str, start, end| LintelCandidate {
        opening_id: id.into(),
        run_id: "e".into(),
        course_index: 0,
        span: Interval { start, end },
        left_support: Some(Interval {
            start: start - 5_000,
            end: start,
        }),
        right_support: Some(Interval {
            start: end,
            end: end + 5_000,
        }),
    };
    let c = Constraints {
        lintel_candidates: vec![
            candidate("a", 40_000, 60_000),
            candidate("b", 80_000, 100_000),
        ],
        ..Default::default()
    };
    let mut p = profile();
    p.bridge_nominal_lengths_centimm = vec![128_000];
    let result = calculate(&t, &c, &p).unwrap();
    let bridges: Vec<_> = result.blocks.iter().filter(|b| b.is_bridge).collect();
    assert_eq!(bridges.len(), 1);
    assert_eq!(bridges[0].length_centimm, 90_000);
    assert!(
        bridges[0].source_ids.contains(&"a".into()) && bridges[0].source_ids.contains(&"b".into())
    );
    assert_eq!(covered(&result.blocks, "e"), 140_000);
    p.bridge_nominal_lengths_centimm = vec![30_000];
    let fallback = calculate_candidate(&t, &c, &p).unwrap();
    assert!(fallback.layout.blocks.iter().all(|b| !b.is_bridge));
    assert_eq!(covered(&fallback.layout.blocks, "e"), 140_000);
    assert!(fallback
        .diagnostics
        .iter()
        .any(|d| d.code == DiagnosticCode::InvalidSupport));
}
#[test]
fn canonical_l_catalog_rotates_with_geometry() {
    let mut p = profile();
    p.nodes.push(NodeSpec {
        kind: "L".into(),
        phase: 0,
        variant: None,
        rays: vec![
            RayLength {
                direction_deg: 0,
                length_centimm: 5_000,
            },
            RayLength {
                direction_deg: 90,
                length_centimm: 7_000,
            },
        ],
    });
    let t = local_topology(
        vec![
            edge("north", "n", (0, 0), (0, 30_000)),
            edge("west", "w", (-30_000, 0), (0, 0)),
        ],
        0,
    );
    let result = calculate(&t, &Constraints::default(), &p).unwrap();
    let node = result.blocks.iter().find(|b| b.kind == "node_L").unwrap();
    assert_eq!(node.arms.len(), 2);
    assert!(node
        .arms
        .iter()
        .any(|a| a.edge_id == "north" && a.length_centimm == 5_000));
    assert!(node
        .arms
        .iter()
        .any(|a| a.edge_id == "west" && a.length_centimm == 7_000));
}
#[test]
fn legacy_family_materializes_two_physical_l_parts() {
    let mut p = profile();
    p.node_assembly_family = Some("forestbrick_legacy_observed".into());
    p.nodes = vec![NodeSpec {
        kind: "L".into(),
        phase: 0,
        variant: None,
        rays: vec![
            RayLength {
                direction_deg: 0,
                length_centimm: 32_000,
            },
            RayLength {
                direction_deg: 90,
                length_centimm: 64_000,
            },
        ],
    }];
    let t = topology(
        vec![
            edge("east", "east", (0, 0), (100_000, 0)),
            edge("north", "north", (0, 0), (0, 100_000)),
        ],
        0,
    );
    let result = calculate(&t, &Constraints::default(), &p).unwrap();
    let parts: Vec<_> = result
        .blocks
        .iter()
        .filter(|b| b.kind == "node_L")
        .collect();
    assert_eq!(parts.len(), 2);
    assert!(parts
        .iter()
        .all(|p| p.product_key.is_some() && p.catalog_status == "KnownPattern"));
    assert_eq!(covered(&result.blocks, "east"), 100_000);
    assert_eq!(covered(&result.blocks, "north"), 100_000);
}
#[test]
fn rotated_y_keeps_one_owner_and_both_rays() {
    let mut p = profile();
    p.nodes.push(NodeSpec {
        kind: "Y".into(),
        phase: 0,
        variant: None,
        rays: vec![
            RayLength {
                direction_deg: 0,
                length_centimm: 5_000,
            },
            RayLength {
                direction_deg: 135,
                length_centimm: 6_000,
            },
        ],
    });
    let t = local_topology(
        vec![
            edge("n", "n", (0, 0), (0, 30_000)),
            edge("sw", "sw", (-30_000, -30_000), (0, 0)),
        ],
        0,
    );
    let result = calculate(&t, &Constraints::default(), &p).unwrap();
    let nodes: Vec<_> = result
        .blocks
        .iter()
        .filter(|b| b.kind == "node_Y")
        .collect();
    assert_eq!(nodes.len(), 1);
    assert_eq!(nodes[0].arms.len(), 2);
    for id in ["n", "sw"] {
        assert!(nodes[0].arms.iter().any(|a| a.edge_id == id));
    }
}
#[test]
fn short_fragments_never_absorb_a_long_neighbour_or_remove_150mm_rust() {
    let mut p = profile();
    p.minimum_cut_centimm = 15_000;
    p.maximum_special_blank_centimm = Some(128_000);
    let pieces =
        choose_pieces_with_roof_ends(0, 74_000, &p, 0, Some(10_000), false, false).unwrap();
    assert_eq!(
        pieces.iter().map(|p| p.0).collect::<Vec<_>>(),
        vec![10_000, 64_000]
    );
    let pieces =
        choose_pieces_with_roof_ends(0, 79_000, &p, 0, Some(15_000), false, false).unwrap();
    assert_eq!(
        pieces.iter().map(|p| p.0).collect::<Vec<_>>(),
        vec![15_000, 64_000]
    );
}

#[test]
fn finalize_beam_removes_rear_and_vertical_bridges_and_creates_two_parts() {
    let request: crate::api::LayoutRequest = serde_json::from_value(serde_json::json!({
            "schema_version":1,"request_id":"split","snapshot_hash":"a".repeat(64),"z0_mm":0,
            "wall_volumes":[{"guid":"w","startXmm":0,"startYmm":0,"endXmm":640,"endYmm":0,
                "startBottomZmm":0,"endBottomZmm":0,"startTopZmm":63,"endTopZmm":63,"thicknessMm":193,"purposeType":1}],
            "beams":[{"guid":"b","startXmm":320,"startYmm":-500,"startZmm":20,
                "endXmm":320,"endYmm":96.5,"endZmm":20,
                "geometry":{"widthMm":160,"heightMm":20,"heightDirectionX":0,"heightDirectionY":0,"heightDirectionZ":1}}]
        })).unwrap();
    let e = edge("e", "w", (0, 0), (64_000, 0));
    let mut input = block(
        &e,
        (0, 0),
        Span {
            start: 0,
            end: 64_000,
        },
        64_000,
        "ordinary",
        Vec::new(),
        vec!["wall:w".into()],
    );
    input.wall_id = "run:0:0:64000:0".into();
    let parts = finalize_parts(&request, &profile(), &[input]).unwrap();
    assert_eq!(parts.len(), 2);
    assert_eq!(
        parts.iter().map(|p| p.length_centimm).collect::<Vec<_>>(),
        vec![24_000, 24_000]
    );
    assert_eq!(parts[0].end.x, 24_000);
    assert_eq!(parts[1].start.x, 40_000);
    assert!(!parts[0].natural_end_right() && parts[0].hide_spikes_right());
    assert!(!parts[1].natural_end_left() && parts[1].hide_spikes_left());
    assert!(parts[0].natural_end_left() && parts[0].hide_spikes_left());
    assert!(parts[1].natural_end_right() && parts[1].hide_spikes_right());
    assert!(parts
        .iter()
        .all(|p| p.catalog_nominal_centimm == Some(p.length_centimm) && p.cuts.is_empty()));
    assert_eq!(finalize_parts(&request, &profile(), &parts).unwrap(), parts);
}

#[test]
fn inclined_beams_leave_full_parts_in_every_direction() {
    for degrees in [0_i32, 90, 180, 270] {
        let angle = f64::from(degrees).to_radians();
        let (ux, uy) = (angle.cos().round(), angle.sin().round());
        let axis_length = 640.0_f64.hypot(200.0);
        let hx = -200.0 / axis_length;
        let hz = 640.0 / axis_length;
        let request: crate::api::LayoutRequest = serde_json::from_value(serde_json::json!({
                "schema_version":1,"request_id":"inclined-split","snapshot_hash":"a".repeat(64),"z0_mm":0,
                "wall_volumes":[{"guid":"w","startXmm":0,"startYmm":0,"endXmm":640.0*ux,"endYmm":640.0*uy,
                    "startBottomZmm":0,"endBottomZmm":0,"startTopZmm":63,"endTopZmm":63,"thicknessMm":193,"purposeType":1}],
                "beams":[{"guid":"b","startXmm":0,"startYmm":0,"startZmm":-100,
                    "endXmm":640.0*ux,"endYmm":640.0*uy,"endZmm":100,
                    "geometry":{"widthMm":100,"heightMm":50,"heightDirectionX":hx*ux,"heightDirectionY":hx*uy,"heightDirectionZ":hz}}]
            })).unwrap();
        let e = edge(
            "e",
            "w",
            (0, 0),
            ((64_000.0 * ux) as i64, (64_000.0 * uy) as i64),
        );
        let input = block(
            &e,
            (0, 0),
            Span {
                start: 0,
                end: 64_000,
            },
            64_000,
            "ordinary",
            Vec::new(),
            vec!["wall:w".into()],
        );
        let parts = finalize_parts(&request, &profile(), &[input]).unwrap();
        assert_eq!(parts.len(), 1, "direction {degrees}");
        assert_eq!(parts[0].length_centimm, 64_000);
        assert!(parts[0].obstacle_ends().is_empty());
        assert!(parts
            .iter()
            .all(|part| part.cuts.is_empty() && part.z_centimm == 0));
        assert_eq!(finalize_parts(&request, &profile(), &parts).unwrap(), parts);
        let physical = crate::materialize::materialize(&request, &parts, &profile()).unwrap();
        assert!(physical
            .physical
            .blocks
            .iter()
            .flat_map(|b| &b.bodies)
            .flat_map(|m| &m.vertices)
            .all(|v| v[2].abs() < 1e-7 || (v[2] - 63.0).abs() < 1e-7));
    }
}

#[test]
fn finalize_retains_recorded_beam_cuts_when_request_has_no_obstacle() {
    let request: crate::api::LayoutRequest = serde_json::from_value(serde_json::json!({
            "schema_version":1,"request_id":"neighbour","snapshot_hash":"b".repeat(64),"z0_mm":0,
            "wall_volumes":[{"guid":"w","startXmm":0,"startYmm":0,"endXmm":1280,"endYmm":0,
                "startBottomZmm":0,"endBottomZmm":0,"startTopZmm":63,"endTopZmm":63,"thicknessMm":193,"purposeType":1}]
        })).unwrap();
    let e = edge("e", "w", (0, 0), (128_000, 0));
    let mut input = block(
        &e,
        (0, 0),
        Span {
            start: 32_000,
            end: 96_000,
        },
        128_000,
        "ordinary",
        vec!["beam_volume:b".into()],
        Vec::new(),
    );
    input
        .ends
        .record_cut(true, 0, CutSource::Beam("b".into()))
        .unwrap();
    input
        .ends
        .record_cut(false, input.length_centimm, CutSource::Beam("b".into()))
        .unwrap();
    let recorded = input.ends.clone();
    let parts = finalize_parts(&request, &profile(), &[input]).unwrap();
    assert!(parts[0].hide_spikes_left() && parts[0].hide_spikes_right());
    assert!(parts[0].natural_end_left() && parts[0].natural_end_right());
    assert_eq!(parts[0].ends, recorded);
}

#[test]
fn free_end_cut_keeps_source_wall_guid_instead_of_merged_run_id() {
    let request: crate::api::LayoutRequest = serde_json::from_value(serde_json::json!({
            "schema_version":1,"z0_mm":0,
            "wall_volumes":[{"guid":"source-wall","startXmm":0,"startYmm":0,"endXmm":1280,"endYmm":0,
                "startBottomZmm":0,"endBottomZmm":0,"startTopZmm":63,"endTopZmm":63,"thicknessMm":193,"purposeType":1}]
        })).unwrap();
    let run = edge("run:0:0:128000:0", "run:0:0:128000:0", (0, 0), (128_000, 0));
    let input = block(
        &run,
        (0, 0),
        Span {
            start: 0,
            end: 64_000,
        },
        128_000,
        "ordinary",
        Vec::new(),
        vec!["wall:source-wall".into()],
    );
    let parts = finalize_parts(&request, &profile(), &[input]).unwrap();
    assert_eq!(
        parts[0].ends.left().face().unwrap().sources,
        vec![CutSource::Wall("source-wall".into())]
    );
    assert!(parts[0].ends.right().face().is_none());
}

#[test]
fn finalize_normalizes_only_exact_encoded_five_mm_beam_end() {
    let mut p = profile();
    p.world_joint_policy = Some("affine_checkerboard_v1".into());
    for end in [0.0, 5.0] {
        let request: crate::api::LayoutRequest = serde_json::from_value(serde_json::json!({
                "schema_version":1,"request_id":"nominal","snapshot_hash":"c".repeat(64),"z0_mm":0,
                "wall_volumes":[{"guid":"w","startXmm":-640,"startYmm":0,"endXmm":640,"endYmm":0,
                    "startBottomZmm":0,"endBottomZmm":0,"startTopZmm":63,"endTopZmm":63,"thicknessMm":193,"purposeType":1}],
                "beams":[{"guid":"b","startXmm":-640,"startYmm":0,"startZmm":0,
                    "endXmm":end,"endYmm":0,"endZmm":0,
                    "geometry":{"widthMm":193,"heightMm":63,"heightDirectionX":0,"heightDirectionY":0,"heightDirectionZ":1}}]
            })).unwrap();
        let e = edge("e", "w", (0, 0), (64_000, 0));
        let input = block(
            &e,
            (0, 0),
            Span {
                start: 0,
                end: 64_000,
            },
            64_000,
            "ordinary",
            Vec::new(),
            Vec::new(),
        );
        let parts = finalize_parts(&request, &p, &[input]).unwrap();
        assert_eq!(parts.len(), 1);
        assert_eq!(parts[0].length_centimm, 64_000);
        assert_eq!(parts[0].start.x, 0);
        assert!(parts[0].natural_end_left() && parts[0].hide_spikes_left());
        assert_eq!(request.beams[0].end_xmm, end);
    }
}

#[test]
fn finalize_rejects_deep_component_tree_before_recursive_overflow() {
    let request: crate::api::LayoutRequest = serde_json::from_value(serde_json::json!({
            "schema_version":1,"request_id":"depth","snapshot_hash":"d".repeat(64),"z0_mm":0,
            "wall_volumes":[{"guid":"w","startXmm":0,"startYmm":0,"endXmm":1280,"endYmm":0,
                "startBottomZmm":0,"endBottomZmm":0,"startTopZmm":63,"endTopZmm":63,"thicknessMm":193,"purposeType":1}]
        })).unwrap();
    let e = edge("e", "w", (0, 0), (64_000, 0));
    let template = block(
        &e,
        (0, 0),
        Span {
            start: 0,
            end: 64_000,
        },
        64_000,
        "ordinary",
        Vec::new(),
        Vec::new(),
    );
    let mut nested = template.clone();
    for _ in 0..18 {
        let mut parent = template.clone();
        parent.components = vec![nested];
        nested = parent;
    }
    let error = finalize_parts(&request, &profile(), &[nested]).unwrap_err();
    assert_eq!(error.code, "GEOMETRY_LIMIT");
}

#[test]
fn gable_shortens_typed_stock_at_the_same_course_boundary_in_every_direction() {
    for rotation in [0, 90, 180, 270] {
        for rising in [false, true] {
            let (dx, dy) = match rotation {
                0 => (640, 0),
                90 => (0, 640),
                180 => (-640, 0),
                _ => (0, -640),
            };
            let request: crate::api::LayoutRequest = serde_json::from_value(serde_json::json!({
                    "schema_version":1,"request_id":"typed-gable","snapshot_hash":"e".repeat(64),"z0_mm":0,
                    "wall_volumes":[{"guid":"w","startXmm":0,"startYmm":0,"endXmm":dx,"endYmm":dy,
                        "startBottomZmm":-63,"endBottomZmm":-63,
                        "startTopZmm":if rising {0} else {252},"endTopZmm":if rising {252} else {0},
                        "thicknessMm":193,"purposeType":1}]
                })).unwrap();
            let e = edge("e", "w", (0, 0), (dx * 100, dy * 100));
            let mut input = block(
                &e,
                (1, 6300),
                Span {
                    start: 0,
                    end: 64000,
                },
                64000,
                "node_T",
                vec!["Type6:x2:y1:w".into()],
                vec!["wall:w".into()],
            );
            input.product_key = Some("Type6".into());
            let p = profile();
            let parts = finalize_parts(&request, &p, &[input]).unwrap();
            assert_eq!(parts.len(), 1);
            let part = &parts[0];
            // Topology uses top > course bottom on the common 0.01 mm grid.
            assert_eq!(part.length_centimm, 47999);
            assert_eq!(part.z_centimm, 6300);
            assert!(part.cuts.iter().any(|cut| cut.starts_with(if rising {
                "Type6:p15999:"
            } else {
                "Type6:p32000:"
            })));
            assert_eq!(finalize_parts(&request, &p, &parts).unwrap(), parts);
            let standard = crate::exchange::from_layout_request(&request, &p).unwrap();
            let codes =
                crate::code_result::export_blocks(&standard, &request, &p, &parts, &[]).unwrap();
            let product = &codes["blocks"][0];
            assert_eq!(product["length_mm"], 479.99);
            assert_eq!(product["height_mm"], 63.0);
            assert_eq!(product["node_cuts"].as_array().unwrap().len(), 1);
            assert!(product["trims"]
                .as_array()
                .unwrap()
                .iter()
                .all(|trim| trim["kind"] != "wall_boundary" && trim["kind"] != "opening_slope"));
            let physical = crate::materialize::materialize(&request, &parts, &p).unwrap();
            assert!(!physical.physical.blocks.is_empty());
            assert!(physical
                .physical
                .blocks
                .iter()
                .flat_map(|b| &b.bodies)
                .flat_map(|m| &m.vertices)
                .all(|v| (v[2] - 63.0).abs() < 1e-7 || (v[2] - 126.0).abs() < 1e-7));
        }
    }
}

#[test]
fn factory_320_and_640_ends_touching_opening_remove_five_once() {
    for length in [32_000, 64_000] {
        let mut request: crate::api::LayoutRequest = serde_json::from_value(serde_json::json!({
                "schema_version":1,"request_id":"opening-contact","snapshot_hash":"e".repeat(64),"z0_mm":0,
                "wall_volumes":[{"guid":"w","startXmm":-640,"startYmm":0,"endXmm":1280,"endYmm":0,
                    "startBottomZmm":0,"endBottomZmm":0,"startTopZmm":63,"endTopZmm":63,"thicknessMm":193,"purposeType":1}],
                "opening_volumes":[{"guid":"o","openingType":"WINDOW",
                    "startXmm":length as f64 / 100.0,"startYmm":0,"endXmm":length as f64 / 100.0+160.0,"endYmm":0,
                    "startBottomZmm":0,"endBottomZmm":0,"startTopZmm":63,"endTopZmm":63}]
            })).unwrap();
        let e = edge("e", "w", (0, 0), (length, 0));
        let input = block(
            &e,
            (0, 0),
            Span {
                start: 0,
                end: length,
            },
            length,
            "ordinary",
            Vec::new(),
            vec!["wall:w".into()],
        );
        let parts = finalize_parts(&request, &profile(), std::slice::from_ref(&input)).unwrap();
        assert_eq!(parts.len(), 1);
        assert_eq!(parts[0].length_centimm, length);
        assert!(parts[0].natural_end_right() && parts[0].hide_spikes_right());
        assert!(parts[0].natural_end_left() && !parts[0].hide_spikes_left());
        let rendered = crate::materialize::materialize(&request, &parts, &profile()).unwrap();
        let volume: f64 = rendered
            .physical
            .blocks
            .iter()
            .flat_map(|part| &part.bodies)
            .map(crate::solid_geometry::volume)
            .sum();
        assert!((volume - (length as f64 / 100.0 - 5.0) * 193.0 * 63.0).abs() < 1e-4);

        // Разрез внутри исходного изделия не получает дополнительного -5.
        request.opening_volumes[0].start_xmm = 100.0;
        request.opening_volumes[0].end_xmm = 260.0;
        let parts = finalize_parts(&request, &profile(), &[input]).unwrap();
        assert_eq!(parts.len(), 2);
        assert!(!parts[0].natural_end_right() && parts[0].hide_spikes_right());
        assert!(!parts[1].natural_end_left() && parts[1].hide_spikes_left());
        let rendered = crate::materialize::materialize(&request, &parts, &profile()).unwrap();
        let volume: f64 = rendered
            .physical
            .blocks
            .iter()
            .flat_map(|part| &part.bodies)
            .map(crate::solid_geometry::volume)
            .sum();
        assert!((volume - (length as f64 / 100.0 - 160.0) * 193.0 * 63.0).abs() < 1e-4);
    }
}

#[test]
fn type8_fragment_320_has_straight_artificial_end_at_opening() {
    let request: crate::api::LayoutRequest = serde_json::from_value(serde_json::json!({
            "schema_version":1,"request_id":"type8-contact","snapshot_hash":"f".repeat(64),"z0_mm":0,
            "wall_volumes":[{"guid":"w","startXmm":-640,"startYmm":0,"endXmm":1280,"endYmm":0,
                "startBottomZmm":0,"endBottomZmm":0,"startTopZmm":63,"endTopZmm":63,"thicknessMm":193,"purposeType":1}],
            "opening_volumes":[{"guid":"o","openingType":"OPENING","startXmm":320,"startYmm":0,"endXmm":1280,"endYmm":0,
                "startBottomZmm":0,"endBottomZmm":0,"startTopZmm":63,"endTopZmm":63}]
        })).unwrap();
    let e = edge("e", "w", (0, 0), (64_000, 0));
    let mut input = block(
        &e,
        (0, 0),
        Span {
            start: 0,
            end: 64_000,
        },
        64_000,
        "node_T",
        vec!["Type8:x1:y1:e".into()],
        vec!["wall:w".into()],
    );
    input.product_key = Some("Type8".into());
    input.catalog_nominal_centimm = Some(64_000);
    let parts = finalize_parts(&request, &profile(), &[input]).unwrap();
    assert_eq!(parts.len(), 1);
    assert_eq!(parts[0].length_centimm, 32_000);
    assert!(parts[0].natural_end_left() && !parts[0].hide_spikes_left());
    assert!(!parts[0].natural_end_right() && parts[0].hide_spikes_right());
    let rendered = crate::materialize::materialize(&request, &parts, &profile()).unwrap();
    let rightmost = rendered
        .physical
        .blocks
        .iter()
        .flat_map(|part| &part.bodies)
        .flat_map(|mesh| &mesh.vertices)
        .map(|point| point[0])
        .fold(f64::NEG_INFINITY, f64::max);
    assert!((rightmost - 320.0).abs() < 1e-6);
}

#[test]
fn mixed_opening_reveal_aligns_short_artificial_node_once() {
    let request: crate::api::LayoutRequest = serde_json::from_value(serde_json::json!({
            "schema_version":1,"request_id":"mixed-reveal","snapshot_hash":"f".repeat(64),"z0_mm":0,
            "wall_volumes":[{"guid":"w","startXmm":-640,"startYmm":0,"endXmm":1280,"endYmm":0,
                "startBottomZmm":0,"endBottomZmm":0,"startTopZmm":126,"endTopZmm":126,"thicknessMm":193,"purposeType":1}],
            "opening_volumes":[{"guid":"o","openingType":"WINDOW","startXmm":320,"startYmm":0,"endXmm":1280,"endYmm":0,
                "startBottomZmm":0,"endBottomZmm":0,"startTopZmm":126,"endTopZmm":126}]
        })).unwrap();
    let e = edge("e", "w", (0, 0), (64_000, 0));
    let mut short = block(
        &e,
        (0, 0),
        Span {
            start: 0,
            end: 64_000,
        },
        64_000,
        "node_T",
        vec!["Type8:x1:y1:e".into()],
        vec!["wall:w".into()],
    );
    short.product_key = Some("Type8".into());
    let mut reference = block(
        &e,
        (1, 6300),
        Span {
            start: 0,
            end: 64_000,
        },
        64_000,
        "ordinary",
        Vec::new(),
        vec!["wall:w".into()],
    );
    reference.start.x = -32_000;
    reference.end.x = 32_000;
    let parts = finalize_parts(&request, &profile(), &[short.clone(), reference]).unwrap();
    assert_eq!(parts[0].length_centimm, 31_500);
    assert_eq!(parts[0].end.x, 31_500);
    assert!(!parts[0].natural_end_right() && parts[0].hide_spikes_right());
    assert!(parts[0].cuts.iter().any(|cut| cut.starts_with("Type8:p0:")));
    assert_eq!(parts[1].length_centimm, 64_000);
    assert_eq!(parts[1].end.x, 32_000);
    assert!(parts[1].natural_end_right() && parts[1].hide_spikes_right());
    assert_eq!(finalize_parts(&request, &profile(), &parts).unwrap(), parts);
    let rendered = crate::materialize::materialize(&request, &parts, &profile()).unwrap();
    for physical in &rendered.physical.blocks {
        let max = physical
            .bodies
            .iter()
            .flat_map(|body| &body.vertices)
            .map(|point| point[0])
            .fold(f64::NEG_INFINITY, f64::max);
        assert!((max - 315.0).abs() < 1e-6);
    }
    // Без натуральной опорной плоскости все искусственные торцы остаются номинальными.
    let alone = finalize_parts(&request, &profile(), &[short.clone()]).unwrap();
    assert_eq!(alone[0].length_centimm, 32_000);
    let mut long_artificial = parts[1].clone();
    long_artificial.id = "long-artificial".into();
    long_artificial.ends = crate::end_state::EndStates::from_flags(
        long_artificial.hide_spikes_left(),
        long_artificial.hide_spikes_right(),
        long_artificial.natural_end_left(),
        false,
    );
    let both = finalize_parts(&request, &profile(), &[parts[1].clone(), long_artificial]).unwrap();
    assert_eq!(both[1].length_centimm, 64_000);
    assert_eq!(both[1].end.x, 32_000);
    for purpose in ["DOOR", "OPENING"] {
        let mut other_request = request.clone();
        other_request.opening_volumes[0].opening_type = purpose.into();
        let aligned = finalize_parts(
            &other_request,
            &profile(),
            &[short.clone(), parts[1].clone()],
        )
        .unwrap();
        assert_eq!(aligned[0].length_centimm, 31_500);
        assert_eq!(aligned[1].length_centimm, 64_000);
        assert_eq!(
            finalize_parts(&other_request, &profile(), &aligned).unwrap(),
            aligned
        );
    }
}

#[test]
fn reversed_b07_and_forward_b21_remove_factory_spikes_at_both_gap_edges() {
    let mut p = profile();
    p.world_joint_policy = Some("affine_checkerboard_v1".into());
    let request: crate::api::LayoutRequest = serde_json::from_value(serde_json::json!({
            "schema_version":1,"request_id":"b21-b07-contact","snapshot_hash":"7".repeat(64),"z0_mm":-252,
            "wall_volumes":[{"guid":"w","startXmm":0,"startYmm":320,"endXmm":8000,"endYmm":320,
                "startBottomZmm":-252,"endBottomZmm":-252,"startTopZmm":3000,"endTopZmm":3000,"thicknessMm":193,"purposeType":1}],
            "beams":[{"guid":"B21","startXmm":-896.5,"startYmm":320,"startZmm":2268,"endXmm":1920,"endYmm":320,"endZmm":2268,
                "geometry":{"widthMm":160,"heightMm":315,"heightDirectionX":-6.796219940376209e-17,"heightDirectionY":-1.689582373646205e-32,"heightDirectionZ":1}},
                {"guid":"B07","startXmm":7685,"startYmm":320,"startZmm":2268,"endXmm":3200,"endYmm":320,"endZmm":2268,
                "geometry":{"widthMm":160,"heightMm":315,"heightDirectionX":4.6648026244754483e-17,"heightDirectionY":-5.16443349516189e-34,"heightDirectionZ":1}}]
        })).unwrap();
    let e = edge("e", "w", (0, 32_000), (800_000, 32_000));
    let left = block(
        &e,
        (44, 252_000),
        Span {
            start: 192_000,
            end: 256_000,
        },
        800_000,
        "ordinary",
        Vec::new(),
        vec!["wall:w".into()],
    );
    let right = block(
        &e,
        (44, 252_000),
        Span {
            start: 256_000,
            end: 320_000,
        },
        800_000,
        "ordinary",
        Vec::new(),
        vec!["wall:w".into()],
    );
    let parts = finalize_parts(&request, &p, &[left, right]).unwrap();
    assert_eq!(
        parts
            .iter()
            .map(|part| part.length_centimm)
            .collect::<Vec<_>>(),
        vec![64_000, 64_000]
    );
    assert!(parts[0].natural_end_left() && parts[0].hide_spikes_left());
    assert!(!parts[0].hide_spikes_right() && !parts[1].hide_spikes_left());
    assert!(parts[1].natural_end_right() && parts[1].hide_spikes_right());
    let physical = crate::materialize::materialize(&request, &parts, &p)
        .unwrap()
        .physical;
    let leftmost = physical.blocks[0]
        .bodies
        .iter()
        .flat_map(|mesh| &mesh.vertices)
        .map(|point| point[0])
        .fold(f64::INFINITY, f64::min);
    let rightmost = physical.blocks[1]
        .bodies
        .iter()
        .flat_map(|mesh| &mesh.vertices)
        .map(|point| point[0])
        .fold(f64::NEG_INFINITY, f64::max);
    assert!((leftmost - 1925.0).abs() < 1e-6);
    assert!((rightmost - 3195.0).abs() < 1e-6);
}
