//! Shared contract for the layout planner and its consumers.
use crate::{domain::Point, end_state::EndStates};
use serde::{Deserialize, Serialize};
pub(crate) const LINTEL_REVIEW_REQUIRED: &str = "lintel_review_required:";
#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct Profile {
    pub profile_id: String,
    pub revision: String,
    pub catalog_version: String,
    #[serde(default)]
    pub node_assembly_family: Option<String>,
    #[serde(default)]
    pub world_joint_policy: Option<String>,
    pub lintel_support_mm: f64,
    #[serde(default)]
    pub longitudinal_full_wall_thickness: bool,
    #[serde(default)]
    pub full_course_clearance: bool,
    #[serde(default)]
    pub assembly_clearance_mm: f64,
    pub ordinary_length_centimm: i64,
    #[serde(default)]
    pub maximum_ordinary_blank_centimm: Option<i64>,
    #[serde(default)]
    pub maximum_special_blank_centimm: Option<i64>,
    pub ordinary_nominal_lengths_centimm: Vec<i64>,
    #[serde(default = "one")]
    pub max_ordinary_cuts_per_free_span: usize,
    pub minimum_cut_centimm: i64,
    pub index_centimm: i64,
    pub coordinate_tolerance_centimm: i64,
    pub phase_count: i64,
    pub nodes: Vec<NodeSpec>,
    pub bridge_nominal_lengths_centimm: Vec<i64>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct NodeSpec {
    pub kind: String,
    pub phase: i64,
    #[serde(default)]
    pub variant: Option<String>,
    pub rays: Vec<RayLength>,
}

#[derive(Clone, Debug, Serialize, Deserialize)]
pub struct RayLength {
    pub direction_deg: u16,
    pub length_centimm: i64,
}

#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "SCREAMING_SNAKE_CASE")]
pub enum DiagnosticCode {
    UnsupportedCatalog,
    UnsupportedGeometry,
    InvalidMask,
    InvalidSupport,
    LintelReviewRequired,
    UnsupportedNodeCut,
    NodeCollision,
    PhaseConflict,
    NodeVerticalRuleMissing,
    VerticalJointConflict,
    NodeDistalWallTrim,
    WorldGridIncompatible,
    MinimumOrdinarySpan,
    UncoveredSolid,
    SearchExhausted,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Diagnostic {
    pub code: DiagnosticCode,
    pub message: String,
    pub wall_id: Option<String>,
    pub edge_id: Option<String>,
    pub course_index: Option<i64>,
    #[serde(default = "one")]
    pub occurrences: usize,
    #[serde(default)]
    pub source_ids: Vec<String>,
}

fn one() -> usize {
    1
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct ObstacleEnd {
    pub left: bool,
    pub source_id: String,
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct Block {
    pub id: String,
    pub wall_id: String,
    pub edge_id: String,
    pub course_index: i64,
    pub z_centimm: i64,
    pub start: Point,
    pub end: Point,
    pub length_centimm: i64,
    pub kind: String,
    pub product_key: Option<String>,
    pub catalog_status: String,
    pub rotation_deg: u16,
    pub local_origin: Option<Point>,
    pub local_rotation_deg: Option<u16>,
    pub is_bridge: bool,
    #[serde(flatten)]
    pub ends: EndStates,
    pub cuts: Vec<String>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub rectangular_cuts: Vec<crate::rectangular_cut::RectangularCut>,
    pub source_ids: Vec<String>,
    pub catalog_nominal_centimm: Option<i64>,
    #[serde(default)]
    pub arms: Vec<BlockArm>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub components: Vec<Block>,
}

impl Block {
    pub fn lintel_is_valid(&self) -> bool {
        self.is_bridge && !self.catalog_status.starts_with(LINTEL_REVIEW_REQUIRED)
    }

    pub fn hide_spikes_left(&self) -> bool {
        self.ends.left().cut()
    }
    pub fn hide_spikes_right(&self) -> bool {
        self.ends.right().cut()
    }
    pub fn natural_end_left(&self) -> bool {
        self.ends.left().natural()
    }
    pub fn natural_end_right(&self) -> bool {
        self.ends.right().natural()
    }
    pub fn obstacle_ends(&self) -> Vec<ObstacleEnd> {
        [(true, self.ends.left()), (false, self.ends.right())]
            .into_iter()
            .flat_map(|(left, end)| {
                end.face().into_iter().flat_map(move |face| {
                    face.sources.iter().filter_map(move |source| {
                        source
                            .obstacle_id()
                            .map(|source_id| ObstacleEnd { left, source_id })
                    })
                })
            })
            .collect()
    }
}

#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct BlockArm {
    pub wall_id: String,
    pub edge_id: String,
    pub start: Point,
    pub end: Point,
    pub length_centimm: i64,
}

#[derive(Clone, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
pub struct Layout {
    pub blocks: Vec<Block>,
}

/// Полная физическая геометрия кандидата и нарушения, запрещающие производственный выпуск.
#[derive(Clone, Debug, PartialEq, Eq, Serialize, Deserialize)]
pub struct CandidateCalculation {
    pub layout: Layout,
    pub diagnostics: Vec<Diagnostic>,
}

pub(crate) fn validate_end_states(block: &Block) -> Result<(), crate::api::ApiFailure> {
    let issue = |message: &str| {
        crate::api::ApiFailure::new("INVALID_PRODUCT_CODE", message, Some(block.id.clone()))
    };
    if (!block.natural_end_left() && !block.hide_spikes_left())
        || (!block.natural_end_right() && !block.hide_spikes_right())
    {
        return Err(issue("Искусственный торец не может иметь шипы"));
    }
    let insets = i64::from(block.natural_end_left() && block.hide_spikes_left())
        + i64::from(block.natural_end_right() && block.hide_spikes_right());
    if block.length_centimm <= insets * 500 {
        return Err(issue("Снятие шипов поглощает всю длину детали"));
    }
    Ok(())
}
