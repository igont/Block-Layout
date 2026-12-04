//! Строковое представление каталожных врезок в `Block.cuts`.

use std::fmt;

const SLOT_STEP_CENTIMM: i64 = 32_000;
pub(crate) const MAX_CODE_SLOT: i64 = 3126;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum CutLocation {
    Slot(i64),
    Offset(i64),
}

impl CutLocation {
    pub(crate) fn on_slot_if_aligned(position: i64) -> Self {
        if position % SLOT_STEP_CENTIMM == 0 {
            Self::Slot(position / SLOT_STEP_CENTIMM + 1)
        } else {
            Self::Offset(position)
        }
    }
}

impl fmt::Display for CutLocation {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::Slot(slot) => write!(f, "x{slot}"),
            Self::Offset(position) => write!(f, "p{position}"),
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) enum NodeCutError {
    NotNode,
    InvalidLocation,
    InvalidSlot,
    InvalidOffset,
    InvalidFace,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(crate) struct NodeCut<'a> {
    pub(crate) key: &'a str,
    pub(crate) location: CutLocation,
    face: u8,
    pub(crate) sources: Option<&'a str>,
    raw_face: &'a str,
}

impl<'a> NodeCut<'a> {
    pub(crate) fn parse(raw: &'a str) -> Result<Self, NodeCutError> {
        let mut fields = raw.splitn(4, ':');
        let key = fields
            .next()
            .filter(|key| key.starts_with("Type"))
            .ok_or(NodeCutError::NotNode)?;
        let raw_location = fields.next().ok_or(NodeCutError::InvalidLocation)?;
        let location = if let Some(slot) = raw_location.strip_prefix('x') {
            CutLocation::Slot(slot.parse().map_err(|_| NodeCutError::InvalidSlot)?)
        } else if let Some(position) = raw_location.strip_prefix('p') {
            CutLocation::Offset(position.parse().map_err(|_| NodeCutError::InvalidOffset)?)
        } else {
            return Err(NodeCutError::InvalidLocation);
        };
        let raw_face = fields.next().ok_or(NodeCutError::InvalidFace)?;
        let face = raw_face
            .strip_prefix('y')
            .and_then(|face| face.parse().ok())
            .filter(|face| (1..=3).contains(face))
            .ok_or(NodeCutError::InvalidFace)?;
        Ok(Self {
            key,
            location,
            face,
            sources: fields.next(),
            raw_face,
        })
    }

    pub(crate) fn position_centimm(self) -> Option<i64> {
        match self.location {
            CutLocation::Slot(slot) => slot.checked_sub(1)?.checked_mul(SLOT_STEP_CENTIMM),
            CutLocation::Offset(position) => Some(position),
        }
    }

    pub(crate) fn oriented_face(self, reversed: bool) -> u8 {
        if reversed {
            4 - self.face
        } else {
            self.face
        }
    }

    pub(crate) fn legacy_face(self) -> u8 {
        self.face
    }

    /// Legacy-сборка Type8/8.1 хранит грань до перестановки сторон в GDL.
    pub(crate) fn canonical_face(self) -> u8 {
        self.oriented_face(matches!(self.key, "Type8" | "Type8_1"))
    }

    pub(crate) fn with_offset(self, position: i64) -> String {
        match self.sources {
            Some(sources) => format!("{}:p{position}:{}:{sources}", self.key, self.raw_face),
            None => format!("{}:p{position}:{}", self.key, self.raw_face),
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_slot_and_offset_without_splitting_source_ids() {
        let cut = NodeCut::parse("Type8:x2:y3:run:1,run:2").unwrap();
        assert_eq!(cut.location, CutLocation::Slot(2));
        assert_eq!(cut.position_centimm(), Some(32_000));
        assert_eq!(cut.legacy_face(), 3);
        assert_eq!(cut.canonical_face(), 1);
        assert_eq!(cut.sources, Some("run:1,run:2"));
        assert_eq!(cut.with_offset(321), "Type8:p321:y3:run:1,run:2");

        let legacy = NodeCut::parse("Type8_1:p20123:y1").unwrap();
        assert_eq!(legacy.location, CutLocation::Offset(20_123));
        assert_eq!(legacy.position_centimm(), Some(20_123));
        assert_eq!(legacy.canonical_face(), 3);
        assert_eq!(legacy.sources, None);
        assert_eq!(legacy.with_offset(123), "Type8_1:p123:y1");
    }

    #[test]
    fn rejects_invalid_syntax_and_checks_slot_arithmetic() {
        assert_eq!(NodeCut::parse("left"), Err(NodeCutError::NotNode));
        assert_eq!(
            NodeCut::parse("Type1:x2:y4"),
            Err(NodeCutError::InvalidFace)
        );
        assert_eq!(
            NodeCut::parse("Type1:p9223372036854775808:y2"),
            Err(NodeCutError::InvalidOffset)
        );
        let cut = NodeCut::parse("Type1:x9223372036854775807:y2").unwrap();
        assert_eq!(cut.position_centimm(), None);
    }
}
