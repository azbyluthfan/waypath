//! Reads an OSM PBF extract in two passes: (1) routable ways and turn
//! restrictions, (2) coordinates and barrier tags of the nodes those ways use.

use crate::assemble::{NodeStore, RawData, RawWay, Restriction, RestrictionKind, TurnDir};
use crate::config::BuildConfig;
use crate::tags::{barrier_blocks, classify, Tags};
use anyhow::{Context, Result};
use osmpbf::{Element, ElementReader, RelMemberType};
use std::collections::HashMap;
use std::path::Path;
use waypath_core::types::AccessMask;
use waypath_core::{LatLng, Mode};

pub fn read_pbf(path: &Path, cfg: &BuildConfig) -> Result<RawData> {
    let mut ways = Vec::new();
    let mut restrictions = Vec::new();
    let mut skipped_restrictions = 0usize;

    ElementReader::from_path(path)
        .with_context(|| format!("opening {}", path.display()))?
        .for_each(|el| match el {
            Element::Way(w) => {
                let tags = Tags(w.tags().collect());
                if let Some(attrs) = classify(w.id(), &tags, cfg) {
                    ways.push(RawWay {
                        id: w.id(),
                        refs: w.refs().collect(),
                        attrs,
                    });
                }
            }
            Element::Relation(r) => {
                let tags = Tags(r.tags().collect());
                if tags.get("type") != Some("restriction") {
                    return;
                }
                match parse_restriction(
                    r.id(),
                    &tags,
                    r.members().map(|m| {
                        (
                            m.member_type.clone(),
                            m.member_id,
                            m.role().unwrap_or("").to_string(),
                        )
                    }),
                ) {
                    Some(x) => restrictions.push(x),
                    None => skipped_restrictions += 1,
                }
            }
            _ => {}
        })?;
    tracing::info!(
        ways = ways.len(),
        restrictions = restrictions.len(),
        skipped_restrictions,
        "pass 1: ways and restrictions"
    );

    let mut needed: Vec<i64> = ways.iter().flat_map(|w| w.refs.iter().copied()).collect();
    needed.sort_unstable();
    needed.dedup();

    let mut coords: Vec<(i64, LatLng)> = Vec::with_capacity(needed.len());
    let mut barriers: HashMap<i64, AccessMask> = HashMap::new();
    let mut visit = |id: i64, lat: f64, lng: f64, tags: Tags| {
        if needed.binary_search(&id).is_err() {
            return;
        }
        coords.push((id, LatLng::new(lat, lng)));
        let blocked = barrier_blocks(&tags);
        if blocked != 0 {
            barriers.insert(id, blocked);
        }
    };
    ElementReader::from_path(path)?.for_each(|el| match el {
        Element::Node(n) => visit(n.id(), n.lat(), n.lon(), Tags(n.tags().collect())),
        Element::DenseNode(n) => visit(n.id(), n.lat(), n.lon(), Tags(n.tags().collect())),
        _ => {}
    })?;
    tracing::info!(
        nodes = coords.len(),
        needed = needed.len(),
        barriers = barriers.len(),
        "pass 2: nodes"
    );

    Ok(RawData {
        ways,
        nodes: NodeStore::from_unsorted(coords),
        barriers,
        restrictions,
    })
}

/// Parses a `type=restriction` relation. Returns `None` for unsupported forms
/// (via-way restrictions, conditional ones, non-motor vehicle classes).
pub fn parse_restriction(
    id: i64,
    tags: &Tags,
    members: impl Iterator<Item = (RelMemberType, i64, String)>,
) -> Option<Restriction> {
    let motor = Mode::Car.bit() | Mode::Motorbike.bit();
    let (value, mut modes) = if let Some(v) = tags.get("restriction") {
        (v, motor)
    } else if let Some(v) = tags.get("restriction:motorcar") {
        (v, Mode::Car.bit())
    } else {
        let v = tags.get("restriction:motorcycle")?;
        (v, Mode::Motorbike.bit())
    };
    let kind = if value.starts_with("no_") {
        RestrictionKind::No
    } else if value.starts_with("only_") {
        RestrictionKind::Only
    } else {
        return None;
    };
    if let Some(except) = tags.get("except") {
        for v in except.split(';').map(str::trim) {
            match v {
                "motorcar" => modes &= !Mode::Car.bit(),
                "motorcycle" => modes &= !Mode::Motorbike.bit(),
                "motor_vehicle" => modes &= !motor,
                _ => {}
            }
        }
    }
    if modes == 0 {
        return None;
    }
    let (mut from, mut via, mut to) = (None, None, None);
    for (ty, mid, role) in members {
        match (role.as_str(), ty) {
            ("from", RelMemberType::Way) if from.is_none() => from = Some(mid),
            ("to", RelMemberType::Way) if to.is_none() => to = Some(mid),
            ("via", RelMemberType::Node) if via.is_none() => via = Some(mid),
            ("via", RelMemberType::Way) => return None, // via-way: not supported in v1
            _ => {}
        }
    }
    Some(Restriction {
        id,
        from_way: from?,
        via_node: via?,
        to_way: to?,
        kind,
        turn: TurnDir::from_value(value),
        modes,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn members(
        v: &[(RelMemberType, i64, &str)],
    ) -> impl Iterator<Item = (RelMemberType, i64, String)> {
        v.iter()
            .map(|(t, i, r)| (t.clone(), *i, r.to_string()))
            .collect::<Vec<_>>()
            .into_iter()
    }

    #[test]
    fn restriction_parsing() {
        use RelMemberType::*;
        let m = [(Way, 1, "from"), (Node, 2, "via"), (Way, 3, "to")];
        let r = parse_restriction(
            9,
            &Tags(vec![
                ("type", "restriction"),
                ("restriction", "no_left_turn"),
            ]),
            members(&m),
        )
        .unwrap();
        assert_eq!(
            (r.from_way, r.via_node, r.to_way, r.kind, r.turn),
            (1, 2, 3, RestrictionKind::No, Some(TurnDir::Left))
        );
        assert_eq!(r.modes, Mode::Car.bit() | Mode::Motorbike.bit());

        let r = parse_restriction(
            9,
            &Tags(vec![
                ("restriction", "no_right_turn"),
                ("except", "motorcycle;bicycle"),
            ]),
            members(&m),
        )
        .unwrap();
        assert_eq!(r.modes, Mode::Car.bit());
        let r = parse_restriction(
            9,
            &Tags(vec![("restriction:motorcycle", "only_straight_on")]),
            members(&m),
        )
        .unwrap();
        assert_eq!(
            (r.modes, r.kind),
            (Mode::Motorbike.bit(), RestrictionKind::Only)
        );
        assert!(parse_restriction(
            9,
            &Tags(vec![("restriction:hgv", "no_left_turn")]),
            members(&m)
        )
        .is_none());
        assert!(parse_restriction(
            9,
            &Tags(vec![
                ("restriction", "no_left_turn"),
                ("except", "motor_vehicle")
            ]),
            members(&m)
        )
        .is_none());
        let via_way = [(Way, 1, "from"), (Way, 2, "via"), (Way, 3, "to")];
        assert!(parse_restriction(
            9,
            &Tags(vec![("restriction", "no_u_turn")]),
            members(&via_way)
        )
        .is_none());
    }
}
