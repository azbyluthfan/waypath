//! OSM tag interpretation: road class, per-mode access, per-mode one-way,
//! width and speed limit.
//!
//! The rules (also in `docs/design/road-rules.md`):
//! - Class and base access come from `highway`.
//! - Access tags override base access along the OSM hierarchy, most specific
//!   first: car `motorcar > motor_vehicle > vehicle > access`, motorbike
//!   `motorcycle > motor_vehicle > vehicle > access`, cycle
//!   `bicycle > vehicle > access`, walk `foot > access`.
//! - Toll roads are closed to motorbikes unless tagged `motorcycle=yes` or
//!   listed in the config.
//! - Width: cars are removed below `car_min_m`, motorbikes below
//!   `motorbike_min_m`; `maxwidth` below the car width also removes cars.
//! - One-way is resolved per mode: walk ignores it, cycle honours it unless
//!   `oneway:bicycle=no` (or `cycleway=opposite*`), motorbike honours it
//!   unless `oneway:motorcycle=no` or contraflow is enabled.

use crate::config::BuildConfig;
use waypath_core::types::{AccessMask, ACCESS_ALL};
use waypath_core::{Mode, RoadClass};

/// Tags of one element, as borrowed pairs.
pub struct Tags<'a>(pub Vec<(&'a str, &'a str)>);

impl<'a> Tags<'a> {
    pub fn get(&self, k: &str) -> Option<&'a str> {
        self.0.iter().find(|(key, _)| *key == k).map(|(_, v)| *v)
    }
    fn is(&self, k: &str, v: &str) -> bool {
        self.get(k) == Some(v)
    }
}

/// Everything the assembler needs from a way's tags.
#[derive(Clone, Debug, PartialEq)]
pub struct WayAttrs {
    pub class: RoadClass,
    /// Modes allowed along the way's node order.
    pub fwd: AccessMask,
    /// Modes allowed against the way's node order.
    pub bwd: AccessMask,
    pub width_m: f32,
    pub width_tagged: bool,
    /// Car speed reduced for narrowness.
    pub narrow: bool,
    pub maxspeed_kmh: Option<f32>,
}

/// Highway kinds that carry no traffic or are not built yet.
const SKIP: &[&str] = &[
    "construction",
    "proposed",
    "abandoned",
    "disused",
    "platform",
    "raceway",
    "bus_guideway",
    "elevator",
    "corridor",
    "rest_area",
    "services",
    "escape",
    "via_ferrata",
];

fn class_and_base(hw: &str, tags: &Tags) -> Option<(RoadClass, AccessMask, bool)> {
    use Mode::*;
    let all = ACCESS_ALL;
    let motor = Car.bit() | Motorbike.bit();
    // (class, base access, is_path_like)
    let r = match hw {
        "motorway" | "motorway_link" => (RoadClass::Toll, motor, false),
        "trunk" | "trunk_link" | "primary" | "primary_link" => {
            if tags.is("toll", "yes") {
                (RoadClass::Toll, motor, false)
            } else {
                (RoadClass::Arterial, all, false)
            }
        }
        "secondary" | "secondary_link" | "tertiary" | "tertiary_link" => {
            (RoadClass::Collector, all, false)
        }
        "residential" | "unclassified" | "living_street" | "road" => (RoadClass::Local, all, false),
        "service" | "track" => (RoadClass::Minor, all, false),
        "path" | "bridleway" => (RoadClass::Minor, Walk.bit() | Cycle.bit(), true),
        "cycleway" => (RoadClass::Minor, Walk.bit() | Cycle.bit(), true),
        "footway" | "pedestrian" => (RoadClass::Minor, Walk.bit(), true),
        "steps" => (RoadClass::Minor, Walk.bit(), true),
        _ => return None,
    };
    Some(r)
}

/// `Some(true)` = allowed, `Some(false)` = denied, `None` = not a decisive value.
fn access_value(v: &str) -> Option<bool> {
    // Take the first value of a list like "yes;designated".
    match v.split(';').next().unwrap_or("").trim() {
        "yes" | "designated" | "permissive" | "destination" | "customers" | "delivery"
        | "official" | "discouraged" => Some(true),
        "no" | "private" | "agricultural" | "forestry" | "use_sidepath" | "military" => Some(false),
        _ => None,
    }
}

fn resolve(tags: &Tags, chain: &[&str]) -> Option<bool> {
    chain
        .iter()
        .find_map(|k| tags.get(k).and_then(access_value))
}

/// Parses a length like `3`, `3.5 m`, `3,5`, `250 cm`. Feet are ignored.
pub fn parse_metres(v: &str) -> Option<f32> {
    let v = v.trim().replace(',', ".");
    let (num, factor) = if let Some(n) = v.strip_suffix("cm") {
        (n.trim().to_string(), 0.01)
    } else if let Some(n) = v.strip_suffix('m') {
        (n.trim().to_string(), 1.0)
    } else {
        (v.clone(), 1.0)
    };
    let x = num.parse::<f32>().ok()? * factor;
    (x.is_finite() && x > 0.0 && x < 100.0).then_some(x)
}

/// Parses `maxspeed` in km/h (`60`, `60 km/h`, `40 mph`).
pub fn parse_speed(v: &str) -> Option<f32> {
    let v = v.trim();
    let (num, mph) = match v.strip_suffix("mph") {
        Some(n) => (n.trim(), true),
        None => (
            v.trim_end_matches("km/h").trim_end_matches("kmh").trim(),
            false,
        ),
    };
    let x: f32 = num.parse().ok()?;
    let kmh = if mph { x * 1.609 } else { x };
    (kmh > 0.0 && kmh <= 160.0).then_some(kmh)
}

/// Classifies a way. Returns `None` for non-routable ways.
pub fn classify(way_id: i64, tags: &Tags, cfg: &BuildConfig) -> Option<WayAttrs> {
    use Mode::*;
    let hw = tags.get("highway")?;
    if SKIP.contains(&hw) || tags.is("area", "yes") {
        return None;
    }
    let (class, base, path_like) = class_and_base(hw, tags)?;

    // --- access per mode (both directions) ---
    let chains: [(Mode, &[&str]); 4] = [
        (Car, &["motorcar", "motor_vehicle", "vehicle", "access"]),
        (
            Motorbike,
            &["motorcycle", "motor_vehicle", "vehicle", "access"],
        ),
        (Cycle, &["bicycle", "vehicle", "access"]),
        (Walk, &["foot", "access"]),
    ];
    let mut access: AccessMask = 0;
    for (m, chain) in chains {
        if resolve(tags, chain).unwrap_or(base & m.bit() != 0) {
            access |= m.bit();
        }
    }
    if class == RoadClass::Toll {
        // Toll: no walking or cycling; motorbikes only by explicit tag or config.
        access &= !(Walk.bit() | Cycle.bit());
        let explicit = tags.get("motorcycle").and_then(access_value) == Some(true);
        if !explicit && !cfg.motorbike.toll_allowed_way_ids.contains(&way_id) {
            access &= !Motorbike.bit();
        }
    }

    // --- width ---
    let w = &cfg.width;
    let tagged = tags
        .get("width")
        .and_then(parse_metres)
        .or_else(|| tags.get("est_width").and_then(parse_metres));
    // (width, from an explicit width/lanes tag, from any data rather than a class default)
    let (width_m, width_tagged, from_data) = if let Some(x) = tagged {
        (x, true, true)
    } else if let Some(l) = tags
        .get("lanes")
        .and_then(|l| l.parse::<f32>().ok())
        .filter(|l| *l >= 1.0)
    {
        (l * w.lane_width_m, true, true)
    } else if tags.is("service", "alley") {
        (w.alley_m, false, true)
    } else if tags.is("narrow", "yes") {
        (w.narrow_tag_m, false, true)
    } else if path_like {
        (w.path_default_m, false, false)
    } else {
        (w.default_m.get(class), false, false)
    };
    let maxwidth = tags
        .get("maxwidth:physical")
        .or_else(|| tags.get("maxwidth"))
        .and_then(parse_metres);
    // An explicit motorcar=yes keeps cars on a road that looks narrow.
    let car_explicit = tags.get("motorcar").and_then(access_value) == Some(true);
    if !car_explicit
        && (width_m < w.car_min_m || maxwidth.is_some_and(|mw| mw < w.car_vehicle_width_m))
    {
        access &= !Car.bit();
    }
    let moto_explicit = tags.get("motorcycle").and_then(access_value) == Some(true);
    if !moto_explicit && width_m < w.motorbike_min_m {
        access &= !Motorbike.bit();
    }

    if access == 0 {
        return None;
    }

    // --- one-way per mode ---
    let implied = matches!(hw, "motorway" | "motorway_link")
        || matches!(tags.get("junction"), Some("roundabout" | "circular"));
    let oneway = tags.get("oneway");
    // +1 forward only, -1 backward only, 0 two-way, 2 closed both ways (reversible).
    let dir: i8 = match oneway {
        Some("yes" | "true" | "1") => 1,
        Some("-1" | "reverse") => -1,
        Some("reversible" | "alternating") => 2,
        Some("no" | "false" | "0") => 0,
        _ if implied => 1,
        _ => 0,
    };
    let cycle_exempt = matches!(tags.get("oneway:bicycle"), Some("no"))
        || tags
            .get("cycleway")
            .is_some_and(|v| v.starts_with("opposite"))
        || tags
            .get("cycleway:left")
            .is_some_and(|v| v.starts_with("opposite"))
        || tags
            .get("cycleway:right")
            .is_some_and(|v| v.starts_with("opposite"));
    let moto_exempt =
        matches!(tags.get("oneway:motorcycle"), Some("no")) || cfg.motorbike.allow_contraflow;

    // Narrow-road speed penalty: only for widths that come from the data (class
    // default speeds already reflect typical widths), and judged per direction:
    // car_narrow_m is for a two-way road, so a one-way road needs half of it.
    let car_one_way = matches!(dir, 1 | -1);
    let per_direction_needed = if car_one_way {
        w.car_narrow_m / 2.0
    } else {
        w.car_narrow_m
    };
    let narrow = access & Car.bit() != 0 && from_data && width_m < per_direction_needed;

    let mut fwd = access;
    let mut bwd = access;
    let mut honours = Car.bit();
    if !moto_exempt {
        honours |= Motorbike.bit();
    }
    if !cycle_exempt {
        honours |= Cycle.bit();
    }
    match dir {
        1 => bwd &= !honours,
        -1 => fwd &= !honours,
        2 => {
            // Reversible lanes change direction by time of day: closed to vehicles.
            fwd &= Walk.bit();
            bwd &= Walk.bit();
        }
        _ => {}
    }
    if fwd == 0 && bwd == 0 {
        return None;
    }

    Some(WayAttrs {
        class,
        fwd,
        bwd,
        width_m,
        width_tagged,
        narrow,
        maxspeed_kmh: tags.get("maxspeed").and_then(parse_speed),
    })
}

/// Modes blocked at a barrier node (motorized modes only; walk and cycle pass).
pub fn barrier_blocks(tags: &Tags) -> AccessMask {
    use Mode::*;
    let Some(b) = tags.get("barrier") else {
        return 0;
    };
    let mut blocked = match b {
        "bollard"
        | "block"
        | "jersey_barrier"
        | "chain"
        | "kissing_gate"
        | "stile"
        | "turnstile"
        | "full-height_turnstile" => Car.bit() | Motorbike.bit(),
        "motorcycle_barrier" => Motorbike.bit(),
        "bus_trap" | "height_restrictor" | "width_restrictor" => Car.bit(),
        _ => 0,
    };
    // Explicit node access tags win.
    if tags.get("motorcycle").and_then(access_value) == Some(true) {
        blocked &= !Motorbike.bit();
    }
    if tags
        .get("motorcar")
        .or_else(|| tags.get("motor_vehicle"))
        .and_then(access_value)
        == Some(true)
    {
        blocked &= !Car.bit();
    }
    blocked
}

#[cfg(test)]
mod tests {
    use super::*;

    fn c(pairs: &[(&'static str, &'static str)]) -> Option<WayAttrs> {
        classify(1, &Tags(pairs.to_vec()), &BuildConfig::default())
    }
    const C: u8 = Mode::Car.bit();
    const M: u8 = Mode::Motorbike.bit();
    const B: u8 = Mode::Cycle.bit();
    const W: u8 = Mode::Walk.bit();

    #[test]
    fn toll_rules() {
        let a = c(&[("highway", "motorway")]).unwrap();
        assert_eq!(a.class, RoadClass::Toll);
        assert_eq!(a.fwd, C, "implied one-way, car only");
        assert_eq!(a.bwd, 0);
        let a = c(&[
            ("highway", "motorway"),
            ("motorcycle", "yes"),
            ("oneway", "yes"),
        ])
        .unwrap();
        assert_eq!(a.fwd, C | M);
        let cfg = BuildConfig {
            motorbike: crate::config::MotorbikeConfig {
                toll_allowed_way_ids: vec![7],
                ..Default::default()
            },
            ..Default::default()
        };
        let a = classify(7, &Tags(vec![("highway", "motorway")]), &cfg).unwrap();
        assert_eq!(a.fwd, C | M);
        let a = c(&[("highway", "trunk"), ("toll", "yes")]).unwrap();
        assert_eq!(a.class, RoadClass::Toll);
    }

    #[test]
    fn narrow_gang_is_motorbike_only() {
        // A typical gang: residential, width 1.5 m.
        let a = c(&[("highway", "residential"), ("width", "1.5")]).unwrap();
        assert_eq!(a.fwd, M | B | W);
        assert!(a.width_tagged);
        let a = c(&[("highway", "service"), ("service", "alley")]).unwrap();
        assert_eq!(a.fwd & C, 0);
        let a = c(&[("highway", "residential"), ("width", "3.2 m")]).unwrap();
        assert!(a.fwd & C != 0 && a.narrow);
        let a = c(&[("highway", "residential"), ("maxwidth", "1.8")]).unwrap();
        assert_eq!(a.fwd & C, 0);
        // Explicit car access wins over a narrow width.
        let a = c(&[
            ("highway", "residential"),
            ("width", "2"),
            ("motorcar", "yes"),
        ])
        .unwrap();
        assert!(a.fwd & C != 0);
        // Too narrow even for a motorbike.
        let a = c(&[("highway", "residential"), ("width", "0.8")]).unwrap();
        assert_eq!(a.fwd, B | W);
        // Untagged residential is assumed passable.
        let a = c(&[("highway", "residential")]).unwrap();
        assert_eq!(a.fwd, C | M | B | W);
        assert!(!a.narrow);
        // Class defaults never add the narrow penalty (minor default is 3 m).
        assert!(!c(&[("highway", "service")]).unwrap().narrow);
        // A one-lane one-way ramp is not narrow; a one-lane two-way road is.
        assert!(
            !c(&[("highway", "motorway_link"), ("lanes", "1")])
                .unwrap()
                .narrow
        );
        assert!(
            c(&[("highway", "tertiary"), ("lanes", "1")])
                .unwrap()
                .narrow
        );
        assert!(
            !c(&[
                ("highway", "residential"),
                ("width", "3"),
                ("oneway", "yes")
            ])
            .unwrap()
            .narrow
        );
    }

    #[test]
    fn access_hierarchy() {
        let a = c(&[("highway", "path"), ("motorcycle", "yes")]).unwrap();
        assert_eq!(a.fwd, M | B | W);
        let a = c(&[("highway", "residential"), ("motor_vehicle", "no")]).unwrap();
        assert_eq!(a.fwd, B | W);
        let a = c(&[
            ("highway", "residential"),
            ("motor_vehicle", "no"),
            ("motorcycle", "yes"),
        ])
        .unwrap();
        assert_eq!(a.fwd, M | B | W);
        let a = c(&[("highway", "footway"), ("bicycle", "yes")]).unwrap();
        assert_eq!(a.fwd, B | W);
        let a = c(&[("highway", "primary"), ("foot", "no")]).unwrap();
        assert_eq!(a.fwd, C | M | B);
        assert!(c(&[("highway", "residential"), ("access", "private")]).is_none());
        assert!(c(&[("highway", "construction")]).is_none());
        assert!(c(&[("building", "yes")]).is_none());
    }

    #[test]
    fn oneway_per_mode() {
        let a = c(&[("highway", "residential"), ("oneway", "yes")]).unwrap();
        assert_eq!((a.fwd, a.bwd), (C | M | B | W, W));
        let a = c(&[
            ("highway", "residential"),
            ("oneway", "yes"),
            ("oneway:bicycle", "no"),
        ])
        .unwrap();
        assert_eq!(a.bwd, B | W);
        let a = c(&[("highway", "residential"), ("oneway", "-1")]).unwrap();
        assert_eq!((a.fwd, a.bwd), (W, C | M | B | W));
        let a = c(&[
            ("highway", "residential"),
            ("oneway", "yes"),
            ("oneway:motorcycle", "no"),
        ])
        .unwrap();
        assert_eq!(a.bwd, M | W);
        let a = c(&[("highway", "primary"), ("junction", "roundabout")]).unwrap();
        assert_eq!(a.bwd, W);
        let a = c(&[("highway", "motorway"), ("oneway", "no")]).unwrap();
        assert_eq!(a.bwd, C);
        let a = c(&[("highway", "primary"), ("oneway", "reversible")]).unwrap();
        assert_eq!((a.fwd, a.bwd), (W, W));
        let cfg = BuildConfig {
            motorbike: crate::config::MotorbikeConfig {
                allow_contraflow: true,
                ..Default::default()
            },
            ..Default::default()
        };
        let a = classify(
            1,
            &Tags(vec![("highway", "residential"), ("oneway", "yes")]),
            &cfg,
        )
        .unwrap();
        assert_eq!(a.bwd, M | W);
    }

    #[test]
    fn parsing() {
        assert_eq!(parse_metres("3,5"), Some(3.5));
        assert_eq!(parse_metres("250 cm"), Some(2.5));
        assert_eq!(parse_metres("4m"), Some(4.0));
        assert_eq!(parse_metres("10'"), None);
        assert_eq!(parse_speed("60"), Some(60.0));
        assert_eq!(parse_speed("40 km/h"), Some(40.0));
        assert!(parse_speed("ID:urban").is_none());
        assert_eq!(barrier_blocks(&Tags(vec![("barrier", "bollard")])), C | M);
        assert_eq!(
            barrier_blocks(&Tags(vec![("barrier", "bollard"), ("motorcycle", "yes")])),
            C
        );
        assert_eq!(barrier_blocks(&Tags(vec![("barrier", "gate")])), 0);
    }
}
