//! Shared domain enums: travel modes, road classes, zone types and time slots.
//!
//! These are shared by every Waypath crate (and later by Tripcast), so their
//! string names and numeric codes are part of the on-disk formats.

use serde::{Deserialize, Serialize};
use std::fmt;
use std::str::FromStr;

/// Travel mode. The numeric value is the bit position in access masks.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
#[repr(u8)]
pub enum Mode {
    Walk = 0,
    Cycle = 1,
    Motorbike = 2,
    Car = 3,
}

impl Mode {
    pub const ALL: [Mode; 4] = [Mode::Walk, Mode::Cycle, Mode::Motorbike, Mode::Car];

    /// Bit for this mode in an access mask.
    #[inline]
    pub const fn bit(self) -> u8 {
        1 << (self as u8)
    }

    /// Car and motorbike honour turn restrictions and have traffic factors.
    #[inline]
    pub const fn is_motorized(self) -> bool {
        matches!(self, Mode::Motorbike | Mode::Car)
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            Mode::Walk => "walk",
            Mode::Cycle => "cycle",
            Mode::Motorbike => "motorbike",
            Mode::Car => "car",
        }
    }
}

/// Bitmask of modes allowed to traverse a directed edge.
pub type AccessMask = u8;
pub const ACCESS_ALL: AccessMask = 0b1111;
pub const ACCESS_MOTORIZED: AccessMask = Mode::Car.bit() | Mode::Motorbike.bit();

/// Road class, derived from the OSM `highway` tag.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
#[repr(u8)]
pub enum RoadClass {
    Toll = 0,
    Arterial = 1,
    Collector = 2,
    Local = 3,
    Minor = 4,
}

impl RoadClass {
    pub const COUNT: usize = 5;
    pub const ALL: [RoadClass; 5] = [
        RoadClass::Toll,
        RoadClass::Arterial,
        RoadClass::Collector,
        RoadClass::Local,
        RoadClass::Minor,
    ];

    pub fn from_u8(v: u8) -> Option<Self> {
        Self::ALL.get(v as usize).copied()
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            RoadClass::Toll => "toll",
            RoadClass::Arterial => "arterial",
            RoadClass::Collector => "collector",
            RoadClass::Local => "local",
            RoadClass::Minor => "minor",
        }
    }
}

/// Zone type assigned to every edge from its location.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
#[repr(u8)]
pub enum ZoneType {
    MetroCore = 0,
    MetroPeriphery = 1,
    SecondaryCity = 2,
    Rural = 3,
}

impl ZoneType {
    pub const COUNT: usize = 4;
    pub const ALL: [ZoneType; 4] = [
        ZoneType::MetroCore,
        ZoneType::MetroPeriphery,
        ZoneType::SecondaryCity,
        ZoneType::Rural,
    ];

    pub fn from_u8(v: u8) -> Option<Self> {
        Self::ALL.get(v as usize).copied()
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            ZoneType::MetroCore => "metro_core",
            ZoneType::MetroPeriphery => "metro_periphery",
            ZoneType::SecondaryCity => "secondary_city",
            ZoneType::Rural => "rural",
        }
    }

    /// Higher wins when zone polygons overlap.
    pub const fn priority(self) -> u8 {
        match self {
            ZoneType::MetroCore => 3,
            ZoneType::MetroPeriphery => 2,
            ZoneType::SecondaryCity => 1,
            ZoneType::Rural => 0,
        }
    }
}

/// Day type of the weekly time model.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, PartialOrd, Ord, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
#[repr(u8)]
pub enum DayType {
    MonThu = 0,
    Fri = 1,
    Sat = 2,
    Sun = 3,
}

impl DayType {
    pub const COUNT: usize = 4;
    pub const ALL: [DayType; 4] = [DayType::MonThu, DayType::Fri, DayType::Sat, DayType::Sun];

    /// `weekday` counts from Monday = 0.
    pub fn from_weekday(weekday: u32) -> Self {
        match weekday {
            0..=3 => DayType::MonThu,
            4 => DayType::Fri,
            5 => DayType::Sat,
            _ => DayType::Sun,
        }
    }

    pub const fn as_str(self) -> &'static str {
        match self {
            DayType::MonThu => "mon_thu",
            DayType::Fri => "fri",
            DayType::Sat => "sat",
            DayType::Sun => "sun",
        }
    }
}

/// A weekly time slot: 4 day types x 20 slots = 80.
///
/// Slot 0 covers 00:00-05:00, slots 1..=19 cover 05:00-06:00 .. 23:00-24:00 (local WIB).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct Slot {
    pub day_type: DayType,
    pub index: u8,
}

impl Slot {
    pub const PER_DAY: usize = 20;
    pub const COUNT: usize = DayType::COUNT * Self::PER_DAY;

    pub fn new(day_type: DayType, index: u8) -> Option<Self> {
        ((index as usize) < Self::PER_DAY).then_some(Slot { day_type, index })
    }

    /// Slot for a local weekday (Monday = 0) and hour (0..24).
    pub fn from_local(weekday: u32, hour: u32) -> Self {
        let index = if hour < 5 {
            0
        } else {
            (hour - 4).min(19) as u8
        };
        Slot {
            day_type: DayType::from_weekday(weekday),
            index,
        }
    }

    /// Dense index in 0..80.
    #[inline]
    pub fn ordinal(self) -> usize {
        self.day_type as usize * Self::PER_DAY + self.index as usize
    }

    /// Neighbouring slots on the same day type (used for factor fallback).
    pub fn adjacent(self) -> impl Iterator<Item = Slot> {
        let d = self.day_type;
        let i = self.index as i16;
        [i - 1, i + 1]
            .into_iter()
            .filter(|&j| (0..Self::PER_DAY as i16).contains(&j))
            .map(move |j| Slot {
                day_type: d,
                index: j as u8,
            })
    }
}

macro_rules! impl_str {
    ($t:ty, $what:literal) => {
        impl fmt::Display for $t {
            fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
                f.write_str(self.as_str())
            }
        }
        impl FromStr for $t {
            type Err = String;
            fn from_str(s: &str) -> Result<Self, Self::Err> {
                Self::ALL
                    .iter()
                    .copied()
                    .find(|v| v.as_str() == s)
                    .ok_or_else(|| format!("unknown {} '{}'", $what, s))
            }
        }
    };
}
impl_str!(Mode, "mode");
impl_str!(RoadClass, "road class");
impl_str!(ZoneType, "zone type");
impl_str!(DayType, "day type");

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn slot_mapping() {
        assert_eq!(
            Slot::from_local(0, 3),
            Slot {
                day_type: DayType::MonThu,
                index: 0
            }
        );
        assert_eq!(Slot::from_local(4, 5).index, 1);
        assert_eq!(
            Slot::from_local(6, 23),
            Slot {
                day_type: DayType::Sun,
                index: 19
            }
        );
        assert_eq!(Slot::from_local(5, 8).ordinal(), 2 * 20 + 4);
        let adj: Vec<_> = Slot::from_local(0, 2).adjacent().collect();
        assert_eq!(
            adj,
            vec![Slot {
                day_type: DayType::MonThu,
                index: 1
            }]
        );
    }

    #[test]
    fn names_roundtrip() {
        for c in RoadClass::ALL {
            assert_eq!(c.as_str().parse::<RoadClass>().unwrap(), c);
        }
        assert!("highway".parse::<ZoneType>().is_err());
    }
}
