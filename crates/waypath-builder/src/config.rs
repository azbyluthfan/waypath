//! Builder configuration (TOML). Every field has a default; see
//! `config/builder.example.toml`.

use serde::Deserialize;
use waypath_core::{Mode, RoadClass, ZoneType};

#[derive(Clone, Debug, Deserialize, Default)]
#[serde(default)]
pub struct BuildConfig {
    pub width: WidthConfig,
    pub motorbike: MotorbikeConfig,
    pub speeds: SpeedDefaults,
}

/// Road width rules. Width is estimated per way from tags, in this order:
/// `width`, `est_width`, `lanes` x `lane_width_m`, `service=alley`,
/// `narrow=yes`, then the class default.
#[derive(Clone, Debug, Deserialize)]
#[serde(default)]
pub struct WidthConfig {
    /// Below this usable width cars are not allowed.
    pub car_min_m: f32,
    /// Below this width car speed is multiplied by `narrow_car_speed_factor`.
    pub car_narrow_m: f32,
    pub narrow_car_speed_factor: f32,
    /// Below this width motorbikes are not allowed.
    pub motorbike_min_m: f32,
    /// `maxwidth` (a vehicle width limit) below this bans cars.
    pub car_vehicle_width_m: f32,
    pub lane_width_m: f32,
    pub alley_m: f32,
    /// Width assumed for `narrow=yes`.
    pub narrow_tag_m: f32,
    pub default_m: ClassWidths,
    /// Default for footway, path, steps, cycleway.
    pub path_default_m: f32,
}

impl Default for WidthConfig {
    fn default() -> Self {
        WidthConfig {
            car_min_m: 2.5,
            car_narrow_m: 4.0,
            narrow_car_speed_factor: 0.6,
            motorbike_min_m: 1.0,
            car_vehicle_width_m: 2.0,
            lane_width_m: 3.0,
            alley_m: 2.0,
            narrow_tag_m: 3.0,
            default_m: ClassWidths::default(),
            path_default_m: 1.5,
        }
    }
}

#[derive(Clone, Debug, Deserialize)]
#[serde(default)]
pub struct ClassWidths {
    pub toll: f32,
    pub arterial: f32,
    pub collector: f32,
    pub local: f32,
    pub minor: f32,
}

impl Default for ClassWidths {
    fn default() -> Self {
        // Defaults never fall below car_min_m: an untagged road is assumed
        // passable; only tagged or alley widths block cars.
        ClassWidths {
            toll: 7.0,
            arterial: 7.0,
            collector: 6.0,
            local: 4.5,
            minor: 3.0,
        }
    }
}

impl ClassWidths {
    pub fn get(&self, c: RoadClass) -> f32 {
        match c {
            RoadClass::Toll => self.toll,
            RoadClass::Arterial => self.arterial,
            RoadClass::Collector => self.collector,
            RoadClass::Local => self.local,
            RoadClass::Minor => self.minor,
        }
    }
}

#[derive(Clone, Debug, Deserialize, Default)]
#[serde(default)]
pub struct MotorbikeConfig {
    /// OSM way ids of toll roads open to motorbikes (e.g. dedicated lanes).
    /// Toll ways tagged `motorcycle=yes` are also open.
    pub toll_allowed_way_ids: Vec<i64>,
    /// Let motorbikes ride against one-way streets (default false).
    pub allow_contraflow: bool,
}

/// Free-flow speed defaults in km/h, per road class, by zone:
/// `[metro_core, metro_periphery, secondary_city, rural]`.
#[derive(Clone, Debug, Deserialize)]
#[serde(default)]
pub struct SpeedDefaults {
    pub car: ClassZoneSpeeds,
    pub motorbike: ClassZoneSpeeds,
    /// Free-flow = maxspeed x this, when `maxspeed` is tagged.
    pub maxspeed_factor: f32,
    /// Multiplies every motorbike free-flow speed, after the table and
    /// `maxspeed`. 0.83 comes from 420 HERE scooter routes (2026-12-13):
    /// they took 1.20x the time of the uncalibrated table at night.
    pub motorbike_calibration: f32,
}

impl Default for SpeedDefaults {
    fn default() -> Self {
        SpeedDefaults {
            car: ClassZoneSpeeds {
                toll: [70, 80, 80, 90],
                arterial: [35, 45, 50, 60],
                collector: [25, 35, 40, 50],
                local: [15, 20, 25, 30],
                minor: [10, 12, 15, 20],
            },
            motorbike: ClassZoneSpeeds {
                toll: [60, 70, 70, 70],
                arterial: [40, 50, 55, 60],
                collector: [30, 35, 40, 50],
                local: [20, 25, 25, 30],
                minor: [15, 15, 20, 20],
            },
            maxspeed_factor: 0.9,
            motorbike_calibration: 0.83,
        }
    }
}

#[derive(Clone, Debug, Deserialize)]
pub struct ClassZoneSpeeds {
    pub toll: [u8; 4],
    pub arterial: [u8; 4],
    pub collector: [u8; 4],
    pub local: [u8; 4],
    pub minor: [u8; 4],
}

impl ClassZoneSpeeds {
    pub fn get(&self, c: RoadClass, z: ZoneType) -> u8 {
        let row = match c {
            RoadClass::Toll => &self.toll,
            RoadClass::Arterial => &self.arterial,
            RoadClass::Collector => &self.collector,
            RoadClass::Local => &self.local,
            RoadClass::Minor => &self.minor,
        };
        row[z as usize]
    }
}

impl SpeedDefaults {
    pub fn for_mode(&self, m: Mode) -> &ClassZoneSpeeds {
        if m == Mode::Car {
            &self.car
        } else {
            &self.motorbike
        }
    }
}

#[cfg(test)]
mod tests {
    #[test]
    fn example_config_parses_and_matches_defaults() {
        let s = include_str!("../../../config/builder.example.toml");
        let c: super::BuildConfig = toml::from_str(s).unwrap();
        let d = super::BuildConfig::default();
        assert_eq!(format!("{c:?}"), format!("{d:?}"));
    }
}
