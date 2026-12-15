//! Request profile: a weighted mix of isochrone request types (TOML).

use crate::rng::Rng;
use anyhow::{bail, Context, Result};
use chrono::{Duration, NaiveDate, TimeZone};
use serde::{Deserialize, Serialize};
use std::path::Path;
use waypath_core::LatLng;
use waypath_proto::v1 as pb;

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct Profile {
    pub name: String,
    #[serde(rename = "request")]
    pub requests: Vec<RequestType>,
}

#[derive(Clone, Debug, Deserialize, Serialize)]
#[serde(deny_unknown_fields)]
pub struct RequestType {
    pub name: String,
    /// Relative share of requests.
    pub weight: f64,
    /// car, motorbike, cycle, walk.
    pub mode: String,
    pub minutes: Vec<u32>,
    /// h3 (default), geojson or wkb.
    #[serde(default = "h3")]
    pub format: String,
    /// outbound (default) or inbound.
    #[serde(default = "outbound")]
    pub direction: String,
    /// `free-flow`; `weekday` (random Monday-Friday, 06:00-21:59); or a
    /// fixed `<day> HH:MM`, e.g. `tue 17:00`. Departure for outbound,
    /// arrival for inbound. Default free-flow.
    #[serde(default = "free_flow")]
    pub time: String,
}

fn h3() -> String {
    "h3".into()
}
fn outbound() -> String {
    "outbound".into()
}
fn free_flow() -> String {
    "free-flow".into()
}

/// When a request should be timed, resolved once at load.
#[derive(Clone, Copy, Debug)]
enum When {
    FreeFlow,
    Weekday,
    /// Days after Monday 2027-01-11, minutes after midnight WIB.
    Fixed(i64, i64),
}

#[derive(Clone, Debug)]
struct Built {
    mode: pb::Mode,
    format: pb::GeometryFormat,
    inbound: bool,
    durations_s: Vec<u32>,
    when: When,
}

pub struct Generator {
    pub profile: Profile,
    built: Vec<Built>,
    weights: Vec<f64>,
    centers: Vec<LatLng>,
    rng: Rng,
}

impl Profile {
    pub fn load(path: &Path) -> Result<Profile> {
        let text = std::fs::read_to_string(path).with_context(|| path.display().to_string())?;
        let p: Profile = toml::from_str(&text).with_context(|| path.display().to_string())?;
        p.check()?;
        Ok(p)
    }

    fn check(&self) -> Result<()> {
        if self.requests.is_empty() {
            bail!("profile {}: no [[request]]", self.name);
        }
        for r in &self.requests {
            build(r).with_context(|| format!("request type {}", r.name))?;
        }
        if self.requests.iter().map(|r| r.weight).sum::<f64>() <= 0.0 {
            bail!("profile {}: weights sum to zero", self.name);
        }
        Ok(())
    }
}

fn build(r: &RequestType) -> Result<Built> {
    if !(r.weight >= 0.0 && r.weight.is_finite()) {
        bail!("weight must be >= 0");
    }
    if r.minutes.is_empty() || r.minutes.contains(&0) {
        bail!("minutes must be a non-empty list of positive numbers");
    }
    let mode = match r.mode.as_str() {
        "car" => pb::Mode::Car,
        "motorbike" => pb::Mode::Motorbike,
        "cycle" => pb::Mode::Cycle,
        "walk" => pb::Mode::Walk,
        m => bail!("unknown mode {m}"),
    };
    let format = match r.format.as_str() {
        "h3" => pb::GeometryFormat::H3,
        "geojson" => pb::GeometryFormat::Geojson,
        "wkb" => pb::GeometryFormat::Wkb,
        f => bail!("unknown format {f}"),
    };
    let inbound = match r.direction.as_str() {
        "outbound" => false,
        "inbound" => true,
        d => bail!("unknown direction {d}"),
    };
    let when = match r.time.as_str() {
        "free-flow" => When::FreeFlow,
        "weekday" => When::Weekday,
        t => {
            let (d, hm) = t
                .split_once(' ')
                .with_context(|| format!("time '{t}': free-flow, weekday or '<day> HH:MM'"))?;
            let day = ["mon", "tue", "wed", "thu", "fri", "sat", "sun"]
                .iter()
                .position(|x| *x == d.to_ascii_lowercase())
                .with_context(|| format!("unknown day '{d}'"))? as i64;
            let (h, m) = hm.split_once(':').context("time must be HH:MM")?;
            let (h, m): (i64, i64) = (h.parse()?, m.parse()?);
            if !(0..24).contains(&h) || !(0..60).contains(&m) {
                bail!("time {hm} out of range");
            }
            When::Fixed(day, h * 60 + m)
        }
    };
    Ok(Built {
        mode,
        format,
        inbound,
        durations_s: r.minutes.iter().map(|m| m * 60).collect(),
        when,
    })
}

/// Monday 2027-01-11 00:00 WIB: a normal week, no public holidays.
fn week_start() -> chrono::DateTime<chrono::FixedOffset> {
    let wib = chrono::FixedOffset::east_opt(7 * 3600).expect("offset");
    wib.from_local_datetime(
        &NaiveDate::from_ymd_opt(2027, 1, 11)
            .expect("date")
            .and_hms_opt(0, 0, 0)
            .expect("time"),
    )
    .single()
    .expect("unambiguous")
}

impl Generator {
    pub fn new(profile: Profile, centers: Vec<LatLng>, seed: u64) -> Result<Generator> {
        let built = profile
            .requests
            .iter()
            .map(build)
            .collect::<Result<Vec<_>>>()?;
        let weights = profile.requests.iter().map(|r| r.weight).collect();
        Ok(Generator {
            profile,
            built,
            weights,
            centers,
            rng: Rng::new(seed),
        })
    }

    #[cfg(test)]
    pub fn types(&self) -> usize {
        self.built.len()
    }

    /// Next request and the index of its type.
    pub fn next(&mut self) -> (usize, pb::IsochroneRequest) {
        let i = self.rng.weighted(&self.weights);
        let b = &self.built[i];
        let c = self.centers[self.rng.below(self.centers.len())];
        let at = match b.when {
            When::FreeFlow => None,
            When::Weekday => {
                let day = self.rng.below(5) as i64;
                let minute = 6 * 60 + self.rng.below(16 * 60) as i64;
                Some((day, minute))
            }
            When::Fixed(d, m) => Some((d, m)),
        };
        let spec = match at {
            None => pb::time_spec::Spec::FreeFlow(true),
            Some((d, m)) => {
                let t = week_start() + Duration::days(d) + Duration::minutes(m);
                let ts = prost_types::Timestamp {
                    seconds: t.timestamp(),
                    nanos: 0,
                };
                if b.inbound {
                    pb::time_spec::Spec::Arrival(ts)
                } else {
                    pb::time_spec::Spec::Departure(ts)
                }
            }
        };
        let req = pb::IsochroneRequest {
            center: Some(pb::LatLng {
                lat: c.lat,
                lng: c.lng,
            }),
            mode: b.mode as i32,
            direction: if b.inbound {
                pb::Direction::Inbound
            } else {
                pb::Direction::Outbound
            } as i32,
            durations_s: b.durations_s.clone(),
            time: Some(pb::TimeSpec {
                spec: Some(spec),
                require_traffic: false,
            }),
            format: b.format as i32,
            ..Default::default()
        };
        (i, req)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn default_profile_parses_and_generates() {
        let p: Profile = toml::from_str(include_str!("../../../tests/perf/default.toml")).unwrap();
        p.check().unwrap();
        let mut g = Generator::new(p.clone(), vec![LatLng::new(-6.2, 106.8)], 3).unwrap();
        let mut seen = vec![0usize; g.types()];
        for _ in 0..5_000 {
            let (i, r) = g.next();
            seen[i] += 1;
            assert_eq!(
                r.durations_s,
                p.requests[i]
                    .minutes
                    .iter()
                    .map(|m| m * 60)
                    .collect::<Vec<_>>()
            );
        }
        // Every type with weight shows up, in roughly its share.
        let total: f64 = p.requests.iter().map(|r| r.weight).sum();
        for (r, n) in p.requests.iter().zip(&seen) {
            let share = *n as f64 / 5_000.0;
            assert!(
                (share - r.weight / total).abs() < 0.03,
                "{} {share}",
                r.name
            );
        }
    }

    #[test]
    fn weekday_times_fall_on_weekdays_in_the_day() {
        let p: Profile = toml::from_str(
            r#"name = "t"
               [[request]]
               name = "a"
               weight = 1
               mode = "car"
               minutes = [10]
               time = "weekday""#,
        )
        .unwrap();
        let mut g = Generator::new(p, vec![LatLng::new(-6.2, 106.8)], 1).unwrap();
        let wib = chrono::FixedOffset::east_opt(7 * 3600).unwrap();
        for _ in 0..500 {
            let (_, r) = g.next();
            let Some(pb::time_spec::Spec::Departure(ts)) = r.time.unwrap().spec else {
                panic!("expected a departure")
            };
            let t = chrono::DateTime::from_timestamp(ts.seconds, 0)
                .unwrap()
                .with_timezone(&wib);
            use chrono::{Datelike, Timelike};
            assert!(t.weekday().num_days_from_monday() < 5);
            assert!((6..22).contains(&t.hour()));
        }
    }

    #[test]
    fn bad_values_are_rejected() {
        for bad in [
            r#"mode = "plane""#,
            r#"mode = "car"
               format = "png""#,
            r#"mode = "car"
               time = "tue 25:00""#,
        ] {
            let text = format!(
                "name = \"t\"\n[[request]]\nname = \"a\"\nweight = 1\nminutes = [10]\n{bad}"
            );
            let p: Profile = toml::from_str(&text).unwrap();
            assert!(p.check().is_err(), "{bad}");
        }
    }
}
