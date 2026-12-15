//! Query planner (design A6 [3]): (pair, slot, provider) jobs with a
//! concrete future departure time and a priority.
//!
//! - **Departure:** the slot's midpoint (02:30 for the merged 00:00-05:00
//!   slot), on the next date on or after `start` with the slot's day type
//!   that is not a skipped date (holidays). Mon-Thu pairs are spread over
//!   Monday to Thursday by pair id.
//! - **Priority:** weekday peaks first, then weekday daytime, weekend
//!   daytime, and evenings and night last, so a budget cut keeps the slots
//!   that matter most. Within a priority, slot by slot over all pairs.
//! - **Idempotent:** a job id is `campaign:provider:pair:slot`, and the
//!   runner skips ids already in the call log.

use anyhow::{bail, Context, Result};
use chrono::{DateTime, Datelike, Duration, FixedOffset, NaiveDate, NaiveTime, TimeZone};
use std::collections::HashSet;
use waypath_core::{DayType, Slot};

use crate::config::PlanConfig;
use crate::store::{Job, Pair};

/// WIB, UTC+7.
pub fn wib() -> FixedOffset {
    FixedOffset::east_opt(7 * 3600).expect("valid offset")
}

/// Local start time of a slot's midpoint.
pub fn slot_midpoint(index: u8) -> NaiveTime {
    if index == 0 {
        NaiveTime::from_hms_opt(2, 30, 0)
    } else {
        NaiveTime::from_hms_opt(index as u32 + 4, 30, 0)
    }
    .expect("valid time")
}

/// Weekday (Monday = 0) a job for `slot` and `pair_id` departs on.
pub fn weekday_for(slot: Slot, pair_id: u32) -> u32 {
    match slot.day_type {
        DayType::MonThu => pair_id % 4,
        DayType::Fri => 4,
        DayType::Sat => 5,
        DayType::Sun => 6,
    }
}

/// Departure for a job: first date on or after `start` with the weekday,
/// not in `skip`.
pub fn departure(
    start: NaiveDate,
    slot: Slot,
    pair_id: u32,
    skip: &HashSet<NaiveDate>,
) -> DateTime<FixedOffset> {
    let want = weekday_for(slot, pair_id);
    let mut d = start;
    while d.weekday().num_days_from_monday() != want || skip.contains(&d) {
        d += Duration::days(1);
    }
    wib()
        .from_local_datetime(&d.and_time(slot_midpoint(slot.index)))
        .single()
        .expect("fixed offset is unambiguous")
}

/// Moves a planned departure forward by whole weeks until it is at least
/// `lead` after `now` (jobs planned days ago must still be in the future),
/// skipping `skip` dates.
pub fn roll_forward(
    planned: DateTime<FixedOffset>,
    now: DateTime<FixedOffset>,
    lead: Duration,
    skip: &HashSet<NaiveDate>,
) -> DateTime<FixedOffset> {
    let mut d = planned;
    while d < now + lead || skip.contains(&d.date_naive()) {
        d += Duration::weeks(1);
    }
    d
}

/// Priority rank of a slot (lower first).
pub fn priority(slot: Slot) -> u32 {
    let weekday = matches!(slot.day_type, DayType::MonThu | DayType::Fri);
    let i = slot.index;
    let peak = (2..=5).contains(&i) || (12..=15).contains(&i); // 06-10, 16-20
    let day = (2..=15).contains(&i);
    match (weekday, peak, day) {
        (true, true, _) => 0,
        (true, false, true) => 1,
        (false, _, true) => 2,
        _ => 3,
    }
}

/// Slots from config: `all`, or `day_type:index` entries.
pub fn parse_slots(spec: &[String]) -> Result<Vec<Slot>> {
    let mut out = Vec::new();
    for s in spec {
        if s == "all" {
            for d in DayType::ALL {
                for i in 0..Slot::PER_DAY as u8 {
                    out.push(Slot::new(d, i).expect("in range"));
                }
            }
            continue;
        }
        let (d, i) = s
            .split_once(':')
            .with_context(|| format!("slot {s:?}: want day_type:index"))?;
        let d: DayType = d.parse().map_err(anyhow::Error::msg)?;
        let i: u8 = i.parse().with_context(|| format!("slot {s:?}"))?;
        out.push(Slot::new(d, i).with_context(|| format!("slot {s:?}: index 0..19"))?);
    }
    out.sort_by_key(|s| s.ordinal());
    out.dedup();
    if out.is_empty() {
        bail!("no slots to plan");
    }
    Ok(out)
}

pub fn parse_skip(dates: &[String]) -> Result<HashSet<NaiveDate>> {
    dates
        .iter()
        .map(|d| {
            NaiveDate::parse_from_str(d, "%Y-%m-%d").with_context(|| format!("skip date {d:?}"))
        })
        .collect()
}

/// All jobs for a campaign and provider, in run order.
pub fn plan(
    pairs: &[Pair],
    cfg: &PlanConfig,
    campaign: &str,
    provider: &str,
    start: NaiveDate,
) -> Result<Vec<Job>> {
    if campaign.contains(':') || provider.contains(':') {
        bail!("campaign and provider names cannot contain ':'");
    }
    let slots = parse_slots(&cfg.slots)?;
    let skip = parse_skip(&cfg.skip_dates)?;
    let mut jobs = Vec::with_capacity(pairs.len() * slots.len());
    for &slot in &slots {
        for p in pairs {
            jobs.push(Job {
                job_id: format!("{campaign}:{provider}:{}:{}", p.pair_id, slot.ordinal()),
                campaign: campaign.to_string(),
                provider: provider.to_string(),
                pair_id: p.pair_id,
                slot,
                departure: departure(start, slot, p.pair_id, &skip).to_rfc3339(),
                priority: priority(slot),
            });
        }
    }
    jobs.sort_by_key(|j| (j.priority, j.slot.ordinal(), j.pair_id));
    Ok(jobs)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn d(s: &str) -> NaiveDate {
        NaiveDate::parse_from_str(s, "%Y-%m-%d").unwrap()
    }

    #[test]
    fn departures() {
        // 2026-12-14 is a Monday.
        let none = HashSet::new();
        let s = |dt, i| Slot::new(dt, i).unwrap();
        assert_eq!(
            departure(d("2026-12-14"), s(DayType::MonThu, 0), 0, &none).to_rfc3339(),
            "2026-12-14T02:30:00+07:00"
        );
        assert_eq!(
            departure(d("2026-12-14"), s(DayType::MonThu, 3), 2, &none).to_rfc3339(),
            "2026-12-16T07:30:00+07:00"
        );
        assert_eq!(
            departure(d("2026-12-14"), s(DayType::Sun, 19), 0, &none).to_rfc3339(),
            "2026-12-20T23:30:00+07:00"
        );
        // Christmas Day (a Friday) skipped: the next Friday.
        let skip = parse_skip(&["2026-12-25".into()]).unwrap();
        assert_eq!(
            departure(d("2026-12-21"), s(DayType::Fri, 4), 0, &skip).to_rfc3339(),
            "2027-01-01T08:30:00+07:00"
        );
        let planned = departure(d("2026-12-14"), s(DayType::MonThu, 4), 0, &none);
        let now = wib().with_ymd_and_hms(2026, 12, 20, 12, 0, 0).unwrap();
        assert_eq!(
            roll_forward(planned, now, Duration::hours(1), &none).to_rfc3339(),
            "2026-12-21T08:30:00+07:00"
        );
    }

    #[test]
    fn plan_orders_and_ids() {
        let pair = |id| Pair {
            pair_id: id,
            stratum: "short".into(),
            origin: waypath_core::LatLng::new(-6.2, 106.8),
            destination: waypath_core::LatLng::new(-6.21, 106.82),
            origin_zone: waypath_core::ZoneType::MetroCore,
            dest_zone: waypath_core::ZoneType::MetroCore,
            route_km: 3.0,
            free_flow_min: 6.0,
            sample_seed: 1,
            graph_version: "g".into(),
        };
        let cfg = PlanConfig::default();
        let jobs = plan(&[pair(1), pair(2)], &cfg, "v1", "here", d("2026-12-14")).unwrap();
        assert_eq!(jobs.len(), 160);
        let ids: HashSet<_> = jobs.iter().map(|j| &j.job_id).collect();
        assert_eq!(ids.len(), 160);
        assert_eq!(jobs[0].priority, 0);
        assert_eq!(jobs.last().unwrap().priority, 3);
        assert!(jobs.windows(2).all(|w| w[0].priority <= w[1].priority));
        let cfg = PlanConfig {
            slots: vec!["fri:3".into(), "sat:0".into()],
            skip_dates: vec![],
        };
        assert_eq!(
            plan(&[pair(1)], &cfg, "v1", "here", d("2026-12-14"))
                .unwrap()
                .len(),
            2
        );
        assert!(plan(&[pair(1)], &cfg, "v:1", "here", d("2026-12-14")).is_err());
        assert!(parse_slots(&["mon_thu:20".into()]).is_err());
    }
}
