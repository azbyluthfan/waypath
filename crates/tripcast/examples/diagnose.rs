//! Diagnostic: calls a provider for each pair (each request recorded in the
//! usage ledger first), keeps the route line in memory only, and explains
//! where and why it does not match onto Waypath roads.
//!
//! diagnose <graph> <tripcast.toml> <pairs.parquet> <here|tomtom> <departure rfc3339>
use std::sync::Arc;
use std::time::Duration;
use tripcast::config::Config;
use tripcast::decompose::{chunks, line_length, Context};
use tripcast::provider::{Http, Provider};
use tripcast::usage::{Ledger, Reserve};
use waypath_core::geo::haversine_m;
use waypath_core::{Graph, Mode};
use waypath_speeds::SpeedConfig;
use waypath_traffic::links::{Confidence, OsmIndex};
use waypath_traffic::matcher::{MatchConfig, Matcher};

fn verdict<T>(r: &Result<(T, Confidence), waypath_traffic::matcher::Unmatched>) -> String {
    match r {
        Ok((_, c)) => format!("{c:?}"),
        Err(u) => u.as_str().to_string(),
    }
}

#[tokio::main]
async fn main() -> anyhow::Result<()> {
    let a: Vec<String> = std::env::args().collect();
    let g = Arc::new(Graph::open(&a[1])?);
    let cfg = Config::load(std::path::Path::new(&a[2]))?;
    let pairs = tripcast::store::read_pairs(std::path::Path::new(&a[3]))?;
    let name = a[4].as_str();
    let dep = chrono::DateTime::parse_from_rfc3339(&a[5])?;
    let (prov, limit) = match name {
        "here" => (
            Provider::Here(Http::new(
                "",
                "https://router.hereapi.com",
                std::env::var("HERE_API_KEY")?,
                Duration::from_secs(30),
            )?),
            cfg.providers.here.monthly_limit,
        ),
        _ => (
            Provider::TomTom(Http::new(
                "",
                "https://api.tomtom.com",
                std::env::var("TOMTOM_API_KEY")?,
                Duration::from_secs(30),
            )?),
            cfg.providers.tomtom.monthly_limit,
        ),
    };
    let ledger = Ledger::open(&tripcast::usage::default_path()?)?;
    let ctx = Context::new(g.clone(), SpeedConfig::default());
    let osm = OsmIndex::new(vec![]);
    let m = |c: MatchConfig| Matcher {
        graph: &g,
        snap: &ctx.snap,
        osm: &osm,
        cfg: c,
    };
    let base = m(MatchConfig::default());
    let wide = m(MatchConfig {
        buffer_m: 40.0,
        end_radius_m: 40.0,
        ..MatchConfig::default()
    });

    for p in &pairs {
        match ledger.reserve(name, limit, &format!("diagnose:{name}:{}", p.pair_id))? {
            Reserve::Granted => {}
            r => anyhow::bail!("{r:?}"),
        }
        let r = match prov.route(p.origin, p.destination, dep).await {
            Ok(r) => r,
            Err(e) => {
                println!("pair {}: {e:?}", p.pair_id);
                continue;
            }
        };
        let line = &r.line;
        let len = line_length(line);
        let max_gap = line
            .windows(2)
            .map(|w| haversine_m(w[0], w[1]))
            .fold(0.0, f64::max);
        println!(
            "\npair {} {name}: {} pts, line {:.0} m (provider says {:.0} m), max gap {:.0} m, start {:.0} m from origin, end {:.0} m from dest",
            p.pair_id, line.len(), len, r.distance_m, max_gap,
            haversine_m(line[0], p.origin), haversine_m(line[line.len() - 1], p.destination)
        );
        println!(
            "  whole: car {}  motorbike {}  car+wide {}",
            verdict(&base.match_line(line, Mode::Car)),
            verdict(&base.match_line(line, Mode::Motorbike)),
            verdict(&wide.match_line(line, Mode::Car))
        );
        // 500 m windows: where exactly does it fail?
        for (i, w) in chunks(line, 500.0).iter().enumerate() {
            let car = base.match_line(w, Mode::Car);
            if matches!(car, Ok((_, Confidence::High))) {
                continue;
            }
            let mid = w[w.len() / 2];
            let near: Vec<String> = ctx
                .snap
                .candidates(&g, mid, Mode::Walk, 30.0)
                .iter()
                .take(3)
                .map(|s| {
                    let es: Vec<_> = g
                        .geom_edges(s.geom)
                        .into_iter()
                        .filter(|&e| e != waypath_core::graph::NONE)
                        .collect();
                    let e = g.edge(es[0]);
                    format!(
                        "{:?} {:.0}m car:{}",
                        e.road_class(),
                        s.dist_m,
                        es.iter().any(|&x| g.edge(x).allows(Mode::Car))
                    )
                })
                .collect();
            println!(
                "  win {i:>2} ({:.0} m) car {:<20} moto {:<20} wide {:<20} at {:.5},{:.5}  near: {}",
                line_length(w), verdict(&car),
                verdict(&base.match_line(w, Mode::Motorbike)),
                verdict(&wide.match_line(w, Mode::Car)),
                mid.lat, mid.lng, near.join(" | ")
            );
        }
    }
    Ok(())
}
