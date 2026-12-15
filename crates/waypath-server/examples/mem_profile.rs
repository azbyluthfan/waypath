//! Scratch: heap in use and peak after each startup step, with a counting
//! allocator. Usage: mem_profile <server.toml>
use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicIsize, AtomicUsize, Ordering::Relaxed};
use std::sync::Arc;
use waypath_core::snap::SnapIndex;
use waypath_core::Graph;
use waypath_geometry::h3index::H3RoadIndex;
use waypath_server::config::ServerConfig;
use waypath_server::engine::Engine;
use waypath_speeds::FactorStore;

struct Counting;
static LIVE: AtomicIsize = AtomicIsize::new(0);
static PEAK: AtomicIsize = AtomicIsize::new(0);
static COUNT: AtomicUsize = AtomicUsize::new(0);

unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, l: Layout) -> *mut u8 {
        let n = LIVE.fetch_add(l.size() as isize, Relaxed) + l.size() as isize;
        PEAK.fetch_max(n, Relaxed);
        COUNT.fetch_add(1, Relaxed);
        unsafe { System.alloc(l) }
    }
    unsafe fn dealloc(&self, p: *mut u8, l: Layout) {
        LIVE.fetch_sub(l.size() as isize, Relaxed);
        unsafe { System.dealloc(p, l) }
    }
    unsafe fn realloc(&self, p: *mut u8, l: Layout, n: usize) -> *mut u8 {
        let d = n as isize - l.size() as isize;
        let v = LIVE.fetch_add(d, Relaxed) + d;
        PEAK.fetch_max(v, Relaxed);
        unsafe { System.realloc(p, l, n) }
    }
}
#[global_allocator]
static A: Counting = Counting;

fn report(step: &str) {
    let mb = |x: isize| x as f64 / 1e6;
    println!(
        "{step:<28} live {:8.0} MB  peak {:8.0} MB  allocs {:>10}",
        mb(LIVE.load(Relaxed)),
        mb(PEAK.swap(LIVE.load(Relaxed), Relaxed)),
        COUNT.swap(0, Relaxed)
    );
}

fn main() {
    let cfg = ServerConfig::load(std::path::Path::new(&std::env::args().nth(1).unwrap())).unwrap();
    report("start");
    let g = Arc::new(Graph::open(&cfg.graph).unwrap());
    report("graph open (mmap)");
    counts(&g);
    if std::env::var("COUNTS_ONLY").is_ok() {
        return;
    }
    let t = std::time::Instant::now();
    let s = SnapIndex::new(&g);
    eprintln!(
        "snap index built in {:.1} s, {} MB",
        t.elapsed().as_secs_f64(),
        s.bytes() / 1_000_000
    );
    report("snap index");
    // Snap timing: 100k random points around Jakarta, car, 500 m.
    let mut x: u64 = 0x2545F4914F6CDD1D;
    let mut r = || {
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        (x >> 11) as f64 / (1u64 << 53) as f64
    };
    let pts: Vec<waypath_core::LatLng> = (0..100_000)
        .map(|_| waypath_core::LatLng::new(-6.40 + r() * 0.35, 106.65 + r() * 0.40))
        .collect();
    let t = std::time::Instant::now();
    let mut found = 0;
    for p in &pts {
        found += s.snap(&g, *p, waypath_core::Mode::Car, 500.0).is_some() as usize;
    }
    eprintln!(
        "100k car snaps: {:.2} us each, {} found",
        t.elapsed().as_secs_f64() * 1e6 / 1e5,
        found
    );
    report("after snaps");
    drop(s);
    report("  dropped");
    let h = H3RoadIndex::build(&g, cfg.isochrone.default_h3_resolution).unwrap();
    report("h3 road index");
    drop(h);
    report("  dropped");
    let f = Arc::new(FactorStore::open(cfg.factors.as_deref()));
    report("factors");
    let e = Engine::new(g.clone(), f, cfg.clone());
    report("engine::new");
    while !e.landmarks_ready() {
        std::thread::sleep(std::time::Duration::from_millis(200));
    }
    report("landmarks ready");
}

#[allow(dead_code)]
fn counts(g: &Graph) {
    let mut segs = 0usize;
    let mut long = 0usize;
    let mut maxp = 0usize;
    for i in 0..g.num_geoms() as u32 {
        let n = g.geom_points(i).len();
        segs += n.saturating_sub(1);
        maxp = maxp.max(n);
        if n > 50 {
            long += 1;
        }
    }
    println!(
        "geoms {} segments {} geoms>50pts {} max pts {}",
        g.num_geoms(),
        segs,
        long,
        maxp
    );
}
