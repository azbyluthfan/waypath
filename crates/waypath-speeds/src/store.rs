//! Hot-swappable factor table. Requests take a snapshot (`Arc`) at start, so
//! in-flight searches finish on the version they started with.

use crate::factors::FactorTable;
use arc_swap::ArcSwapOption;
use std::path::{Path, PathBuf};
use std::sync::{Arc, Mutex};
use std::time::SystemTime;

/// Load state, exposed through the Info RPC.
#[derive(Clone, Debug, Default)]
pub struct StoreStatus {
    pub path: Option<PathBuf>,
    pub loaded_version: Option<String>,
    pub last_error: Option<String>,
    pub loaded_mtime: Option<SystemTime>,
}

#[derive(Default)]
pub struct FactorStore {
    current: ArcSwapOption<FactorTable>,
    status: Mutex<StoreStatus>,
}

impl FactorStore {
    /// A store with no table (free-flow only).
    pub fn empty() -> Self {
        Self::default()
    }

    /// Tries to load `path`. Failure is logged and recorded; the server keeps
    /// running on free-flow (or on the previously loaded table on reload).
    pub fn open(path: Option<&Path>) -> Self {
        let s = Self::empty();
        if let Some(p) = path {
            s.status.lock().unwrap().path = Some(p.to_path_buf());
            s.reload();
        }
        s
    }

    pub fn current(&self) -> Option<Arc<FactorTable>> {
        self.current.load_full()
    }

    pub fn status(&self) -> StoreStatus {
        self.status.lock().unwrap().clone()
    }

    /// Reloads from the configured path. A missing file unloads the table; an
    /// invalid file keeps the current table and records the error.
    pub fn reload(&self) {
        let Some(path) = self.status.lock().unwrap().path.clone() else {
            return;
        };
        if !path.exists() {
            if self.current.load().is_some() {
                tracing::warn!(path = %path.display(), "factor file removed; switching to free-flow");
            }
            self.unload();
            let mut st = self.status.lock().unwrap();
            st.last_error = Some(format!("factor file {} not found", path.display()));
            return;
        }
        let mtime = std::fs::metadata(&path).and_then(|m| m.modified()).ok();
        match FactorTable::load_parquet(&path) {
            Ok(t) => {
                tracing::info!(
                    version = t.version(),
                    rows = t.rows(),
                    missing_cells = t.missing_cells(),
                    "factor table loaded"
                );
                let mut st = self.status.lock().unwrap();
                st.loaded_version = Some(t.version().to_string());
                st.last_error = None;
                st.loaded_mtime = mtime;
                self.current.store(Some(Arc::new(t)));
            }
            Err(e) => {
                tracing::error!(path = %path.display(), error = %e, "factor table rejected; keeping current state");
                let mut st = self.status.lock().unwrap();
                st.last_error = Some(e.to_string());
                st.loaded_mtime = mtime;
            }
        }
    }

    /// Reloads only if the file's modification time changed (or it vanished).
    pub fn reload_if_changed(&self) {
        let (path, seen) = {
            let st = self.status.lock().unwrap();
            (st.path.clone(), st.loaded_mtime)
        };
        let Some(path) = path else { return };
        let now = std::fs::metadata(&path).and_then(|m| m.modified()).ok();
        if now != seen || (now.is_none() && self.current.load().is_some()) {
            self.reload();
        }
    }

    /// Switches to free-flow.
    pub fn unload(&self) {
        self.current.store(None);
        let mut st = self.status.lock().unwrap();
        st.loaded_version = None;
        st.loaded_mtime = None;
    }

    /// Installs a table directly (tests, embedding).
    pub fn set(&self, t: FactorTable) {
        let mut st = self.status.lock().unwrap();
        st.loaded_version = Some(t.version().to_string());
        self.current.store(Some(Arc::new(t)));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::factors::{write_parquet, FactorRow};
    use waypath_core::{DayType, RoadClass, Slot, ZoneType};

    #[test]
    fn hot_swap_keeps_old_snapshot_and_survives_bad_files() {
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("factors.parquet");
        let row = |f| FactorRow {
            zone: Some(ZoneType::Rural),
            class: RoadClass::Local,
            slot: Slot {
                day_type: DayType::Sun,
                index: 1,
            },
            factor: f,
            n_obs: None,
            high_confidence: true,
        };
        write_parquet(&p, "v1", &[row(0.9)]).unwrap();
        let store = FactorStore::open(Some(&p));
        let snap = store.current().unwrap();
        assert_eq!(snap.version(), "v1");

        write_parquet(&p, "v2", &[row(0.8)]).unwrap();
        store.reload();
        assert_eq!(store.current().unwrap().version(), "v2");
        assert_eq!(snap.version(), "v1", "old snapshot unaffected");

        std::fs::write(&p, b"not parquet").unwrap();
        store.reload();
        assert_eq!(store.current().unwrap().version(), "v2");
        assert!(store.status().last_error.is_some());

        std::fs::remove_file(&p).unwrap();
        store.reload_if_changed();
        assert!(store.current().is_none());

        let missing = FactorStore::open(Some(&dir.path().join("nope.parquet")));
        assert!(missing.current().is_none() && missing.status().last_error.is_some());
    }
}
