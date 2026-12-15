//! Usage ledger: one line per HTTP request to a paid provider, written and
//! flushed to disk *before* the request is sent, so the count can only be
//! too high, never too low:
//!
//! - **Shared:** one file for every campaign, call log and process (default
//!   `~/.config/waypath/usage.jsonl`, next to the keys). Two runs at once
//!   see each other's requests: the file is locked while counting and
//!   appending.
//! - **Crash-safe:** a request is recorded before it is sent. A crash after
//!   recording counts a request that may never have reached the provider;
//!   a torn last line was never followed by a request and is ignored.
//! - **Month:** calendar month in UTC. The provider may reset at another
//!   time or on a billing date, so set `monthly_limit` below the free tier.
//!
//! Requests made outside Tripcast with the same account (the provider's
//! own console, other tools) are not in the ledger.

use anyhow::{bail, Context as _, Result};
use chrono::{DateTime, Utc};
use serde::{Deserialize, Serialize};
use std::collections::HashMap;
use std::fs::{File, OpenOptions};
use std::io::{Read, Seek, SeekFrom, Write};
use std::path::{Path, PathBuf};
use std::sync::Mutex;

#[derive(Serialize, Deserialize)]
struct Line {
    at: String,
    provider: String,
    job: String,
}

/// `YYYY-MM` of a time, in UTC.
fn month_of(t: DateTime<Utc>) -> String {
    t.format("%Y-%m").to_string()
}

/// Default ledger path: `$HOME/.config/waypath/usage.jsonl`.
pub fn default_path() -> Result<PathBuf> {
    let home = std::env::var_os("HOME").context("HOME is not set; set run.usage_file")?;
    Ok(PathBuf::from(home).join(".config/waypath/usage.jsonl"))
}

struct State {
    file: File,
    /// Bytes of the file already counted.
    offset: u64,
    /// Requests per (provider, month).
    counts: HashMap<(String, String), u64>,
}

pub struct Ledger {
    path: PathBuf,
    state: Mutex<State>,
}

/// Outcome of [`Ledger::reserve`].
#[derive(Debug, PartialEq, Eq)]
pub enum Reserve {
    /// Recorded; the request may be sent.
    Granted,
    /// The provider's limit for this month is reached; nothing recorded.
    LimitReached { used: u64, limit: u64 },
}

impl Ledger {
    pub fn open(path: &Path) -> Result<Self> {
        if let Some(dir) = path.parent() {
            std::fs::create_dir_all(dir).with_context(|| dir.display().to_string())?;
        }
        let file = OpenOptions::new()
            .read(true)
            .append(true)
            .create(true)
            .open(path)
            .with_context(|| format!("usage ledger {}", path.display()))?;
        let l = Ledger {
            path: path.to_path_buf(),
            state: Mutex::new(State {
                file,
                offset: 0,
                counts: HashMap::new(),
            }),
        };
        {
            let mut st = l.state.lock().expect("lock");
            st.file.lock_shared()?;
            let r = Self::catch_up(&mut st);
            st.file.unlock()?;
            r?;
        }
        Ok(l)
    }

    pub fn path(&self) -> &Path {
        &self.path
    }

    /// Reads lines appended since the last read (by any process).
    fn catch_up(st: &mut State) -> Result<()> {
        let len = st.file.metadata()?.len();
        if len < st.offset {
            bail!("usage ledger shrank; it must only be appended to");
        }
        if len == st.offset {
            return Ok(());
        }
        st.file.seek(SeekFrom::Start(st.offset))?;
        let mut buf = Vec::with_capacity((len - st.offset) as usize);
        (&st.file).take(len - st.offset).read_to_end(&mut buf)?;
        // Only whole lines; a torn tail is re-read next time (it may still
        // be in the middle of being written by another process).
        let Some(end) = buf.iter().rposition(|&b| b == b'\n') else {
            return Ok(());
        };
        for raw in buf[..end].split(|&b| b == b'\n') {
            let Ok(line) = serde_json::from_slice::<Line>(raw) else {
                continue;
            };
            let Ok(at) = DateTime::parse_from_rfc3339(&line.at) else {
                continue;
            };
            *st.counts
                .entry((line.provider, month_of(at.with_timezone(&Utc))))
                .or_default() += 1;
        }
        st.offset += end as u64 + 1;
        Ok(())
    }

    /// Requests recorded for `provider` in the month of `now`.
    pub fn used(&self, provider: &str, now: DateTime<Utc>) -> Result<u64> {
        let mut st = self.state.lock().expect("lock");
        st.file.lock_shared()?;
        let r = Self::catch_up(&mut st);
        st.file.unlock()?;
        r?;
        Ok(st
            .counts
            .get(&(provider.to_string(), month_of(now)))
            .copied()
            .unwrap_or(0))
    }

    /// Records one request for `provider` unless that would pass `limit`
    /// this month (0 = no limit). The line is on disk before this returns.
    pub fn reserve(&self, provider: &str, limit: u64, job: &str) -> Result<Reserve> {
        let now = Utc::now();
        let mut st = self.state.lock().expect("lock");
        st.file.lock()?;
        let r = (|| -> Result<Reserve> {
            Self::catch_up(&mut st)?;
            // Under the exclusive lock nobody is mid-write, so bytes past the
            // last whole line are a crash remnant: end them, or the next line
            // would be glued to them and lost from the count.
            let len = st.file.metadata()?.len();
            if len > st.offset {
                st.file.write_all(b"\n")?;
                st.offset = len + 1;
            }
            let key = (provider.to_string(), month_of(now));
            let used = st.counts.get(&key).copied().unwrap_or(0);
            if limit > 0 && used >= limit {
                return Ok(Reserve::LimitReached { used, limit });
            }
            let mut text = serde_json::to_string(&Line {
                at: now.to_rfc3339(),
                provider: provider.to_string(),
                job: job.to_string(),
            })?;
            text.push('\n');
            st.file.write_all(text.as_bytes())?;
            st.file.sync_data()?;
            st.offset += text.len() as u64;
            *st.counts.entry(key).or_default() += 1;
            Ok(Reserve::Granted)
        })();
        st.file.unlock()?;
        r.with_context(|| format!("usage ledger {}", self.path.display()))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn counts_across_handles_and_stops_at_the_limit() {
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("sub/usage.jsonl");
        let a = Ledger::open(&p).unwrap();
        let b = Ledger::open(&p).unwrap();
        assert_eq!(a.reserve("here", 3, "j1").unwrap(), Reserve::Granted);
        assert_eq!(b.reserve("here", 3, "j2").unwrap(), Reserve::Granted);
        assert_eq!(a.reserve("tomtom", 3, "j3").unwrap(), Reserve::Granted);
        assert_eq!(a.reserve("here", 3, "j4").unwrap(), Reserve::Granted);
        // b has not seen j4 yet; it must re-read before deciding.
        assert_eq!(
            b.reserve("here", 3, "j5").unwrap(),
            Reserve::LimitReached { used: 3, limit: 3 }
        );
        assert_eq!(b.used("here", Utc::now()).unwrap(), 3);
        assert_eq!(b.used("tomtom", Utc::now()).unwrap(), 1);
        // A fresh handle counts from the file; a torn tail is ignored.
        std::fs::OpenOptions::new()
            .append(true)
            .open(&p)
            .unwrap()
            .write_all(b"{\"at\":\"20")
            .unwrap();
        let c = Ledger::open(&p).unwrap();
        assert_eq!(c.used("here", Utc::now()).unwrap(), 3);
        assert_eq!(c.reserve("here", 0, "j6").unwrap(), Reserve::Granted);
        assert_eq!(
            Ledger::open(&p).unwrap().used("here", Utc::now()).unwrap(),
            4
        );
    }

    #[test]
    fn other_months_do_not_count() {
        let dir = tempfile::tempdir().unwrap();
        let p = dir.path().join("usage.jsonl");
        std::fs::write(
            &p,
            "{\"at\":\"2020-01-31T23:59:59+00:00\",\"provider\":\"here\",\"job\":\"old\"}\n",
        )
        .unwrap();
        let l = Ledger::open(&p).unwrap();
        assert_eq!(l.used("here", Utc::now()).unwrap(), 0);
        let jan: DateTime<Utc> = "2020-01-15T00:00:00Z".parse().unwrap();
        assert_eq!(l.used("here", jan).unwrap(), 1);
    }
}
