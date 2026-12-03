//! Readiness from the adapter session, checked before a tick can release it.
use std::{
    fs,
    path::{Path, PathBuf},
};

use anyhow::{Context, Result, ensure};

pub struct ReleaseGate {
    release_s: f64,
    report: PathBuf,
    checked: bool,
}

impl ReleaseGate {
    pub fn new(release_s: f64, directory: &Path) -> Self {
        Self {
            release_s,
            report: directory.join("release-ready"),
            checked: false,
        }
    }

    /// The motion model can release on a substep inside this tick. Check
    /// readiness before running any part of that tick.
    pub fn before_tick(&mut self, time_s: f64, dt_s: f64) -> Result<()> {
        if self.checked || time_s + dt_s <= self.release_s {
            return Ok(());
        }
        let report = fs::read_to_string(&self.report).with_context(|| {
            format!(
                "no SITL readiness for {} s release at {}",
                self.release_s,
                self.report.display()
            )
        })?;
        let times = report
            .split_whitespace()
            .map(str::parse::<f64>)
            .collect::<Result<Vec<_>, _>>()
            .with_context(|| format!("invalid SITL readiness at {}", self.report.display()))?;
        let [ready_since_s, latest_s] = times.as_slice() else {
            anyhow::bail!("invalid SITL readiness at {}", self.report.display());
        };
        let deadline_s = self.release_s - 1.0;
        ensure!(
            ready_since_s.is_finite()
                && *ready_since_s <= deadline_s
                && (deadline_s..=self.release_s).contains(latest_s),
            "late or stale SITL readiness for {} s release at {}",
            self.release_s,
            self.report.display()
        );
        self.checked = true;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_release_tick_requires_fresh_readiness_from_its_aircraft() -> Result<()> {
        let dir = std::env::temp_dir().join(format!("ripple-release-gate-{}", std::process::id()));
        fs::create_dir_all(&dir)?;
        let mut gate = ReleaseGate::new(40.0, &dir);
        gate.before_tick(39.0, 0.5)?;
        assert!(gate.before_tick(39.5, 1.0).is_err());
        fs::write(dir.join("release-ready"), "38 38.9")?;
        assert!(gate.before_tick(39.5, 1.0).is_err());
        fs::write(dir.join("release-ready"), "39.8 39.8")?;
        assert!(gate.before_tick(39.5, 1.0).is_err());
        fs::write(dir.join("release-ready"), "38.9 39.8")?;
        gate.before_tick(39.5, 1.0)?;
        fs::remove_dir_all(dir)?;
        gate.before_tick(40.5, 1.0)?;
        Ok(())
    }
}
