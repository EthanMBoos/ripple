//! Per-plugin simulation-time update rates.
use anyhow::{Result, ensure};
use vstd::prelude::*;

pub(crate) mod proof;

verus! {

broadcast use proof::rate_facts;

#[derive(Clone, Copy, Debug)]
pub(crate) struct Rate {
    pub period_s: f64,
    /// Time until the plugin is next due.
    pub remaining_s: f64,
    /// Time since the plugin last ran.
    pub elapsed_s: f64,
}

#[verifier::external]
impl Rate {
    pub(crate) fn new(rate_hz: f64) -> Result<Self> {
        ensure!(rate_hz >= 0.0, "loop_rate_hz must be nonnegative");
        Ok(Self {
            period_s: if rate_hz == 0.0 { 0.0 } else { 1.0 / rate_hz },
            remaining_s: 0.0,
            elapsed_s: 0.0,
        })
    }
}

impl Rate {
    /// Called once per tick (or substep) of length `dt_s`. The plugin runs on
    /// its first call and then on the call nearest each due time, so rounding
    /// in the countdown cannot make it a tick late. When it runs, returns the
    /// time since it last ran: `dt_s` on its first run and without a rate.
    // Verus proves the body meets this claim; proof.rs spells the claim out.
    pub(crate) fn due(&mut self, dt_s: f64) -> (ran: Option<f64>)
        ensures proof::stepped(old(self), final(self), dt_s, ran)
    {
        self.elapsed_s += dt_s;
        let due = self.remaining_s < dt_s / 2.0;
        if due {
            self.remaining_s += self.period_s;
        }
        self.remaining_s -= dt_s;
        if self.period_s == 0.0 {
            self.remaining_s = 0.0;
        }
        if due {
            let elapsed_s = self.elapsed_s;
            self.elapsed_s = 0.0;
            Some(elapsed_s)
        } else {
            None
        }
    }
}

} // verus!
