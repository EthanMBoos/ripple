//! A fixed-wing aircraft follows a velocity command the way an autopilot
//! does: speed and climb stop at the aircraft's limits.
use std::path::PathBuf;
use std::sync::Arc;

use anyhow::Result;
use ripple_core::plugin::PluginRegistry;
use ripple_core::{Mission, Params, Simulation, SimulationFrame};

/// SimpleAircraft with the Rascal's limits, starting east at 20 m/s and 300 m,
/// commanded `velocity_mps` for `end_s`.
fn fly(name: &str, velocity: [f64; 3], end_s: f64) -> Result<Vec<SimulationFrame>> {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let path = std::env::temp_dir().join(format!("ripple-{name}-{}.yaml", std::process::id()));
    std::fs::write(
        &path,
        format!(
            "format_version: 1
name: {name}
run:
  end_s: {end_s}
  dt_s: 0.01
entities:
  rascal:
    team: 1
    position_m: [0, 0, 300]
    velocity_mps: [20, 0, 0]
    autonomy:
      ConstantVelocity:
        velocity_mps: {velocity:?}
    controller:
      AircraftVelocityController:
      SimpleAircraftControllerPID:
    motion_model:
      SimpleAircraft:
        airframe: rascal
"
        ),
    )?;
    let mission = Mission::load(&path, &root, &Params::new());
    std::fs::remove_file(&path)?;
    let mut simulation =
        Simulation::new(mission?.scenario, Arc::new(PluginRegistry::with_builtins()))?;
    let mut frames = Vec::new();
    while let Some(frame) = simulation.step()? {
        frames.push(frame);
    }
    Ok(frames)
}

fn speed_mps(frame: &SimulationFrame) -> f64 {
    frame.entities[0].truth.velocity_world_mps.norm()
}

#[test]
fn speed_and_climb_stop_at_the_aircrafts_limits() -> Result<()> {
    // 60 m/s and a 20 m/s climb: beyond the Rascal's 35.3 m/s and 4.0 m/s.
    let frames = fly("velocity-limits", [60.0, 0.0, 20.0], 40.0)?;
    let last = frames.last().unwrap();
    assert!((speed_mps(last) - 35.3).abs() < 1e-6, "{}", speed_mps(last));
    let climb_mps = last.entities[0].truth.velocity_world_mps.z;
    assert!((climb_mps - 4.0).abs() < 1e-6, "{climb_mps}");
    Ok(())
}
