//! Simulation-level contracts the proofs leave to tests, since random draws
//! are trusted there: spawns are sampled around the configured start, and one
//! observer's error on a target does not depend on what else it sees.
use std::path::PathBuf;
use std::sync::Arc;

use anyhow::Result;
use ripple_core::plugin::*;
use ripple_core::{Mission, Params, Simulation, SimulationFrame};

/// Keeps the state it starts with.
struct Still;
impl MotionModel for Still {
    type Config = ();
    fn new(_: &()) -> Self {
        Self
    }

    fn step(&mut self, _context: &mut MotionContext, _io: &mut PluginIo) -> Result<()> {
        Ok(())
    }
}

/// Runs a YAML mission to the end; returns its frames and the finished simulation.
fn run(name: &str, yaml: &str) -> Result<(Vec<SimulationFrame>, Simulation)> {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let path = std::env::temp_dir().join(format!("ripple-{name}-{}.yaml", std::process::id()));
    std::fs::write(&path, yaml)?;
    let mut registry = PluginRegistry::with_builtins();
    registry.register_motion::<Still>("Still")?;
    let mission = Mission::load(&path, &root, &Params::new());
    std::fs::remove_file(&path)?;
    let mut simulation = Simulation::new(mission?.scenario, Arc::new(registry))?;
    let mut frames = Vec::new();
    while let Some(frame) = simulation.step()? {
        frames.push(frame);
    }
    Ok((frames, simulation))
}

#[test]
fn every_spawn_is_sampled_around_the_configured_start() -> Result<()> {
    let (_, simulation) = run(
        "spawn",
        "format_version: 1
name: spawn
run:
  end_s: 40
  dt_s: 0.1
entities:
  still:
    team: 1
    count: 200
    spawn:
      rate_hz: 10
      batch_size: 1
    position_m: [10.123456789, -3.000000123, 0]
    heading_deg: 90
    heading_stddev_deg: 10
    motion_model:
      Still:
",
    )?;
    let entities = simulation.entities();
    assert_eq!(entities.len(), 200);
    let headings_deg: Vec<f64> = entities
        .iter()
        .map(|entity| {
            entity
                .truth()
                .orientation_world_from_body
                .yaw_world_from_body_rad()
                .to_degrees()
        })
        .collect();
    let mean_deg = headings_deg.iter().sum::<f64>() / 200.0;
    let spread_deg = (headings_deg
        .iter()
        .map(|heading| (heading - mean_deg).powi(2))
        .sum::<f64>()
        / 199.0)
        .sqrt();
    // Independent draws with a 10 degree deviation: the sample mean is within
    // about 0.7 degrees of 90. A random walk would wander far from both.
    assert!((mean_deg - 90.0).abs() < 2.5, "mean {mean_deg}");
    assert!((8.5..11.5).contains(&spread_deg), "spread {spread_deg}");
    // The start position is used as given, to the last digit.
    for entity in entities {
        assert_eq!(entity.truth().position_world_m.x, 10.123456789);
        assert_eq!(entity.truth().position_world_m.y, -3.000000123);
    }
    Ok(())
}

/// (tick, target, axis) -> the observer's position error on that target.
fn contact_errors(
    yaml: &str,
    name: &str,
) -> Result<std::collections::BTreeMap<(usize, i32, usize), f64>> {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let path = std::env::temp_dir().join(format!("ripple-{name}-{}.yaml", std::process::id()));
    std::fs::write(&path, yaml)?;
    let mut registry = PluginRegistry::with_builtins();
    registry.register_motion::<Still>("Still")?;
    let mission = Mission::load(&path, &root, &Params::new());
    std::fs::remove_file(&path)?;
    let mut simulation = Simulation::new(mission?.scenario, Arc::new(registry))?;
    let mut errors = std::collections::BTreeMap::new();
    let mut tick = 0;
    while simulation.step()?.is_some() {
        let entities = simulation.entities();
        let observer = entities.iter().find(|entity| entity.id() == 1).unwrap();
        for track in observer.tracks() {
            let id = track
                .identity
                .expect("NoisyContacts identifies its detections")
                .id;
            let target = entities.iter().find(|entity| entity.id() == id).unwrap();
            for axis in 0..3 {
                let error =
                    track.state.mean.position_world_m[axis] - target.truth().position_world_m[axis];
                errors.insert((tick, id, axis), error);
            }
        }
        tick += 1;
    }
    Ok(errors)
}

#[test]
fn an_observers_error_on_a_target_does_not_depend_on_what_else_it_sees() -> Result<()> {
    let mission = |extra_target: &str| {
        format!(
            "format_version: 1
name: keyed noise
run:
  end_s: 2
  dt_s: 0.1
  seed: 7
entities:
  observer:
    team: 1
    position_m: [0, 0, 0]
    sensors:
      NoisyContacts:
        position_stddev_m: [5, 5, 1]
    motion_model:
      Still:
  targets:
    team: 2
    count: 2
    position_m: [50, 0, 0]
    position_stddev_m: [10, 10, 0]
    motion_model:
      Still:
{extra_target}"
        )
    };
    let two = contact_errors(&mission(""), "keyed-two")?;
    // A third target, spawned last so the first three keep their IDs; with a
    // stream of draws, measuring it would shift every later error.
    let three = contact_errors(
        &mission(
            "  late_target:
    team: 2
    position_m: [-50, 0, 0]
    motion_model:
      Still:
",
        ),
        "keyed-three",
    )?;
    assert!(three.len() > two.len());
    let mut shared = 0;
    for (key, error) in &two {
        assert_eq!(three.get(key), Some(error), "{key:?}");
        assert!(*error != 0.0);
        shared += 1;
    }
    // 20 steps and the terminal frame, two targets, three axes.
    assert_eq!(shared, 21 * 2 * 3);
    Ok(())
}
