use std::path::PathBuf;
use std::sync::Arc;

use anyhow::Result;
use ripple_core::{Mission, Params, Simulation};

fn simulation(altitude_bias: f64, sensor_rate: f64) -> Result<Simulation> {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let mut overrides = Params::new();
    for group in ["blue", "red"] {
        let sensor = format!("entities.{group}.sensors.NoisyState");
        for (field, value) in [
            ("position_stddev_m", "[0, 0, 0]".to_string()),
            ("velocity_stddev_mps", "[0, 0, 0]".to_string()),
            ("position_bias_m", format!("[0, 0, {altitude_bias}]")),
            ("loop_rate_hz", sensor_rate.to_string()),
        ] {
            overrides.insert(format!("{sensor}.{field}"), value);
        }
    }
    let mission = Mission::load(&root.join("missions/noisy-state.yaml"), &root, &overrides)?;
    Simulation::new(
        mission.scenario,
        Arc::new(ripple_core::plugin::PluginRegistry::with_builtins()),
    )
}

#[test]
fn a_bias_from_the_first_reading_moves_belief_and_not_truth() -> Result<()> {
    let mut ideal = simulation(0.0, 10.0)?;
    let mut biased = simulation(5.0, 10.0)?;
    // The first decision already sees the bias, and Straight holds the altitude
    // it believes it started at, so the biased aircraft flies exactly as the
    // ideal one while believing it is 5 m higher.
    for _ in 0..20 {
        ideal.step()?;
        biased.step()?;
        for (ideal, biased) in ideal.entities().iter().zip(biased.entities()) {
            assert_eq!(
                ideal.truth().position_world_m,
                biased.truth().position_world_m
            );
            assert_eq!(
                biased.belief().mean.position_world_m.z - biased.truth().position_world_m.z,
                5.0
            );
        }
    }
    Ok(())
}

#[test]
fn slower_sensor_holds_owned_belief_while_truth_keeps_moving() -> Result<()> {
    let mut simulation = simulation(5.0, 1.0)?;
    simulation.step()?;
    let belief = simulation.entities()[0].belief().mean.position_world_m;
    let truth = simulation.entities()[0].truth().position_world_m;
    simulation.step()?;
    assert_eq!(
        simulation.entities()[0].belief().mean.position_world_m,
        belief
    );
    assert_ne!(simulation.entities()[0].truth().position_world_m, truth);
    Ok(())
}
