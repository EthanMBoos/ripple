use std::path::PathBuf;
use std::sync::Arc;

use anyhow::Result;
use ripple_core::{Mission, Params, Simulation};

fn run(name: &str, update_at: f64) -> Result<Simulation> {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let overrides = Params::from([(
        "interactions.WaypointBroadcast.update_at_s".into(),
        update_at.to_string(),
    )]);
    let mission = Mission::load(&root.join("missions").join(name), &root, &overrides)?;
    let mut simulation = Simulation::new(
        mission.scenario,
        Arc::new(ripple_core::plugin::PluginRegistry::with_builtins()),
    )?;
    while simulation.step()?.is_some() {}
    Ok(simulation)
}

#[test]
fn shared_route_update_changes_both_aircraft_paths() -> Result<()> {
    let updated = run("waypoints-aircraft.yaml", 12.0)?;
    let original = run("waypoints-aircraft.yaml", 100.0)?;
    assert_eq!(updated.entities().len(), 2);
    for (updated, original) in updated.entities().iter().zip(original.entities()) {
        assert!(
            (updated.truth().position_world_m - original.truth().position_world_m).norm() > 100.0
        );
    }
    Ok(())
}
