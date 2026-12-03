//! Public plugin contracts; fixtures are not a separate application.
#[path = "support/plugin_fixtures.rs"]
mod plugin_fixtures;

use anyhow::Result;
use plugin_fixtures::*;
use ripple_core::{Params, Simulation, Vec3};
use std::sync::Arc;

/// Overrides that replace whole plugin slots, such as
/// `entities.agents.motion_model:={MissingMotion: {}}`.
fn slots(changes: &[(&str, &str)]) -> Params {
    changes
        .iter()
        .map(|(path, value)| (path.to_string(), value.to_string()))
        .collect()
}

#[test]
fn all_user_plugin_types_work_without_engine_edits() -> Result<()> {
    let simulation = simulate(&Params::new())?;
    assert_eq!(simulation.entities().len(), 8);
    let reports = simulation.metric_reports();
    assert_eq!(reports.len(), 2);
    for (_, report) in reports {
        assert_eq!(report.teams[&1].values["samples"], 11.0);
        assert_eq!(report.teams[&1].values["entity_samples"], 88.0);
        assert_eq!(report.teams[&1].values["steps"], 10.0);
        assert_eq!(report.teams[&1].values["closed"], 1.0);
    }
    for entity in simulation.entities() {
        assert!((entity.truth().position_world_m.x - 1.0).abs() < 1e-12);
        assert_eq!(entity.truth().velocity_world_mps.x, 0.0);
        assert_eq!(entity.truth().position_world_m.z, 0.0);
    }
    Ok(())
}
#[test]
fn autonomy_uses_delivered_sensor_data_not_hidden_truth() -> Result<()> {
    let overrides = slots(&[("entities.agents.sensors.PositionSensor.bias_m", "1")]);
    let simulation = simulate(&overrides)?;
    // First autonomy update has no measurement. The sensor samples after motion;
    // only the next autonomy update can react to its biased position.
    assert!((simulation.entities()[0].truth().position_world_m.x - 0.2).abs() < 1e-12);
    Ok(())
}
#[test]
fn duplicate_registration_and_unknown_plugins_fail_before_execution() -> Result<()> {
    let mut registry = registry()?;
    assert!(
        registry
            .register_sensor::<sensor::PositionSensor>("PositionSensor")
            .is_err()
    );
    let overrides = slots(&[("entities.agents.motion_model", "{MissingMotion: {}}")]);
    assert!(Simulation::new(scenario(&overrides)?, Arc::new(registry)).is_err());
    Ok(())
}

struct FailingInteraction;
impl ripple_core::plugin::Interaction for FailingInteraction {
    type Config = ();
    fn new(_: &()) -> Self {
        Self
    }

    fn step(
        &mut self,
        context: &mut ripple_core::plugin::InteractionContext<'_>,
    ) -> Result<ripple_core::plugin::Update> {
        anyhow::ensure!(context.time.time_s < 0.0, "intentional interaction failure");
        Ok(ripple_core::plugin::Update::Applied)
    }
}
#[test]
fn world_plugin_failure_terminates_the_run_and_closes_other_plugins() -> Result<()> {
    let mut registry = registry()?;
    registry.register_interaction::<FailingInteraction>("FailingInteraction")?;
    let overrides = slots(&[("interactions", "{FailingInteraction: {}}")]);
    let mut simulation = Simulation::new(scenario(&overrides)?, Arc::new(registry))?;
    let error = simulation.step().unwrap_err();
    assert!(format!("{error:#}").contains("FailingInteraction"));
    assert_eq!(
        simulation.termination(),
        Some(ripple_core::TerminationReason::PluginFailure)
    );
    assert!(simulation.step()?.is_none());
    for (_, report) in simulation.metric_reports() {
        assert_eq!(report.teams[&1].values["closed"], 1.0);
    }
    Ok(())
}

/// The spawn-request fixture: a launcher that asks for two scouts.
fn spawn_requests(overrides: &[(&str, &str)]) -> Result<ripple_core::ScenarioConfig> {
    let core = std::path::PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let path = core.join("tests/fixtures/spawn_requests.yaml");
    Ok(ripple_core::Mission::load(&path, &core.join("../.."), &slots(overrides))?.scenario)
}

#[test]
fn a_requested_entity_is_built_next_tick_with_the_requested_values() -> Result<()> {
    let registry = Arc::new(registry()?);
    let mut simulation = Simulation::new(spawn_requests(&[])?, Arc::clone(&registry))?;
    let mut first_frame_entities = None;
    while let Some(frame) = simulation.step()? {
        first_frame_entities.get_or_insert(frame.entities.len());
    }
    // The first frame has the launcher alone; the scouts arrive at tick 1.
    assert_eq!(first_frame_entities, Some(1));
    let entities = simulation.entities();
    assert_eq!(entities.len(), 3);
    // Recipes are numbered after the entities: the launcher is 0.
    let scouts: Vec<_> = entities.iter().filter(|e| e.group_index() == 1).collect();
    assert_eq!(scouts.len(), 2);
    for scout in &scouts {
        assert!((scout.born_s() - 0.1).abs() < 1e-12, "{}", scout.born_s());
    }
    // The first scout starts at x = 10 and drives to the overlaid goal of
    // 12, not the group's 1; the second starts past it and stays.
    let x: Vec<f64> = scouts
        .iter()
        .map(|s| s.truth().position_world_m.x)
        .collect();
    assert!(x[0] > 11.0 && x[0] <= 12.0 + 1e-9, "{x:?}");
    assert!((x[1] - 20.0).abs() < 1e-12, "{x:?}");
    Ok(())
}

#[test]
fn a_recipe_position_is_kept_unless_a_request_provides_an_override() -> Result<()> {
    let recipe_position = Vec3::new(5.0, 6.0, 7.0);
    let mut config = spawn_requests(&[(
        "entities.launcher.autonomy.Launcher.starts_m",
        "[null, [0, 0, 0]]",
    )])?;
    config.recipes[0].position_m = recipe_position;
    let mut simulation = Simulation::new(config, Arc::new(registry()?))?;
    simulation.step()?;

    let frame = simulation.step()?.expect("the first frame with the scouts");
    let scout_positions: Vec<_> = frame
        .entities
        .iter()
        .filter(|entity| entity.group_index == 1)
        .map(|entity| entity.truth.position_world_m)
        .collect();
    assert_eq!(scout_positions, [recipe_position, Vec3::zeros()]);
    Ok(())
}
