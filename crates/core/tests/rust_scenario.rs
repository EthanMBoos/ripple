use anyhow::Result;
use ripple_core::{
    EntityGroupConfig, Mission, Params, PluginConfig, RunConfig, ScenarioConfig, Simulation, Spawn,
    Vec3, plugin::PluginRegistry,
};
use serde::Serialize;
use std::path::PathBuf;
use std::sync::Arc;

#[derive(Serialize)]
struct WaypointParams {
    waypoints_m: Vec<[f64; 3]>,
    speed_mps: f64,
}

fn scenario() -> Result<ScenarioConfig> {
    Ok(ScenarioConfig {
        run: RunConfig {
            end_s: 1.2,
            seed: 17,
            ..RunConfig::default()
        },
        metrics: vec![PluginConfig::new("SimpleCollisionMetrics")],
        entities: vec![EntityGroupConfig {
            label: "scouts".into(),
            team: 1,
            count: 3,
            position_m: Vec3::new(0.0, 0.0, 20.0),
            position_stddev_m: Vec3::new(2.0, 2.0, 0.0),
            heading_deg: 90.0,
            heading_stddev_deg: 3.0,
            spawn: Some(Spawn {
                rate_hz: 2.0,
                batch_size: 1,
                start_s: 0.0,
                time_stddev_s: 0.01,
            }),
            autonomy: vec![
                PluginConfig::new("WaypointFollower").with_params(WaypointParams {
                    waypoints_m: vec![[100.0, 0.0, 20.0]],
                    speed_mps: 5.0,
                })?,
            ],
            motion_model: PluginConfig::new("SingleIntegrator"),
            ..EntityGroupConfig::default()
        }],
        ..ScenarioConfig::default()
    })
}

#[derive(Debug, PartialEq)]
struct Outputs {
    frames: Vec<u8>,
    events: Vec<u8>,
    summary: String,
}

fn outputs(config: ScenarioConfig) -> Result<Outputs> {
    let mut simulation = Simulation::new(config, Arc::new(PluginRegistry::with_builtins()))?;
    let mut frames = Vec::new();
    while let Some(frame) = simulation.step()? {
        serde_json::to_writer(&mut frames, &frame)?;
        frames.push(b'\n');
    }
    assert_eq!(simulation.entities().len(), 3);
    // Each spawned entity receives independent motion state and a different birth time.
    let agents = simulation.entities();
    assert!(agents[0].born_s() < agents[1].born_s());
    assert!(agents[1].born_s() < agents[2].born_s());
    Ok(Outputs {
        frames,
        events: serde_json::to_vec(simulation.events())?,
        summary: format!("{:?}", simulation.metric_reports()),
    })
}

#[test]
fn rust_and_yaml_setups_match_with_scheduled_spawns() -> Result<()> {
    let core = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let yaml = Mission::load(
        &core.join("tests/fixtures/rust_scenario.yaml"),
        &core.join("../.."),
        &Params::new(),
    )?;
    // The same setup, field for field; only the YAML file names its groups,
    // and YAML may write 5 where Rust has 5.0.
    fn numbers_as_floats(value: &mut serde_json::Value) {
        match value {
            serde_json::Value::Number(number) => {
                *value = serde_json::json!(number.as_f64());
            }
            serde_json::Value::Array(items) => items.iter_mut().for_each(numbers_as_floats),
            serde_json::Value::Object(fields) => fields.values_mut().for_each(numbers_as_floats),
            _ => {}
        }
    }
    let setup = |config: &ScenarioConfig| -> Result<serde_json::Value> {
        let mut value = serde_json::to_value(config)?;
        for group in value["entities"].as_array_mut().into_iter().flatten() {
            group["label"] = serde_json::Value::Null;
        }
        numbers_as_floats(&mut value);
        Ok(value)
    };
    assert_eq!(setup(&scenario()?)?, setup(&yaml.scenario)?);
    assert_eq!(outputs(yaml.scenario)?, outputs(scenario()?)?);
    Ok(())
}

#[test]
fn thousands_of_agents_spawned_together_reach_metrics() -> Result<()> {
    // Every entity publishes EntityGenerated in the first tick. This used to
    // overflow the engine publisher and metrics subscriber queues at 1,500.
    let config = ScenarioConfig {
        run: RunConfig {
            end_s: 0.2,
            ..RunConfig::default()
        },
        networks: vec![
            PluginConfig::new("GlobalNetwork"),
            PluginConfig::new("LocalNetwork"),
        ],
        metrics: vec![PluginConfig::new("SimpleCollisionMetrics")],
        entities: vec![EntityGroupConfig {
            label: "crowd".into(),
            team: 1,
            count: 5000,
            position_m: Vec3::new(0.0, 0.0, 100.0),
            autonomy: vec![PluginConfig::new("Straight")],
            controller: vec![PluginConfig::new("SimpleAircraftControllerPID")],
            motion_model: PluginConfig::new("SimpleAircraft"),
            ..EntityGroupConfig::default()
        }],
        ..ScenarioConfig::default()
    };
    let mut simulation = Simulation::new(config, Arc::new(PluginRegistry::with_builtins()))?;
    while simulation.step()?.is_some() {}
    let team = &simulation.metric_reports()[0].1.teams[&1];
    assert_eq!(team.score, 0.0);
    assert_eq!(team.values["entity_count"], 5000.0);
    Ok(())
}
