//! The estimation contract: decisions see belief only, the perfect default makes
//! belief equal truth at the next decision, and estimators never touch truth.

use std::collections::BTreeMap;
use std::sync::Arc;
use std::sync::Mutex;

use anyhow::Result;
use ripple_core::plugin::*;
use ripple_core::{
    EntityGroupConfig, GaussianState, PluginConfig, RunConfig, ScenarioConfig, Simulation,
    SimulationFrame, Spawn, Vec3,
};
use serde::Deserialize;
use serde_json::json;

/// What one decision plugin saw: own belief and known tracks, by entity ID.
#[derive(Clone, Debug)]
struct Seen {
    time_s: f64,
    entity_id: i32,
    own: String,
    tracks: BTreeMap<i32, String>,
}

// Test plugins can't hand data back through the engine, so they log here, one
// list per `log` name (tests run in parallel).
static SEEN: Mutex<BTreeMap<String, Vec<Seen>>> = Mutex::new(BTreeMap::new());

fn state(state: &GaussianState) -> String {
    format!("{state:?}")
}

#[derive(Default, Deserialize)]
#[serde(default, deny_unknown_fields)]
struct LogConfig {
    log: String,
}

/// Logs what autonomy sees at initialization and each step; writes nothing.
struct Witness {
    log: String,
}
impl Witness {
    fn record(&self, context: &AgentContext) {
        let seen = Seen {
            time_s: context.time.time_s,
            entity_id: context.entity.id,
            own: state(context.state),
            tracks: context
                .tracks
                .iter()
                .map(|track| (track.identity.unwrap().id, state(&track.state)))
                .collect(),
        };
        SEEN.lock()
            .unwrap()
            .entry(self.log.clone())
            .or_default()
            .push(seen);
    }
}
impl Autonomy for Witness {
    type Config = LogConfig;
    fn new(config: &LogConfig) -> Self {
        Self {
            log: config.log.clone(),
        }
    }

    fn initialize(&mut self, context: &mut AgentContext) -> Result<()> {
        self.record(context);
        Ok(())
    }
    fn step(&mut self, context: &mut AgentContext, _: &mut PluginIo) -> Result<()> {
        self.record(context);
        Ok(())
    }
}

fn registry() -> Result<PluginRegistry> {
    let mut registry = PluginRegistry::with_builtins();
    registry.register_autonomy::<Witness>("Witness")?;
    Ok(registry)
}

fn mover(
    label: &str,
    team: i32,
    position_m: Vec3,
    velocity: [f64; 3],
    log: &str,
) -> Result<EntityGroupConfig> {
    Ok(EntityGroupConfig {
        label: label.into(),
        team,
        position_m,
        autonomy: vec![
            PluginConfig::new("ConstantVelocity")
                .with_params(json!({ "velocity_mps": velocity }))?,
            PluginConfig::new("Witness").with_params(json!({ "log": log }))?,
        ],
        motion_model: PluginConfig::new("SingleIntegrator"),
        ..EntityGroupConfig::default()
    })
}

/// Two entities collide and are removed at about 0.5 s, one stands still, and
/// one spawns at 1 s.
fn population(log: &str) -> Result<ScenarioConfig> {
    let mut late = mover("late", 4, Vec3::new(0.0, 200.0, 0.0), [0.0, 0.0, 0.0], log)?;
    late.spawn = Some(Spawn {
        rate_hz: 1.0,
        batch_size: 1,
        start_s: 1.0,
        time_stddev_s: 0.0,
    });
    Ok(ScenarioConfig {
        run: RunConfig {
            end_s: 2.0,
            seed: 7,
            ..RunConfig::default()
        },
        interactions: vec![PluginConfig::new("SimpleCollision")],
        networks: vec![PluginConfig::new("GlobalNetwork")],
        entities: vec![
            mover("east", 1, Vec3::new(0.0, 0.0, 0.0), [10.0, 0.0, 0.0], log)?,
            mover("west", 2, Vec3::new(10.0, 0.0, 0.0), [-10.0, 0.0, 0.0], log)?,
            mover("still", 3, Vec3::new(0.0, 100.0, 0.0), [0.0, 0.0, 0.0], log)?,
            late,
        ],
        ..ScenarioConfig::default()
    })
}

fn run(scenario: ScenarioConfig) -> Result<(Vec<SimulationFrame>, Simulation)> {
    let registry = registry()?;
    let mut simulation = Simulation::new(scenario, Arc::new(registry))?;
    let mut frames = Vec::new();
    while let Some(frame) = simulation.step()? {
        frames.push(frame);
    }
    Ok((frames, simulation))
}

fn seen(log: &str) -> Vec<Seen> {
    SEEN.lock().unwrap().remove(log).unwrap_or_default()
}

#[test]
fn perfect_belief_equals_truth_at_every_decision_through_collisions_and_spawns() -> Result<()> {
    let (frames, simulation) = run(population("perfect")?)?;
    let seen = seen("perfect");
    assert!(
        simulation
            .events()
            .iter()
            .any(|event| event.kind == ripple_core::EventKind::NonTeamCollision),
        "the scenario must include a collision"
    );

    // Initialization: every entity already knows the whole initial population.
    let initial: Vec<_> = seen.iter().filter(|seen| seen.time_s < 0.0).collect();
    assert_eq!(initial.len(), 3);
    for entry in &initial {
        assert_eq!(entry.tracks.len(), 2, "{entry:?}");
    }

    // Each step's frame is the state its decisions ran on.
    let mut checked = 0;
    for frame in &frames {
        let time_s = frame.time_s;
        let existed_before: Vec<_> = seen
            .iter()
            .filter(|entry| entry.time_s < time_s - 1e-9)
            .map(|entry| entry.entity_id)
            .collect();
        for entry in seen.iter().filter(|entry| entry.time_s == frame.time_s) {
            let truth = |id: i32| {
                frame
                    .entities
                    .iter()
                    .find(|entity| entity.id == id)
                    .map(|entity| state(&GaussianState::perfect(entity.truth)))
            };
            assert_eq!(Some(entry.own.clone()), truth(entry.entity_id), "{entry:?}");
            // Known tracks: everyone in the frame except itself and anyone
            // spawned this tick, which nobody has measured yet, each the
            // perfect measurement.
            let expected: BTreeMap<_, _> = frame
                .entities
                .iter()
                .filter(|entity| {
                    entity.id != entry.entity_id && existed_before.contains(&entity.id)
                })
                .map(|entity| (entity.id, state(&GaussianState::perfect(entity.truth))))
                .collect();
            assert_eq!(entry.tracks, expected, "{entry:?}");
            checked += 1;
        }
    }
    assert!(checked > 40, "checked {checked} decisions");
    Ok(())
}

fn noisy_state(instance: &str, altitude_bias_m: f64) -> Result<PluginConfig> {
    let mut config = PluginConfig::new("NoisyState").with_params(json!({
        "position_bias_m": [0, 0, altitude_bias_m],
    }))?;
    config.instance = Some(instance.into());
    Ok(config)
}

#[test]
fn a_named_input_selects_its_sensor_and_ambiguity_is_an_error() -> Result<()> {
    let scenario = |localization: PluginConfig| -> Result<ScenarioConfig> {
        let mut entity = mover(
            "one",
            1,
            Vec3::new(0.0, 0.0, 50.0),
            [1.0, 0.0, 0.0],
            "unused",
        )?;
        entity.sensors = vec![noisy_state("coarse", 5.0)?, noisy_state("fine", 0.0)?];
        entity.localization = localization;
        Ok(ScenarioConfig {
            run: RunConfig {
                end_s: 0.5,
                ..RunConfig::default()
            },
            // NoisyState also publishes on LocalNetwork.
            networks: vec![PluginConfig::new("LocalNetwork")],
            entities: vec![entity],
            ..ScenarioConfig::default()
        })
    };
    let registry = registry()?;
    let error = Simulation::new(
        scenario(PluginConfig::new("PassThrough"))?,
        Arc::new(registry),
    )
    .err()
    .expect("two state sensors and no input named");
    assert!(format!("{error:#}").contains("coarse, fine"), "{error:#}");
    for (sensor, bias_m) in [("coarse", 5.0), ("fine", 0.0)] {
        let (_, simulation) = run(scenario(
            PluginConfig::new("PassThrough").input("state", sensor),
        )?)?;
        let entity = &simulation.entities()[0];
        let error_m = entity.belief().mean.position_world_m.z - entity.truth().position_world_m.z;
        assert_eq!(error_m, bias_m, "{sensor}");
    }
    Ok(())
}

#[test]
fn trackers_are_per_entity_and_leave_truth_alone() -> Result<()> {
    // Team 1 tracks from a biased contact sensor; team 2 keeps perfect tracking.
    let mut biased = mover(
        "biased",
        1,
        Vec3::new(0.0, 0.0, 0.0),
        [0.0, 0.0, 0.0],
        "unused",
    )?;
    biased.sensors = vec![PluginConfig::new("NoisyContacts").with_params(json!({
        "position_bias_m": [3, 0, 0],
    }))?];
    let perfect = mover(
        "perfect",
        2,
        Vec3::new(50.0, 0.0, 0.0),
        [1.0, 0.0, 0.0],
        "unused",
    )?;
    let scenario = ScenarioConfig {
        run: RunConfig {
            end_s: 0.5,
            ..RunConfig::default()
        },
        networks: vec![PluginConfig::new("LocalNetwork")],
        entities: vec![biased, perfect],
        ..ScenarioConfig::default()
    };
    let (frames, simulation) = run(scenario)?;
    let [biased, perfect] = simulation.entities() else {
        panic!("two entities");
    };
    let own = |entity: &ripple_core::Entity, id: i32| {
        entity
            .tracks()
            .iter()
            .find(|track| track.identity.is_some_and(|identity| identity.id == id))
            .map(|track| track.state.mean.position_world_m)
            .expect("track known")
    };
    // The biased entity's belief about the other is 3 m off; the other's is exact.
    let offset = own(biased, perfect.id()) - perfect.truth().position_world_m;
    assert_eq!(offset, Vec3::new(3.0, 0.0, 0.0));
    assert_eq!(own(perfect, biased.id()), biased.truth().position_world_m);
    // Nothing the tracker believes changes where anything actually is.
    let last = frames.last().expect("frames");
    assert_eq!(last.entities[0].truth.position_world_m, Vec3::zeros());
    Ok(())
}
