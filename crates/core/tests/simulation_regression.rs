use std::path::PathBuf;
use std::sync::Arc;

use anyhow::Result;
use ripple_core::{EventKind, Mission, Params, Simulation, TraceSink};

#[derive(Debug, PartialEq, Eq)]
struct MissionOutput {
    frames: Vec<u8>,
    summary: String,
    events: String,
}

/// Collects trace bytes so a test can inspect them after the run.
struct Buffer<'a>(&'a mut Vec<u8>);
impl TraceSink for Buffer<'_> {
    fn record(&mut self, _kind: &str, _time_s: f64, value: serde_json::Value) -> Result<()> {
        serde_json::to_writer(&mut self.0, &value)?;
        self.0.push(b'\n');
        Ok(())
    }
}

fn run_mission(name: &str) -> Result<MissionOutput> {
    run_mission_with_trace(name, None)
}

fn run_mission_with_trace(name: &str, trace: Option<&mut Vec<u8>>) -> Result<MissionOutput> {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let mission = Mission::load(&root.join("missions").join(name), &root, &Params::new())?;
    let mut simulation = Simulation::new(
        mission.scenario,
        Arc::new(ripple_core::plugin::PluginRegistry::with_builtins()),
    )?;
    let mut trace = trace.map(Buffer);
    let mut frames = Vec::new();

    while let Some(frame) =
        simulation.step_with_trace(trace.as_mut().map(|sink| sink as &mut dyn TraceSink))?
    {
        serde_json::to_writer(&mut frames, &frame)?;
        frames.push(b'\n');
    }

    Ok(MissionOutput {
        frames,
        summary: format!("{:?}", simulation.metric_reports()),
        events: serde_json::to_string(simulation.events())?,
    })
}

#[test]
fn comparison_trace_does_not_change_mission_output() -> Result<()> {
    for mission in [
        "networks-local-global.yaml",
        "verification/aircraft-substeps-scheduled.yaml",
        "verification/noisy-contacts-bias.yaml",
        "verification/sphere-network-auction.yaml",
    ] {
        let mut trace = Vec::new();
        let traced = run_mission_with_trace(mission, Some(&mut trace))?;
        assert_eq!(run_mission(mission)?, traced, "{mission}");
        assert!(!trace.is_empty(), "{mission} wrote no trace");
    }
    Ok(())
}

#[test]
fn contacts_retain_their_mission_entity_block_id() -> Result<()> {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let mission = Mission::load(
        &root.join("missions/straight-no-gui.yaml"),
        &root,
        &Params::new(),
    )?;
    let mut simulation = Simulation::new(
        mission.scenario,
        Arc::new(ripple_core::plugin::PluginRegistry::with_builtins()),
    )?;
    let initial = simulation.step()?.expect("mission emits an initial frame");
    let block_ids: Vec<_> = initial
        .entities
        .iter()
        .map(|entity| (entity.id, entity.group_index))
        .collect();
    assert_eq!(block_ids, vec![(1, 0), (2, 1)]);
    Ok(())
}

fn scheduled_spawn_times(overrides: &Params) -> Result<Vec<f64>> {
    let core = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let mission = Mission::load(
        &core.join("tests/fixtures/fractional_spawns.yaml"),
        &core.join("../.."),
        overrides,
    )?;
    let mut simulation = Simulation::new(
        mission.scenario,
        Arc::new(ripple_core::plugin::PluginRegistry::with_builtins()),
    )?;
    while simulation.step()?.is_some() {}
    Ok(simulation
        .events()
        .iter()
        .filter(|event| event.kind == EventKind::EntityGenerated)
        .map(|event| event.time_s)
        .collect())
}

#[test]
fn scheduled_spawns_round_each_nominal_deadline_without_drift() -> Result<()> {
    // The fifth nominal deadline (1.625 s) is equally close to two ticks.
    assert_eq!(
        scheduled_spawn_times(&Params::new())?,
        [0.0, 0.5, 0.75, 1.25, 1.5, 2.0, 2.5, 2.75]
    );
    Ok(())
}

#[test]
fn scheduled_spawns_keep_every_batch_due_on_the_same_tick() -> Result<()> {
    let overrides = [
        ("entities.blue.count", "9"),
        ("entities.blue.spawn.rate_hz", "8"),
        ("entities.blue.spawn.batch_size", "2"),
    ]
    .map(|(path, value)| (path.to_owned(), value.to_owned()));
    // Two batches each at ticks 0 and 1, then one entity from the final batch.
    assert_eq!(
        scheduled_spawn_times(&Params::from(overrides))?,
        [0.0, 0.0, 0.0, 0.0, 0.25, 0.25, 0.25, 0.25, 0.5]
    );
    Ok(())
}
