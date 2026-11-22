//! The grid answers spatial queries exactly as the scan does, including the pair
//! order that decides which agent survives a chain of collisions.
use anyhow::Result;
use ripple_core::{
    EntityGroupConfig, EventKind, PluginConfig, RunConfig, ScenarioConfig, Simulation,
    SpatialLookup, Vec3, plugin::PluginRegistry,
};
use std::sync::Arc;

/// Three agents in a row, 3 m apart, with a 5 m collision range: the first and
/// second overlap, and so do the second and third. They are created in the
/// order 30, 10, 20, so entity order differs from id order. 400 more agents
/// spread over tens of kilometres make the population large enough that the
/// grid answers queries instead of falling back to the scan.
fn chain(spatial_lookup: SpatialLookup) -> Result<ScenarioConfig> {
    let agent = |id: i32, x_m: f64| -> Result<EntityGroupConfig> {
        Ok(EntityGroupConfig {
            label: format!("agent{id}"),
            team: 1,
            id: Some(id),
            position_m: Vec3::new(x_m, 0.0, 0.0),
            visual_model: "sphere".into(),
            autonomy: vec![
                PluginConfig::new("ConstantVelocity")
                    .with_params(serde_json::json!({"velocity_mps": [0.0, 0.0, 0.0]}))?,
            ],
            motion_model: PluginConfig::new("SingleIntegrator"),
            ..EntityGroupConfig::default()
        })
    };
    Ok(ScenarioConfig {
        run: RunConfig {
            end_s: 1.0,
            ..RunConfig::default()
        },
        spatial_lookup,
        interactions: vec![
            PluginConfig::new("SimpleCollision")
                .with_params(serde_json::json!({"collision_range_m": 5.0}))?,
        ],
        entities: vec![
            agent(30, 0.0)?,
            agent(10, 3.0)?,
            agent(20, 6.0)?,
            EntityGroupConfig {
                label: "far".into(),
                id: None,
                count: 400,
                position_m: Vec3::new(50_000.0, 0.0, 0.0),
                position_stddev_m: Vec3::new(1e4, 1e4, 0.0),
                ..agent(1, 0.0)?
            },
        ],
        ..ScenarioConfig::default()
    })
}

fn collisions(spatial_lookup: SpatialLookup) -> Result<Vec<Vec<i32>>> {
    let mut simulation = Simulation::new(
        chain(spatial_lookup)?,
        Arc::new(PluginRegistry::with_builtins()),
    )?;
    while simulation.step()?.is_some() {}
    Ok(simulation
        .events()
        .iter()
        .filter(|event| event.kind == EventKind::TeamCollision)
        .map(|event| event.entity_ids.clone())
        .collect())
}

#[test]
fn the_first_pair_in_entity_order_collides_and_the_third_agent_survives() -> Result<()> {
    // Entity order visits 30-10 before 10-20; id order would visit 10-20 first.
    assert_eq!(collisions(SpatialLookup::Scan)?, vec![vec![30, 10]]);
    // 5 and 50 m cells use the grid; 1 m cells need too many columns, so scan.
    for cell_width_m in [1.0, 5.0, 50.0] {
        assert_eq!(
            collisions(SpatialLookup::Grid { cell_width_m })?,
            vec![vec![30, 10]],
            "grid {cell_width_m} m"
        );
    }
    Ok(())
}
