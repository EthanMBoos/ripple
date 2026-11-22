//! Publish an axis-aligned mission boundary; autonomies decide how to respond.
//! Derived from SCRIMMAGE: interaction/Boundary. Publishes once in the interaction phase.
//! Geometry is ordinary Rust data, independent of rendering and physical
//! collision; the plugin draws its box in the viewer through `drawings`.

use anyhow::{Result, ensure};
use serde::{Deserialize, Serialize};

use crate::Vec3;
use crate::plugin::{Drawing, Interaction, InteractionContext, PluginParams, Update};

pub const BOUNDARY_TOPIC: &str = "Boundary";

#[derive(Clone, Copy, Debug, Serialize)]
pub struct BoundaryRegion {
    pub center_world_m: Vec3,
    pub lengths_m: Vec3,
}

impl BoundaryRegion {
    /// Faces are outside (strict comparisons).
    pub fn contains(&self, position_world_m: Vec3) -> bool {
        let offset_m = position_world_m - self.center_world_m;
        for axis in 0..3 {
            if offset_m[axis].abs() >= self.lengths_m[axis] / 2.0 {
                return false;
            }
        }
        true
    }
}

/// Mission parameters; `Default` supplies any key the mission leaves out.
#[derive(Deserialize)]
#[serde(default, deny_unknown_fields)]
pub struct BoundaryConfig {
    center_m: [f64; 3],
    lengths_m: [f64; 3],
    network: String,
}

impl Default for BoundaryConfig {
    fn default() -> Self {
        Self {
            center_m: [0.0; 3],
            lengths_m: [10.0; 3],
            network: "GlobalNetwork".into(),
        }
    }
}

pub struct Boundary {
    region: BoundaryRegion,
    network: String,
    published: bool,
}

impl Interaction for Boundary {
    type Config = BoundaryConfig;

    fn configure(params: &PluginParams) -> Result<BoundaryConfig> {
        let config: BoundaryConfig = params.parse()?;
        ensure!(
            config.lengths_m.iter().all(|length| *length > 0.0),
            "Boundary lengths must be positive"
        );
        Ok(config)
    }

    fn new(config: &BoundaryConfig) -> Self {
        Self {
            region: BoundaryRegion {
                center_world_m: Vec3::from(config.center_m),
                lengths_m: Vec3::from(config.lengths_m),
            },
            network: config.network.clone(),
            published: false,
        }
    }

    fn step(&mut self, context: &mut InteractionContext) -> Result<Update> {
        // Published once: entities spawned later never receive the boundary.
        if !self.published {
            context
                .messages
                .publish(&self.network, BOUNDARY_TOPIC, self.region)?;
            self.published = true;
        }
        Ok(Update::Applied)
    }

    fn fixed_drawings(&self) -> Vec<Drawing> {
        vec![Drawing::Box {
            center_world_m: self.region.center_world_m,
            lengths_m: self.region.lengths_m,
            label: "Boundary".into(),
            color: [170, 170, 120],
        }]
    }
}
