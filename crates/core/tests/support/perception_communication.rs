//! Consumers for the built-in contact sensor and auction; all use public plugin APIs.
use std::path::PathBuf;
use std::sync::Arc;

use anyhow::Result;
use ripple_core::plugin::autonomy::{
    AuctionBid, AuctionResult, AuctionStart, BID_AUCTION_TOPIC, RESULT_AUCTION_TOPIC,
    START_AUCTION_TOPIC,
};
use ripple_core::plugin::{
    AgentContext, Autonomy, DetectionList, Frame, Interaction, InteractionContext, PluginIo,
    PluginRegistry, Port, Ports, Sensor, SensorContext, Unit, Update,
};
use ripple_core::{Mission, Params, Simulation};
use serde::Deserialize;

#[derive(Default, Deserialize)]
#[serde(default, deny_unknown_fields)]
struct ContactFollowerConfig {
    follow: bool,
}

struct ContactFollower {
    follow: bool,
}

/// Moves east at the believed x position of the first contact it knows
/// (tracking's belief, from NoisyContacts). It drives `follow_speed`, read by
/// EastwardMotion: AuctionAssign already writes the velocity ports, and one
/// plugin writes each port.
impl Autonomy for ContactFollower {
    type Config = ContactFollowerConfig;
    fn new(config: &ContactFollowerConfig) -> Self {
        Self {
            follow: config.follow,
        }
    }
    fn ports(_: &ContactFollowerConfig) -> Ports {
        Ports::default().output(Port::new(
            "follow_speed",
            Unit::MetersPerSecond,
            Frame::World,
        ))
    }

    fn step(&mut self, context: &mut AgentContext, io: &mut PluginIo) -> Result<()> {
        let mut velocity_mps = 0.0;
        if self.follow
            && context.entity.id == 1
            && let Some(track) = context.tracks.iter().next()
        {
            velocity_mps = track.state.mean.position_world_m.x;
        }
        io.write("follow_speed", velocity_mps)?;
        Ok(())
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
struct AuctionTrace {
    starts: Vec<(f64, AuctionStart)>,
    bids: Vec<(f64, AuctionBid)>,
    results: Vec<(f64, AuctionResult)>,
}

/// What the observer has received so far, as its reading.
struct ObserverReading {
    trace: AuctionTrace,
}

/// Records what this entity received, so tests can inspect it after each step.
/// Messages arrive one tick after publication, like any other consumer.
struct Observer {
    trace: AuctionTrace,
}

impl Sensor for Observer {
    type Config = ();
    type Reading = ObserverReading;
    fn new(_: &()) -> Self {
        Self {
            trace: AuctionTrace::default(),
        }
    }

    fn initialize(&mut self, context: &mut SensorContext) -> Result<()> {
        context
            .messages
            .subscribe::<AuctionStart>("SphereNetwork", START_AUCTION_TOPIC)?;
        context
            .messages
            .subscribe::<AuctionBid>("SphereNetwork", BID_AUCTION_TOPIC)?;
        context
            .messages
            .subscribe::<AuctionResult>("SphereNetwork", RESULT_AUCTION_TOPIC)
    }
    fn step(&mut self, context: &mut SensorContext) -> Result<()> {
        for message in context
            .messages
            .receive::<AuctionStart>("SphereNetwork", START_AUCTION_TOPIC)?
        {
            self.trace.starts.push((message.sent_at_s, *message.value));
        }
        for message in context
            .messages
            .receive::<AuctionBid>("SphereNetwork", BID_AUCTION_TOPIC)?
        {
            self.trace.bids.push((message.sent_at_s, *message.value));
        }
        for message in context
            .messages
            .receive::<AuctionResult>("SphereNetwork", RESULT_AUCTION_TOPIC)?
        {
            self.trace.results.push((message.sent_at_s, *message.value));
        }
        context.publish_reading(ObserverReading {
            trace: self.trace.clone(),
        })?;
        Ok(())
    }
}

#[derive(Deserialize)]
#[serde(default, deny_unknown_fields)]
struct RemoveContactsConfig {
    remove_at_s: f64,
}
impl Default for RemoveContactsConfig {
    fn default() -> Self {
        Self { remove_at_s: 100.0 }
    }
}

struct RemoveContacts {
    at_s: f64,
}
impl Interaction for RemoveContacts {
    type Config = RemoveContactsConfig;
    fn new(config: &RemoveContactsConfig) -> Self {
        Self {
            at_s: config.remove_at_s,
        }
    }

    fn step(&mut self, context: &mut InteractionContext) -> Result<Update> {
        if context.time.time_s >= self.at_s {
            for entity in context.entities.iter_mut() {
                if entity.id() != 1 {
                    entity.set_health(0);
                }
            }
        }
        Ok(Update::Applied)
    }
}

/// One override per agent for a field all three share, such as
/// `autonomy.AuctionAssign.auction_duration_s`.
fn every_agent(field: &str, value: &str) -> Vec<(String, String)> {
    ["first", "second", "third"]
        .map(|agent| (format!("entities.{agent}.{field}"), value.to_owned()))
        .to_vec()
}

fn simulation(overrides: &Params) -> Result<Simulation> {
    let root = PathBuf::from(env!("CARGO_MANIFEST_DIR")).join("../..");
    let mut registry = PluginRegistry::with_builtins();
    registry.register_autonomy::<ContactFollower>("ContactFollower")?;
    registry.register_motion::<super::motion::EastwardMotion>("EastwardMotion")?;
    registry.register_sensor::<Observer>("Observer")?;
    registry.register_interaction::<RemoveContacts>("RemoveContacts")?;
    let path = root.join("crates/core/tests/fixtures/perception_communication.yaml");
    let scenario = Mission::load(&path, &root, overrides)?.scenario;
    Simulation::new(scenario, Arc::new(registry))
}

/// The newest NoisyContacts reading this entity has, if any yet.
fn contacts(simulation: &Simulation, entity_index: usize) -> Option<&DetectionList> {
    simulation.entities()[entity_index]
        .readings()
        .get::<DetectionList>("NoisyContacts:0")
        .unwrap()
        .map(|reading| &reading.value)
}

fn observed(simulation: &Simulation, entity_index: usize) -> &ObserverReading {
    &simulation.entities()[entity_index]
        .readings()
        .get::<ObserverReading>("Observer:0")
        .unwrap()
        .unwrap()
        .value
}

fn trace(simulation: &Simulation, entity_index: usize) -> &AuctionTrace {
    &observed(simulation, entity_index).trace
}

#[test]
fn auction_selects_highest_received_bid_and_excludes_out_of_range_agent() -> Result<()> {
    let mut simulation = simulation(&Params::new())?;
    while simulation.step()?.is_some() {}
    let first = trace(&simulation, 0);
    assert_eq!(first.starts, vec![(0.0, AuctionStart { auctioneer_id: 1 })]);
    assert_eq!(first.bids.len(), 2);
    assert_eq!(
        first
            .bids
            .iter()
            .map(|(_, bid)| bid.bidder_id)
            .collect::<Vec<_>>(),
        vec![1, 2]
    );
    assert!(
        first
            .bids
            .iter()
            .all(|(time, bid)| *time == 0.25 && (0.0..10.0).contains(&bid.bid))
    );
    assert_ne!(first.bids[0].1.bid, first.bids[1].1.bid);
    let best = first
        .bids
        .iter()
        .map(|(_, bid)| *bid)
        .max_by(|a, b| a.bid.total_cmp(&b.bid));
    assert_eq!(first.results, vec![(0.75, AuctionResult { winner: best })]);
    assert_eq!(trace(&simulation, 1), first);
    assert_eq!(trace(&simulation, 2), &AuctionTrace::default());
    Ok(())
}

fn observation_history(seed: u32, probability: f64) -> Result<String> {
    let mut simulation = simulation(
        &every_agent("sensors.NoisyContacts.position_stddev_m", "[0.5, 0, 0]")
            .into_iter()
            .chain([
                ("run.seed".into(), seed.to_string()),
                (
                    "networks.SphereNetwork.transmit_probability".into(),
                    probability.to_string(),
                ),
            ])
            .collect(),
    )?;
    let mut history = String::new();
    while simulation.step()?.is_some() {
        for index in 0..simulation.entities().len() {
            history.push_str(&format!(
                "{:?} {:?}\n",
                contacts(&simulation, index),
                trace(&simulation, index)
            ));
        }
    }
    Ok(history)
}

#[test]
fn observations_depend_on_the_seed_and_the_delivery_probability() -> Result<()> {
    for seed in [12345, 42] {
        assert_ne!(
            observation_history(seed, 0.65)?,
            observation_history(seed, 1.0)?
        );
    }
    assert_ne!(
        observation_history(12345, 0.65)?,
        observation_history(42, 0.65)?
    );
    Ok(())
}
