//! The region mission end to end: a day is delivered, the replanner
//! answers a surge with repositions, the help manager lends a hub within
//! reach, and a fake model client gives orders and replays offline from
//! the saved replies.

use std::collections::BTreeMap;
use std::path::PathBuf;
use std::sync::Arc;

use anyhow::Result;
use ripple_core::plugin::PluginRegistry;
use ripple_core::{Mission, Params, Simulation, Vec3};

const D: &str = "entities.region.autonomy.Dispatcher";

/// Runs a region mission with `changes` applied and returns the DeliveryScore
/// values and every entity's final true position.
fn run(mission: &str, changes: &[(String, String)]) -> Result<(BTreeMap<String, f64>, Vec<Vec3>)> {
    let crate_dir = PathBuf::from(env!("CARGO_MANIFEST_DIR"));
    let path = crate_dir.join("missions").join(mission);
    let params: Params = changes.iter().cloned().collect();
    let mission = Mission::load(&path, &crate_dir.join("../.."), &params)?;
    let mut registry = PluginRegistry::with_builtins();
    delivery::register(&mut registry)?;
    let mut simulation = Simulation::new(mission.scenario, Arc::new(registry))?;
    while simulation.step()?.is_some() {}
    let reports = simulation.metric_reports();
    let (_, report) = reports
        .iter()
        .find(|(name, _)| name.contains("DeliveryScore"))
        .expect("the DeliveryScore report");
    let values = report.teams[&1].values.clone();
    let positions = simulation
        .entities()
        .iter()
        .map(|entity| entity.truth().position_world_m)
        .collect();
    Ok((values, positions))
}

/// A short day with no random events: requests stop at `day_min` and the
/// run ends 30 minutes later.
fn short_day(day_min: u32) -> Vec<(String, String)> {
    let changes = vec![("run.end_s".to_string(), format!("{}", (day_min + 30) * 60))];
    let changes = with(changes, "requests.until_s", &format!("{}", day_min * 60));
    with(
        changes,
        "events.per_hub_per_day",
        "{surge: 0, shortage: 0, closure: 0, outage: 0, weather: 0, \
         priority: 0, rooftop_closed: 0, corridor: 0}",
    )
}

/// `changes` plus one Dispatcher setting.
fn with(mut changes: Vec<(String, String)>, key: &str, value: &str) -> Vec<(String, String)> {
    changes.push((format!("{D}.{key}"), value.to_string()));
    changes
}

/// `changes` on a region of `count` hubs.
fn hubs(changes: Vec<(String, String)>, count: u32) -> Vec<(String, String)> {
    with(changes, "region.hubs", &count.to_string())
}

#[test]
fn a_one_hub_day_is_delivered() -> Result<()> {
    let changes = hubs(short_day(60), 1);
    let (one, positions) = run("region.yaml", &changes)?;
    // The region entity and the fleet the dispatcher asked for: 3 + 2.
    assert_eq!(positions.len(), 6);
    assert!(one["requests"] >= 4.0, "{one:?}");
    assert_eq!(one["on_time"], one["requests"], "{one:?}");
    assert_eq!(one["undelivered"], 0.0);
    assert_eq!(one["vehicles_lost"], 0.0);
    Ok(())
}

#[test]
fn a_flight_dispatched_before_a_closure_does_not_earn_credit_inside_it() -> Result<()> {
    let changes = hubs(vec![("run.end_s".to_owned(), "900".to_owned())], 1);
    let changes = with(changes, "requests.until_s", "30");
    let changes = with(changes, "requests.per_hub_per_hour", "120");
    // The day's only request opens before 30 s. Its flight is in the air
    // when a closure covering the whole region starts at 60 s.
    let changes = with(
        changes,
        "events.scripted",
        "[{kind: closure, at_min: 1, until_min: 15, \
         area: {circle: {center_km: [0, 0], radius_km: 100}}}]",
    );
    let (values, _) = run("region.yaml", &changes)?;
    assert_eq!(values["requests"], 1.0);
    assert_eq!(values["flights"], 1.0);
    assert_eq!(values["on_time"], 0.0);
    assert_eq!(values["delivered_in_breach"], 1.0);
    Ok(())
}

#[test]
fn a_closure_on_the_return_leg_voids_the_delivery() -> Result<()> {
    let changes = hubs(Vec::new(), 1);
    let changes = with(changes, "requests.until_s", "30");
    let changes = with(changes, "requests.per_hub_per_hour", "120");
    let changes = with(
        changes,
        "events.scripted",
        "[{kind: closure, at_min: 13, until_min: 20, \
         area: {circle: {center_km: [0, 0], radius_km: 100}}}]",
    );
    let mut before_closure = changes.clone();
    before_closure.push(("run.end_s".to_owned(), "779".to_owned()));
    let (before, _) = run("region.yaml", &before_closure)?;
    assert_eq!(before["on_time"], 1.0, "{before:?}");

    let mut changes = changes;
    changes.push(("run.end_s".to_owned(), "1200".to_owned()));
    let (values, _) = run("region.yaml", &changes)?;
    assert_eq!(values["flights"], 1.0);
    assert!(
        values.get("closure_breach_s").copied().unwrap_or(0.0) > 0.0,
        "{values:?}"
    );
    assert_eq!(values["on_time"], 0.0, "{values:?}");
    assert_eq!(values["delivered_in_breach"], 1.0);
    Ok(())
}

#[test]
fn the_replanner_answers_a_surge_with_help_from_other_hubs() -> Result<()> {
    let surge = "[{kind: surge, at_min: 10, hubs: [1]}]";
    let base = with(hubs(short_day(60), 4), "events.scripted", surge);
    let changes = with(base, "manager.kind", "replanner");
    let (values, _) = run("region.yaml", &changes)?;
    assert!(values["trauma_requests"] >= 16.0, "{values:?}");
    assert!(values["applied_reposition"] >= 1.0, "{values:?}");
    assert!(values["applied_serve_from"] >= 1.0, "{values:?}");
    assert!(!values.contains_key("orders_refused"), "{values:?}");
    assert_eq!(values["vehicles_lost"], 0.0);
    Ok(())
}

#[test]
fn a_help_manager_over_the_region_lends_only_what_arrives_on_time() -> Result<()> {
    // No clusters: the fixed broker over the region answers a surge at hub 1
    // with help from a hub within reach. The lender keeps half of each class
    // idle and flies only what it can deliver by the deadline, so every lent
    // delivery is on time.
    let surge = "[{kind: surge, at_min: 10, hubs: [1]}]";
    let base = with(hubs(short_day(60), 16), "events.scripted", surge);
    let changes = with(base, "manager.top_kind", "replanner");
    let (values, _) = run("region.yaml", &changes)?;
    assert!(values["top_calls"] >= 1.0, "{values:?}");
    assert!(values["applied_help"] >= 1.0, "{values:?}");
    assert!(values["lent_flights"] >= 1.0, "{values:?}");
    assert_eq!(
        values["lent_on_time"], values["lent_deliveries"],
        "{values:?}"
    );
    assert!(!values.contains_key("orders_refused"), "{values:?}");
    Ok(())
}

#[test]
fn a_fake_model_orders_and_replays_offline() -> Result<()> {
    // The fake client answers every call with one order.
    let dir = std::env::temp_dir().join(format!("ripple-fake-model-{}", std::process::id()));
    std::fs::create_dir_all(&dir)?;
    let command = dir.join("model");
    std::fs::write(
        &command,
        "#!/usr/bin/env python3\n\
         import sys\n\
         sys.stdin.read()\n\
         print('{\"orders\": [{\"prioritize\": {\"site\": null, \
         \"urgency\": \"trauma\", \"until_min\": 120}}]}')\n",
    )?;
    #[cfg(unix)]
    {
        use std::os::unix::fs::PermissionsExt;
        std::fs::set_permissions(&command, std::fs::Permissions::from_mode(0o755))?;
    }
    let cache = dir.join("cache");
    let closure = "[{kind: closure, at_min: 5, until_min: 60, \
                    area: {circle: {center_km: [6, 2], radius_km: 3}}}]";
    let base = with(hubs(short_day(30), 1), "events.scripted", closure);
    let base = with(base, "manager.kind", "model");
    let base = with(base, "manager.feedback", "true");
    let base = with(base, "manager.cache_dir", cache.to_str().unwrap());
    let live = with(base.clone(), "manager.command", command.to_str().unwrap());
    let (asked, _) = run("region.yaml", &live)?;
    assert!(asked["calls"] >= 1.0, "{asked:?}");
    assert_eq!(asked["applied_prioritize"], asked["calls"], "{asked:?}");
    assert_eq!(asked["parse_failures"], 0.0);
    assert!(asked["prompt_chars"] > asked["reply_chars"]);

    // Offline, the saved replies stand in for the client, which is gone.
    let offline = with(base, "manager.offline", "true");
    let offline = with(offline, "manager.command", "/nonexistent/model");
    let (replayed, _) = run("region.yaml", &offline)?;
    assert_eq!(asked, replayed);
    std::fs::remove_dir_all(&dir)?;
    Ok(())
}
