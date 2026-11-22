//! FixedWing6DOF's landing gear on the ArduPilot JSBSim Rascal's wheels: it
//! rests at the right height and attitude, survives a drop, stops a rolling
//! aircraft by friction, lands on its wheels without a crash where a wingtip
//! strike is one, and steers its tail wheel with the rudder.
use anyhow::Result;
use ripple_core::plugin::{
    AgentContext, Controller, Frame, PluginIo, PluginRegistry, Port, Ports, Unit,
};
use ripple_core::{
    EntityGroupConfig, PluginConfig, RunConfig, ScenarioConfig, Simulation, SimulationFrame, Vec3,
};
use serde_json::json;
use std::sync::Arc;
use std::{fs, path::PathBuf};

/// The Rascal resting on its three wheels sits nose-up by this much: the
/// angle that puts the main and tail wheels at the same height.
fn rest_nose_up_deg() -> f64 {
    (0.434 - 0.203_f64).atan2(0.084 + 0.826).to_degrees()
}

/// How the tail wheel turns.
#[derive(Clone, Copy, PartialEq)]
enum Tail {
    Castered,
    ByRudder,
    ByWheelInput,
}

/// The JSBSim Rascal's wheels (Rascal.xml in ArduPilot), from its centre of
/// gravity: forward, right, down. Its tail wheel castors; `tail` links it to
/// the rudder or to the model's `wheel` input instead.
fn rascal_gear(tail: Tail) -> serde_json::Value {
    let wheel = |position: [f64; 3], tail: Option<Tail>| {
        json!({
            "position_frd_m": position,
            "spring_n_per_m": 7005.0,
            "damping_n_s_per_m": 1459.0,
            "static_friction": 0.8,
            "rolling_friction": 0.1,
            "castered": tail == Some(Tail::Castered),
            "steered_by_rudder": tail == Some(Tail::ByRudder),
            "steered_by_input": tail == Some(Tail::ByWheelInput),
        })
    };
    json!([
        wheel([0.084, -0.328, 0.434], None),
        wheel([0.084, 0.328, 0.434], None),
        wheel([-0.826, 0.0, 0.203], Some(tail)),
    ])
}

/// FixedWing6DOF's Rascal, as the SITL missions fly it, on `gear`, without
/// its constant yaw moment (JSBSim's C_n0), so that it rolls straight.
fn rascal_motion(gear: serde_json::Value) -> serde_json::Value {
    json!({
        "airframe": "rascal",
        "c_yaw_0": 0.0,
        "landing_gear": gear,
    })
}

/// Zero throttle, centred elevator and aileron, and a fixed rudder and wheel
/// steering angle (rad), every step.
#[derive(serde::Deserialize, Default)]
#[serde(default, deny_unknown_fields)]
struct FixedInputsConfig {
    rudder: f64,
    wheel: f64,
}

struct FixedInputs {
    rudder_rad: f64,
    wheel_rad: f64,
}

impl Controller for FixedInputs {
    type Config = FixedInputsConfig;
    fn new(config: &FixedInputsConfig) -> Self {
        Self {
            rudder_rad: config.rudder,
            wheel_rad: config.wheel,
        }
    }
    fn ports(_config: &FixedInputsConfig) -> Ports {
        Ports::default()
            .output(Port::new("throttle", Unit::Dimensionless, Frame::None))
            .output(Port::new("elevator", Unit::Radians, Frame::Model))
            .output(Port::new("aileron", Unit::Radians, Frame::Model))
            .output(Port::new("rudder", Unit::Radians, Frame::Model))
            .output(Port::new("wheel", Unit::Radians, Frame::Model))
    }

    fn step(&mut self, _context: &mut AgentContext, io: &mut PluginIo) -> Result<()> {
        for port in ["throttle", "elevator", "aileron"] {
            io.write(port, 0.0)?;
        }
        io.write("rudder", self.rudder_rad)?;
        io.write("wheel", self.wheel_rad)?;
        Ok(())
    }
}

/// One Rascal (the SITL missions' parameters) with zero throttle and centred
/// surfaces.
fn rascal(position_m: Vec3, nose_up_deg: f64, velocity_mps: Vec3) -> Result<EntityGroupConfig> {
    facing(position_m, 0.0, nose_up_deg, velocity_mps)
}

/// The same, facing `heading_deg` (0 is east).
fn facing(
    position_m: Vec3,
    heading_deg: f64,
    nose_up_deg: f64,
    velocity_mps: Vec3,
) -> Result<EntityGroupConfig> {
    Ok(EntityGroupConfig {
        label: "rascal".into(),
        team: 1,
        visual_model: "sphere".into(),
        position_m,
        heading_deg,
        // Mission pitch is positive nose-down.
        pitch_deg: -nose_up_deg,
        velocity_mps,
        controller: vec![PluginConfig::new("FixedInputs")],
        motion_model: PluginConfig::new("FixedWing6DOF")
            .with_params(rascal_motion(rascal_gear(Tail::Castered)))?,
        ..EntityGroupConfig::default()
    })
}

fn scenario(rascal: EntityGroupConfig, dt_s: f64, end_s: f64) -> ScenarioConfig {
    ScenarioConfig {
        run: RunConfig {
            dt_s,
            end_s,
            ..RunConfig::default()
        },
        entities: vec![rascal],
        networks: vec![
            PluginConfig::new("LocalNetwork"),
            PluginConfig::new("GlobalNetwork"),
        ],
        ..ScenarioConfig::default()
    }
}

/// Every frame of a run.
fn run(scenario: ScenarioConfig) -> Result<Vec<SimulationFrame>> {
    let mut registry = PluginRegistry::with_builtins();
    registry.register_controller::<FixedInputs>("FixedInputs")?;
    let mut simulation = Simulation::new(scenario, Arc::new(registry))?;
    let mut frames = Vec::new();
    while let Some(frame) = simulation.step()? {
        frames.push(frame);
    }
    Ok(frames)
}

fn height_m(frame: &SimulationFrame) -> f64 {
    frame.entities[0].truth.position_world_m.z
}

fn speed_mps(frame: &SimulationFrame) -> f64 {
    frame.entities[0].truth.velocity_world_mps.norm()
}

fn nose_up_deg(frame: &SimulationFrame) -> f64 {
    -frame.entities[0]
        .truth
        .orientation_world_from_body
        .pitch_world_from_body_rad()
        .to_degrees()
}

/// Where the centre of gravity sits with the wheels just touching flat ground.
fn touching_height_m() -> f64 {
    let pitch = rest_nose_up_deg().to_radians();
    0.434 * pitch.cos() - 0.084 * pitch.sin()
}

#[test]
fn rests_on_its_wheels_at_the_right_height_and_attitude() -> Result<()> {
    let start = Vec3::new(0.0, 0.0, touching_height_m());
    let frames = run(scenario(
        rascal(start, rest_nose_up_deg(), Vec3::zeros())?,
        0.0025,
        5.0,
    ))?;
    let last = frames.last().unwrap();
    // The weight compresses the struts a few millimetres: the mains carry
    // 52 N between them, 3.7 mm each on 7,005 N/m.
    let sag_m = touching_height_m() - height_m(last);
    assert!((0.002..0.006).contains(&sag_m), "sag {sag_m} m");
    assert!(
        (nose_up_deg(last) - rest_nose_up_deg()).abs() < 0.2,
        "{}",
        nose_up_deg(last)
    );
    assert!(
        speed_mps(last) < 1e-4,
        "still moving at {} m/s",
        speed_mps(last)
    );
    let drift_m = last.entities[0].truth.position_world_m.xy().norm();
    assert!(drift_m < 1e-3, "drifted {drift_m} m");
    Ok(())
}

#[test]
fn a_drop_lands_bounces_and_settles_to_the_same_rest() -> Result<()> {
    let start = Vec3::new(0.0, 0.0, touching_height_m() + 0.5);
    let frames = run(scenario(
        rascal(start, rest_nose_up_deg(), Vec3::zeros())?,
        0.0025,
        5.0,
    ))?;
    // A 0.5 m drop lands at 3.1 m/s; the struts stop it within a few centimetres.
    let lowest_m = frames.iter().map(height_m).fold(f64::INFINITY, f64::min);
    let compression_m = touching_height_m() - lowest_m;
    assert!((0.005..0.1).contains(&compression_m), "{compression_m} m");
    let last = frames.last().unwrap();
    let sag_m = touching_height_m() - height_m(last);
    assert!((0.002..0.006).contains(&sag_m), "sag {sag_m} m");
    assert!(speed_mps(last) < 1e-3, "{}", speed_mps(last));
    Ok(())
}

#[test]
fn rolling_friction_stops_a_rolling_aircraft_and_holds_it() -> Result<()> {
    let start = Vec3::new(0.0, 0.0, touching_height_m() - 0.004);
    let frames = run(scenario(
        rascal(start, rest_nose_up_deg(), Vec3::new(5.0, 0.0, 0.0))?,
        0.0025,
        12.0,
    ))?;
    let stopped = frames
        .iter()
        .position(|frame| speed_mps(frame) < 0.01)
        .expect("never stopped");
    // Rolling friction 0.1 of the load alone stops 5 m/s in 12.7 m, in 5.1 s;
    // drag shortens that a little, and lift lightens the load a little.
    let distance_m = frames[stopped].entities[0].truth.position_world_m.x;
    let time_s = frames[stopped].time_s;
    assert!((10.0..13.5).contains(&distance_m), "{distance_m} m");
    assert!((4.0..5.6).contains(&time_s), "{time_s} s");
    // Rolling straight: no sideways drift or turn.
    let last = frames.last().unwrap();
    let drift_m = last.entities[0].truth.position_world_m.y;
    assert!(drift_m.abs() < 0.01, "drift {drift_m} m");
    assert!(speed_mps(last) < 1e-3, "{}", speed_mps(last));
    assert!((last.entities[0].truth.position_world_m.x - distance_m).abs() < 0.02);
    Ok(())
}

/// A plane rising `rise` metres per metre east, as terrain.
fn slope(name: &str, rise: f32) -> Result<PathBuf> {
    let directory = std::env::temp_dir().join(format!("{name}-{}", std::process::id()));
    fs::create_dir_all(&directory)?;
    let row: Vec<f32> = (0..11).map(|column| rise * 20.0 * column as f32).collect();
    let bytes: Vec<u8> = [row.clone(), row.clone(), row]
        .concat()
        .iter()
        .flat_map(|height| height.to_le_bytes())
        .collect();
    fs::write(directory.join("slope.f32"), bytes)?;
    let header = directory.join("slope.terrain.yaml");
    fs::write(
        &header,
        "format_version: 1\nsource: test slope\n\
         origin: {latitude_deg: 0, longitude_deg: 0, altitude_m: 0}\n\
         west_m: -100\nnorth_m: 20\ncell_m: 20\ncolumns: 11\nrows: 3\n\
         heights: slope.f32\nno_data: -9999\n",
    )?;
    Ok(header)
}

/// Dropped from 0.5 m onto flat terrain, rolled `roll_deg`, with
/// TerrainCollision checking the Rascal's nose (the propeller, from JSBSim's
/// file) and wingtips (half its 2.70 m span); whether it survives 3 s.
fn survives_drop(roll_deg: f64) -> Result<bool> {
    let terrain = slope(&format!("gear-flat-{roll_deg}"), 0.0)?;
    let start = Vec3::new(0.0, 0.0, touching_height_m() + 0.5);
    let mut rascal = rascal(start, rest_nose_up_deg(), Vec3::zeros())?;
    rascal.roll_deg = roll_deg;
    let mut scenario = scenario(rascal, 0.0025, 3.0);
    scenario.terrain = Some(terrain);
    scenario.interactions = vec![PluginConfig::new("TerrainCollision").with_params(json!({
        "structure_points_frd_m": [[0.899, 0.0, 0.102], [0.0, -1.35, 0.0], [0.0, 1.35, 0.0]],
    }))?];
    let frames = run(scenario)?;
    Ok(frames
        .last()
        .unwrap()
        .entities
        .iter()
        .any(|entity| entity.active))
}

#[test]
fn landing_on_the_wheels_is_not_a_crash_but_a_wingtip_strike_is() -> Result<()> {
    assert!(
        survives_drop(0.0)?,
        "a level drop onto the wheels was a crash"
    );
    // Rolled 40 degrees, a wingtip hits before the wheels can right it.
    assert!(!survives_drop(40.0)?, "a wingtip strike was not a crash");
    Ok(())
}

/// Rolling east at 5 m/s with the rudder at `rudder_rad` and the wheel input
/// at `wheel_rad`; the heading change after 2 s, with the tail wheel
/// castered, rudder-steered, or steered by the input.
fn turned_deg(tail: Tail, rudder_rad: f64, wheel_rad: f64) -> Result<f64> {
    let start = Vec3::new(0.0, 0.0, touching_height_m() - 0.004);
    let mut rascal = rascal(start, rest_nose_up_deg(), Vec3::new(5.0, 0.0, 0.0))?;
    rascal.controller = vec![
        PluginConfig::new("FixedInputs")
            .with_params(json!({"rudder": rudder_rad, "wheel": wheel_rad}))?,
    ];
    rascal.motion_model =
        PluginConfig::new("FixedWing6DOF").with_params(rascal_motion(rascal_gear(tail)))?;
    let frames = run(scenario(rascal, 0.0025, 2.0))?;
    let attitude = frames.last().unwrap().entities[0]
        .truth
        .orientation_world_from_body;
    Ok(attitude.yaw_world_from_body_rad().to_degrees())
}

#[test]
fn a_rudder_steered_tail_wheel_turns_the_nose_with_the_rudder() -> Result<()> {
    let castered = turned_deg(Tail::Castered, 0.2, 0.0)?;
    let steered = turned_deg(Tail::ByRudder, 0.2, 0.0)?;
    println!("castered {castered:.1} deg, steered {steered:.1} deg");
    // Positive rudder yaws the nose left (heading increases); the steered
    // wheel turns it much more than the rudder's airflow at 5 m/s alone.
    assert!(steered > 10.0, "steered {steered} deg");
    assert!(
        steered > 3.0 * castered.abs(),
        "steered {steered}, castered {castered}"
    );
    Ok(())
}
