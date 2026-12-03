use ripple_core::record;
use std::{fs, path::Path, process::Command};

#[test]
fn every_shipped_mission_runs_identically_with_recording_on_and_off() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let temp = tempfile::tempdir().unwrap();
    let mut directories = vec![root.join("missions")];
    let mut missions = Vec::new();
    while let Some(directory) = directories.pop() {
        for entry in fs::read_dir(directory).unwrap() {
            let path = entry.unwrap().path();
            if path.is_dir() {
                directories.push(path);
            } else if path
                .extension()
                .is_some_and(|extension| extension == "yaml")
                && !path.to_string_lossy().ends_with(".sweep.yaml")
                && !path.to_string_lossy().ends_with(".terrain.yaml")
            {
                missions.push(path);
            }
        }
    }
    missions.sort();
    assert!(!missions.is_empty());
    for (index, mission) in missions.iter().enumerate() {
        let baseline = temp.path().join(format!("{index}-plain"));
        let recorded = temp.path().join(format!("{index}-recorded"));
        for (output, mode) in [(&baseline, "--headless"), (&recorded, "--export-rrd")] {
            let result = Command::new(env!("CARGO_BIN_EXE_ripple"))
                .current_dir(&root)
                .arg("run")
                .arg(mission)
                .arg("--output")
                .arg(output)
                .arg(mode)
                .output()
                .unwrap();
            assert!(
                result.status.success(),
                "{}: {}",
                mission.display(),
                String::from_utf8_lossy(&result.stderr)
            );
        }
        assert_eq!(
            fs::read(baseline.join("run.mcap")).unwrap(),
            fs::read(recorded.join("run.mcap")).unwrap(),
            "{}",
            mission.display()
        );
        assert!(!baseline.join("recording.rrd").exists());
        assert!(fs::metadata(recorded.join("recording.rrd")).unwrap().len() > 0);
    }
}

#[test]
fn failed_runs_still_write_outputs_and_record_the_error() {
    let temp = tempfile::tempdir().unwrap();
    let mission = temp.path().join("mission.yaml");
    // A point moving at 1.7e308 m/s leaves the range of f64 within a few steps.
    fs::write(
        &mission,
        "format_version: 1
name: overflow
run: {end_s: 3, dt_s: 0.1, seed: 1}
metrics:
  SimpleCollisionMetrics:
entities:
  point:
    team: 1
    autonomy:
      ConstantVelocity: {velocity_mps: [1.7e308, 0, 0]}
    motion_model:
      SingleIntegrator:
",
    )
    .unwrap();
    let result = Command::new(env!("CARGO_BIN_EXE_ripple"))
        .current_dir(temp.path())
        .arg("run")
        .arg(&mission)
        .args(["--headless", "--output", "failed"])
        .output()
        .unwrap();
    assert!(!result.status.success());
    let error = String::from_utf8_lossy(&result.stderr);
    assert!(error.contains("nonfinite position"), "{error}");
    let output = temp.path().join("failed");
    assert!(output.join("run.mcap").exists());
    let result = record::read_result(&output.join("run.mcap")).unwrap();
    assert_eq!(result["termination"], "PluginFailure");
    assert!(result["error"].contains("nonfinite position"));
    assert!(
        !record::read_frames(&output.join("run.mcap"))
            .unwrap()
            .is_empty()
    );
}

#[test]
fn the_step_limit_caps_advancing_steps_but_allows_the_terminal_frame() {
    let root = Path::new(env!("CARGO_MANIFEST_DIR")).join("../..");
    let mission = root.join("missions/waypoints-point-agents.yaml");
    let temp = tempfile::tempdir().unwrap();

    for (name, end_s, succeeds, frames) in [
        ("exhausted", "run.end_s:=1", false, 2),
        ("ends_at_limit", "run.end_s:=0.2", true, 3),
    ] {
        let output = temp.path().join(name);
        let run = Command::new(env!("CARGO_BIN_EXE_ripple"))
            .current_dir(&root)
            .arg("run")
            .arg(&mission)
            .args(["--headless", "--max-steps", "2", end_s, "--output"])
            .arg(&output)
            .output()
            .unwrap();
        assert_eq!(
            run.status.success(),
            succeeds,
            "{name}: {}",
            String::from_utf8_lossy(&run.stderr)
        );
        let recording = output.join("run.mcap");
        assert_eq!(
            record::read_result(&recording).unwrap()["steps"],
            "2",
            "{name}"
        );
        assert_eq!(
            record::read_frames(&recording).unwrap().len(),
            frames,
            "{name}"
        );
    }
}
