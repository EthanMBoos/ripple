//! `ripple sweep`: shards must reproduce the whole sweep, row for row.
use std::{fs, path::Path, process::Command};

fn sweep(root: &Path, extra: &[&str]) -> std::process::Output {
    let sweep = Path::new(env!("CARGO_MANIFEST_DIR"))
        .join("../../missions/waypoints-point-agents.sweep.yaml");
    Command::new(env!("CARGO_BIN_EXE_ripple"))
        .arg("sweep")
        .arg(sweep)
        .arg("--root")
        .arg(root)
        .args(extra)
        .output()
        .unwrap()
}

#[test]
fn shards_together_equal_the_whole_sweep() {
    let temp = tempfile::tempdir().unwrap();
    let whole = sweep(temp.path(), &[]);
    assert!(
        whole.status.success(),
        "{}",
        String::from_utf8_lossy(&whole.stderr)
    );
    // Without --output, sweeps are numbered under <root>/sweeps/<sweep name>.
    let whole_rows = fs::read_to_string(
        temp.path()
            .join("sweeps/waypoints-point-agents/run000/results.jsonl"),
    )
    .unwrap();

    let mut shard_rows = Vec::new();
    for index in ["0", "1", "2"] {
        let output = temp.path().join(format!("shard-{index}"));
        let shard = sweep(
            temp.path(),
            &[
                "--shard-index",
                index,
                "--shard-count",
                "3",
                "--output",
                output.to_str().unwrap(),
            ],
        );
        assert!(
            shard.status.success(),
            "{}",
            String::from_utf8_lossy(&shard.stderr)
        );
        shard_rows.extend(
            fs::read_to_string(output.join("results.jsonl"))
                .unwrap()
                .lines()
                .map(str::to_owned),
        );
    }
    // Each row starts with its case ID, so sorting restores case order.
    shard_rows.sort();
    assert_eq!(whole_rows.lines().collect::<Vec<_>>(), shard_rows);
    assert_eq!(shard_rows.len(), 8);
    // The whole sweep is a campaign of one shard: its record, logs, the
    // shard, and the merged rows. A shard run by hand holds only its own two files.
    let whole_dir = temp.path().join("sweeps/waypoints-point-agents/run000");
    let mut entries: Vec<String> = fs::read_dir(&whole_dir)
        .unwrap()
        .map(|entry| entry.unwrap().file_name().to_string_lossy().into_owned())
        .collect();
    entries.sort();
    assert_eq!(
        entries,
        ["campaign.json", "logs", "results.jsonl", "shard-0000"]
    );
    for index in ["0", "1", "2"] {
        assert_eq!(
            fs::read_dir(temp.path().join(format!("shard-{index}")))
                .unwrap()
                .count(),
            2
        );
    }

    // Three jobs at once give the same file, byte for byte.
    let parallel = sweep(temp.path(), &["--jobs", "3"]);
    assert!(
        parallel.status.success(),
        "{}",
        String::from_utf8_lossy(&parallel.stderr)
    );
    let stdout = String::from_utf8_lossy(&parallel.stdout);
    assert!(stdout.contains("8 cases in 3 jobs"), "{stdout}");
    let parallel_rows = fs::read_to_string(
        temp.path()
            .join("sweeps/waypoints-point-agents/run001/results.jsonl"),
    )
    .unwrap();
    assert_eq!(parallel_rows, whole_rows);
}

/// A run that stopped short is finished by the same command; a changed
/// sweep file is refused instead.
#[test]
fn an_unfinished_run_is_resumed_by_the_same_command() {
    let temp = tempfile::tempdir().unwrap();
    let missions = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../missions");
    let spec = temp.path().join("waypoints-point-agents.sweep.yaml");
    fs::copy(missions.join("waypoints-point-agents.sweep.yaml"), &spec).unwrap();
    let base = temp.path().join("waypoints-point-agents.yaml");
    let original_base = fs::read_to_string(missions.join("waypoints-point-agents.yaml")).unwrap()
        + "\nterrain: ground.terrain.yaml\n";
    fs::write(&base, &original_base).unwrap();
    fs::write(
        temp.path().join("ground.terrain.yaml"),
        "format_version: 1\nsource: test\n\
         origin: {latitude_deg: 0, longitude_deg: 0, altitude_m: 0}\n\
         west_m: -50\nnorth_m: 50\ncell_m: 100\ncolumns: 2\nrows: 2\n\
         heights: ground.f32\nno_data: -9999\n",
    )
    .unwrap();
    let heights = temp.path().join("ground.f32");
    fs::write(&heights, [0; 16]).unwrap();
    let run = |extra: &[&str]| {
        Command::new(env!("CARGO_BIN_EXE_ripple"))
            .arg("sweep")
            .arg(&spec)
            .arg("--root")
            .arg(temp.path())
            .args(extra)
            .output()
            .unwrap()
    };
    let first = run(&["--jobs", "2"]);
    assert!(first.status.success());
    let campaign = temp.path().join("sweeps/waypoints-point-agents/run000");
    let complete = fs::read_to_string(campaign.join("results.jsonl")).unwrap();

    // As if shard 1 had been stopped after its first case: drop its last three
    // rows and the merge.
    let shard = campaign.join("shard-0001/results.jsonl");
    let rows = fs::read_to_string(&shard).unwrap();
    let first_row = rows.lines().next().unwrap().to_owned() + "\n";
    fs::write(&shard, &first_row).unwrap();
    fs::remove_file(campaign.join("results.jsonl")).unwrap();

    let status = Command::new(env!("CARGO_BIN_EXE_ripple"))
        .arg("status")
        .arg(&spec)
        .arg("--root")
        .arg(temp.path())
        .output()
        .unwrap();
    let status = String::from_utf8_lossy(&status.stdout);
    assert!(status.contains("run000 stopped, 5 of 8 done"), "{status}");

    let changed_base = original_base.replace("end_s: 12", "end_s: 1");
    assert_ne!(changed_base, original_base);
    fs::write(&base, changed_base).unwrap();
    let refused = run(&[]);
    assert!(
        !refused.status.success(),
        "resumed with changed base mission: {}",
        String::from_utf8_lossy(&refused.stdout),
    );
    assert!(!campaign.join("results.jsonl").exists());
    assert_eq!(fs::read_to_string(&shard).unwrap(), first_row);
    fs::write(&base, &original_base).unwrap();

    fs::write(&heights, 1.0_f32.to_le_bytes().repeat(4)).unwrap();
    let refused = run(&[]);
    assert!(
        !refused.status.success(),
        "resumed with changed terrain heights: {}",
        String::from_utf8_lossy(&refused.stdout),
    );
    let stderr = String::from_utf8_lossy(&refused.stderr);
    assert!(stderr.contains("terrain inputs changed"), "{stderr}");
    assert!(!campaign.join("results.jsonl").exists());
    assert_eq!(fs::read_to_string(&shard).unwrap(), first_row);
    fs::write(&heights, [0; 16]).unwrap();

    let resumed = run(&["--jobs", "5"]);
    let stdout = String::from_utf8_lossy(&resumed.stdout);
    assert!(resumed.status.success(), "{stdout}");
    assert!(
        stdout.contains("run000 is unfinished, 5 of 8 done; resuming with its 2 jobs, not --jobs"),
        "{stdout}"
    );
    assert!(stdout.contains("3 cases to run"), "{stdout}");
    assert_eq!(
        fs::read_to_string(campaign.join("results.jsonl")).unwrap(),
        complete
    );
    // The stopped attempt is kept beside the resumed one.
    assert_eq!(
        fs::read_to_string(campaign.join("shard-0001/results.jsonl.1")).unwrap(),
        first_row
    );
    assert!(campaign.join("logs/shard-0001.1.log").is_file());
    assert!(!campaign.join("shard-0000/results.jsonl.1").exists());

    // A complete run is never resumed: the next command starts run001.
    let again = run(&[]);
    let stdout = String::from_utf8_lossy(&again.stdout);
    assert!(stdout.contains("8 cases in 1 job -> "), "{stdout}");
    assert!(stdout.contains("run001"), "{stdout}");

    // An unfinished run whose sweep file changed is refused, and --new goes around it.
    fs::remove_file(campaign.join("results.jsonl")).unwrap();
    fs::remove_dir_all(temp.path().join("sweeps/waypoints-point-agents/run001")).unwrap();
    fs::write(&spec, fs::read_to_string(&spec).unwrap() + "\n# edited\n").unwrap();
    let refused = run(&[]);
    assert!(!refused.status.success());
    let stderr = String::from_utf8_lossy(&refused.stderr);
    assert!(
        stderr.contains("run000 is unfinished, but")
            && stderr.contains("changed since it started; use --new"),
        "{stderr}"
    );
    let fresh = run(&["--new"]);
    let stdout = String::from_utf8_lossy(&fresh.stdout);
    assert!(fresh.status.success(), "{stdout}");
    assert!(
        stdout.contains("run000 is unfinished and left as is"),
        "{stdout}"
    );
    assert!(stdout.contains("run001"), "{stdout}");
}
