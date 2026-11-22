use std::{fs, path::Path, process::Command};

fn make_run(root: &Path) {
    let mission =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../core/tests/fixtures/plugin_defaults.yaml");
    let result = Command::new(env!("CARGO_BIN_EXE_ripple"))
        .current_dir(root)
        .args([
            "run",
            mission.to_str().unwrap(),
            "--headless",
            "--output",
            "saved run",
        ])
        .output()
        .unwrap();
    assert!(
        result.status.success(),
        "{}",
        String::from_utf8_lossy(&result.stderr)
    );
}

#[cfg(unix)]
mod viewer_process {
    use super::*;
    use std::os::unix::fs::PermissionsExt;

    const FAKE_VIEWER: &str = r#"#!/bin/sh
test -s "$1" || exit 8
printf '%s\n' "$#" "$1" > "$RIPPLE_REPLAY_TEST_LOG"
exit "${RIPPLE_REPLAY_TEST_EXIT:-0}"
"#;

    fn replay_command(root: &Path) -> Command {
        let mut command = Command::new(env!("CARGO_BIN_EXE_ripple"));
        command
            .current_dir(root)
            .env("PATH", root.join("bin"))
            .env("RIPPLE_REPLAY_TEST_LOG", root.join("viewer-args.txt"))
            .env("RIPPLE_REPLAY_TEST_EXIT", "0")
            .arg("replay");
        command
    }

    fn install_fake_viewer(root: &Path) {
        fs::create_dir(root.join("bin")).unwrap();
        let executable = root.join("bin/rerun");
        fs::write(&executable, FAKE_VIEWER).unwrap();
        fs::set_permissions(executable, fs::Permissions::from_mode(0o755)).unwrap();
    }

    #[test]
    fn replay_rebuilds_a_view_from_directory_or_file_and_draws_trails() {
        let temp = tempfile::tempdir().unwrap();
        let root = temp.path();
        make_run(root);
        install_fake_viewer(root);
        let record = root.join("saved run/run.mcap");
        let original = fs::read(&record).unwrap();
        for input in ["saved run", "saved run/run.mcap"] {
            let output = replay_command(root)
                .arg(input)
                .arg("--draw-trails")
                .output()
                .unwrap();
            assert!(
                output.status.success(),
                "{}",
                String::from_utf8_lossy(&output.stderr)
            );
            let log = fs::read_to_string(root.join("viewer-args.txt")).unwrap();
            assert_eq!(log.lines().next(), Some("1"));
            assert!(log.lines().nth(1).unwrap().ends_with("replay.rrd"));
            assert_eq!(fs::read(&record).unwrap(), original);
        }

        let unusual = root.join("--literal $(touch injected).mcap");
        fs::copy(&record, &unusual).unwrap();
        let output = replay_command(root)
            .arg("--")
            .arg(unusual.file_name().unwrap())
            .output()
            .unwrap();
        assert!(
            output.status.success(),
            "{}",
            String::from_utf8_lossy(&output.stderr)
        );
        assert!(!root.join("injected").exists());
    }
}
