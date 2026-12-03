use serde_yaml_ng::Value;

#[test]
fn ordinary_pull_requests_run_the_workspace_suite() {
    let source = include_str!("../../../.github/workflows/checks.yml");
    let workflow: Value = serde_yaml_ng::from_str(source).expect("checks.yml must be valid YAML");
    let events = &workflow["on"];
    if let Some(events) = events.as_mapping() {
        let pull_request = events
            .get("pull_request")
            .expect("workspace checks must schedule on pull_request");
        assert!(
            pull_request.is_null()
                || pull_request
                    .as_mapping()
                    .is_some_and(|options| options.is_empty()),
            "pull_request must use default activity types without branch or path filters"
        );
    } else {
        assert!(
            events.as_str() == Some("pull_request")
                || events.as_sequence().is_some_and(|events| {
                    events
                        .iter()
                        .any(|event| event.as_str() == Some("pull_request"))
                }),
            "workspace checks must schedule on pull_request"
        );
    }

    let workspace = &workflow["jobs"]["workspace"];
    assert!(
        workspace.get("if").is_none(),
        "the workspace job must not conditionally skip pull requests"
    );
    let steps = workspace["steps"]
        .as_sequence()
        .expect("workspace job must have steps");
    assert!(
        steps.iter().any(|step| {
            step.get("if").is_none()
                && step["run"].as_str().is_some_and(|script| {
                    script.lines().any(|line| {
                        line.split_whitespace().eq([
                            "\"$RUNNER_TEMP/ripple-venv/bin/python\"",
                            "reference/suite.py",
                            "--check",
                            "rust-tests",
                        ])
                    })
                })
        }),
        "the workspace job must run the reference suite's rust-tests check unconditionally"
    );
}
