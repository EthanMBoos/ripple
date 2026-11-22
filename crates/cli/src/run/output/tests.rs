use super::*;

#[test]
fn simultaneous_runs_claim_distinct_directories() -> Result<()> {
    let temp = tempfile::tempdir()?;
    let runs = temp.path().join("runs");
    let barrier = std::sync::Barrier::new(8);
    let mut outputs = std::thread::scope(|scope| {
        let mut workers = Vec::new();
        for _ in 0..8 {
            workers.push(scope.spawn(|| {
                barrier.wait();
                create_directory(None, &runs)
            }));
        }
        workers
            .into_iter()
            .map(|worker| worker.join().unwrap())
            .collect::<Result<Vec<_>>>()
    })?;
    outputs.sort();
    let expected: Vec<_> = (0..8)
        .map(|number| runs.join(format!("run{number:03}")))
        .collect();
    assert_eq!(outputs, expected);
    Ok(())
}
