# Your own repository

A research project is a crate that depends on Ripple and builds its own
command. The tutorials put that crate inside this repository, as
`crates/starter`, which is the easiest start. It can instead be a repository
of your own that depends on Ripple like any other library, with its
`Cargo.lock` pinning the Ripple it was tested against. [Writing
plugins](writing-plugins.md) applies unchanged.

## The files

```text
my-lab/
  Cargo.toml
  src/lib.rs        your plugins and their `register` function
  src/main.rs       your command
  missions/         your missions and sweeps
```

`Cargo.toml` depends on the simulator and on the command line as a library:

```toml
[package]
name = "my-lab"
version = "0.1.0"
edition = "2024"

[dependencies]
# A Ripple checkout beside this folder. For a hosted copy, replace `path`
# with `git = "<repository URL>", rev = "<commit>"`.
ripple-core = { path = "../ripple/crates/core" }
ripple-cli = { path = "../ripple/crates/cli" }
anyhow = "1"
serde = { version = "1", features = ["derive"] }
```

`src/lib.rs` is what `crates/starter/src/lib.rs` is: one `mod` line per
plugin file and a `register` function that names them for missions.

```rust,ignore
use anyhow::Result;
use ripple_core::plugin::PluginRegistry;

mod my_autonomy;
pub use my_autonomy::MyAutonomy;

pub fn register(registry: &mut PluginRegistry) -> Result<()> {
    registry.register_autonomy::<MyAutonomy>("MyAutonomy")?;
    Ok(())
}
```

`src/main.rs` builds the registry and hands it to the command line:

```rust,ignore
use ripple_core::plugin::PluginRegistry;

fn main() -> anyhow::Result<()> {
    let mut registry = PluginRegistry::with_builtins();
    my_lab::register(&mut registry)?;
    ripple_cli::main(registry, env!("CARGO_MANIFEST_DIR"))
}
```

The second argument is the project folder, where `runs/` and `sweeps/` are
written; `--root` overrides it.

## Using it


```sh
cargo run -- run missions/my-mission.yaml --headless
cargo run -- replay runs/my-mission/run000
cargo run --release -- sweep missions/my-mission.sweep.yaml
```

`cargo install --path . --locked` installs it under the package name. The
viewer needs a Rerun matching the SDK version in your `Cargo.lock`; see [Run
records](run-records.md).

`with_builtins` gives the stock plugins only. For the starter's plugins or the
SITL adapters, depend on those crates and register them as
`crates/ripple/src/main.rs` does.
