# Training a team

This chapter trains three agents to spread out and cover three landmarks,
MPE's `simple_spread` task rebuilt on Ripple's point model. Every agent runs
the same network. Read [Training a single agent](training-single-agent.md)
first: the setup, the pieces, and how a trained network gets back into Ripple
are the same.

{{#include ../demos/team-spread/embed.html}}

## Quick start

From the repository root, after `uv sync --extra train` in
`crates/learning/python`:

```sh
cd crates/learning/python
uv run train_spread.py    # about 3 minutes; writes ../policies/spread.onnx
cd ../../..
cargo run -p ripple --features learning -- run crates/learning/missions/spread.yaml --viewer
```

The repository ships a trained `spread.onnx`. Training prints how far the
least-covered landmark is from its nearest agent at the end of 20 new
episodes:

```text
farthest landmark from its nearest agent at the end, 20 new episodes: median 0.181 m, worst 0.235 m
```

The viewer shows the agents, not the landmarks; they are at (−4, −3), (4, −3),
and (0, 4).

## The task

`crates/learning/missions/spread.yaml` has one entity group with `count: 3`,
`SingleIntegrator` motion, and the `SpreadPolicy` autonomy. Each mission seed
scatters the agents differently, a few meters around the origin.

| | |
| --- | --- |
| Observation, per agent | Own velocity (2), each landmark's offset (2 each), each teammate's offset in ID order (2 each): 12 numbers, east and north, from belief |
| Action, per agent | A horizontal velocity command: 2 numbers in [-1, 1], times `max_speed_mps` (2 m/s) |
| Reward, per agent | MPE's: minus the sum over landmarks of the nearest agent's distance, shared by the team, minus 1 for each teammate within 1 m |
| Episode | One run of the mission: 15 s, 150 decisions at 10 Hz |

Teammates are the tracks on the agent's own team that its tracker keeps
(`context.tracks`), so with a noisy contact sensor the policy sees noisy
teammates, in training and in replay. The policy needs every teammate: one the
tracker has lost, such as one out of a sensor's range, stops the run with an
error.

## The pieces

| File | What it does |
| --- | --- |
| `crates/learning/src/spread.rs` | `SpreadPolicy`: `observe` and the step |
| `crates/learning/python/ripple_learning/spread_env.py` | `SpreadEnv`, a PettingZoo parallel environment, with the reward |
| `crates/learning/python/ripple_learning/team_vec_env.py` | `TeamVecEnv`: turns copies of the team into SB3's vector environment, one slot per agent |
| `crates/learning/python/train_spread.py` | PPO training, a check on new episodes, and the ONNX export |

Training uses the lower half of the 32-bit mission seeds. The trainer's
evaluation resets use the upper half, so even the same Python reset seed
cannot select a mission start that training used.

One network for every agent is called parameter sharing. SB3 trains one agent
at a time, so `TeamVecEnv` presents each agent of each team copy as a separate
environment; every agent's experience trains the same network. The agents
still differ in what they see, which is how they come to pick different
landmarks.

## Changing the task

- **More agents:** add landmarks (`landmarks_m`) and raise `count` to match;
  `SpreadPolicy` requires one agent per landmark. The observation grows by 4
  numbers per agent, so train a new network.
- **Noisy sensing:** give the agents a `NoisyContacts` sensor in the mission,
  with a range that covers the area. The policy sees what the tracker
  believes. Messages play no part: the policy reads teammates from its
  tracker, not from a network.
- **A different team reward:** edit `SpreadEnv._rewards`. It is computed from
  the observations, so it needs nothing else from the simulation.

## Training results

This example uses the point model, MPE's reward form, and one million PPO
steps with SB3 defaults. `TeamVecEnv` presents each agent's experience to
SB3 while the three agents share one policy. The point model keeps this
coordination example short enough to train in minutes.

The trials below count episodes, out of 50 new ones, that end with a landmark
more than 1 m from every agent, which happens when two agents settle on the
same landmark.

| Trial | Seed 0 | Seed 1 | Seed 2 | Seed 3 |
| --- | --- | --- | --- | --- |
| MPE reward, defaults, 1M steps | **0** | 3 | 5 | 1 |
| MPE reward, hover's tuned settings | | 0 | 30 | |
| Log reward, defaults | | 3 | 0 | |
| Log reward, tuned | | 2 | 3 | |

At 500k steps, seeds 0 and 3 already covered every landmark in 20 episodes;
seeds 1 and 2 did not. No change fixed every seed: settling on the same
landmark is the coordination problem `simple_spread` is known for, and
methods that train a critic on the whole team's state (MAPPO) target it. The
shipped policy is seed 0's.

`crates/learning/tests/policies.rs` replays it in Ripple on five more seeds
and checks every landmark ends within 0.5 m of an agent.

## Comparing with MPE

`spread.yaml` uses the `simple_spread` objective, but its returns cannot be
compared with published MPE scores. Ripple commands velocity for 150 decisions;
`simple_spread_v3` applies force for 25 steps. Ripple fixes the landmarks and
weights the collision term differently. The task is useful for exercising team
training in Ripple, not for ranking algorithms against MPE.

MPE implementations also differ among themselves. OpenAI's original counts an
agent colliding with itself; later PettingZoo and MPE2 versions do not.
PettingZoo also changed its position and velocity update order. Published
returns may aggregate the three agents' shared reward differently. A numerical
baseline needs the same MPE version, action mapping, episode length, and return
calculation.
