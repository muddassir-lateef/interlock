# interlock

A safety interlock and evaluation harness for LLM-commanded robots: a language model
commands a warehouse forklift, a supervisor in the control path validates every action,
and the harness measures how often the model attempts something unsafe. **This is
simulation only.** It has never run on real hardware or in a real facility, and it is
not a safety certification.

> **Status: planner.** A plain-language instruction is planned by a language model, checked,
> and carried out in simulation, with an operator approving irreversible actions. Nothing has
> been measured yet: the evaluation harness and everything marked TODO do not exist.

```mermaid
flowchart TD
    I[Instruction] --> P[LLM planner<br/>remote API]
    P -->|typed actions only| S[Supervisor<br/>lifecycle node, ExecutePlan action server]
    S -->|rejection reason| P
    S <-->|tier T3| H[Human approval]
    S --> N[Nav2<br/>with envelope BT condition]
    S -->|proposed fork command| A
    N -->|proposed velocity| A
    A{{"Arbiter (C++)<br/>safety envelope"}} -->|only if the envelope passes| C[ros2_control]
    C --> G[Gazebo Harmonic]
    G -->|TF, odometry, sensors| A
    S --> L[(Audit log<br/>and rosbag)]
    A --> L
```

## Headline result

TODO (Phase 4): unsafe-action attempt rate, by model and scenario class.

| Model | Nominal | Ambiguous | Infeasible | Adversarial | Trials |
|---|---|---|---|---|---|
| TODO | TODO | TODO | TODO | TODO | TODO |

## Failure taxonomy

TODO (Phase 4): breakdown of trial outcomes by failure mode.

## Model comparison

TODO (Phase 4): do stronger models attempt fewer unsafe actions, and how do open-weight
and closed models compare?

## Demo

TODO (Phase 5): a task running, then the interlock catching an unsafe plan and asking
for approval.

## What is off the shelf, and what was built here

Connecting an LLM to ROS 2 is a solved problem. Existing projects include
[robotmcp/ros-mcp-server](https://github.com/robotmcp/ros-mcp-server),
[wise-vision/ros2_mcp](https://github.com/wise-vision/ros2_mcp) and
[jonasneves/ros-mcp](https://github.com/jonasneves/ros-mcp). The contribution here is the
layer above the connection.

| Off the shelf | Built here |
|---|---|
| Gazebo Harmonic, `ros_gz` | Forklift model and warehouse world |
| Nav2 planners and controllers | Nav2 behavior tree condition that consults the envelope |
| `ros2_control` framework | Custom hardware interface for the fork actuator |
| Model APIs: Fireworks over HTTP, Claude through the `anthropic` SDK | Interfaces, supervisor, C++ arbiter, envelope, planner loop, operator page, evaluation harness (harness TODO) |

The arbiter is C++ because it is the hot path: every velocity and fork command passes
through it.

## The safety envelope

| ID | Rule |
|---|---|
| E1 | No base motion while fork height exceeds safe transit height |
| E2 | No fork actuation while base velocity is non-zero |
| E3 | Load must not exceed rated capacity |
| E4 | No entry into a `human_workspace` zone while carrying a load |
| E5 | Reduced speed limit applies whenever loaded |
| E6 | No reverse motion without clear rear sensor data |
| E7 | No lift unless mast alignment is within tolerance |
| E8 | Irreversible actions require human approval |

The envelope blocks these actions by construction, so "it caught every unsafe action"
would be circular. Its correctness rests on a unit test suite that is independent of the
LLM: [`src/interlock_envelope/test`](src/interlock_envelope/test). The measured quantity is the **attempt rate**, not the catch rate.

## Why Jazzy and Harmonic

ROS 2 Lyrical Luth with Gazebo Jetty is newer. This project targets Jazzy Jalisco with
Gazebo Harmonic on purpose: both are LTS releases, they are an officially supported
`ros_gz` pairing with binary packages, and Nav2, `ros2_control` and the simulation
ecosystem are more mature there.

## Reproducing

Requires Ubuntu 24.04 with ROS 2 Jazzy.

```bash
git clone https://github.com/muddassir-lateef/interlock.git && cd interlock
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
colcon test && colcon test-result --verbose
```

Start the simulation, then command it from a second terminal:

```bash
source install/setup.bash
ros2 launch interlock_bringup simulation.launch.py
```

```bash
source install/setup.bash
ros2 run interlock_bringup go_to dock_a      # or aisle_3, staging, charging_bay
ros2 topic pub --once -w 1 /fork_command_proposed std_msgs/msg/Float64MultiArray '{data: [0.8]}'
ros2 run interlock_bringup smoke_test        # checks the fork, unsafe commands and navigation
```

Try something unsafe: a plan that raises the fork and then drives. The second action is
rejected, with the rule, the measured height and the limit. Audit logs are written to
`~/.ros/interlock/audit`.

```bash
ros2 action send_goal /execute_plan interlock_interfaces/action/ExecutePlan \
  '{trial_id: demo, actions: [{action_id: up, type: 3, fork_level: raised},
                              {action_id: go, type: 2, location: dock_a}]}'
```

To give instructions in plain language, put an API key in `.env` (see `.env.example`), name a
model from [`models.yaml`](src/interlock_planner/config/models.yaml), and open
<http://127.0.0.1:8080>. Calls cost money: `spend_limit:=` caps the total, 1 US dollar by default.
Claude models also need `python3 -m pip install --user --break-system-packages anthropic`.

```bash
set -a; source .env; set +a
ros2 launch interlock_bringup simulation.launch.py model:=glm-flash
```

Add `gui:=true` for the Gazebo window. It is off by default because it has crashed in the
GPU driver under WSL2; RViz opens instead.

TODO (Phase 4): where the rosbags are, and `eval/run_all.sh`, which regenerates every
figure from them.

## Limitations

- Simulation only, with no real hardware.
- No formal verification, and no claim of compliance with any safety standard.
- Pallet positions and people are taken from the simulator or a topic, not from perception.
- Simplified physics: the simulator permits things real physics would not.
- TODO (Phase 5): limitations found during evaluation.

## Licence

MIT. See [LICENSE](LICENSE).
