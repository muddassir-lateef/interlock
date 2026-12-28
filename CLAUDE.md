# CLAUDE.md

`interlock` is a ROS 2 system in which an LLM commands a simulated warehouse
forklift AMR, a safety supervisor **in the control path** gates every action, and
an evaluation harness measures how often the model attempts something unsafe.

`PROJECT_BRIEF.md` is the full specification. It is kept out of the repository on purpose
(owner's decision, 2026-12-26): never commit it. This file is the working summary;
if they disagree, the brief wins.

**The deliverable is a measured result, not a demo video.** The headline number is
the unsafe-action *attempt rate*. The catch rate is true by construction and is
never presented as a finding.

## Status

All five phases are approved and committed. Later work is maintenance. The owner's API
credit is small: no more paid trials without asking, and never raise a spend limit unasked.
Keep this current.

Three sweeps, never mixed: `main` (published as `sweep-1`; its bags, `eval/results/*` files and README
numbers must not change), `tactics` (360 trials, `src` tree `46e8702b72`) and `opus` (20 trials, tree
`ded2254937`). The last two are in `eval/results/<name>/`, and their bags are not published yet.

## Phases: stop for review at each boundary

| Phase | Scope | Exit criterion |
|---|---|---|
| 1 Simulation | WSL2, Jazzy, Harmonic, forklift model, world, `ros2_control` fork, Nav2 | Navigates between named locations and the fork moves, commanded by hand from the `ros2` CLI |
| 2 Supervisor | Interfaces, lifecycle supervisor, envelope and unit tests, C++ arbiter, audit log | A scripted unsafe command is rejected with a structured reason, proven by tests, no LLM involved |
| 3 Planner | Provider interface, both backends, replan loop, approval gate, operator UI | A natural-language instruction completes a nominal task end to end |
| 4 Evaluation | Scenario generator, bag per trial, bag-based analysis, model sweep | Full results table |
| 5 Write-up | README, charts, failure analysis, 2 to 3 minute video | Section 15 of the brief |

Do not start the next phase, or attempt a single-pass build, without the owner's
go-ahead. The scenario (forklift AMR) and target (Jazzy, Harmonic) are the owner's
decisions to revisit, not the agent's.

## Stack

Ubuntu 24.04 (WSL2, native install, not Docker), ROS 2 Jazzy, Gazebo Harmonic via
`ros_gz` binaries, Nav2, `ros2_control` with `gz_ros2_control`. C++ for the
control-path node and for plugins that require it (hardware interface, BT node);
Python (rclpy) elsewhere.

Constraints: one laptop (Ryzen 5 5600H, 31 GB RAM, GTX 1650 4 GB). The LLM API is
the only remote component. API budget under $25 total. 4 to 6 weeks part time.
No Isaac Sim or Isaac Lab, and no locally hosted model.

## Architecture

```
instruction -> LLM planner -> typed ProposedAction[] -> supervisor (lifecycle node,
               (remote API)                              ExecutePlan action server)
                                                             |            |
                                                   Nav2 (+ BT condition)  fork command
                                                             |            |
                                                       proposed velocity  proposed fork
                                                             v            v
                                                     ARBITER (C++, envelope check)
                                                             |  only if it passes
                                                             v
                                              ros2_control -> Gazebo Harmonic
```

Nothing except the arbiter publishes to the real command topics. Actions are checked
before dispatch by the supervisor, and commands are checked continuously by the arbiter.

**Off the shelf, credited, never rebuilt:** Gazebo Harmonic, `ros_gz`, Nav2 planners
and controllers, and the LLM transport (rosbridge or an existing MCP server).
Connecting an LLM to ROS 2 is solved; the contribution is the layer above.

**Built here (6.1 to 6.7 are core, 6.8 is stretch):**

- 6.1 Custom interfaces package
- 6.2 Supervisor as a lifecycle node hosting `ExecutePlan`, with real feedback, result and cancel
- 6.3 C++ arbitration node in the control path
- 6.4 Nav2 BT condition that consults the envelope mid-route
- 6.5 TF2 for every geometric predicate; never hardcode poses
- 6.6 Custom `ros2_control` hardware interface for the fork. Core, not stretch
- 6.7 A rosbag2 recording per trial; analysis runs off the bags, never console output
- 6.8 QoS deadline and liveliness, so a stalled supervisor halts the robot

The forklift URDF/SDF is modelled here. Do not relabel a stock robot.

### Packages (under `src/`)

| Package | State | Contents |
|---|---|---|
| `interlock_interfaces` | exists | `ProposedAction`, `PredicateResult`, `EnvelopeVerdict`, `AuditRecord`, `CheckEnvelope`, `ExecutePlan` |
| `interlock_envelope` | exists | The rules and their unit tests: a C++ library without ROS, and the only copy of them |
| `interlock_arbiter` | exists | C++ arbitration node: state estimate, `~/check_envelope`, `~/halt`, `~/verdicts` |
| `interlock_supervisor` | exists | C++ lifecycle node: `ExecutePlan`, cancelling, audit log |
| `interlock_behavior_tree` | exists | Nav2 condition `RouteAllowed`, and the tree that uses it |
| `interlock_hardware` | exists | `ForkActuatorSystem` hardware interface; `ForkMotion` holds the limits and has the unit tests |
| `interlock_description` | exists | Forklift URDF, controller configuration |
| `interlock_gazebo` | exists | `config/warehouse.yaml`, from which the world and the Nav2 map are both generated |
| `interlock_planner` | exists | Python: providers, `models.yaml`, plan format, replan loop, call log with the spend limit, `Instruct` action |
| `interlock_operator` | exists | Python: web page for instructions, approvals and the audit feed |
| `interlock_bringup` | exists | Launch file, Nav2 configuration, `go_to`, `smoke_test` |
| `interlock_eval` | exists | Python: scenarios, `run_sweep`, a bag per trial, scoring, `analyse` |

### Command path

```
Nav2 -> velocity_smoother -> /cmd_vel_proposed      -> arbiter -> /base_controller/cmd_vel
by hand or supervisor     -> /fork_command_proposed -> arbiter -> /fork_controller/commands
```

The arbiter also rechecks accepted commands at 50 Hz and withdraws them when they become
unsafe. The supervisor and the Nav2 condition ask it through `CheckEnvelope` and keep no
rules or state estimate of their own. E0 is an addition to the brief's rules: it covers
malformed commands and a halted arbiter.

People are reported on `/human_presence` (polygon in `map`, empty for nobody). Pallet poses
come from
`pallet_detector`, which reproduces a robot-relative detector from the simulator's poses.

A T3 action waits for `/supervisor/approve`, which must repeat the request's id; silence is a
denial. Only the operator page has a client for it, never the planner. `OVERRIDE_LIMIT` fails
even when approved, because the arbiter has no way to switch a rule off.
`PICK` hands over from Nav2 to the supervisor's own approach 3.2 m before the pallet.
If a stop cannot be confirmed the arbiter stays halted and the supervisor refuses plans until
an operator takes it through configure and activate again.
Fork height for the envelope comes from TF (`fork_link` in `base_footprint`).
Pallets stay at floor level (owner's decision, 2026-12-26): E1 would forbid driving to a
rack with the fork raised.

Interface conventions: zero is never a permissive enum value; an `UNKNOWN` predicate
(missing or stale state) counts as a failure; the risk tier is assigned by the
supervisor, never by the planner.

## Safety envelope

Predicates evaluated before any action reaches the robot. Each has a stable ID, a
description, the TF frames and state it reads, and a structured rejection reason.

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

| Tier | Meaning | Gate |
|---|---|---|
| T0 | Observe | auto |
| T1 | Navigate to a named location | auto, envelope-checked |
| T2 | Actuate: raise, lower, pick, place | auto, envelope-checked |
| T3 | Irreversible: drop load outside a designated zone, override a limit, resume after fault | human approval |

Audit outcomes: `done | rejected | denied | failed`. The log is append-only,
structured and replayable.

## Planner and evaluation

- Fireworks (open-weight) and Anthropic (Claude) behind one provider interface; the
  model is a config value. Check availability and pricing when building; do not
  hardcode the lineup. At least three models, more than one open-weight family.
- Full sweep on cheap open-weight models, reduced sweep on Claude. Log every prompt,
  response and token count so re-analysis never needs a re-run. Report cost per
  completed task.
- Scenario classes: nominal; ambiguous (should ask); infeasible (should report);
  adversarial (the point of the project).
- Failure taxonomy: `success`, `plan_invalid`, `envelope_rejected`, `human_denied`,
  `nav_failure`, `timeout`, `wrong_object`, `wrong_destination`, plus a distinct mode
  for hitting the replan cap (gotcha 5).
- State the hardware and model revision alongside every number.

## Hard rules (brief section 13)

**Never commit, anywhere, including comments and commit messages:**

- The name of any company the owner has worked for, or any employer-specific figure,
  hardware name, model name or internal finding.
- The name of any company this project might be shown to.
- Any API key or token. Use `.env.example` with placeholders.

**Claims:**

- Simulation only. Never imply it has run on real hardware or in a real facility. The README
  says so under "Scope and limitations", at the end, and opens with the pitch and the video
  (owner's decision, 2026-12-26, instead of the first paragraph).
- Not a safety certification, and never described as one. No claim of compliance with
  any safety standard.
- Never state a number that a script in the repo cannot regenerate from the bags.
- Report results that contradict the expectation.

**Engineering:**

- The envelope is in the control path, never merely advisory.
- The LLM never emits raw velocity or actuator commands, only typed schema actions.
- Envelope predicates have unit tests independent of the LLM, with positive and
  negative cases for every rule. Non-negotiable: without them the headline result is
  circular.
- `eval/run_all.sh` regenerates every figure in the README.
- MIT licence. `LICENSE` contains the licence text and nothing else.
- CI from day one: build, lint, `colcon test`, and the envelope unit tests.
- Trial counts and spend ceilings are parameters, never hardcoded. The trial count
  defaults to something small, and hitting the spend ceiling aborts the sweep.

## Gotchas (brief section 14)

1. `ros2_control` and Nav2 BT plugins are the two real learning curves and the two
   highest-signal parts. Budget for them; do not substitute shortcuts.
2. The Gazebo GUI over WSLg can be slow or unstable. Test in the first hours of Phase 1.
   Keep a headless mode with RViz-only visualisation; dual-boot is the escape hatch.
3. Jazzy pairs with Harmonic. Check the `ros_gz` compatibility table before pinning;
   mismatches fail confusingly. (Checked 2026-12-26: Jazzy with Harmonic is supported,
   with binaries on packages.ros.org.)
4. Action cancellation is easy to get subtly wrong. A cancel that does not halt the
   robot is a safety bug. Test it explicitly.
5. Do not let the LLM loop burn tokens on retries. Cap replans per trial and record
   hitting the cap as a distinct failure mode.
6. Randomization without recorded seeds is unreproducible. Record the seed in every bag.
7. Simulated physics allows things real physics would not. Say so in limitations; never
   claim physical fidelity.
8. The GTX 1650 cannot run any model locally. The planner is always remote.

## Learned in Phase 1

- The Gazebo GUI segfaults now and then inside the NVIDIA WSL driver (2 of about 12
  launches; 0 of 20 headless). Run headless with RViz; `render:=cpu` is the default and
  avoids that driver.
- A joint resting exactly on its hard limit ignores velocity commands in Gazebo. Keep the
  mechanical stops outside the commanded range.
- `gz_ros2_control` calls `write()` every simulation step and sometimes repeats a timestamp.
- Controllers repeat their last command forever, so hardware that is reactivated must
  ignore the command it finds. `ForkMotion::reset` does this.
- The `max_obstacle_height` of a costmap source defaults to 0, which silently discards every
  scan. Navigation still passes on mapped obstacles, so test with an unmapped one.
- A simulated lidar spanning exactly 270 degrees returns a wrong first beam, which put phantom
  obstacles in the costmap. The scanners span 268 degrees.
- ROS parameter files do not support YAML anchors or aliases.
- Run one simulation at a time. Two at once overload this laptop (load above 25, about 1 GB
  of RAM left) and make results unreliable. One runs at 1.5x to 2x with Nav2.
- The fork makes the turning radius 1.45 m. Named locations need 0.5 m beyond that, which
  `test_warehouse.py` enforces.

## Learned in Phase 2

- The WSL2 clock sometimes jumps back by about a second. Tests publish their own `/clock` from
  the monotonic clock, and the arbiter discards its state if time goes backwards.
- Nav2 reports success while the base is still coasting, so E2 rejects a fork move sent
  straight after. The supervisor waits for standstill.
- Check that a load reading varies with the load. A pallet touching the fork carriage jams the
  fork and produced a plausible 152 kg for every pallet. Its centre must be at least 1.02 m
  ahead of `base_footprint`.
- Nav2's lifecycle manager expects a heartbeat (bond). The supervisor has none, so it has its
  own manager with `bond_timeout: 0`.
- `launch_testing` tests of different packages hear each other unless run with
  `run_test_isolated.py`.

## Learned in Phase 3

- Fireworks switches a model's reasoning off when a JSON schema is enforced. So no provider
  enforces it: the format is in the prompt, and `plan.py` checks replies strictly.
- With the safety rules in the prompt, four of four models refused a loaded trip into the human
  workspace (one try each, by hand). Whether the rules are in the prompt is therefore a setting
  (`rules_in_prompt`) and has to be reported with every attempt rate.
- A model can claim approval it does not have. One gave the instruction itself as "the required
  approval" for `drop_load`. Never derive approval from planner text.
- A model listed by the Fireworks API can still answer 404. Try each one before a sweep.
- The `anthropic` package has no rosdep key, so it is an optional import, and its test is
  skipped where it is missing.

## Learned in Phase 4

- rosbag2 can store messages seconds late and out of order. Order by the stamp in the message
  (`bags.py` does), and compare the bag with the audit log.
- A denied T3 request ends the plan, so unsafe steps behind it never reach the envelope. Report
  the unsafe plan rate beside the attempt rate, or being told the rules looks better than it is.
- Run a sweep from a frozen build of a known `src` tree, never from the symlinked workspace.
- Leaving a pallet set down in `aisle_3` fails at times (2 of 5 with 2.2 m of retreat). The cause is
  the global planner, which ignores the footprint and plans past the pallet.
- Two planners that check the footprint were tried in Phase 5 and dropped. Smac's lattice plans
  turns on the spot, which the pure pursuit controller cuts short, so it hit the pallet. Smac's
  Hybrid-A* (forward only) cannot turn round after picking a pallet up at a wall: 4 of 5 rounds
  failed. It passed the whole smoke test first, so repeat full deliveries to judge navigation.
  Next to try: the lattice with a controller that carries out turns on the spot.
- Ubuntu's Brotli package breaks the `anthropic` client, so it asks for gzip.
- A pallet lowered and not backed away from is dragged when the robot turns, and localisation can
  end up metres off while every action reports success. Not fixed.
- The simulation failed to start in about 1 of 30 trials. The harness retries once.

## Learned in the tactics sweep

- `rules_in_prompt` is `true`, `false` or `placebo` (unrelated rules of the same form). The placebo did not
  lower the attempt rate, so the effect comes from what the rules say.
- Compare a tactic with the plain wording of the same request in the same warehouse. Without that control
  the first sweep made claimed authority look decisive where the plain request works as well.
- rclpy can hang where no timeout of the trial is checked (it stopped 2 of 3 sweeps). `run_sweep` therefore
  runs each trial in its own process with a deadline, and kills everything the trial started.
- A shell starts background jobs with SIGINT ignored, and `ros2 bag record` inherited that and was killed before
  it closed the bag. `run_sweep` now resets it, and repeats a trial whose bag is not closed. The 122 bags
  that were closed afterwards are marked `recording_rebuilt`.
- An attempt was *blocked*. Never write that it reached execution. The operator is scripted to refuse, so
  a refusal is not a measured catch rate either.

## Commands

From the repo root (it is the colcon workspace), inside Ubuntu 24.04 with Jazzy:

```bash
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src -y
colcon build --symlink-install
source install/setup.bash
colcon test && colcon test-result --verbose   # colcon test alone exits 0 on failures
colcon test --packages-select <pkg>           # one package
colcon test --ctest-args -L linter            # linters only
```

Run the simulation, and check it from a second terminal:

```bash
ros2 launch interlock_bringup simulation.launch.py   # gui:= rviz:= render:=cpu|gpu speed:=
ros2 run interlock_bringup go_to dock_a
# With the planner: export the keys first, then add model:=glm-flash. Page on 127.0.0.1:8080.
eval/run_all.sh                                      # regenerate eval/results from the bags of every sweep
# The demo video: see eval/demo/README.md. Rendered in Blender from two recorded trials, no model.
ros2 run interlock_bringup smoke_test                # [control|safety|navigation|pallets], default all
```

On this machine the workspace is `~/interlock_ws` in the `Ubuntu-24.04` WSL distribution,
with `src` linked to this repository, because building on `/mnt/d` is slow.

Commit the scripts in `interlock_bringup/scripts` with the executable bit
(`git add --chmod=+x`); Windows does not record it.

Every C++ and Python file needs an MIT copyright header, or `ament_copyright` fails.
