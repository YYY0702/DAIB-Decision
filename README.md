# DAIB-Decision

DAIB-Decision is the deterministic task-level resilience layer for the DAIB
UAV stack. It consumes structured health and task events from FAST-LIVO2,
DAIB-Explorer, DAIB-Planner, PX4 and peer links, then emits one traceable action
according to the fixed priority:

```text
flight safety > localization availability > planning feasibility
              > task progress > exploration utility
```

It is a pure C++/ROS1 hierarchical rule state machine. It does not process raw
point clouds or images, recompute frontiers, optimize trajectories, run a
neural network/NPU/LLM, or infer indoor/outdoor mode.

## Implemented in this repository

- ordered `session/sequence` status ingestion and stale-message rejection;
- monotonic receive-time freshness checks;
- orthogonal mission, execution and health states;
- deterministic safety-priority event arbitration;
- goal-generation authorization;
- `NORMAL`, `CONSERVATIVE` and `OVERLOAD` profiles;
- action locks, acknowledgements and timeout escalation;
- ROS1 messages, node, configuration and a compatibility adapter for the
  current DAIB topics;
- standalone unit tests that do not require ROS.

The repository also provides `daib_supervisor_node`, an independent process
lifecycle executor. Decision first arbitrates a safe HOLD and then sends a
generation-independent `RECOVER_MODULE` command to Supervisor. The command
separates its executor (`target_source=SUPERVISOR`) from the module being
recovered (`affected_source=EXPLORER/PLANNER`). Supervisor owns the managed
`roslaunch` process groups, applies bounded exponential backoff, and reports
success only after a new producer session remains ready for the configured
shadow interval.

Recovery also closes the session-local goal identity boundary: an Explorer
restart resets the previously authorized generation, while a Planner restart
requests a fresh Explorer goal before trajectory execution resumes. A process
being alive is therefore not treated as sufficient evidence of task recovery.

Use `launch/supervisor.launch` instead of launching the managed Explorer and
Planner launch files separately. FAST-LIVO2 and sensor drivers are deliberately
excluded from transparent in-flight restart. The PX4 command executor remains
an explicit integration task; the compatibility adapter is not a substitute
for native structured status publishers in the source repositories.

## Standalone build and test

```bash
cmake -S . -B build-standalone -DDAIB_STANDALONE=ON
cmake --build build-standalone --parallel
ctest --test-dir build-standalone --output-on-failure
```

## ROS1 build

Place this repository in a catkin workspace `src` directory, then run:

```bash
catkin build daib_decision
source devel/setup.bash
roslaunch daib_decision decision.launch
```

To let DAIB-Decision own and recover the Explorer/Planner process groups, use
the combined launch instead of starting those two modules elsewhere:

```bash
roslaunch daib_decision decision_with_supervisor.launch
```

For current bag/chain compatibility without PX4:

```bash
roslaunch daib_decision legacy_integration.launch require_px4:=false
```

This mode converts the existing `/daib_slam/*`, `/daib_explorer/*` and
`/daib_ego/*` topics into the new status contract. Do not use it for flight;
production mode requires native Planner feedback, Bridge authorization ACK and
the PX4 safety adapter.

Mission progression remains explicit. For bag/SITL testing, publish operator
events rather than silently auto-arming or auto-starting:

```bash
rosrun daib_decision mission_event.py start
rosrun daib_decision mission_event.py takeoff_confirmed
```

## Main topics

| Topic | Type | Purpose |
|---|---|---|
| `/daib_decision/module_status` | `DaibModuleStatus` | periodic source health |
| `/daib_decision/event` | `DaibEvent` | goal, mission and fault edge events |
| `/daib_decision/command` | `DaibDecisionCommand` | unique task-level action |
| `/daib_decision/action_ack` | `DaibActionAck` | executor acknowledgement |
| `/daib_decision/planner_result` | `DaibPlannerResult` | generation-bound planner outcome and trajectory validity |
| `/daib_decision/state` | `DaibDecisionState` | traceable HFSM state |

See [docs/INTEGRATION_CONTRACT.md](docs/INTEGRATION_CONTRACT.md) for source
ownership, time-domain and recovery rules.
