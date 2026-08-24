# DAIB-Decision integration contract

## Ownership rule

- FAST-LIVO2 owns geometric degeneracy, odometry validity and LIO runtime.
- DAIB-Explorer owns frontier selection and goal lifecycle events.
- DAIB-Planner owns collision response, planning results and trajectory validity.
- PX4 owns flight-control state and hard failsafes.
- Supervisor owns process lifecycle and restart counters.
- DAIB-Decision owns cross-module freshness, task state, priority arbitration,
  goal authorization, action acknowledgement and recovery authorization.

No consumer may reinterpret a source metric as a competing authoritative
state. Local safety reflexes remain active even if Decision is unavailable.

## Time domains

`header.stamp` is the producer data time and is retained for trace analysis.
Decision liveness uses local monotonic wall receive time. A producer supplies a
relative `valid_for_s`; Decision does not compare an external sensor stamp with
wall time. Commands express ROS-time deadlines derived from relative durations,
while the core action tracker uses monotonic wall time.

## Session and sequence

Each producer assigns a monotonically increasing `session` identifier on
restart and a strictly increasing `sequence` within the session. Decision
rejects:

- lower sessions;
- duplicate or decreasing sequences in the same session;
- expired events;
- acknowledgements for a command other than the currently pending command.

`DaibModuleStatus` exports the shared fault-bit constants used by all native
producers. Producers report only states they own: FAST-LIVO2 reports geometric
degeneracy/runtime, Explorer reports goal lifecycle/readiness, and EGO reports
planning result/trajectory validity. Decision does not duplicate those
detectors.

## Goal authorization invariant

Execution is authorized only when:

```text
Explorer goal generation
= Decision authorized generation
= Bridge accepted generation
= Planner active generation
```

The legacy adapter does not close this invariant by itself. The Bridge and
Planner must consume `DaibDecisionCommand` and publish matching ACK/result
messages before production flight use.

## Safety limitation

The current repository implements the deterministic decision core and ROS
contract. The PX4 action adapter and process Supervisor are specified but not
yet implemented. `legacy_integration.launch` therefore defaults
`require_px4=false` and is for bag/SITL integration only, not flight.
