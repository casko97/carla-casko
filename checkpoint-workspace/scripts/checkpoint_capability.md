# Read-only reactive checkpoint preflight

`checkpoint_capability.inspect_checkpoint_capability(world)` reports the
current synchronous frame, map, settings, observed actor IDs, types, roles
and categories, plus known unsupported and unknown conditions for the
experimental **reactive traffic prefix** workflow. It only reads world state:
it never ticks, reloads, spawns, destroys or changes an actor, Traffic Manager,
settings or a checkpoint slot. It does not validate or capture a checkpoint.

The status is `inconsistent` if the frame advanced during inspection,
`unknown` if an actor enumeration/read failed, `unsupported` if a detected
condition is outside the workflow, and otherwise `unknown`. It never returns
`supported`: Traffic Manager registrations, controller configuration and
random state, the complete prefix, actor lifecycle, fixed props and weather,
contacts, ScenarioRunner state, build identity and ownership are not proven
by these read APIs. Some actor classes are listed without asserting their
semantics. Same-frame start and end checks do not prevent concurrent changes
within that frame. The caller must be the sole tick and mutation owner.

The CARLA actor list may be stale immediately after an actor is spawned. In the
first controlled test, newly spawned sensors did not appear in `get_actors()`
until the next tick, although the before/after frames matched. The report
therefore cannot prove an inventory is complete even on a stable frame. Tick
or otherwise synchronize the caller's own setup before inspecting, without
assuming that doing so proves atomicity. Sensor absence must never be treated
as permission to checkpoint.

To inspect an existing server without changing it:

```sh
PYTHONPATH=/path/to/carla.egg python checkpoint_capability_cli.py \
  --port 56000 --output /tmp/preflight.json
```

`probe_checkpoint_capability.py` is a separate **mutating test harness** that
requires `--confirm-dedicated-server`: it loads Town02, spawns two vehicles,
registers one with seeded TM, creates the six VAD cameras, overhead camera,
IMU and GNSS with the VAD sensor settings, and later destroys its actors.
The speedometer is a benchmark pseudo sensor, not a CARLA actor. The probe
checks actor IDs, frame and selected settings before and after inspection; it
does not listen to cameras, run VAD, capture or restore a checkpoint, or
validate pixel output. Never use the probe on a shared or production server.

On 2026-11-27, a source-built dedicated CARLA server with `-nullrhi` passed
all eight probe checks after ticking once to publish the newly spawned actors.
It saw two vehicles and nine CARLA sensors; the sensor-free scene was
`unknown` and the sensor-equipped scene was `unsupported` with reason
`sensors_outside_reactive_workflow`. Both inspections retained the same
frame, and the sensor-equipped inspection retained actor IDs and checked
settings. This establishes only the tested interface behavior. In particular,
it does not establish that VAD sensor streams or general checkpoint
reconstruction work. The live report predates the addition of the explicit
stale-actor-list warning to the returned limitations; the decision logic did
not change.
