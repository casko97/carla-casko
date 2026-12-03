# Controlled TM mutation recording experiment

`checkpoint_tm_mutation_recorder.py` records operations explicitly routed through a single-threaded controlled caller. The optional `invoke` argument to `checkpoint_tm_lifecycle_experiment.apply_events` observes its spawn, autopilot registration/unregistration, lane-change setting, following-distance setting, optional speed setting and destruction calls. Each record includes ordered arguments, the simulation frame before and after the call, and the Python-visible result or exception. Spawn records include the returned actor ID and blueprint type; destroy records include its returned Boolean. TM/autopilot calls returning `None` mean only that the Python call returned without raising: they do not prove TM internal state or a server-side acknowledgement.

The recorder brackets each requested expert-control tick and records the requested control and operation index range. It does not own the tick, intercept the control RPC, record the initial setup, or discover operations issued by other clients or code paths. It rejects unexpected frame advances, a false destruction result, exceptions, owner-thread changes and incomplete ticks; an error can still leave partially mutated simulator state. Its in-memory trace is not crash-durable. Same-frame checks do not prove atomicity, observation of every mutation, or exact application order inside CARLA.

`derive_controlled_journal` validates the captured operation order, IDs, call arguments, successful destroy return and tick boundaries against the explicitly supplied controlled actor catalog and TM settings, and projects the records into the existing restricted lifecycle prefix schema. It validates the projection with that schema. It assumes complete caller ownership and is not a general benchmark replay journal. `replayable_journal` in the capture remains false. In particular, it does not capture initial actor creation and setup, actual applied-control responses, sensor queues, other actors, TM internals, contacts or ScenarioRunner state. Do not use it to bypass the production checkpoint guard.

## Controlled result, 2026-12-03

The dedicated-server experiment `probe_checkpoint_tm_mutation_recording.py` recorded a 21-tick Town02 close-following prefix without sensors or a policy. It logged six operations: spawn a second TM vehicle, enable autopilot, set lane change and following distance, disable the original vehicle's autopilot, and destroy it. The projection recovered the spawn at tick 6 and destruction at tick 13. It reproduced sampled vehicle, TM-control, traffic-light and weather state through the prefix, its boundary and a 60-tick stopped-ego continuation in a fresh episode on the same server. It used the local matching CARLA build with `-CheckpointFixedNoSleep`, fixed props, 0.05-second ticks and seed 0. The sample is restricted, includes no sensor streams or collision test, and is not proof of hidden-state equality.

The report, in-memory trace and projected journal are in `outputs/feedback_closed_loop/carla_mutation_recording_20261203/`. Failed probes write their partial observation records where possible; abrupt process termination need not do so. The probe reloads and mutates the world and must use an exclusively controlled disposable server.

```sh
python probe_checkpoint_tm_mutation_recording.py --port 58000 --tm-port 11670 \
  --confirm-dedicated-server --output-dir /path/to/new-output
```

Configure `PYTHONPATH` with the matching CARLA egg, example modules and script directory. A next step is to capture and validate initialization and applied-control response paths, then test explicit coverage of real benchmark provider and batch operations. ScenarioRunner concurrency and lifecycle ordering need their own design; wrapping one provider method is not complete capture.
