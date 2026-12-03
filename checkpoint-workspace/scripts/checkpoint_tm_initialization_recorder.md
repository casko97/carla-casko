# Controlled initial actor and Traffic Manager recording

`checkpoint_tm_initialization_recorder.py` is an opt-in recorder for a controlled, single-threaded initialization sequence. Calls explicitly routed through it record the initial vehicle spawn specifications and returned actor IDs, types and attributes; TM synchronous-mode and seed calls; autopilot registration; and per-vehicle lane-change and following-distance configuration (with optional speed difference). The recorder checks the episode and simulation frame before and after each call, retains operation order, and marks itself failed on errors or frame changes. A call returning `None` only means the Python call did not raise; it is not proof of TM internal state or complete server-side effects. An error may leave partial mutations, and the trace is in memory rather than crash-durable.

The projection checks the captured sequence, actor identities, TM settings and types against the restricted initialization protocol and produces the initial specifications, source actor IDs and observed attributes. It depends on caller ownership and cannot prove that other clients or uninstrumented calls did not mutate the simulation. The actor attributes are read after spawning; they do not capture all blueprint, physics or hidden simulator state. This is not a general benchmark replay journal.

`probe_checkpoint_tm_initialization_recording.py` uses this recorder in a dedicated Town02 scene, then records lifecycle operations and acknowledged ego control batches with the related mutation recorder. It projects both sets of records and uses them to set up a fresh episode and replay the recorded prefix. It separately compares fixed props, selected artifact fingerprints, initial actor attributes and sampled physical, TM-control, traffic-light and weather state. World loading, fixed-prop preparation, weather, the acquisition of the TM object and source settings remain outside the initialization operation trace. The map, weather and fixed props are supplied separately by the experiment. Sensors, actual physics input, arbitrary actors, contacts, TM internals, policy and ScenarioRunner state are not restored. The normal benchmark capture guard remains in effect.

## Controlled result, 2026-12-03

The run under `outputs/feedback_closed_loop/carla_initialization_recording_20261203/` recorded seven initial operations for an expert and one TM vehicle, including seed 0. It then recorded six lifecycle operations and 21 acknowledged control batches in the prefix. Reconstructed initial actor attributes, sampled state through the prefix and at the boundary, and 60 continuation frames matched in a fresh episode on the same server. It used the local matching CARLA build, `-CheckpointFixedNoSleep`, 0.05-second fixed steps and fixed props. The sensor-free, non-contact scene is not a Bench2Drive route or policy rollout.

The run's `initialization_observations.json` is the recorded setup; `projected_initialization.json` was independently projected from that saved file after the run. `mutation_observations.json`, `projected_journal.json` and `report.json` contain the later recorded prefix and comparison. The actual probe now also writes the initialization projection during a run. Partial setup or mutation diagnostics are saved on failures where possible; abrupt termination and cleanup failures may prevent this.

## Running

Start the matching checkpoint-enabled build with `-CheckpointFixedNoSleep`, configure `PYTHONPATH` with its CARLA egg, example modules and script directory, and use an exclusively controlled disposable server and new output directory:

```sh
python probe_checkpoint_tm_initialization_recording.py --port 60000 --tm-port 11690 \
  --confirm-dedicated-server --output-dir /path/to/output
```

A next step is to identify and instrument benchmark-specific provider, batch, destruction and control paths without assuming that this controlled recorder intercepts them, and to measure overhead and coverage. ScenarioRunner concurrency and state reconstruction remain separate open problems.
