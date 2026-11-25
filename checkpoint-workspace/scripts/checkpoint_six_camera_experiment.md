# Experimental six-camera checkpoint probe

`checkpoint_six_camera_experiment.py` adds a deliberately restricted camera
backend for controlled checkpoint experiments. Its six cameras match the VAD
agent's camera names, order, mounting poses, fields of view, and 1600×900
resolution. The backend accepts only that exact configuration. It reads the
synchronous CARLA frame from each camera and rejects skipped frames or
unexpected dimensions. Navigation sensor settings and values come from the
existing experimental navigation backend. None of this changes the production
checkpoint guard or enables Bench2Drive checkpoint capture.

`checkpoint_six_camera_probe.py` creates a scripted two-vehicle Town01 scene,
records an anchor and three continuation ticks, and saves lossless camera PNGs
and navigation and sampled state. Replay reloads a fresh world, recreates the
sensors, replays the source initialization prefix, checks the anchor boundary,
and repeats the continuation controls. It compares sampled state and
navigation, as well as RGB image error. It does not serialize camera internal
state, restore VAD, use ScenarioRunner, or establish general determinism. The
source and replay use the same dedicated server with separate world reloads.

```sh
python checkpoint-workspace/scripts/checkpoint_six_camera_probe.py capture \
  --port 55000 --tm-port 10500 --output /tmp/six-camera-source
python checkpoint-workspace/scripts/checkpoint_six_camera_probe.py replay \
  --port 55000 --tm-port 10500 --source /tmp/six-camera-source --output /tmp/six-camera-replay
```

Use the custom CARLA Python egg and GPU-rendered checkpoint server for these
commands. The helper is for short tests: full-resolution six-camera buffers and
training data exports need their own bounded-memory and persistence design.

## Controlled result (2026-11-25)

The anchor boundary and the sampled state and navigation of all four frames
matched exactly on the reloaded-world replay. Across the six cameras and four
frames, the mean absolute pixel error ranged from 0.338 to 1.232 on the 0–255
scale. These are four frames of one scripted scene, not evidence of general
visual, scenario, or policy determinism.
