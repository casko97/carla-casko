# Separate-process experimental camera replay

`checkpoint_camera_process_replay.py` is a controlled experiment for one
rigid ego RGB camera and one reactive Traffic Manager vehicle in Town01. It is
not a generic simulator, sensor, ScenarioRunner or policy checkpoint.

`capture` selects a rolling checkpoint approximately five seconds before a
synthetic trigger, then saves the selected bytes, every applied continuation
control and sampled vehicle/control/traffic-light state, and the original camera
frames losslessly as PNG files in a ZIP. It also saves an original video and a
manifest of SHA-256 digests. `replay` validates the digests, recipe and frame
numbering before connecting to CARLA. It recreates the camera from the recipe,
replays the recorded initialization prefix and continuation controls, compares
state and raw camera frames, and writes a report and side-by-side real camera
footage. The manifest detects accidental corruption; it is not an authentication
mechanism.

Run the commands in separate Python processes against dedicated checkpoint
servers, preferably restarting the server for the second command. Both reload
and modify their server. Configure the matching CARLA Python egg and environment
as in the other checkpoint experiments:

```sh
python checkpoint-workspace/scripts/checkpoint_camera_process_replay.py capture \
  --port 47000 --tm-port 9700 --output /tmp/camera-source-new
python checkpoint-workspace/scripts/checkpoint_camera_process_replay.py replay \
  --source /tmp/camera-source-new --port 48000 --tm-port 9800 --output /tmp/camera-replay-new
```

Camera internal state, model state and model temporal observation history are
not serialized. Camera pixels may vary even when sampled vehicle state matches.
The original reconstruction API continues to reject experimental camera
recipes; this experiment uses a restricted local coordinator. Multiple sensors,
walkers, actor lifecycle changes and ScenarioRunner remain out of scope.

## Result (2026-11-25)

The capture and replay were run in separate Python processes on separately
started CARLA servers. The selected checkpoint was 5.95 seconds before the
synthetic trigger. The reconstructed boundary and sampled state trace matched
exactly over 199 frames. None of the raw RGB frames were byte-identical; mean
absolute component error was 0.208 on the 0–255 scale, with a maximum frame
mean of 0.568. This is one controlled run and does not establish policy or
sensor-state reconstruction.
