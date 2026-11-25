# Restricted two-camera checkpoint experiment

`checkpoint_multicamera_experiment.py` supplies an experimental guard, camera
setup and synchronized observations for a controlled scenario. It permits only
an ego-mounted front and front-left RGB camera at VAD's mounting positions and
angles, reduced to 640×360. Its recipe marker is `experimental_cameras`; the
ordinary reconstruction API rejects this marker unless an experiment opts in.
The guard rejects extra cameras, missing cameras, walkers and unexpected
vehicles. It does not serialize camera internal state or support arbitrary
camera configurations, additional sensors, ScenarioRunner or policy state.

The feedback worktree's `probe_feedback_multicamera_checkpoint.py` uses this
module to record and independently reconstruct a controlled event with ten
pre-checkpoint frames. Consult that probe for the runnable workflow and its
measured result. Ten frames are chosen to cover the VAD agent's previous-control
cache length, not to assert a sufficient temporal model warm-up.
