# Restricted navigation sensor experiment

`checkpoint_navigation_experiment.py` provides an experimental guard and
sensor setup for the controlled two-camera scenario plus one GNSS and one IMU
sensor. It records and validates the fixed sensor configuration, the default
feedback seeds (0 for GNSS and 1 for IMU), and the local leaderboard's noise
magnitudes. Speed is the signed forward projection used by the leaderboard,
sampled directly by the tick owner, rather than its threaded pseudo-sensor.

The experiment does not export sensor internals or make the ordinary
checkpoint coordinator accept sensors. The ordinary recipe validator rejects
the experimental navigation marker unless a dedicated experiment opts in.
The feedback worktree's `probe_feedback_navigation_checkpoint.py` tests the
recipe, synchronized observations, history and reconstruction; its README
states the limits and comparison tolerances.
