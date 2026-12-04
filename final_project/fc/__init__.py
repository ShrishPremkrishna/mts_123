# Pupper FC v1, the laptop package. Start at HANDOFF.md; the contract between modules is SPEC.md and core.py.
# One process (python -m fc.app): eye.py (overhead camera) or sim.py -> core.World -> brain.py -> core.Cmd ->
# link.py (signed UDP to each robot's Pi) or back into sim.py. app.py owns the loop and serves the UI (ui/);
# ops.py lists every operation; play.py is the match flow; runlog.py writes fc/runs/; ctl.py is the command-line
# client of the running app; robot/ is what runs on the Pi.
# There is no code here: importing the package alone has no side effects.
