---
date: 2026-10-30T03:22
tags: [cs123, workflow]
---
# Pupper foundation working agreement

`main` integrates coursework, reusable Pupper packages and final-project work.
`pupper-foundation` preserves the earlier engineering checkout. Consult the
selected release record for what has actually run on the robot.

For current **Pupper FC** work, the active integration checkout on this machine is
`/Users/shrish/workspace/cs123` (`main`). Run its session-status command and read its
project brief. This preserved checkout's November 4 checkpoint is historical and
must not assign current FC work; do not restart its old Lab 6/R6 next actions.

## Start with current state

Run `python3 foundation/scripts/session_status.py` from the checkout. It works
with standard Python on a fresh clone and reports missing machine-local setup.
For strict evidence verification, restore the pinned hardware archive and API
test environment, then run the same command with `--verify-inputs`. Read
`foundation/results/interruption-recovery.json` only if more detail is needed.
That compact file owns current activity, blockers, environment and next actions.
The archived recovery record and dated result reports are historical evidence,
not instructions to restart old work. Read only evidence relevant to the task.
`foundation/README.md` owns capability explanations; the hardware checklist owns
the next physical session procedure. Do not maintain another parallel status log.

## Keep the work narrow and useful

- One person/agent owns each changed file. Delegate concrete independent work;
  root integrates once authors freeze their sources. Agents do not commit or
  operate the robot unless root explicitly delegates that ownership.
- Coordinate with the teammate currently operating Pupper. One operator owns
  motion, camera configuration and service restarts for each test block.
  Keep credentials out of the repository, logs, tool output and artifacts.
- Use `.venv-api/bin/python` for API/course checks and `.venv/bin/python` for
  numerical work. The API path aliases the existing tested environment;
  `check_foundation.py` retains legacy discovery. Do not reinstall speculatively.
- Use the maintained staging/persistent-session commands in
  `foundation/HARDWARE_CHECKLIST.md`. Only explicit `start-native` initializes
  motors; prepare/status/app staging do not. Keep source/model identity separate
  from observed physical capability.
- Provider connections and Claude credential-store checks need the approved
  network/OS-access execution path in this app. A sandbox ConnectError or logged-out
  status is not evidence of a provider outage or absent account; verify once with
  the applicable approval before asking the user to reconfigure credentials.
- Before more training, name the hypothesis, comparison metric and stopping limit.
  Prioritize a repeatable floor baseline over broad new policy sweeps.
- Native integration checks must use the exact executable, names, configuration
  and message contract selected for the trial. Test inputs without motors first.
- Fix the smallest observed defect. Reuse current tools; do not introduce another
  wrapper, job framework or versioned staging directory without a concrete need.
- Run the tests affected by a change. Run a broader regression once sources are
  frozen, and repeat only after relevant changes or a new unresolved concern.
  For small isolated edits, use focused tests; run the full regression after
  integration in the actual checkout instead of repairing unrelated fixtures in
  partial copies. Test counts are software evidence, not native behavior.
- Keep tool output bounded: summarize counts, distinct values and short errors;
  preserve raw output in files. Use bounded subprocess timeouts and a fresh SSH
  connection for read-only recovery; do not spin on an unavailable robot.
- Do not use human supervision time for offline packaging, dependency discovery,
  large builds or tests that could have been completed without the robot.

## Robot, evidence and stopping

Follow the user's current authorization and the applicable course hardware rules.
Existing authorization does not need repeated permission questions; ask for actual
physical readiness/observations when the planned motion requires them. No motion
in an offline session, no automatic homing on reconnect, and no widened limits or
gains. Hardware initialization itself may home. Newly trained policies need the
applicable course approval before first hardware execution.

Preserve frozen trial inputs and complete outputs; source in `artifacts/` is
historical evidence, not the editable implementation. Current reusable hardware
helpers live in `foundation/hardware/`. Do not repackage edited inputs as if an
older passing run tested them. Missing remote output is a recovery task, not a
passed run. Before future long compute, demonstrate collection of one verified
checkpoint and keep collector health visible; preserve a complete final archive
before releasing that runtime. Periodic snapshots remain partial.

At a handoff, update current state with exact blocker, next action, active owners,
process/exit evidence and pending archives. Leave completed agents and schedules
idle unless the user asked for continuing work. A fresh session should resume in
minutes without rereading the entire conversation or launching anything.
