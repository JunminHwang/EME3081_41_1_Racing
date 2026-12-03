# AGENTS.md — EME3081 ERP42 Racing

These repository-wide instructions apply to AI coding agents and human contributors. Read [README.md](README.md) for the full workflow, role boundaries, interfaces, and deployment instructions before editing.

## 1. Verify repository state first

- Run `git status --short`, `git branch --show-current`, `git fetch origin`, `git log -1 --oneline origin/main`, and `git ls-tree --name-only origin/main`.
- Preserve existing uncommitted changes. Stop and report if switching branches or merging could overwrite them. Do not stash, reset, clean, or force push without explicit authorization.
- The single-file migration is tracked by [PR #6](https://github.com/JunminHwang/EME3081_41_1_Racing/pull/6). If origin/main still contains legacy config.py, reference_path.py, path_planner.py, velocity_planner.py, vehicle_controller.py or build_student.py, do not start new feature work. Report the pending migration. Read the integration branch for review only unless assigned integration work.
- After migration, start a fresh role-specific branch from the latest origin/main. Do not blindly merge old modular branches or copy entire files from them. Port only necessary, reviewed changes.
- Confirm the assigned role and task; read the entire student_controller.py and relevant tests before editing.

## 2. Single source of truth and ownership

After migration, **student_controller.py is the only production source file**. It is copied directly into the instructor's serial_gateway directory. Never recreate the deleted modules, build script, or dist output.

| Section | Owner | Symbols |
|---|---|---|
| 01 SHARED CONFIGURATION | Team/shared | WHEELBASE, MAX_STEER, TARGET_SPEED |
| 02 REFERENCE PATH GEOMETRY | Team/shared | ReferencePath, load_xy, clip, wrap |
| 03 PATH PLANNING | Path Planning | plan_path, check_planned_path, PP_*, _pp_* |
| 04 VELOCITY PLANNING | Velocity Planning | plan_velocity, VELOCITY_* |
| 05 VEHICLE CONTROL | Vehicle Control | StanleyBaseline, FRONT_OFFSET, CONTROL_DT, STEER_RATE, BASELINE_* |
| 06 CARLA ENTRY POINT AND LOGGING | Team/shared | make_controller, compute_control, main |

- Change only the assigned section and its private tuning parameters. Shared sections require team agreement.
- Apply minimal targeted patches. No wholesale rewrite, global formatting, unrelated refactoring, duplicate algorithms, or new external dependencies.
- Do not modify instructor gateway, _internal, runtime, batch scripts, maps, or reference_path.csv. Do not commit instructor files, local logs, datasets, or secrets.
- Tests and documentation may be edited only as needed for the assigned change; do not remove or weaken tests merely to pass.

## 3. Preserve interfaces and units

- `load_xy(filename)` returns ordered world-coordinate (x,y) tuples in metres.
- `plan_path(points, obstacles=None)` returns a new ordered closed-loop path; do not mutate input.
- `ReferencePath`: n points; s has n+1 entries including loop length; yaw in radians, kappa in 1/m; project returns (qx,qy,yaw,kappa,s,distance).
- `plan_velocity(path)` returns n finite, nonnegative speeds in m/s.
- `StanleyBaseline.step(x,y,yaw,speed)` returns (throttle,steer,brake) with bounds [0,1], [-1,1], [0,1]; avoid simultaneous throttle/brake.
- Preserve CARLA steering sign and normalization, `compute_control(state)` returning gateway.ControlCommand, and the ten-field self.last logging contract documented in README.
- Velocity planning and tracking must use the same final path. Handle the loop seam and avoid arbitrary map-specific assumptions.
- Keep the baseline speed cap unless the task explicitly requires tuning it. Use racing mode only under validated conditions. Report any path safety warning; do not proceed with unsafe paths.

## 4. Git and validation

- Use a new role branch (e.g. path-planning-single-v1, velocity-planning-single-v1, vehicle-control-single-v1). Keep other contributors' branches and changes intact.
- Run `python -m py_compile student_controller.py`, `python -m unittest discover -s tests -v`, `git diff --check`, and inspect `git diff -- student_controller.py` and `git status --short`.
- If Python is unavailable, report NOT RUN; do not claim success. CARLA tests are distinct from offline tests. Run actual simulator control only with user authorization.
- Stage only intended files, never git add .; commit, push, and open PR only within the user's authorization. Feature PRs target main; do not directly push or merge main without explicit team/user approval.
- Resolve conflicts by reviewing both changes, not whole-file ours/theirs. If uncertain, report the affected sections and stop rather than overwrite.
- Report role, branch, base SHA, changed section, parameter changes with units and rationale, exact tests with PASS/FAIL/NOT RUN, CARLA conditions/results if actually run, remaining risks, and commit/PR identifiers if created.

Follow README for detailed commands and the deployment procedure. A successful offline test is not proof of CARLA or final-map performance.
