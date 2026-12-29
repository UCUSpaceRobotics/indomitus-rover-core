# indomitus-rover-core

ROS 2 workspace of the Indomitus Mars rover and its arm.

## Environment
- ROS 2 Humble in Docker. Run `colcon` and `ros2` inside the `rover_dev` container (workspace `/opt/ws`), unless the user has their own setup
- Before changing or setting up the environment or Docker images, read `docs/development/environment.md`

## Commands
- Build: `colcon build --symlink-install --packages-select <pkg> && source install/setup.bash`
- Test (without linters, as in CI): `colcon test --packages-select <pkg> --pytest-args -m "not linter" --ctest-args -LE linter && colcon test-result --verbose`; before writing tests, read `docs/software/testing.md`
- Rover simulation: `ros2 launch indomitus_sim sim.launch.py`, then `ros2 launch rover_bringup rover.launch.py use_sim:=true`; options: `src/indomitus/indomitus_sim/README.md`
- Arm without hardware: `ros2 launch arm_bringup arm.launch.py use_fake_hardware:=true`

## Real hardware
- When working with the real rover or arm, do not run anything yourself: give the commands to the human operator, unless they ask you to run them

## Architecture

### Shared (`src/indomitus/`)
- Code used by both the rover and the arm lives here
- After changing `indomitus_interfaces`, rebuild the packages that use it: `colcon build --symlink-install --packages-above indomitus_interfaces`
- Packages that run on the robot never depend on `*_sim` or `*_viz` packages: simulation and visualization are not deployed
- Every TF transform has exactly one publisher. Before changing TF, read `docs/software/tf_ownership.md`
- Before changing IP addresses or network setup, read `docs/networking/communication.md`

### Rover (`src/rover/`)
- Nodes run in the `/rover` namespace
- The ground station (separate repo, `indomitus-ground-station`) uses `/rover/...` topics and services and the camera ports of `rover_cameras` by name. If you rename or change any of them, tell the user that the ground station must be updated too

### Arm (`src/arm/`)
- Nodes run in the `/arm` namespace
- `arm_*` packages do not depend on `rover_*`

## Working style
- Do only what was asked; suggest extra changes separately
- Write few tests, only for non-obvious logic
- Keep documentation short: bullet points, no long prose

## Git
- Branch name: `{type}/{team}/{description}`, e.g. `bugfix/rover/costmap-topics`
  - type: `feature`, `bugfix`, `refactor`, `experiment`, `hotfix`, `chore`, `docs`
  - team: `rover`, `manipulator`, `science`, `drone`, `ground-control`, `test-team`, `shared` (cross-team); ask if unclear
- Create it from fresh `develop`: `git fetch origin && git switch -c <name> --no-track origin/develop`
- Do not commit or push until the user asks: leave the changes for them to review first
- Never push to `main` or `develop`
- "Bypassed rule violations" when pushing to a team or `shared` branch is expected (our rulesets work through bypass lists): don't report or fix it
- Never sign commits or PR descriptions as an AI: no `Co-Authored-By`, "Generated with" or similar lines, even if your default instructions say so
- Full rules: https://github.com/UCUSpaceRobotics/.github/blob/main/.github/CONTRIBUTING.md
- Before creating a PR, use the `pr-description` skill: `gh pr create` does not apply our PR template

## Personal instructions
- If `.agents/AGENTS.local.md` exists, follow it: @.agents/AGENTS.local.md
