# Development environment

- ROS 2 Humble on Ubuntu 22.04, in Docker
- Workspace in the container: `/opt/ws`; `src/` is mounted from the repository
- Docker installation, GPU, display, troubleshooting: [docker/README.md](../../docker/README.md)

## Images

| Image | Architecture | Used on | Container | Simulation, RViz |
|-------|--------------|---------|-----------|------------------|
| `dev` | AMD64 | laptop | `rover_dev` | yes |
| `prod` | ARM64 | Jetson | `rover_prod` | no |

- Stored in `ghcr.io/ucuspacerobotics/indomitus-rover-core`
- All versions, with ready `docker pull` commands: [Releases](https://github.com/UCUSpaceRobotics/indomitus-rover-core/releases)
- Tags:
  - `develop-dev`, `main-dev`: latest build of the branch
  - `<version>-dev`: a fixed version, e.g. `1.0.3-dev` (from `main`) or `1.0.4-dev.6-dev` (from `develop`)
  - `<branch>-dev`: any other branch, `/` becomes `-`
  - the same with `-prod` for the Jetson, plus `latest-prod`: latest build of `main`
  - `local-dev`, `local-prod`: built locally

## Start

From the root of the repository, `develop-dev` as an example:

```bash
cp docker/docker-compose.dev.example.yaml docker-compose.yaml  # once, adjust to your machine
docker pull ghcr.io/ucuspacerobotics/indomitus-rover-core:develop-dev
IMAGE_TAG=develop-dev docker compose up -d
docker exec -it rover_dev bash
```

In the container, build the workspace:

```bash
cd /opt/ws && colcon build --symlink-install && source install/setup.bash
```

- The container uses the code of the branch checked out on your machine
- Compose never pulls images itself: run `docker pull` again to update
- Without `IMAGE_TAG`, compose uses the locally built `local-dev` image (`docker compose build`)

## How images are built

- GitHub Actions: `publish_image.yaml`, details in [workflows.md](../software/workflows.md)
- `develop`, `main`: automatically, when a push changes `src/`, `docker/` or the workflow; creates a version and a release
- Other branches: manually, no version or release:
  1. Push the branch
  2. `gh workflow run publish_image.yaml --ref <branch>`, or Actions → *Publish Production And Development Images* → *Run workflow*
