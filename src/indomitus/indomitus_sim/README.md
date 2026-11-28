# INDOMITUS SIM

Gazebo worlds and environment models shared by all simulations (rover, arm). Robots are spawned into a running world by their own `*_sim` packages.

Desktop-only: pulled in by `indomitus_desktop`, never by `indomitus_robot`, and excluded from rover deploys, so Gazebo never reaches the rover image.

`models/` is on `GZ_SIM_RESOURCE_PATH` through the `<gazebo_ros gazebo_model_path=.../>` export in `package.xml` (applied by `ros_gz_sim`'s `gz_sim.launch.py`), so worlds reference models as `model://<name>`.

## Git LFS

> ⚠️ **Important** Do this before working with simulation!

This package includes large mesh assets tracked with [Git LFS](https://git-lfs.github.com/). Install it once per machine before cloning/pulling, otherwise large mesh files will check out as tiny pointer stubs instead of the real content:

**Linux**
```bash
sudo apt update && sudo apt install git-lfs   
git lfs install
```

**Mac OS**
```bash
brew install git-lfs
```

If you already cloned the repo before installing Git LFS, pull the real files with:

```bash
git lfs pull
```

## Worlds & maps

| World | Map years | Resolutions |
|---|---|---|
| `mars_yard` | `2025`, `2026` | `low`, `medium`, `high` (2025 only; ignored for 2026) |
| `nav2_test_world` | - | - |

## `world.launch.py`

Gazebo + world only - no robots, bridges or controllers.

| Argument | Default | Description |
|---|---|---|
| `world` | `mars_yard` | Any `worlds/<name>.sdf`: `mars_yard`, `nav2_test_world`. |
| `map_year` | `2026` | `mars_yard` map year: `2025`, `2026`. |
| `map_resolution` | `high` | `mars_yard` (2025) mesh resolution: `low`, `medium`, `high`. Ignored for 2026/other worlds. |

**Example:**

```bash
ros2 launch indomitus_sim world.launch.py world:=nav2_test_world
ros2 launch indomitus_sim world.launch.py world:=mars_yard map_year:=2025 map_resolution:=low
```
