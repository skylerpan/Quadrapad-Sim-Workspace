English | [繁體中文](manual.zh-TW.md) | [简体中文](manual.zh-CN.md)

# quadsim standalone bundle: user manual

This manual covers the packaged version of quadsim: one self-extracting file, `quadsim-<ver>-linux-<arch>.run`. It needs no Docker and no ROS installation. For the source checkout and the Docker workflow see [`usage.md`](usage.md) (Traditional Chinese).

## 1. What you get and what you need

The `.run` file carries ROS 2 Humble (RoboStack), MuJoCo, the simulator, the scene builder, the G23 controller (`robotdog_control`, its models and ONNX Runtime), the livox `CustomMsg` package and four ready-made scenes.

| Requirement | Value |
|---|---|
| OS | Linux with glibc >= 2.35 (Ubuntu 22.04 or newer) |
| Architecture | the one in the file name. Only `linux-aarch64` has been verified (Jetson, bare `ubuntu:22.04`, `debian:bookworm-slim`); `linux-64` and a real Mac have not |
| Disk | about 700 MB for the file, about 3.1 GB unpacked |
| GPU / display | not needed; only the optional MuJoCo window needs an X display |
| Network | not needed, except to build a scene from OpenStreetMap |

## 2. Quick start

```bash
chmod +x quadsim-<ver>-linux-aarch64.run
./quadsim-<ver>-linux-aarch64.run tui      # menus; the first start unpacks (about half a minute)
```
Choose **Run simulation**, keep the defaults, press `<Start>` and then `<Run>`. Open `http://<host>:8755` in a browser to watch and drive the robot. Stop the sim with Ctrl-C.

<img src="img/tui.gif" width="800" alt="The TUI: the Settings form, the Run form, the sim starting, and a Build form">

*The GIF was recorded from a source checkout (Docker backend); the bundle shows the same menus and runs the commands directly.*

## 3. Features

**Robots**
- G23 legged robot at 1 kHz, driven by the bundled controller. Behaviours: `rl_fcn` (flat-terrain walk), `rl_him` (stairs and rough terrain), `gait_mpc`.
- Ideal base: no legs, follows `cmd_vel` and hugs the terrain. It is light and suits navigation tests.

**Sensors**
- LiDAR: Livox Mid-360 style, 10 Hz, 200 000 points/s, per-point timestamps. Published as `livox_ros_driver2/CustomMsg`, and optionally as `PointCloud2` with the livox or velodyne field layout.
- IMU: 200 Hz, with noise and bias random walk.
- GNSS: a simulated u-blox ZED-F9P or ZED-F9R, 10 Hz, with optional RTK, sky blocking by the scene, and F9R dead reckoning. See [section 7](#7-scenes-and-gnss).
- Ground truth: odometry and, on request, the `map → odom → base_link` TF.

**ROS 2 interface** (Humble, CycloneDDS; names from `config/sim.yaml`, all can be renamed)

| Direction | Topic | Content |
|---|---|---|
| publish | `/clock` | sim time, 200 Hz |
| publish | `/robot01/livox/lidar` | LiDAR, `CustomMsg`, 10 Hz |
| publish | `/robot01/livox/points` | LiDAR, `PointCloud2` (off by default) |
| publish | `/robot01/livox/imu` | IMU, 200 Hz |
| publish | `/robot01/gnss/fix` | `sensor_msgs/NavSatFix`, 10 Hz |
| publish | `/robot01/gnss/fix_velocity` | `geometry_msgs/TwistWithCovarianceStamped`, ENU |
| publish | `/robot01/joint_states` | the 12 leg joints (G23 only) |
| publish | `/sim/ground_truth/odom` | ground-truth odometry, 50 Hz |
| publish | `/sim/events`, `/sim/map_cloud` | sim events, the map as a point cloud |
| subscribe | `/robot01/cmd_vel` | velocity command |
| subscribe | `/robot01/set_pose` | teleport the robot |
| subscribe | `/robot01/policy_mode` | `std_msgs/Int32`: 0 = `rl_fcn`, 1 = `rl_him` (G23) |

Frames: `map`, `robot01/odom`, `robot01/base_link`, `robot01/laser`, `robot01/gnss_link`.

**Web viewer** (browser, port 8755, on by default)
- *Sim*: sim time, real-time factor, base position, LiDAR, GNSS and map status.
- *Layers*: map, LiDAR, planned path, follow-robot camera, map colour (OSM / Height / Plain).
- *Teleop*: drag the handle on the robot to walk it there; speed and turn limits; Stop.
- *Motion* (G23): Stand / Walk / Lie down / Damping, and the RL policy.
- *Reset*: Reset to spawn, Re-stand here.

**Terminal menus (TUI)**
- Run simulation, or Run last with the previous choices.
- Build scene from a map file (`.pcd` / `.bt` / `.ot`), from OpenStreetMap, as a synthetic slope, or by adding synthetic stairs to a scene.
- Settings: ROS domain ID, DDS config, robot namespace, topic and frame names, named profiles.
- Every action shows the real command before it runs.

**Tools**
- `shell`: the `ros2` CLI and the bundled scripts in the same ROS and DDS environment.
- Any value in `config/sim.yaml` can be overridden on the command line as `key=value`.

## 4. Install, run, upgrade, remove

```bash
./quadsim-<ver>.run [--reinstall] [--dds-config <xml>|none] [sim args...]   # the simulator
./quadsim-<ver>.run shell [cmd...]                                         # a shell, or one command, e.g. shell ros2 topic list
./quadsim-<ver>.run tui [--profile <name>]                                 # the menus
```
- **Install**: there is no installer. The first run unpacks into `${QUADSIM_HOME:-~/.local/share/quadsim}/<ver>/`. An interrupted unpack is redone on the next run.
- **`--reinstall`** unpacks again. It must be the first argument. Scenes you built inside that version are deleted.
- **Upgrade**: run the new file. Each version unpacks into its own `<ver>` directory, and old versions stay until you delete them. Scenes you built are not carried over.
- **Remove**:
  ```bash
  rm -rf ~/.local/share/quadsim     # every unpacked version and the scenes built in them
  rm -rf ~/.config/quadsim          # TUI profiles
  ```

## 5. The menus (TUI)

Keys: Tab / Shift-Tab and the arrow keys move, Enter selects, Space toggles a `[X]` box, PgUp / PgDn scroll, Esc cancels. Mouse clicks and the wheel work; hold Shift to select text with the mouse. The terminal must be at least 60x16.

| Menu | What it offers |
|---|---|
| **Run simulation** | Robot, Behaviour (G23), Scene, Spawn, Map colour, and the feature boxes below. `<Start>` shows the command; `<Run>` starts it |
| **Run last** | the previous selection, straight to the confirm window |
| **Build scene** | see below |
| **Settings** | ROS domain ID, DDS config, Robot namespace, `<Topics...>`, `<Frames...>`, `<Profiles...>` |

Feature boxes on the Run form:

| Box | Effect | Default |
|---|---|---|
| GNSS: RTK corrections | `gnss.rtk=true` | off |
| GNSS: sky always open (indoor scenes) | `gnss.sky.mode=always` | off |
| Web viewer (browser, port 8755) | off = `--no-web` | on |
| MuJoCo window (needs an X display) | `--viewer` | off |
| Publish ground-truth TF | `ros.publish_gt_tf=true` | off |
| Publish LiDAR as PointCloud2 | `ros.publish_pointcloud2=true` | off |
| Stair collision preset (pool 512, margin 0.4) | `robot.collision_pool=512 robot.collision_margin=0.4` | on for stair scenes |

Scene tags in the list: `[geo]` = the scene has its own GNSS datum, `[stairs]` = synthetic stairs, `[vN: ideal base only]` = an old scene format that the G23 cannot use.

Spawn: *Config default* (`config/sim.yaml`), *Scene default* (the scene's own spawn), or a named spawn such as `gate`.

**Build scene**

| Source | Inputs | Notes |
|---|---|---|
| From a map file | map (`.pcd` / `.bt` / `.ot`), recipe, name | the bundle has no `Maps/` folder: choose *Other file...* and type the path |
| From OpenStreetMap | centre (`LAT LON` or a streets.gl URL), half side in m (10 to 5000), optional scan to lay it around, name | needs a network the first time; the scene gets a `[geo]` tag |
| Synthetic slope | incline angle (0 to 45 deg), name | |
| Synthetic stairs on an existing scene | base scene, stair spec, name | |

New scenes are written to `<ver>/app/scenes/`. Names and paths may not contain spaces or quotes.

**Settings** are saved to `~/.config/quadsim/tui/<profile>.json` when you press `<OK>` (the default profile is `last`). `config/sim.yaml` is never edited: the TUI passes your names as command-line overrides. Changing the robot namespace renames every `/robot01/...` topic and frame at once.

## 6. Command line

```bash
./quadsim-<ver>.run                                              # default: G23 on scenes/dp, web viewer on 8755
./quadsim-<ver>.run --scene scenes/dp_bt_s16 robot.behavior=rl_him robot.collision_pool=512 robot.collision_margin=0.4
./quadsim-<ver>.run --scene scenes/dp robot.type=ideal ros.publish_gt_tf=true
./quadsim-<ver>.run --scene scenes/osm_tucheng spawn=null gnss.rtk=true      # outdoor GNSS scene, at the scene's own spawn
./quadsim-<ver>.run --no-web --duration 60 --rtf 0               # headless, 60 s of sim time, as fast as possible
./quadsim-<ver>.run shell ros2 topic hz /robot01/livox/lidar
```

| Option | Meaning |
|---|---|
| `--scene <dir>` | scene directory, relative to `<ver>/app/` |
| `--config <yaml>` | another config file instead of `config/sim.yaml` |
| `--rtf <x>` | real-time factor; 0 = as fast as possible |
| `--duration <s>` | stop after this much sim time; 0 = run until Ctrl-C |
| `--viewer` | open the MuJoCo window (needs an X display) |
| `--no-web` | do not serve the web viewer |
| `key=value ...` | config overrides, after all `--options` |

## 7. Scenes and GNSS

**Scenes in the bundle**

| Scene | Content |
|---|---|
| `scenes/dp` | the dp building, scanned, 0.2 m voxels; the default |
| `scenes/dp_bt_s16` | the same building at 0.1 m with synthetic 16 cm stairs; use `rl_him` and the stair collision preset |
| `scenes/osm_tucheng` | streets and buildings from OpenStreetMap, 1 km half side, with its own GNSS datum. It has its own frame: on the command line add `spawn=null` (the TUI picks *Scene default* for you) |
| `scenes/osm_tucheng_dp` | the same OpenStreetMap area laid around the dp scan, in dp's frame, with its own GNSS datum |

**How GNSS works here.** GNSS is not switched on per scene. The receiver runs in every scene and publishes `/robot01/gnss/fix` and `/robot01/gnss/fix_velocity`. Two things differ between scenes:

1. **The datum** (where the map origin is on Earth). A scene tagged `[geo]` carries its own. Every other scene uses `gnss.datum` in `config/sim.yaml`, which is the real location of the dp building.
2. **The fix.** The receiver casts rays up into the scene. Under a roof it sees no sky and reports no fix, as a real receiver would.

**Which scenes have GNSS**

| Scene | In the bundle | Datum | Fix with default settings | Use for GNSS |
|---|---|---|---|---|
| `scenes/dp` | yes | config (dp's real location) | **no fix** at the default spawn (indoors); a fix at spawn `gate` (outdoors) | limited: outdoors at the gate, or with *sky always open* |
| `scenes/dp_bt_s16` | yes | config (same frame as `dp`) | **no fix** at the default spawn; a fix at spawn `gate` | limited, as `dp` |
| `scenes/osm_tucheng` `[geo]` | yes | its own | **a fix** at the scene's spawn (open street) | **yes: the outdoor GNSS scene** |
| `scenes/osm_tucheng_dp` `[geo]` | yes | its own, aligned to the dp scan | **no fix** at the default spawn (inside dp); a fix at spawn `gate` | **yes: indoor to outdoor transitions** |
| an OpenStreetMap scene you build, tagged `[geo]` | no, build it in the TUI | its own, from the centre you enter | a fix in open streets, blocked near and under buildings | yes |
| your own map file | no, build it in the TUI | config (dp's location) | depends on the roof | positions are only meaningful if the map is in dp's frame |
| synthetic slope | no, build it in the TUI | config (dp's location) | open sky expected | a fix, but the coordinates mean nothing geographically |

The four bundled rows were measured on bundle `20261130-3596856`; the other rows follow from how the receiver works and were not measured.

In short: **use `scenes/osm_tucheng` for outdoor GNSS, and `scenes/osm_tucheng_dp` to walk from inside the dp building out to the street. `scenes/dp` and `scenes/dp_bt_s16` are indoor scans: they publish GNSS, but you get a fix only outdoors at the gate or with *sky always open*.**

**Settings**

| What you want | TUI box | Override |
|---|---|---|
| a fix everywhere, also indoors | GNSS: sky always open (indoor scenes) | `gnss.sky.mode=always` |
| RTK accuracy | GNSS: RTK corrections | `gnss.rtk=true` |
| F9R dead reckoning (holds a fix for 20 s after the sky is lost) | none | `gnss.model=f9r` |
| no GNSS at all (scenes without `[geo]` only) | none | `gnss.datum=null` |

| Fix type | When | Horizontal sigma | `NavSatFix` status |
|---|---|---|---|
| `rtk_fixed` | RTK on, sky >= 90 % | 0.01 m | 2 |
| `rtk_float` | RTK on, sky >= 50 % | 0.3 m | 0 |
| `single` | no RTK and sky >= 20 %, or RTK on and sky 20 to 50 % | 1.5 m | 0 |
| `dead_reckoning` | F9R, up to 20 s after sky loss | grows with time | 0 |
| none | sky < 20 % | latitude / longitude are NaN | -1 |

The web viewer's *Sim* panel shows the current state on its GNSS line, for example `no fix (sky 0%)` or `single 24.961228 121.422098 alt 132.8 ±1.50 m (sky 100%)`.

Note: the antenna position (`gnss.mount_xyz`) and the datum altitude are placeholders, not surveyed values.

## 8. DDS and networking

The bundle uses CycloneDDS. The first match wins, and the launcher prints which one it used:

1. `--dds-config <xml>`, or `--dds-config none` for Cyclone's defaults (multicast on every interface)
2. the environment variable `CYCLONEDDS_URI`
3. `CYCLONEDDS_CONFIG=<file name under app/conf/>`
4. the bundled `conf/cyclonedds.xml`

- **The default is loopback only**: domain 1, multicast off. Nodes on the same machine connect if they use `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, `ROS_DOMAIN_ID=1` and a matching config. To reach other machines, pass your own XML.
- `ROS_DOMAIN_ID` defaults to 1. If the XML's `<Domain Id>` differs from it, Cyclone silently ignores the XML; the launcher warns about this.
- The TUI always passes the DDS choice saved in Settings, so it overrides a `CYCLONEDDS_URI` you set yourself.
- The sim owns `/clock`: **every other node needs `use_sim_time:=true`**.

## 9. Mac and other Docker hosts

The same `linux-aarch64` file runs on an Apple silicon Mac through Docker Desktop. No image is built. Copy the `.run` file and the `compose/` folder that ships next to it, then:

```bash
cd compose
docker compose up                                      # web viewer on http://localhost:8755
docker compose exec quadsim /opt/quadsim.run shell     # ros2 CLI inside the container
```
Settings go in `compose/.env`: `QUADSIM_RUN` (path to the `.run`), `QUADSIM_ARGS`, `QUADSIM_WEB_PORT`, `ROS_DOMAIN_ID`, `CYCLONEDDS_URI`, `CYCLONEDDS_CONFIG`. Put your own DDS XML in `compose/dds/` and refer to it as `/dds/<file>.xml`. DDS traffic stays inside the container.

## 10. Limits and troubleshooting

| Symptom | Cause / what to do |
|---|---|
| `/robot01/gnss/fix` has status -1 and NaN | the robot is indoors: see [section 7](#7-scenes-and-gnss) |
| other nodes see no topics | DDS is loopback only on domain 1 by default: see [section 8](#8-dds-and-networking) |
| a second G23 sim exits at start | the controller's UDP ports are taken. One G23 sim per machine with default ports; for a second one change `ROS_DOMAIN_ID` with a matching XML, `web.port` and the four `robot.controller.motorcontrol.*` ports |
| the web viewer is not on 8755 | the port was busy and the sim took the next one; the start-up log shows the URL |
| the scenes I built are gone | they live in `<ver>/app/scenes/`; `--reinstall` or a new version does not keep them. Copy the scene folder across or build again |
| the TUI lists no map files | the bundle has no `Maps/`: choose *Other file...* |
| the OSM build fails | the first build of a scene name downloads data and needs a network |
| "Enlarge the terminal to 60x16 or more" | make the terminal window larger |
| "[quadsim tui] needs a terminal" | the TUI was started without a terminal (a pipe or a script) |
| a scene is missing from the list when the G23 is selected | the scene has an old format (`[vN: ideal base only]`): rebuild it or use the ideal base |

Not included in the bundle: the `g2_deploy_rs` controller and the `Maps/` source maps.
