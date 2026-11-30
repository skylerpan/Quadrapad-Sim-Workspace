[English](manual.md) | [繁體中文](manual.zh-TW.md) | 简体中文

# quadsim 单文件打包版：使用手册

本手册说明 quadsim 的打包版：一个自解压文件 `quadsim-<ver>-linux-<arch>.run`，不需要 Docker，也不用安装 ROS。源码 checkout 与 Docker 流程请看 [`usage.md`](usage.md)（繁体中文）。

## 1. 内容与要求

`.run` 文件内含 ROS 2 Humble（RoboStack）、MuJoCo、仿真器、场景构建工具、G23 控制器（`robotdog_control` 及其模型、ONNX Runtime）、livox `CustomMsg` 包，以及四个构建好的场景。

| 要求 | 内容 |
|---|---|
| 操作系统 | glibc 2.35 及以上的 Linux（Ubuntu 22.04 及以上） |
| 架构 | 与文件名相同。目前只验证过 `linux-aarch64`（Jetson、bare `ubuntu:22.04`、`debian:bookworm-slim`）；`linux-64` 与 Mac 真机尚未验证 |
| 磁盘 | 文件约 700 MB，解压后约 3.1 GB |
| GPU / 显示器 | 不需要；只有可选的 MuJoCo 窗口需要 X display |
| 网络 | 不需要；只有从 OpenStreetMap 构建场景时要联网 |

## 2. 快速开始

```bash
chmod +x quadsim-<ver>-linux-aarch64.run
./quadsim-<ver>-linux-aarch64.run tui      # 菜单界面；第一次启动会先解压（约半分钟）
```
选 **Run simulation**，保留默认值，按 `<Start>` 再按 `<Run>`。用浏览器打开 `http://<主机>:8755` 就能查看并操控机器人。按 Ctrl-C 停止仿真。

<img src="img/tui.gif" width="800" alt="TUI：Settings 表单、Run 表单、仿真启动、Build 表单">

*这段 GIF 是在源码 checkout 上录制的（Docker 后端）；打包版的菜单相同，命令则是直接运行。*

## 3. 功能一览

**机器人**
- G23 四足机器人，1 kHz，由内置的控制器驱动。行为模式：`rl_fcn`（平地行走）、`rl_him`（楼梯与崎岖地形）、`gait_mpc`。
- Ideal base：没有腿，直接跟随 `cmd_vel` 并贴着地形移动。开销小，适合测试导航。

**传感器**
- LiDAR：Livox Mid-360 型，10 Hz、每秒 200 000 点、每点带时间戳。以 `livox_ros_driver2/CustomMsg` 发布，也可以另外发布 `PointCloud2`（livox 或 velodyne 字段格式）。
- IMU：200 Hz，含噪声与 bias 随机游走。
- GNSS：模拟 u-blox ZED-F9P 或 ZED-F9R，10 Hz，可开 RTK，场景会遮挡天空，F9R 有 dead reckoning。见[第 7 章](#7-场景与-gnss)。
- 真值：odometry，以及可选的 `map → odom → base_link` TF。

**ROS 2 接口**（Humble、CycloneDDS；名称来自 `config/sim.yaml`，都可以改）

| 方向 | Topic | 内容 |
|---|---|---|
| 发布 | `/clock` | 仿真时间，200 Hz |
| 发布 | `/robot01/livox/lidar` | LiDAR，`CustomMsg`，10 Hz |
| 发布 | `/robot01/livox/points` | LiDAR，`PointCloud2`（默认关） |
| 发布 | `/robot01/livox/imu` | IMU，200 Hz |
| 发布 | `/robot01/gnss/fix` | `sensor_msgs/NavSatFix`，10 Hz |
| 发布 | `/robot01/gnss/fix_velocity` | `geometry_msgs/TwistWithCovarianceStamped`，ENU |
| 发布 | `/robot01/joint_states` | 12 个腿部关节（仅 G23） |
| 发布 | `/sim/ground_truth/odom` | 真值 odometry，50 Hz |
| 发布 | `/sim/events`、`/sim/map_cloud` | 仿真事件、地图点云 |
| 订阅 | `/robot01/cmd_vel` | 速度指令 |
| 订阅 | `/robot01/set_pose` | 瞬移机器人 |
| 订阅 | `/robot01/policy_mode` | `std_msgs/Int32`：0 = `rl_fcn`、1 = `rl_him`（G23） |

坐标系：`map`、`robot01/odom`、`robot01/base_link`、`robot01/laser`、`robot01/gnss_link`。

**Web viewer**（浏览器，8755 端口，默认开启）
- *Sim*：仿真时间、real-time factor、机身位置、LiDAR、GNSS 与地图状态。
- *Layers*：地图、LiDAR、规划路径、相机跟随、地图配色（OSM / Height / Plain）。
- *Teleop*：拖动机器人上的手柄，机器人就走过去；可设速度与转向上限；Stop。
- *Motion*（G23）：Stand / Walk / Lie down / Damping，以及 RL policy。
- *Reset*：Reset to spawn（回出生点）、Re-stand here（原地重新站立）。

**终端菜单（TUI）**
- Run simulation，或用 Run last 直接沿用上次的选择。
- Build scene：从地图文件（`.pcd` / `.bt` / `.ot`）、从 OpenStreetMap、合成斜坡，或在已有场景上加合成楼梯。
- Settings：ROS domain ID、DDS 配置文件、机器人 namespace、topic 与 frame 名称、具名配置（profile）。
- 每个操作执行前都会显示实际的命令。

**工具**
- `shell`：在同一套 ROS 与 DDS 环境里使用 `ros2` CLI 和内置的脚本。
- `config/sim.yaml` 的任何字段都可以在命令行用 `key=value` 覆盖。

## 4. 安装、运行、升级、卸载

```bash
./quadsim-<ver>.run [--reinstall] [--dds-config <xml>|none] [sim 参数...]   # 仿真器
./quadsim-<ver>.run shell [命令...]                                        # 打开 shell 或执行单条命令，例如 shell ros2 topic list
./quadsim-<ver>.run tui [--profile <名称>]                                 # 菜单界面
```
- **安装**：没有安装程序。第一次运行会解压到 `${QUADSIM_HOME:-~/.local/share/quadsim}/<ver>/`。解压中途被打断的话，下次运行会重做。
- **`--reinstall`** 会重新解压，必须放在第一个参数。在该版本里自建的场景会被删除。
- **升级**：直接运行新文件。每个版本解压到各自的 `<ver>` 目录，旧版本会保留，需要自己删除。自建的场景不会带到新版本。
- **卸载**：
  ```bash
  rm -rf ~/.local/share/quadsim     # 所有解压的版本，以及在里面构建的场景
  rm -rf ~/.config/quadsim          # TUI 配置
  ```

## 5. 菜单界面（TUI）

按键：Tab / Shift-Tab 与方向键移动，Enter 选择，空格键切换 `[X]` 复选框，PgUp / PgDn 滚动，Esc 取消。鼠标点击与滚轮都可用；要用鼠标选中文字时请按住 Shift。终端至少要 60x16。

| 菜单 | 内容 |
|---|---|
| **Run simulation** | Robot、Behaviour（G23）、Scene、Spawn、Map colour，以及下表的功能复选框。`<Start>` 显示命令，`<Run>` 开始运行 |
| **Run last** | 用上次的选择，直接到确认窗口 |
| **Build scene** | 见下方 |
| **Settings** | ROS domain ID、DDS config、Robot namespace、`<Topics...>`、`<Frames...>`、`<Profiles...>` |

Run 表单上的功能复选框：

| 复选框 | 效果 | 默认 |
|---|---|---|
| GNSS: RTK corrections（RTK 修正） | `gnss.rtk=true` | 关 |
| GNSS: sky always open (indoor scenes)（天空始终开阔，室内场景用） | `gnss.sky.mode=always` | 关 |
| Web viewer (browser, port 8755) | 取消勾选 = `--no-web` | 开 |
| MuJoCo window (needs an X display) | `--viewer` | 关 |
| Publish ground-truth TF（发布真值 TF） | `ros.publish_gt_tf=true` | 关 |
| Publish LiDAR as PointCloud2 | `ros.publish_pointcloud2=true` | 关 |
| Stair collision preset (pool 512, margin 0.4)（楼梯碰撞预设） | `robot.collision_pool=512 robot.collision_margin=0.4` | 楼梯场景默认开 |

场景列表上的标记：`[geo]` = 场景自带 GNSS datum，`[stairs]` = 有合成楼梯，`[vN: ideal base only]` = 旧格式场景，G23 不能用。

Spawn（出生点）：*Config default*（`config/sim.yaml`）、*Scene default*（场景自己的出生点），或具名出生点，例如 `gate`。

**Build scene**

| 来源 | 输入 | 备注 |
|---|---|---|
| From a map file（地图文件） | 地图（`.pcd` / `.bt` / `.ot`）、配方、名称 | 打包版没有 `Maps/` 文件夹：选 *Other file...* 后输入路径 |
| From OpenStreetMap | 中心点（`LAT LON` 或 streets.gl 网址）、半边长（10 到 5000 m）、可选要围绕的扫描场景、名称 | 第一次构建要联网；场景会带 `[geo]` 标记 |
| Synthetic slope（合成斜坡） | 坡度（0 到 45 度）、名称 | |
| Synthetic stairs on an existing scene（合成楼梯） | 基础场景、楼梯规格、名称 | |

新场景写到 `<ver>/app/scenes/`。名称与路径不能有空格或引号。

**Settings** 在按下 `<OK>` 时保存到 `~/.config/quadsim/tui/<profile>.json`（默认的 profile 是 `last`）。TUI 不会修改 `config/sim.yaml`，你改的名称是以命令行覆盖的方式传入。修改机器人 namespace 会一次把所有 `/robot01/...` 的 topic 与 frame 改名。

## 6. 命令行

```bash
./quadsim-<ver>.run                                              # 默认：G23、scenes/dp、web viewer 在 8755
./quadsim-<ver>.run --scene scenes/dp_bt_s16 robot.behavior=rl_him robot.collision_pool=512 robot.collision_margin=0.4
./quadsim-<ver>.run --scene scenes/dp robot.type=ideal ros.publish_gt_tf=true
./quadsim-<ver>.run --scene scenes/osm_tucheng spawn=null gnss.rtk=true      # 户外 GNSS 场景，用场景自己的出生点
./quadsim-<ver>.run --no-web --duration 60 --rtf 0               # 无界面、运行 60 秒仿真时间、全速
./quadsim-<ver>.run shell ros2 topic hz /robot01/livox/lidar
```

| 选项 | 含义 |
|---|---|
| `--scene <目录>` | 场景目录，相对于 `<ver>/app/` |
| `--config <yaml>` | 用另一份配置文件代替 `config/sim.yaml` |
| `--rtf <x>` | real-time factor；0 = 全速 |
| `--duration <秒>` | 仿真时间到就停；0 = 运行到 Ctrl-C |
| `--viewer` | 打开 MuJoCo 窗口（需要 X display） |
| `--no-web` | 不提供 web viewer |
| `key=value ...` | 配置覆盖，要放在所有 `--选项` 之后 |

## 7. 场景与 GNSS

**打包版附带的场景**

| 场景 | 内容 |
|---|---|
| `scenes/dp` | dp 大楼的扫描，0.2 m 体素；默认场景 |
| `scenes/dp_bt_s16` | 同一栋大楼，0.1 m，加上 16 cm 的合成楼梯；请搭配 `rl_him` 与楼梯碰撞预设 |
| `scenes/osm_tucheng` | 取自 OpenStreetMap 的街道与建筑物，半边长 1 km，自带 GNSS datum。它有自己的坐标系：命令行要加 `spawn=null`（TUI 会自动选 *Scene default*） |
| `scenes/osm_tucheng_dp` | 同一块 OpenStreetMap 区域围绕在 dp 扫描周围，使用 dp 的坐标系，自带 GNSS datum |

**GNSS 在这里如何工作。** GNSS 不是按场景开关的功能。接收机在每个场景都会工作，并发布 `/robot01/gnss/fix` 与 `/robot01/gnss/fix_velocity`。场景之间的差别有两点：

1. **Datum**（地图原点在地球上的位置）。带 `[geo]` 标记的场景有自己的 datum。其他场景都用 `config/sim.yaml` 的 `gnss.datum`，也就是 dp 大楼的真实位置。
2. **Fix。** 接收机会朝上对场景投射射线。在屋顶下看不到天空，就报告没有 fix，和真实接收机一样。

**哪些场景有 GNSS 功能**

| 场景 | 打包版附带 | Datum | 默认设置下的 fix | 用于 GNSS 测试 |
|---|---|---|---|---|
| `scenes/dp` | 是 | 配置文件（dp 的真实位置） | 默认出生点（室内）**没有 fix**；出生点 `gate`（室外）有 fix | 有限：在门口室外，或勾选 *sky always open* |
| `scenes/dp_bt_s16` | 是 | 配置文件（与 `dp` 同坐标系） | 默认出生点**没有 fix**；出生点 `gate` 有 fix | 有限，同 `dp` |
| `scenes/osm_tucheng` `[geo]` | 是 | 自带 | 场景出生点（开阔街道）**有 fix** | **是：户外 GNSS 场景** |
| `scenes/osm_tucheng_dp` `[geo]` | 是 | 自带，对齐 dp 扫描 | 默认出生点（dp 室内）**没有 fix**；出生点 `gate` 有 fix | **是：室内外切换** |
| 自建的 OpenStreetMap 场景，标记 `[geo]` | 否，要在 TUI 自建 | 自带，取自输入的中心点 | 开阔街道有 fix，靠近建筑物或在建筑物下会被遮挡 | 是 |
| 自己的地图文件 | 否，要在 TUI 自建 | 配置文件（dp 的位置） | 视屋顶而定 | 地图要在 dp 的坐标系，经纬度才有意义 |
| 合成斜坡 | 否，要在 TUI 自建 | 配置文件（dp 的位置） | 预期天空开阔 | 有 fix，但经纬度没有地理意义 |

附带的四行是在 bundle `20261130-3596856` 上实测的结果；其余各行是根据接收机的工作方式推得，没有实测。

总结：**户外 GNSS 请用 `scenes/osm_tucheng`；要从 dp 大楼室内走到街上，请用 `scenes/osm_tucheng_dp`。`scenes/dp` 与 `scenes/dp_bt_s16` 是室内扫描：它们会发布 GNSS，但只有在门口室外或勾选 *sky always open* 时才有 fix。**

**设置**

| 想要的效果 | TUI 复选框 | 覆盖 |
|---|---|---|
| 到处都有 fix，包括室内 | GNSS: sky always open (indoor scenes) | `gnss.sky.mode=always` |
| RTK 精度 | GNSS: RTK corrections | `gnss.rtk=true` |
| F9R dead reckoning（失去天空后保持 fix 20 秒） | 无 | `gnss.model=f9r` |
| 完全关闭 GNSS（仅限没有 `[geo]` 的场景） | 无 | `gnss.datum=null` |

| Fix 类型 | 条件 | 水平 sigma | `NavSatFix` status |
|---|---|---|---|
| `rtk_fixed` | 开 RTK，天空 >= 90 % | 0.01 m | 2 |
| `rtk_float` | 开 RTK，天空 >= 50 % | 0.3 m | 0 |
| `single` | 没开 RTK 且天空 >= 20 %，或开 RTK 且天空 20 到 50 % | 1.5 m | 0 |
| `dead_reckoning` | F9R，失去天空后 20 秒内 | 随时间变大 | 0 |
| 无 | 天空 < 20 % | 经纬度为 NaN | -1 |

Web viewer 的 *Sim* 面板有一行 GNSS 显示当前状态，例如 `no fix (sky 0%)` 或 `single 24.961228 121.422098 alt 132.8 ±1.50 m (sky 100%)`。

注意：天线位置（`gnss.mount_xyz`）与 datum 的高度目前是暂定值，不是实测值。

## 8. DDS 与网络

打包版使用 CycloneDDS。按下列顺序取第一个匹配的，启动器会打印最后用的是哪一个：

1. `--dds-config <xml>`，或 `--dds-config none` 使用 Cyclone 默认值（所有网卡开 multicast）
2. 环境变量 `CYCLONEDDS_URI`
3. `CYCLONEDDS_CONFIG=<app/conf/ 下的文件名>`
4. 内置的 `conf/cyclonedds.xml`

- **默认只走 loopback**：domain 1、关闭 multicast。同一台机器上的节点只要用 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`、`ROS_DOMAIN_ID=1` 和匹配的配置文件就能连上。要连到其他机器，请传入自己的 XML。
- `ROS_DOMAIN_ID` 默认是 1。XML 的 `<Domain Id>` 与它不同时，Cyclone 会静默忽略那份 XML；启动器会对此发出警告。
- TUI 始终传入 Settings 里保存的 DDS 选择，所以会覆盖你自己设置的 `CYCLONEDDS_URI`。
- `/clock` 由仿真器发布：**其他所有节点都要设 `use_sim_time:=true`**。

## 9. Mac 与其他 Docker 主机

同一个 `linux-aarch64` 文件可以通过 Docker Desktop 在 Apple silicon 的 Mac 上运行，不需要 build 镜像。把 `.run` 文件和随附的 `compose/` 文件夹复制过去，然后：

```bash
cd compose
docker compose up                                      # web viewer 在 http://localhost:8755
docker compose exec quadsim /opt/quadsim.run shell     # 在容器内使用 ros2 CLI
```
设置写在 `compose/.env`：`QUADSIM_RUN`（`.run` 的路径）、`QUADSIM_ARGS`、`QUADSIM_WEB_PORT`、`ROS_DOMAIN_ID`、`CYCLONEDDS_URI`、`CYCLONEDDS_CONFIG`。自己的 DDS XML 放在 `compose/dds/`，以 `/dds/<文件名>.xml` 指定。DDS 流量只留在容器内。

## 10. 限制与故障排查

| 现象 | 原因 / 处理 |
|---|---|
| `/robot01/gnss/fix` 的 status 是 -1、数值是 NaN | 机器人在室内：见[第 7 章](#7-场景与-gnss) |
| 其他节点看不到 topic | DDS 默认只走 loopback、domain 1：见[第 8 章](#8-dds-与网络) |
| 第二个 G23 仿真一启动就退出 | 控制器的 UDP 端口被占用。用默认端口时一台机器只能运行一个 G23 仿真；要运行第二个，请改 `ROS_DOMAIN_ID` 与匹配的 XML、`web.port`，以及四个 `robot.controller.motorcontrol.*` 端口 |
| web viewer 不在 8755 | 端口被占用，仿真器改用下一个；启动日志会显示网址 |
| 自建的场景不见了 | 场景放在 `<ver>/app/scenes/`；`--reinstall` 或换版本都不会保留。把场景文件夹复制过去，或重新构建 |
| TUI 没有列出地图文件 | 打包版没有 `Maps/`：选 *Other file...* |
| OSM 构建失败 | 某个场景名称第一次构建时要下载数据，需要联网 |
| "Enlarge the terminal to 60x16 or more" | 把终端窗口放大 |
| "[quadsim tui] needs a terminal" | TUI 不是在终端里启动的（例如经过管道或脚本） |
| 选了 G23 之后，场景列表里少了某个场景 | 场景是旧格式（`[vN: ideal base only]`）：重新构建场景，或改用 ideal base |

打包版不包含：`g2_deploy_rs` 控制器与 `Maps/` 原始地图。
