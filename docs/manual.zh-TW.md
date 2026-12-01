[English](manual.md) | 繁體中文 | [简体中文](manual.zh-CN.md)

# quadsim 單檔打包版：使用手冊

這份手冊說明 quadsim 的打包版：一個自解壓檔 `quadsim-<ver>-linux-<arch>.run`，不需要 Docker，也不用安裝 ROS。從原始碼 checkout 與 Docker 流程請看 [`usage.md`](usage.md)。

## 1. 內容與需求

`.run` 檔內含 ROS 2 Humble（RoboStack）、MuJoCo、模擬器、場景建置工具、G23 控制器（`robotdog_control` 與它的模型、ONNX Runtime）、livox `CustomMsg` 套件，以及四個建好的場景。

| 需求 | 內容 |
|---|---|
| 作業系統 | glibc 2.35 以上的 Linux（Ubuntu 22.04 以上） |
| 架構 | 與檔名相同。目前只驗證過 `linux-aarch64`（Jetson、bare `ubuntu:22.04`、`debian:bookworm-slim`）；`linux-64` 與 Mac 實機尚未驗證 |
| 磁碟 | 檔案約 700 MB，解壓後約 3.1 GB |
| GPU / 顯示器 | 不需要；只有選用的 MuJoCo 視窗需要 X display |
| 網路 | 不需要；只有從 OpenStreetMap 建場景時要連網 |

## 2. 快速開始

```bash
chmod +x quadsim-<ver>-linux-aarch64.run
./quadsim-<ver>-linux-aarch64.run tui      # 選單介面；第一次啟動會先解壓（約半分鐘）
```
選 **Run simulation**，保留預設值，按 `<Start>` 再按 `<Run>`。用瀏覽器開 `http://<主機>:8755` 就能觀看並操控機器人。按 Ctrl-C 停止模擬。

<img src="img/tui.gif" width="800" alt="TUI：Settings 表單、Run 表單、模擬啟動、Build 表單">

*這段 GIF 是在原始碼 checkout 上錄的（Docker 後端）；打包版的選單相同，指令則是直接執行。*

## 3. 功能一覽

**機器人**
- G23 四足機器人，1 kHz，由內附的控制器驅動。行為模式：`rl_fcn`（平地行走）、`rl_him`（樓梯與崎嶇地形）、`gait_mpc`。
- Ideal base：沒有腿，直接跟隨 `cmd_vel` 並貼著地形移動。負擔輕，適合測導航。

**感測器**
- LiDAR：Livox Mid-360 型，10 Hz、每秒 200 000 點、每點帶時間戳。以 `livox_ros_driver2/CustomMsg` 發佈，也可以另外發 `PointCloud2`（livox 或 velodyne 欄位格式）。
- IMU：200 Hz，含雜訊與 bias 隨機漫步。
- GNSS：模擬 u-blox ZED-F9P 或 ZED-F9R，10 Hz，可開 RTK，場景會遮蔽天空，F9R 有 dead reckoning。見[第 7 章](#7-場景與-gnss)。
- 真值：odometry，以及可選的 `map → odom → base_link` TF。

**ROS 2 介面**（Humble、CycloneDDS；名稱來自 `config/sim.yaml`，都可以改）

| 方向 | Topic | 內容 |
|---|---|---|
| 發佈 | `/clock` | 模擬時間，200 Hz |
| 發佈 | `/robot01/livox/lidar` | LiDAR，`CustomMsg`，10 Hz |
| 發佈 | `/robot01/livox/points` | LiDAR，`PointCloud2`（預設關） |
| 發佈 | `/robot01/livox/imu` | IMU，200 Hz |
| 發佈 | `/robot01/gnss/fix` | `sensor_msgs/NavSatFix`，10 Hz |
| 發佈 | `/robot01/gnss/fix_velocity` | `geometry_msgs/TwistWithCovarianceStamped`，ENU |
| 發佈 | `/robot01/joint_states` | 12 個腿部關節（僅 G23） |
| 發佈 | `/sim/ground_truth/odom` | 真值 odometry，50 Hz |
| 發佈 | `/sim/events`、`/sim/map_cloud` | 模擬事件、地圖點雲 |
| 訂閱 | `/robot01/cmd_vel` | 速度指令 |
| 訂閱 | `/robot01/set_pose` | 瞬移機器人 |
| 訂閱 | `/robot01/policy_mode` | `std_msgs/Int32`：0 = `rl_fcn`、1 = `rl_him`（G23） |

座標系：`map`、`robot01/odom`、`robot01/base_link`、`robot01/laser`、`robot01/gnss_link`。

**Web viewer**（瀏覽器，8755 埠，預設開啟）
- *Sim*：模擬時間、real-time factor、機身位置、LiDAR、GNSS 與地圖狀態。
- *Layers*：地圖、LiDAR、規劃路徑、相機跟隨、地圖配色（OSM / Height / Plain）。
- *Teleop*：拖曳機器人上的把手，機器人就走過去；可設速度與轉向上限；Stop。
- *Motion*（G23）：Stand / Walk / Lie down / Damping，以及 RL policy。
- *Reset*：Reset to spawn（回出生點）、Re-stand here（原地重站）。

**終端機選單（TUI）**
- Run simulation，或用 Run last 直接套用上次的選擇。
- Build scene：從地圖檔（`.pcd` / `.bt` / `.ot`）、從 OpenStreetMap、合成斜坡，或在既有場景上加合成樓梯。
- Settings：ROS domain ID、DDS 設定檔、機器人 namespace、topic 與 frame 名稱、具名設定檔（profile）。
- 每個動作執行前都會顯示實際的指令。

**工具**
- `shell`：在同一套 ROS 與 DDS 環境裡使用 `ros2` CLI 和內附的腳本。
- `config/sim.yaml` 的任何欄位都可以在命令列用 `key=value` 覆寫。

## 4. 安裝、執行、升級、移除

```bash
./quadsim-<ver>.run [--reinstall] [--dds-config <xml>|none] [sim 參數...]   # 模擬器
./quadsim-<ver>.run shell [指令...]                                        # 開 shell 或執行單一指令，例如 shell ros2 topic list
./quadsim-<ver>.run tui [--profile <名稱>]                                 # 選單介面
```
- **安裝**：沒有安裝程式。第一次執行會解壓到 `${QUADSIM_HOME:-~/.local/share/quadsim}/<ver>/`。解壓中途被打斷的話，下次執行會重做。
- **`--reinstall`** 會重新解壓，必須放在第一個參數。在該版本裡自建的場景會被刪掉。
- **升級**：直接執行新檔案。每個版本解壓到各自的 `<ver>` 目錄，舊版本會留著，要自己刪。自建的場景不會帶到新版本。
- **移除**：
  ```bash
  rm -rf ~/.local/share/quadsim     # 所有解壓的版本，以及在裡面建的場景
  rm -rf ~/.config/quadsim          # TUI 設定檔
  ```

## 5. 選單介面（TUI）

按鍵：Tab / Shift-Tab 與方向鍵移動，Enter 選取，空白鍵切換 `[X]` 勾選框，PgUp / PgDn 捲動，Esc 取消。滑鼠點擊與滾輪都有作用；要用滑鼠選取文字時請按住 Shift。終端機至少要 60x16。

| 選單 | 內容 |
|---|---|
| **Run simulation** | Robot、Behaviour（G23）、Scene、Spawn、Map colour，以及下表的功能勾選框。`<Start>` 顯示指令，`<Run>` 開始執行 |
| **Run last** | 用上次的選擇，直接到確認視窗 |
| **Build scene** | 見下方 |
| **Settings** | ROS domain ID、DDS config、Robot namespace、`<Topics...>`、`<Frames...>`、`<Profiles...>` |

Run 表單上的功能勾選框：

| 勾選框 | 效果 | 預設 |
|---|---|---|
| GNSS: RTK corrections（RTK 修正） | `gnss.rtk=true` | 關 |
| GNSS: sky always open (indoor scenes)（天空永遠開闊，室內場景用） | `gnss.sky.mode=always` | 關 |
| Web viewer (browser, port 8755) | 取消勾選 = `--no-web` | 開 |
| MuJoCo window (needs an X display) | `--viewer` | 關 |
| Publish ground-truth TF（發佈真值 TF） | `ros.publish_gt_tf=true` | 關 |
| Publish LiDAR as PointCloud2 | `ros.publish_pointcloud2=true` | 關 |
| Stair collision preset (pool 512, margin 0.4)（樓梯碰撞設定） | `robot.collision_pool=512 robot.collision_margin=0.4` | 樓梯場景預設開 |

場景清單上的標記：`[geo]` = 場景自帶 GNSS datum，`[stairs]` = 有合成樓梯，`[vN: ideal base only]` = 舊格式場景，G23 不能用。

Spawn（出生點）：*Config default*（`config/sim.yaml`）、*Scene default*（場景自己的出生點），或具名出生點，例如 `gate`。

**Build scene**

| 來源 | 輸入 | 備註 |
|---|---|---|
| From a map file（地圖檔） | 地圖（`.pcd` / `.bt` / `.ot`）、配方、名稱 | 打包版沒有 `Maps/` 資料夾：選 *Other file...* 後輸入路徑 |
| From OpenStreetMap | 中心點（`LAT LON` 或 streets.gl 網址）、半邊長（10 到 5000 m）、可選要圍繞的掃描場景、名稱 | 第一次建要連網；場景會帶 `[geo]` 標記 |
| Synthetic slope（合成斜坡） | 坡度（0 到 45 度）、名稱 | |
| Synthetic stairs on an existing scene（合成樓梯） | 基底場景、樓梯規格、名稱 | |

新場景寫到 `<ver>/app/scenes/`。名稱與路徑不能有空白或引號。

**Settings** 在按下 `<OK>` 時存到 `~/.config/quadsim/tui/<profile>.json`（預設的 profile 是 `last`）。TUI 不會改 `config/sim.yaml`，你改的名稱是以命令列覆寫的方式傳入。改機器人 namespace 會一次把所有 `/robot01/...` 的 topic 與 frame 改名。

## 6. 命令列

```bash
./quadsim-<ver>.run                                              # 預設：G23、scenes/dp、web viewer 在 8755
./quadsim-<ver>.run --scene scenes/dp_bt_s16 robot.behavior=rl_him robot.collision_pool=512 robot.collision_margin=0.4
./quadsim-<ver>.run --scene scenes/dp robot.type=ideal ros.publish_gt_tf=true
./quadsim-<ver>.run --scene scenes/osm_tucheng spawn=null gnss.rtk=true      # 戶外 GNSS 場景，用場景自己的出生點
./quadsim-<ver>.run --no-web --duration 60 --rtf 0               # 無介面、跑 60 秒模擬時間、全速
./quadsim-<ver>.run shell ros2 topic hz /robot01/livox/lidar
```

| 選項 | 意義 |
|---|---|
| `--scene <目錄>` | 場景目錄，相對於 `<ver>/app/` |
| `--config <yaml>` | 用另一份設定檔取代 `config/sim.yaml` |
| `--rtf <x>` | real-time factor；0 = 全速 |
| `--duration <秒>` | 模擬時間到就停；0 = 跑到 Ctrl-C |
| `--viewer` | 開 MuJoCo 視窗（需要 X display） |
| `--no-web` | 不提供 web viewer |
| `key=value ...` | 設定覆寫，要放在所有 `--選項` 之後 |

## 7. 場景與 GNSS

**打包版內附的場景**

| 場景 | 內容 |
|---|---|
| `scenes/dp` | dp 大樓的掃描，0.2 m 體素；預設場景 |
| `scenes/dp_bt_s16` | 同一棟大樓，0.1 m，加上 16 cm 的合成樓梯；請搭配 `rl_him` 與樓梯碰撞設定 |
| `scenes/osm_tucheng` | 取自 OpenStreetMap 的街道與建築物，半邊長 1 km，自帶 GNSS datum。它有自己的座標系：命令列要加 `spawn=null`（TUI 會自動選 *Scene default*） |
| `scenes/osm_tucheng_dp` | 同一塊 OpenStreetMap 區域圍繞在 dp 掃描周圍，使用 dp 的座標系，自帶 GNSS datum |

**GNSS 在這裡怎麼運作。** GNSS 不是逐場景開關的功能。接收機在每個場景都會運作，並發佈 `/robot01/gnss/fix` 與 `/robot01/gnss/fix_velocity`。場景之間的差別有兩點：

1. **Datum**（地圖原點在地球上的位置）。帶 `[geo]` 標記的場景有自己的 datum。其他場景都用 `config/sim.yaml` 的 `gnss.datum`，也就是 dp 大樓的真實位置。
2. **Fix。** 接收機會朝上對場景打射線。在屋頂下看不到天空，就回報沒有 fix，和真實接收機一樣。

**哪些場景有 GNSS 功能**

| 場景 | 打包版內附 | Datum | 預設設定下的 fix | 用於 GNSS 測試 |
|---|---|---|---|---|
| `scenes/dp` | 是 | 設定檔（dp 的真實位置） | 預設出生點（室內）**沒有 fix**；出生點 `gate`（室外）有 fix | 有限：在門口室外，或勾選 *sky always open* |
| `scenes/dp_bt_s16` | 是 | 設定檔（與 `dp` 同座標系） | 預設出生點**沒有 fix**；出生點 `gate` 有 fix | 有限，同 `dp` |
| `scenes/osm_tucheng` `[geo]` | 是 | 自帶 | 場景出生點（開闊街道）**有 fix** | **是：戶外 GNSS 場景** |
| `scenes/osm_tucheng_dp` `[geo]` | 是 | 自帶，對齊 dp 掃描 | 預設出生點（dp 室內）**沒有 fix**；出生點 `gate` 有 fix | **是：室內外切換** |
| 自建的 OpenStreetMap 場景，標記 `[geo]` | 否，要在 TUI 自建 | 自帶，取自輸入的中心點 | 開闊街道有 fix，靠近建築物或在建築物下會被遮蔽 | 是 |
| 自己的地圖檔 | 否，要在 TUI 自建 | 設定檔（dp 的位置） | 視屋頂而定 | 地圖要在 dp 的座標系，經緯度才有意義 |
| 合成斜坡 | 否，要在 TUI 自建 | 設定檔（dp 的位置） | 預期天空開闊 | 有 fix，但經緯度沒有地理意義 |

內附的四列是在 bundle `20261130-3596856` 上實測的結果；其餘各列是依接收機的運作方式推得，沒有實測。

總結：**戶外 GNSS 請用 `scenes/osm_tucheng`；要從 dp 大樓室內走到街上，請用 `scenes/osm_tucheng_dp`。`scenes/dp` 與 `scenes/dp_bt_s16` 是室內掃描：它們會發佈 GNSS，但只有在門口室外或勾選 *sky always open* 時才有 fix。**

**設定**

| 想要的效果 | TUI 勾選框 | 覆寫 |
|---|---|---|
| 到處都有 fix，包含室內 | GNSS: sky always open (indoor scenes) | `gnss.sky.mode=always` |
| RTK 精度 | GNSS: RTK corrections | `gnss.rtk=true` |
| F9R dead reckoning（失去天空後維持 fix 20 秒） | 無 | `gnss.model=f9r` |
| 完全關閉 GNSS（僅限沒有 `[geo]` 的場景） | 無 | `gnss.datum=null` |

| Fix 類型 | 條件 | 水平 sigma | `NavSatFix` status |
|---|---|---|---|
| `rtk_fixed` | 開 RTK，天空 >= 90 % | 0.01 m | 2 |
| `rtk_float` | 開 RTK，天空 >= 50 % | 0.3 m | 0 |
| `single` | 沒開 RTK 且天空 >= 20 %，或開 RTK 且天空 20 到 50 % | 1.5 m | 0 |
| `dead_reckoning` | F9R，失去天空後 20 秒內 | 隨時間變大 | 0 |
| 無 | 天空 < 20 % | 經緯度為 NaN | -1 |

Web viewer 的 *Sim* 面板有一行 GNSS 顯示目前狀態，例如 `no fix (sky 0%)` 或 `single 24.961228 121.422098 alt 132.8 ±1.50 m (sky 100%)`。

注意：天線位置（`gnss.mount_xyz`）與 datum 的高度目前是暫定值，不是實測值。

## 8. DDS 與網路

打包版使用 CycloneDDS。依下列順序取第一個符合的，啟動器會印出最後用的是哪一個：

1. `--dds-config <xml>`，或 `--dds-config none` 使用 Cyclone 預設值（所有網卡開 multicast）
2. 環境變數 `CYCLONEDDS_URI`
3. `CYCLONEDDS_CONFIG=<app/conf/ 底下的檔名>`
4. 內附的 `conf/cyclonedds.xml`

- **預設只走 loopback**：domain 1、關閉 multicast。同一台機器上的節點只要用 `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`、`ROS_DOMAIN_ID=1` 和相符的設定檔就能連上。要連到其他機器，請傳入自己的 XML。
- `ROS_DOMAIN_ID` 預設是 1。XML 的 `<Domain Id>` 與它不同時，Cyclone 會不聲不響地忽略那份 XML；啟動器會對此發出警告。
- TUI 一律傳入 Settings 裡存的 DDS 選擇，所以會蓋過你自己設的 `CYCLONEDDS_URI`。
- `/clock` 由模擬器發佈：**其他所有節點都要設 `use_sim_time:=true`**。

## 9. Mac 與其他 Docker 主機

同一個 `linux-aarch64` 檔可以透過 Docker Desktop 在 Apple silicon 的 Mac 上執行，不需要 build image。把 `.run` 檔和隨附的 `compose/` 資料夾複製過去，然後：

```bash
cd compose
docker compose up                                      # web viewer 在 http://localhost:8755
docker compose exec quadsim /opt/quadsim.run shell     # 在容器內使用 ros2 CLI
```
設定寫在 `compose/.env`：`QUADSIM_RUN`（`.run` 的路徑）、`QUADSIM_ARGS`、`QUADSIM_WEB_PORT`、`ROS_DOMAIN_ID`、`CYCLONEDDS_URI`、`CYCLONEDDS_CONFIG`。自己的 DDS XML 放在 `compose/dds/`，以 `/dds/<檔名>.xml` 指定。DDS 流量只留在容器內。

## 10. 限制與疑難排解

| 現象 | 原因 / 處理 |
|---|---|
| `/robot01/gnss/fix` 的 status 是 -1、數值是 NaN | 機器人在室內：見[第 7 章](#7-場景與-gnss) |
| 其他節點看不到 topic | DDS 預設只走 loopback、domain 1：見[第 8 章](#8-dds-與網路) |
| 第二個 G23 模擬一啟動就結束 | 控制器的 UDP 埠被占用。用預設埠時一台機器只能跑一個 G23 模擬；要跑第二個，請改 `ROS_DOMAIN_ID` 與相符的 XML、`web.port`，以及四個 `robot.controller.motorcontrol.*` 埠 |
| web viewer 不在 8755 | 埠被占用，模擬器改用下一個；啟動 log 會顯示網址 |
| 自建的場景不見了 | 場景放在 `<ver>/app/scenes/`；`--reinstall` 或換版本都不會保留。把場景資料夾複製過去，或重新建置 |
| TUI 沒有列出地圖檔 | 打包版沒有 `Maps/`：選 *Other file...* |
| OSM 建置失敗 | 某個場景名稱第一次建置時要下載資料，需要連網 |
| "Enlarge the terminal to 60x16 or more" | 把終端機視窗放大 |
| "[quadsim tui] needs a terminal" | TUI 不是在終端機裡啟動的（例如經過 pipe 或腳本） |
| 選了 G23 之後，場景清單裡少了某個場景 | 場景是舊格式（`[vN: ideal base only]`）：重建場景，或改用 ideal base |

打包版不包含：`g2_deploy_rs` 控制器與 `Maps/` 原始地圖。
