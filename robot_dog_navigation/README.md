# robot_dog_navigation

robot_dog 在 Isaac Sim 導航模式下的 ROS 2 端：TF、雷射地面過濾、slam_toolbox / AMCL、Nav2、RViz，以及評估腳本 `nav_eval`。

```bash
cd ~/dog_12dof_ws && source /opt/ros/jazzy/setup.bash
colcon build --symlink-install --packages-select robot_dog_description robot_dog_navigation
source install/setup.bash
```

## 導航

```bash
# 終端 1：Isaac Sim（MUJI 公寓；見 robot_dog_description/README.md「Isaac Sim 6.2 導航模式」；狗在客廳中央的原點、面向 +x 出發）
cd ~/IsaacLab && export OMNI_KIT_ACCEPT_EULA=yes
uv run --extra isaacsim python ~/dog_12dof_ws/robot_dog_description/isaac/robot_dog_nav_sim.py
# 終端 2：bridge + Nav2（一條指令；加 rviz:=true 會一起開 RViz）
ros2 launch robot_dog_navigation nav.launch.py                 # SLAM：邊建圖邊導航
ros2 launch robot_dog_navigation nav.launch.py slam:=False     # AMCL：用 maps/apartment.yaml 定位
```

| 參數 | 預設 | 說明 |
|---|---|---|
| `slam` | `True` | `True`：slam_toolbox；`False`：map_server + AMCL |
| `map` | `maps/apartment.yaml` | AMCL 模式的地圖 |
| `params_file` | `config/nav2_params.yaml` | |
| `rviz` | `false` | `true`：一起開 RViz |

用 `rviz:=true` 開 RViz 後，按工具列的 **Nav2 Goal**，在地圖上點一下並拖出方向，狗就會走過去。
AMCL 的初始位置設在原點；若 Isaac Sim 不是剛啟動（狗不在原點），先用 **2D Pose Estimate** 指定位置。
浴室（東南角）門口只有 0.8 m、裡面最寬 0.40 m，和膨脹半徑差不多，Nav2 多半規劃不進去；淋浴盤（5 cm）比 LiDAR 平面低，
地圖上沒有，硬送進去可能被絆到。

存圖（SLAM 模式繞完公寓後）與檢查：
```bash
ros2 run nav2_map_server map_saver_cli -f robot_dog_navigation/maps/apartment --ros-args -p save_map_timeout:=10.0
ros2 run robot_dog_navigation check_map robot_dog_navigation/maps/apartment.yaml
```
（不要加 `use_sim_time`；預設只等 `/map` 2 s，模擬慢時會存檔失敗，所以加長到 10 s。）

`check_map` 和 `maps/truth/` 的真值平面圖比對（由公寓的 mesh 切出來，見 robot_dog_description/README.md）：
- 對齊率：地圖的佔據格中，離 LiDAR 平面真值 0.10 m 內的比例，≥ 0.95；
- 覆蓋率：「狗走得到的空間看得見的真值表面」中，0.15 m 內有地圖佔據格的比例，≥ 0.80（牆的背面、家具內部不算）。

評估（Isaac Sim 要重新啟動，讓狗回到原點）：
```bash
ros2 run robot_dog_navigation nav_eval --slam            # 配 slam:=True
ros2 run robot_dog_navigation nav_eval                   # 配 slam:=False
ros2 run robot_dog_navigation nav_eval --extra-goal=0.4,2.7,0.0   # 多送一個到不了的目標：主臥床的中央（不計分）
```
依序送 `nav_goals.py` 的 5 個目標：客廳西側 → 主臥 → 次臥 → 餐廚東側 → 回到起點（兩個臥室門各穿過兩次）；
每個目標在身體高度範圍的真值上淨空 ≥ 0.5 m。每個目標用 Isaac Sim 的真值 `/odom_gt`
判定：0.25 m、0.3 rad 內、120 s（sim time）內、沒有跌倒。每個目標印一行 `[NAV]`（含當下的定位誤差與 sideways），
最後 `[NAV] PASS k/5`；5 個都通過才 exit 0。AMCL 模式會先檢查初始定位誤差（> 0.1 m 就重設一次初始位置）。

### 結果（公寓，v8 策略，RTX 5070 Ti 筆電，headless、`--no-camera`，即時率 0.61）

| 模式 | 結果 | 終點距離（m） | 定位誤差（m） | 用時（s） | sideways |
|---|---|---|---|---|---|
| SLAM | PASS 5/5 | 0.10 / 0.07 / 0.04 / 0.09 / 0.03 | 0.01 / 0.02 / 0.02 / 0.02 / 0.03 | 12.7 / 13.4 / 51.7 / 9.5 / 14.8 | 6% |
| AMCL | PASS 5/5 | 0.03 / 0.06 / 0.08 / 0.09 / 0.04 | 0.07 / 0.06 / 0.08 / 0.02 / 0.03（初始 0.022） | 11.6 / 14.1 / 33.8 / 9.5 / 14.8 | 4% |

- 地圖 `maps/apartment`（四扇門的門板拿掉後重新建的）：2347 個佔據格，對齊率 0.997、覆蓋率 0.945
  （有門板時是 1878 格、0.998 / 0.825：開著的門板擋住了牆）。
- 到不了的目標（主臥床的中央）：Nav2 約 40 s 後回報 FAILED，判 FAIL，程式正常結束。Nav2 有時會在最近的可達點回報
  SUCCEEDED，所以 Nav2 回報 SUCCEEDED 之後還要用真值檢查距離與角度；Nav2 回報失敗、被拒絕或逾時都直接判 FAIL。
- **SLAM 模式的已知問題**：從主臥去次臥時，兩間臥室之間的牆被床擋住、LiDAR 還沒看到，Nav2 會規劃穿過那片未知區域
  往東走；狗走到東側門框前看到牆，路線翻轉成穿過門口，MPPI 在門框前來回擺，脫困要 10 s 到超過 120 s
  （5 輪中 2 輪逾時）。AMCL 模式用完整地圖，沒有這個問題。

## 兩隻狗

同一個模擬裡放兩隻狗，各有一套 Nav2，共用 `maps/apartment.yaml` 定位，而且會互相避開（spec `2026-12-02-two-dogs-design.md`）。
第一隻的名稱和一隻狗時完全相同，所以 `gui`、`phone`、`chat` 照常控制第一隻；第二隻的 topic、Nav2 和 TF 都在 `/dog2/` 底下。

```bash
# 終端 1：模擬（兩隻都有相機）
cd ~/IsaacLab && uv run --extra isaacsim python ~/dog_12dof_ws/robot_dog_description/isaac/robot_dog_nav_sim.py --dogs 2
# 終端 2：兩套 Nav2（自動用定位模式）
ros2 launch robot_dog_navigation nav.launch.py dogs:=2
# 叫第二隻走（第一隻不加 --ns，或用 gui / phone / chat）
ros2 run robot_dog_navigation send_goal --ns dog2 -2.5 -0.3 180
```

- 第二隻出生在主臥室 (-1.5, 2.0)，面向客廳；它的 odom 以出生點為原點，AMCL 一開始就在出生點，不用手動設。
- **只支援定位模式**：`dogs:=2` 的 `slam` 預設就是 `False`，明確寫 `slam:=True` 會直接報錯（兩隻會各建一張地圖）。
- **互相避開**：LiDAR 在離地 0.31 m，狗身體最高 0.27 m，雷達互相掃不到。`peer_obstacles` 讀兩隻在地圖上的位置
  （`/tf` 和 `/dog2/tf` 的 `map → base_footprint`），給每隻發一份只有對方的虛擬雷達（`/peer_scan`、`/dog2/peer_scan`），
  兩個 costmap 和 `collision_monitor` 都看得到對方。拿不到對方的位置時：還沒收到過就當作沒有；收到過、超過 1 秒沒更新，
  就繞開它最後的位置，並在 log 提醒。
- 參數：一隻狗用 `config/nav2_params.yaml`（不變）；兩隻用 `nav2_params_dog1.yaml`、`nav2_params_dog2.yaml`，都由
  `config/make_nav2_params.py` 產生。
- RViz（`rviz:=true`）只顯示第一隻。

實測（2026-12-02，headless，兩隻都有相機，即時率 0.38～0.40，以 `/odom_gt`、`/dog2/odom_gt` 的真值判定）7/7：

| 檢查 | 結果 |
|---|---|
| 兩隻站 60 秒 | 都沒跌倒；兩隻的相機、LiDAR、IMU、joint_states、odom_gt 都有資料 |
| 兩套 Nav2 | AMCL 和真值相差 0.028 / 0.028 m；`/tf` 和 `/dog2/tf` 沒有對方的資料 |
| 同時去不同房間（次臥、客廳西側） | 都到達，離目標 0.06 / 0.03 m |
| 走同一條路交換位置 | 都到達，最近時中心相距 0.65 m，沒有跌倒 |
| 第二隻擋在主臥門口，叫第一隻穿過 | 第一隻在 0.91 m 外停下並回報失敗，沒有碰到 |
| `chat` 對第一隻說「去廚房」 | 第一隻離廚房 0.06 m；停在出生點的第二隻只動了 0.016 m |
| 關掉第二隻的 Nav2，叫第一隻走到它旁邊 | 第一隻走了 4.32 m，停在離第二隻 1.00 m 處；log 有「超過 1 秒沒更新」 |

一隻狗的回歸：topic 清單裡沒有 `dog2`、`peer`，`send_goal 2.6 2.0` 到達，即時率 0.50（有 Nav2）。

## 節點與參數

`bridge.launch.py`（`nav.launch.py` 會一起啟動，全部 `use_sim_time`）：

| 節點 | 輸入 | 輸出 |
|---|---|---|
| robot_state_publisher | `/joint_states`、`robot_dog.urdf.xacro sim_mode:=none` | 腿與感測器 TF |
| `odom_footprint_node` | `/odom_gt`（Isaac Sim 真值，`odom→base_link`） | `/odom`（`odom→base_footprint`，平面）、TF `odom→base_footprint`、`base_footprint→base_link`（高度、roll、pitch） |
| `scan_ground_filter_node` | `/scan` + TF `odom→laser_link` | `/scan_filtered`：在 `odom` 中高度 < 0.05 m 的回波設為 `inf` |
| `depth_cloud_node` | `camera/depth/image_raw`（32FC1 公尺或 16UC1 毫米）、`camera/camera_info` | `camera/depth/points`（PointCloud2，相機座標，每 8×8 像素取一點，0.1–3.5 m）；沒有相機（`--no-camera`）時什麼都不發 |

TF 樹：`map → odom → base_footprint → base_link → {FL/FR/RL/RR 的 hip、thigh、calf，imu_link，laser_link，camera_link → camera_optical_link}`

- `base_footprint` 貼地、永遠水平；身體的起伏與傾斜都在 `base_footprint → base_link`，SLAM 與 Nav2 都以 `base_footprint` 為機器人座標。
- 走路時機身前傾幾度，2D LiDAR 就會在幾公尺外打到地板；`scan_ground_filter` 把這些點去掉，牆和障礙物不論怎麼傾斜都保留。
- `map → odom` 由 slam_toolbox 或 AMCL 發佈；LiDAR 量程 0.15–15 m。

`config/nav2_params.yaml` 由 `config/make_nav2_params.py` 從 Jazzy 的預設參數產生，**改參數請改腳本再重新產生**：
```bash
python3 robot_dog_navigation/config/make_nav2_params.py
```
主要改動：機器人座標 `base_footprint`、雷射 `/scan_filtered`；AMCL `OmniMotionModel`，`alpha1`～`alpha5` 0.05
（`/odom` 是模擬的真值；預設 0.2 時 AMCL 在主臥偏了 0.32～0.36 m）；MPPI `Omni`（vx −0.1～0.5、vy ±0.1、wz ±0.8，
`vy_std` 0.05）；goal checker 0.10 m / 0.25 rad；footprint 0.44 × 0.32 m；inflation 0.35 m、`cost_scaling_factor` 10
（MPPI 建議的陡峭衰減；公寓的門口寬 0.8 m，每一點離門框都在 0.40 m 內）。
速度與加速度（2026-12-17 對照 Jazzy 原始碼和 `nav_eval`）：
- `controller_server` 的 `min_y_velocity_threshold` 改成 0.001（預設 0.5 比 `vy_max` 0.1 還高：低於門檻的 odom 速度會先被歸零才給 MPPI 和到點檢查，
  所以 MPPI 一直以為狗沒有在側移）。同條件的 `--no-camera` `nav_eval`：5/5，總時間 85 s（舊 92 s），側移 5%（舊 4%），沒有進展 0 次（舊 1 次），沒有退步。
- MPPI 的 `ax/ay/az` 上限**維持 Nav2 預設的 3.0 / 3.0 / 3.5**，雖然 `velocity_smoother` 的 `max_accel` 是 1.0 / 1.0 / 2.0。
  把 MPPI 改成一樣（1.0 / 2.0）試過：5/5 但總時間 157 s、側移 10%、沒有進展 3 次，更慢更斜，所以沒有採用
  （MPPI 規劃時有較大的自由度，由平滑器去削；單次比較，沒有分開多跑）。

**矮的東西（深度相機）**：2D LiDAR 離地 0.31 m，比身體（0.27 m）還高，花盆、鞋子、矮凳會從光束下面穿過去。
所以本地 costmap 的 `voxel_layer` 除了雷射，還吃 `depth_cloud_node` 的點雲（`depth` 來源，只在本地，不在全域：
全域是 2D 的 `ObstacleLayer`，雷射每掃過一次就會把這些點清掉，會閃）。高度帶的設計：
- 來源的 `min_obstacle_height` −0.05 m、`max_obstacle_height` 0.40 m：Nav2 對標記**和清除**都只留這個高度帶內的點，
  所以地板的點要留著（射線穿過地板才會清掉以前標過的東西）；上限是狗的高度加餘裕，桌面和椅面（狗能從下面走過去）不會變成牆。
- 圖層自己的 `min_obstacle_height` 0.05 m：標記時跳過低於它的點，地板本身不會被標成障礙。
- 標記到 2.0 m、射線到 2.5 m。
限制：相機離地約 0.29 m、垂直視角 54.5°，**腳前約 0.6 m 內看不到地板上的東西**；標記只會被「之後射到更遠處的射線」清掉。
**在這個公寓裡沒有量到好處（2026-12-17）**：只有 Pot_02 低於光達平面（0.24 m），但它上面的植物葉子（0.21–0.5 m）擋在光達的高度上，
光達本來就看得到；有、沒有 `depth` 來源的本地 costmap 文字地圖逐字相同，點雲有進到 voxel grid（0.25 m 以下有 100 多個被標記的欄位，
多是牆的下半部），但沒有任何東西因此多被標出來。沒有用帶相機的 `nav_eval` 比較過，也沒有量到即時率和 CPU 的代價。
只在真的家裡有「光達看不到的矮東西」時才可能有用，所以這個分支沒有合進 main。

**頭朝前走**：狗雖然能側移，導航時要轉身面向路徑、頭朝前走，不要斜著走。`nav_eval` 每個目標印出 `sideways`：
移動時間中，行進方向偏離機頭 20° 以上的比例（0.2 s 平均，步態的左右晃動不算；倒退也算）。
下表是在計畫 3 的方塊房間比較的（公寓裡目前的設定是 4～6%）：

| MPPI 設定 | sideways | 巡航（≥ 0.3 m/s）偏角中位數 | 卡住 |
|---|---|---|---|
| `Omni` vy ±0.3 + TwirlingCritic（舊） | 87% | — | 無 |
| `DiffDrive`（不能側移） | 1% | 0° | 6 次有 3 次：衝過目標停在旁邊 0.2–0.3 m，要側移才到得了，等約 40 s 後 Nav2 原地轉圈才脫困 |
| `Omni` vy ±0.1、`vy_std` 0.2 | 13% | 8° | 無 |
| **`Omni` vy ±0.1、`vy_std` 0.05（目前）** | **3%** | **0–1°** | **無** |

所以保留一點側移（0.1 m/s）給到達目標前的微調；拿掉 TwirlingCritic（它讓「斜走」比「轉身」便宜）；
`vy_std` 調小，否則取樣的 vy 常貼在上限，巡航時一路斜 8°。

測試（純 Python）：`cd robot_dog_navigation && python3 -m pytest test -q`
