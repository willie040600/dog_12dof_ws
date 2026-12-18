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
| `odom` | `ideal` | `ideal`：導航用模擬器的真實里程計；`drift`：會漂的里程計（見「會漂的里程計」）；`legs`：腿式里程計（見「腿式里程計」） |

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
| `odom_footprint_node` | `/odom_gt`（Isaac Sim 真值，`odom→base_link`） | `/odom`（`odom→base_footprint`，平面）、TF `odom→base_footprint`、`base_footprint→base_link`（高度、roll、pitch）；`odom:=drift` 時平面部分改為會漂的里程計 |
| `sensor_noise_node`（`odom:=legs`） | `/imu`、`/joint_states` | `/imu_noisy`、`/joint_states_noisy`（加了雜訊；只有腿式里程計讀它們） |
| `leg_odom_node`（`odom:=legs`） | `/joint_states_noisy`、`/imu_noisy`、`/odom_gt`（只當起點，開機和時鐘重開時用） | `/legs_odom`（`odom→base_footprint`，平面）、`/legs/base_lin_vel`（機身座標系的速度，目前沒人訂閱） |
| `scan_ground_filter_node` | `/scan` + TF `odom→laser_link` | `/scan_filtered`：在 `odom` 中高度 < 0.05 m 的回波設為 `inf` |
| `depth_cloud_node` | `camera/depth/image_raw`（32FC1 公尺或 16UC1 毫米）、`camera/camera_info` | `camera/depth/points`（PointCloud2，相機座標，每 8×8 像素取一點，0.1–3.5 m）；沒有相機（`--no-camera`）時什麼都不發 |

TF 樹：`map → odom → base_footprint → base_link → {FL/FR/RL/RR 的 hip、thigh、calf，imu_link，laser_link，camera_link → camera_optical_link}`

- `base_footprint` 貼地、永遠水平；身體的起伏與傾斜都在 `base_footprint → base_link`，SLAM 與 Nav2 都以 `base_footprint` 為機器人座標。
- 走路時機身前傾幾度，2D LiDAR 就會在幾公尺外打到地板；`scan_ground_filter` 把這些點去掉，牆和障礙物不論怎麼傾斜都保留。
- `map → odom` 由 slam_toolbox 或 AMCL 發佈；LiDAR 量程 0.15–15 m。

### 會漂的里程計（`odom:=drift`）

預設的 `/odom` 就是模擬器的真值，不會漂；真狗的腿式里程計會打滑、有比例誤差、朝向還會慢慢漂。
`nav.launch.py odom:=drift` 把真實的機身速度加上下面的誤差後重新積分，Nav2 看到的 `/odom` 和 TF `odom→base_footprint`
就會漂；高度、roll、pitch 仍是真值。`/odom_gt` 永遠是真值，`nav_eval`、`agent_eval` 和隊伍任務照舊讀它。
設定在 `config/odom_drift.yaml`（一個檔，改它就好；`odom_drift_math.py` 的預設值和它一樣，有測試擋著），
固定亂數種子（第二隻狗加 1），同樣的設定每次漂得一樣。

| 設定 | 預設 | 意思 |
|---|---|---|
| `scale_sigma` | 0.03 | `vx`、`vy`、`wz` 各乘上一個 N(1, 0.03) 的係數（截在 ±2σ），每次執行固定 |
| `velocity_noise` | 0.02 m/s | 每次更新對 `vx`、`vy` 加的白雜訊 |
| `yaw_rate_noise` | 0.005 rad/s | 每次更新對 `wz` 加的白雜訊 |
| `yaw_bias_sigma` | 3.0e-4 rad/s | 起始的轉向偏差 N(0, σ)，約每分鐘 1° |
| `yaw_bias_walk` | 1.0e-5 rad/s/√s | 轉向偏差隨機漫步的速度 |
| `max_gap` | 0.5 s | 兩則訊息間隔超過這個值（暫停、時鐘往前跳）就不積分；時鐘往回跳超過這個值（模擬器重開）就從真值重新起算，節點會警告 |

**這些數字是我依一般腿式里程計的經驗抓的，不是量出來的**，要換成真狗的量測值。模擬的 IMU 仍是完美的（沒有雜訊），
所以朝向比真狗的好；只測了定位模式。

**實測**（AMCL、公寓、v8 策略、headless `--no-camera`，`nav_eval` 五個目標，同一條路線約 22–23 m；每格一次，α0.2 跑了兩次）：

| 里程計 | AMCL α1–α5 | 結果 | 用時（s） | sideways | 定位誤差：平均 / 最大（m） | `/odom` 對真值的最大誤差（m） |
|---|---|---|---|---|---|---|
| `ideal` | 0.05 | PASS 5/5 | 94.0 | 5% | 0.056 / 0.086 | 0.000 |
| `drift` | **0.05（目前）** | PASS 5/5 | 80.5 | 6% | 0.037 / 0.067 | 0.342 |
| `drift` | 0.1 | PASS 5/5 | 81.5 | 5% | 0.046 / 0.066 | 0.345 |
| `drift` | 0.2（Nav2 預設） | PASS 5/5 | 82.0 | 5% | 0.141 / **0.274** | 0.366 |
| `drift` | 0.2（第二次） | PASS 5/5 | 81.9 | 7% | 0.113 / **0.246** | 0.345 |

- 漂移是真的：`/odom` 對 `/odom_gt` 最大差 0.34–0.37 m（`ideal` 是 0）。這個誤差只由真值算出來，和 AMCL 開不開無關。
  它不是隨距離單調變大：路線繞一圈回到起點，往返的比例誤差會抵銷一部分（每走 25% 路程的誤差約 0.20 / 0.09 / 0.22 / 0.07 m）。
- **AMCL 把漂移吸收掉了**：`drift` 下 α 0.05 和 0.1 都是 5/5、最大定位誤差 0.07 m，沒有比 `ideal` 差（一次執行的差距在雜訊裡），所以**不改 α**，
  也不需要為 `drift` 另外一組 Nav2 參數。
- **α 0.2（Nav2 預設）開始退步**：兩次都是主臥那個目標的定位誤差 0.25–0.27 m，超過 0.2 m 的標準，其他目標 0.05–0.16 m；仍然 5/5（到達目標的判斷用的是 AMCL 估計的位置）。
  這和 `make_nav2_params.py` 當初把 α 調成 0.05 的原因一致：粒子散得太開，在主臥偏掉。
- 兩隻狗（`--dogs 2 dogs:=2 odom:=drift`，兩隻同時各走兩個目標）：四個目標都到達，沒有 Nav2 當掉、沒有 progress 失敗；
  兩隻的 `/odom` 都在漂而且漂得不一樣（第一隻走 12.3 m 最大差 0.32 m，第二隻走 5.3 m 最大差 0.21 m）。
- 限制：只測定位模式（AMCL），不測 SLAM；模擬的 IMU 仍是完美的；每格只跑一次（α0.2 兩次），這是看有沒有明顯差距，不是統計。
  誤差模型的數字是預設值，換成真狗的量測值後結果可能不同。

### 腿式里程計（`odom:=legs`）

`odom:=drift` 的誤差是我們假設的；`odom:=legs` 讓誤差由實際的運動學、步態和感測器雜訊產生：
`/odom` 和 TF `odom→base_footprint` 的平面部分（x、y、yaw 和平面速度）改由 `leg_odom_node` 從關節和 IMU 算出來，
高度、roll、pitch 仍是真值，`/odom_gt` 永遠是真值。只給 Nav2 用，行走策略仍在模擬裡吃真值的 `base_lin_vel`。

做法（`leg_odometry_math.py`，純 Python，有單元測試）：
1. 用 URDF 的關節鏈（`leg_kinematics_math.py`）算每隻腳相對機身的位置 `p` 和速度 `v = J q̇`。
2. 哪些腳著地看**小腿力矩**（每隻腳最後一個關節）：力矩絕對值 ≥ 四腳中最大者的一半（`stance_load_fraction`），而且 ≥ `min_load`（1.5 N·m）的腳算著地（0.5 時，力矩雜訊 0.3 N·m 本身就讓三分之一的訊息裡有一隻腳「著地」；1.5 高於雜訊的 5 倍，又低於走路時著地腳的小腿力矩 p1 1.45 的量級）。
   這需要真狗回報關節力矩或馬達電流。（用腳的高度和垂直速度判斷行不通：這個策略的遊腳只離地約 0.4 cm，見下面第一次里程碑量測。）
3. 著地的腳不動 ⇒ 機身速度 = −(v + ω × p)（ω 是陀螺儀），對著地腳平均後做一階低通；沒有腳著地時維持上一個值，最多 `hold_time`（0.3 s）；再久就停止積分、速度歸零，節點每 5 秒警告一次（`lost_contact`，狗被抱起、跌倒或力矩讀值全是零時會這樣）。
   濾波後的平面速度小於 `min_speed`（0.02 m/s）就當作靜止、不積分（零速度更新）；比這慢的真實移動不會被積分。
4. 航向取 IMU 的 yaw，把機身速度轉到 odom 座標系，積分成 x、y。起點取 `/odom_gt` 的位姿（真狗上是 AMCL 的初始位姿）：開機時第一則，模擬器重開（時鐘往回跳超過 `max_gap`）後則取當下與關節訊息同一時間的那則，不再用最早看到的那一則。
5. 輸入把關（有警告、訊息不處理）：`/imu_noisy` 比關節訊息舊超過 `max_gap`（IMU 停了，或來自時鐘重開前）；關節的位置、速度（有送的話還有力矩）數量和關節名稱對不上；
   起算（開機或時鐘重開）時沒有同一時間的 `/odom_gt`。`/odom_gt` 只在起算時需要，之後可以停（真狗上它只是初始位姿，不是連續的訊息）。
   兩則關節訊息間隔超過 `max_gap`（暫停）時，暫停前的速度作廢，不會在暫停後拖出一段多走的距離。

模擬的 IMU 和關節都是完美的，所以 `sensor_noise_node` 先給它們加雜訊（`config/sensor_noise.yaml`；種子固定，第二隻狗加 1）。
**這些數字都是我的猜測，不是量出來的**，要換成真 IMU 和真馬達編碼器的規格：

| 設定 | 預設 | 意思 |
|---|---|---|
| `gyro_noise` | 0.005 rad/s | 每個陀螺儀軸的白雜訊 |
| `gyro_bias_sigma` / `gyro_bias_walk` | 3.0e-4 rad/s / 1.0e-5 rad/s/√s | z 軸偏差的起始值和隨機漫步；航向就是這個偏差的積分（沒有磁力計的 IMU 會這樣漂） |
| `tilt_noise` | 0.005 rad | roll、pitch 的白雜訊（約 0.3°） |
| `joint_position_noise` / `joint_velocity_noise` | 0.002 rad / 0.05 rad/s | 每個關節的位置、速度 |
| `joint_effort_noise` | 0.3 N·m | 每個關節的力矩（著地判斷讀它） |

腿式里程計自己的設定在 `config/leg_odometry.yaml`：`stance_load_fraction` 0.5、`min_load` 1.5 N·m、`velocity_tau` 0.1 s、`min_speed` 0.02 m/s、`hold_time` 0.3 s、`max_gap` 0.5 s（在一段錄下來的模擬資料上調的）。

限制：只假設平地、點足、沒有加速度計融合（IMU 只用方向和角速度）；只測定位模式。
`ros2 launch robot_dog_navigation leg_odom.launch.py` 可以單獨啟動這兩個節點，導航仍用真實的里程計，只用來把估計和真值比對。

#### 第一次里程碑量測（2026-12-17，用腳的高度判斷著地，**未達標**；留作紀錄）

量法：模擬器 `--no-camera`，Nav2 用真值里程計，腿式里程計只旁觀（`leg_odom.launch.py`）。狗先站著，再跑 `nav_eval` 的 5 個目標（共走 22.8 m，真值平均 0.37 m/s）。
下表是把錄下來的原始資料離線重播的結果（程式和雜訊種子和節點相同；用預設設定，和線上量測 86.8% 相符）。

| 指標 | 標準 | 量到 |
|---|---|---|
| 走路：估計機身速度的相對誤差，中位數（p95） | ≤ 25% | **84.7%**（115%）：估計只有真值的 16% |
| 站立：位置漂移（真值沒動） | ≤ 0.05 m / 60 s | **約 0.11 m / 60 s**（39 s 漂 0.072 m；線上 38 s 漂 0.055 m） |
| 位置：對真值的最大／最後誤差 | — | 3.3 m／0.2 m |

原因：
1. **走路**：這個策略的步態是小跑，走路時 64–68% 的時間只有 2 隻腳著地，25–34% 有 3 隻。遊腳離地平均只有 0.4 cm（p90 1.3 cm），垂直速度約 0，所以腳高度和垂直速度都分不出遊腳和著地腳；
   遊腳（世界座標約 0.83 m/s）被平均進去，估計就被拉到接近 0。用真值挑出著地腳來平均，中位數誤差是 10.5%，所以估計器本身是對的，錯在著地判斷。
2. 允許調整的三個參數（`stance_height`、`stance_speed`、`velocity_tau`）離線掃過 96 組：沒有任何一組 ≤ 25%，最好 37%（`stance_height` 0.5 mm，不是合理的值）。
3. **站立**：模擬器回報的速度訊號不是它位置的導數。陀螺儀平均讀到 (−0.004, −0.011, 0.002) rad/s，但姿態四元數沒有變（由四元數算出的角速度約 1e-4）；關節速度也有最大 0.1 rad/s 的偏差。
   把關節速度改成位置差分、角速度改由姿態差分算，站立漂移降到 0.002 m / 60 s（沒加雜訊）；加上位置雜訊（`joint_position_noise` 0.002 rad，差分會把它放大成速度雜訊）後離線量到約 0.024 m / 60 s，
   也在 0.05 m 的標準內，所以這個辦法**同樣可行**。最後沒選它，改用零速度更新（上面第 3 步），因為後者是一條規則、是標準的靜止偵測；代價是比 2 cm/s 慢的真實移動不被積分（見下一節的限制）。
   差分方案的量測用的是當時錄下的資料，那份資料已經不在，無法重跑；真狗的陀螺儀偏差另外要估。

這之後依你的決定改用關節力矩判斷著地，結果見下一節。

#### 改用關節力矩之後的結果（2026-12-17）

著地判斷改成小腿力矩、並加零速度更新（上面第 2、3 步）。這些設定是在第一次量測錄下的資料上調的，下面的數字都是**新的線上量測**
（模擬器 `--no-camera`、AMCL、v8 策略；模擬的即時率約 0.63，所以站 60 s 的模擬時間要等 100 s 以上）。

**里程碑**（標準：走路速度誤差中位數 ≤ 25%，站立 60 s 位置漂移 ≤ 0.05 m）：

| 指標 | 量到 |
|---|---|
| 走路：估計機身速度的相對誤差，中位數（p95） | 12.6%（19.8%）〔Nav2 用真值里程計〕；12.8%（19.6%）、12.8%（19.8%）〔Nav2 用腿式里程計的兩次〕 |
| 站立 60 s（模擬時間）：估計對真值的誤差 | 0.0000 m（真值也沒動）；**沒有零速度更新時離線量到 0.089 m／39 s（換算約 0.14 m／60 s）**，所以這個 0 靠零速度更新，不是估計器本身的準 |
| 速度比例 Σ(估計·真值)／Σ(真值·真值) | 0.906（每次都一樣，估計系統性低 9%） |

**導航**（`nav_eval` 五個目標，同一條路線約 22–24 m；每格一次，`legs` 兩次，α 都是 0.05）：

| 里程計 | 結果 | 用時（s） | sideways | 定位誤差：平均 / 最大（m） | `/odom` 對真值：最大 / 最後（m） | progress 失敗 |
|---|---|---|---|---|---|---|
| `ideal` | PASS 5/5 | 94.0 | 5% | 0.056 / 0.086 | 0 / 0 | — |
| `drift` | PASS 5/5 | 80.5 | 6% | 0.037 / 0.067 | 0.342 / 0.07 | — |
| `legs`（第一次） | PASS 5/5 | 104.3 | 5% | 0.121 / **0.209** | 0.564 / 0.076 | 1 |
| `legs`（第二次） | PASS 5/5 | 93.8 | 4% | 0.127 / 0.176 | 0.417 / 0.092 | 0 |
| `legs`（第三次，2026-12-18，改了 `min_load` 1.5、`hold_time` 0.3 s、重開起點之後） | PASS 5/5 | 91.0 | 3% | 0.128 / 0.178 | 0.531 / 0.061 | 0 |

- **最大定位誤差：一次 0.209 m（超過 0.2 m 的標準）、一次 0.176 m。** 超標的那次在第一個目標（客廳西側）；因為落在 0.15–0.25 m，依規定重跑一次，兩次都記在這裡。
  平均定位誤差約 0.12 m，比 `ideal`（0.056）和 `drift`（0.037）大，AMCL 仍然把它吸收到 5/5。
- **兩隻狗**（`--dogs 2 dogs:=2 odom:=legs`，兩隻同時各走兩個目標）：四個目標都 SUCCEEDED，沒有 Nav2 當掉，progress 失敗 0。
  兩隻的 `/odom` 都在漂而且不一樣：第一隻走 13.2 m，對真值最大 0.457 m、最後 0.116 m；第二隻走 6.0 m，最大 0.280 m、最後 0.109 m。
  走路速度誤差中位數 12.6% 和 12.7%（p95 21.9% 和 20.9%）。
- **2026-12-18 再量一次**（`min_load` 0.5→1.5、新增 `hold_time`、時鐘重開用當下位姿，其餘不變；上面「第三次」那列）：`nav_eval` 5/5、progress 失敗 0，
  最大定位誤差 0.178 m（0.178、0.151、0.071、0.132、0.109），所以三次裡有兩次在 0.2 m 以內，第一次的 0.209 m 仍然是超標的；
  走路速度誤差中位數 12.7%（p95 19.9%）、速度比例 0.907，站立 60 s 估計仍然沒動（0.0000 m）。這一趟沒有出現失去接觸（`lost_contact`）或時鐘重開的警告，
  所以 `hold_time` 在模擬的小跑裡沒有觸發，只是為了狗被抱起或跌倒時；也沒有退步。
- **輸入把關修正之後再量一次**（2026-12-18，暫停後作廢舊速度、關節陣列長度檢查、IMU 新舊檢查、`/odom_gt` 只在起算時需要；同樣的 `nav_eval`、`odom:=legs`）：
  5/5、progress 失敗 0，最大定位誤差 0.174 m（0.171、0.174、0.054、0.086、0.120，平均 0.121），用時 95.1 s、sideways 3%；
  腿式里程計和雜訊節點都沒有丟棄訊息的警告，所以新的把關在正常行走時沒有誤擋。這一趟沒量走路速度誤差和站立漂移（量測腳本在機器重開時被清掉了），那兩項以上一次的為準。
- **中點法積分和獨立雜訊流之後再量一次**（2026-12-18；同樣的 `nav_eval`、`odom:=legs`）：5/5、progress 失敗 0，最大定位誤差 0.168 m（0.166、0.168、0.070、0.119、0.094，平均 0.123），
  用時 91.7 s、sideways 4%，沒有丟棄訊息的警告。關節雜訊換了一組亂數（統計上一樣），所以這是另一次獨立的抽樣；走路速度誤差和站立漂移這次沒量。
- **9% 的速度低估**：猜測是腳是半徑 0.02 m 的球，著地時會滾動，腳的中心並不是不動的，所以估計的速度偏小；沒有驗證，也沒有修（`drift` 假設的比例誤差只有 3.9%，
  這個比較大）。位置誤差是它積分出來的：最大約 0.4–0.6 m、走一圈後最後約 0.08–0.12 m。

限制：
- **需要關節力矩**：真狗要能回報力矩或馬達電流，著地判斷才有東西讀；模擬的力矩雜訊 0.3 N·m 是猜的（離線：1.0 N·m 時走路誤差中位數約 15%，2.0 N·m 時 51%）。
- **零速度更新**：比 2 cm/s 慢的真實移動不會被積分。
- 著地判斷的設定是在**一段**模擬資料上調的，線上量測是獨立的檢驗，但每格只跑 1–2 次，不是統計。
- 只測定位模式（AMCL），不測 SLAM；只假設平地、點足、沒有加速度計；IMU 和關節雜訊的數字都是猜的，要換成真感測器的規格。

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
多是牆的下半部），但沒有任何東西因此多被標出來。當時沒有用帶相機的 `nav_eval` 比較過，也沒有量到即時率和 CPU 的代價（合併後量了，見下）。
只在真的家裡有「光達看不到的矮東西」時才可能有用。這個分支原本因此沒有合進 main；2026-12-18 依使用者的決定合進來了，
預設的 Nav2 現在會多吃 `/camera/depth/points`；沒有相機時這個來源沒有資料，不會擋住 costmap（Nav2 的 `expected_update_rate` 預設是 0，不會判成過期）。
**合併後量了一次**（2026-12-18，模擬器帶相機、預設 `odom:=ideal`、AMCL，單一實例）：`nav_eval` 5/5、progress 失敗 0、最大定位誤差 0.093 m（平均 0.060），
用時 84.2 s、sideways 5%，沒有 depth／voxel 相關的警告，和之前的 `ideal` 一列（94.0 s、0.056 / 0.086、5%）沒有差別。
代價：`depth_cloud_node` 約佔一顆核心的 4%（影像 6.5 Hz，點雲 7.5 Hz，兩次量測的時間窗不同；模擬器的相機本來就慢）；`nav2_container` 整個約 24%，
**沒有拿「沒有深度來源」的同樣量測當基準**，所以這 24% 裡深度來源占多少不知道；模擬器的即時率這次量到 0.56，之前記的約 0.63 是另一次的粗估，兩者不能直接比，不能說深度來源讓它變慢或沒變慢。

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
