# 計畫 10：兩隻機器狗（同一個模擬、各自的 Nav2、共用地圖、互相避開）實作計畫

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** `robot_dog_nav_sim.py --dogs 2` 放兩隻有相機的狗，`nav.launch.py dogs:=2` 給每隻一套 Nav2 共用地圖，`peer_obstacles` 讓兩隻互相避開；一隻狗的模式完全不變。

**Architecture:** 模擬器端把「第幾隻狗」的名稱、出生點和座標換算放進純 Python 的 `robot_dog_sim/dogs.py`，`ros_graph`、`robot.py` 只多帶路徑和出生點參數，主程式對每隻狗各建一套感測器、`PolicyRunner` 和 `CommandBuffer`。ROS 端由參數產生器多產生兩份兩隻狗專用的參數檔（絕對 topic、對方圖層、第二隻的 AMCL 起點），launch 檔在 `dogs:=2` 時多 include 一套放在 `/dog2` 的 bridge 和 `nav2_bringup`；`peer_obstacles` 從兩棵 TF 樹讀位置，對每隻發一份「虛擬雷達」，純計算放在 `peer_math.py`。

**Tech Stack:** Isaac Sim 6.2（OmniGraph、RTX LiDAR）、Python 3、ROS 2 Jazzy（rclpy、tf2_ros、launch）、Nav2 Jazzy（nav2_bringup、ObstacleLayer、collision_monitor）、pytest。

**Spec:** `docs/superpowers/specs/2026-12-02-two-dogs-design.md`

## Global Constraints

- 工作區 `~/dog_12dof_ws`（git，`main`）。`ISAAC` = `robot_dog_description/isaac`，`NAV` = `robot_dog_navigation`，`WS10` = `.superpowers/sdd/2026-12-02-plan10-two-dogs`（拋棄式腳本、log、截圖）。
- 測試：`cd $ISAAC && python3 -m pytest tests -q`（原有 73 個）、`cd $NAV && python3 -m pytest test -q`（原有 22 個）、`cd robot_dog_agent && python3 -m pytest test -q`（原有 269 個，不能壞）。都不需要模擬器。
- **一隻狗的模式完全不變**：不加 `--dogs` / `dogs` 時，prim、topic、OmniGraph 路徑、frame、`nav2_params.yaml` 的內容都和現在一樣（`nav2_params.yaml` 重新產生後 `git diff` 必須是空的）。
- 第一隻：prim `/World/robot_dog`、topic 不加前綴、`/tf`。第二隻：prim `/World/robot_dog_2`、topic 前綴 `/dog2`、OmniGraph 在 `/ROS/dog2/...`、`/dog2/tf`、`/dog2/tf_static`。frame 名稱兩隻相同。`/clock` 只有一個。
- 第二隻出生點 world (-1.5, 2.0)，朝向 -π/2；它的 `odom_gt` 以出生點為原點、出生朝向為 +x。第一隻 world = odom，出生點 (0, 0) 朝向 0。
- 兩隻都有相機（彩色加深度），`frame_skip` 相同（2）。
- 兩隻狗只支援定位模式：`slam` 預設 `auto`（一隻 → True，兩隻 → False）；`dogs:=2 slam:=True` 啟動時報錯：`兩隻狗只支援定位模式（slam:=False），因為 slam_toolbox 會讓兩隻各建一張地圖。`
- `peer_obstacles`：虛擬雷達 360 束（1°）、最遠 3.0 m、對方半徑 0.30 m（footprint 0.44×0.32 外接圓 0.272 m 加一點餘量）、10 Hz；超過 1.0 s 沒更新就用最後的位置；從沒收到過就發全部 `inf`；一定持續發布。topic：給第一隻 `/peer_scan`、給第二隻 `/dog2/peer_scan`，frame 都是 `base_footprint`（各自的 TF 樹）。
- 不改 `rviz/nav.rviz`（使用者的未提交修改）、`.vscode/settings.json`、`robot_dog_phone/gradle/gradle-daemon-jvm.properties`；commit 一律 `git commit -- <本計畫的路徑>`。
- 不改 `robot_dog_agent`、`robot_dog_phone`。
- Isaac Sim 同一時間只跑一個；啟動前確認使用者沒有開著（`ps` 查 `robot_dog_nav_sim` / `kit`）。啟動模擬器的 Bash 指令裡不能出現 stop 腳本的比對字樣。
- 程式註解英文；log、文件用繁體中文。commit 結尾 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`。不 push。

## Review Focus

1. **第二隻的 AMCL 還沒起來**（啟動頭幾秒、或第二隻沒開 Nav2）：第一隻不能被 `collision_monitor` 停住。期待發的是全部清空的虛擬雷達（Task 4 `test_never_seen_is_all_clear_and_still_published`；Task 6 實測 7）。
2. **兩隻貼得很近或重疊**（距離小於對方半徑）：虛擬雷達仍然要在對方方向標出障礙，不能因為除以零或 `asin` 超出範圍而全部清空（Task 4 `test_overlapping_marks_towards_the_peer`）。
3. **第二隻的參數檔漏了一個指向第一隻的絕對 topic**（例如 bt_navigator 的 `/odom`、collision_monitor 的 `/local_costmap/published_footprint`）：第二隻會用第一隻的資料。期待 dog2 檔裡每個以 `/` 開頭的 topic 都在 `/dog2/` 底下（Task 3 `test_dog2_topics_all_under_dog2`）。
4. **第二隻的 `/tf_static` 或 `/tf` 混進第一隻的樹**（robot_state_publisher 沒有重新對應）：第一隻的 `base_link` 會出現兩個父節點。期待 `/tf` 上沒有第二隻的資料（Task 6 實測 2 檢查 `/tf`、`/tf_static` 的訊息來源）。
5. **出生朝向的角度換算**：第二隻朝向 -π/2，odom 的 yaw 換算要正確處理 ±π 附近（Task 1 `test_to_spawn_frame_wraps_yaw`）。

---

### Task 1：狗的名稱、出生點和 odom 換算（`robot_dog_sim/dogs.py`）

**Files:**
- Create: `$ISAAC/robot_dog_sim/dogs.py`
- Test: `$ISAAC/tests/test_dogs.py`

**Interfaces:**
- Produces（純 Python，只用 `math`）：
  - `Dog = namedtuple('Dog', 'index prim topic_prefix graph_root spawn_xy spawn_yaw')`。
  - `DOG2_SPAWN = (-1.5, 2.0, -math.pi / 2)`。
  - `dogs(n: int) -> list[Dog]`：`n` 只能是 1 或 2，否則 `ValueError`。第一隻 `Dog(1, '/World/robot_dog', '', '/ROS', (0.0, 0.0), 0.0)`；第二隻 `Dog(2, '/World/robot_dog_2', '/dog2', '/ROS/dog2', (-1.5, 2.0), -pi/2)`。
  - `topic(dog: Dog, name: str) -> str`：`name` 以 `/` 開頭（例如 `'/scan'`）；第一隻原樣，第二隻 `'/dog2' + name`。
  - `yaw_quat_wxyz(yaw: float) -> (w, x, y, z)`。
  - `to_spawn_frame(pos_xyz, quat_wxyz, spawn_xy, spawn_yaw) -> (pos_xyz, quat_wxyz)`：世界座標的位置和姿態換成「原點在出生點、+x 為出生朝向」的座標；z 不變；四元數是 `yaw_quat(-spawn_yaw) ⊗ q`。

- [ ] **Step 1：寫失敗的測試**

```python
def test_one_dog_is_todays_dog():           # dogs(1) == [Dog(1, '/World/robot_dog', '', '/ROS', (0.0, 0.0), 0.0)]
def test_two_dogs():                        # dogs(2)[1].prim == '/World/robot_dog_2', graph_root '/ROS/dog2', spawn (-1.5, 2.0, -pi/2)
def test_bad_count():                       # dogs(0), dogs(3) -> ValueError
def test_topic_names():                     # topic(d1, '/scan') == '/scan'; topic(d2, '/camera/image_raw') == '/dog2/camera/image_raw'
def test_to_spawn_frame_identity_for_dog1():  # spawn (0,0), yaw 0 -> unchanged
def test_to_spawn_frame_at_spawn_is_origin():  # pos (-1.5, 2.0, 0.3) with q = yaw_quat(-pi/2) -> ((0, 0, 0.3), (1, 0, 0, 0)) within 1e-9
def test_to_spawn_frame_forward_is_plus_x():   # 1 m along the spawn heading (world (-1.5, 1.0)) -> (1.0, 0.0)
def test_to_spawn_frame_wraps_yaw():           # world yaw pi/2 + 0.1 at spawn yaw -pi/2 -> yaw near -pi + 0.1 (or pi + 0.1), |q| == 1
```

- [ ] **Step 2：`cd $ISAAC && python3 -m pytest tests/test_dogs.py -q` 確認失敗** → **Step 3：實作** → **Step 4：`python3 -m pytest tests -q` 全部通過**
- [ ] **Step 5：Commit**：`Isaac Sim: names, spawn points and odom frames for a second dog`

### Task 2：模擬器放兩隻狗（`--dogs 2`）

**Files:**
- Modify: `$ISAAC/robot_dog_sim/ros_graph.py`（每個 `*_graph` 多一個 `graph_root='/ROS'` 參數，取代寫死的 `/ROS`；`clock_graph` 不變）
- Modify: `$ISAAC/robot_dog_sim/robot.py`（`load_robot(stage, app, usd_path, spawn_z, prim_path='/World/robot_dog', spawn_xy=(0.0, 0.0), spawn_yaw=0.0)`；`apply_policy_dof_settings(..., spawn_xy=(0.0, 0.0), spawn_yaw=0.0)` 和 `reset_pose(articulation, meta, dof_indices, spawn_xy=(0.0, 0.0), spawn_yaw=0.0)` 用出生點和朝向）
- Modify: `$ISAAC/robot_dog_sim/sensors.py`（`create_lidar` 的回傳 topic 由呼叫端決定，或多一個 `topic='/scan'` 參數）
- Modify: `$ISAAC/robot_dog_nav_sim.py`
- Create: `WS10/bin/stack2.sh`（拋棄式：`stop`；`start <dogs> <slam>` 啟動模擬器加 `nav.launch.py dogs:=<dogs>`；照 plan 6 的 `stack.sh` 寫）

**Interfaces:**
- Consumes：Task 1 的 `dogs`、`topic`、`to_spawn_frame`、`yaw_quat_wxyz`。
- Produces（給 Task 5、6）：`--dogs {1,2}`（預設 1）；第二隻的 topic：`/dog2/cmd_vel`（訂閱）、`/dog2/odom_gt`、`/dog2/joint_states`、`/dog2/imu`、`/dog2/scan`、`/dog2/camera/image_raw`、`/dog2/camera/camera_info`、`/dog2/camera/depth/image_raw`。

- [ ] **Step 1：改 `ros_graph`、`robot`、`sensors` 的參數**，預設值讓現有呼叫的結果完全不變；`cd $ISAAC && python3 -m pytest tests -q` 通過。
- [ ] **Step 2：改 `robot_dog_nav_sim.py`**：
  - `--dogs` 參數。對每隻 `Dog`：同一個 USD 用 `load_robot` 放在 `dog.prim`（第二隻 xy、朝向用出生點）、各自的 IMU／雷達／相機（topic 用 `topic(dog, ...)`、graph 用 `dog.graph_root`）、`Articulation`、`PolicyRunner`、`apply_policy_dof_settings`（出生點）、`CommandBuffer`、`/cmd_vel` 訂閱和 `odom_gt` 發布者。
  - 每隻的 `odom_message` 用 `to_spawn_frame` 換算位置和姿態；twist 本來就在 `base_link`，不用換。
  - 主迴圈：每隻各自 `policy_step`、發 `odom_gt`；`lock.step` 用一個依序呼叫每隻 `pre_physics` 的函式。
  - 跌倒 log：第一隻維持 `FALLEN at t=…`，第二隻 `dog2 FALLEN at t=…`。
  - 啟動 log：`running: /cmd_vel in, /odom_gt out` 之後，兩隻時多一行 `dog2: /dog2/cmd_vel in, /dog2/odom_gt out`。
- [ ] **Step 3：實測 1（spec 第 7 節）**：確認使用者沒開 Isaac Sim；`--headless --dogs 2` 跑 60 秒。通過條件：兩隻都沒有 `FALLEN`；用 `ros2 topic hz` 各看一次兩隻的 `/scan`、`/camera/image_raw`、`/imu`、`/joint_states`、`/odom_gt` 都有資料；`/dog2/odom_gt` 剛開始時接近 (0, 0, yaw 0)；量測即時率（`/clock` 對牆上時間，20 秒）。再用預設（一隻）跑一次：`ros2 topic list` 裡沒有 `dog2`、即時率和兩隻時一起記進 ledger。兩隻時即時率低於 0.25 就停下來回報使用者（spec 第 6 節的備案要使用者決定）。
- [ ] **Step 4：Commit**：`Isaac Sim: --dogs 2 puts a second dog with camera, LiDAR and IMU under /dog2`

### Task 3：Nav2 參數（每隻一份）

**Files:**
- Modify: `$NAV/config/make_nav2_params.py`
- Create（產生出來，提交）：`$NAV/config/nav2_params_dog1.yaml`、`$NAV/config/nav2_params_dog2.yaml`
- Test: `$NAV/test/test_nav2_params.py`

**Interfaces:**
- Produces：
  - `build() -> dict`：現在 `main()` 裡產生 `nav2_params.yaml` 的內容（不寫檔）。
  - `DOG2_START = (-1.5, 2.0, -math.pi / 2)`（和 `robot_dog_sim.dogs.DOG2_SPAWN` 相同，測試檢查）。
  - `PEER_RADIUS = 0.30`、`PEER_RANGE = 3.0`。
  - `for_dog(base: dict, prefix: str, peer_topic: str, start: tuple | None) -> dict`：深拷貝 `base`；
    - 所有鍵名以 `topic` 結尾、值以 `/` 開頭的字串（包含 observation source 裡的 `topic`）前面加 `prefix`；
    - local（`voxel_layer` 之後）和 global（`obstacle_layer` 之後）costmap 的 `plugins` 在 `inflation_layer` 之前加 `peer_layer`：`{plugin: nav2_costmap_2d::ObstacleLayer, enabled: true, observation_sources: peer, peer: {topic: <peer_topic>, data_type: LaserScan, marking: true, clearing: true, inf_is_valid: true, raytrace_max_range: 3.0, obstacle_max_range: 3.0, raytrace_min_range: 0.0, obstacle_min_range: 0.0, max_obstacle_height: 2.0}}`；
    - `collision_monitor` 的 `observation_sources` 加 `peer`：`{type: scan, topic: <peer_topic>, min_height: 0.15, max_height: 2.0, enabled: true}`；
    - `start` 不是 `None` 時設 AMCL `initial_pose`（x, y, yaw）。
  - `main()` 寫三個檔：`nav2_params.yaml = build()`、`nav2_params_dog1.yaml = for_dog(base, '', '/peer_scan', None)`、`nav2_params_dog2.yaml = for_dog(base, '/dog2', '/dog2/peer_scan', DOG2_START)`。

- [ ] **Step 1：寫失敗的測試**（`sys.path` 加 `$NAV/config` 和 `$ISAAC`）

```python
def test_single_dog_file_is_unchanged():        # yaml.safe_load(open('nav2_params.yaml')) == build()
def test_dog1_only_adds_the_peer():             # for_dog(base, '', '/peer_scan', None) minus peer_layer / peer source == base
def test_peer_layer_in_both_costmaps():          # dog1 and dog2: 'peer_layer' in plugins, before 'inflation_layer'; topic as given
def test_collision_monitor_sees_the_peer():      # 'peer' in observation_sources, type scan, topic as given
def test_dog2_topics_all_under_dog2():           # every '/'-string under a key ending in 'topic' starts with '/dog2/' (walk the dict)
def test_dog2_starts_at_its_spawn():             # amcl initial_pose == {x: -1.5, y: 2.0, z: 0.0, yaw: -pi/2}; DOG2_START == dogs.DOG2_SPAWN
def test_dog2_spawn_is_free():                   # nav_goals.load_truth('apartment_body'): reachable, clearance >= 0.5, >= 2 m from (0, 0)
def test_committed_files_match_the_generator():  # the three yaml files on disk == build() / for_dog(...) results
```

- [ ] **Step 2：確認失敗** → **Step 3：實作，執行 `python3 $NAV/config/make_nav2_params.py`；`git diff $NAV/config/nav2_params.yaml` 是空的** → **Step 4：`cd $NAV && python3 -m pytest test -q` 全部通過**
- [ ] **Step 5：Commit**：`Nav2 params: a file per dog for two dogs, with the other dog as an obstacle layer`

### Task 4：對方位置的計算（`peer_math.py`）

**Files:**
- Create: `$NAV/robot_dog_navigation/peer_math.py`
- Test: `$NAV/test/test_peer_math.py`

**Interfaces:**
- Produces（純 Python，`math`）：
  - `BEAMS = 360`、`RANGE_MAX = 3.0`、`RADIUS = 0.30`、`STALE_AFTER = 1.0`。
  - `virtual_scan(observer: (x, y, yaw), peer: (x, y) | None, radius=RADIUS, beams=BEAMS, range_max=RANGE_MAX) -> list[float]`：光束 i 的角度 `-pi + i * 2pi / beams`（相對觀察者朝向，和 `LaserScan` 的 `angle_min=-pi`、`angle_increment=2pi/beams` 一致）；打到對方圓的光束是到圓周的距離（取近的交點），其他是 `inf`；`peer` 是 `None` 或對方在 `range_max + radius` 之外時全部 `inf`；觀察者在圓內時，朝對方 ±90° 內的光束都是 `0.05`。
  - `class PeerTracker(stale_after=STALE_AFTER)`：`update(pose_xy, t)`；`current(t) -> (pose_xy | None, state)`，`state` 是 `'never'`、`'fresh'`、`'stale'`；`change(t) -> str | None`：狀態從 fresh 變 stale、或從 stale 回到 fresh 時回傳一次要寫進 log 的中文訊息（`對方的位置超過 1 秒沒更新，改用最後看到的位置`／`對方的位置恢復更新`），其他時候 `None`。

- [ ] **Step 1：寫失敗的測試**

```python
def test_peer_straight_ahead():                  # observer (0,0,0), peer (2,0): beam at angle 0 == 1.70 within 1e-6; beam at pi/2 is inf
def test_peer_follows_observer_yaw():            # observer (0,0,pi/2), peer (0,2): the beam at relative angle 0 hits
def test_hit_beams_span_the_circle():            # peer at 2 m: hit beams cover about 2*asin(0.30/2) rad, no more than 1 beam extra each side
def test_out_of_range_is_all_clear():            # peer (4, 0) -> all inf; peer None -> all inf
def test_overlapping_marks_towards_the_peer():   # observer (0,0,0), peer (0.1, 0): beams within +-90 deg are 0.05, the rest inf
def test_never_seen_is_all_clear_and_still_published():  # PeerTracker().current(5.0) == (None, 'never')
def test_fresh_then_stale_keeps_the_last_pose():  # update((1,2), 0); current(0.5) == ((1,2),'fresh'); current(1.6) == ((1,2),'stale')
def test_change_is_reported_once():             # change() at 1.6 -> message; again at 1.7 -> None; after update -> recovery message once
```

- [ ] **Step 2：確認失敗** → **Step 3：實作** → **Step 4：`python3 -m pytest test -q` 全部通過**
- [ ] **Step 5：Commit**：`robot_dog_navigation: virtual scan of the other dog and how old its pose is`

### Task 5：`peer_obstacles` 節點、`send_goal`、launch

**Files:**
- Create: `$NAV/robot_dog_navigation/peer_obstacles_node.py`、`$NAV/robot_dog_navigation/send_goal.py`、`$NAV/robot_dog_navigation/launch_args.py`
- Modify: `$NAV/launch/nav.launch.py`、`$NAV/launch/bridge.launch.py`、`$NAV/setup.py`（console scripts `peer_obstacles_node`、`send_goal`）
- Test: `$NAV/test/test_launch_args.py`、`$NAV/test/test_send_goal.py`

**Interfaces:**
- Consumes：Task 3 的參數檔名；Task 4 的 `virtual_scan`、`PeerTracker`。
- Produces：
  - `launch_args.resolve_slam(dogs: str, slam: str) -> bool`：`dogs` 只能是 `'1'` 或 `'2'`；`slam` 是 `'auto'`、`'True'`、`'False'`（大小寫不拘）；`auto` → 一隻 True、兩隻 False；兩隻又 `True` → `ValueError`（訊息照 Global Constraints）。
  - `launch_args.params_files(dogs: str, share: str) -> list[str]`：一隻 → `[<share>/config/nav2_params.yaml]`；兩隻 → `[…_dog1.yaml, …_dog2.yaml]`。
  - `nav.launch.py`：`slam` 預設 `auto`、新增 `dogs`（預設 `1`），用 `OpaqueFunction` 呼叫上面兩個函式。一隻：和現在相同（`params_file` 參數仍可覆寫）。兩隻：第一隻 bridge 和 bringup 照舊但參數用 dog1 檔；第二隻 bridge 帶 `namespace:=dog2`、bringup 帶 `namespace:=dog2 use_namespace:=true slam:=False map:=<同一個> params_file:=<dog2 檔>`；再加一個 `peer_obstacles_node`。
  - `bridge.launch.py`：新增 `namespace` 參數（預設 `''`）；三個節點放進這個 namespace，`remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')]`（空 namespace 時結果和現在一樣）。
  - `peer_obstacles_node`（`use_sim_time: True`）：訂閱 `/tf`、`/tf_static` 填第一隻的 `tf2_ros.Buffer`，`/dog2/tf`、`/dog2/tf_static` 填第二隻的；10 Hz 計時器：各查 `map → base_footprint`（查不到就不更新那隻的 `PeerTracker`），對每隻發一份 `virtual_scan(自己, 對方 tracker 的 current 位置)`：第一隻 `/peer_scan`、第二隻 `/dog2/peer_scan`，`header.frame_id = 'base_footprint'`，`header.stamp` = 觀察者那個 transform 的時間（還沒有自己的位置時不發那一份）；`change()` 有訊息就 `get_logger().warn`，前面加 `dog1：` 或 `dog2：` 表示是誰看不到誰。
  - `send_goal`：`ros2 run robot_dog_navigation send_goal [--ns dog2] x y [yaw_deg]`；`parse(argv) -> (ns, x, y, yaw_rad)` 純函式；用 `BasicNavigator(namespace=ns)` 送 `goToPose`、等結果、印出 `SUCCEEDED`／`FAILED`／`CANCELED`；Ctrl+C 會 `cancelTask`。

- [ ] **Step 1：寫失敗的測試**

```python
def test_slam_auto():          # resolve_slam('1','auto') is True; resolve_slam('2','auto') is False; ('1','false') is False
def test_two_dogs_refuse_slam():  # resolve_slam('2','True') raises ValueError whose message has '只支援定位模式'
def test_bad_dogs():           # resolve_slam('3','auto') -> ValueError
def test_params_files():       # params_files('1', S) == [S+'/config/nav2_params.yaml']; '2' -> dog1 then dog2 file
def test_send_goal_parse():    # parse(['1.0','2.0']) == ('', 1.0, 2.0, 0.0); parse(['--ns','dog2','1','2','90']) yaw == pi/2
```

- [ ] **Step 2：確認失敗** → **Step 3：實作**（節點和 launch 只能在 Task 6 實測；這一步讓 `colcon build --symlink-install --packages-select robot_dog_navigation` 成功、`ros2 launch robot_dog_navigation nav.launch.py dogs:=2 slam:=True` 立刻印出錯誤訊息結束）→ **Step 4：三個套件的測試全部通過**
- [ ] **Step 5：Commit**：`robot_dog_navigation: dogs:=2 runs a second Nav2 under /dog2 and peer_obstacles; send_goal`

### Task 6：模擬實測、README、spec 結果

**Files:**
- Create: `WS10/bin/two_dogs_check.py`（拋棄式：用 `send_goal` 的 `BasicNavigator` 或 action 直接送兩隻的目標，`/odom_gt`、`/dog2/odom_gt` 換成 world 當真值，10 Hz 記錄兩隻中心距離的最小值，印 `[DOGS] n PASS/FAIL …`）
- Modify: `$NAV/README.md`（兩隻狗一節：啟動指令、`send_goal`、限制）、`$ISAAC` 的 README（`--dogs`，若有說明模擬參數的檔案）、根目錄 `README.md`（一行）
- Modify: `docs/superpowers/specs/2026-12-02-two-dogs-design.md`（加「結果」一節）

- [ ] **Step 1：spec 第 7 節實測 2～7**（`stack2.sh start 2 auto`）：
  - 2：60 秒內兩隻的 AMCL 位置和真值 < 0.15 m；`ros2 topic echo --once /tf_static` 和 `/tf` 抽樣裡沒有第二隻的 `robot_state_publisher` 發的資料（`/dog2/tf_static` 有）。
  - 3：第一隻去次臥 (3.0, 2.2)、第二隻去客廳西側 (-2.5, -0.3)，同時送；兩隻離目標 < 0.3 m。
  - 4：兩隻同時去對方的位置（走同一條通道）；都到達或其一失敗但沒碰撞；全程中心距離 > 0.45 m；沒有跌倒。
  - 5：第二隻停在主臥門口通道中間（實作者選一個真的在通道中的點，用 `check_target` 確認可站），叫第一隻穿過去；第一隻繞開或回報失敗；中心距離始終 > 0.45 m。
  - 6：第二隻回到出生點停著；用 `gui` 的 `create`（offscreen，照 plan 7 的做法）對第一隻送「去廚房」；第一隻到達，第二隻移動 < 0.1 m。
  - 7：只結束第二隻的 Nav2 容器（用 `ps` 找參數裡有 `dog2` 的 `component_container_isolated`，`kill -INT`）；叫第一隻走到第二隻旁邊 1 m 內的點；第一隻沒有被停住（有移動），沒有進入對方 0.45 m 內；`peer_obstacles` 的 log 有「超過 1 秒沒更新」。
  - 截一張兩隻都在畫面裡的圖（例如第一隻的相機拍到第二隻；或非 headless 的視窗截圖）。
- [ ] **Step 2：回歸（一隻狗）**：`stack2.sh start 1 False`（等於現在的用法）；`nav_eval` 或 `send_goal` 送一個目標到達；`ros2 topic list` 沒有 `dog2`、`peer`；即時率和 Task 2 量到的一隻狗相近。
- [ ] **Step 3：README 和 spec 結果**（實測數字、即時率、和設計不同的地方）。
- [ ] **Step 4：三個套件的測試通過；Commit**：`Two dogs verified in the simulator, README`
