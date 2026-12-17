# 腿式里程計 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** `nav.launch.py odom:=legs` 讓 Nav2 的 `/odom` 和 TF `odom → base_footprint` 由「關節加 IMU」的腿式里程計產生，並量出它在模擬裡真正漂多少。

**Architecture:** `sensor_noise_node` 把 `/imu`、`/joint_states` 加雜訊成 `/imu_noisy`、`/joint_states_noisy`；`leg_odom_node`（純 Python 的 `LegOdometry`）用腳的正運動學找出著地腳、反推機身速度，航向取自 IMU，積分成 `/legs_odom`；`odom_footprint_node` 在 `legs` 模式用它的平面位姿，高度、roll、pitch 仍用真值。`/odom_gt` 不動。

**Tech Stack:** Python 3.12、numpy 1.26（已是 package.xml 的依賴）、標準庫 `xml.etree`、rclpy、ROS 2 Jazzy launch、pytest；實測用 Isaac Sim `--headless --no-camera` 加 `nav_eval`。

**Spec:** `docs/superpowers/specs/2026-12-17-leg-odometry-design.md`（前一份：`2026-12-17-odom-drift-design.md`，已合併，`odom_drift_math.py` 的 `Sample`、`wrap` 和時間處理規則照用）

> **修訂（2026-12-17，Task 5 之後）：** Task 3 的著地判斷（高度加垂直速度、`stance_height`、`stance_speed`）和下面 Global Constraints 的
> `LegConfig` 預設值已被取代：著地由小腿力矩判斷，設定是 `stance_load_fraction` 0.5、`min_load` 0.5、`velocity_tau` 0.1、`min_speed` 0.02、
> `max_gap` 0.5；`LegOdometry.update` 多了 `joint_effort` 參數，`SensorNoise` 多了 `efforts()` 和 `joint_effort_noise`（0.3）。
> 理由和數字見規格第 7 節、README「里程碑結果」和台帳的 `Ruling:`。其餘照舊。

## Global Constraints

- `odom:=ideal`（預設）和 `odom:=drift` 的行為不變；`/odom_gt` 永遠是真值，`nav_eval`、`agent_eval`、隊伍任務、策略、`robot_state_publisher` 照舊讀 `/odom_gt`、`/imu`、`/joint_states`。
- 只有 `leg_odom_node` 讀 `/imu_noisy`、`/joint_states_noisy`；它只讀**第一則** `/odom_gt` 當起點（平面位姿，第二隻狗在自己的出生座標系）。
- 只讓 `(x, y, yaw)` 和平面速度 `(vx, vy, wz)` 來自估計器；TF `base_footprint → base_link` 的 z、roll、pitch 用真值；共變異數不動。
- 座標系名稱：`odom`、`base_footprint`、`base_link`（節點參數 `odom_frame`、`footprint_frame`、`base_frame` 已有）。
- 感測器雜訊預設值（`NoiseConfig`，和 `config/sensor_noise.yaml` 完全一樣）：`seed` 1（第二隻 +1）、`gyro_noise` 0.005 rad/s、`gyro_bias_sigma` 3.0e-4 rad/s、`gyro_bias_walk` 1.0e-5 rad/s/√s、`tilt_noise` 0.005 rad、`joint_position_noise` 0.002 rad、`joint_velocity_noise` 0.05 rad/s、`max_gap` 0.5 s。
- 腿式里程計預設值（`LegConfig`，和 `config/leg_odometry.yaml` 完全一樣）：`stance_height` 0.02 m、`stance_speed` 0.2 m/s、`velocity_tau` 0.1 s、`max_gap` 0.5 s。這些都是我的預設，里程碑量測後可以調。
- yaml 的小數要寫成 `3.0e-4`、`1.0e-5`（PyYAML 把 `3e-4` 當字串）；設定檔和程式預設值各有一個測試擋著分家。
- 時間的處理（`SensorNoise`、`LegOdometry`）：同樣的時間戳或稍微亂序（往回不超過 `max_gap`）的訊息忽略；間隔 > `max_gap` 不積分；時鐘往回跳超過 `max_gap`（模擬器重開）就從真值重新起算並計入 `restarts`，節點警告。
- 測試用 `cd ~/dog_12dof_ws/robot_dog_navigation && python3 -m pytest test -q`（現在 66 個）；全部新舊測試要過。測試不能 import `xacro` 或 rclpy（不 source ROS 也要能跑）。
- 在分支 `leg-odometry` 上做。提交用 `git add <路徑> && git commit -m ... -- <路徑>`，不要帶到使用者已暫存的 `.vscode/settings.json` 和修改過的 `robot_dog_navigation/rviz/nav.rviz`，也不要碰未追蹤的 `CLAUDE.md`、`.superpowers/`；提交訊息結尾加 session 給的 `Co-Authored-By` 那一行；提交前 `grep -rlF "$GEMINI_API_KEY"` 不能有結果（金鑰用 `. ~/dog_12dof_ws/.superpowers/sdd/2026-11-10-plan5-agent-nav-chat/bin/key.sh` 載入，不要印出）。
- 開 Isaac Sim 前先 `pgrep -fc '[r]obot_dog_nav_sim.py'`，使用者自己的那個在跑就不要開；不要用 `pkill -f` 配上自己指令裡會出現的字串（會殺掉自己的 shell）；背景啟動的程序用 `&` 取 `$!`，不要用 `setsid`（會讓 `$!` 失效）。

## Review Focus

1. **沒有任何腳著地**（騰空、四腳都在動）：維持上一個速度，不能出現 NaN 或除以零。→ Task 3 `test_all_feet_off_the_ground_holds_the_velocity`。
2. **重構 drift 的程式後 `ideal`、`drift` 壞掉**（共用的參數宣告輔助、`resolve_odom` 改成回傳模式名稱）。→ Task 4 的 ideal 和 drift 冒煙測試加既有測試。
3. **朝向跨過 ±π、第二隻狗的出生朝向 −π/2**：輸出 yaw 在 (−π, π]，位置從自己的起點出發。→ Task 3 `test_second_dog_starts_from_its_own_pose`、`test_yaw_is_wrapped`。
4. **`/joint_states` 的關節順序不同、缺關節**：用名稱查，缺了丟 `KeyError`，節點丟掉那則訊息並警告，不當掉。→ Task 3 `test_missing_joint_raises_key_error`。
5. **站著不動時位置慢慢漂**（雜訊積分）：零雜訊時完全不動；有雜訊時的量要在里程碑量測裡看到。→ Task 3 `test_standing_still`、Task 5 站立量測。

---

### Task 1: 感測器雜訊

**Files:**
- Create: `robot_dog_navigation/robot_dog_navigation/sensor_noise_math.py`, `robot_dog_navigation/config/sensor_noise.yaml`
- Test: `robot_dog_navigation/test/test_sensor_noise_math.py`, `robot_dog_navigation/test/test_sensor_noise_config.py`

**Interfaces:**
- Consumes: `footprint_math.quat_to_rpy(x, y, z, w) -> (roll, pitch, yaw)`、`rpy_to_quat(roll, pitch, yaw) -> (x, y, z, w)`；`odom_drift_math.wrap(angle)`。
- Produces（Task 4 使用）：
  ```python
  @dataclass(frozen=True)
  class NoiseConfig:
      seed: int = 1; gyro_noise: float = 0.005; gyro_bias_sigma: float = 3.0e-4; gyro_bias_walk: float = 1.0e-5
      tilt_noise: float = 0.005; joint_position_noise: float = 0.002; joint_velocity_noise: float = 0.05; max_gap: float = 0.5
  class SensorNoise:
      def __init__(self, config: NoiseConfig)    # 屬性 bias（z 軸陀螺儀偏差 rad/s）、yaw_error（累積航向誤差 rad）
      def imu(self, t: float, quat_xyzw: tuple, gyro: tuple) -> tuple   # (帶雜訊的 quat_xyzw, 帶雜訊的 gyro (x, y, z))
      def joints(self, positions: Sequence[float], velocities: Sequence[float]) -> tuple   # (list, list)
  ```

- [ ] **Step 1: 寫失敗的測試** `test_sensor_noise_math.py`；`ZERO = NoiseConfig(gyro_noise=0, gyro_bias_sigma=0, gyro_bias_walk=0, tilt_noise=0, joint_position_noise=0, joint_velocity_noise=0)`：
  - `test_zero_noise_is_the_identity`：`ZERO` 下 `imu` 回傳的 quat 用 `quat_to_rpy` 比對 roll、pitch、yaw 都等於輸入（abs 1e-12），gyro 逐值相等；`joints` 回傳的兩個 list 逐值相等。
  - `test_same_seed_same_noise`：種子 1 兩次 200 步輸出逐值相同；種子 2 不同。
  - `test_yaw_error_integrates_the_gyro_error`：只留偏差（`gyro_noise=0, gyro_bias_walk=0, tilt_noise=0`，`gyro_bias_sigma` 預設）；真值 quat 是單位（yaw 0）、gyro `(0, 0, 0)`，50 Hz 從 t=0 呼叫到 t=50 s：回傳 yaw == `approx(wrap(sn.bias * 50.0), abs=1e-6)`，回傳 gz == `approx(sn.bias)`。
  - `test_tilt_noise_leaves_yaw_alone`：只留 `tilt_noise`；2000 次（t 遞增）的 roll、pitch 標準差各在 0.005 的 ±15% 內，yaw 都等於輸入（abs 1e-9）。
  - `test_yaw_is_wrapped`：偏差設成讓累積航向誤差超過 π（`gyro_bias_sigma=0` 加 `gyro_bias_walk=0`，再把 `sn.bias = 1.0` 直接設）；跑 5 s 後輸出 yaw 在 `(-π, π]` 且 quat 的範數 == 1（abs 1e-12）。
  - `test_bad_time_steps`：同樣的 t、倒退 0.1 s、間隔 10 s 都不改變 `yaw_error`；下一個正常 0.02 s 又開始積分；不丟例外。
  - `test_joint_noise`：只留 `joint_position_noise`、`joint_velocity_noise`；2000 次的差值標準差各在 0.002、0.05 的 ±15% 內。
- [ ] **Step 2: 跑測試，確認失敗**：`cd ~/dog_12dof_ws/robot_dog_navigation && python3 -m pytest test/test_sensor_noise_math.py -q`。Expected: `ModuleNotFoundError: robot_dog_navigation.sensor_noise_math`。
- [ ] **Step 3: 實作** `sensor_noise_math.py`（`random.Random(seed)`，不 import ROS 和 numpy）。固定的抽樣順序（同種子才會重現）：`__init__` 先抽起始偏差 `gauss(0, gyro_bias_sigma)`；每次 `imu` 依序抽 gx、gy、gz 的白雜訊、roll、pitch 雜訊，再做偏差漫步 `gauss(0, gyro_bias_walk·√dt)`。航向誤差：`err_z = bias + 白雜訊_z`，`yaw_error += err_z·dt`（只在 `0 < dt ≤ max_gap` 時；第一次呼叫只記時間），輸出 gz = 真值 gz + `err_z`，輸出 yaw = `wrap(真值 yaw + yaw_error)`，roll、pitch 各加 `tilt_noise` 的白雜訊，再用 `rpy_to_quat`。`joints` 每個位置和速度各加獨立的白雜訊。
- [ ] **Step 4: 寫設定檔** `config/sensor_noise.yaml`（`/**: ros__parameters:` 底下放 `NoiseConfig` 全部八個預設值，每個值旁一行註解；註解說明這些是猜的、要換成真感測器的規格）和 `test_sensor_noise_config.py::test_sensor_noise_yaml_matches_the_defaults`（做法同 `test_odom_drift_config.py`：yaml 的 `['/**']['ros__parameters'] == dataclasses.asdict(NoiseConfig())`，且型別相同）。
- [ ] **Step 5: 跑測試，確認通過**：`python3 -m pytest test -q`。Expected: 全部通過。
- [ ] **Step 6: 提交**：`git add` 上面四個檔案，訊息 `navigation: SensorNoise, a noisy IMU and joint states for the leg odometry`，用 `-- ` 帶這些路徑。

### Task 2: 腿的正運動學

**Files:**
- Create: `robot_dog_navigation/robot_dog_navigation/leg_kinematics_math.py`
- Test: `robot_dog_navigation/test/test_leg_kinematics_math.py`

**Interfaces:**
- Produces（Task 3 使用）：
  ```python
  class LegChain:
      name: str                      # 'FL'
      joint_names: tuple             # ('FL_hip_joint', 'FL_thigh_joint', 'FL_calf_joint')，由機身到腳的順序
      @classmethod
      def from_urdf(cls, urdf_xml: str, foot_link: str, base_link: str = 'base_link') -> 'LegChain'
      def foot(self, q: Sequence[float]) -> tuple   # (位置 numpy (3,)、雅可比 numpy (3, n))，機身座標系
  def load_legs(urdf_xml: str, base_link: str = 'base_link') -> dict   # {'FL': LegChain, 'FR': ..., 'RL': ..., 'RR': ...}，由 FL_foot、FR_foot、RL_foot、RR_foot
  ```
  `urdf_xml` 是任何含 `<joint>` 元素的 XML 字串（URDF 或 `robot_dog_core.xacro`，後者不經 xacro 處理就能用 `xml.etree` 解析）。

- [ ] **Step 1: 寫失敗的測試** `test_leg_kinematics_math.py`；fixture `CORE = open('<repo>/robot_dog_description/urdf/robot_dog_core.xacro').read()`（路徑用 `os.path.dirname(__file__)` 往上找）：
  - `test_four_legs_with_three_joints`：`load_legs(CORE)` 的鍵是 `['FL','FR','RL','RR']`，`FL` 的 `joint_names == ('FL_hip_joint', 'FL_thigh_joint', 'FL_calf_joint')`。
  - `test_zero_pose_foot_positions`：`q = (0, 0, 0)` 時腳的位置（abs 1e-12）：FL (0.2, 0.14, −0.32)、FR (0.2, −0.14, −0.32)、RL (−0.2, 0.14, −0.32)、RR (−0.2, −0.14, −0.32)。（這些數字由 xacro 的關節原點相加得到；不符時先查 xacro 再查程式。）
  - `test_foot_matches_the_closed_form`：FL，`q = (0.3, 0.5, −1.0)`，測試裡用 numpy 另外算 `hip_origin + Rx(q0)@(0, 0.1, 0) + Rx(q0)@Ry(q1)@((0, 0, −0.16) + Ry(q2)@(0, 0, −0.16))`（`hip_origin = (0.2, 0.04, 0)`），位置 == `approx(…, abs=1e-12)`。
  - `test_jacobian_matches_finite_differences`：四條腿，固定種子的 5 組隨機 q，中央差分（eps 1e-6）和 `foot(q)[1]` 差 < 1e-6。
  - `test_unknown_foot_raises`：`LegChain.from_urdf(CORE, 'XX_foot')` 丟 `ValueError`。
- [ ] **Step 2: 跑測試，確認失敗**：`python3 -m pytest test/test_leg_kinematics_math.py -q`。Expected: `ModuleNotFoundError: robot_dog_navigation.leg_kinematics_math`。
- [ ] **Step 3: 實作** `leg_kinematics_math.py`：解析所有 `<joint>`（`type`、`parent`、`child`、`origin xyz rpy`、`axis`），從 `foot_link` 沿 `child → parent` 往上走到 `base_link`；鏈上的 `revolute` 關節是關節變數（`fixed` 只貢獻固定變換）。每個關節的變換是「原點平移和 rpy 旋轉，再繞軸轉 q」；雅可比第 j 欄 = `軸_j（機身座標系）× (腳位置 − 關節 j 位置)`。找不到鏈、或鏈上沒有 revolute 時丟 `ValueError`。
- [ ] **Step 4: 跑測試，確認通過**：`python3 -m pytest test -q`。Expected: 全部通過。
- [ ] **Step 5: 提交**：兩個檔案，訊息 `navigation: forward kinematics and jacobians of the four legs from the URDF`。

### Task 3: 腿式里程計

**Files:**
- Create: `robot_dog_navigation/robot_dog_navigation/leg_odometry_math.py`, `robot_dog_navigation/config/leg_odometry.yaml`
- Test: `robot_dog_navigation/test/test_leg_odometry_math.py`, `robot_dog_navigation/test/test_leg_odometry_config.py`

**Interfaces:**
- Consumes: `LegChain`、`load_legs`（Task 2）；`odom_drift_math.Sample`（`namedtuple 'x y yaw vx vy wz'`）、`wrap`；`footprint_math.quat_to_rpy`、`rpy_to_quat`。
- Produces（Task 4 使用）：
  ```python
  @dataclass(frozen=True)
  class LegConfig:
      stance_height: float = 0.02; stance_speed: float = 0.2; velocity_tau: float = 0.1; max_gap: float = 0.5
  class LegOdometry:
      def __init__(self, legs: dict, config: LegConfig)   # 屬性 contacts（上一次各腿的權重 dict）、body_velocity（機身座標系 (vx, vy, vz)）、restarts
      def update(self, t: float, joint_pos: Mapping, joint_vel: Mapping, quat_xyzw: tuple, gyro: tuple,
                 truth_pose: tuple) -> Sample   # joint_pos / joint_vel 以關節名稱查；truth_pose = (x, y, yaw) 只在起點（第一次和時鐘重開）使用
  ```

演算法（這些決定測試依賴它，照做）：
1. 第一次呼叫：起點 `(x0, y0, yaw0) = truth_pose`，記下 IMU yaw `imu_yaw0`；回傳 `Sample(x0, y0, yaw0, 0, 0, gyro_z)`。時間規則見 Global Constraints；時鐘重開時用目前的 `truth_pose` 重新起算並清掉濾波。
2. `yaw_odom = wrap(yaw0 + wrap(imu_yaw − imu_yaw0))`；`R` = 由 (IMU roll、IMU pitch、`yaw_odom`) 組成的機身到 odom 的旋轉矩陣。
3. 每條腿用名稱取出該腿 `chain.joint_names` 的 q、q̇（缺了丟 `KeyError`），`p, J = chain.foot(q)`，`v = J @ q̇`，`u = v + gyro × p`（機身座標系）；`h = (R @ p)[2]`，`vz = (R @ u)[2]`。
4. `h_min` = 四隻腳 `h` 的最小值；權重 `w = max(0, 1 − (h − h_min)/stance_height)`，且 `|vz| ≥ stance_speed` 時 `w = 0`。
5. `Σw > 0`：量測 `v_meas = −Σ(w·u)/Σw`（機身座標系）；濾波未初始化時 `v_f = v_meas`，否則 `v_f += dt/(velocity_tau + dt)·(v_meas − v_f)`。`Σw = 0`：維持 `v_f`（未初始化則是 0）。
6. `v_world = R @ v_f`；`x += v_world[0]·dt`、`y += v_world[1]·dt`（用新的速度）。
7. 回傳 `Sample(x, y, yaw_odom, vx, vy, gyro_z)`，其中 `(vx, vy)` 是 `v_world` 的水平分量轉到 `yaw_odom` 的 footprint 座標系。

- [ ] **Step 1: 寫失敗的測試** `test_leg_odometry_math.py`。輔助：`LEGS = load_legs(CORE)`；`STAND = (0.0, 0.7, −1.4)`（四條腿同一組 q，腳等高）；`rates(q, V, w)` 對每條腿 `qd = solve(J, −V − w × p)`，使 `u = −V`；`run(V, w=(0,0,0), steps, dt=0.02, anchor=(0,0,0), imu_yaw0=0.0, lift=())` 從 t=0 呼叫 `update`（IMU 的 yaw = `imu_yaw0 + w_z·t`，gyro = `w`），`lift` 內的腿用抬高的 q（thigh 加 0.5 rad、calf 減 0.6 rad；測試先 assert 它的腳比 STAND 的高 > 0.05 m，且 `qd` 設成大數字亂值）；回傳最後的 `Sample` 和 `LegOdometry`。測試：
  - `test_straight_walk_recovers_the_velocity`：`V=(0.3,0,0)`、100 步 → `x == approx(0.6, abs=1e-9)`、`y == approx(0, abs=1e-9)`、`vx == approx(0.3)`、四條腿的 `contacts` 都是 1.0。
  - `test_turning_walk_follows_the_arc`：`V=(0.3,0,0)`、`w=(0,0,0.5)`、100 步 → `x == approx(0.6·sin(1.0), abs=1e-2)`、`y == approx(0.6·(1−cos(1.0)), abs=1e-2)`、`yaw == approx(1.0, abs=1e-9)`。
  - `test_swing_leg_is_ignored`：`lift=('FL',)` → `x == approx(0.6, abs=1e-9)`，`contacts['FL'] == 0.0`，其餘 1.0。
  - `test_all_feet_off_the_ground_holds_the_velocity`：前 10 步正常走 `V=(0.3,0,0)`，之後 10 步四條腿的 `qd` 讓 `u = (0, 0, −0.5)`（`|vz| = 0.5 > 0.2`）→ 所有 `contacts == 0`、`body_velocity` 還是 (0.3, 0, 0)、`x == approx(0.3·20·0.02, abs=1e-9)`、全程沒有 NaN。
  - `test_standing_still`：`V=0`、1000 步 → 位置等於起點（abs 1e-12）。
  - `test_second_dog_starts_from_its_own_pose`：`anchor=(−1.5, 2.0, −π/2)`、`imu_yaw0=−π/2`、`V=(0.3,0,0)`、50 步 → `(x, y) == approx((−1.5, 2.0 − 0.3), abs=1e-9)`、`yaw == approx(−π/2)`。
  - `test_yaw_is_wrapped`：`anchor=(0,0,3.1)`、`imu_yaw0=3.1`、`w=(0,0,1.0)`、50 步 → `−π < yaw ≤ π` 且 `yaw == approx(4.1 − 2π, abs=1e-9)`。
  - `test_missing_joint_raises_key_error`：`joint_pos` 少一個關節 → `KeyError`；關節 dict 的順序打亂不影響結果（和正常順序的 `x` 相同）。
  - `test_bad_time_steps`、`test_clock_restart_reanchors`：行為同 `DriftIntegrator` 的兩個同名測試（同時間戳、倒退 0.1 s、間隔 10 s 的位置不變；時鐘倒退 100 s 後位置回到新的 `truth_pose`，`restarts == 1`，下一步照常積分）。
  - `test_leg_odometry_yaml_matches_the_defaults`（`test_leg_odometry_config.py`）：yaml 的 `['/**']['ros__parameters']` 等於 `dataclasses.asdict(LegConfig())` 且型別相同。
- [ ] **Step 2: 跑測試，確認失敗**：`python3 -m pytest test/test_leg_odometry_math.py test/test_leg_odometry_config.py -q`。Expected: `ModuleNotFoundError` 和 `FileNotFoundError`。
- [ ] **Step 3: 實作** `leg_odometry_math.py`（演算法照上面）和 `config/leg_odometry.yaml`（四個預設值加註解，小數寫 `0.02`、`0.2`、`0.1`、`0.5`）。
- [ ] **Step 4: 跑測試，確認通過**：`python3 -m pytest test -q`。Expected: 全部通過。
- [ ] **Step 5: 提交**：上面四個檔案，訊息 `navigation: LegOdometry, body velocity from the stance feet and the IMU heading`。

### Task 4: 節點、啟動檔、`odom:=legs`

**Files:**
- Create: `robot_dog_navigation/robot_dog_navigation/dataclass_params.py`, `.../sensor_noise_node.py`, `.../leg_odom_node.py`, `robot_dog_navigation/launch/leg_odom.launch.py`
- Modify: `robot_dog_navigation/robot_dog_navigation/launch_args.py`, `.../odom_footprint_node.py`, `robot_dog_navigation/launch/bridge.launch.py`, `robot_dog_navigation/launch/nav.launch.py`, `robot_dog_navigation/setup.py`, `robot_dog_navigation/README.md`
- Test: `robot_dog_navigation/test/test_launch_args.py`

**Interfaces:**
- Consumes: `NoiseConfig`/`SensorNoise`（Task 1）、`load_legs`（Task 2）、`LegConfig`/`LegOdometry`（Task 3）、`drift_seed(namespace, base)`。
- Produces（Task 5、6 使用）：
  ```python
  def resolve_odom(odom: str) -> str      # launch_args.py：'ideal' | 'drift' | 'legs'（不分大小寫、去頭尾空白）；其他 ValueError('odom:=%s：只能是 ideal、drift 或 legs')
  def declare_dataclass(node, cls) -> object   # dataclass_params.py：把 cls 每個欄位宣告成節點參數（dynamic_typing，整數可給浮點欄位），回傳用參數值建好的 cls 實例
  ```
  節點 `sensor_noise_node`（訂閱 `imu`、`joint_states`，發布 `imu_noisy`、`joint_states_noisy`）、`leg_odom_node`（訂閱 `joint_states_noisy`、`imu_noisy`、第一則 `odom_gt`；發布 `legs_odom` nav_msgs/Odometry 和 `legs/base_lin_vel` geometry_msgs/TwistStamped）；`odom_footprint_node` 新增布林參數 `legs`；`launch/leg_odom.launch.py` 參數 `namespace`（預設 `''`），啟動這兩個節點；`bridge.launch.py odom:=legs` 會 include 它並讓 `odom_footprint_node` 設 `legs: True`。

- [ ] **Step 1: 寫失敗的測試**：`test_launch_args.py` 的 `test_resolve_odom` 改成 `resolve_odom('ideal') == 'ideal'`、`resolve_odom(' Drift ') == 'drift'`、`resolve_odom('LEGS') == 'legs'`，`'real'` 和 `''` 丟 `ValueError` 且訊息含「ideal、drift 或 legs」。
- [ ] **Step 2: 跑測試，確認失敗**：`python3 -m pytest test/test_launch_args.py -q`。Expected: `test_resolve_odom` 失敗（回傳布林）。
- [ ] **Step 3: 實作 `resolve_odom` 的新回傳值**，並更新呼叫它的 `bridge.launch.py`（`drift = mode == 'drift'`）和 `nav.launch.py`（只驗證）。`python3 -m pytest test -q` 全過。
- [ ] **Step 4: 實作 `dataclass_params.declare_dataclass`**，把 `odom_footprint_node.make_drift` 的參數宣告改用它；行為不變（冒煙測試在 Step 8）。
- [ ] **Step 5: 實作兩個新節點**（相對的 topic 名稱，所以 `dog2` 命名空間自然成立）：
  - `sensor_noise_node`：參數用 `declare_dataclass(self, NoiseConfig)`；`imu` 訊息的 orientation 和 angular_velocity 換成 `SensorNoise.imu` 的輸出（其餘欄位不動），`joint_states` 的 position、velocity 換成 `joints` 的輸出（name、effort 不動），時間用 `header.stamp`；`log` 一行起始偏差。
  - `leg_odom_node`：參數 `LegConfig` 欄位和 `robot_description`（字串，和 `robot_state_publisher` 一樣由 launch 給）；`load_legs(robot_description)`；第一則 `odom_gt` 用 `split_footprint` 取平面起點後不再處理它；每則 `joint_states_noisy`（配上最新的 `imu_noisy`，兩者任一還沒到、起點還沒有就略過）呼叫 `LegOdometry.update`，`KeyError` 時丟掉那則訊息並 `warn`（節流）；發布 `legs_odom`（`odom` → `base_footprint`，平面位姿、twist）和 `legs/base_lin_vel`（`base_link`，`body_velocity`）；`restarts` 增加時 `warn`。
- [ ] **Step 6: 實作 `odom_footprint_node` 的 `legs` 模式**：`legs` 為真時不用 `odom_gt` 觸發發布，而是訂閱 `legs_odom`，每則用它的 x、y、yaw、twist 和**最新一則** `odom_gt` 的 z、roll、pitch 發布 `/odom` 與兩個 TF（stamp 用 `legs_odom` 的）；還沒有 `odom_gt` 時略過；`legs` 和 `drift` 同時為真時丟錯。`ideal` 和 `drift` 的程式路徑逐位元不變。
- [ ] **Step 7: 啟動檔和打包**：`leg_odom.launch.py`（xacro 處理 `robot_dog.urdf.xacro`（`sim_mode:=none`）得 `robot_description`；`sensor_noise_node` 參數 `[use_sim_time, config/sensor_noise.yaml, {'seed': drift_seed(namespace, yaml 的 seed)}]`；`leg_odom_node` 參數 `[use_sim_time, config/leg_odometry.yaml, {'robot_description': …}]`）；`bridge.launch.py` 在 `legs` 時 include 它（傳 `namespace`）並設 `odom_footprint_node` 的 `legs: True`；`nav.launch.py` 的說明補上 `odom:=legs`；`setup.py` 加兩個 console script；README 補上節點表、`odom` 參數說明和「腿式里程計」小節（資料流、設定表標明「預設值，是猜的」、已知限制：平地、點足、IMU 無加速度計融合）。
- [ ] **Step 8: 冒煙測試（不開模擬器）**：`cd ~/dog_12dof_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install --packages-select robot_dog_navigation && source install/setup.bash`。scratchpad 的一次性 python（不進 repo）以 50 Hz 發 10 s 的合成資料：`/odom_gt`（直線 0.4 m/s、z 0.3）、`/imu`（單位方向、角速度 0）、`/joint_states`（用 Task 2、3 的測試輔助：站姿 q、`qd = J⁻¹(−V)`，關節名稱用 xacro 的 12 個），收 `/odom`。三種啟動各跑一次（`ros2 launch robot_dog_navigation bridge.launch.py odom:=…` 放背景取 `$!`，用 `kill -INT` 關）：`ideal` → 誤差 0.000e+00、`drift` 參數 False；`drift` → 誤差 > 0.001 m；`legs` → `/odom` 收到、有限、10 s 後位置在 4.0 ± 0.4 m、`base_link` z 還是 0.3、log 有 `sensor_noise_node` 和 `leg_odom_node` 啟動；`odom:=real` → 啟動錯誤「只能是 ideal、drift 或 legs」。再用 `namespace:=dog2 odom:=legs` 確認 `/dog2/legs_odom` 有資料。
- [ ] **Step 9: 跑測試，確認通過**：`python3 -m pytest test -q`。Expected: 全部通過。
- [ ] **Step 10: 提交**：上面列的檔案，訊息 `navigation: odom:=legs, the leg odometry as Nav2's odometry (default ideal)`。

### Task 5: 里程碑量測（有條件的停點）

**Files:**
- 一次性腳本放 scratchpad（不進 repo）：`legs_probe.py`（量測）、沿用 `live/bin/stack.sh` 和 `drift_eval.sh` 的做法。
- Modify: `robot_dog_navigation/README.md`

**Interfaces:**
- Consumes: `leg_odom.launch.py`（Task 4）；Nav2 這次用 `odom:=ideal`（真值導航，估計器只是旁觀，不影響軌跡）。

- [ ] **Step 1: 寫量測腳本** `legs_probe.py [ns]`：訂閱 `/odom_gt`、`/legs_odom`、`/legs/base_lin_vel`；(a) 站立：腳本開始後前 60 s 且真值速度 < 0.02 m/s 的時段，`/legs_odom` 位置對起點的最大位移；(b) 走路：真值機身速度（`/odom_gt` 的 twist，機身座標系）大小 ≥ 0.2 m/s 時，`|估計 − 真值| / |真值|` 的中位數和 p95，以及 `vx`、`vy` 的平均偏差；(c) 位置：用時間戳配對，`/legs_odom` 對 `/odom_gt` 的平面距離，印出最大、最後、四分位進度的值（同 `drift_probe.py`）；收到 SIGTERM 時印出。
- [ ] **Step 2: 量測**：`--no-camera` headless；先開 Nav2（`nav.launch.py slam:=False`，`odom:=ideal`）再另開 `ros2 launch robot_dog_navigation leg_odom.launch.py`；站著 60 s（`legs_probe` 的 (a)）後跑 `nav_eval`（走路，(b)、(c)）。Expected（里程碑，spec 成功條件 3）：走路時估計機身速度的中位數相對誤差 ≤ 25%，站立 60 s 位置漂移 ≤ 0.05 m。
- [ ] **Step 3: 未達標時**：只調 `LegConfig` 的三個參數（`stance_height`、`stance_speed`、`velocity_tau`；同步改 `leg_odometry.yaml` 和 `LegConfig` 預設，兩邊一致），最多再量三次，每次記下參數和結果。三次內還是不達標就**停下來**：把數字寫進台帳和 README 的「里程碑結果」，向使用者報告，**不做 Task 6、不合併**（這是 spec 規定的停點，由使用者決定）。
- [ ] **Step 4: 達標時**：在 README 的腿式里程計小節寫上里程碑結果（站立漂移、走路速度誤差的中位數和 p95、`legs_odom` 對真值的最大和最後位置誤差、使用的參數），提交 `navigation: leg odometry milestone numbers in the README`（以及調過參數的 yaml 和程式）。

### Task 6: `odom:=legs` 的導航實測

**Files:**
- Modify: `robot_dog_navigation/README.md`
- 一次性腳本放 scratchpad（沿用 Task 5 和 `live/bin/` 的）。

- [ ] **Step 1: 一隻狗**：`--no-camera`，`nav.launch.py slam:=False odom:=legs`，`drift_probe.py` 加 `nav_eval`。Expected（spec 成功條件 4）：`[NAV] PASS 5/5` 且最大定位誤差 ≤ 0.2 m；沒達到也照實記，不為了過而改模型。若最大定位誤差在 0.2 m 附近（0.15–0.25），再跑一次並兩次都記。
- [ ] **Step 2: 兩隻狗**：`--dogs 2`，`nav.launch.py dogs:=2 odom:=legs`，兩隻同時各走兩個目標（`send_goal 2.6 2.0`、`send_goal 0 0`；`send_goal --ns dog2 -2.5 -0.3 180`、`send_goal --ns dog2 -1.5 2.0`）。Expected：四個目標都到達，沒有 Nav2 當掉，兩隻的 `/odom` 對真值都在漂而且不同，`progress failures` 為 0。
- [ ] **Step 3: 寫 README**：對照表（`ideal`、`drift`、`legs` 各一行：結果、用時、sideways、定位誤差平均／最大、`/odom` 對真值的最大和最後誤差，`drift` 那行用已合併的數字：5/5、80.5 s、6%、0.037 / 0.067、0.342）、兩隻狗的結果、限制（只測定位模式、平地、點足、沒有加速度計、感測器雜訊是猜的、每格一次）。
- [ ] **Step 4: 提交**：`git add robot_dog_navigation/README.md`，訊息 `navigation: odom:=legs results (nav_eval, two dogs) in the README`。關掉模擬器和 Nav2（`pgrep -fc '[r]obot_dog_nav_sim.py'` 為 0）。
