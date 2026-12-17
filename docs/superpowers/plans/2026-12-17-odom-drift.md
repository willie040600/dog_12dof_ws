# 會漂的里程計 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** `nav.launch.py odom:=drift` 讓導航用的 `/odom` 和 TF `odom → base_footprint` 變成會漂的里程計，預設 `odom:=ideal` 和現在逐位元相同，再用 `nav_eval` 量 AMCL 撐不撐得住。

**Architecture:** 純 Python 的 `DriftIntegrator`（`odom_drift_math.py`）把 `/odom_gt` 的真實平面速度加上比例誤差、白雜訊和轉向偏差後重新積分；`odom_footprint_node` 在 `drift` 時用它的位姿和速度發布 `/odom` 與 TF，高度、roll、pitch 仍用真值。`/odom_gt` 不動，評估照舊用它。

**Tech Stack:** Python 3.12（標準庫 `random`、`math`、`dataclasses`）、rclpy、ROS 2 Jazzy launch、pytest；實測用 Isaac Sim `--headless --no-camera` 加 `nav_eval`。

**Spec:** `docs/superpowers/specs/2026-12-17-odom-drift-design.md`

## Global Constraints

- 預設 `odom:=ideal`，行為和現在逐位元相同；`/odom_gt` 永遠是真值，`nav_eval`、`agent_eval` 和隊伍任務照舊讀它。
- 只讓 `(x, y, yaw)` 和平面速度 `(vx, vy, wz)` 漂；TF `base_footprint → base_link` 的 z、roll、pitch 用真值；共變異數不動。
- 誤差模型的預設值（放 `config/odom_drift.yaml`，程式裡的 `DriftConfig` 預設要完全一樣）：`seed` 1（第二隻 2）、`scale_sigma` 0.03（`vx`、`vy`、`wz` 各抽一個，N(1, σ) 截在 ±2σ，每次執行固定）、`velocity_noise` 0.02 m/s、`yaw_rate_noise` 0.005 rad/s、`yaw_bias_sigma` 3e-4 rad/s（起始偏差，N(0, σ)）、`yaw_bias_walk` 1e-5 rad/s/√s、`max_gap` 0.5 s。
- 起點取第一則訊息的真值位姿；同樣的時間戳或稍微亂序（往回不超過 `max_gap`）的訊息忽略；`dt > max_gap` 不積分；時鐘往回跳超過 `max_gap`（模擬器重開）就從真值重新起算（最終審查後的修正）。
- 不做估計器，不碰 SLAM 模式、行走策略、agent、GUI。
- 測試用 `cd ~/dog_12dof_ws/robot_dog_navigation && python3 -m pytest test -q`（現在 51 個）；全部新舊測試要過。
- 提交用 `git add <路徑> && git commit -m ... -- <路徑>`，不要帶到使用者已暫存的 `.vscode/settings.json` 和修改過的 `robot_dog_navigation/rviz/nav.rviz`；提交訊息結尾加 session 給的 `Co-Authored-By` 那一行；提交前 `grep -rlF "$GEMINI_API_KEY"` 不能有結果（金鑰用 `. ~/dog_12dof_ws/.superpowers/sdd/2026-11-10-plan5-agent-nav-chat/bin/key.sh` 載入，不要印出）。
- 開 Isaac Sim 前先 `pgrep -af robot_dog_nav_sim`，使用者自己的那個在跑就不要開；關閉模擬器和 Nav2 時不要用 `pkill -f` 配上自己指令裡會出現的字串（會殺掉自己的 shell）。

## Review Focus

1. **`ideal` 預設被動到**：`/odom` 的平面位姿必須仍等於 `/odom_gt`。→ Task 3 的 ideal 實測（最大誤差 < 0.02 m）。
2. **時間戳異常**（模擬重啟時間倒退、暫停造成大缺口）：不能讓位置跳掉或爆掉。→ Task 1 `test_bad_time_steps`。
3. **朝向跨過 ±π**：輸出的 yaw 要留在 (−π, π]，四元數不能不連續。→ Task 1 `test_yaw_is_wrapped`。
4. **第二隻狗**：起點是它自己出生座標系的位姿（不是 0），而且種子和第一隻不同。→ Task 1 `test_first_update_anchors_at_the_truth`、Task 2 `test_drift_seed`。
5. **設定檔和程式預設值分家**：改一邊忘了另一邊。→ Task 2 `test_drift_yaml_matches_the_defaults`。

---

### Task 1: 漂移的計算

**Files:**
- Create: `robot_dog_navigation/robot_dog_navigation/odom_drift_math.py`
- Test: `robot_dog_navigation/test/test_odom_drift_math.py`

**Interfaces:**
- Produces（Task 2 使用）：
  ```python
  @dataclass(frozen=True)
  class DriftConfig:
      seed: int = 1; scale_sigma: float = 0.03; velocity_noise: float = 0.02; yaw_rate_noise: float = 0.005
      yaw_bias_sigma: float = 3e-4; yaw_bias_walk: float = 1e-5; max_gap: float = 0.5
  Sample = namedtuple('Sample', 'x y yaw vx vy wz')   # 漂移的位姿（odom 座標系）和「量到的」機身速度
  class DriftIntegrator:
      def __init__(self, config: DriftConfig)          # 屬性 scale_x, scale_y, scale_yaw, bias（rad/s）
      def update(self, t: float, x: float, y: float, yaw: float, vx: float, vy: float, wz: float) -> Sample
  ```
  `t` 是訊息時間（秒）；`(x, y, yaw)` 是這則訊息的**真值**位姿，只在第一次呼叫用來當起點；`(vx, vy, wz)` 是真值的機身座標系平面速度。

- [ ] **Step 1: 寫失敗的測試** `test_odom_drift_math.py`。`ZERO = DriftConfig(scale_sigma=0, velocity_noise=0, yaw_rate_noise=0, yaw_bias_sigma=0, yaw_bias_walk=0)`；輔助函式 `run(config, anchor, v, seconds, dt=0.02)` 從 `t=0` 呼叫 `update` 並回傳最後的 `Sample`。測試：
  - `test_zero_errors_follow_the_truth`：`ZERO`、起點 `(1.0, 2.0, 0.5)`、`vx=0.4` 走 25 s → `x == approx(1.0 + 0.4*25*cos(0.5), abs=1e-9)`、`y` 同理；弧線 `vx=0.3, wz=0.5` 走 10 s（起點 `(0,0,0)`）→ 和解析解 `x = v/w·sin(wt)`、`y = v/w·(1−cos wt)` 差 < 1e-3，`yaw == approx(5.0 − 2π)`（`wrap`）。
  - `test_first_update_anchors_at_the_truth`：起點 `(-1.5, 2.0, -π/2)`，第一次 `update(0.0, -1.5, 2.0, -π/2, 0.4, 0, 0)` 的 `x, y, yaw` 就是這三個值（第二隻狗的出生座標系）。
  - `test_same_seed_same_run`：預設設定 `seed=1` 兩次整段輸出逐值相同；`seed=2` 的 `scale_x` 與它不同。
  - `test_scale_error_is_fixed_per_run`：預設設定下 `abs(scale_x−1) ≤ 0.06`（`scale_y`、`scale_yaw` 同）；把雜訊和偏差設 0 只留比例誤差，朝 +x 筆直走 10 m（`vx=0.4`，25 s）→ `x == approx(10*scale_x, abs=1e-9)`，`y == approx(0, abs=1e-9)`。
  - `test_turn_in_place_error`：只留比例誤差，`wz=0.5` 轉 `4π` s（真值轉一圈）→ `wrap(yaw) == approx(wrap(2π*scale_yaw), abs=1e-9)`。
  - `test_error_grows_with_distance`：預設設定、種子 0～9，筆直走：每個種子 10 m 後的位置誤差 < 0.75 m；種子 0～9 的平均誤差，20 m 處 > 5 m 處。
  - `test_yaw_is_wrapped`：`ZERO`、起點 yaw 3.1、`wz=1.0` 轉 1 s → `-π < yaw ≤ π` 且 `yaw == approx(4.1 − 2π, abs=1e-9)`。
  - `test_bad_time_steps`：`ZERO`、`vx=0.4`。同一個 `t` 再呼叫、或 `t` 倒退 → 回傳和上次相同的位姿且之後的積分不受影響；`t` 跳 10 s → 位置不動，下一個正常的 0.02 s 又開始積分。
  - `test_bias_walks`：只開 `yaw_bias_walk=1e-4`（其餘 0）跑 100 步後 `bias != 0`；`yaw_bias_walk=0` 時 `bias` 不變。
  - `test_measured_velocities`：只留比例誤差和偏差，`sample.vx == approx(vx*scale_x)`、`sample.wz == approx(wz*scale_yaw + bias)`。

- [ ] **Step 2: 跑測試，確認失敗**：`cd ~/dog_12dof_ws/robot_dog_navigation && python3 -m pytest test/test_odom_drift_math.py -q`。Expected: 收集階段 `ModuleNotFoundError: robot_dog_navigation.odom_drift_math`。

- [ ] **Step 3: 實作** `odom_drift_math.py`（`random.Random(config.seed)`；不 import ROS 和 numpy）。固定的亂數順序，同種子才會重現：`__init__` 依序抽 `scale_x`、`scale_y`、`scale_yaw`（各 `1 + clip(gauss(0, σ), ±2σ)`）、`bias = gauss(0, yaw_bias_sigma)`；每次積分依序抽 `vx`、`vy`、`wz` 的白雜訊和偏差漫步 `gauss(0, yaw_bias_walk·√dt)`。量到的速度：`vx_m = vx·scale_x + n`、`vy_m` 同理、`wz_m = wz·scale_yaw + bias + n`。積分用中點法：`mid = yaw + 0.5·wz_m·dt`，`x += (vx_m·cos(mid) − vy_m·sin(mid))·dt`、`y += (vx_m·sin(mid) + vy_m·cos(mid))·dt`、`yaw = wrap(yaw + wz_m·dt)`。第一次呼叫只定起點並回傳量到的速度（不積分、不漫步）；`dt ≤ 0` 回傳上次的 `Sample` 且不改 `t`；`dt > max_gap` 只更新 `t`、不動位姿（量到的速度照常算）。

- [ ] **Step 4: 跑測試，確認通過**：同 Step 2 的指令。Expected: 全部通過。

- [ ] **Step 5: 提交**：`git add robot_dog_navigation/robot_dog_navigation/odom_drift_math.py robot_dog_navigation/test/test_odom_drift_math.py`，訊息 `navigation: DriftIntegrator, a drifting odometry from the true body velocity`，`-- ` 這兩個路徑。

### Task 2: 接到節點和啟動檔

**Files:**
- Create: `robot_dog_navigation/config/odom_drift.yaml`
- Modify: `robot_dog_navigation/robot_dog_navigation/launch_args.py`, `robot_dog_navigation/robot_dog_navigation/odom_footprint_node.py`, `robot_dog_navigation/launch/bridge.launch.py`, `robot_dog_navigation/launch/nav.launch.py`, `robot_dog_navigation/README.md`
- Test: `robot_dog_navigation/test/test_launch_args.py`、新檔 `robot_dog_navigation/test/test_odom_drift_config.py`

**Interfaces:**
- Consumes: `DriftConfig`、`DriftIntegrator.update`（Task 1）。
- Produces:
  ```python
  def resolve_odom(odom: str) -> bool        # launch_args.py：'ideal' → False，'drift' → True（不分大小寫、去頭尾空白）；其他 ValueError('odom:=%s：只能是 ideal 或 drift')
  def drift_seed(namespace: str, base: int) -> int   # '' → base；'dog2' → base + 1；其他 ValueError
  ```
  `bridge.launch.py` 新增參數 `odom`（預設 `ideal`），`nav.launch.py` 同名參數並傳給兩個 `bridge()`。`odom_footprint_node` 新增 ROS 參數 `drift`（bool，預設 False）和 `DriftConfig` 每個欄位同名的參數。

- [ ] **Step 1: 寫失敗的測試**
  - `test_launch_args.py` 加 `test_resolve_odom`（`'ideal'`、`' Drift '`、`'DRIFT'` 的結果；`'real'` 和 `''` 丟 `ValueError`）、`test_drift_seed`（`('', 1) == 1`、`('dog2', 1) == 2`、`('dog3', 1)` 丟 `ValueError`）。
  - `test_odom_drift_config.py::test_drift_yaml_matches_the_defaults`：讀 `config/odom_drift.yaml`，`['/**']['ros__parameters'] == dataclasses.asdict(DriftConfig())`。

- [ ] **Step 2: 跑測試，確認失敗**：`python3 -m pytest test/test_launch_args.py test/test_odom_drift_config.py -q`。Expected: `ImportError`（`resolve_odom`）和 `FileNotFoundError`（yaml）。

- [ ] **Step 3: 實作**
  - `config/odom_drift.yaml`：ROS 參數檔格式，`/**: ros__parameters:` 底下放 `DriftConfig` 全部七個預設值；每個值旁一行註解說它的意思和單位（`setup.py` 的 `config/*.yaml` 已會安裝它）。
  - `launch_args.py`：`resolve_odom`、`drift_seed`。
  - `odom_footprint_node.py`：宣告 `drift` 和 `DriftConfig` 欄位參數（用 `dataclasses.fields` 迴圈）；`drift` 為真時建 `DriftIntegrator` 並 log 一行（種子、三個比例誤差、起始偏差）。`on_odom` 在 `drift` 時用 `msg.header.stamp` 轉成秒當 `t`，`(x, y, yaw)` 和 `(vx, vy, wz)` 改用回傳的 `Sample`（TF 的平面部分、`/odom` 的位姿和 twist），z、roll、pitch 仍來自 `split_footprint`；不是 `drift` 時程式路徑完全不變。
  - `bridge.launch.py`：宣告 `odom`；用 `OpaqueFunction` 為 `odom_footprint_node` 組參數：`ideal` 時只有 `use_sim_time`，`drift` 時是 `[use_sim_time, config/odom_drift.yaml, {'drift': True, 'seed': drift_seed(namespace, 1)}]`（後面的覆蓋前面的）。`nav.launch.py`：宣告 `odom` 並傳給 `bridge()` 的 `launch_arguments`，docstring 補上用法。
  - `README.md`：參數表加 `odom`，節點表在 `odom_footprint_node` 一列說明 `drift` 模式；誤差模型的數字另寫一小節（先寫「預設值，需要確認」，Task 3 補實測結果）。

- [ ] **Step 4: 跑測試，確認通過**：`python3 -m pytest test -q`。Expected: 全部通過（舊的 51 個加新的）。

- [ ] **Step 5: 冒煙測試（不開模擬器）**：`cd ~/dog_12dof_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install --packages-select robot_dog_navigation && source install/setup.bash`；`ros2 launch robot_dog_navigation bridge.launch.py odom:=drift` 在背景跑；寫一個一次性的 python（放 scratchpad，不進 repo）以 50 Hz 發 10 s 的 `/odom_gt`（真值筆直走，`vx=0.4`，時間戳自己遞增）並收 `/odom`。Expected: `ros2 param get /odom_footprint_node drift` 是 True；`/odom` 的位置和真值差 > 0.001 m 且有限；`ros2 launch ... bridge.launch.py`（不加 `odom`）時同樣的腳本得到差 < 1e-9。完事後關掉 launch。

- [ ] **Step 6: 提交**：`git add` 上面列的檔案和 `config/odom_drift.yaml`、`test/test_odom_drift_config.py`，訊息 `navigation: odom:=drift makes /odom and the odom->base_footprint TF drift (default ideal)`，用 `-- ` 帶這些路徑。

### Task 3: 實測、alpha 比較、README

**Files:**
- Modify: `robot_dog_navigation/README.md`
- 一次性腳本放 scratchpad：啟動腳本（開 sim 和 Nav2，可傳 `odom:=drift` 和 `params_file:=...`）、`/odom` 對 `/odom_gt` 的探針（印出整段的最大平面距離）、跑 `nav_eval`。

**Interfaces:**
- Consumes: `odom:=drift`、`params_file:=<yaml>`（`nav.launch.py` 單隻狗已有）。

- [ ] **Step 1: ideal 基準**：`--no-camera` headless，`nav.launch.py slam:=False`（`odom` 用預設），探針加 `nav_eval`。Expected: `[NAV] PASS 5/5`；探針的最大 `/odom`–`/odom_gt` 距離 < 0.02 m（Review Focus 1）。記下總時間、平均側移、最大定位誤差。

- [ ] **Step 2: drift，AMCL 預設的 alpha 0.05**：同上加 `odom:=drift`。Expected（成功條件 2）：探針最大距離 > 0.2 m。記下 `nav_eval` 是否 5/5、每個目標的定位誤差、總時間、平均側移；通過標準是 5/5 且最大定位誤差 ≤ 0.2 m，沒過也照實記，不要為了過而改模型數字。

- [ ] **Step 3: alpha 0.1 和 0.2**：從 `config/nav2_params.yaml` 複製兩份到 scratchpad，只把 `amcl` 的 `alpha1`～`alpha5` 改成 0.1 或 0.2，用 `params_file:=` 各跑一次 `drift` 的 `nav_eval`。邊界情況（5/5 但最大定位誤差在 0.2 m 附近）再多跑一次，兩次都記。

- [ ] **Step 4: 兩隻狗簡短檢查**：`--dogs 2` 加 `nav.launch.py dogs:=2 odom:=drift`，探針同時看 `/odom`–`/odom_gt` 和 `/dog2/odom`–`/dog2/odom_gt`，`send_goal` 讓兩隻各走幾公尺。Expected: 兩隻的誤差都 > 0 且兩條曲線不同；Nav2 兩隻都沒有因此當掉。

- [ ] **Step 5: 寫 README**：`robot_dog_navigation/README.md` 的 drift 小節補上誤差模型數字（標明是預設、需要用真狗量測值替換）、Step 1–4 的結果和 alpha 比較表（`ideal`、`drift` 0.05 / 0.1 / 0.2 各一行：5/5 與否、總時間、平均側移、最大定位誤差）、這次的限制（IMU 仍完美、只測定位模式、每格一到兩次執行）。

- [ ] **Step 6: 判斷要不要做 Task 4**：若 `drift` 下 alpha 0.05 沒有 5/5，或最大定位誤差比另一個值差一倍以上，做 Task 4；否則在 README 寫「0.05 在 drift 下沒有退步，不改」並到 Step 7。

- [ ] **Step 7: 提交**：`git add robot_dog_navigation/README.md`，訊息 `navigation: drift results (nav_eval, AMCL alpha) in the README`，用 `-- ` 帶路徑。關掉模擬器和 Nav2（`left: 0`）。

### Task 4（只在 Task 3 Step 6 判斷需要時）: drift 模式專用的 AMCL alpha

**Files:**
- Modify: `robot_dog_navigation/config/make_nav2_params.py`, `robot_dog_navigation/robot_dog_navigation/launch_args.py`, `robot_dog_navigation/launch/nav.launch.py`, `robot_dog_navigation/README.md`
- Create（由 `make_nav2_params.py` 產生）: `config/nav2_params_drift.yaml`, `config/nav2_params_drift_dog1.yaml`, `config/nav2_params_drift_dog2.yaml`
- Test: `robot_dog_navigation/test/test_nav2_params.py`, `robot_dog_navigation/test/test_launch_args.py`

**Interfaces:**
- Produces: `DRIFT_ALPHA`（`make_nav2_params.py` 的常數，值取 Task 3 表裡較好的那個）；`params_files(dogs: str, share: str, drift: bool = False) -> list[str]`（`drift` 為真時回傳 `_drift` 版的檔名）。

- [ ] **Step 1: 寫失敗的測試**：`test_nav2_params.py` 加：drift 版的 `amcl` 五個 alpha 都等於 `DRIFT_ALPHA` 且其餘參數和對應的非 drift 檔相同（用 `without alpha` 的比較）；committed 的三個 `_drift` 檔等於產生器的輸出。`test_launch_args.py` 加 `params_files('1', '/s', True) == ['/s/config/nav2_params_drift.yaml']`，兩隻狗同理，且預設參數的結果不變。
- [ ] **Step 2: 跑測試，確認失敗**：`python3 -m pytest test/test_nav2_params.py test/test_launch_args.py -q`。Expected: 失敗（沒有 `DRIFT_ALPHA`、`params_files` 沒有第三個參數）。
- [ ] **Step 3: 實作**：`make_nav2_params.py` 加 `DRIFT_ALPHA` 和 `drift_variant(params)`（複製後只改 alpha），`main()` 多寫三個 `_drift` 檔；`params_files` 加 `drift` 參數；`nav.launch.py` 用 `resolve_odom(...)` 的結果選檔（單隻狗的 `params_file` 若使用者明確給了就維持原樣）。重新產生 yaml：`python3 config/make_nav2_params.py`。
- [ ] **Step 4: 跑測試，確認通過**：`python3 -m pytest test -q`。Expected: 全部通過。
- [ ] **Step 5: 用新設定重跑 `drift` 的 `nav_eval`**：Expected: 結果和 Task 3 表中那一行一致或更好；把這一行補進 README 表並說明為什麼 drift 模式用不同的 alpha。
- [ ] **Step 6: 提交**：上面列的檔案，訊息 `navigation: the AMCL alpha for odom:=drift`，用 `-- ` 帶路徑。
