# 腿式里程計：用關節和 IMU 估計 Nav2 用的 /odom — 設計

日期：2026-12-17
前幾份 spec：`2026-12-17-odom-drift-design.md`（`odom:=drift`，誤差數字是估的）、`2026-11-01-robot-dog-isaac-nav2-design.md`
（模擬、`/odom_gt`、策略的 `base_lin_vel` 用真值）、`2026-12-02-two-dogs-design.md`（`/dog2` 命名空間）。
來源：2026-12-17 的專案審查第 3 點的第二階段，使用者回覆「先做估計器」，並決定：**輸出只給 Nav2，策略不動；自己寫小型的，不用 robot_localization**。

## 1. 為什麼、要做到什麼

`odom:=drift` 讓導航在「有漂移的里程計」下測試過了，但它的誤差數字（3% 比例誤差、每分鐘約 1° 轉向偏差）是我們估的。
真狗的 `/odom` 只能從關節編碼器和 IMU 算出來：腳著地時不動，從腳相對機身的速度反推機身速度，再用 IMU 的航向積分。
這份設計做出這個估計器，在模擬裡跑，讓誤差由**實際的運動學、步態和感測器雜訊**產生，而不是我們假設。同一份程式之後可以搬到真狗，
只需把感測器雜訊換成真的。

使用者的決定：
- 估計器只給 Nav2 的 `/odom` 和 TF `odom → base_footprint`；行走策略仍在模擬裡吃真值的 `base_lin_vel`（餵策略是閉迴路，另一個比較大的工作）。
- 自己寫小型估計器（純 Python，單元測試），不用 `robot_localization` 的 EKF；沒有加速度計融合。

### 成功條件

1. `odom:=ideal`（預設）和 `odom:=drift` 的行為不變：既有測試全過；ideal 的 `/odom` 對 `/odom_gt` 最大差 < 0.02 m。
2. 新的純 Python 單元測試全過（正運動學、著地判斷、機身速度、航向與積分、感測器雜訊），不需要模擬器和網路。
3. **先量再接**（里程碑）：模擬裡 `--no-camera`，走直線時估計的機身速度要和真值夠接近。標準（我的預設，需要你確認）：
   中位數相對誤差 ≤ 25%，站著不動 60 s 位置漂移 ≤ 0.05 m。**沒達到就停下來報告數字**，只在著地判斷的參數內做有限的調整；
   不達標就不做第 4 條、不合併，把數字報告給使用者決定。
4. 達標後：`odom:=legs` 開 AMCL 跑 `nav_eval`，**5/5 且最大定位誤差 ≤ 0.2 m**（和 `drift` 同一個標準）；沒達到也是答案，照實記下。
5. 表格：同一條路線上，`legs` 的 `/odom` 對真值的最大誤差、最後誤差，和 `drift` 的 0.34 m / 0.07 m 並排；
   兩隻狗各自的 `/odom` 都在漂而且不同，Nav2 沒有當掉。
6. 現有測試全部通過。

### 非目標

- 不改行走策略，不把估計速度餵給策略。
- 不做 EKF、不用加速度計（IMU 只用方向和角速度）。之後要換成 `robot_localization`，腿式速度模組可以直接沿用。
- 不估高度、roll、pitch：TF `base_footprint → base_link` 仍用真值（和 drift 一樣）。估計器內部用 IMU 的 roll、pitch。
- 只假設平地（公寓是平的）；沒有樓梯、斜坡。
- 不碰 SLAM 模式，只測定位模式。

## 2. 做法的比較

| 做法 | 結果 |
|---|---|
| **A. 自己寫的小型里程計**（選這個） | 正運動學 + 著地腳反推機身速度 + 陀螺儀航向積分；純 Python 可單元測試；缺點：沒有加速度計融合，每步的速度比較抖（位置是積分，抖動會自己抵銷一部分） |
| B. 腿式速度節點 + `robot_localization` EKF | 標準做法，數字比較能搬上真狗的軟體堆疊；但 EKF 要在 yaml 調，只能開模擬器測，出問題時分不清是腿式速度還是 EKF 設定；這次要融合的東西很少，好處不大 |

## 3. 設計

資料流（每隻狗各自一份，命名空間 `''` 和 `dog2`）：

```
/joint_states ─┐                          ┌─ /imu_noisy
/imu ──────────┴─ sensor_noise_node ─────┘── /joint_states_noisy
                          │
        leg_odom_node（LegOdometry；另外只讀第一則 /odom_gt 當起點）
        ├─ /legs_odom  nav_msgs/Odometry（odom 座標系的平面位姿和機身速度）
        └─ /legs/base_lin_vel  geometry_msgs/TwistStamped（機身座標系；先發布，沒人訂閱，之後餵策略用）
                          │
   odom_footprint_node（odom:=legs）：/odom 和 TF odom→base_footprint 的平面部分改用 /legs_odom；
   z、roll、pitch 仍來自 /odom_gt
```

### 3.1 感測器雜訊（`sensor_noise_math.py` + `sensor_noise_node.py` + `config/sensor_noise.yaml`）

模擬的 IMU 和關節都是完美的，直接拿來估計會好得不真實，所以把 `/imu` 和 `/joint_states` 加雜訊後發成 `/imu_noisy`、`/joint_states_noisy`。
**只有估計器用雜訊版本**；`robot_state_publisher`、策略、評估都照舊用原本的。數字是我的預設（標明是猜的，要換成真感測器的規格）：

| 設定 | 預設 | 意思 |
|---|---|---|
| `gyro_noise` | 0.005 rad/s | 角速度每則加的白雜訊 |
| `gyro_bias_sigma` / `gyro_bias_walk` | 3.0e-4 rad/s / 1.0e-5 rad/s/√s | z 軸偏差的起始值和隨機漫步（沿用 `odom:=drift` 的值） |
| `tilt_noise` | 0.005 rad（約 0.3°） | roll、pitch 每則加的白雜訊 |
| `joint_position_noise` | 0.002 rad | 每個關節位置 |
| `joint_velocity_noise` | 0.05 rad/s | 每個關節速度 |
| `seed` | 1（第二隻 +1） | 亂數種子，固定 |

航向：`/imu_noisy` 的 yaw = 真值 yaw + ∫(偏差 + 白雜訊)dt，也就是陀螺儀偏差造成的航向漂移（沒有磁力計的 IMU 就是這樣）；
角速度 z 也帶同一個偏差。

### 3.2 腿式速度（`leg_odometry_math.py`）

- **正運動學**：從 URDF 讀每條腿的關節鏈（原點、軸；hip 繞 x，thigh、calf 繞 y，腳在 calf 下 0.16 m 的 `*_foot` 座標系），
  不寫死，URDF 改了就跟著改。給關節角和角速度，算每隻腳相對機身的位置 `p_i` 和速度 `v_i = J_i q̇_i`。
- **著地判斷**（2026-12-17 修訂，原本是「不靠力矩，用腳高度」，見文末）：每隻腳最後一個關節（小腿）的力矩絕對值，
  ≥ 四腳中最大者的 `stance_load_fraction`（預設 0.5）且 ≥ `min_load`（預設 0.5 N·m）的腳算著地（權重 1，否則 0）。
- **機身速度**：著地腳不動 ⇒ 機身速度（機身座標系）= `−(v_i + ω × p_i)`，ω 用 `/imu_noisy` 的角速度；對著地腳加權平均。
  沒有任何腳著地（騰空）時維持上一個估計並標記低信心。
  濾波後的平面速度小於 `min_speed`（預設 0.02 m/s）當作靜止、不積分（零速度更新），不然模擬器陀螺儀和關節速度的偏差會讓站著的位置慢慢漂。
- 輸出一階低通（時間常數預設 0.1 s，用量測調整）。

### 3.3 航向與積分（`leg_odometry_math.py`，`LegOdometry`）

- 起點取第一則 `/odom_gt` 的真值平面位姿（和 `odom:=drift` 一樣；第二隻狗在自己出生座標系裡）：`leg_odom_node` 為此訂閱 `odom_gt`，
  **只用第一則**。真狗上這個起點是 AMCL 的初始位姿，不是真值。起點之前不發布任何東西；之後 yaw = 起點 yaw + (IMU yaw − 第一則 IMU yaw)，
  roll、pitch 取 `/imu_noisy`。
- 機身速度用 IMU 的方向（roll、pitch、yaw）轉到 odom 座標系，取水平分量，用中點法積分成 x、y。
- 時間的處理和 `DriftIntegrator` 相同：同樣的時間戳或稍微亂序（≤ `max_gap`）忽略，間隔 > `max_gap` 不積分，
  時鐘往回跳超過 `max_gap` 就從真值重新起算並警告。
- 輸出和 `DriftIntegrator` 一樣的 `Sample(x y yaw vx vy wz)`，所以節點的接法相同。

### 3.4 接到 Nav2

- `nav.launch.py odom:=ideal|drift|legs`（預設 `ideal`）。`legs` 時 bridge 多開 `sensor_noise_node` 和 `leg_odom_node`，
  `odom_footprint_node` 改成訂閱 `legs_odom`。`resolve_odom` 從回傳布林改成回傳模式名稱（`ideal`、`drift`、`legs`），既有測試跟著改。
- `/odom_gt` 不動，`nav_eval`、`agent_eval`、隊伍任務照舊讀它。
- 兩隻狗：各一組節點，種子加 1。

## 4. 驗證

- **單元測試**（純 Python）：
  - 正運動學：站姿的四隻腳位置和 URDF 一致；已知角度算出的腳位置、`J q̇` 和數值微分一致。
  - 著地判斷：四腳著地、對角兩腳著地、全騰空。
  - 機身速度：人工合成「機身以已知速度和角速度走、著地腳不動」的關節資料，算出的速度等於已知值（零雜訊）；
    航向跨過 ±π、時間異常（同時間戳、亂序、缺口、時鐘重開）。
  - 感測器雜訊：同種子相同、不同種子不同；零雜訊設定下輸出等於輸入；偏差漫步。
  - 設定檔和程式預設值一致（`sensor_noise.yaml`、`leg_odometry.yaml`）。
- **模擬實測**（`--no-camera`，AMCL 模式）：里程碑（成功條件 3）、`nav_eval`（4）、對照表（5）、兩隻狗的簡短檢查。
- 最終審查：fresh 的 opus 審查員看整條分支。

## 5. 風險

- 步態有騰空相時（對角小跑）沒有腳著地的瞬間要維持上一個值；這個維持會在步頻上產生速度誤差。里程碑量測會看出來。
- 腳在著地時其實會滑動或滾動（腳是球），著地腳不動的假設有誤差；這正是我們要量出來的真誤差。
- 關節速度在模擬是真值加雜訊；真狗若只有位置編碼器，速度要用差分，雜訊會更大。

## 6. 留給建造者的

- 讀 URDF 的方式（`urdf_parser_py`、`xacro` 加 ElementTree，或把關節鏈寫進設定檔再由測試對照 URDF）。
- 著地權重的函數形狀、一階低通的實作；里程碑量測後用數字決定。
- `legs_odom` 和 `/joint_states_noisy` 的時間對齊（取最近的 IMU 訊息，或內插）。
- 里程碑量測腳本（放 scratchpad，不進 repo）怎麼寫。

## 7. 修訂（2026-12-17，第一次里程碑量測之後）

第一次里程碑量測沒有達標（走路速度誤差中位數 84.7%，上限 25%；站立 60 s 約漂 0.11 m，上限 0.05 m），原因：
這個策略的步態是小跑，遊腳離地只有約 0.4 cm，用腳的高度和垂直速度分不出遊腳和著地腳（數字和診斷在 README 的「里程碑結果」）。
使用者決定「改用關節力矩」，所以：

- 著地判斷改用小腿力矩（上面第 3 節）；`stance_height`、`stance_speed` 拿掉，換成 `stance_load_fraction`、`min_load`、`min_speed`。
- 這推翻了原本的設計選擇「不靠力矩」：**真狗要能回報關節力矩（或馬達電流）**，否則這個估計器接不上去。模擬的力矩加上雜訊（`joint_effort_noise`，預設 0.3 N·m，是猜的）。
- 站立漂移用零速度更新（`min_speed`）處理，不改關節速度的來源（差分位置會把位置雜訊放大）；沒有它時模擬器的站立漂移是約 0.14 m／60 s，所以報告時兩個數字都給。
- 里程碑標準不變（成功條件 3）。判斷的參數是在一段錄下來的資料上調的，所以用另一次線上量測當獨立檢驗。
