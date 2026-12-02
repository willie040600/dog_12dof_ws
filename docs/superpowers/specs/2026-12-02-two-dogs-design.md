# 兩隻機器狗：同一個模擬、各自的 Nav2、共用地圖、互相避開 — 設計

日期：2026-12-02
前幾份 spec：`2026-11-01-robot-dog-isaac-nav2-design.md`（模擬器與 Nav2）、`2026-11-03-apartment-world-design.md`（公寓場景）。
這份是「多隻狗合作」的第 1、2 步。後面幾步（共用物件記憶、分工巡邏、指揮兩隻的 agent、app 顯示兩隻）不在這份。

## 1. 為什麼、要做到什麼

使用者想讓機器狗之間共享環境資訊、在同一個環境裡互動。先打好基礎：

1. **兩隻狗站在同一個模擬裡**：兩隻都有相機（彩色加深度）、2D 雷達、IMU，都用同一個 RL 策略走路。
2. **兩套 Nav2、共用地圖**：兩隻都在 `maps/apartment.yaml` 上用 AMCL 定位，可以同時導航，而且會互相避開。

使用者的決定：
- 做第 1、2 步就好，**第二隻也要有相機**。
- **第一隻維持現在的名稱**（`/cmd_vel`、`/scan`、`/camera/...`、不加前綴的 Nav2、`/tf`），第二隻全部放在 `/dog2/` 底下。
  這樣現有的 `gui`、`phone`、`chat`、`agent_eval` 不用改，就能照常控制第一隻。
- **互相避開的做法：分享定位出來的位置**。實測發現雷達掃不到另一隻狗：雷達在離地約 0.31 m 的高度，
  狗身體最高只到約 0.27 m（`base_link` 0.226 m 加上身體半高 0.045 m）。所以每隻狗把自己在地圖上的位置
  （AMCL 的 `map → base_footprint`）分享出去，另一隻的 costmap 把它當成一個狗大小的障礙物。

### 成功條件

1. 現有的測試全部通過，加上新的單元測試（不需要模擬器）。
2. 一隻狗的模式（不加新參數）行為完全不變，第 7 節的回歸檢查通過。
3. 模擬實測（第 7 節）全部通過，並量測、記錄兩隻狗時的即時率。

### 非目標

- 兩隻狗時的建圖模式（slam_toolbox）：兩隻會各建各的地圖。兩隻狗時只支援定位模式；`dogs:=2` 配上 `slam:=True` 要直接報錯，並說明原因。
- `gui`、`phone`、`chat`、agent 控制或顯示第二隻；共用物件記憶；分工；派工。
- RViz 顯示第二隻（使用者自己的 `rviz/nav.rviz` 不動）。
- 三隻以上。程式碼可以用 `dogN` 的寫法留下擴充空間，但只驗證兩隻。
- 用雷達看到對方（例如在狗背上加柱子）。

### 反目標（做到了也算失敗）

- 一隻狗的模式被改壞：topic、frame、即時率、或現有工具的行為有任何改變。
- 兩隻相撞，或一隻把另一隻撞倒。
- 第二隻的任何訊息跑到第一隻的 topic 或 TF 上（或反過來）：例如第二隻的 `/tf` 混進第一隻的樹裡、第二隻收到第一隻的 `/cmd_vel`。

## 2. 架構

```
Isaac Sim（一個程式）robot_dog_nav_sim.py --dogs 2
  /World/robot_dog      第一隻：/cmd_vel /odom_gt /joint_states /imu /scan /camera/...（不變）
  /World/robot_dog_2    第二隻：/dog2/cmd_vel /dog2/odom_gt /dog2/joint_states /dog2/imu /dog2/scan /dog2/camera/...
  /clock                共用

ros2 launch robot_dog_navigation nav.launch.py slam:=False dogs:=2
  第一隻：bridge + Nav2（不加前綴，/tf，/map）                     ← 和現在一模一樣
  第二隻：bridge + Nav2，放在 /dog2 底下（/dog2/tf，/dog2/map，自己的容器）
  peer_obstacles：把每隻的位置換成另一隻的障礙物
```

兩隻的 frame 名稱相同（`map`、`odom`、`base_footprint`、`base_link`、`laser_link`、`camera_optical_link`……），
因為兩棵 TF 樹分別在 `/tf` 和 `/dog2/tf` 上，彼此不會混到。這是 `nav2_bringup` 多機器人的標準做法：加 namespace 時，
它會把 `/tf` 換成相對的 `tf`。

## 3. 模擬器（`robot_dog_description/isaac/`）

- `robot_dog_nav_sim.py` 加 `--dogs {1,2}`，預設 1。預設時，產生的場景、topic、OmniGraph 和行為都和現在完全相同。
- 第二隻的 prim 是 `/World/robot_dog_2`，用同一個 USD（同一個轉換結果，不重新轉 URDF）。
  它有同樣的物理設定、致動器、感測器（IMU、2D RTX 雷達、相機加深度）和同一個策略檔。
- **出生點**：world (-1.5, 2.0)，面向 -π/2（朝客廳）。這個點在主臥室，用公寓真值平面圖檢查可以站，四周最近的障礙物
  0.81 m，離第一隻 2.5 m，離每個預設地點都至少 1 m，所以第二隻停在那裡不會擋到第一隻去任何地方。
  （我的決定。原本提的 (3.0, -0.2) 離障礙物剛好 0.30 m，而且夾在廚房、浴室門口和餐桌之間，第二隻停在那裡時，
  第一隻會到不了這幾個地點。）
- **每隻狗各一個 `PolicyRunner` 和 `CommandBuffer`**。兩隻在同一個 lockstep 裡：每個週期兩隻都做一次 `policy_step`，
  每個物理步兩隻都做一次 `pre_physics`。重置姿勢的位置和朝向改成參數（現在寫死在原點、朝 +x）。
- **topic**：第二隻是 `/dog2/cmd_vel`（訂閱）、`/dog2/odom_gt`、`/dog2/joint_states`、`/dog2/imu`、`/dog2/scan`、
  `/dog2/camera/image_raw`、`/dog2/camera/camera_info`、`/dog2/camera/depth/image_raw`。`/clock` 只有一個。
  OmniGraph 的路徑也要分開（例如 `/ROS/dog2/...`），不能和第一隻的 `/ROS/...` 撞名。
- **第二隻的 `odom_gt`**：odom 的原點在它的出生點，朝向和出生朝向一致，就像真的機器人開機時一樣。
  第一隻照舊：world = odom，出生點在原點。
- 跌倒偵測和 log 每隻各自報（`dog2 FALLEN at t=…`）。
- 兩隻的相機都照常發布（`frame_skip` 和第一隻相同），因為使用者要第二隻也有相機。

## 4. ROS 端（`robot_dog_navigation/`）

- `nav.launch.py` 加 `dogs`（預設 `1`）。
  - `dogs:=1`：和現在完全相同（同一份 `nav2_params.yaml`，沒有對方的圖層）。
  - `dogs:=2`：第一隻照舊在根 namespace，但改用兩隻狗專用的參數檔；第二隻再 include 一次 bridge 和 `nav2_bringup`，
    加上 `namespace:=dog2`、`use_namespace:=true` 和它自己的參數檔。第二隻的 Nav2 放在自己的容器裡，和第一隻的分開。
  - `slam` 的預設改成「自動」：一隻狗時是 `True`（和現在一樣），兩隻狗時是 `False`。兩隻狗又明確寫了 `slam:=True`，
    就在啟動時報錯並結束，說明兩隻狗只支援定位模式。（我的決定：這樣 `ros2 launch … dogs:=2` 直接就能用。）
- `bridge.launch.py` 可以帶 namespace：`robot_state_publisher`、`odom_footprint_node`、`scan_ground_filter_node`
  要放在 `/dog2` 底下，`/tf`、`/tf_static` 也要換成 `/dog2/tf`、`/dog2/tf_static`。這三個節點本來就用相對 topic 名稱。
- **Nav2 參數**：由 `config/make_nav2_params.py` 產生，改動都寫在產生器裡。產生器多產生兩份兩隻狗專用的檔案，
  `nav2_params.yaml` 本身（一隻狗用）不變：
  - `nav2_params_dog1.yaml`：和 `nav2_params.yaml` 相同，再加上對方的圖層和 `collision_monitor` 的對方資料來源。
  - `nav2_params_dog2.yaml`：同上，但所有 topic 都指向 `/dog2/...`，AMCL 起點是第二隻的出生點。
  為什麼不能只用一份：Nav2 Jazzy 的 costmap 節點在 `<namespace>/local_costmap` 裡，相對的 topic 會被解析成
  `/local_costmap/scan_filtered` 這種錯的名稱；`nav2_bringup` 的 `<robot_namespace>` 代換只在有 namespace 時才做，
  第一隻用不了；第二隻的 AMCL 起點也沒有啟動參數可以帶。所以兩隻各用一份寫好絕對 topic 的檔案。
- **第二隻的 AMCL 起點**：用它的出生點（world = map，所以是 (-1.5, 2.0, -π/2)），啟動後不用在 RViz 手動設。
- **`peer_obstacles` 節點**（新）：
  - 用兩個 TF buffer 讀每隻在地圖上的位置（`/tf` 上的 `map → base_footprint`，`/dog2/tf` 上的 `map → base_footprint`）。
  - 在每隻自己的 namespace 發布一份資料，讓那隻的 costmap 看到另一隻。
  - costmap 用一個獨立的障礙物圖層接這份資料，不和雷達的圖層混在一起，所以對方走掉以後，舊位置的障礙物會被清掉，
    而且不會清掉雷達看到的牆。local costmap 和 `collision_monitor` 要在 0.5 秒內清掉舊位置；global costmap
    每秒更新一次（現在的設定，不改），照它自己的速度清。
  - 建議做法（實作者決定）：從觀察者的位置發一份 360° 的「虛擬雷達」（`LaserScan`），只有打到對方範圍的光束
    才有距離，其他光束是最遠距離，這樣光束會清掉舊位置。
  - 對方的大小用狗的 footprint（0.44 × 0.32 m）外接圓。
  - local 和 global costmap 都加這個圖層。`collision_monitor` 也要看到對方，用來減速或停下。
  - **拿不到對方最新位置時（使用者的決定：記住最後的位置繼續避開）**：
    - 還沒收到過對方的位置（例如對方的 AMCL 還沒起來）：發布一份全部清空的虛擬雷達，當作沒有對方，照常走。
    - 收到過、後來超過 1 秒沒更新：把對方留在最後看到的位置，繼續避開它，並在 log 提醒一次（恢復時也說一次）。
    - 不論哪種情況，`peer_obstacles` 都持續以固定頻率發布，所以 `collision_monitor` 不會因為「資料來源沒有新資料」
      而把狗停住。只有 `peer_obstacles` 節點本身停掉時才會停住，這時狗停下來是合理的。
- **怎麼叫第二隻走**：第 1、2 步沒有 UI。README 寫用 `ros2 action send_goal /dog2/navigate_to_pose ...` 的指令，
  或提供一個小腳本 `ros2 run robot_dog_navigation send_goal --ns dog2 x y [yaw]`（實作者二選一，建議做腳本，實測也要用）。

## 5. 名稱和預設值一覽

| 項目 | 第一隻 | 第二隻 |
|---|---|---|
| prim | `/World/robot_dog` | `/World/robot_dog_2` |
| topic 前綴 | （無） | `/dog2` |
| TF | `/tf`、`/tf_static` | `/dog2/tf`、`/dog2/tf_static` |
| 出生點（world） | (0, 0)，朝向 0 | (-1.5, 2.0)，朝向 -π/2 |
| odom 原點 | world 原點 | 出生點 |
| Nav2 action | `/navigate_to_pose` | `/dog2/navigate_to_pose` |
| 地圖 | `/map`（`maps/apartment.yaml`） | `/dog2/map`（同一個檔案） |

## 6. 效能

現在一隻狗開相機時，即時率約 0.6。第二組雷達和相機會多出渲染負擔，預估會掉到 0.3～0.4。實測要量測兩種情況的即時率
（`/clock` 和牆上時間的比值，各量 20 秒），寫進結果。

如果兩隻時低於 0.25，可以加大第二隻相機的 `frame_skip`（相機還在，只是張數較少）。這只是備案，要先回報使用者再決定。

## 7. 驗證

**單元測試（不需要模擬器）**
- 虛擬雷達：觀察者和對方在不同位置、朝向時，打到對方的光束角度範圍和距離都對；對方超出最遠距離時是全部清空。
- 拿不到對方位置：從來沒收到時是全部清空；收到過、超過 1 秒沒更新時，用最後的位置；恢復後用新位置；每種情況都有發布。
- 參數產生器：`nav2_params.yaml` 和現在完全相同；`nav2_params_dog1.yaml` 只比它多了對方的圖層和資料來源；
  `nav2_params_dog2.yaml` 的每個 topic 都在 `/dog2` 底下（不會有指到第一隻的 topic），AMCL 起點是第二隻的出生點。
- 出生點：第二隻的出生點用公寓真值檢查可以站（`check_target`），而且離第一隻至少 2 m。
- 模擬器端可以抽出純 Python 的部分（topic 名稱、prim 路徑、第二隻 odom 的換算）就測。
- 現有測試全部通過。

**模擬實測**（`--headless`，兩隻都開相機，定位模式；用 `/odom_gt` 和 `/dog2/odom_gt` 換成 world 當真值）

| # | 動作 | 通過條件 |
|---|---|---|
| 1 | `--dogs 2`，站著 60 秒 | 兩隻都沒跌倒；兩隻的相機、雷達、IMU、joint_states 都有資料；量測即時率 |
| 2 | 兩套 Nav2 啟動（`dogs:=2`，不寫 `slam`） | 自動用定位模式；兩隻都在 60 秒內定位好，AMCL 位置和真值相差 < 0.15 m；`/tf` 上沒有 `/dog2` 的資料，反過來也一樣 |
| 3 | 兩隻同時去不同房間（例如第一隻去次臥、第二隻去客廳西側） | 兩隻都到達，離目標 < 0.3 m |
| 4 | 交換位置：兩隻同時出發，走同一條通道去對方的位置 | 兩隻都到達（或其中一隻回報失敗，但沒有碰撞）；全程兩隻中心距離 > 0.45 m；沒有跌倒 |
| 5 | 第二隻停在一條通道中間，叫第一隻穿過那裡 | 第一隻繞開，或停下並回報失敗；兩隻中心距離始終 > 0.45 m |
| 6 | 第二隻停在出生點；開 `phone`（接真的機器狗，不加 `--no-robot`）或 `gui`，對第一隻說「去廚房」 | 第一隻照常到達；第二隻不受影響 |
| 7 | 第二隻的 Nav2 啟動後關掉（模擬它當掉），叫第一隻走到第二隻附近 | 第一隻沒有被停住，而且繞開第二隻最後的位置；log 有提醒 |

**回歸檢查（一隻狗）**：不加 `--dogs`、`dogs`，啟動後一個導航目標到達；topic 清單和現在相同；即時率和以前相近。

另外截一張兩隻都在畫面裡的圖給使用者看。可以用 Isaac Sim 的視窗模式，或其中一隻相機拍到另一隻。

## 8. 留給實作者的決定

- 虛擬雷達的解析度、對方圓形的半徑放大多少、發布頻率。
- `peer_obstacles` 放在哪個套件、用 Python 還是 C++（建議 Python，放在 `robot_dog_navigation`）。
- 第二隻要用 `send_goal` 腳本還是 action 指令（建議腳本）。
- 實測用的驅動腳本怎麼寫（放在計畫的工作區，不提交）。

## 9. 結果（2026-12-02）

- 測試：Isaac 82 個（原有 73 + 9）、`robot_dog_navigation` 49 個（原有 22 + 27）、`robot_dog_agent` 269 個，全部通過。
- 即時率（headless、都開相機）：兩隻 0.383～0.396；一隻 0.544（只有模擬）、0.498（加上 Nav2），和以前的 0.53 相近。
- 實測 7/7（數字見 `robot_dog_navigation/README.md` 的「兩隻狗」）：站 60 秒不跌倒；AMCL 誤差 0.028 / 0.028 m、TF 不混；
  同時去不同房間都到；交換位置都到、最近 0.65 m；門口被擋時在 0.91 m 外停下回報失敗；`chat` 照常控制第一隻；
  第二隻的 Nav2 關掉後第一隻照樣走，停在 1.00 m 外。一隻狗的回歸通過。
- 第一隻的相機拍到第二隻，第二隻的也拍到第一隻（截圖在計畫的工作區）。

和設計不同的地方：

- **虛擬雷達的清除距離**：第一次實測時第一隻規劃不出路線，它的全域 costmap 上有一圈半徑 3 m 的障礙物。
  Nav2 的 `inf_is_valid` 會把「無限遠」換成 `range_max` 減一點點，而標記距離也是 3.0 m，所以每一條空的光束都標出了一個點。
  現在虛擬雷達的 `range_max` 和清除距離是 3.5 m，標記距離維持 3.0 m，空的光束只會清除。
- **實測 6 用 `chat`**：它和 `gui`、`phone` 用同一個 `Nav2Robot` 和 agent，而且不需要畫面。
- **`peer_obstacles` 用 TF 的時間判斷位置新不新**：第二隻的 AMCL 停掉時，它最後的 `map → odom` 會變舊，位置就會被判成太舊。
- 啟動模擬器時，Isaac Sim 要連 NVIDIA 的素材庫拿雷達設定；家裡網路第一次查詢很慢時會超過它的 10 秒上限，雷達建不起來。
  重跑一次就好，和這次的改動無關。
