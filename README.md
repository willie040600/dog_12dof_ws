# dog_12dof_ws

12 自由度機器狗的模擬工作區：在 Isaac Sim 裡用訓練好的行走策略（v8）走路，再用 ROS 2 Nav2 在 MUJI 一層樓公寓裡導航。

目前只在模擬裡跑。馬達參數還是佔位值，不能直接推論實機表現，見 [robot_dog_description/README.md](robot_dog_description/README.md)「需要換成實際數值的地方」。

## 需要什麼

下載 repo 後不能直接啟動，要先裝好 ROS 2 和 Isaac Lab。場景、地圖、機器人模型和 v8 策略都在 repo 裡，不用另外下載。

| 項目 | 驗證過的環境 |
|---|---|
| 系統 | Ubuntu 24.04 |
| 顯卡 | NVIDIA RTX 5070 Ti 筆電版（12 GB），驅動 615.71.09 |
| ROS | ROS 2 Jazzy |
| Isaac Lab | commit `6bb654809`（含 Isaac Sim 6.2） |
| uv | 0.13.6 |
| 磁碟 | Isaac Lab 的 Python 環境約 27 GB |

Isaac Lab 請用上面這個 commit，較新的版本沒有測過。

以下指令假設兩個資料夾放在 `~/dog_12dof_ws` 和 `~/IsaacLab`，其他 README 也用這兩個路徑。

## 安裝

### 1. ROS 2 Jazzy

照[官方說明](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)安裝 `ros-jazzy-desktop` 和 `ros-dev-tools`。

### 2. 這個專案

```bash
git clone https://github.com/willie040600/dog_12dof_ws.git ~/dog_12dof_ws
```

```bash
cd ~/dog_12dof_ws && source /opt/ros/jazzy/setup.bash && rosdep update && rosdep install --from-paths robot_dog_description robot_dog_navigation robot_dog_agent --ignore-src -y
```

`rosdep` 也會裝 Gazebo 模式要用的套件，導航用不到它們。

```bash
cd ~/dog_12dof_ws && source /opt/ros/jazzy/setup.bash && colcon build --symlink-install --packages-select robot_dog_description robot_dog_navigation robot_dog_agent
```

### 3. Isaac Lab

先[安裝 uv](https://docs.astral.sh/uv/getting-started/installation/)，再取得指定版本：

```bash
git clone https://github.com/isaac-sim/IsaacLab.git ~/IsaacLab
```

```bash
git -C ~/IsaacLab checkout 6bb654809
```

第一次 `uv run --extra isaacsim` 會自動下載環境，需要一段時間。也可以先裝好：

```bash
cd ~/IsaacLab && uv sync --extra isaacsim --locked
```

下面的 `OMNI_KIT_ACCEPT_EULA=yes` 代表你接受 Isaac Sim 的授權條款（EULA），請先確認可以接受。

## 啟動

每次都是三個終端機，依序開：**模擬器 → Nav2 → 你要用的程式**。

| 想做什麼 | 模擬器 | Nav2 | 程式 |
|---|---|---|---|
| 視窗版：相機、地圖、認東西 | 一隻 | 一隻 | `gui` |
| 手機版（同一個 Wi-Fi） | 一隻 | 一隻 | `phone` |
| 終端機文字聊天 | 一隻 | 一隻 | `chat` |
| 兩隻狗一起找東西 | `--dogs 2` | `dogs:=2` | `team` |

**每個新開的終端機都要先 `source`**（下面的指令都已經寫進去）；沒有 source 會出現 `Package not found`。
`git pull` 更新程式後，先照[安裝](#2-這個專案)最後一步重新 `colcon build` 一次。

### 一隻狗

終端 1，Isaac Sim。等機器狗出現在畫面上，再開終端 2：

```bash
source /opt/ros/jazzy/setup.bash && cd ~/IsaacLab && export OMNI_KIT_ACCEPT_EULA=yes && uv run --extra isaacsim python ~/dog_12dof_ws/robot_dog_description/isaac/robot_dog_nav_sim.py
```

終端 2，Nav2（`slam:=False` 用 repo 裡的地圖定位；不加就是邊走邊建圖）：

```bash
cd ~/dog_12dof_ws && source install/setup.bash && ros2 launch robot_dog_navigation nav.launch.py slam:=False
```

終端 3，三選一（`gui` 和 `phone` 不能同時開）：

```bash
cd ~/dog_12dof_ws && source install/setup.bash && ros2 run robot_dog_agent gui
```

```bash
cd ~/dog_12dof_ws && source install/setup.bash && ros2 run robot_dog_agent phone
```

```bash
cd ~/dog_12dof_ws && source install/setup.bash && ros2 run robot_dog_agent chat
```

- `gui`：看得到相機畫面和地圖，有地點按鈕和停止按鈕，在地圖上點一下狗就走過去。狗會用相機認東西：巡邏一圈記住家具在哪，之後說「去沙發旁邊」就會自己走過去（這時 Isaac Sim 不能加 `--no-camera`）。
- `phone`：在家裡的 Wi-Fi 上用 Android 手機做到視窗版能做的事，app 見 [robot_dog_phone/README.md](robot_dog_phone/README.md)。
- `chat`：在終端機打字，例如 `你> 先去廚房，再回起點`。

### 兩隻狗一起找東西

終端 1，模擬器放兩隻狗（兩隻都有相機）：

```bash
source /opt/ros/jazzy/setup.bash && cd ~/IsaacLab && export OMNI_KIT_ACCEPT_EULA=yes && uv run --extra isaacsim python ~/dog_12dof_ws/robot_dog_description/isaac/robot_dog_nav_sim.py --dogs 2
```

終端 2，兩套 Nav2（自動用定位模式，共用地圖、互相避開）：

```bash
cd ~/dog_12dof_ws && source install/setup.bash && ros2 launch robot_dog_navigation nav.launch.py dogs:=2
```

終端 3，小隊視窗：

```bash
cd ~/dog_12dof_ws && source install/setup.bash && export FASTDDS_BUILTIN_TRANSPORTS=UDPv4 && ros2 run robot_dog_agent team
```

`FASTDDS_BUILTIN_TRANSPORTS=UDPv4` 要加：兩隻狗和相機在同一個程式裡時，預設的共享記憶體傳輸會讓深度影像變得很少，狗算出來的東西位置就不準（原因見 [robot_dog_agent/README.md](robot_dog_agent/README.md) 的「深度影像不足的原因」）。

等時間軸出現「可以開始了」，輸入「幫我找洗衣機」：兩隻會自己選要去看的位置（不用事先設定觀察點）、互相回報，找到後另一隻走過去會合，對話都顯示在視窗裡。
先找完的狗會走到不擋路的地方再等夥伴，免得堵住廚房前那條唯一的走道。加 `--search fixed` 改用舊做法：先對話分工，再走 8 個預設地點。
也可以只叫一隻，例如「狗2 去廚房」。「全部停止」會讓兩隻都停下。細節見 [robot_dog_agent/README.md](robot_dog_agent/README.md) 的「兩隻狗一起找東西」
和 [robot_dog_navigation/README.md](robot_dog_navigation/README.md) 的「兩隻狗」。

### 其他

- **AI 模型**：預設用雲端的 Gemini，`gui`、`phone`、`chat`、`team` 都需要 Google AI Studio 的免費 key，申請和設定見 [robot_dog_agent/README.md](robot_dog_agent/README.md)。那裡也有能說的話、地點表和限制。
- **改用電腦上的本機模型**：四個指令都可以加 `--llm local`，改連電腦上的 llama-server（Ternary Bonsai 2.5 27B），不需要 key 和網路。
  要先另外啟動 llama-server，模型約 7.8 GB，加上模擬器要一張 12 GB 的顯示卡，一張照片約 7～12 秒，比 Gemini 慢。
  下載、啟動指令、實測結果和限制見 [robot_dog_agent/README.md](robot_dog_agent/README.md) 的「本機模型」。例如：`ros2 run robot_dog_agent team --llm local`。
- **不開模擬器先看介面**：`gui`、`phone`、`chat`、`team` 都可以加 `--no-robot`，用假狗、沒有相機，也不用開 Nav2。
- **RViz**：預設不開，比較省資源。想在地圖上點目標時，Nav2 指令後面加 `rviz:=true`，再在 RViz 按 **Nav2 Goal**。
- **關閉**：每個終端機按 Ctrl+C。Nav2 關閉時的 `SIGKILL`、`Magick: abort due to signal 11` 訊息可以不用理會。

## 確認裝好了

一隻狗的 Nav2 啟動後，開第三個終端機，讓機器狗自動走完五個目標：

```bash
cd ~/dog_12dof_ws && source install/setup.bash
ros2 run robot_dog_navigation nav_eval
```

最後應該看到 `[NAV] PASS 5/5`。2026-11-07 從全新 clone 以 `--headless --no-camera`、不開 RViz 跑過，結果是 5/5。

不需要模擬器的快速測試：

```bash
cd ~/dog_12dof_ws/robot_dog_description/isaac && python3 -m pytest tests -q
```

```bash
cd ~/dog_12dof_ws/robot_dog_navigation && python3 -m pytest -q
```

```bash
cd ~/dog_12dof_ws/robot_dog_agent && python3 -m pytest test -q
```

## 常見問題

| 狀況 | 怎麼處理 |
|---|---|
| Isaac Sim 一啟動就結束 | 終端 1 要先 `source /opt/ros/jazzy/setup.bash` |
| 跑得比真實時間慢 | 正常，ROS 端都用模擬時間。可以加 `--headless --no-camera` 省資源，驗證環境的即時率約 0.61 |
| 沒有畫面的機器 | 模擬加 `--headless --no-camera`；Nav2 預設就不開 RViz |
| 想用鍵盤遙控 | 另外裝 `ros-jazzy-teleop-twist-keyboard`，步驟見 [robot_dog_description/README.md](robot_dog_description/README.md) |

## 資料夾

| 路徑 | 內容 | 說明 |
|---|---|---|
| `robot_dog_description/` | 機器人模型、Isaac Sim 腳本、公寓場景、策略 | [README](robot_dog_description/README.md) |
| `robot_dog_description/isaaclab/` | 用 Isaac Lab 訓練行走策略 | [README](robot_dog_description/isaaclab/README.md) |
| `robot_dog_navigation/` | Nav2、SLAM / AMCL、地圖、評估腳本 | [README](robot_dog_navigation/README.md) |
| `robot_dog_agent/` | 用中文下指令的 AI agent（Gemini 或本機模型）：終端機、視窗版、手機伺服器、兩隻狗小隊 | [README](robot_dog_agent/README.md) |
| `robot_dog_phone/` | Android 手機遙控 app（Kotlin + Jetpack Compose） | [README](robot_dog_phone/README.md) |
| `docs/superpowers/` | 設計規格與實作計畫 | |

## 授權

這個 repo 目前沒有授權條款。
