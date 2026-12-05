# 計畫 11：兩隻狗分工找東西、互相回報、會合（`ros2 run robot_dog_agent team`）實作計畫

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** 新程式 `team`：你說「幫我找 X」，兩隻狗的 AI 先對話分工，再由程式帶兩隻同時搜尋並互相回報，找到的那隻說明位置、另一隻的 AI 決定走過去會合，全部顯示在版面 A 的視窗時間軸上。

**Architecture:** 純 Python 的 `team.py`（`Mission`）只靠介面驅動兩個 `Dog`（機器人、`Toolbox`、模型）和一份共用記憶，所以整個流程能用假機器人和寫好的模型回覆測試；`team_tools.py` 放對話工具、分工檢查、預設分法和會合點；搜尋迴圈從 `Toolbox._find_object` 抽成可以被夥伴打斷的 `Toolbox.search`。ROS 端只改 `Nav2Robot`／`CameraFeed`／`MapFeed` 讓第二隻能在同一個程式裡用（namespace、節點名稱、`/dog2/tf`、共用的 Nav2 鎖）。`team_gui.py` 是版面 A，`team_app.py` 組裝。

**Tech Stack:** Python 3.12、PyQt5、numpy、rclpy／Nav2 Jazzy（`nav2_simple_commander`）、Gemini Interactions API（現有 `GeminiClient`）、pytest（Qt offscreen）。

**Spec:** `docs/superpowers/specs/2026-12-05-team-search-design.md`

## Global Constraints

- 工作區 `~/dog_12dof_ws`（git，`main`）。`AGENT` = `robot_dog_agent`，`PKG` = `AGENT/robot_dog_agent`，`WS11` = `.superpowers/sdd/2026-12-05-plan11-team-search`。
- 測試：`cd $AGENT && python3 -m pytest test -q`（原有 269 個不能壞），不 source ROS、不需要網路；視窗測試設 `QT_QPA_PLATFORM=offscreen`。
- `team.py`、`team_tools.py`、`tools.py`、`objects.py` 不可匯入 rclpy、PyQt5、requests。`team_gui.py` 不可匯入 rclpy。`team_app.py` 只在非 `--no-robot` 時匯入 rclpy。
- **單隻的行為全部不變**：`gui`、`phone`、`chat`、`agent_eval`、`find_object`、`Nav2Robot()` 不帶參數時。
- 照 spec 的值：一次任務文字請求上限 **14**（每次 `send` 算一次，客戶端內部重試不算；拍照辨認不算）；每個觀察點最多 **4** 張照片，一次任務合計最多 **32** 張；每個 AI 回合最多 **4** 輪送出；分工每隻 **3～5** 個點；預設分法 **4／4**；會合點離找到的那隻 **0.8～1.2 m**；等第二隻的模擬器和 Nav2 各 **60 s**。
- AI 說的話只來自工具的 `message` 參數；模型只回文字（沒呼叫工具）時不顯示成對夥伴或對使用者說的話（記在 log）。
- 時間軸說話者標示：`你`、`狗1`、`狗2`；格式 `狗1 → 狗2：<話>（<程式補上的事實>）`。
- 需要模擬器 `--dogs 2` 和 `nav.launch.py dogs:=2`；`team` 和 `gui`／`phone` 二選一。
- API key 只用 `. .superpowers/sdd/2026-11-10-plan5-agent-nav-chat/bin/key.sh` 載入，不印、不寫檔；每次 commit 前 `grep -rlF "$GEMINI_API_KEY" $AGENT docs README.md` 必須沒有輸出。
- 不提交 `.vscode/settings.json`、`robot_dog_navigation/rviz/nav.rviz`、`robot_dog_phone/gradle/gradle-daemon-jvm.properties`（`git commit -- <路徑>`）。Isaac Sim 同一時間只跑一個，啟動前確認使用者沒開。
- 程式註解英文；畫面文字、文件用繁體中文。commit 結尾 `Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>`。不 push。

## Review Focus

1. **兩隻幾乎同時找到**（或一隻找到時另一隻正好也在拍照）：期待只有一個「找到」被採用，另一隻停止，不會兩隻都要對方過來（Task 4 `test_both_find_at_once_one_wins`）。
2. **模型亂分工或一直修改**（漏點、重複、一隻 6 個點、修改兩次以上）：期待改用預設分法並在時間軸說明，不會卡住或超過請求上限（Task 4 `test_bad_split_falls_back`、`test_second_counter_is_ignored`）。
3. **找到的那隻旁邊沒有可以站的會合點**（牆角、窄走道）：期待夥伴改走到能站的最近點或停在原地並說明，不會撞上去或一直重試（Task 2 `test_meeting_spot_none_when_cramped`；Task 4 `test_no_meeting_spot_says_so`）。
4. **任務中按停止，剛好在等模型回覆**：期待模型回覆回來後不再執行任何動作、兩隻都不動（Task 4 `test_stop_while_waiting_for_the_model`）。
5. **兩隻的眼睛同時寫入共用記憶**：期待檔案不壞、兩個東西都記得（Task 1 `test_concurrent_adds_keep_both`）。

---

### Task 1：共用記憶可刪除、可同時寫入（`objects.py`）

**Files:** Modify `PKG/objects.py`；Test `AGENT/test/test_objects.py`

**Interfaces — Produces:** `ObjectMemory.remove(item_id) -> bool`（存檔；沒有這個 id 回 False）；所有讀寫 `_items`／`_next`／存檔都在同一把 `threading.RLock` 裡；`items` 回傳複本。

- [ ] **Step 1：寫失敗的測試** — `test_remove_one_item`（add 兩個、remove 一個、重新載入後只剩另一個）、`test_remove_unknown_is_false`、`test_concurrent_adds_keep_both`（兩條執行緒各 add 200 次不同名字的東西；重新載入後 400 個、JSON 可讀）。
- [ ] **Step 2：確認失敗** → **Step 3：實作** → **Step 4：`python3 -m pytest test -q` 全部通過**
- [ ] **Step 5：Commit**：`robot_dog_agent: object memory can forget one thing, and two dogs can write to it at once`

### Task 2：分工、預設分法、會合點、對話工具（`team_tools.py`）

**Files:** Create `PKG/team_tools.py`；Test `AGENT/test/test_team_tools.py`

**Interfaces — Produces（純 Python）：**
- `POINT_IDS = tuple(p.id for p in places.PLACES)`；`MIN_POINTS, MAX_POINTS = 3, 5`；`MEET_MIN, MEET_MAX = 0.8, 1.2`。
- `check_split(mine, yours) -> str | None`：兩個 id 清單；每個 `POINT_IDS` 剛好出現一次、每邊 3～5 個，否則回中文原因。
- `default_split(pose1, pose2) -> (list, list)`：4／4；先把八個點依「到狗1 的距離 − 到狗2 的距離」排序，前 4 個給狗1。
- `split_facts(ids1, ids2) -> str`：`'（狗1：主臥室、次臥室…；狗2：…）'`，名稱用 `places.PLACES` 的短名稱（`name.split('（')[0]`），依清單順序。
- `found_facts(name, x, y) -> str`：`'（洗衣機，(2.90, 0.40)）'`。
- `meeting_spot(truth, finder_xy, partner_xy) -> (x, y, yaw) | None`：在找到的那隻周圍半徑 0.8、1.0、1.2 m 的圓上取 24 個角度，`places.check_target` 可站、`places.clear_line` 到找到的那隻沒有被擋，挑離夥伴最近的；朝向面對找到的那隻；都不行回 None。
- 宣告（Gemini function declarations，格式照 `tools.DECLARATIONS`）：`PLANNER_TOOLS = [propose_split(mine: array[string], yours: array[string], message: string)]`、`RESPONDER_TOOLS = [accept_split(message), counter_split(mine, yours, message)]`、`FINDER_TOOLS = [report_found(message)]`、`PARTNER_TOOLS = [go_to_partner(message)]`、`SUMMARY_TOOLS = [tell_user(message)]`；每個 `message` 的說明寫「用繁體中文，一兩句，像對夥伴說話」。

- [ ] **Step 1：寫失敗的測試**

```python
def test_valid_split():                 # check_split(4 ids, other 4) is None; 3/5 also None
def test_bad_splits():                  # missing id, duplicate, unknown id, 6/2, 2/6 -> reason strings
def test_default_split_is_4_4_by_distance():  # dog1 at (-1.5, 2.0), dog2 at (2.5, -0.6): master_bedroom in dog1's, kitchen in dog2's, 4 each
def test_split_facts_short_names():     # split_facts(['master_bedroom'], ['kitchen']) == '（狗1：主臥室；狗2：廚房）'
def test_meeting_spot_distance_and_facing():  # finder (2.5, -0.6): spot 0.8-1.2 m away, check_target None, yaw points at the finder
def test_meeting_spot_none_when_cramped():    # a truth grid all walls but the finder's cell -> None
def test_declarations_have_message():  # every tool has a required 'message' string parameter
```

- [ ] **Step 2：確認失敗** → **Step 3：實作** → **Step 4：全部通過**
- [ ] **Step 5：Commit**：`robot_dog_agent: split checks, default split, meeting spot and the dogs' talk tools`

### Task 3：可被打斷的搜尋（`Toolbox.search`）

**Files:** Modify `PKG/tools.py`；Test `AGENT/test/test_tools.py`

**Interfaces — Produces:**
- `Toolbox.search(target, point_ids, should_stop=lambda: False, on_point=None, looks_per_point=TURNS) -> dict`：依「離目前位置近的先去」走 `point_ids`；每點 `_look_four_ways(target, looks_per_point)`；`on_point(point_id, outcome)` 在每點結束後呼叫，`outcome` 是 `'not_here'`、`'unreachable'`、`'found'`；每到下一點前檢查 `should_stop()`，是 True 就回 `{'status': 'stopped', 'checked': [...], 'unreachable': [...], 'looks': n}`。找到：停在東西旁邊（`_go_near`），回 `{'status': 'reached'(或 _navigate 的結果), 'object': id, 'name', 'x', 'y', 'checked', 'unreachable', 'looks'}`；沒找到：`{'status': 'not_found', 'checked', 'unreachable', 'looks'}`；照片持續失敗：`_failing()`；取消：`{'status': 'canceled', ...}`。
- `_find_object` 改成呼叫 `search(name, 全部 POINT_IDS, looks_per_point=剩餘預算)`，回傳欄位和測試照舊（`found_at` 照留）。

- [ ] **Step 1：寫失敗的測試** — `test_search_only_given_points_near_first`、`test_search_stops_before_next_point`、`test_search_reports_each_point`（on_point 依序收到 not_here／unreachable／found）、`test_search_four_looks_per_point`、`test_find_object_unchanged`（現有 `find_object` 測試全部照舊通過即可，不另寫）。
- [ ] **Step 2：確認失敗** → **Step 3：實作** → **Step 4：全部通過（含原有 tools 測試）**
- [ ] **Step 5：Commit**：`robot_dog_agent: Toolbox.search, a find over given points that the partner can stop`

### Task 4：一次任務的流程（`team.py`）

**Files:** Create `PKG/team.py`；Test `AGENT/test/test_team.py`

**Interfaces:**
- Consumes：Task 1 `remove`；Task 2 全部；Task 3 `search`；`agent.Call`、`agent.Reply`；`tools.Toolbox`。
- Produces：
  - `Event = namedtuple('Event', 'kind speaker listener text')`：`kind` 是 `'user'`、`'say'`、`'log'`、`'state'`；speaker／listener 是 `'you'`、`'dog1'`、`'dog2'` 或 None。`'state'` 的 text 例如 `'dog1:搜尋 主臥室 (2/4)'`。
  - `Dog = namedtuple('Dog', 'key name robot toolbox llm')`：`key` 'dog1'／'dog2'，`name` '狗1'／'狗2'；`llm` 有 `send(text=None, results=None) -> Reply` 和 `reset()`。
  - `Budget(limit=14)`：`spend() -> bool`（超過回 False）、`used`。
  - `route(text) -> ('search', text) | ('dog2', rest) | ('dog1', text)`：含「找」或「在哪」→ search；以「狗2」或「dog2」開頭 → dog2（去掉開頭和標點）；其他 → dog1。
  - `class Mission(dog1, dog2, memory, truth, emit, extract_target, budget=None, clock=time.monotonic)`：`emit(Event)`；`extract_target(text) -> str | None`（team_app 用模型實作，算一次請求）。方法：`run(text) -> None`（整個流程，阻塞）、`stop()`（設停止旗標，兩隻 `robot.cancel()`）。
  - 流程照 spec 第 3 節：記憶命中 → 近的那隻 `_go_near` 後 `look_around`／`search(target, [], …)` 確認，確認不到就 `memory.remove`；分工 AI 回合（`propose_split` → `accept_split`／`counter_split`，最多一次修改，`check_split` 不過就 `default_split` 並 emit log）；搜尋兩隻各一條執行緒跑 `toolbox.search`，`should_stop` 看「另一隻已找到」或停止旗標；`on_point` 轉成模板句 `say`（例如 `'主臥室沒有，我去次臥室。'`、`'主臥室走不到，跳過。'`）；先找到的那隻贏（一把鎖保護「誰先找到」），另一隻 `robot.cancel()` 後 `clear_cancel()`；找到者 AI 回合 `report_found`；夥伴 AI 回合 `go_to_partner` → `meeting_spot` → 導航；最後找到者 AI 回合 `tell_user`；都沒找到時由最後查完的那隻 `tell_user`（訊息後補上查過和走不到的點）。
  - AI 回合：`_ai_turn(dog, prompt, tools_allowed, handlers) -> bool`，最多 4 次 `send`，每次先 `budget.spend()`；只處理 `tools_allowed` 裡的工具，其他回 `{'status': 'error'}`；回合結束 `dog.llm.reset()` 不做（同一任務內保留紀錄），任務結束時兩隻都 `reset()`。預算用完、回合超過、例外 → 用預設行為並 emit log。

- [ ] **Step 1：寫失敗的測試**（`ScriptedLLM(replies)`：依序回 `Reply`，記錄每次 send；`FakeRobot`；`FakeEyes`：指定在某個觀察點看到目標）

```python
def test_route():                          # '幫我找遙控器' search; '狗2，去廚房' -> ('dog2','去廚房'); '去廚房' dog1
def test_full_mission_timeline():          # dog2 sees it at kitchen: events in order: user, say dog1->dog2 (with split facts),
                                           # say dog2->dog1 accept, template says, say dog2->dog1 found (with found facts),
                                           # say dog1->dog2 coming, say dog2->you; dog1's last goal 0.8-1.2 m from dog2
def test_requests_within_budget():         # same mission: total sends <= 14
def test_bad_split_falls_back():           # propose_split with 6/2 -> default 4/4 used, a 'log' event explains
def test_second_counter_is_ignored():      # dog2 counters twice -> first counter only; then dog1's last proposal stands
def test_text_only_reply_is_not_speech():  # model answers text without a tool -> no 'say' event for it
def test_both_find_at_once_one_wins():     # both FakeEyes see it at their first point -> exactly one report_found turn
def test_partner_stops_searching():        # dog1 finds at its first point; dog2 visited at most 1 point after that
def test_nothing_found_summary():          # nobody sees it -> one tell_user whose text lists checked and unreachable names
def test_memory_hit_confirms_without_split():  # remembered thing, eyes confirm -> no propose_split send
def test_memory_hit_wrong_is_removed():    # remembered but not seen -> memory.remove called, then split happens
def test_no_meeting_spot_says_so():        # meeting_spot None -> partner stays, a 'say' or 'log' explains
def test_stop_while_waiting_for_the_model():  # stop() during a send -> no robot goal after it
def test_budget_exhausted_uses_defaults(): # Budget(3) -> mission still ends, defaults used, logs say so
```

- [ ] **Step 2：確認失敗** → **Step 3：實作** → **Step 4：全部通過**
- [ ] **Step 5：Commit**：`robot_dog_agent: a team mission — split by talk, search, report, meet`

### Task 5：第二隻在同一個程式裡（`nav2_robot.py`、`camera_feed.py`、`map_feed.py`）

**Files:** Modify `PKG/nav2_robot.py`、`PKG/camera_feed.py`、`PKG/map_feed.py`；Test：只能實測（Task 8），單元測試照舊通過。

**Interfaces — Produces:**
- `Nav2Robot(timeout=120.0, namespace='', nav_lock=None, wait_nav2=None)`：`namespace='dog2'` 時 `BasicNavigator(node_name='basic_navigator_dog2', namespace='dog2')`、TF 節點 `robot_dog_agent_tf_dog2` 自己訂 `/dog2/tf`、`/dog2/tf_static` 填 buffer（不能用 `TransformListener`，它固定訂 `/tf`）；`nav_lock`（`threading.Lock`）包住每一個會 spin 的 BasicNavigator 呼叫（`goToPose`、`spin`、`isTaskComplete`、`getFeedback`、`cancelTask`、`getResult`、`_wait_for_nav2` 裡的 spin），兩隻同一把；`wait_nav2` 秒數到了還沒 active 就 `RuntimeError('等不到 <ns> 的 Nav2')`（None = 現在的無限等）；`close(shutdown=True)`，`team` 傳 False，不 `try_shutdown`。
- `CameraFeed(..., node_name='robot_dog_agent_camera')`、`MapFeed(..., node_name='robot_dog_agent_map')`：多一個節點名稱參數，預設不變。

- [ ] **Step 1：實作**（預設參數下和現在完全相同；`python3 -m pytest test -q` 照舊全過；`colcon build --symlink-install --packages-select robot_dog_agent` 成功）
- [ ] **Step 2：Commit**：`robot_dog_agent: a second Nav2Robot, camera and path feed in the same process`

### Task 6：視窗（`team_gui.py`，版面 A）

**Files:** Modify `PKG/map_widget.py`（新增 `set_pose2(pose)`、`set_zones({point_id: 'dog1'|'dog2'})`，畫第二隻紫色三角形 `#8e24aa`、各自負責的觀察點外框；不呼叫時畫面和現在相同）；Create `PKG/team_gui.py`；Test `AGENT/test/test_team_gui.py`、`AGENT/test/test_map_widget.py`

**Interfaces:**
- Consumes：Task 4 `Event`、`Mission`、`route`。
- Produces：`class TeamWindow(QMainWindow)(session, latest_frames=(f1, f2), latest_map=None, latest_paths=(p1, p2), objects=None)`；`events = pyqtSignal(object)`（`Event`）；元件：`camera1`、`camera2`（`QLabel`）、`status1`、`status2`、`map_widget`、`timeline`（`QTextEdit`，HTML 上色）、`input`、`send_button`、`stop_button`。`TeamSession`（在 `team.py` 或 `team_gui.py`，純 Python，背景執行緒跑 `Mission.run` 或單隻 `Agent.ask`）：`submit(text) -> bool`、`stop()`、`state`（idle／busy）、`on_event`。
- 顏色：你 `#90caf9`、狗1 `#1565c0`、狗2 `#8e24aa`、log／state 灰色縮排。說話行格式 `狗2 → 狗1：…`；對你說 `狗2 → 你：…`。

- [ ] **Step 1：寫失敗的測試**（offscreen）— `test_say_line_format_and_colour`、`test_log_lines_are_grey_and_indented`、`test_state_updates_status_lines`、`test_input_locked_while_busy_stop_enabled`、`test_two_cameras_and_no_camera_text`、`test_map_widget_draws_second_dog_and_zones`（`set_pose2`、`set_zones` 後重畫不出錯，並記住狀態）、`test_map_widget_unchanged_without_second_dog`（原有 map_widget 測試全過即可）。
- [ ] **Step 2：確認失敗** → **Step 3：實作** → **Step 4：全部通過**
- [ ] **Step 5：Commit**：`robot_dog_agent: the team window — two cameras, both dogs on the map, one timeline`

### Task 7：組裝與 `ros2 run robot_dog_agent team`（`team_app.py`）

**Files:** Create `PKG/team_app.py`；Modify `AGENT/setup.py`（`team = robot_dog_agent.team_app:main`）；Test `AGENT/test/test_team_app.py`

**Interfaces — Produces:** `create(args, api_key) -> (window, session, feeds)`；`main(argv=None) -> int`，參數 `--model`、`--vision-model`、`--no-robot`。`--no-robot`：兩隻 `FakeRobot`（狗2 在 `(-1.5, 2.0, -pi/2)`）、存檔地圖、沒有相機（找東西會回報沒有眼睛）。真機：一把 `nav_lock`；`Nav2Robot(wait_nav2=60)` 兩隻（第二隻 `namespace='dog2'`）；相機 `/camera/...`、`/dog2/camera/...`；`MapFeed` 第二隻只收 `/dog2/plan`；一份 `ObjectMemory`、每隻自己的 `Eyes`（各自的 TF buffer、各自的看照片 `GeminiClient`）；每隻自己的 `GeminiClient`（對話用，系統提示詞說明它是哪隻、夥伴是誰、要用工具的 `message` 說話）；`extract_target` 用狗1 的 client 另開一個無工具的請求（算進預算）。啟動前檢查：60 s 內沒有 `/dog2/odom_gt` 的發布者 → 「模擬器沒有用 `--dogs 2` 開」；有但第二隻 Nav2 60 s 沒起來 → 「`nav.launch.py` 沒有用 `dogs:=2` 開」，顯示在時間軸、狀態變 failed。

- [ ] **Step 1：寫失敗的測試** — `test_no_key_exits_2`、`test_no_robot_window_starts`（offscreen：兩隻都待命，地圖有兩隻狗）、`test_no_robot_routes_dog2_command`（ScriptedLLM 代替 Gemini：「狗2 去廚房」只有狗2 的 FakeRobot 有目標）、`test_module_does_not_import_ros`。
- [ ] **Step 2：確認失敗** → **Step 3：實作** → **Step 4：全部通過；`colcon build` 成功；`ros2 run robot_dog_agent team --no-robot` 開得起來（offscreen，`timeout -s INT`）**
- [ ] **Step 5：Commit**：`robot_dog_agent: ros2 run robot_dog_agent team`

### Task 8：模擬實測、README、spec 結果

**Files:** Create `WS11/bin/team_check.py`（拋棄式：用 `team_app.create` 開 offscreen 視窗、送句子、讀 `/odom_gt`、`/dog2/odom_gt` 真值、數 `send` 次數、截圖）；Modify `AGENT/README.md`（「兩隻狗一起找東西」一節）、根 `README.md`（一行）、spec（「結果」一節）

- [ ] **Step 1：spec 第 7 節的實測 1～5**（模擬器 `--dogs 2`、`nav.launch.py dogs:=2`；用 plan 10 的 `stack2.sh` 寫法另寫一份到 `WS11/bin/`）。洗衣機的真實外框用 plan 8 的 `furniture_truth` 方法量（`.superpowers/sdd/2026-11-18-plan8-object-memory` 若已刪，就從 USD 讀洗衣機的外框）。每項記數字到 ledger；截一張實測 1 進行中的視窗圖。
- [ ] **Step 2：README 和 spec 結果** → **Step 3：測試全過、key 檢查；Commit**：`robot_dog_agent: team search verified in the simulator, README`
