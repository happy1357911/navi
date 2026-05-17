# DIRECT_PICK_THINKING

這份文件給車上的 Codex 接手用，說明 `direct_bear_pick` 這版的設計原因、控制路徑、修改點與驗證方式。

## 使用者最新需求

使用者表示：

```text
熊會直接放在鏡頭前
```

因此這一版不需要：

```text
YOLO
SLAM / navigation
放置區偵測
底盤移動
相機影像處理
```

任務縮小成：

```text
熊已人工放好
-> 手臂直接下降張開
-> 夾爪閉合
-> 手臂抬高
-> 保持夾住
```

## 為什麼新建 direct_bear_pick

原因：

```text
1. 不修改原本設定檔。
2. 不影響前面已建立的 bear_auto_pick 或 nav_yolo_pick_place。
3. 這版任務更簡單，直接抓取即可。
4. 沒有 YOLO 與導航，所以可以在車上更快測手臂抓取角度。
```

新增檔案：

```text
workspaces/src/direct_bear_pick/direct_bear_pick_node.py
workspaces/src/direct_bear_pick/README.md
workspaces/src/direct_bear_pick/DIRECT_PICK_THINKING.md
```

## 已確認沿用的控制接口

手臂控制：

```text
/arm_controller/joint_trajectory
```

Type：

```text
trajectory_msgs/msg/JointTrajectory
```

joint：

```text
arm_1_joint
arm_2_joint
gripper_joint
```

手臂回授：

```text
/joint_states
```

Type：

```text
sensor_msgs/msg/JointState
```

這版完全不使用：

```text
/base_controller/cmd_vel
/yolo/detections
/auto_pick_place/nav_command
/auto_pick_place/nav_state
```

## 手臂角度來源

角度沿用 `arm_gripper_sequence.py`：

```text
arm_1 down: 143 deg
arm_2 down: 126 deg
arm_1 lift: 143 deg
arm_2 lift: 69 deg
gripper open: 189 deg
soft close: 144.5 deg
hard close: 138 deg
```

安全檢查：

```text
arm_1_joint: 30 deg ~ 210 deg
arm_2_joint: 0 deg ~ 240 deg
```

夾爪不做上下限檢查，沿用原本測試程式的做法。

## 和 arm_gripper_sequence.py 的差異

原始 `arm_gripper_sequence.py` 的 pick sequence 裡有一個最後張開/回到下方的 step。  
這一版為了符合「抓起來並保持」的任務，改成三段：

```text
step_1_down_open
step_2_close_gripper
step_3_lift_hold
```

最後停在：

```text
arm lift + gripper close
```

不會自動放開。

## 狀態機

```text
WAITING
-> READY_TO_PICK
-> PUBLISHING
-> PICK_WAIT
-> HOLDING_BEAR
```

錯誤：

```text
ERROR
```

### WAITING

如果 `auto_start=true`，等待 `startup_delay_sec` 後自動開始。  
如果 `auto_start=false`，等待 `/direct_bear_pick/start` 指令。

### READY_TO_PICK

確認是否需要等待 `/arm_controller/joint_trajectory` 有 subscriber。

### PUBLISHING

建立並發布 `JointTrajectory`。  
若 `dry_run=true`，只印出資訊，不發布。

### PICK_WAIT

等待手臂軌跡時間結束。

### HOLDING_BEAR

手臂應已抬高，夾爪保持閉合。

## 修改點

車上 Codex 可先搜尋：

```bash
grep -n "MODIFY HERE\\|CHECK CAREFULLY" src/direct_bear_pick/direct_bear_pick_node.py
```

重點標記：

```text
CHECK CAREFULLY - ARM CONTROLLER TOPICS
MODIFY HERE - DIRECT PICK MODE
MODIFY HERE - DIRECT PICK COMMAND INTERFACE
CHECK CAREFULLY - SIMPLE TASK STATE MACHINE
MODIFY HERE - ARM PICK SEQUENCE
```

通常只需要調：

```text
bear_kind
gripper_close_soft_deg
gripper_close_hard_deg
close_angle_override_deg
arm1_down_deg
arm2_down_deg
arm1_lift_deg
arm2_lift_deg
```

## 指令

語法檢查：

```bash
python3 -m py_compile src/direct_bear_pick/direct_bear_pick_node.py
```

self-check：

```bash
python3 src/direct_bear_pick/direct_bear_pick_node.py --ros-args \
  -p self_check:=true
```

dry-run：

```bash
python3 src/direct_bear_pick/direct_bear_pick_node.py --ros-args \
  -p dry_run:=true \
  -p debug:=true \
  -p bear_kind:=soft
```

真實抓取軟熊：

```bash
python3 src/direct_bear_pick/direct_bear_pick_node.py --ros-args \
  -p dry_run:=false \
  -p debug:=true \
  -p bear_kind:=soft
```

真實抓取硬熊：

```bash
python3 src/direct_bear_pick/direct_bear_pick_node.py --ros-args \
  -p dry_run:=false \
  -p debug:=true \
  -p bear_kind:=hard
```

手動觸發模式：

```bash
python3 src/direct_bear_pick/direct_bear_pick_node.py --ros-args \
  -p dry_run:=false \
  -p debug:=true \
  -p auto_start:=false
```

觸發：

```bash
ros2 topic pub --once /direct_bear_pick/start std_msgs/msg/String "{data: 'soft'}"
```

或：

```bash
ros2 topic pub --once /direct_bear_pick/start std_msgs/msg/String "{data: 'hard'}"
```

指定夾爪角度：

```bash
ros2 topic pub --once /direct_bear_pick/start std_msgs/msg/String \
  "{data: '{\"command\":\"start\",\"bear_kind\":\"soft\",\"close_angle_deg\":145.0}'}"
```

觀察狀態：

```bash
ros2 topic echo /direct_bear_pick/status
```

觀察軌跡：

```bash
ros2 topic echo /arm_controller/joint_trajectory
```

## Self-check 內容

`run_self_check()` 會檢查：

```text
1. arm_1 / arm_2 角度是否在安全範圍。
2. topic 名稱是否為空。
3. command parser 能否解析 JSON。
4. soft / hard trajectory 是否能產生三個 point。
5. 如果 self_check_require_live_topics=true，會要求 arm controller 與 joint state topic 真的存在。
```

## Debug 內容

`/direct_bear_pick/status` 會包含：

```text
state
task_id
bear_kind
dry_run
auto_start
close_angle_deg
arm_feedback_seen
arm_subscribers
error_reason
stamp_sec
```

`debug=true` 時，會額外印出：

```text
每個 trajectory step 的角度
/joint_states 中 arm_1_joint、arm_2_joint、gripper_joint 的回授
狀態切換
```

## 真車測試建議

順序：

```text
1. 確認熊已放在夾爪可抓位置。
2. 執行 self_check。
3. 執行 dry_run=true + debug=true。
4. echo /arm_controller/joint_trajectory，確認軌跡內容。
5. 第一次 dry_run=false 時使用 soft，或使用較保守 close_angle_override_deg。
6. 若夾太鬆，調小或調大 close_angle_override_deg 要以真車實測方向為準。
7. 若手臂下降位置不對，調 arm1_down_deg / arm2_down_deg。
8. 若抬高位置不對，調 arm1_lift_deg / arm2_lift_deg。
```

## 剩餘不確定點

這些必須在車上確認：

```text
1. 熊人工放置的位置是否真的在夾爪可抓範圍。
2. 軟熊與硬熊最適合的夾爪閉合角度。
3. arm_controller 是否已啟動並訂閱 /arm_controller/joint_trajectory。
4. /joint_states 是否包含三個手臂 joint。
5. 手臂下降時是否會碰撞桌面、地面或車體。
```

## 安全提醒

這版沒有感測器確認熊的位置。  
如果熊沒有放好，程式仍然會照固定軌跡抓取，所以真車第一次測試一定要有人在旁邊監看並準備急停。
