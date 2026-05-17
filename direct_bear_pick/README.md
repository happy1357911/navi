# direct_bear_pick 使用說明

這一版是「不用 YOLO、不用導航、不控制底盤」的直接抓取版本。

適用情境：

```text
人先把熊放在鏡頭前、夾爪能抓到的位置
-> 執行程式
-> 手臂下降並張開夾爪
-> 夾住熊
-> 抬高並保持夾住
```

## 檔案

```text
workspaces/src/direct_bear_pick/direct_bear_pick_node.py
workspaces/src/direct_bear_pick/README.md
workspaces/src/direct_bear_pick/DIRECT_PICK_THINKING.md
```

## 重要限制

這版沒有任何辨識功能，因此程式不知道熊是否真的在正確位置。

請在執行前人工確認：

```text
1. 熊已經放在夾爪可抓的位置。
2. 熊沒有卡住輪子、手臂或車體。
3. 夾爪下降時不會撞到桌面、地面或其他物體。
4. 使用 soft / hard 對應正確的夾爪角度。
```

## 控制接口

沿用目前專案已確認的手臂控制 topic：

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

回授 topic：

```text
/joint_states
```

## 流程狀態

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

## 手臂角度

角度沿用 `arm_gripper_sequence.py`，單位是 degree，送到 ROS 時會轉成 rad。

```text
arm_1 down: 143 deg
arm_2 down: 126 deg
arm_1 lift: 143 deg
arm_2 lift: 69 deg
gripper open: 189 deg
soft close: 144.5 deg
hard close: 138 deg
```

這版最後停在：

```text
arm lift + gripper close
```

也就是抬高並保持夾住，不會自動張開。

## 快速搜尋修改點

車上 Codex 可用：

```bash
grep -n "MODIFY HERE\\|CHECK CAREFULLY" src/direct_bear_pick/direct_bear_pick_node.py
```

重要標記：

```text
CHECK CAREFULLY - ARM CONTROLLER TOPICS
MODIFY HERE - DIRECT PICK MODE
MODIFY HERE - DIRECT PICK COMMAND INTERFACE
CHECK CAREFULLY - SIMPLE TASK STATE MACHINE
MODIFY HERE - ARM PICK SEQUENCE
```

## 執行步驟

以下指令從 `wildbot_workspace` 執行。

### 1. 啟動車子服務

```bash
./scripts/kros_car.sh
```

或使用完整啟動：

```bash
./scripts/00_start_all.sh
```

### 2. 進入 container

```bash
./launch_shell.sh
```

### 3. 語法檢查

```bash
python3 -m py_compile src/direct_bear_pick/direct_bear_pick_node.py
```

### 4. self-check

```bash
python3 src/direct_bear_pick/direct_bear_pick_node.py --ros-args \
  -p self_check:=true
```

嚴格檢查 live topic：

```bash
python3 src/direct_bear_pick/direct_bear_pick_node.py --ros-args \
  -p self_check:=true \
  -p self_check_require_live_topics:=true
```

### 5. dry-run

啟動後自動模擬抓取，不送真實手臂命令：

```bash
python3 src/direct_bear_pick/direct_bear_pick_node.py --ros-args \
  -p dry_run:=true \
  -p debug:=true \
  -p bear_kind:=soft
```

硬熊：

```bash
python3 src/direct_bear_pick/direct_bear_pick_node.py --ros-args \
  -p dry_run:=true \
  -p debug:=true \
  -p bear_kind:=hard
```

### 6. 真實抓取

軟熊：

```bash
python3 src/direct_bear_pick/direct_bear_pick_node.py --ros-args \
  -p dry_run:=false \
  -p debug:=true \
  -p bear_kind:=soft
```

硬熊：

```bash
python3 src/direct_bear_pick/direct_bear_pick_node.py --ros-args \
  -p dry_run:=false \
  -p debug:=true \
  -p bear_kind:=hard
```

## 手動觸發模式

如果不想啟動後自動抓，可以使用：

```bash
python3 src/direct_bear_pick/direct_bear_pick_node.py --ros-args \
  -p dry_run:=false \
  -p debug:=true \
  -p auto_start:=false
```

觸發軟熊抓取：

```bash
ros2 topic pub --once /direct_bear_pick/start std_msgs/msg/String "{data: 'soft'}"
```

觸發硬熊抓取：

```bash
ros2 topic pub --once /direct_bear_pick/start std_msgs/msg/String "{data: 'hard'}"
```

JSON 觸發：

```bash
ros2 topic pub --once /direct_bear_pick/start std_msgs/msg/String \
  "{data: '{\"command\":\"start\",\"bear_kind\":\"hard\"}'}"
```

指定夾爪閉合角度：

```bash
ros2 topic pub --once /direct_bear_pick/start std_msgs/msg/String \
  "{data: '{\"command\":\"start\",\"bear_kind\":\"soft\",\"close_angle_deg\":145.0}'}"
```

重置狀態：

```bash
ros2 topic pub --once /direct_bear_pick/start std_msgs/msg/String "{data: 'reset'}"
```

## 常用除錯指令

觀察狀態：

```bash
ros2 topic echo /direct_bear_pick/status
```

觀察手臂軌跡：

```bash
ros2 topic echo /arm_controller/joint_trajectory
```

觀察 joint state：

```bash
ros2 topic echo /joint_states
```

確認 topic type：

```bash
ros2 topic type /arm_controller/joint_trajectory
ros2 topic type /joint_states
```

列出 topic：

```bash
ros2 topic list
```

## 重要參數

| 參數 | 預設值 | 功能 |
|---|---:|---|
| `dry_run` | `true` | true 時不送真實手臂命令 |
| `debug` | `false` | 顯示 debug 訊息 |
| `self_check` | `false` | 執行子功能檢查 |
| `auto_start` | `true` | 啟動後自動抓 |
| `startup_delay_sec` | `2.0` | 自動抓取前等待秒數 |
| `bear_kind` | `soft` | `soft` 或 `hard` |
| `trajectory_topic` | `/arm_controller/joint_trajectory` | 手臂軌跡 topic |
| `joint_state_topic` | `/joint_states` | 手臂回授 topic |
| `command_topic` | `/direct_bear_pick/start` | 手動觸發 topic |
| `status_topic` | `/direct_bear_pick/status` | 狀態輸出 topic |
| `wait_for_arm_subscriber` | `true` | 真實執行前等待 arm controller subscriber |
| `close_angle_override_deg` | `-1.0` | 大於等於 0 時覆蓋預設閉合角度 |

## 真車上線前檢查

```text
1. 先跑 self_check。
2. 先跑 dry_run=true + debug=true。
3. 確認 /arm_controller/joint_trajectory 有 subscriber。
4. 確認熊已經在夾爪可抓範圍。
5. 第一次真實抓取時手要靠近急停。
6. 若太鬆或太緊，再調 close_angle_override_deg。
```
