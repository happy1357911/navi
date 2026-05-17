# AUTO_PICK_PLACE_THINKING

這份文件是給車上的 Codex 或後續接手者看的設計思路與交接紀錄。

它不是內部推理流水帳，而是可驗證、可接手、可修改的工程說明。

## 目標

建立一個不修改原本車子設定檔的自動夾取流程：

```text
偵測熊 -> 對準相機中心 -> 調整距離 -> 夾取
-> 偵測放置區 -> 對準相機中心 -> 調整距離 -> 放下
```

主要程式：

```text
workspaces/src/bear_auto_pick/bear_auto_pick_node.py
```

使用說明：

```text
workspaces/src/bear_auto_pick/README.md
```

## 為什麼放在 bear_auto_pick 資料夾

使用者要求盡量不要修改原先設定檔，所以這套功能採用「新增獨立節點」的方式。

目前沒有修改：

- `docker/compose/configs/hardware.yaml`
- `docker/compose/configs/controllers.yaml`
- `docker/compose/.env`
- `docker/compose/docker-compose_*.yml`
- `Dockerfile`
- 原本的 `arm_gripper_sequence.py`

這樣做的好處是：如果自動夾取節點有問題，可以直接停止該節點，不會影響原本 `kros_car`、相機、LiDAR、rosbridge 的啟動方式。

## 已建立的檔案

```text
workspaces/src/bear_auto_pick/bear_auto_pick_node.py
workspaces/src/bear_auto_pick/README.md
workspaces/src/bear_auto_pick/AUTO_PICK_PLACE_THINKING.md
```

## 核心 ROS Topic

自動夾取節點沿用現有車上 topic：

```text
/yolo/detections
/base_controller/cmd_vel
/arm_controller/joint_trajectory
/joint_states
```

其中：

- `/yolo/detections`：YOLO 偵測輸入，型別目前使用 `std_msgs/msg/String`
- `/base_controller/cmd_vel`：底盤速度控制，型別使用 `geometry_msgs/msg/TwistStamped`
- `/arm_controller/joint_trajectory`：手臂軌跡控制，型別使用 `trajectory_msgs/msg/JointTrajectory`
- `/joint_states`：關節回饋，型別使用 `sensor_msgs/msg/JointState`

## YOLO 接口設計

YOLO 已經在車上存在，所以此節點只預留接口，不把 YOLO 模型綁死在此程式內。

預設接收 topic：

```text
/yolo/detections
```

預設格式：

```json
{
  "label": "soft_bear",
  "confidence": 0.91,
  "center_x": 640,
  "center_y": 360,
  "bbox_width": 240,
  "bbox_height": 300,
  "image_width": 1280,
  "image_height": 720,
  "depth_m": 0.48
}
```

也支援多個 detection：

```json
{
  "image_width": 1280,
  "image_height": 720,
  "detections": [
    {
      "label": "hard_bear",
      "confidence": 0.88,
      "bbox": [520, 220, 260, 310]
    },
    {
      "label": "place_zone",
      "confidence": 0.95,
      "bbox": [350, 180, 420, 280]
    }
  ]
}
```

預設 label：

- 軟熊：`soft_bear`, `soft`, `bear_soft`
- 硬熊：`hard_bear`, `hard`, `bear_hard`
- 一般熊：`bear`, `teddy_bear`
- 放置區：`place_zone`, `placement_zone`, `drop_zone`, `box`

如果車上的 YOLO topic 不是 `/yolo/detections`，不要改程式，直接用參數：

```bash
python3 src/bear_auto_pick/bear_auto_pick_node.py --ros-args \
  -p detection_topic:=/your/yolo/topic \
  -p dry_run:=true \
  -p debug:=true
```

## 狀態機設計

程式使用狀態機，避免一收到 detection 就直接亂動。

狀態流程：

```text
SEARCH_BEAR
-> APPROACH_BEAR
-> PICK_WAIT
-> SEARCH_PLACE
-> APPROACH_PLACE
-> PLACE_WAIT
-> DONE
```

各狀態功能：

- `SEARCH_BEAR`：等待 YOLO 偵測到熊
- `APPROACH_BEAR`：將熊對準畫面中心，並靠近到指定距離
- `PICK_WAIT`：送出夾取手臂軌跡後等待動作完成
- `SEARCH_PLACE`：等待 YOLO 偵測到放置區
- `APPROACH_PLACE`：將放置區對準畫面中心，並靠近到指定距離
- `PLACE_WAIT`：送出放置手臂軌跡後等待動作完成
- `DONE`：流程完成，停止底盤

## 手臂角度來源

手臂角度沿用 `arm_gripper_sequence.py` 中的設定概念：

```text
arm_1 down: 143 deg
arm_2 down: 126 deg
arm_1 lift: 143 deg
arm_2 lift: 69 deg
gripper open: 189 deg
soft close: 144.5 deg
hard close: 138 deg
```

程式內會將 degree 轉成 rad，再送到：

```text
/arm_controller/joint_trajectory
```

安全限制：

```text
arm_1_joint: 30 deg ~ 210 deg
arm_2_joint: 0 deg ~ 240 deg
```

`gripper_joint` 目前不做同樣的角度範圍檢查，沿用原本範例的行為。

## 為什麼 pick 和 place 拆開

原本 `arm_gripper_sequence.py` 的流程最後會回到下方並打開夾爪。

自動搬運需要：

```text
夾起後保持閉合
-> 車子移動到放置區
-> 到放置區後再打開
```

所以在 `bear_auto_pick_node.py` 裡拆成：

- `make_pick_sequence()`
- `make_place_sequence()`

pick sequence：

```text
down + open
down + close
lift + hold close
```

place sequence：

```text
down + hold close
down + open
lift + open
```

## 距離控制設計

如果 YOLO 提供 `depth_m`：

- 使用 `depth_m - target_distance`
- 太遠就前進
- 到容許距離內就停止並進入下一動作

如果沒有 `depth_m`：

- 使用 `bbox_height / image_height` 當簡易距離判斷
- bbox 太小代表目標還遠
- bbox 達到門檻後視為靠近完成

預設距離：

```text
target_distance_bear_m: 0.43
target_distance_place_m: 0.50
```

這兩個值需要在實車上依相機位置、手臂夾取範圍和放置區大小微調。

## Debug 功能

新增參數：

```text
debug
```

使用：

```bash
python3 src/bear_auto_pick/bear_auto_pick_node.py --ros-args \
  -p dry_run:=true \
  -p debug:=true
```

debug 會輸出：

- YOLO JSON 解析結果
- 目前選到的熊或放置區
- 畫面中心誤差
- 深度或 bbox 距離判斷
- 預計送出的 `cmd_vel`
- 手臂 trajectory 每個點的 rad 值
- `/joint_states` 中手臂關節回饋

## Self-Check 功能

新增參數：

```text
self_check
self_check_require_live_topics
```

基本自我檢查：

```bash
python3 src/bear_auto_pick/bear_auto_pick_node.py --ros-args \
  -p self_check:=true
```

嚴格檢查 ROS graph：

```bash
python3 src/bear_auto_pick/bear_auto_pick_node.py --ros-args \
  -p self_check:=true \
  -p self_check_require_live_topics:=true
```

self-check 會檢查：

- 手臂角度是否在安全範圍
- topic 名稱是否設定
- YOLO JSON 是否可解析
- 軟熊、硬熊、放置區是否能正確選擇
- 距離控制是否能判斷前進與到達
- pick/place trajectory 是否能建立

`self_check=true` 會強制 `dry_run=true`，避免檢查時真的動車或動手臂。

## 第一次上車測試順序

建議順序：

```text
1. 啟動 kros_car / camera / YOLO
2. 執行 self_check
3. echo /yolo/detections 確認 YOLO 有資料
4. dry_run=true + debug=true
5. 手動發布 fake detection 測接口
6. dry_run=false + debug=true
```

對應指令都放在：

```text
workspaces/src/bear_auto_pick/README.md
```

## 已知風險

1. YOLO 格式若和目前預設 JSON 不同，需要調整 `parse_detection_item()`。
2. 如果沒有 `depth_m`，距離只能用 bbox 大小估算，精度較差。
3. 手臂角度雖沿用範例，但仍需要實車確認是否真的對準熊。
4. `enable_search_motion=true` 會讓車在找不到目標時慢速旋轉，第一次測試建議先保持 `false`。
5. 放置區 label 要和 YOLO 輸出一致，不一致時可用 `place_labels` 參數調整。

## 後續 Codex 接手建議

如果車上 Codex 要繼續改，建議優先處理順序：

1. 先用 `self_check=true` 確認節點基本功能。
2. 用 `ros2 topic echo /yolo/detections` 確認 YOLO 實際格式。
3. 若 YOLO 格式不同，只改 `parse_detection_item()` 或新增 adapter，不要改狀態機。
4. 實車調整 `target_distance_bear_m`、`target_distance_place_m`。
5. 實車調整手臂 down/lift/open/close 角度。
6. 確認 `/base_controller/cmd_vel` 仍然使用 `TwistStamped`。
7. 如果未來要包成正式 ROS 2 package，再新增 `package.xml`、`setup.py`，但目前為了不碰設定檔先維持 standalone script。

## 不建議直接使用的舊檔

目前有一個舊檔：

```text
workspaces/src/auto_pick_and_place.py
```

注意事項：

- 內容有亂碼
- 看起來有疑似不完整文字
- 使用 `/cmd_vel`
- 使用 `geometry_msgs/msg/Twist`
- 和目前 `kros_car` 文件中的 `/base_controller/cmd_vel` + `TwistStamped` 不一致

因此目前建議使用：

```text
workspaces/src/bear_auto_pick/bear_auto_pick_node.py
```

不要使用：

```text
scripts/auto_pick.sh
```

因為它目前指向舊檔 `workspaces/src/auto_pick_and_place.py`。
## Adaptive Stall 夾取更新

使用者後續要求：不要再把軟熊/硬熊綁死在固定夾取角度，而是讓夾爪關到碰到物體後，利用底層 `kros_car` 的 gripper anti-stall protection 自動退開，再把退開後的角度當成保持角度。

這版已在 `bear_auto_pick_node.py` 加入：

```text
grip_mode
adaptive_probe_close_deg
adaptive_probe_min_deg
adaptive_close_wait_sec
adaptive_max_wait_sec
adaptive_gripper_stable_epsilon_deg
adaptive_gripper_stable_time_sec
adaptive_fallback_hold_deg
```

預設：

```text
grip_mode = adaptive_stall
adaptive_probe_close_deg = 138.0
adaptive_probe_min_deg = 138.0
adaptive_fallback_hold_deg = 138.0
```

設計邏輯：

```text
1. YOLO 對齊熊並到達距離。
2. 送 adaptive_down_open。
3. 送 adaptive_probe_close 到一個足夠關閉的探測角度。
4. 等待底層 gripper anti-stall 保護觸發與 /joint_states 穩定。
5. 讀取 gripper_joint 目前角度。
6. 用該角度送 adaptive_lift_hold。
7. 放置時使用同一個 hold angle 下放，再打開。
```

底層設定在：

```text
wildbot_workspace/docker/compose/configs/hardware.yaml
```

相關設定：

```text
gripper_stall_error_ticks: 30
gripper_stall_trigger_ms: 500
gripper_stall_motion_epsilon_ticks: 3
gripper_stall_backoff_ticks: 10
gripper_stall_release_delta_ticks: 20
```

`README_kros_car.md` 說明：

```text
0-1000 ticks = 0-240 deg
```

所以：

```text
10 ticks = about 2.4 deg
```

也就是使用者說的「夾太緊會放開 2 度」在目前設定中約是 2.4 度。

注意：

```text
adaptive_probe_close_deg 不是最終夾取角度。
它只是讓夾爪往關閉方向走，真正 hold angle 會從 /joint_states 讀回。
如果 /joint_states 沒有 gripper_joint，會 fallback 到 adaptive_fallback_hold_deg。
```

探測角度底線：

```text
adaptive_probe_min_deg = 138.0
```

如果車上執行時誤設：

```text
adaptive_probe_close_deg < adaptive_probe_min_deg
```

程式會自動 clamp 成：

```text
adaptive_probe_close_deg = adaptive_probe_min_deg
```

這是為了避免 probe close 比 138 度更緊。

回退到舊版固定角度：

```bash
python3 src/bear_auto_pick/bear_auto_pick_node.py --ros-args \
  -p dry_run:=false \
  -p debug:=true \
  -p grip_mode:=fixed
```
