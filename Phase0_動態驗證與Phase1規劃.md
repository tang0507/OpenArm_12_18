# OpenArm 雙臂 Phase 0 動態驗證與 Phase 1 速度控制計畫

2026-12-21　｜　Isaac Sim 6.0.1 桌面版、RViz2、ROS 2 Humble　｜　僅模擬

**手動閉迴路與 HOLD 主要功能通過，連續自動控制暫緩。** 已完成本輪動態測試，正常關閉整組模擬。未連接實體手臂、未啟動 CAN 或硬體驅動。沒有改動 IK、Adapter、啟動檔或控制設定，沒有實作速度模式、APF 或 iAPF。

最重要的結果是，兩側共 **4/4 次**在運動中拒絕新目標後仍完成先前的運動。若避障控制器下一步求解失敗，手臂可能繼續朝危險區移動。雙臂 **6/6 次**都能經由 HOLD 中止並保持，現行拒絕流程沒有自動呼叫它。

[量測摘要](openarm_ros2_ws/evidence/phase0_20261221/timing_summary.json) · [同步數據](openarm_ros2_ws/evidence/phase0_20261221/sync.json) · [ROS 2 拓樸](openarm_ros2_ws/evidence/phase0_20261221/graph.txt) · [測試證據資料夾](openarm_ros2_ws/evidence/phase0_20261221/) · [前次離線驗證](Phase0_1_離線驗證.md)

## 1. 驗收總覽

| 項目 | 判定 | 實測或限制 |
|---|---|---|
| 控制環境隔離 | 通過 | 本機 Domain 72。雙臂只有 Isaac 接收運動命令，只有 Isaac 發布關節回授和時鐘。結束後無 mock 接手。 |
| 左右臂獨立 | 通過 | 32 次單臂升降均到位。未命令側最大變化 3.854×10⁻⁸ rad，無新增對側軌跡。兩種先後順序的重疊運動皆完成。 |
| Isaac 與 RViz | 運動樣本通過 | 1,337/1,337 筆運動回授有同戳 TF。全程 5,274/5,279 筆完整配對，另 5 筆低速時未找到同戳 TF。 |
| 手動逆運動學（IK） | 功能可用，有例外 | XYZ、姿態與實際拖曳雙側箭頭成功。左側拖曳中一次未收斂。錄製中有一次右側單發 CLI 目標未產生軌跡，停止錄製後重試成功。 |
| 碰撞拒絕 | 指定案例通過 | 兩個機身目標均未產生軌跡。兩手相向時，先發的右手到位，後發的左手被拒。 |
| 同臂新目標 | 有效替換通過 | 4/4 次有效新指令中斷舊軌跡。4/4 次無效新指令沒有取消舊軌跡。 |
| HOLD 與解除 | 通過 | 6 次雙臂運動中停止，停止後最大測得漂移 0 rad。另測 Qt 面板、解除、重送停止前舊命令與新命令。 |
| 一般指令逆序 | 保護不足 | 先前離線測出較舊戳可覆蓋新計畫。本次錄製沒有自然逆序事件，未在運動中注入亂序軌跡。 |
| 10 Hz 六維速度控制 | 待後續授權 | 本次量到手動 IK 與位置段的基準，未測 DLS 速度控制或兩種短段的實際追蹤。 |

## 2. 實際執行環境與資料流

用 [rviz_ik.sh](rviz_ik.sh#L1) 的 `isaac` 模式啟動，依序執行 `graph`、`joints`、`test-isaac`、`test-hold`，再分開執行量測、桌面拖曳與 CLI 測試。既有兩個回歸測試均以 0 結束。模擬的執行檔與工作樹版本於測前核對。本次以含既有未提交變更的工作樹為準，基底為 `bfefbe5`。

- `ROS_DOMAIN_ID=72`、`ROS_LOCALHOST_ONLY=1`、`rmw_fastrtps_cpp`。IK、模型發布器、RViz 使用模擬時間。啟動器排除既有來源與軌跡接收端，模型建立時排除 ros2_control。見 [model.py:106–155](openarm_ros2_ws/src/openarm_custom_ik/model.py#L106) 和 [isaac.launch.py:35–75](openarm_ros2_ws/src/openarm_custom_ik/launch/isaac.launch.py#L35)。
- OpenArm v2 雙臂各 7 個轉動關節，夾爪固定。PhysX 使用 CPU、240 Hz、零重力，關節使用加速度驅動，剛性 6400、阻尼 160。GUI 由 RTX 4060 Laptop GPU 顯示。[isaac_live.py:31–96](openarm_ros2_ws/src/openarm_custom_ik/isaac_live.py#L31) 與 [啟動摘要](openarm_ros2_ws/evidence/phase0_20261221/launch_excerpt.txt)。
- 以下相對名稱都位於 `/openarm_demo`。`[left/]` 只在左側加上，例如右側 `/openarm_demo/target_mm`、左側 `/openarm_demo/left/target_mm`。`{side}` 依側別換成 `right` 或 `left`。

```text
CLI 的 XYZ 或位姿 ── [left/]target_mm 或 [left/]target_pose ──┐
RViz 的左右平移箭頭 ── [left/]palm/feedback ─────────────────┘
                              ↓
       palm_ik 或 left_palm_ik（求解、限位及碰撞預檢）
                              ↓
       {side}_joint_trajectory_controller/joint_trajectory
                              ↓
       isaac_openarm_adapter（複檢、插值）→ PhysX 雙臂
                              ↓
       Adapter 讀取同一步的實際 q、q̇ 及腕部位姿
        ├─ /clock
        ├─ [left/]isaac_pose、[left/]isaac_tcp
        └─ joint_states
             ├─ 兩個 IK 的起點
             └─ robot_state_publisher + URDF → /tf、/tf_static → RViz

hold_panel ── set_hold 服務 → Adapter ── hold_state → 兩個 IK 與面板
```

| Topic 或服務 | 發布者或呼叫端 | 接收者與內容 |
|---|---|---|
| `[left/]target_mm`、`[left/]target_pose` | CLI 或單一測試端 | 各側 IK 接收 Point 的毫米座標，或 world 的 PoseStamped，位置用公尺、旋轉用四元數。 |
| `[left/]palm/feedback` | RViz | IK 內的互動標記伺服器，拖曳走同一個 `Demo.move`。 |
| `[left/]palm/update`、`[left/]status` | 各側 IK | RViz 顯示箭頭和狀態文字。箭頭表示目標，模型取自 TF。 |
| `{side}_joint_trajectory_controller/joint_trajectory` | 右 `palm_ik`、左 `left_palm_ik` | `isaac_openarm_adapter` 每側收一個 JointTrajectory 單點，7 個角度 rad 與時間。 |
| `joint_states` | Adapter | `robot_state_publisher` 和兩個 IK。實際順序 L1,R1,…,L7,R7，須依名稱重排。 |
| `/tf`、`/tf_static`、`robot_description` | `robot_state_publisher` | RViz 依關節變換與模型描述繪圖。 |
| `/clock`、`[left/]isaac_pose`、`[left/]isaac_tcp` | Adapter | 模擬時鐘供 ROS 節點使用。獨立掌心量測供比對或 CLI 查詢。 |
| `set_hold`、`hold_state` | 面板呼叫 SetBool，Adapter 發布 Bool | 雙臂共用。切換時立即回報，另每 24 個物理步回報。 |

[節點清單](openarm_ros2_ws/evidence/phase0_20261221/nodes.txt)、[關節順序](openarm_ros2_ws/evidence/phase0_20261221/joints.txt) 和 [逐 Topic 發布者與訂閱者](openarm_ros2_ws/evidence/phase0_20261221/graph.txt) 為測試器及錄製器接入前的快照。每條軌跡各一發一收，`joint_states` 一發三收，TF 兩條各一發兩收。沒有 MoveIt、控制器管理器或 FollowJointTrajectory Action。Topic 名稱中的 controller 在這條路徑由自訂 Adapter 實作。

量測器只發布座標及呼叫 HOLD。錄製器是被動訂閱者。另一次隔離的 [test_hold.py:114–123](openarm_ros2_ws/test_hold.py#L114) 在核對唯一模擬收令端後，暫時新增測試發布者，刻意重送一筆停止前的右臂軌跡，隨即移除。這項測試沒有和錄製器或其他操作者並行。

關閉後以短暫唯讀節點觀察 2.5 秒，只剩探測節點，關節、時鐘、兩種 TF 和兩臂軌跡均 0 發布者、0 訂閱者。[關閉後清單](openarm_ros2_ws/evidence/phase0_20261221/shutdown.txt)

## 3. 動態量測

### 3.1 回授頻率及同步

第二份完整錄製共 30,240 筆訊息，資料庫完整性檢查通過。以第一筆至最後一筆 `joint_states` 計算 `(N−1)/時間差`。模擬時間取訊息戳，主機時間取 rosbag 寫入的接收時刻。兩種時鐘分別計算。

| 項目 | 實測 | 解讀 |
|---|---|---|
| 關節回授 | 5,279 筆，87.9667 模擬秒，137.7503 主機秒 | 超過 60 模擬秒的目標。實時倍率 0.6386。 |
| 模擬時間 | **60.000 Hz**，間隔 16.667 ms | 單調遞增，間隔超過 25 ms 共 0 次。符合每 4 個物理步回報 1 次。 |
| 主機接收 | **38.316 Hz** | 間隔中位 23.606 ms，P95 44.093 ms，P99 54.873 ms，最大 88.231 ms。 |
| 關節、時鐘、雙掌與 TF 完整同戳 | 5,274/5,279，約 99.905% | 23 個固定變換。每筆動態 TF 必須含齊 14 個關節。未配對資料沒有補值。 |
| 動態 TF 與 URDF 關節角 | 最大旋轉誤差 4.44×10⁻¹⁶ rad | 按 URDF 軸向和零位由回授角重建 14 個局部旋轉。 |
| 右掌 world 位姿 | 最大差 0.000301 mm、0.00004475° | 由 TF 鏈重建，對照 PhysX 的腕位姿及工具偏移。 |
| 左掌 world 位姿 | 最大差 0.000237 mm、0.00003381° | 同上，兩側皆小於既有 0.02 mm、0.02° 的比對門檻。 |
| TF 與關節的錄製到達時間差 | 中位 0.261 ms，P95 0.622 ms，最大 331.625 ms | 運動時中位 0.228 ms，P95 0.609 ms，最大 2.396 ms。 |

P95 表示樣本的第 95 百分位。任一軸 `|q̇| > 0.01 rad/s` 列為運動。5 筆缺配都集中在錄製後第 106.25 至 106.39 主機秒，此時最高關節速率約 0.000184 rad/s。最大 TF 延遲也在這個區間附近。尚無法區分發布器排程、DDS 傳遞或錄製器延遲。全程不能宣稱逐幀無遺漏。

這些同戳資料顯示 RViz 使用的 TF 能反映 PhysX 運動。視窗另用截圖與互動操作確認，沒有量測螢幕逐幀顯示延遲。下一階段應從關節快照計算控制所需的正運動學（FK），避免等待視覺化資料。

[完整數據](openarm_ros2_ws/evidence/phase0_20261221/sync.json) · [低速缺配與互動事件](openarm_ros2_ws/evidence/phase0_20261221/bag_events.txt) · [運動時統計](openarm_ros2_ws/evidence/phase0_20261221/bag_diagnostics.txt) · [同戳運算](openarm_ros2_ws/phase01/phase0_bag_check.py#L42) · [PhysX 直接量測](openarm_ros2_ws/src/openarm_custom_ik/isaac_ros_adapter.py#L81)

### 3.2 左右獨立、手動 IK 與碰撞

- 兩輪各做 4 組左、右各升高 30 mm 並回原點。每側共 16 筆，全部通過。到位要求最大關節目標誤差 < 0.0001 rad、該側最大速率 < 0.001 rad/s。另一側沒有新軌跡，最大變化低於 0.001 rad。另測左右各升高 60 mm，在先動臂未到位時啟動另一側，兩種先後順序皆到位。
- 既有 [test_motion.py:60–85](openarm_ros2_ws/test_motion.py#L60) 同時要求 TF 與 PhysX 各自距目標 < 0.02 mm，兩者互差也 < 0.02 mm。指定姿態時兩個角度誤差分別須 < 0.02°。實測右手 X 從 352 到 357 mm 有中途回授，雙側 XYZ、姿態、拖曳訊息、不可達拒絕及不相容姿態拒絕均通過。[原始結果](openarm_ros2_ws/evidence/phase0_20261221/motion.txt)
- 另以桌面滑鼠事件在實際 RViz 視窗先拖左手、再拖右手 Z 軸，每側錄得 35 個互動事件。左掌 Z 約 213.400 → 288.438 mm，右掌 214.400 → 302.959 mm。左手初次拖動曾短暫回報一次 `IK did not converge`。首段有 Z=213.3791 mm 的微小向下偏移，接近完全伸直邊界，因果仍待確認。後續上移成功。
- 自碰撞及平台碰撞已開啟，啟動比對通過 99 個碰撞形狀，排除 14 組直接相鄰關節對。既有 [CollisionGuard.check](openarm_ros2_ws/src/openarm_custom_ik/collision_guard.py#L129) 沿路徑按關節最大步幅 0.2° 採樣檢查，非相鄰凸包間隙參數 3 mm。這是指定模型與測例下的檢查，未驗證所有連續路徑或撞擊後反應。

| 碰撞案例，world 毫米 | 觀察 | 驗收 |
|---|---|---|
| 右 XYZ (0,0,300) | `right_ee_link1 / body_link0` | 未新增軌跡 |
| 左拖曳訊息 (0,0,299) | `left_ee_link1 / body_link0` | 未新增軌跡 |
| 先右 (250,0,400)，再左 (250,−1,399) | `right_ee_link1 / left_ee_link1` | 左無新增軌跡且維持原位。右掌到 (249.997,−0.005,399.987)，之後可回原點。 |

[測例](openarm_ros2_ws/test_motion.py#L227) · [碰撞與關閉紀錄](openarm_ros2_ws/evidence/phase0_20261221/launch_excerpt.txt)

| 桌面操作 | RViz | Isaac Sim |
|---|---|---|
| 雙臂下垂 | [下垂](openarm_ros2_ws/evidence/phase0_20261221/rviz.png) | [下垂](openarm_ros2_ws/evidence/phase0_20261221/isaac.png) |
| 左手上移 | [左手](openarm_ros2_ws/evidence/phase0_20261221/rviz_left.png) | [左手](openarm_ros2_ws/evidence/phase0_20261221/isaac_left.png) |
| 再移動右手 | [雙手](openarm_ros2_ws/evidence/phase0_20261221/rviz_both.png) | [雙手](openarm_ros2_ws/evidence/phase0_20261221/isaac_both.png) |

**單發指令異常**　錄製中，左手 CLI 回原點成功。第 114.2645 主機秒錄到右手 `target_mm` 回原點，但最後一筆右臂軌跡仍在第 79.6940 秒，沒有後續右臂拒絕訊息，右掌留在 302.959 mm。停止錄製、核對訂閱端後，同一目標成功回到 214.400 mm。再測右側 244.401 → 214.400、左側 243.401 → 213.400 mm，四次都成功。

[pose_cli.py:62](openarm_ros2_ws/src/openarm_custom_ik/pose_cli.py#L62) 使用 `ros2 topic pub --once -w 1`。錄製器也訂閱目標，達到一個匹配端不能證明 IK 已收到。短程序的探索時序是可能原因，尚未證實。後續可在有無錄製器兩組各重複多次，用已確認連到指定 IK 的常駐發送端作對照，分別計數發布、IK 接受、Adapter 接受與到位。避免無條件重送可能已執行的命令。

[錄製時 CLI](openarm_ros2_ws/evidence/phase0_20261221/cli.txt) · [當時訂閱端](openarm_ros2_ws/evidence/phase0_20261221/right_check.txt) · [停止錄製後重試](openarm_ros2_ws/evidence/phase0_20261221/manual_home.txt) · [其後四筆](openarm_ros2_ws/evidence/phase0_20261221/manual_cli_no_bag.txt)

### 3.3 控制延遲與 HOLD

量測使用同一測試程序的主機單調時鐘。計時由常駐發布端送出 Point 前開始，至測試端收到同側軌跡或關節回授。以任一同側軸相對起點超過 0.001 rad 為開始移動。包含通訊、排程與採樣，不含 CLI 程序啟動或視窗顯示時間，也無法單獨分離求解器耗時。

| 項目 | 中位數 / P95（ms） | 最大值（ms） |
|---|---|---|
| 送座標至收到軌跡，32 次 | 10.95 / 22.94 | 26.38 |
| 送座標至首次可見關節運動，32 次 | 37.22 / 63.78 | 67.49 |
| 其中右側，16 次 | 36.94 / 53.38 | 67.49 |
| 其中左側，16 次 | 37.93 / 63.10 | 65.65 |
| HOLD 服務請求至成功應答，6 次 | 16.07 / 27.14 | 29.13 |
| HOLD 請求至首次符合靜止的回授，6 次 | **30.66 / 47.96** | **50.07** |
| 應答到該筆回授，6 次 | 15.63 / 20.82 | 20.94 |

要求兩臂 J4 角度均在 0.18–0.55 rad 且速度均 > 0.1 rad/s 時才發停止。靜止時間取連續三筆 14 軸速率皆 < 0.001 rad/s 的第一筆。從請求到人眼看到畫面、從實際按鍵到服務送出均未計時。樣本數小，最大值是這次的觀測值。

- 停止時兩臂 J4 約 0.1873–0.2273 rad，原目標約 1.0085 rad。最後一筆停止前快照到第一筆靜止快照的 J4 差值最大為 0 rad，無法排除採樣間的微小運動。
- 每次應答後保持至少 1.1 模擬秒，解除後再觀察至少 1.2 模擬秒。從靜止快照起到解除觀察結束，所有關節最大測得漂移 **0 rad**，低於 10⁻⁴ rad，沒有新軌跡、沒有續跑。重新發命令才返回原點。
- 另外以離屏 Qt 面板點擊停止，在 HOLD 期間送 XYZ、姿態和拖曳。解除後再送舊拖曳放開事件與一筆停止前軌跡，均未觸發運動。新左 XYZ 與右拖曳成功。空白鍵只能停止，須按解除鍵恢復接令。
- [Adapter.set_hold](openarm_ros2_ws/src/openarm_custom_ik/isaac_ros_adapter.py#L133) 會清除兩側計畫、鎖住當前量測位置並把模擬關節速度直接設為零。環境為零重力，以上結果只適用於這個模擬設定，不能用來推估實機煞停距離或急停能力。

[第 1 輪](openarm_ros2_ws/evidence/phase0_20261221/latency.json) · [第 2 輪](openarm_ros2_ws/evidence/phase0_20261221/latency_repeat.json) · [合併統計](openarm_ros2_ws/evidence/phase0_20261221/timing_summary.json) · [量測方法](openarm_ros2_ws/phase01/phase0_live.py#L115) · [面板結果](openarm_ros2_ws/evidence/phase0_20261221/hold.txt) · [就緒](openarm_ros2_ws/evidence/phase0_20261221/hold_ready.png) · [停止](openarm_ros2_ws/evidence/phase0_20261221/hold_active.png)

## 4. 即時控制的兩個風險與建議處置

### 4.1 為什麼拒絕後仍會繼續

每輪左右各一次，先送 Z +60 mm。J4 約 0.187300 rad 時向同側送 X=1900 mm 的不可達目標。四次均出現 IK 未收斂，該側沒有新軌跡，最後 J4 到 **1.008517 rad**，距原目標僅約 0.000005 rad。從送出無效目標前的快照起又走了約 **0.821217 rad（47.05°）**。改送有效的原點目標，四次都立即改走回程，最終 J4 絕對值 < 5×10⁻⁹ rad。[同臂對照測試](openarm_ros2_ws/phase01/phase0_live.py#L144)

[Demo.move](openarm_ros2_ws/src/openarm_custom_ik/ik_node.py#L186) 遇到 IK、限位或碰撞失敗會保留上個目標，Adapter 收不到取消指示。[ArmChannel.command / update](openarm_ros2_ws/src/openarm_custom_ik/isaac_ros_adapter.py#L35) 只有通過檢查才替換 `plan`，轉接器本身的拒絕分支也直接返回，後續物理步沿用舊段。

**範圍**　這 4 次在模擬中注入的是 IK 不可達案例。Adapter 拒收越界、錯誤欄位或碰撞軌跡後保留舊段的結論來自[前次離線測試](Phase0_1_離線驗證.md#32-替換拒絕與時間戳)和程式碼。相向碰撞案例是不同手臂先後收到目標，不能代替同臂拒絕測試。

### 4.2 為什麼舊命令仍可能覆蓋新命令

[IK 寫入軌跡戳](openarm_ros2_ws/src/openarm_custom_ik/ik_node.py#L230) 使用求解所依據的關節回授時間。Adapter 檢查是否晚於解除戳、是否來自未來，沒有在一般運動期間保存最後接受的指令序號、戳或最大年齡。回授端的單調檢查只能保護關節快照。

前次離線將當前時間設為 1.20 s，先送 1.19 s 的 0.04 rad，再送 1.05 s 的 0.02 rad。兩側最後都採用較舊的 0.02 rad。這次動態重送的舊軌跡跨過 HOLD 解除邊界，確實被擋下。兩者檢查的條件不同。

完整錄製中右側 51 筆、左側 47 筆軌跡沒有逆序，但右側 2 對、左側 1 對相鄰命令戳相同，該三對的目標也完全相同。兩次互動可能共用一筆回授，僅靠戳無法區分先後。[實際戳統計](openarm_ros2_ws/evidence/phase0_20261221/bag_diagnostics.txt) · [重複戳與目標角差](openarm_ros2_ws/evidence/phase0_20261221/ready_check.txt)

### 4.3 建議的最低保護，均待確認

建議將下列行為先限制在新增的速度實驗模式。保留目前手動模式及既有面板。未經確認不變更手動拒絕策略，也不進行連續雙臂避障。

| 機制 | 配置位置 | 建議規則 |
|---|---|---|
| 時間戳與有效期 | 速度入口及最終 Adapter | 分開保存輸入生成戳、回授戳和到期時間。以同一模擬時鐘檢查過期、未來、時鐘倒退和重設。舊封包丟棄，不刷新存活時間。 |
| 序號及控制權 | 唯一發送端與 Adapter | 用工作階段 ID、雙臂共用遞增序號及來源辨認新舊。相同或較小序號不得覆寫已接受命令。切換、重啟、HOLD 或時鐘回跳時，立即註銷舊工作階段。 |
| 成對提交與回執 | Adapter 在物理步邊界 | 一個週期兩側均到齊，對最新量測做聯合限位、速度與碰撞檢查，全部通過才同時替換。回報序號、接受或拒絕原因、實際套用戳。單臂測試也明確指定對側保持。 |
| 取消與鎖定 | 上游求解器及 Adapter | 當前有效控制來源的最新週期求解失敗、越界、碰撞、缺半邊或回執逾時，立即取消雙側並鎖定 HOLD。上游失敗要明確要求停止，Adapter 自己拒絕時直接本地中止。舊包不得撤銷較新的有效目標。 |
| Watchdog 逾時監督 | Adapter 本地、另有上游監測 | 每個物理步檢查有效期限，主迴圈另用主機單調時間監測中斷與停鐘。只有成功套用的有效新週期可續期。掛起後須先檢查超時才准繼續。 |
| 解除條件 | HOLD 服務與兩個來源 | 清掉待執行、配對緩衝、上一拍輸入及積分歷史。人工明確解除，再等新狀態與新階段命令。禁止最後一筆速度自動重送。 |

**如何保留既有介面**　手動模式仍用原有兩條 Topic。速度實驗可先用獨立的雙臂訊息，內含兩個原格式 JointTrajectory 和共用的階段、序號、時間資料，由同一 Adapter 呼叫共用的檢查與插值函式。這會多一條入口，但能避免兩條獨立 Topic 先後落地。若必須沿用外部兩個 Topic，就需在 Adapter 暫存兩側，配合帶識別資訊的提交協定和逾時，沒有配對前不能執行。兩者擇一，避免平行寫入。標準 ROS 2 JointTrajectory 沒有專用序號欄位，不挪用 `frame_id` 或污染時間戳。

現有 Adapter 不提供 Action 取消，不能對它直接送 `cancel_goal`。可優先重用 [set_hold](openarm_ros2_ws/src/openarm_custom_ik/isaac_ros_adapter.py#L133) 的雙臂清除邏輯。若日後換成標準控制器，需重新驗證其 [ROS 2 Humble 軌跡控制器的 Topic 和 Action 語意](https://control.ros.org/humble/doc/ros2_controllers/joint_trajectory_controller/doc/userdoc.html)。

**逾時選值**　以模擬時間排程，主機單調時間檢查程序是否持續運作，依據 [ROS 2 時鐘設計](https://design.ros2.org/articles/clock_and_time.html)。依本次實時倍率，平均每 100 ms 模擬時間需約 157 ms 主機時間，不能直接用 100 ms 主機時間判定失聯。先量速度模式最差到達間隔及停止距離，再依剩餘間距、相對最大速度與停止延遲反推可容許期限。若正常抖動已超過安全預算，應降速或停止實驗。暫停、HOLD、時鐘跳變都要使舊命令失效。整個 Kit 程序凍結時，程序內監測器也無法執行。

**進入速度實驗的必要驗收**　以模擬故障注入分別測當前命令被拒、舊戳、重複、延遲、單側缺失、停發、時鐘重設、暫停恢復、來源衝突與 HOLD。每個案例左右各至少 10 次。要求舊指令覆寫、單側誤提交、停止後續跑次數均為 0。記錄從檢出失效到下個物理步取消，以及實際靜止時間和停止位移。若有任何一次不符，停止後續連續測試。

## 5. Phase 1　獨立 DLS 速度模式規劃

以下為提案，尚未寫入執行路徑。DLS 是阻尼最小平方法，將指定掌心的六維速度（Twist）轉成七個關節的速度，再用短程位置段交給現有模擬驅動。手動 XYZ 的求解器本身已用 DLS 求位置，仍保留原來的使用方式。

### 5.1 架構、輸入及起點

1. 預設 `manual`。`dls_test` 為獨立、啟動時擇一的模擬模式。切換前先 HOLD、清空命令、確認只有一個有效發送端，回授新鮮且模型一致才可明確解除。保留原 RViz 模型、TF、回授與面板，速度模式禁用手動運動出口並明示模式。停用 DLS 後仍可照原方式用 XYZ、姿態及兩側箭頭。
2. 建議在 `/openarm_demo/dls/{left,right}/twist` 以 TwistStamped 輸入掌心在 `world` 下的 `[vx,vy,vz,ωx,ωy,ωz]`，單位 m/s 和 rad/s。上游若透過兩條 Topic 發出同步任務，需額外成對識別或改用同一份雙臂輸入。拒絕錯框架、無效值、無有效期或不完整的雙臂輸入。單側模式顯式指定另一側保持，不把失聯視為零速度。
3. 每 0.100 模擬秒從最新同一份 14 軸回授按名稱取 q、q̇。正常為 24 個物理步、6 個回授間隔，每次用時間戳檢查，錯過週期禁止補發積壓命令。使用 [ArmFrame.fk](openarm_ros2_ws/src/openarm_custom_ik/model.py#L54) 及已通過獨立 URDF 有限差分的[世界座標 Jacobian](openarm_ros2_ws/phase01/jacobian_check.py#L47)。角速度是掌心的旋轉軸速度，不直接差分歐拉角。

```text
S = diag(1, −1, 1)                         D = diag(−1, −1, −1, +1, −1, −1, −1)
J_left(q) = blockdiag(S, −S) J_right(Dq) D
W = diag(1, 1, 1, 0.20, 0.20, 0.20)       Jw = W J
(Jw Jwᵀ + λ²I) y = W ξ                    q̇_raw = Jwᵀ y
q_goal = q_measured + q̇_safe T             T ∈ {0.100, 0.120} 模擬秒
```

左臂角速度鏡射要用 `−S`。兩基座位置常數差保留於 FK，微分後消失。W 用 0.20 m 作為平移與轉動的試驗尺度，與前次離線分析一致。先解線性方程，記錄 `Jq̇_safe−ξ` 殘差。前次與 URDF 的混合速度有限差分最大分量差，右側 5.581×10⁻⁷ m/s、2.791×10⁻⁶ rad/s，左側 6.568×10⁻⁷ m/s、3.233×10⁻⁶ rad/s。[前次驗證](Phase0_1_離線驗證.md)

| 準備姿態 | 左右加權 Jacobian | 用途 |
|---|---|---|
| 完全下垂 | 秩 5，最小奇異值約 3.26×10⁻¹⁹ | 只作奇異點保護測試。 |
| 各升高 10 mm | J4 約 23.35°，秩 6，最小奇異值 0.03572，條件數 17.39 | 首選微彎起點。離線雙臂路徑檢查通過。右目標 (0.2,−152.348,224.4)，左 (0.2,151.35,223.4) mm。 |
| 各升高 30 mm | J4 約 40.62°，秩 6，最小奇異值 0.06026，條件數 10.03 | 對照姿態。以本輪左右分別到位的實際回授計算，另作離線雙臂路徑檢查。 |

以上姿態只證明局部矩陣條件。10 mm 起點須先用手動模式到位再以實際 q 複核秩、限位與間距。[離線準備姿態](openarm_ros2_ws/evidence/phase0_20261221/ready_check.txt) · [實測快照](openarm_ros2_ws/evidence/phase0_20261221/bag_diagnostics.txt)

### 5.2 限制與執行順序

- 查最小奇異值與條件數。在準備姿態周圍先離線掃描 λ 與殘差，再讓 λ 在接近奇異點時平順增加。六維秩不足、誤差不可接受或運算非有限值時停止，不強行放大關節速度。另驗純平移且角速度為零時能否維持姿態。
- 沿用 [model.py:248–266](openarm_ros2_ws/src/openarm_custom_ik/model.py#L248) 的官方 URDF 與舊鏈位置限位交集。每關節將 `(q_min + margin − q)/T` 至 `(q_max − margin − q)/T` 與速度、加速度區間取交集。margin 須包含延遲、追蹤誤差及停止行程。優先整體等比例降速保留方向，無可行解即 HOLD。
- 兩側 URDF 的速度欄均為 [16.755,16.755,5.4454,5.4454,20.944,20.944,20.944] rad/s。這是模型欄位。初測可在模擬額外限制每軸 0.2 rad/s，取各項上限的較小值。起始加速度及位置裕量先離線驗算，再由低速短脈衝量測修訂。不得據此設定實機上限。
- 兩臂從當前 q 分別預測 `q_goal`，共用既有碰撞檢查。執行端用最新實際角度複查隱含速度 `(q_goal−q_now)/T`、限位和雙臂路徑。只送 7 個名稱、7 個位置與段長，速度、加速度和力欄留空，避免 [Adapter 拒收](openarm_ros2_ws/src/openarm_custom_ik/isaac_ros_adapter.py#L44)。禁止積累上一輪未完成的位移。
- 獨立記錄原始速度、降速後速度、實際速度、飽和原因、控制器運算時間及應答。未通過第 4 節故障測試前，限制為離線及經授權的隔離測例。

### 5.3 實際追蹤與 0.10 / 0.12 秒 A/B 測試

現有 [手動 IK](openarm_ros2_ws/src/openarm_custom_ik/ik_node.py#L214) 用 `max(0.12, max|Δq|/1.2)`。120 ms 段在理想 100 ms 時已走完參考位移的 83.33%，不能據此判定實際速度較差。Adapter 可接收正時間 100 ms 段。**本輪未做 10 Hz 的兩種段長動態比較，沒有選定勝者。**

| 步驟 | 試驗設計 | 建議驗收，待確認 |
|---|---|---|
| 1. 保護與回歸 | 先離線重跑左右有限差分、限位、逆序及中斷，再以隔離模擬驗證停止和手動模式回切 | 第 4 節故障驗收全通過，既有 test-isaac、test-hold 通過，手動 CLI 例外有重現分析或可靠接收確認。 |
| 2. 單軸短脈衝 | 微彎起點，每側 ±X、±Y、±Z 及繞 world ±X、±Y、±Z，共 24 種方向。一次一臂，初始 0.005 m/s 或 0.02 rad/s，另一側保持。 | 非零指令方向正確，另一臂峰值偏移 < 0.001 rad。無越界、非有限值、碰撞或非預期續跑。 |
| 3. 實際 10 Hz A/B | 每種方向、每段長至少 5 次，共至少 240 次。微彎起點復位，固定相同負載、增益、速度、2 秒輸入、停止觀察與錄製配置，交錯 A/B 順序。 | 以模擬時間量實際**接受**頻率，目標 9.8–10.2 Hz。記錄相鄰接受間隔 P95、漏拍、降速、拒絕率與主機頻率。漏拍或保護觸發要列為異常，保留該試次。 |
| 4. 速度與精度 | 主比較令位移為 `q̇_safe T`，兩組有相同名義斜率。可再固定 `Δq=q̇_safe×0.10` 只改插值段長，單列為診斷實驗。 | 提議穩態主軸速度均方根誤差 ≤ 命令幅度 15%，同單位其他軸的合成均方根值 ≤ 10%。另列異單位的旋轉或平移漂移。 |
| 5. 選擇及雙臂驗收 | 兩種段長分別比較誤差、相位延遲、抖動、超越量與停止位移。通過安全條件後才做非相向、互不干涉的雙臂測試。 | 先排除安全不合格者，再看兩側最差誤差及重複性。若都失敗就調查週期與插值，不能以離線比例直接採用其中一組。 |

用同戳 `J(q)q̇` 估測六維速度，再對獨立 PhysX 掌心位置與姿態用中心差分交叉檢查。角速度取 `rotvec(R_next R_prevᵀ)/Δt`，Δt 用前後兩筆實際模擬戳差。對齊套用時刻及原始要求時刻各報一份。穩態可預先定義為輸入後 0.5–1.8 秒，另報全段、起停與未達穩態的數據。保留原始輸入、受限參考、實測、誤差與各試次分布，避免只對已降速參考算誤差。

## 6. 傳統 APF 與 iAPF 的共用實驗架構，僅規劃

共用一路資料流，從同一筆雙臂 q、q̇ 取得 world 座標的 FK、Jacobian 和連桿距離，接著由選定的演算法產生速度，最後經相同 DLS、限制、碰撞保護、Adapter 與 PhysX。APF 與 iAPF 不各自擁有軌跡發布器。

| 模組 | 功能 | 公平性與驗證 |
|---|---|---|
| Minimum Distance Calculation | 計算兩臂所有指定連桿對的最短距離、最近點與連桿名稱，RViz 標示結果。 | 兩法共用同一幾何、座標系和距離定義。論文的線段距離與實際凸包間隙分欄記錄，保留獨立碰撞攔截。 |
| Attractive Force | 從掌心到任務目標計算吸引力 A。 | 同一目標、速度尺度、增益調整預算與飽和規則。 |
| Repulsive Force | 依距離、方向與作用半徑算排斥力 R。 | 固定並記錄距離與方向取自何處、符號、零距離處置和限幅。分清論文、作者實作及額外保護。 |
| Home Attraction Force | 算回到參考姿態或位置的吸引力 H。 | 初始姿勢、回位點和啟用條件寫入設定，可單獨關閉。 |
| Damping Force | 依選定速度來源計算阻尼 D。 | 實測速度和前一筆命令分開記錄，依重現版本選用，避免混用。 |
| Priority State Machine | 在固定目標場景管理優先側、等待、過渡點、Pick-lock、Place-lock 及力的啟用。 | 每次切換保存觸發原因。任何鎖定都不得關閉獨立碰撞監測、限位與 HOLD。 |
| APF/iAPF Mode Switching | 以鎖定的實驗參數選傳統 APF、iAPF、消融與額外保護版本。 | 基線可先定義為 A+R，另列 A+R+H、A+R+H+D 及完整狀態機。若兩法的 R 不同，另做只改 R 的對照。 |
| Experiment Data Logger | 逐筆保存輸入、命令識別、時間戳、q、q̇、掌心位姿、距離、各力及合力、線角速度、誤差、優先權與狀態。 | 另記碰撞、近失、拒絕、HOLD、任務時間、路徑長、運算耗時、實時倍率、失敗原因及版本。 |

固定模型、起點、目標、任務成功條件、物理步長、10 Hz 排程、姿態控制、DLS、命令期限和安全保護。配對重複相同任務與隨機種子，隨機化方法先後。先按全部試次報成功率、最小間距、碰撞率與保護介入率，再報時間、誤差、平滑度及運算成本的分布。被保護層攔下的試次應保留並標示，避免誤算為演算法自行避障成功。

原論文重現、作者程式行為與補強實驗使用不同版本標籤。若重現的力模型有數值風險，保留未修改的計算記錄，由共同的外層保護拒絕危險輸出。詳細差異沿用[論文對照分析](iAPF_雙臂即時避障分析報告.md)。

## 7. 本次檔案及驗證邊界

`W` 代表 `openarm_ros2_ws`，`K` 代表 `W/src/openarm_custom_ik`。本次只新增測試、證據與這份報告。未安裝套件、未更改核心控制程式、未改作者原始碼，也未提交或推送 Git。

| 新增位置 | 內容 |
|---|---|
| [Phase0_動態驗證與Phase1規劃.md](Phase0_動態驗證與Phase1規劃.md) | 本次結果及待確認方案。 |
| [W/phase01/phase0_live.py](openarm_ros2_ws/phase01/phase0_live.py) | 有限次 XYZ、替換、拒絕與 HOLD 測試。發送前檢查模擬來源、端點與回授。須在已確認的模擬中單獨執行。 |
| [W/phase01/phase0_bag_check.py](openarm_ros2_ws/phase01/phase0_bag_check.py) | 唯讀分析已關閉的 SQLite rosbag，計算回授頻率、TF、關節及掌心誤差，不回放指令。 |
| [W/evidence/phase0_20261221/](openarm_ros2_ws/evidence/phase0_20261221/) | `graph`、`nodes`、`joints`、`launch_excerpt`、`shutdown`，運動與面板結果、兩輪延遲及彙總、同步數據、事件、起點檢查、CLI 紀錄與八張截圖。 |
| `W/log/phase0_20261221/` | 本機忽略的啟動日誌、原圖備份、首份未完整錄製 `gui_bag` 和第二份完整錄製 `gui_repeat`。測試暫時更新的兩張既有 HOLD 圖已還原。原始錄製留在本機。 |

**資料品質**　第一次錄製在約 52.63 模擬秒時因 SQLite 回報資料庫鎖定而中止。當時我曾在錄製期間查詢資料庫，可能與鎖定有關，未確認因果。這份錄製未納入頻率、同步及事件統計。另開第二份、重跑量測、正常停止錄製後才讀取，完整性檢查通過。兩輪量測程序各自直接用 ROS 回呼計時，均完整結束，延遲及 HOLD 彙總採兩輪資料。

在相同工作樹可只重算第二份錄製的同步統計，不會啟動節點或模擬。

```bash
cd ~/OpenArm/openarm_ros2_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
OPENBLAS_NUM_THREADS=1 /usr/bin/python3 -B phase01/phase0_bag_check.py \
  log/phase0_20261221/gui_repeat/gui_repeat_0.db3
```

### 後續若獲准修改，影響與回復方式

| 建議改動，尚未執行 | 理由與影響 | 回復方式 |
|---|---|---|
| `K/isaac_ros_adapter.py` | 速度模式增加成對驗證、順序、期限、回執和失效時的 HOLD。這是實際套用命令的位置。 | 先保留含既有未提交修改的逐檔快照。停模擬後僅反向套用新補丁，重建受影響套件並重跑手動回歸。 |
| `K/launch/isaac.launch.py`、套件註冊檔 | 增加互斥模式。讓 DLS 模式沒有手動軌跡發布者，預設仍為手動。 | 切回手動啟動。若要移除功能，依快照還原新增的啟動選項及註冊。 |
| 新增獨立 `dls_math.py`、`dls_node.py`、測試與必要訊息型別 | 把六維速度求解與現有位置 IK 隔離。沿用現有 FK 與 Jacobian，無須重寫 `ik_node.py` 的手動求解。 | 停用新模式，移除本階段新增檔及其註冊，核對手動模式拓樸與停止測試。 |
| `K/pose_cli.py`，另案 | 若錄製時單發遺失可重現，再考慮指定接收端及明確回執。可能影響 CLI 等待與錯誤回傳。 | 獨立變更與測試，必要時只還原該項。 |

**結論**　可在確認後先做 Phase 1 的離線 DLS 和模擬保護測試。現有架構尚未通過連續速度控制、雙臂即時避障或實機移植的條件。本輪工作在 Phase 0 停止，等待確認。
