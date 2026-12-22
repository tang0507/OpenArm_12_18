# OpenArm Phase 0 與 Phase 1 第一部分　離線驗證

**2026-12-20　｜　只執行了離線測試　｜　Isaac Sim、RViz 與 ROS 2 動態測試待授權**

**結論**　左右掌心的世界座標 Jacobian 通過有限差分。現有 Adapter 接受新位置軌跡後會覆蓋同臂舊計畫。若新軌跡被拒，舊計畫會繼續。HOLD 會清除雙臂計畫。建議保留手動 IK 的 0.12 秒下限，方案 B 的實驗模式另外驗證 0.10 秒短段。

[完整離線數據](openarm_ros2_ws/evidence/phase01_offline.json) · [離線重測](#offline) · [待確認的動態測試步驟](#live) · [方案 B 介面](#contract) · [原分析報告](iAPF_雙臂即時避障分析報告.md)

| 本次項目 | 判定 | 證據範圍 |
|---|---|---|
| Phase 0　雙臂閉迴路 | **部分完成** | 本次檢查回授封裝、名稱重排、IK 及轉接器。以歷史資料核對拓樸。尚未重開視窗或量測動態行為。 |
| Phase 1　左右臂 Jacobian | **離線通過** | 同鏈 FK 與獨立 URDF 鏈兩種比較均通過。左臂映射僅在測試檔，現有控制程式不變。 |
| 0.12 秒與 10 Hz | **可提前取代，無法逐段走完** | 100 ms 更新時，120 ms 插值只走完 83.33%。這是命令參考值，實際追蹤量待測。 |
| 新命令有效／被拒 | **已確認函式行為** | 有效時取代，拒絕時保留。一般運動期間較舊的時間戳也可能覆蓋新計畫，需補強。 |
| HOLD 中斷及解除 | **離線邏輯通過** | 鎖定量測角、清除計畫、要求 14 軸速度歸零、不重播。視窗按鍵、停止延遲、漂移仍待驗。 |
| DLS 轉換 | **僅規劃** | 不新增控制器、Topic 或運動命令。本次沒有實作 iAPF、虛擬力、狀態機或優先權。 |

以下 `W/` 是 `openarm_ros2_ws/`，`K/` 是 `W/src/openarm_custom_ik/`。檔案行號以本次工作樹為準，含先前尚未提交的 HOLD 相關變更。

## 1. Phase 0　已驗證與待驗證的範圍

### 現有控制鏈

```text
CLI 的 XYZ／姿態，或 RViz 平移箭頭
  → palm_ik、left_palm_ik
  → 各臂 JointTrajectory（七個位置、一個時間）
  → isaac_openarm_adapter 再查碰撞和插值
  → Isaac Sim 裡的雙臂
  → joint_states（14 軸 q 與 q̇） → IK 與 robot_state_publisher → TF → RViz
  → isaac_pose、left/isaac_pose（掌心世界位姿）供獨立比對
停止面板 → set_hold → Adapter → hold_state → 雙臂 IK 與面板
```

**本次離線回歸**　直接執行既有 [verify.py](openarm_ros2_ws/src/openarm_custom_ik/verify.py#L23)，退出碼 0。32 個不同網格檔、99 個碰撞形狀、14 組相鄰鉸鏈、兩個起始模式、可達與不可達 XYZ、姿態、機身與兩臂碰撞測例均通過。左右臂各 949 筆正運動學（FK）比對最大差均為 0.001593 mm、0.000143°，低於既有 0.01 mm 和 0.01° 限制。

**回授函式測試**　[check_feedback](openarm_ros2_ws/phase01/command_check.py#L33) 將人工指定的 14 軸角度、速度及 URDF 幾何算出的腕位姿交給 `Adapter.after_physics`、`ArmChannel.publish_pose` 和 `Demo.state`。所有輸入、輸出都在記憶體中。未初始化 ROS、建立節點或執行物理迴圈。

- 以歷史 PhysX 的 L1,R1,…,L7,R7 交錯順序輸入，各關節角與速度給不同值。回授保留原始名稱順序和角速度，兩個 IK 都依名稱取得正確左右關節角。重複戳會令 IK 的當前 q 無效。IK 目前未使用 q̇。
- 逐一檢查物理步編號 3、4、23、24、25。第 4、24 步產生同戳時鐘與關節回授，左右掌心點和姿態也同戳，第 24 步另有 HOLD 狀態。對應 240 Hz 設定下的 60 Hz 回授和 10 Hz HOLD，無法由此推定主機實收頻率。
- 掌心封裝與獨立 FK 的位置差右 1.8313 µm、左 1.8332 µm。旋轉差右 5.169×10⁻⁶ rad、左 5.179×10⁻⁶ rad，均低於 10⁻⁵ m 和 10⁻⁵ rad。這是人工輸入的單一快照。

**歷史動態證據**　[dual_topic_info.txt:1–87](openarm_ros2_ws/evidence/dual_topic_info.txt#L1) 顯示當時 `/openarm_demo/joint_states` 僅由 `isaac_openarm_adapter` 發布，訂閱者是兩個 IK 和模型發布器。各臂軌跡一發一收，`/clock` 來自 Adapter，`/tf`、`/tf_static` 來自模型發布器。[collision_motion.txt:7–59](openarm_ros2_ws/evidence/collision_motion.txt#L7) 有兩臂獨立與重疊動作、姿態、拖曳回授和拒絕紀錄。`W/log/hold_live.log:449–465` 有停止、解除和舊軌跡被丟棄的紀錄。這些是既有紀錄，本次未更新。

## 2. Phase 1　左右臂世界座標 Jacobian

**比較點**　右掌心 `a725_palm_reference`，左掌心 `left_palm_reference`。姿態與速度都用 `world` 表示。手腕與掌心之間的固定工具偏移已包含在 FK 中。六列順序為 [vx, vy, vz, ωx, ωy, ωz]，對應 m/s 與 rad/s。

### 2.1 如何避免左臂方向驗錯

右側直接使用 [check_kinematics.kinematics](OpenArm_Handoff/sim_reference/check_kinematics.py#L36) 的 6×7 幾何 Jacobian。左側依 [ArmFrame](openarm_ros2_ws/src/openarm_custom_ik/model.py#L24) 的映射，在測試程式內計算下式。

```text
S = diag(1, −1, 1)
D = diag(−1, −1, −1, +1, −1, −1, −1)
J_L(q_L) = blockdiag(S, −S) · J_R(D q_L) · D
```

位置為 `p_L=S p_R+b`，`b=(0,−0.001,−0.001) m` 是常數，微分後消失。旋轉為 `R_L=S R_R S`。角速度是旋轉軸向量，鏡射時需要 `−S`。若誤把角速度也乘 S，本次反例的角速度區塊最大元素誤差約 **2.0**，測試能辨別此錯誤。

驗證基準有兩條。第一條使用現有 `ArmFrame.fk`，第二條從實際 xacro 展開的左右 URDF，按每個關節自己的 origin、axis、固定變換與工具偏移，以 PyKDL 由 world 連乘至掌心。第二條不使用求解器的鏡射符號或位移公式。見 [jacobian_check.py:14–60](openarm_ros2_ws/phase01/jacobian_check.py#L14)。

### 2.2 有限差分、樣本及驗收

每臂 64 組在有效關節限制內隨機取樣的姿勢，另加現有固定姿態起點和 J4=0.001 rad 的近伸直姿勢，共 66 組。右、左隨機種子分別為 20261220、20261221。隨機 64 組各臂皆為六列滿秩。這批資料只作幾何檢查，未篩選可執行的碰撞路徑。

每個姿勢逐軸檢查 7 欄，另取一組各軸介於 ±0.3 rad/s 的混合關節速度，直接比較 `J q̇` 與掌心速度。步長試 10⁻⁴、10⁻⁵、10⁻⁶。逐軸時 h 為弧度，混合速度時 h 為秒。另對 q=0 做正向單邊差分，避免跨過 J4 下限。

```text
逐軸方向 u = eᵢ，混合方向 u = q̇
(p±, R±) = FK(q ± h u)
v_FD = (p+ − p−) / (2h)
ω_FD = rotvec(R+ R−ᵀ) / (2h)
```

`rotvec` 是相對旋轉的軸角向量。此矩陣乘法順序給出 world 角速度，避免將 Euler 角的變化率誤當作角速度。判定採每一分量的最大絕對差。同鏈門檻 10⁻⁷，獨立 URDF 門檻 10⁻⁵。混合速度對獨立 URDF 的線、角速度方向餘弦須大於 0.99999。

### 2.3 測試數據

下表以 h=10⁻⁵ 為主，數值依序為線性與角向的最大分量誤差。J 兩區塊的單位為 m/rad 與 rad/rad，混合速度的單位為 m/s 與 rad/s。三個步長的數據、各欄最大值、均方根與原始範例向量都在 JSON。

| 比較項目 | 右臂 | 左臂 |
|---|---|---|
| 同鏈 FK 與 J | 2.127×10⁻¹¹、2.192×10⁻¹¹ | 1.972×10⁻¹¹、1.960×10⁻¹¹ |
| 獨立 URDF 與 J | 1.777×10⁻⁶、6.895×10⁻⁶ | 1.777×10⁻⁶、6.266×10⁻⁶ |
| 同鏈 FK 與 J q̇ | 1.975×10⁻¹¹、4.113×10⁻¹¹ | 1.939×10⁻¹¹、3.432×10⁻¹¹ |
| **獨立 URDF 與 J q̇** | **5.581×10⁻⁷、2.791×10⁻⁶** | **6.568×10⁻⁷、3.233×10⁻⁶** |
| 線／角速度最小方向餘弦 | 0.999999999980、0.999999999956 | 0.999999999989、0.999999999972 |
| q=0，單邊差分 h=10⁻⁶ 與 J | 2.019×10⁻⁶、3.673×10⁻⁶ | 1.535×10⁻⁶、3.673×10⁻⁶ |

**具體左臂例子**　JSON 的 `jacobian.left.mixed_example` 包含下列同一組 q、q̇ 的完整輸入。以世界座標值比較。

| 物理量 | J q̇ 預測 | 獨立 URDF 有限差分 |
|---|---|---|
| v，m/s | (−0.07846872, +0.15647485, −0.06900882) | (−0.07846871, +0.15647509, −0.06900825) |
| ω，rad/s | (−0.32773086, +0.24850522, +0.50595916) | (−0.32773101, +0.24850365, +0.50595964) |

**下垂時的方向與奇異性**　只取 J1 正單位關節速度，右側約 vx=+0.4836 m/s、ωy=−1 rad/s，左側約 vx=−0.4836 m/s、ωy=+1 rad/s。這是導數示例，沒有發送指令。兩側 q=0 的 6×7 Jacobian 秩均為 **5**，將角速度列乘 0.20 後最小奇異值約 3.26×10⁻¹⁹。下垂時無法獨立追蹤全部六個速度分量。後續先測微彎姿勢，另將下垂列為不可行方向與殘差測試。

三組步長下，獨立 URDF 與 J 的角向最大差都在約 7×10⁻⁶ 以內。同鏈差異小得多。舊鏈使用 1.5708 rad 等近似角度，見 `OpenArm_Handoff/sim_reference/sim_chain_only.urdf:14,67`。誤差量級與這類近似相符，本次未改標定參數。

## 3. 軌跡與停止的函式級驗證

[command_check.py:92–228](openarm_ros2_ws/phase01/command_check.py#L92) 直接呼叫現有 `Demo.move`、`ArmChannel.command/update` 和 `Adapter.set_hold`。IK 與凸包碰撞檢查走既有實作。外部發布、物理引擎的讀寫用記憶體物件截取，時間與關節快照由測試指定。沒有建立運行中的模擬，也沒有將輸出自行回灌為實測。

### 3.1 10 Hz 和最短軌跡

[K/ik_node.py:214–236](openarm_ros2_ws/src/openarm_custom_ik/ik_node.py#L214) 把單段時長設為 `max(0.12,max(abs(Δq))/1.2)`。雙側從下垂點求解上移 1 mm 的訊息均為 **0.120000 s**，上移 60 mm 均為 **0.840432 s**。0.12 秒是手動 IK 的下限。Adapter 只檢查時長為正，並未強制 0.12 秒。

給兩側轉接器各自一筆從 0 到 +0.012 rad 的 J1 參考，其餘軸不變。直接在開始後 100 ms 查詢插值。

| 單段時間 | 100 ms 時的 J1 參考 | 與 10 Hz 的關係 |
|---|---|---|
| 0.120 s | 0.010 rad，83.333% | 尚差 0.002 rad，剩 20 ms。240 Hz 下需到第 29 步才跨過段尾。 |
| 0.100 s | 0.012 rad，100% | 理想對齊 24 個物理步、6 個回授間隔。 |

**驗收結果**　兩臂分別通過以上插值數值檢查，允許絕對差 10⁻¹² rad。既有命令可每 100 ms 提前取代，但無法每次先走完 120 ms 軌跡。83.33% 只描述等時到達的插值比例。真實採樣、訊息延遲和物理追蹤仍會影響結果。

### 3.2 替換、拒絕與時間戳

| 隔離案例 | 兩側結果與驗收 |
|---|---|
| 有效新命令 | 舊 J1 參考已到 +0.010 rad，指定當下量測為 +0.008 rad。新目標 −0.004 rad，120 ms 軌跡的中點為 +0.002 rad。符合從最新量測重建插值，對側計畫保留。 |
| IK 端拒絕 | 先保留可行目標，再要求右 (0,0,300) mm 或左 (0,0,299) mm。兩側均回報 `ee_link1 / body_link0`，新增發布數 0，舊 IK 計畫未移除。 |
| Adapter 端拒絕 | 同一臂有一筆 0→0.12 rad、0.4 s 計畫。依序測非空速度欄、J1=5 rad 越界、途中碰撞機身。每次都拒收並保留舊計畫。J1 參考從 t=100 ms 的 0.030 rad 繼續至 t=200 ms 的 0.060 rad。 |
| 較舊時間戳晚到 | 指定目前時間 1.20 s，先收戳 1.19 s 的 0.04 rad 目標，再收戳 1.05 s 的 0.02 rad 目標。兩側都改為後抵達的 0.02 rad。**目前不保證採用最新時間戳**。這是風險觀察，未修正。 |

依據為 [Adapter 的檢查與插值](openarm_ros2_ws/src/openarm_custom_ik/isaac_ros_adapter.py#L35) 與 [IK 的碰撞拒絕處理](openarm_ros2_ws/src/openarm_custom_ik/ik_node.py#L215)。`command` 的時間戳檢查只攔截早於或等於解除時間、以及未來的命令。即使 `Demo.state` 會攔截重複或逆序的關節回授，軌跡命令仍是另一條通道。

### 3.3 HOLD

[原停止服務](openarm_ros2_ws/src/openarm_custom_ik/isaac_ros_adapter.py#L133) 在兩臂皆有未完成計畫時接受 HOLD。指定快照的左 J1=−0.018 rad、右 J1=+0.022 rad，其餘為 0。

- 取消 2 份計畫，保持目標逐軸等於快照，發出一次 14 軸速度歸零要求。HOLD 期間的兩筆命令均未接收。
- 解除戳為 1.25 s。兩臂共 4 筆戳為 1.00 s 或 1.25 s 的軌跡均未重啟計畫。保持目標不變，戳為 1.50 s 的兩筆新命令均可接受。
- **尚無法宣稱動態停止驗收通過**。上述只查函式行為。視窗按鍵、服務到達時間、停止前多走的行程、實際漂移和解除後的動作，需依第 6 節實測。現有 HOLD 僅供模擬，不能據此評定實機急停效果。

<a id="contract"></a>

## 4. 方案 B　DLS 到短程位置的介面提案

**只規劃，沒有加入執行路徑。** DLS 即阻尼最小平方法。保留原本的手動 IK、RViz、Topic、停止面板和轉接器。未來的速度實驗模式須獨占雙臂軌跡出口。

| 邊界 | 輸入或輸出約定 |
|---|---|
| 同步快照 | 同一筆 14 軸 `joint_states` 的模擬戳、名稱、q、q̇，兩臂依名稱分別重排，保留接收端單調時間。另檢查 HOLD、回授來源、有效期限與指令序號。 |
| 速度意圖 | 每側指定 `world`、掌心名稱、執行期限和三維 v 或六維 [v,ω]。單位 m/s、rad/s。三維任務只用 J 上三列，六維中的 ω=0 會額外要求保持姿態。 |
| 局部 DLS | 取已驗證的 J。令 `Jw=WJ`，解 `q̇*=Jwᵀ(Jw Jwᵀ+λ²I)⁻¹ Wξ`。記錄最小奇異值、λ 和實際殘差 `Jq̇−ξ`。平移與旋轉權重、阻尼與殘差上限須另驗，避免直接沿用位置 IK 的參數。 |
| 短位置段 | 先處理位置、速度和加速度限制，再取 `q_ref=q_meas+q̇_safe T_h`。首輪擬測 `T_h=0.10` 模擬秒，與插值時長一致。逾期就丟棄，禁止累積上一輪未完成的位移。 |
| 輸出 | 每側沿用 `/openarm_demo/{right,left}_joint_trajectory_controller/joint_trajectory`，7 個名稱、單點 7 個位置 rad，`time_from_start=T_h`，速度／加速度／力欄空白，header 使用回授戳。 |
| 接受與中止 | 雙臂共同預檢，追蹤上次接受的戳、拒絕及執行結果。任一側失效、拒絕、失聯或時鐘倒退，應取消兩側舊目標並保持。解除後只處理全新命令。 |

目前兩個 Topic 會各自處理，沒有成對提交、執行回執、命令最大年齡或一般命令單調戳保證。新模式需要先補驗這些條件。**不要以停止發送新命令代替取消舊計畫。**

<a id="offline"></a>

## 5. 新增檔案與離線重測

| 新檔 | 內容 |
|---|---|
| [W/phase01/check_offline.py](openarm_ros2_ws/phase01/check_offline.py) | 比對六個關鍵來源檔與安裝副本、建立暫存幾何、執行檢查、輸出 JSON。 |
| [W/phase01/jacobian_check.py](openarm_ros2_ws/phase01/jacobian_check.py) | URDF 獨立 FK、左右世界 Jacobian、有限差分、方向反例和秩。 |
| [W/phase01/command_check.py](openarm_ros2_ws/phase01/command_check.py) | 隔離回授、IK、插值、替換、拒絕、逆序與 HOLD 測試。 |
| [W/evidence/phase01_offline.json](openarm_ros2_ws/evidence/phase01_offline.json) | 可重算數據、取樣種子、輸入檔摘要與診斷結果。 |
| `Phase0_1_離線驗證.md` | 本報告。 |

既有控制程式、啟動檔、作者原碼與原報告均未修改。未安裝套件、未重新建置。下列是本次離線測試的重跑方式，第二個程式通過後會更新上述 JSON。

```bash
cd ~/OpenArm/openarm_ros2_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export OPENBLAS_NUM_THREADS=1
/usr/bin/python3 -B install/openarm_custom_ik/lib/openarm_custom_ik/verify.py
/usr/bin/python3 -B phase01/check_offline.py
```

<a id="live"></a>

## 6. 待確認後才會執行的動態測試

**以下指令本次均未執行。** 只開一組 Isaac Sim GUI、RViz、模擬用 ROS 2 節點與 HOLD 面板。只用本機 Domain 72，不啟動 mock、硬體、CAN、MoveIt 或舊鉗子場景。若已有其他控制來源或無法確認收令端，先停止測試，不發送目標。

### 6.1 開啟、查核及自動驗收

終端 A 啟動整組模擬，等待兩臂下垂、RViz 兩個掌心箭頭、面板就緒及 `PhysX ready`。若畫面全黑、回授暫停或出現碰撞模型錯誤，先處理原因。

```bash
cd ~/OpenArm
./rviz_ik.sh isaac
```

終端 B 先檢查拓樸，通過後逐項測試。執行自動測試期間暫停人工拖曳。

```bash
cd ~/OpenArm
./rviz_ik.sh graph
./rviz_ik.sh joints
```

**發命令前**　確認 `joint_states` 及 `/clock` 各自僅來自 `/openarm_demo/isaac_openarm_adapter`，TF 只來自 `robot_state_publisher`。兩條軌跡分別由 `palm_ik`、`left_palm_ik` 發布，唯一收令端為上述 Adapter，14 軸名稱和角度齊全。若有第二個收令端，禁止繼續。

```bash
./rviz_ik.sh test-isaac
./rviz_ik.sh test-hold
```

- 第一項會送模擬用 XYZ、姿態和箭頭事件，測左右輪流及重疊移動、不可達點、機身與相向目標拒絕。預期兩個視窗同步。測試最後應顯示 `Recovered after collision rejection` 並回到下垂。`test_motion.py:60–85` 的可達終點誤差要求 <0.02 mm，指定姿態差 <0.02°。
- 第二項須從雙臂下垂開始。它用離屏面板操作同一個停止服務，並在確認模擬收令端後刻意重送舊軌跡。預期中途停住、保持與解除後最大關節漂移 <10⁻⁴ rad、舊指令不續跑、全新目標可動。`test_hold.py:73–135` 會更新 `W/log/hold_ready.png`、`hold_active.png`，動態測試前會保留原圖。
- **這兩項執行時不要同開軌跡錄製或 echo。** `test_hold.py:76–81,114–121` 對訂閱端數量有斷言，額外錄製器會影響測試。手動 UI 再驗一次，停止鍵可點面板，空白鍵須讓該面板取得焦點，解除只能明確按「解除停止」。

### 6.2 獨立量測與同臂替換

完成自動測試後先重新核對拓樸。終端 C 將同一設定用於記錄，先確認本機只有剛才的模擬，再開始以下錄製。至少觀察 60 模擬秒。

```bash
cd ~/OpenArm/openarm_ros2_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=72 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
ros2 bag record -o "log/phase01_$(date +%Y%m%d_%H%M%S)" \
  /clock /tf /tf_static /openarm_demo/joint_states /openarm_demo/hold_state \
  /openarm_demo/{isaac_pose,left/isaac_pose,status,left/status} \
  /openarm_demo/{target_mm,left/target_mm,palm/feedback,left/palm/feedback} \
  /openarm_demo/{left,right}_joint_trajectory_controller/joint_trajectory
```

終端 B 逐項使用既有輸入。左右各測一輪，回到起點才換邊。測試期間只由目前操作中的一個輸入來源下令。

```bash
cd ~/OpenArm
./rviz_ik.sh right target 0.2 -152.348 274.4
./rviz_ik.sh right target 0.2 -152.348 214.4
./rviz_ik.sh left target 0.2 151.35 273.4
./rviz_ik.sh left target 0.2 151.35 213.4
```

| 要觀察的行為 | 驗收方式 |
|---|---|
| RViz 箭頭與取代 | 用 Interact 拖同臂 Z 箭頭上移，尚未抵達時改到較低目標。兩個視窗應改往新點。以資料確認第二筆在上一段結束前送達，未重疊的試次不算。 |
| 同臂拒絕 | 確認有足夠長的可行舊軌跡後，期間以 `./rviz_ik.sh right target 1900 -152.348 244.4` 或 `./rviz_ik.sh left target 1900 151.35 243.4` 送同側不可達目標。應看到拒絕且無新軌跡，再看舊段是否走完。若 CLI 啟動太慢，本次只列未驗證。 |
| HOLD | 兩臂運動時點停止，觀察兩側狀態轉 HOLD、關節回授仍在。解除後等候，舊目標不得恢復。分列按鍵至確認、確認至靜止和最大漂移。只由 bag 可量到狀態發布後的行為，按鍵時間需另外標記。 |
| 頻率與同步 | 用模擬戳檢查 1/60 s 回授間隔、同戳左右姿態、單調性及缺幀。主機接收時刻用於統計實收率與到達間隔。兩個時基不能直接相減來計算單向延遲。 |
| 結束與失聯 | 先以 Ctrl+C 結束錄製，再停止終端 A 的模擬 launch。確認沒有任何 mock 接手，`joint_states` 與時鐘不再更新。 |

**精確 10 Hz 短段追蹤仍待後續驗證。** 拖曳和逐筆 CLI 的間隔不能保證 100 ms。要測「每六個回授間隔一次」的穩定速度追蹤，需經確認後才加模擬時間排程的測試輸入。第一輪不直接向關節軌跡 Topic 增加第二個控制來源，也不更換原 IK。
