# Phase 1 雙臂速度控制驗收

本頁記錄原廠 V2 含固定夾爪的基準。改用實驗室模型後的數據另見 [模型與距離報告](Phase1.5與Phase2_模型與距離驗證.md)。以下路徑以 `openarm_ros2_ws/` 為準。只在 Isaac Sim 6.0.1、Humble、localhost、Domain 72 測試，重力為零。HOLD 只在這個模擬控制鏈中驗證。

## 驗收結果

|項目|結果|證據|
|---|---|---|
|離線|每側 257 姿態、66 組三種步距有限差分，48 種 DLS 脈衝。280 個故障注入通過，另覆測修正後碰撞與過大跟隨差|[模型](openarm_ros2_ws/evidence/phase1/model.json)、[故障](openarm_ros2_ws/evidence/phase1/offline.json)|
|實際模擬故障|左右各測無效輸入、缺半邊、斷流、HOLD，包含舊封包及重複封包，8/8 重新開啟新工作階段|[中斷](openarm_ros2_ws/evidence/phase1/safety.json)|
|手動回歸|XYZ、RPY、左右互動標記、同動、機身及雙臂相撞拒絕、解鎖不續跑、延遲舊軌跡攔截通過|[手動](openarm_ros2_ws/evidence/phase1/manual.txt)、[停止](openarm_ros2_ws/evidence/phase1/manual_hold.txt)|
|RViz 與 PhysX|193 筆運動中同時間戳，318 筆總匹配。最大差 0.000238 mm、0.00004761°。左右單動及同動各移約 2.918 mm。HOLD 漂移 0 rad|[GUI](openarm_ros2_ws/evidence/phase1/gui.json)|
|USD|14 軸、角度上下限及 TCP 偏移核對。舊工具含兩指每側約 0.768019 kg|[USD](openarm_ros2_ws/evidence/phase1/usd_audit.json)|

每側六軸正負向，100 與 120 ms 交錯、各重複五次，共 240 組。X、Y 速度 5 mm/s，Z 速度 2.5 mm/s，角速度 0.02 rad/s。每組 2 模擬秒，測量區間 0.5–1.8 秒。以 J(q)q̇ 的主軸速度計算相對均方根誤差，另用 PhysX TCP 位姿的中央差分交叉檢查。

|指標|100 ms|120 ms|
|---|---:|---:|
|通過|120/120|120/120|
|主軸相對 RMSE 中位／最大|11.035% / 14.469%|9.578% / 12.608%|
|TCP 差分相對 RMSE 中位|5.36%|3.33%|
|模擬接受頻率中位|10 Hz|10 Hz|
|牆鐘指令率中位|8.07 Hz|8.18 Hz|
|回授戳至接受延遲 p95|8.33 ms|8.33 ms|

[逐組數據](openarm_ros2_ws/evidence/phase1/ab.csv) 與 [統計](openarm_ros2_ws/evidence/phase1/ab.json) 使用 240 Hz 物理、每 4 步發布一筆雙臂實測狀態。原始 NPZ 含時間、關節角、速度、PhysX 位姿、期望 Twist、接受戳、求解耗時等。兩組實測支持優先測試 120 ms，預設保留 100 ms。不能從模擬時間推論主機或實機的即時能力。

## 控制與限制

- `./rviz_ik.sh isaac` 沿用手動模式。`./rviz_ik.sh dls` 以獨立節點取代兩個手動發令者。每次只能開一組。DLS 以 J4 約 23.35° 啟動。
- 名稱前綴為 `/openarm_demo`。一個來源依同一幀回授的時間戳成對發送 `dls/{right,left}/twist`，型別 TwistStamped，world 座標，m/s 與 rad/s。沒有運動的手也要送零。由 `dls_controller` 解算並發布單筆十四軸 JointTrajectory 給 `isaac_openarm_adapter`，每次解除停止均產生新的 `dls/s<識別碼>/joint_trajectory`。觀察 `dls/ack` 與 `dls/trace`，使用 `set_hold`、`hold_state` 及靜止時的 `dls/use_120ms`。只有 headless benchmark 提供回中測試服務。
- `dls_math.py` 以 0.2 m 特徵長度加權，解阻尼最小平方法。鏡射 S 作用在線速度，角速度用 −S，再乘關節方向符號。最小奇異值 <0.005 或條件數 >120 拒絕。速度上限 0.20 rad/s，加速度參考限幅 2 rad/s²，關節邊界保留 0.035 rad。
- `dls_guard.py` 用回授戳對應的物理步序號去重，拒收過時資料且不續看門狗。有效期 75 ms，斷流門檻為模擬 160 ms 或牆鐘 600 ms。新鮮但不合法的控制組、掉半邊、碰撞或跟隨異常會取消雙臂計畫並鎖定。失效時必須顯式解除，再發送新命令。模擬卡住期間軟體無法保證牆鐘響應時間。
- 早期試跑的主軸相對 RMSE 約 40%，保留在 `evidence/phase1/pilot*`。連續同向更新時，保留量測位置與當前驅動參考的小段差，最多為單步的 45%。差距超過 0.010 rad 即攔截。重新檢查量測與驅動兩個起點到修正目標的路徑。已確認舊封包無法蓋掉新版 DLS 指令。
- 手動 IK 保持原有拒絕邏輯。普通目標求解失敗時，正在執行的手動軌跡可能繼續。需要停止時用 HOLD。DLS 的成對失效策略只套用到獨立速度模式。

實作位於 `src/openarm_custom_ik/{dls_math,dls_guard,dls_node,isaac_live,isaac_ros_adapter}.py`、`launch/isaac.launch.py`、CMake 與根目錄啟動器。驗證程式在 `phase1/`。原始 Xacro、handoff 求解器與硬體啟動檔未改。
