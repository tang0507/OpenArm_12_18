# 實驗室 OpenArm 的模型與距離驗證

**Phase 1.5 和 Phase 2 在本次模擬範圍內通過。** 距離節點接收 1,958 筆有效雙臂回授，實測每牆鐘秒 47.43 筆。最近時膠囊間隙為 50.20 mm，Bullet 凸包重算為 78.57 mm。兩者最近的連桿也不同。下一階段應先固定比較使用的幾何與距離定義。

直接查看 [五張圖表](openarm_ros2_ws/evidence/phase2/overview.pdf) · [RViz 靠近畫面](openarm_ros2_ws/evidence/phase2/approach.png) · [Isaac Sim 運動畫面](openarm_ros2_ws/evidence/phase2/isaac_moving.png) · [逐幀 CSV](openarm_ros2_ws/evidence/phase2/timeseries.csv) · [動態驗收值](openarm_ros2_ws/evidence/phase2/metrics.json)

從專案根目錄執行 `./rviz_ik.sh lab-distance` 可開啟手動 IK、Isaac Sim 及 RViz 距離顯示。等狀態為 READY 再操作。這個量測模組不會主動避障。啟動、回復和證據見第 1、6、9 節。

只在 Isaac Sim 測試。底層為 OpenArm 2.0 七軸雙臂，2.5 只是實驗室 CAD 檔名。以下路徑除啟動器、報告及 STEP 外皆以 `openarm_ros2_ws/` 為準。先讀 [Phase 1 基準](Phase1_DLS驗收.md) 與 [測試前訂定的驗收值](openarm_ros2_ws/phase15/acceptance.md)。

## 1　模型來源與回復

- 原始檔在 `~/Downloads/OpenArm_2.5_TOP.stp`。工作區起初沒有該檔，已保留下載區原件並複製至 [stp/OpenArm_2.5_TOP.stp](stp/OpenArm_2.5_TOP.stp)。兩檔 SHA-256 同為 `998d0cb7c1b9870bc0e69c5fce608802e7122b6fcb876b7a0b3576875c3c2d21`。
- `phase15/step_extract.cpp` 用 OCCT 讀 AP214 組裝樹、解析圓柱、體積與慣性矩。STEP 長度為 mm，OCCT 輸出 mm，網格和 URDF 統一 m。三角化線性偏差設定 0.10 mm，角度 0.22 rad。安裝時只需已產出的模型。本機重建可用 `OCCT_HEADERS=/tmp/oa-cad-dev/headers/usr/include/opencascade bash phase15/rebuild.sh`，該暫存目錄是與現有 7.5 函式庫匹配的開發標頭，未安裝系統套件。重建前載入 Humble 與既有 workspace。
- [實驗室 Xacro](openarm_ros2_ws/src/openarm_custom_ik/lab/openarm_lab.urdf.xacro) 由 `phase15/build.py` 展開官方 `src/openarm_description/urdf/openarm.urdf.xacro` 的 `v2/default_bimanual` 後產生。保留原 J1–J7 定義。環境用 [environment.xacro](openarm_ros2_ws/src/openarm_custom_ik/lab/environment.xacro)，零件網格在同層 `meshes/`，對應資料在 [geometry.json](openarm_ros2_ws/src/openarm_custom_ik/lab/geometry.json)。換桌板尺寸時須同步更新 visual 網格、固定變換與碰撞盒。
- [可搬移 URDF](openarm_ros2_ws/evidence/phase15/openarm_lab.urdf) 使用 package URI。Isaac 使用同一份展開結果換成本機絕對路徑。這次實測匯入檔為 `log/phase15/final_import/OpenArm.urdf` 和 `log/phase15/final_import/OpenArm/OpenArm.usda`。USD 是匯入資產，啟動時由 `isaac_live.scene` 加上自碰撞、相鄰排除、驅動、世界光源與物理參數。每次啟動會重新匯入，無需手動開舊 USD。
- `./rviz_ik.sh lab` 為手動，`./rviz_ik.sh lab-dls` 為速度模式。Ctrl+C 結束後，使用 `./rviz_ik.sh isaac` 或 `./rviz_ik.sh dls` 就會回到舊模型。兩套互斥。官方模型、handoff IK 與硬體 launch 都沒有被替換。

## 2　零件與座標

[裝配對照](openarm_ros2_ws/evidence/phase15/assembly.csv) 逐列記錄 432 個項目，包括 32 個組合節點、394 個有網格的零件實例和 6 個只有線的 COMPOUND。相同 ID 會在不同路徑重複使用。cad 欄為 STEP 全域 3×4 變換，link 欄為套用指定法蘭修正後的局部變換，平移均為 mm。桌板網格另減去包圍盒中心，該中心由固定關節補回。OCCT 原始輸出在 `log/phase15/cad/`。

|位置|主要 CAD 部件及處理|驗證界線|
|---|---|---|
|固定結構|pedestal_v1.0、chest_cover、J1_A/B、第一個 DM8009P|移除本 CAD 沒有的 ZED 與支架。固定體不參與手臂活動質量。|
|J1 之後|J1_C/D/E、兩片 J1-J2_cover、第二個 DM8009P|依裝配路徑分開底座和肩部螺絲。|
|J2 之後|J2_A/B/C、J2-J3_cover|保留 V2 旋轉定義。|
|J3 之後|DM4340P、J4_A/B、FL6803ZZ、DM4340、J3-J4_cover_v2.0|保留主結構、馬達和護蓋。|
|J4 之後|J4_C/D/E、J5 的 DM4310、J4-J5_cover_v1.0|省略舊 DAE 的 link4_03、link4_04 外側蓋。兩側均以 J4 局部位置分配緊固件。|
|J5 之後|J5_A、J6_A/B/C/D、DM4310、J7_D/E 等|平行連桿採原七軸的剛體近似，未增加封閉鏈自由度。|
|J6 之後|J7_A/B/C、軸承、J7 的 DM4310|保留腕部實體，即使 J6、J7 原點重合。|
|J7 之後|J8_A v2、J8_B v3|只留下法蘭和空座標系。移除原夾爪本體、兩指、腕部相機、開合軸及其碰撞與慣量。|
|環境|Optical table、2.5_base|兩件都固定於 world，用原 CAD 外觀和外包盒碰撞。舊臨時平台不再載入。|

世界原點取立柱底面中心。以 mm 表示，`world = (Zcad + 95, Xcad, Ycad − 8)`。右臂為 STEP 負 X 側，左臂為正 X 側。兩個 CAD 子組件的內部軸方向不同，已換成原 URDF 的共同基準。左右 mount 的 RPY 仍為零。STEP 圓柱能識別軸線，正方向、零角、關節限位與沿軸選點沿用 V2。未校準實機編碼器。

|座標系|原模型 mm|實驗室模型 mm|
|---|---|---|
|右 mount|(0, −31, 698)|(0, −30, 689)|
|左 mount|(0, 30, 697)|(0.155245, 31.534103, 688.835358)|
|左減右|(0, 61, −1)|(0.155245, 61.534103, −0.164642)|
|右 TCP 零位|(0.2, −152.35, 214.4)|(0.2, −151.35, 205.4)|
|左 TCP 零位|(0.2, 151.35, 213.4)|(0.355245, 152.884103, 205.235358)|
|光學桌中心|無|(122.5, 12.5, −108)，長寬高 1200 × 600 × 200|
|固定板中心|無|(−2.5, 12.5, −4)，長寬高 169 × 219 × 8|

[各關節軸線](openarm_ros2_ws/evidence/phase15/axes.json) 的世界座標如下。每格最後一項是正轉軸向。長度為 mm。

|關節|右臂|左臂|
|---|---|---|
|J1|(0, −92.5, 689) −Y|(0.155, 94.034, 688.835) +Y|
|J2|(0, −152.5, 689) −X|(0.155, 154.034, 688.835) −X|
|J3|(0, −152.5, 622.75) −Z|(0.155, 154.034, 622.585) −Z|
|J4|(0, −152.5, 469) −Y|(0.155, 154.034, 468.835) −Y|
|J5|(0, −152.5, 373.5) −Z|(0.155, 154.034, 373.335) −Z|
|J6|(0, −152.5, 253) +Y|(0.155, 154.034, 252.835) −Y|
|J7|(0, −152.5, 253) +X|(0.155, 154.034, 252.835) +X|

J6 的馬達軸比輸出軸高 75 mm。以 FL6700ZZ 軸承核對輸出軸後，十四軸的最大垂直偏距 0.0000152 mm，平行偏差小於 5×10⁻¹²°。此為兩個數位模型互比，無法代表加工與安裝精度。

## 3　J7、法蘭及 TCP

矩陣採列向量排版、右乘齊次欄向量，T_A_B 將 B 座標轉入 A。顯示值的平移用 mm，完整 SI 矩陣見 [model.json](openarm_ros2_ws/evidence/phase15/model.json)。法蘭以 B 件外側圓面中心定原點，+Z 指向外側。B 原始中心相對 J7 為右 (0, −24.7494, −42.8692)、左 (0, 24.7511, −42.8682) mm 附近。依確認，右側繞 J7 的 +X 轉 +30°、左側轉 −30°，A 與 B 共同轉動，輸出面朝下。保留 CAD 小量殘差。這是虛擬安裝方向，實際孔位能否完全對正仍須現場確認。

```text
T_J7_F （兩側，四捨五入）
[0 1  0   0       ]
[1 0  0   0.001   ]
[0 0 -1 -49.5005  ]
[0 0  0   1       ]

T_F_TCP 右                 T_F_TCP 左
[1 0  0  1.149015]         [-1  0  0 -1.151000]
[0 0 -1  0.199996]         [ 0  0 -1  0.200000]
[0 1  0 -1.900499]         [ 0 -1  0 -1.900500]
[0 0  0  1       ]         [ 0  0  0  1       ]
```

Virtual TCP 仍為 `a725_palm_reference` 及 `left_palm_reference`。J7 到 TCP 平移分別為 (0.2, ±1.15, −47.6) mm，右取正，左右 RPY 分別為 (+90°, 0, −90°)、(−90°, 0, +90°)。兩個 TCP 都無 visual、collision、inertial。舊與新 J7→TCP 的差為零。相同關節角下世界位置差只來自底座平移。手動 IK 用 `ArmFrame` 帶入兩側平移差，世界 Jacobian 不受固定平移影響。

## 4　質量、碰撞及模型誤差

- J8_A 和 J8_B 經 B-rep 積分體積約 13487.17、20185.32 mm³。STEP 材料密度 7.85 g/cm³，每臂合計 0.26432904 kg。以轉正後座標旋轉慣量、移到組合重心後相加。兩側重心約為 J7 局部 (11.871, 0.001, −29.506) mm。密度為 CAD 指定值，材料和實秤值待確認。
- [J4 修正](openarm_ros2_ws/evidence/phase15/elbow.json) 是暫估。`phase15/caps.py` 假定原廠名義質量含兩片外蓋，用封閉 DAE 網格體積與 STEP 中 J1–J2 護蓋的 1 g/cm³ 代理密度，從每側 0.634853 kg 扣約 0.021054 kg，並以平行軸定理重算重心與慣量。原廠是否計入外蓋、實際材料與質量都未驗證。可在重建時傳入實測值。其他手臂連桿沿用 V2 名義慣量。零重力測試不能確認重力補償、負載或實機 PD。
- 依零件群建立凸包，孔洞與凹面可能被填平。自碰撞開啟，只排除 14 對直接父子。手動和 DLS 的路徑檢查沿用 3 mm 間距和最大 0.2° 角度抽樣。環境包圍盒以固定關節合併到 PhysX world。程式每次回授監看 world 變換，超過 1e−6 即停止。
- [幾何檢查](openarm_ros2_ws/evidence/phase15/geometry.json) 比較零位 CAD 三角化頂點與產出網格，雙向最近頂點最大差 7.68×10⁻⁹ m。另用 17 組姿態驗證 14 個剛體變換。差值不含 STEP 三角化、螺絲分組與腕部連桿機構簡化。STEP 是靜態裝配，無法從它驗證活動時的真實封閉鏈。以肩高減去下游偏移長度總和與該網格最大半徑估算，活動體最低 Z 下界 191.48 mm，固定板上面 Z=0，桌面 Z=−8 mm。這個界限只適用目前無工具配置。

## 5　模型回歸與失敗紀錄

|檢查項目|原 V2|實驗室版|
|---|---|---|
|每側 257 組求解器對 URDF 最大位差，右／左|2.222 / 2.248 µm|2.198 / 2.289 µm，兩批抽樣種子不同|
|URDF 有限差分 h=1e−5|兩側均小於 1e−5|線速度欄最大 1.78e−6，角速度欄最大 6.90e−6|
|USD 轉軸、限位|14 軸方向一致|[14 軸一致](openarm_ros2_ws/evidence/phase15/usd_audit.json)，限位最大差 9.70e−8 rad，原點變換最大元素差 4.23e−8|
|碰撞|舊模型 99 個形狀另有平台|[85 個全數核對](openarm_ros2_ws/evidence/phase15/physics.txt)，含桌板。無原廠夾爪。|
|100 ms 主軸 RMSE 中位／最大|11.03% / 14.47%|11.00% / 13.25%|
|120 ms 主軸 RMSE 中位／最大|9.58% / 12.61%|9.96% / 12.31%|
|DLS 模擬接受頻率中位|兩組 10 Hz|兩組 10 Hz|
|DLS 牆鐘指令頻率中位|8.07 / 8.18 Hz|5.99 / 6.16 Hz|

原始 V2 跑 240 次，新模型跑 48 次，每組一輪，涵蓋所有方向與正負號。新模型 48/48 通過原門檻。另一臂最大漂移 0，最大實測關節速率 0.07258 rad/s。以獨立 TCP 差分計算的相對誤差中位 4.89% / 3.19%。不把不同的主機負載、試驗數與收訊排程當成相同條件下的性能提升。超過 10 Hz 的牆鐘即時控制仍未證明。

[逐組 CSV](openarm_ros2_ws/evidence/phase15/ab.csv) · [統計](openarm_ros2_ws/evidence/phase15/ab.json) · [停止測試](openarm_ros2_ws/evidence/phase15/safety.json) · [手動測試](openarm_ros2_ws/evidence/phase15/manual.txt) · [手動 graph](openarm_ros2_ws/evidence/phase15/manual_graph.txt)

![DLS 追蹤比較](openarm_ros2_ws/evidence/phase15/dls.png)

- 第一次遇到回授中斷，Watchdog 進入 HOLD，保留在 `interrupted/`。初輪 47/48 通過，右手 −Z、100 ms 誤差 17.24%，保留在 `preliminary/`。調整基準測試的牆鐘節奏並套用外蓋質量修正後，該項仍有 16.33%，這輪中止於 27 組，保留在 `pre_dispatch/`。
- 最後一輪測試在每個固定物理步長之間補收等待期間抵達的 ROS 訊息，讓舊指令少執行一個物理步。這只影響實驗室 headless benchmark 排程，並未改 PD 或放寬 DLS 條件。另修正左側六顆 J4 螺絲的剛體歸屬。最終右手 −Z、100 ms 為 13.25%。因變項超過一項，無法把差異完全歸因於某一項修改。
- `phase15/test.sh` 提供 offline、manual、gui、benchmark 四種驗證。從 workspace 執行 `bash phase15/test.sh offline`。其餘模式先分別從根目錄執行 `./rviz_ik.sh lab`、`lab-dls`、`lab-benchmark`，等 PhysX ready 後再從另一個終端機執行對應測試。重新採樣前先封存已有的 ab 資料夾。每次結束原啟動器後才換組。
- 手動模式通過 XYZ、指定 RPY、模擬 RViz 拖曳回授、雙臂先後與同時移動、軀幹和對向目標拒絕。HOLD 中止後最大漂移 0 rad，解除不回播。自動測試將相同型別的訊息送入互動標記伺服器，未以滑鼠逐像素操作。

![RViz 的實驗室組合](openarm_ros2_ws/evidence/phase15/rviz_home.png)

Phase 1.5 的 [GUI 同步測試](openarm_ros2_ws/evidence/phase15/gui.json) 共 318 筆同戳配對，含 194 筆運動中樣本。TF 與 PhysX 最大差 0.000260 mm 與 0.0000285°。雙臂中途 HOLD 後漂移 0 rad。另有 280 個離線故障注入與 8 個動態中斷案例通過。手動 HOLD 至第一筆雙臂靜止回授約 16.67 ms，斷流測試從最後一次移動確認點起約 133.33 ms，皆為模擬時間。

較早這一輪的 CUDA 初始化回傳 999，Isaac [視窗](openarm_ros2_ws/evidence/phase15/isaac.png) 曾黑屏，CPU PhysX、ROS 2 Bridge 和 RViz 繼續運作。晚間重啟測試時，Isaac 成功辨識 RTX 4060 並實際顯示模型，見第 8 節。沒有改驅動或 CUDA 設定。先前渲染失敗的根因未確認。

## 6　ROS 2 通訊與距離輸出

本次為 Humble、Domain 72、ROS_LOCALHOST_ONLY=1。所有模擬回授來自同一個 Isaac adapter。ROS 名稱以下省略 `/openarm_demo/`，全域名稱另標斜線。實測 [Topic graph](openarm_ros2_ws/evidence/phase2/graph.txt) 是執行手動驗證前由只讀節點取得，當時尚未送目標。測試期間每個軌跡多一個被動計數訂閱者。

```text
手動 XYZ / 姿態 / RViz 互動標記
       └─ palm_ik、left_palm_ik → 左右七軸 JointTrajectory ─┐
速度模式（與手動互斥）                                     │
       └─ 成對 TwistStamped → dls_controller → 十四軸軌跡 ──┤
                                                          ↓
       HOLD 面板 → set_hold → isaac_openarm_adapter ↔ CPU PhysX
                                  ├─ /clock
                                  ├─ isaac_pose、left/isaac_pose
                                  └─ joint_states（同一步的十四軸）
                                      ├─ 手動 IK 或 DLS
                                      ├─ robot_state_publisher → /tf、/tf_static → RViz
                                      └─ minimum_distance
                                           ├─ distance/result → 測試記錄器
                                           └─ distance/markers → RViz
```

|介面|發布者或服務端|接收者與用途|
|---|---|---|
|`target_mm`、`left/target_mm`，Point|CLI 或獨立實驗程式|左右手動 IK，世界 mm|
|`target_pose`、`left/target_pose`，PoseStamped|CLI|手動 IK，世界 m 和四元數|
|`palm/feedback`、`left/palm/feedback`|RViz|兩手互動標記伺服器，沿用手動 IK 與路徑檢查|
|`{right,left}_joint_trajectory_controller/joint_trajectory`|各側手動 IK|Isaac adapter 接收，每邊七軸|
|`joint_states`，JointState|isaac_openarm_adapter|IK 或 DLS、狀態發布器、距離節點與測試程式|
|`distance/result`，std_msgs/String|minimum_distance|每筆有效回授計算一次。JSON 含 SI 數值、兩類最近點與完整配對矩陣。|
|`distance/markers`，MarkerArray|minimum_distance|RViz，最多約 10 Hz 模擬時間，無訂閱者時跳過繪圖|
|`distance/debug`，SetBool|minimum_distance|開關除錯圖形，關閉時發 DELETEALL。測到關閉後 25 筆有效距離，重開後圖形恢復。|

新節點沒有運動 topic 發布者、軌跡服務或 action。依賴 [minimum_distance.py](openarm_ros2_ws/src/openarm_custom_ik/minimum_distance.py) 的 Geometry、Feedback 和 [distance_node.py](openarm_ros2_ws/src/openarm_custom_ik/distance_node.py) 的 Observer。只讀同一幀十四軸實際位置，依關節名排序為右七軸再左七軸。矩陣以左為列、右為欄。FK 直接走 URDF 的逐關節轉軸與安裝變換，回傳世界下的 3×4 剛體位姿，左手毋須再次鏡射。FK 與資料驗證可獨立使用，ROS 包裝目前僅認指定 Isaac 發布者。

- 監測唯一來源。啟動、失聯或來源有歧義時回報失效。時間戳要大於零且遞增，每筆須對應同一筆關節狀態。拒絕關節缺漏、重名、無效數值、超限、落後模擬時鐘逾 50 ms 或超前逾 20 ms 的樣本。沒有額外拼接左右臂歷史資料。
- 以穩定時鐘每 100 ms 檢查失效狀態。牆鐘超過 250 ms 未取得有效回授或模擬時間已走過 100 ms 卻無新狀態，標記失效並清除視覺化。此機制不負責煞停。若整個節點退出，日後控制端也必須自行檢查訊息存活時間。
- 有效結果含 `stamp_ns`、`valid`、`compute_ms`、關節角、兩 TCP 與左指向右的單位向量。每種最小值含完整 link 名稱、最近點、中心線最近點、方向與配對索引。配對輸出包含 12×12 線段與膠囊表面矩陣，以及各自按連桿取最小的 7×7 矩陣。`hull_contact_or_unknown` 是 Bullet 的全模型接觸或查詢失敗提示。失效結果只含時間、座標系、狀態、原因。所有下游都應先看 valid。

## 7　距離定義與離線驗證

### 幾何來源

[fit.py](openarm_ros2_ws/phase2/fit.py) 以各連桿局部 CAD 凸包頂點，試算座標軸與主成分軸方向，改變端部縮短量。對每條候選軸，取最遠頂點到有限線段的距離加 1 µm 為半徑，選候選中包絡體積最小者。這是近似擬合，無全域最優保證。

每臂 J1、J2、J3、J4、J6 後各一個膠囊。J5 後分為主要結構、馬達、連桿及兩支叉架，J7 後分托架與圓盤。總共每側 12 個。J6、J7 原點雖重合仍有實際幾何。半徑與中心線端點見 [capsules.json](openarm_ros2_ws/src/openarm_custom_ik/lab/capsules.json)，[涵蓋率檢查](openarm_ros2_ws/evidence/phase2/coverage.txt) 通過。Virtual TCP、桌板、固定肩座不參與左右活動臂的最近點計算，既有碰撞保護仍檢查環境。

### 有限線段

令兩段為 A+sU 與 B+tV，s 和 t 皆在 [0,1]。在單位正方形上最小化兩點差的平方長度。檢查四條邊的端點投影並截斷參數。若 U×V 非零，且共同垂線的兩個投影均在段內，加入內部候選點。從候選點取最小值。平行與共線仍能由邊界求解。長度不超過 10⁻¹² m 時以點處理，避免除以零。程式在 `segment_pairs()`。

對每一對中心線得到距離 d 及點 P、Q。膠囊有號間隙為 `d − rL − rR`。分別最小化兩個矩陣，不能只從最短中心線減半徑。當 d 足夠大，令 u=(Q−P)/d，表面見證點為 P+rL·u、Q−rR·u。重疊時保留負值。中心重合時方向與無法唯一決定的表面點標為 null。負值不能解釋成 CAD 的穿透深度。

### 三種對照

|項目|測試與觀察|結果|
|---|---|---|
|解析解|平行、相交、歪斜、端點、延長線才相交、共線重合／分離、單點、雙點、極短、近平行、接觸。另測交換和反向。|12 類通過|
|獨立演算法|FCL 0.7 的 closestPtSegmentSegment 和 capsuleCapsuleDistance，7 組具名靜態姿態、31 組切換插值及 128 組隨機姿態|23,904 對。與自己計算的最大絕對差為 2.22×10⁻¹⁶ m、6.66×10⁻¹⁶ m|
|獨立幾何|以 Bullet GJK/EPA 對 lab URDF 的左右活動臂凸包逐對重算，使用相同實測 q 和 FK|靜態與動態都另外報告。凸包與膠囊形狀不同，兩者都會簡化實物。|
|失效處理|12 種錯誤輸入、模擬時間過期、牆鐘斷流、名稱重排|離線通過。第一次動態驗證的來源檢查把被動計數訂閱誤判為額外控制器，發令前中止。已修正為嚴格檢查 Isaac 和該測試節點各一個。|

[離線原始結果](openarm_ros2_ws/evidence/phase2/offline.json) · [靜態比較](openarm_ros2_ws/evidence/phase2/static.csv)

|離線情境|中心線／膠囊間隙 mm|Bullet 凸包 mm|
|---|---:|---:|
|自然下垂|257.86 / 131.86|175.53|
|向前伸展|254.26 / 131.86|175.53|
|雙臂靠近|101.06 / 45.91|73.71|
|手肘最近，L7/R4|116.99 / 48.38|62.51|
|法蘭最近，L1/R7|155.79 / 62.08|77.95|
|膠囊重疊|44.28 / −1.92|7.06|
|雙臂交叉|0.10 / −71.05|−46.60|

第八種情境是向前伸展到靠近的連續插值，已驗證最近配對切換。碰撞及重疊姿態只用離線數學測試。FCL 驗證的是相同幾何下算式的正確性。Bullet 回答的是另一套碰撞幾何的距離。兩者均非實體量測。

## 8　Isaac 動態驗收

測試程式 [live.py](openarm_ros2_ws/phase2/live.py) 依 [預檢通過的 140 步](openarm_ros2_ws/evidence/phase2/preflight.json) 發送末端 XYZ。由既有手動 IK 執行，每步等實測位置到達後再送下一步。安全監測維持開啟，實驗程式遇到無效資料、碰撞警告或膠囊間隙小於 35 mm 時會要求 HOLD。這是測試中止條件，距離節點本身沒有發令權。這一輪沒有將距離接到 DLS 或任何力控制器。

|情境|實測|判定|
|---|---|---|
|左臂單動|左 Z +2.0001 mm，右最大漂移 0 rad|通過|
|右臂單動|右 Z +2.0001 mm，左最大漂移 1.82×10⁻¹² rad|通過|
|雙臂前伸|右 X +269.69 mm、左 X +269.64 mm|通過|
|靠近|左右各向內約 66 mm，膠囊間隙由 131.86 減至 50.20 mm|通過|
|遠離|左右各向外約 72 mm，間隙回到 131.86 mm|通過|
|最近配對|膠囊於模擬 22.85 s 從 L1/R1 轉為 L5/R5，29.93 s 切回。線段最近配對一直為 L5/R5。|通過|

1,958 筆有效資料對應 32.617 模擬秒、41.260 牆鐘秒。每筆都比對到同戳 Isaac 關節與 TCP，關節值完全相同，最大 TCP 位差 0.000366 mm。最大實測關節速率 0.11924 rad/s。沒有漏幀、無效量測或 Bullet 接觸警告。未額外建立 PhysX 接觸力感測器，不能由此推論真實接觸力為零。

|效能指標|量測|說明|
|---|---|---|
|更新率|模擬 60.00 Hz、牆鐘 47.43 Hz|兩者都高於 10 Hz|
|牆鐘收訊間隔|p95 31.24 ms，最長 72.36 ms|主機排程和模擬速度都會影響接收時間|
|計算耗時|中位 1.47 ms，p95 3.40 ms，最大 9.25 ms|含 FK、所有線段和膠囊、當前姿態的 Bullet 碰撞檢查與結果組裝。未含序列化、傳輸、繪圖與離線凸包距離重算。|

**近距離判讀**　模擬 26.25 s 左右，線段最小值 105.94 mm，膠囊最小值 50.20 mm，Bullet 凸包重算最小值 78.57 mm。此時膠囊選到兩側第 5 連桿，表面見證點為左 (201.256, 25.380, 390.666) mm、右 (201.252, −24.820, 390.563) mm。凸包最近配對則是 L6/R6。整輪凸包與膠囊的間隙差介於 28.37 到 43.68 mm。差值會隨姿態改變，不能一律加回常數。這組膠囊對本路徑偏保守。

![五張圖](openarm_ros2_ws/evidence/phase2/overview.png)

[最短距離](openarm_ros2_ws/evidence/phase2/figure1.png) · [線段與膠囊](openarm_ros2_ws/evidence/phase2/figure2.png) · [配對切換](openarm_ros2_ws/evidence/phase2/figure3.png) · [耗時序列](openarm_ros2_ws/evidence/phase2/figure4.png) · [耗時分布](openarm_ros2_ws/evidence/phase2/figure5.png)

![RViz 最接近時](openarm_ros2_ws/evidence/phase2/approach.png)

![Isaac Sim 同一輪遠離結束](openarm_ros2_ws/evidence/phase2/isaac_end.png)

另外保留 [RViz 下垂](openarm_ros2_ws/evidence/phase2/down.png)、[RViz 遠離](openarm_ros2_ws/evidence/phase2/separate.png)、[Isaac 前伸過程](openarm_ros2_ws/evidence/phase2/isaac_moving.png) 和 [顯示開關測試](openarm_ros2_ws/evidence/phase2/toggle.txt)。截圖拍攝時刻不同，同步數值由相同 ROS 時間戳核對。

## 9　重現與後續限制

從專案根目錄執行以下指令，可離線驗算已記錄的資料。使用本機現有的 Humble overlay、Bullet、FCL、Eigen、NumPy、Matplotlib、fontTools 及 Noto CJK。無須啟動模擬或任何硬體。

```bash
cd ~/OpenArm/openarm_ros2_ws
bash phase2/check.sh
```

分析使用 [壓縮原始紀錄](openarm_ros2_ws/evidence/phase2/live.jsonl.gz)。每行一筆，含所有配對、方向、關節位置與速度、同戳 PhysX 位置及兩種時間。CSV 另外含離線重算的凸包距離。採樣頻率按首末時間差及間隔數計算。離線重算不會產生任何移動指令。

重新進行動態測試時，先封存 `evidence/phase2/live.jsonl.gz` 與既有結果。從新啟動的 `./rviz_ik.sh lab-distance` 雙臂下垂狀態進行，測試期間不要同時手動發令。另一個終端機使用下列命令。只要觀察時可只跑 monitor。

```bash
cd ~/OpenArm/openarm_ros2_ws
source /opt/ros/humble/setup.bash
source install/local_setup.bash
export ROS_DOMAIN_ID=72 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export OPENBLAS_NUM_THREADS=1
export PYTHONPATH="$PWD/install/openarm_custom_ik/lib/openarm_custom_ik:$PYTHONPATH"
/usr/bin/python3 phase2/monitor.py
/usr/bin/python3 phase2/live.py
bash phase2/check.sh
```

主程式與交付檔案如下。已存在的使用者檔案與工作區舊變更保留，未推送 GitHub。

|位置|變更|用途|
|---|---|---|
|`stp/`、`phase15/`、`src/openarm_custom_ik/lab/`|新增|原始 STEP 複本、CAD 分件及驗證、獨立模型與環境、膠囊參數|
|`src/openarm_custom_ik/{model,ik_node,collision_guard,isaac_live,isaac_ros_adapter}.py`|調整|選用實驗室模型、固定平移、桌板、固定世界監控、headless 測試排程。支援舊配置。|
|`phase01/jacobian_check.py`、`phase1/`、`test_motion.py`、`test_hold.py`|沿用及參數化|依模型基準切換、隔離研究數據、雙臂手動及安全測試|
|`src/openarm_custom_ik/{minimum_distance,distance_node}.py`|新增|計算及 ROS 2 量測、視覺化|
|`src/openarm_custom_ik/CMakeLists.txt`、`launch/isaac.launch.py`、根目錄 `rviz_ik.sh`|調整|安裝、啟動 lab、lab-dls、lab-distance、lab-dls-distance 等互斥模式|
|`phase2/`、`evidence/phase15/`、`evidence/phase2/`|新增|驗證、資料、圖表、實際畫面和測試工具|
|根目錄研究報告及 `實機操作筆記.md`|新增及補充|操作方式與驗收依據|

**階段結論**　目前足以接續模擬端 Phase 3 傳統 APF 實驗設計。這輪驗證的是軌跡執行與即時距離量測，尚未驗證閉迴路避障。DLS 與距離各自通過實測，並未證明二者結合後能在牆鐘 10 Hz 穩定控制。日後須保留獨立的碰撞檢查與 HOLD，固定相同的 FK、距離近似和底層控制器，再比較不同演算法。膠囊最近配對切換可能造成方向突變，距離門檻不可直接套用到其他幾何。法蘭材質、螺孔裝配角、J4 外蓋質量、實機安裝誤差與負載仍待核實。

本次已停止模擬，沒有啟動實機、CAN、APF、iAPF、虛擬力或優先狀態機。
