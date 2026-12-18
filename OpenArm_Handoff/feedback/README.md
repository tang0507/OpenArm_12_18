# 七軸狀態觀測工具

這是接手者在已配置好的 ROS 2 主機上讀取資料用的工具。它只訂閱 JointState，不會開啟 CAN、啟動驅動、重設零位或發送馬達指令。現場負責人須另外確認既有控制器、供電與手臂支撐狀態。第一次驗收不需要讓手臂動作。

以下命令都從解壓後的 OpenArm_Handoff 目錄執行。離線測試只需要 Python 3，正式觀測需要已載入的 ROS 2 環境及其 rclpy、sensor_msgs 套件。使用既有且經現場確認的狀態來源。

## 1．離線測試與辨識資料來源

```sh
python3 feedback/test_offline.py
ros2 topic info /joint_states --verbose
python3 feedback/observe.py inspect --seconds 10
```

第一行只測資料處理。第二行確認發布節點、訊息類型與 QoS。第三行列出觀察到的關節名與位置、速度、扭矩陣列長度。如有命名空間，兩個工具均要改用現場實際話題，觀測程式使用 --topic 選項。

[OpenArm ROS 2 控制文件](https://docs.openarm.dev/api-reference/ros2/control/) 的範例預設使用假硬體。請保存發布節點、實際載入的設定、版本、驅動連線紀錄與設備對應。排除其他模擬器、同名發布者與錄包回放。單看話題名稱、參數或有數值都無法證明資料源自實機。

## 2．填寫七軸對照表

在 [joint_map.csv](joint_map.csv) 依照 J1 至 J7 的順序填入已確認的 actual_joint_name。名稱不可重複，大小寫要與原訊息一致。觀測器按名稱重新排列，允許同一筆訊息含其他軸。七個指定關節須同時存在於一筆訊息，分開發布時需另行處理同步。

- sim_axis_local_xyz 是模擬 URDF 的局部軸向，實機的方向與零位須另外驗證。tx_id、rx_id 以控制主機為準，ID 標明十進位或 0x 十六進位。
- 標定欄位採用 q_sim_rad = direction_vs_sim × q_feedback_rad + zero_offset_rad 的約定。方向取 +1 或 −1，限位以實機回授座標填寫並註明來源。待驗欄位留白。
- 記錄器只依名稱取值，不會套用換算或發布目標。標定結果須獨立複核。

## 3．記錄與判讀

已確認實機時可記錄一段 60 秒的範例。其餘情況把 --source 改成 mock、replay 或 unknown。這是操作員標記，程式無法驗證。每次使用新目錄，避免覆蓋證據。

```sh
python3 feedback/observe.py record --source hardware --seconds 60 --out logs/session_001
```

- joint_states.csv 保留通過格式檢查的七軸原始數值。[JointState 欄位定義](https://github.com/ros2/common_interfaces/blob/jazzy/sensor_msgs/msg/JointState.msg) 對轉動關節採 rad、rad/s 與 N·m。實際單位、effort 來源及正負須查驅動器。速度或扭矩缺失時留白。全零、常數或回填指令均需進一步查證。溫度、模式與故障碼請另存驅動器紀錄。
- header_ns 為發布端填寫的時間戳，receive_monotonic_ns 為本機接收時的單調時鐘。兩者不能直接相減當成傳輸延遲。可各自檢查相鄰間隔。
- summary.json 列出有效筆數、拒收原因、結束時的發布者，以及資料足夠時的時間戳與接收空窗統計。重名、缺軸、缺位置、欄長錯誤及目標軸的非有限值會被拒收。工具使用 best-effort 感測器 QoS，接收空窗無法直接換算成 CAN 掉包率。
- inspect 沒收到訊息或 record 有效筆數少於兩筆時回傳 2。正常結束只表示程式完成工作，請逐項審查缺值、拒收、時間戳與來源，填入 [驗收紀錄](../ACCEPTANCE.md)。測試結果不代表實機可以動作。

交付時附上本次實際使用的對照表、兩個記錄檔、來源證據及尚待確認項目。原始記錄保留在實驗室的版本化資料目錄，敏感的機台資訊依實驗室規範管理。
