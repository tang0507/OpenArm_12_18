# OpenArm 雙臂與 A725｜RViz2 和 Isaac Sim 逆運動學練習

想追蹤掌心目標如何變成七軸動作，請看[通訊架構](通訊架構.md)，內含 Isaac Sim 與 ROS 2 流程圖、各介面的收發對象及實機接入建議。

## 第一次從 GitHub 下載

在尚未建立 `~/OpenArm` 的電腦上，使用 Git 一起下載指定版本的官方模型、ROS 2 驅動、CAN 函式庫、相機模型及 CLI11。

```bash
git clone --recurse-submodules https://github.com/tang0507/OpenArm_12_18.git ~/OpenArm
cd ~/OpenArm
```

若已用一般 `git clone` 下載，請在儲存庫根目錄執行 `git submodule update --init --recursive` 補齊相依套件。GitHub 的 Download ZIP 不含子模組內容。

## Isaac Sim 與 RViz2 即時控制

在已安裝 ROS 2 Humble、ros2_control、ros2_controllers、RViz2、Interactive Markers、Xacro、PyKDL、NumPy、PyQt5（`python3-pyqt5`）、Bullet（Ubuntu 套件 `libbullet-dev`）與 colcon 的 Ubuntu 22.04 上，首次下載後先編譯。

```bash
cd ~/OpenArm
./openarm_ros2_ws/build.sh
./rviz_ik.sh check
./rviz_ik.sh isaac
```

本機使用 Isaac Sim 6.0.1。等終端機出現 `PhysX ready`，在 RViz 選 **Interact** 拖曳任一臂的箭頭，或在另一個終端機送出世界座標（mm）。

```bash
cd ~/OpenArm
./rviz_ik.sh target 357 -380 522.8
./rviz_ik.sh tcp
```

**模擬中途停止**　點浮動面板的「停止雙臂」，或在面板有焦點時按空白鍵。確認「已停止」後，兩臂保持位置。點「解除停止」只會開放新指令，原軌跡已取消。詳見[雙臂停止與解除](實機操作筆記.md#雙臂停止與解除)。此功能僅用於 Isaac Sim。

左手請用 `./rviz_ik.sh left target 0.2 151.35 243.4` 抬高 30 mm，停穩後用 `./rviz_ik.sh left pose` 讀取位置和姿態。右手可加 `right` 或省略。兩臂分開下令，送出前會一起檢查兩臂路徑。若 RViz 顯示 `Collision`，請改選中間位置再試。詳見[左手教學](左手教學.md)。

右手也可用 `./rviz_ik.sh target 0.2 -152.348 244.4 -90 0 90` 指定 XYZ（毫米）及 Roll、Pitch、Yaw（度），停穩後用 `./rviz_ik.sh pose` 讀取實際模擬位姿。

原廠雙指夾爪固定，預設雙臂下垂。只輸入 XYZ 或拖曳時，左右臂使用交接包的運動學與只求 XYZ 的加權 DLS，手腕朝向可變。建議先將夾爪下方的藍色箭頭往上拖，再水平移動。舊起點與固定朝向可用 `./rviz_ik.sh isaac-fixed`。RViz 依 Isaac 模擬的實際關節狀態更新。`start` 也會開啟連動模式。舊版獨立 RViz 測試請明確使用 `./rviz_ik.sh mock`。完整操作、環境和驗收指令請參閱[實機操作筆記](實機操作筆記.md)。

另附[裸臂 QP 與自碰撞範例](OpenArm_Bare_QP_Self/README.md)。下方為獨立的五指抓取實驗，操作即時連動時可略過。

## Isaac Sim 夾取練習

原包有[中文操作筆記](A725_Forceps/A725_Forceps_說明.md)和[示範影片](A725_Forceps/A725_Forceps.mp4)。原筆記使用 Windows 的 `.cmd`。這台 Ubuntu 主機可用下列指令，`sim` 和 `view` 會自行叫用本機 Isaac Sim 6.0.1 的 Python，不用另外開啟 Isaac Sim、ROS 2 或 Conda。

## 先開啟已算好的動作

在桌面開終端機，執行

```bash
cd ~/OpenArm
./openarm.sh view --rerun
```

第一次啟動可能需要等待 RTX 編譯完成。看到 **OpenArm | A725 | Forceps** 面板後，按 **Arm** 看整支手臂，按 **Grip** 看敷料鉗，按 **Hold** 停在夾起的位置，按 **Replay** 從頭播放。**Slow / 1x** 可以切換慢速。關閉視窗後再跑下一個模擬。

| 想做的事 | 在 `~/OpenArm` 執行 |
|---|---|
| 看原包回放 | `./openarm.sh view` |
| 看最近一次重算的回放 | `./openarm.sh view --rerun` |
| 看一次後自動關閉 | `./openarm.sh view --rerun --once` |
| 重新計算原始目標 | `./openarm.sh sim` |

若已經開啟 Isaac Sim，也能用 **File → Open** 選 `A725_Forceps/Rerun/A725_Forceps_Replay.usdc`，選 `/Views/Arm` 相機再播放時間軸。直接開 USD 不會出現 Python 面板。開啟 `*_Physics.usdc` 只能載入物理場景，執行 IK 需要用下面的 `sim` 指令。

## 改一次掌心目標

三個參數依序是模擬世界座標的 X、Y、Z，單位為 mm，對應 A725 掌心原點。掌心朝向固定為繞世界 Z 軸 −90°。原本夾取點為 (352, −380, 490.8)，抬高 32 mm 後的保持點為 (352, −380, 522.8)。這次練習把保持點往 X 正方向移 5 mm，接近和夾取位置維持原設定。

```bash
cd ~/OpenArm
./openarm.sh ik 352 -380 522.8
./openarm.sh ik 357 -380 522.8
./openarm.sh sim 357 -380 522.8
./openarm.sh view --rerun
```

1. 前兩行 `ik` 用系統 Python 和 NumPy 計算單點 J1–J7 角度，並用正運動學回算掌心位置。比較兩組角度就能看到改 X 對七軸的影響。
2. `sim` 在背景運算完整 7.9 秒的虛擬夾取。它在抬升時平滑移到新目標，放下時沿原路返回。等終端機印出 `Finished` 再看回放。若出現 `IK at ...`，代表該時間點求解失敗，可以先縮小位移。
3. `view --rerun` 顯示剛算出的動作。修改目標要重跑 `sim`，回放時無法即時拖動掌心。下一次可以把 Z 改成 532.8，觀察多抬高 10 mm 的差異。抬升目標 Z 要大於 490.8。

每次成功重跑都會更新 [Rerun](A725_Forceps/Rerun/) 的同名檔案。比較多次試驗前先另存該目錄。若模擬失敗，不要把前次回放當成新結果。原包的影片、軌跡和場景在上一層，`A725_Forceps_IK.csv` 仍是原始軌跡。

## 程式怎麼控制七軸

這套 IK 沒有用 MoveIt。打開 [Run_Forceps.py](A725_Forceps/Run_Forceps.py)，依序讀下面的函式。

| 函式 | 做的事 |
|---|---|
| `path_at()` | 決定掌心路徑與閉指、鬆手時間。新增的 `dx_mm`、`dy_mm` 控制抬升時的水平位移。 |
| `plan()` | 每 10 ms 求一次 IK，用上一點的七軸角度作為下一點的初始值。 |
| `kinematics()`、`solve()` | 讀取 URDF 並加入腕端到掌心的固定轉換，計算位置、姿態和雅可比矩陣。用 NumPy 的阻尼最小平方法迭代，並限制關節角度。 |
| `single()` | 在七軸目標間插值，以 `set_dof_position_targets()` 將目標交給 PhysX，主模擬為 600 Hz，姿態每秒記錄 120 次。 |

[單點範例](palm_ik.py) 呼叫交接包的[離線求解器](OpenArm_Handoff/sim_reference/check_kinematics.py)。單點與整段路徑的初始角度可能不同，七軸手臂可以有多組角度達成同一掌心位姿。比較結果時先看掌心回算誤差。

## 本機範例結果

目標 (357, −380, 522.8) mm 在 3.6 至 4.7 秒保持段的平均模擬掌心位置為 (356.994, −379.991, 522.795) mm，最大位置誤差約 0.012 mm。敷料鉗最低離盤 29.58 mm，結束時已放回鬆手。這是模擬資料，機器人重力和內部自碰撞均關閉，沒有全臂避障。這些角度和路徑不能直接送到實機。

原始資料可從 [原始壓縮檔](原始壓縮檔/) 取回。實機交接另見 [OpenArm_Handoff](OpenArm_Handoff/README.md)。本機啟動設定在 [openarm.sh](openarm.sh)，預設路徑是 `~/isaac_ws/third_party/isaac-sim-6.0.1-clean/isaacsim`。
