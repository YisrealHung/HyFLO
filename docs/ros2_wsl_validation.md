# ROS 2 Jazzy 驗證結果（WSL Ubuntu 24.04）

日期：2026-10-19。環境：Windows 11 + WSL2、Ubuntu 24.04.5、ROS 2 Jazzy、8 核、`-march=native`。
資料全是**合成資料**（`hyflo_sim_dump` 輸出 → `log_to_rosbag.py` 轉成 bag），不是實機或公開資料集。

## 做了什麼

1. `colcon build --packages-select hyflo_ros`：成功，無警告（54 秒）。
2. `hyflo_tests`（核心單元測試）在 Linux 上：12 個測試、0 個失敗。
3. 對每個模擬場景：產生 bag（`/scan`、`/wheel/odom`、`/imu`）→ 啟動 `hyflo_node`（`use_sim_time`，`base_link→laser = (0.1, 0, 0)` 由 TF 提供）→ `ros2 bag play --clock` 以 1× 即時速度回放 → `odom_logger.py` 錄 `/hyflo/odom` → `eval_traj.py` 對真值。
4. 每個場景使用獨立 ROS_DOMAIN_ID，並在回放前延遲 6 秒，避免 DDS 探索造成開頭訊息遺失。

## 結果（輪速計 + IMU 開啟，預設 config）

| 場景 | 輸出幀 / 總掃描 | ATE (m) | RPE (%) | 終點誤差 (m) | 單幀耗時 (ms) | 狀態 |
| --- | --- | --- | --- | --- | --- | --- |
| office | 945 / 945 | 0.0014 | 0.029 | 0.004 | 1.9 | OK |
| corridor_doors | 320 / 320 | 0.0112 | 0.249 | 0.038 | 1.7 | OK |
| corridor（無特徵） | 320 / 320 | 0.0877 | 1.894 | 0.287 | 1.7 | DEGENERATE_AIDED 319 幀 |
| open_hall | 648 / 648 | 0.0089 | 0.155 | 0.006 | 0.3 | OK |
| office_people | 892 / 945 | 0.0014 | 0.033 | 0.003 | 3.4 | OK |
| fast_rotation | 375 / 375 | 0.0017 | 0.100 | 0.001 | 2.2 | OK |
| low_rate_5hz | 472 / 472 | 0.0018 | 0.047 | 0.002 | 2.1 | OK |
| office_hokuyo（40 Hz） | 3699 / 3782 | 0.0014 | 0.022 | 0.003 | 2.5 | OK |
| office，只用光達（`use_wheel=false`、`use_imu=false`） | 945 / 945 | 0.0041 | 0.049 | 0.008 | 1.9 | OK |

與 `sim_results_windows.md` 的「HyFLO + wheel + IMU」同場景數字一致（例如 corridor 0.088 m、corridor_doors 0.012 m、office 0.001 m）。open_hall 重複回放 3 次：ATE 0.0087–0.0089 m，穩定。

## 已知問題與注意事項

- **office_people、office_hokuyo 有 53 / 83 幀沒有輸出**（約 2–5%）。ATE 沒有受影響，但原因尚未查明；懷疑是 best-effort QoS 在 WSL 回放下丟訊息，需要在實機上確認 `/scan` 實際收到的頻率。
- **節點在收到 TF 外參前會丟掉掃描**（設計如此，最長 `tf_wait_timeout` = 5 秒）。啟動時要確保 `base_link→光達` 的 TF 已經在發布。
- 有一次（回放前沒有延遲、掃描比輪速計晚 2.6 秒才到）open_hall 的 ATE 變成 0.048 m。之後穩定重現不了，核心單獨模擬同樣情境也沒問題（0.0055 m），原因未明。
- `odom_logger.py` 在此次驗證中修正了兩處：status 與 odom 的配對（原本多半寫成 `-`）、Jazzy 下 Ctrl-C 的 `ExternalShutdownException`。

## 重現

```bash
cd ~/hyflo && cmake -S . -B build_linux && cmake --build build_linux -j8
./build_linux/hyflo_sim_dump office office.log office_gt.txt
python3 tools/log_to_rosbag.py office.log office_bag
# 另開終端：ros2 run tf2_ros static_transform_publisher --x 0.1 --frame-id base_link --child-frame-id laser
#           ros2 launch hyflo_ros hyflo.launch.py use_sim_time:=true
#           ros2 run hyflo_ros odom_logger.py --ros-args -p use_sim_time:=true -p out_dir:=run
ros2 bag play office_bag --clock -d 6
# 真值時間要 +100（log_to_rosbag 的 --t0）後再用 tools/eval_traj.py 比對
```

---

# 真實資料驗證：IILABS 3D `slippage` 序列

日期：2026-10-19。資料：[IILABS 3D](https://rdm.inesctec.pt/dataset/nis-2025-001)（INESC TEC，CC BY-SA），`benchmark/livox_mid-360/livox_slippage_2025-02-05-16-25-36.bag`（526,490,846 bytes）與 `ground-truth/.../slippage/ground_truth.tum`（4,578,374 bytes，OptiTrack 動作捕捉）。

## 資料內容

- 平台：麥克納姆輪全向底盤（`robot_model: omni`）。序列：直線路徑加高速側移，**故意造成輪子打滑**。92 秒、真值路徑約 38.8 m，最後回到起點。
- `/eve/scan`：Hokuyo UST-10LX，1041 束、260°、0.25°、40 Hz、範圍 0.02–30 m、約 8% 無效束、frame `eve/laser`。
- `/eve/odom`（輪速計，100 Hz）、`/eve/imu/data`（398 Hz）。光達在 `base_footprint` 前方 0.12 m、高 0.318 m。
- 轉成 ROS 2 bag 時只轉 `/eve/scan`、`/eve/odom`、`/eve/imu/data`（不轉 `/tf`，以免與節點發的 TF 衝突），TF 外參由 `static_transform_publisher` 提供。工具：`tools/ros1bag.py`（純 Python 讀 ROS 1 bag）、`tools/ros1_to_ros2_bag.py`、`tools/tum_to_xyyaw.py`。

## 結果（對動作捕捉真值，1× 即時回放）

| 設定 | ATE (m) | RPE (%) | 終點誤差 (m) | 單幀耗時 (ms) |
| --- | --- | --- | --- | --- |
| 輪速計 `/eve/odom` 本身 | 4.664 | 57.7 | 16.00 | - |
| HyFLO 純光達（時間戳=掃描起點） | 0.0139 | 0.51 | 0.009 | 2.9 |
| HyFLO 純光達（時間戳=掃描終點） | 0.0122 | 0.47 | 0.008 | 2.9 |
| HyFLO 只用 IMU | 0.0148 | 0.50 | 0.009 | 2.5 |
| HyFLO 只用輪速計（預設參數） | 4.073 | 51.5 | 14.54 | 4.6 |
| HyFLO 輪速計 + IMU（預設參數） | 4.249–4.276 | 49.0–49.5 | 15.2 | 4.3–4.5 |
| HyFLO 輪速計 + IMU，`a_v`=0.2、`a_w`=1.0 | 0.0185 | 0.36 | 0.023 | 2.4 |

## 發現

1. **純光達在打滑情況下遠勝輪速計**（終點誤差 0.9 cm vs 16 m）。
2. **預設參數下，加入輪速計會讓結果退化到和輪速計一樣差**，狀態卻全程顯示 OK。原因：這台輪速計的角速度有約 −0.11 rad/s 的持續偏差（真實約 0；線速度相對正確），而預設 σ_w = 0.05·|w| + 0.01 ≈ 0.01 rad/s，偏差是它的 10 倍以上。此時地圖點數也暴增（11.7 萬 vs 1.8 萬），代表配準被帶偏。IMU 單獨使用沒有問題，問題出在輪速計先驗。
3. **放寬輪速計雜訊（`a_w`=1.0）可以消除問題**，代價是精度略低於純光達。
4. 目前 HyFLO 沒有偵測「輪速計與光達嚴重不一致」並自動降權的機制，實機上要靠量測輪速計誤差來設定 `a_v`、`a_w`、`b_w`，或加入穩健化。
5. 掃描時間戳起點/終點假設差異很小（終點略好），本資料集無法分辨。

## 限制

單一序列、單次測試；全向底盤，不代表差速機器人。「放寬雜訊」那組中 `b_v`、`b_w` 因設定檔取代失誤實際維持 0.01。

---

# 輪速計先驗穩健化後的重新驗證（2026-10-19）

修改內容見 [spec_deviations.md](spec_deviations.md) 第 19–21 項：先驗各軸做 DCS 降權（`prior_dcs_phi` = 2）、時間平均的偏差檢定與變異數膨脹（`prior_adapt_tau` = 1 s、`prior_adapt_c` = 3），皆為預設開啟。環境同上（WSL Ubuntu 24.04、ROS 2 Jazzy、`colcon build` 無警告、1× 即時回放、`run_iil.sh` / `run_bag.sh`）。**輪速計雜訊參數維持預設**（`a_w` = 0.05、`b_w` = 0.01），沒有人工放寬。

## IILABS `slippage`（真實資料，ROS 節點）

| 設定 | 修改前 ATE (m) | 修改後 ATE (m) | 修改後終點誤差 (m) | 狀態 |
| --- | --- | --- | --- | --- |
| 輪速計 + IMU（預設參數） | 4.249–4.276（終點 15.2） | **0.0117** | 0.0023 | OK 3686 幀 |
| 只用輪速計（預設參數） | 4.073（終點 14.5） | **0.0101** | 0.0030 | OK |
| 只用 IMU | 0.0148 | 0.0148 | 0.0093 | OK |
| 純光達 | 0.0122–0.0139 | 0.0134 | 0.0076 | OK |

輪速計 + IMU 達到純光達（0.0134 m）的 0.87 倍，沒有退化到輪速計等級；目標是 2 倍以內。只用 IMU、純光達的結果與修改前一致（沒有輪速計的軸不套用穩健化）。離線重播（`hyflo_run`，同一份資料）：關閉兩個機制得 4.17 m（重現舊問題）；只開 DCS 0.025 m；只開偏差檢定 0.013 m；兩者皆開 0.012 m；Φ = 1 / 2 / 4 皆 0.011–0.013 m；`prior_adapt_tau` 0.5 / 1 / 2 s、`prior_adapt_c` 2 / 3 皆 0.011–0.012 m。

## 模擬場景（ROS 節點，輪速計 + IMU，預設 config）

| 場景 | 修改前 ATE (m) | 修改後 ATE (m) | 修改後終點誤差 (m) | 狀態 |
| --- | --- | --- | --- | --- |
| office | 0.0014 | 0.0014 | 0.0030 | OK |
| corridor（無特徵） | 0.0877 | 0.0877 | 0.2874 | DEGENERATE_AIDED 319 幀 |
| corridor_doors | 0.0112 | 0.0112 | 0.0375 | OK |
| open_hall | 0.0089 | 0.0087 | 0.0056 | OK |
| fast_rotation | 0.0017 | 0.0028 | 0.0017 | OK |
| low_rate_5hz | 0.0018 | 0.0018 | — | OK |

核心模擬評估（`hyflo_sim_eval`，seed 42 與 7，六種設定）：與 `sim_results_windows.md` 比較，所有場景、所有設定的 ATE 與終點誤差相同或小數第三位內的差異；純光達列逐位元相同；corridor 仍為 0.088 m（無特徵走廊仍使用輪速計）。**唯一可見的退化是 fast_rotation**（2.5 rad/s 旋轉）：ATE 約 0.002 → 0.003 m（ROS 節點 0.0017 → 0.0028 m），絕對值仍在 3 mm。原因未深究；懷疑是旋轉時輪速計角速度比例誤差（3%）造成較大的新息，被輕微降權。

## 注入偏差測試（核心模擬，輪速計角速度偏差 −0.1 rad/s，約 7σ）

| 場景（輪速計 + IMU） | 無保護 ATE (m) | 有保護 ATE (m) |
| --- | --- | --- |
| open_hall | 5.29 | 0.012 |
| corridor_doors | 0.007 | 0.002 |
| corridor（無特徵） | 0.086 | 0.086 |
| 其他 5 個場景 | 0.002–0.005 | 0.002–0.005 |

只用輪速計時 open_hall 無保護為 4.96 m，有保護 0.017 m；corridor 為 0.084 → 0.083 m。單元測試（`tests/test_robust_prior.cpp`）涵蓋：open_hall 在 −0.10 與 +0.15 rad/s 偏差、有 / 無 IMU 下 ATE < 0.1 m 且先驗權重確實下降；corridor 在偏差下 ATE < 0.3 m 且遠優於純光達（9.6 m），即仍使用輪速計；無偏差時不劣化。Windows（MinGW）與 Linux 皆 15 個測試全過。

## 限制與誠實說明

- 真實資料仍只有 IILABS 這一條序列（全向底盤）；差速機器人的非完整約束與穩健化的交互作用只在模擬中檢驗。
- 偏差檢定是啟發式（EMA + 門檻 3σ），沒有對所有輪速計失效型態（例如隨速度變化的比例誤差、短暫打滑）做系統性測試；超出的情形會退回逐幀 DCS 降權。
- 走廊（退化方向）的保護依賴 M5 的特徵值判斷，並在 λ_deg 到 4·λ_deg 之間漸入；沒有調整過 4 這個係數。
- 偏差 −0.1 rad/s 的走廊中，修改前後差異很小，但在調參過程中曾出現「輪速計縱向速度被誤判為離群值」使 ATE 變成 4.6 m 的版本（已由第 21 項修正）；若日後改動退化判斷，需要重跑 `wheel_yaw_bias_keeps_wheel_for_corridor_axis`。
- `fast_rotation` 的小幅退化見上。

---

# 與 RF2O 對標（2026-10-19）

**來源：** `https://github.com/MAPIRlab/rf2o_laser_odometry` 的 `ros2` 分支（`git clone --depth 1`，344 KB，commit `b38c68e`），放在 WSL 的 `~/rf2o_ws`，`colcon build` 成功。以預設演算法參數執行，只改節點參數：`publish_tf=false`、`init_pose_from_topic=""`、`freq` 如下。RF2O 只吃光達（沒有輪速計 / IMU 輸入），所以對照的是 HyFLO 的**純光達**與**完整**兩種設定。回放流程與前面相同（1× 即時、獨立 domain、`-d 6`、`odom_logger.py` 記錄、`eval_traj.py` 評估）。

## 結果

| 場景 | RF2O ATE (m) | RF2O RPE (%) | RF2O 終點誤差 (m) | HyFLO 純光達 ATE (m) | HyFLO 輪速計+IMU ATE (m) |
| --- | --- | --- | --- | --- | --- |
| IILABS slippage（40 Hz，`freq`=40） | 3.451 | 51.7 | 0.30 | 0.0134 | 0.0117 |
| IILABS slippage（`freq`=100） | 3.460 | 51.9 | 0.30 | — | — |
| office | 0.214 | 1.78 | 0.80 | 0.004 | 0.0014 |
| corridor（無特徵） | 4.520 | 98.8 | 14.75 | 8.98（核心模擬） | 0.0877 |
| corridor_doors | 0.062 | 1.90 | 0.40 | 0.004 | 0.0112 |
| open_hall | 0.290 | 5.59 | 1.13 | 0.006 | 0.0087 |
| fast_rotation | 0.445 | 20.6 | 5.33 | 0.030 | 0.0028 |
| low_rate_5hz | 0.240 | 1.42 | 0.76 | 0.010 | 0.0018 |

模擬場景的 `freq` = 20（RF2O 官方 launch 的預設，掃描為 10 Hz；low_rate 為 5 Hz）。HyFLO 純光達欄來自 `hyflo_sim_eval`（seed 42），輪速計 + IMU 欄來自 ROS 節點回放。

## 觀察

- **精度：** 每個場景 HyFLO 都明顯較準，例如 IILABS 純光達 0.0134 vs 3.45 m、office 0.004 vs 0.214 m。RF2O 在 IILABS 沿路徑只估到約 7 m（真值 18.6 m），位移被低估；終點誤差只有 0.3 m 是因為回程也被低估、剛好接近原點，ATE 才是有意義的指標。節點紀錄有 213 次「Eigensolver couldn't find a solution」。
- **無特徵走廊：** RF2O 與所有純光達方法一樣沒有縱向資訊（4.52 m、RPE 98.8%）；HyFLO 因為退化時用輪速計先驗而得 0.088 m。
- **fast_rotation：** RF2O 0.445 m、RPE 20.6%，HyFLO 純光達 0.030 m，完整 0.003 m（HyFLO 有去畸變與先驗）。
- **`freq` 不是原因：** IILABS 把 `freq` 從 40 提高到 100，結果相同（3.451 → 3.460 m）。
- **不同之處（這比較不是同一條件）：** HyFLO 純光達使用局部地圖與自適應門檻，RF2O 是逐幀配準，這正是兩者差異的來源，同時 HyFLO 有 `enable_icp=false` 的 flow-only 模式（IILABS 純光達 0.0865 m，比 RF2O 的 3.45 m 好很多），表示 HyFLO 的 M3（range flow）本身也比 RF2O 這份實作好。這與「實作細節」有關：HyFLO 的 flow 有折線重取樣、每次迭代重新 warp、去畸變，穩健尺度的算法也不同（MAD，RF2O 用平均絕對差）。兩者都有由粗到細的多層金字塔（RF2O 5 層、HyFLO 預設 4 層），所以金字塔不是差異。我沒有逐項消融，因此不能說差距主要來自哪一項。

## 限制

- RF2O 用預設演算法參數，沒有針對 Hokuyo UST-10LX 或 IILABS 調參；調參可能縮小差距，但我沒有做。
- RF2O 的 ROS 2 節點依 `rclcpp::Rate(freq)` 以固定頻率處理最新一筆掃描，掃描時間戳與處理時間不完全對齊；也有初始位姿用零四元數（`w=0`）的實作細節。我沒有確認這些是否影響結果。
- 每個設定只跑一次；只比較 ATE / RPE / 終點誤差，沒有比較耗時。
