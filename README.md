# HyFLO：Hybrid Flow + Local-map Odometry

HyFLO 是 Apache License 2.0 授權的 2D 光達里程計 C++17 函式庫。它以密集 range flow 做快速粗配準，以局部地圖 point-to-line 配準抑制漂移，並內建退化偵測、輪速計與 IMU 融合、共變異數輸出。

- 實作依據：「HyFLO 2D 光達里程計演算法規格書」v0.1，以及其第 14 節列出的公開文獻。
- 核心函式庫只依賴 C++17 標準函式庫，不依賴 ROS。
- 與規格的所有差異見 [docs/spec_deviations.md](docs/spec_deviations.md)，數學推導見 [docs/derivations.md](docs/derivations.md)。

## 目錄

| 路徑 | 內容 |
| --- | --- |
| `include/hyflo/`、`src/` | 核心函式庫：M1 `preprocess`、M2 `motion_prior`、M3 `range_flow`、M4 `local_map` 與 `registration`、M5 `degeneracy`、M6/M7 與總管線 `odometry` |
| `sim/` | 合成測試用的 2D 模擬器（射線投射、掃描運動畸變、輪速計與陀螺儀雜訊）與軌跡指標 |
| `tests/` | 單元測試（規格 13.1），不依賴外部測試框架 |
| `tools/sim_eval.cpp` | 合成場景評估（規格 13.3–13.4） |
| `tools/run_log.cpp` | 對文字記錄檔執行 HyFLO（`hyflo_run`） |
| `tools/*.py` | CARMEN 轉檔、ATE/RPE 評估、Freiburg relations 評估（只用 Python 標準函式庫） |

## 建置

**Windows（MinGW g++，不需 CMake）**

```bash
powershell -ExecutionPolicy Bypass -File build_windows.ps1
```

產出 `build\hyflo_tests.exe`、`build\hyflo_sim_eval.exe`、`build\hyflo_run.exe`。

**Linux / Raspberry Pi（CMake）**

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
```

```bash
cmake --build build -j4
```

```bash
ctest --test-dir build --output-on-failure
```

`CMakeLists.txt` 尚未在實機上驗證過（開發機沒有 CMake）。第一次在樹莓派上建置時請回報結果。

## 使用方式

```cpp
#include "hyflo/odometry.hpp"

hyflo::Params p;
p.r_min = 0.15;  p.r_max = 12.0;  p.sigma_r = 0.01;   // 依光達規格
p.T_BL = hyflo::SE2(0.10, 0.0, 0.0);                  // 光達在本體系的位姿
hyflo::Odometry odo(p);

// 依時間順序送入；輪速計與 IMU 為選配
odo.addWheel({t, vx, vy, wz});
odo.addImu({t, wz});

hyflo::LaserScan scan;  // t_start、t_end、angle_min、angle_increment、ranges
hyflo::OdometryOutput out;
if (odo.processScan(scan, &out)) {
  // out.pose、out.pose_cov、out.delta、out.delta_cov、out.twist、out.status、out.diag
}
```

外部融合（例如 robot_localization）建議使用增量 `delta` 與 `delta_cov`（規格 11.2）。

### 記錄檔格式（`hyflo_run`）

```
SCAN  t_start t_end angle_min angle_increment n r_0 ... r_{n-1}   (nan = 無回波)
WHEEL t vx vy wz
IMU   t wz
PARAM key value        (只能放在檔案開頭)
```

```bash
build/hyflo_run log.txt traj.txt --diag --param r_max=12
```

## 評估

```bash
build/hyflo_sim_eval
```

會跑 8 個合成場景，每個場景比較 6 種設定（純輪速計、純 range flow、HyFLO 各種感測器組合）。最近一次的結果見 [docs/sim_results_windows.md](docs/sim_results_windows.md)。

### 圖表報告（`plot_report.py`）

產生單一 HTML 檔，不需網路：每個場景有平面路線圖（牆面、參考軌跡與估計路線疊圖）、位置誤差隨時間圖（對數刻度），滑鼠移上去兩張圖會連動顯示同一時刻的位置與誤差，下方附全部設定的指標表。支援亮色與暗色模式。

```bash
build/hyflo_sim_eval --csv out/sim
```

```bash
python tools/plot_report.py --sim out/sim -o out/hyflo_sim_report.html
```

資料集或實機記錄（最多畫 3 條路線，其餘只列在表格中；沒有參考軌跡時只畫路線）：

```bash
python tools/plot_report.py --traj "HyFLO=intel_traj.txt" --traj "wheel=intel_wheel.txt" --title "Intel lab" -o out/intel_report.html
```

有參考軌跡時加上 `--ref reference.txt`；有牆面資料時加上 `--map walls.csv`（每行 `x0,y0,x1,y1`）。估計路線的起點會對齊參考軌跡，但不做最佳化對齊，所以圖上看到的就是累積漂移。

公開資料集（規格 13.2）的流程：

```bash
python tools/carmen_to_hyflo.py intel.clf intel.txt --fov-deg 180 --max-range 50
```

```bash
build/hyflo_run intel.txt intel_traj.txt
```

```bash
python tools/eval_relations.py intel.relations intel_traj.txt
```

有參考軌跡檔時改用 `python tools/eval_traj.py reference.txt intel_traj.txt`。

## 實作狀態（規格 13.6 里程碑）

| 里程碑 | 內容 | 狀態 |
| --- | --- | --- |
| P1 | M1 + M4 + M7 | 已完成；合成資料驗收通過 |
| P2 | M2 + M5 | 已完成；走廊退化標記 59/59 幀，NEES 穩態 1.6、首幀 3.1 |
| P3 | M3 + M6 | 已完成；快速旋轉與 5 Hz 場景通過 |
| P4 | model-to-frame（`flow_model_to_frame`）與 correlative 重新初始化（`csm_enable`） | 已實作，預設關閉；合成資料中與 P3 精度相當、耗時多約 40% |

ROS 2 節點（規格 11.3）在 [ros2/hyflo_ros](ros2/hyflo_ros/README.md)，支援 Humble 與 Jazzy，已在 WSL（Ubuntu 24.04、ROS 2 Jazzy）編譯並以 bag 回放驗證，與原版 RF2O 的實測比較也已完成，結果見 [docs/ros2_wsl_validation.md](docs/ros2_wsl_validation.md)。

尚未完成：ROS 2 實機測試、樹莓派效能量測、更多公開資料集的評估（目前只有 IILABS 3D 的一條序列）、以實測資料校準 γ_cov。

## 授權

Apache License 2.0，全文見 [LICENSE](LICENSE)，著作權聲明見 [NOTICE](NOTICE)。`NOTICE` 中的著作權人欄位 `[COMPANY NAME]` 請填入公司正式名稱。
