# hyflo_ros：HyFLO 的 ROS 2 節點

把 HyFLO 2D 光達里程計包成 ROS 2 節點。支援 **ROS 2 Humble**（Ubuntu 22.04）與 **ROS 2 Jazzy**（Ubuntu 24.04），兩者使用同一份原始碼。

輪速計與 IMU 是在 HyFLO **內部**融合的（以運動先驗的形式進入每一幀的最佳化），用 `config/hyflo.yaml` 的 `use_wheel`、`use_imu` 開關。輸出的 `/hyflo/odom` 就是融合後的結果。

> 狀態：已在 **ROS 2 Jazzy**（Ubuntu 24.04）編譯並測試成功，結果見 [docs/ros2_wsl_validation.md](../../docs/ros2_wsl_validation.md)。**Humble** 目前沒有測試紀錄。部署到新機器時，請依下方「部署後檢查」逐項確認。

## 安裝

套件會直接編譯上兩層目錄的 HyFLO 核心（`hyflo/include`、`hyflo/src`），所以請用符號連結把套件放進 workspace，不要把整個 `hyflo/` 放進 `src/`（它的根目錄本身也是 CMake 專案，colcon 可能會把它當成另一個套件）。

```bash
mkdir -p ~/ros2_ws/src
```

```bash
ln -s ~/hyflo/ros2/hyflo_ros ~/ros2_ws/src/hyflo_ros
```

```bash
source /opt/ros/humble/setup.bash
```

（Jazzy 改成 `source /opt/ros/jazzy/setup.bash`）

```bash
cd ~/ros2_ws && rosdep install --from-paths src --ignore-src -y
```

```bash
colcon build --packages-select hyflo_ros --cmake-args -DCMAKE_BUILD_TYPE=Release
```

```bash
source ~/ros2_ws/install/setup.bash
```

核心不在預設位置時，加上 `--cmake-args -DHYFLO_CORE_DIR=/path/to/hyflo`。交叉編譯時加上 `-DHYFLO_NATIVE=OFF`（預設會以 `-march=native` 針對目前這台機器最佳化）。

## 執行

```bash
ros2 launch hyflo_ros hyflo.launch.py
```

使用自己的設定檔：

```bash
ros2 launch hyflo_ros hyflo.launch.py config:=/path/to/my_hyflo.yaml
```

回放 rosbag 時：

```bash
ros2 launch hyflo_ros hyflo.launch.py use_sim_time:=true
```

```bash
ros2 bag play my_bag --clock
```

## 介面

| 方向 | 預設名稱 | 型別 | 說明 |
| --- | --- | --- | --- |
| 訂閱 | `/scan` | sensor_msgs/LaserScan | 必要 |
| 訂閱 | `/wheel/odom` | nav_msgs/Odometry | `use_wheel: true` 時；使用 twist（base_link 座標系） |
| 訂閱 | `/imu` | sensor_msgs/Imu | `use_imu: true` 時；只用 `angular_velocity`，偏差由 HyFLO 自行估計 |
| 發布 | `/hyflo/odom` | nav_msgs/Odometry | 位姿、速度與共變異數（x、y、yaw 有效，其餘填 `unused_covariance`） |
| 發布 | `/hyflo/status` | diagnostic_msgs/DiagnosticArray | 每幀狀態、退化旗標、內點比例、各模組耗時 |
| 發布 | `/hyflo/local_map` | sensor_msgs/PointCloud2 | `publish_local_map: true` 時，除錯用 |
| TF | `odom → base_link` | | `publish_tf: true` 時 |
| 服務 | `~/reset` | std_srvs/Trigger | 清空地圖並重新初始化 |

`/hyflo/status` 的等級：OK = INITIALIZING / OK / DEGENERATE_AIDED；WARN = DEGENERATE / FLOW_ONLY / PRIOR_ONLY；ERROR = RESET。

## 必須確認的設定

1. **TF**：節點從 TF 讀取 `base_link → 光達 frame`（以及 `base_link → IMU frame`）。若機器人沒有發布，可以先用 static transform：

   ```bash
   ros2 run tf2_ros static_transform_publisher --x 0.10 --y 0 --z 0.20 --yaw 0 --frame-id base_link --child-frame-id laser
   ```

   光達倒裝時會自動偵測並鏡像處理。等待 `tf_wait_timeout` 秒仍沒有 TF 時，改用 `lidar_x / lidar_y / lidar_yaw` 參數。
2. **掃描時間戳**：HyFLO 用 `time_increment` 推算每道光束的時間來校正運動畸變。驅動程式若把時間戳打在**最後一道**光束，請設 `scan_stamp_at_end: true`。不確定時，看機器人原地快速旋轉時牆面是否變形，或兩種設定各試一次。`time_increment` 為 0 時改用 `scan_time` 推算（`assume_sweep_if_no_time_increment`）。
3. **輪速計**：`nav_msgs/Odometry` 的 twist 應該在 `base_link` 座標系（REP 105）。驅動只發布位姿、twist 全為 0 時，設 `wheel_twist_from_pose: true`。
4. **`hyflo.sigma_r`**：設成光達的距離雜訊（RPLIDAR 類約 0.01–0.02 m）。
5. **時鐘**：光達、輪速計、IMU 必須使用同一個時鐘。節點會等待輪速計／IMU 的時間追上掃描結束時刻，最多 `max_sensor_wait` 秒。

## 與 robot_localization 一起使用

`/hyflo/odom` 已經包含輪速計與 IMU。若再把同一份輪速計／IMU 送進 EKF，同一份資訊會被計算兩次，共變異數會過度樂觀。兩種正確做法：

- 只把 `/hyflo/odom` 送進 EKF，並設 `publish_tf: false`，讓 EKF 發布 `odom → base_link`。
- 或讓 HyFLO 只用光達（`use_wheel: false`、`use_imu: false`），輪速計與 IMU 交給 EKF；此時 `/hyflo/odom` 建議用 differential 模式融合。

## 部署後檢查

1. `ros2 topic hz /hyflo/odom` 應接近光達頻率。
2. `ros2 topic echo /hyflo/status` 的 `message` 大多為 `OK`；`time_total_ms` 為每幀耗時。
3. RViz：Fixed Frame 設 `odom`，加入 LaserScan、Odometry（`/hyflo/odom`）與 `/hyflo/local_map`（需開 `publish_local_map`）。原地旋轉一圈，掃描應與地圖重合。
4. 閉環測試：地上貼膠帶標記起點，繞一圈回到原點，比較終點誤差。

記錄軌跡並產生路線比較報告：

```bash
ros2 run hyflo_ros odom_logger.py --ros-args -p topics:="['/hyflo/odom', '/wheel/odom']" -p out_dir:=/tmp/hyflo_run
```

```bash
python3 ~/hyflo/tools/plot_report.py --traj "HyFLO=/tmp/hyflo_run/hyflo_odom.txt" --traj "wheel=/tmp/hyflo_run/wheel_odom.txt" --title "loop test" -o /tmp/hyflo_run/report.html
```

## 全部參數

見 [config/hyflo.yaml](config/hyflo.yaml)；`hyflo.*` 底下的演算法參數對應 `hyflo/include/hyflo/params.hpp`，未列在 yaml 中的也都可以設定（名稱相同）。
