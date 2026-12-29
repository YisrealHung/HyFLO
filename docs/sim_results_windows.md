# 模擬評估結果（Windows 開發機）

以 `build\hyflo_sim_eval.exe`（seed 42）產生。電腦：本機 Windows 11、MinGW GCC 9.2 32 位元、`-O2 -msse2`、單執行緒。
所有數字都是**合成資料**：場景、雜訊模型與參考軌跡都由 `sim/simulator.cpp` 產生，只用於驗證實作正確性與相對比較，不代表實機精度。

- 「flow only」是 HyFLO 關閉 M4 的消融模式（純 range flow 逐幀配準，概念上接近 RF2O），不是 RF2O 本身。
- 「failure」為 FLOW_ONLY、PRIOR_ONLY、RESET 狀態的幀數比例。
- 走廊（無特徵）在只用光達時，縱向在物理上不可觀測：99.7% 的幀被正確標為 DEGENERATE，誤差大是預期結果。

### office (basic accuracy; rplidar 720 beams 10 Hz; 945 scans)

| configuration | ATE (m) | RPE (%) | heading (deg/100 m) | end error (m) | failure (%) | degenerate (%) | mean (ms) | p99 (ms) | M1/M3/M4 (ms) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| wheel dead reckoning | 1.387 | 5.99 | 79.4 | 4.981 | - | - | - | - | - |
| flow only (frame-to-frame) | 0.051 | 0.35 | 2.4 | 0.138 | 0.0 | 0.0 | 2.27 | 4.04 | 0.6/1.7/0.0 |
| HyFLO lidar only | 0.004 | 0.05 | 0.5 | 0.008 | 0.0 | 0.0 | 4.69 | 7.96 | 0.6/1.7/2.2 |
| HyFLO + wheel | 0.001 | 0.03 | 0.3 | 0.004 | 0.0 | 0.0 | 4.45 | 8.15 | 0.7/1.8/1.8 |
| HyFLO + wheel + IMU | 0.001 | 0.03 | 0.2 | 0.004 | 0.0 | 0.0 | 4.25 | 9.06 | 0.7/1.7/1.7 |
| HyFLO + wheel + IMU + P4 | 0.001 | 0.03 | 0.2 | 0.004 | 0.0 | 0.0 | 6.28 | 15.57 | 0.7/2.7/2.7 |

### corridor (degeneracy (featureless); rplidar 720 beams 10 Hz; 320 scans)

| configuration | ATE (m) | RPE (%) | heading (deg/100 m) | end error (m) | failure (%) | degenerate (%) | mean (ms) | p99 (ms) | M1/M3/M4 (ms) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| wheel dead reckoning | 0.124 | 4.03 | 54.9 | 1.139 | - | - | - | - | - |
| flow only (frame-to-frame) | 31.125 | 678.57 | 0.8 | 102.905 | 0.0 | 0.0 | 2.47 | 4.32 | 0.7/1.8/0.0 |
| HyFLO lidar only | 8.980 | 132.92 | 0.4 | 24.389 | 0.0 | 99.7 | 5.53 | 7.94 | 0.7/1.8/3.0 |
| HyFLO + wheel | 0.088 | 1.90 | 0.2 | 0.287 | 0.0 | 99.7 | 3.41 | 6.00 | 0.7/1.5/1.0 |
| HyFLO + wheel + IMU | 0.088 | 1.89 | 0.2 | 0.287 | 0.0 | 99.7 | 3.48 | 5.29 | 0.7/1.6/1.1 |
| HyFLO + wheel + IMU + P4 | 0.088 | 1.89 | 0.2 | 0.287 | 0.0 | 99.7 | 3.89 | 6.01 | 0.7/1.9/1.1 |

### corridor_doors (corridor with door recesses; rplidar 720 beams 10 Hz; 320 scans)

| configuration | ATE (m) | RPE (%) | heading (deg/100 m) | end error (m) | failure (%) | degenerate (%) | mean (ms) | p99 (ms) | M1/M3/M4 (ms) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| wheel dead reckoning | 0.135 | 4.45 | 60.4 | 1.231 | - | - | - | - | - |
| flow only (frame-to-frame) | 0.015 | 0.28 | 0.7 | 0.026 | 0.0 | 0.0 | 2.85 | 5.00 | 0.7/2.1/0.0 |
| HyFLO lidar only | 0.004 | 0.06 | 0.1 | 0.002 | 0.0 | 0.0 | 4.34 | 10.00 | 0.7/2.0/1.5 |
| HyFLO + wheel | 0.008 | 0.18 | 0.3 | 0.028 | 0.0 | 0.0 | 3.40 | 5.59 | 0.6/1.6/1.0 |
| HyFLO + wheel + IMU | 0.013 | 0.27 | 0.3 | 0.042 | 0.0 | 0.0 | 3.41 | 5.09 | 0.7/1.6/1.0 |
| HyFLO + wheel + IMU + P4 | 0.012 | 0.26 | 0.3 | 0.041 | 0.0 | 0.0 | 3.79 | 5.53 | 0.7/1.9/1.1 |

### open_hall (few returns (fallback); rplidar 720 beams 10 Hz; 648 scans)

| configuration | ATE (m) | RPE (%) | heading (deg/100 m) | end error (m) | failure (%) | degenerate (%) | mean (ms) | p99 (ms) | M1/M3/M4 (ms) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| wheel dead reckoning | 0.564 | 7.81 | 114.8 | 1.881 | - | - | - | - | - |
| flow only (frame-to-frame) | 3.709 | 78.01 | 1652.8 | 2.801 | 97.1 | 0.0 | 0.38 | 2.05 | 0.1/0.3/0.0 |
| HyFLO lidar only | 0.006 | 0.07 | 0.5 | 0.012 | 0.0 | 0.0 | 0.62 | 2.51 | 0.1/0.3/0.2 |
| HyFLO + wheel | 0.009 | 0.15 | 0.6 | 0.005 | 0.0 | 0.0 | 0.56 | 2.55 | 0.1/0.3/0.2 |
| HyFLO + wheel + IMU | 0.009 | 0.15 | 0.6 | 0.005 | 0.0 | 0.0 | 0.55 | 2.54 | 0.1/0.3/0.1 |
| HyFLO + wheel + IMU + P4 | 0.009 | 0.16 | 0.6 | 0.006 | 0.0 | 0.0 | 0.63 | 2.55 | 0.1/0.4/0.1 |

### office_people (moving people; rplidar 720 beams 10 Hz; 945 scans)

| configuration | ATE (m) | RPE (%) | heading (deg/100 m) | end error (m) | failure (%) | degenerate (%) | mean (ms) | p99 (ms) | M1/M3/M4 (ms) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| wheel dead reckoning | 1.395 | 5.93 | 78.9 | 5.007 | - | - | - | - | - |
| flow only (frame-to-frame) | 0.075 | 0.36 | 3.7 | 0.276 | 0.0 | 0.0 | 2.32 | 4.14 | 0.6/1.7/0.0 |
| HyFLO lidar only | 0.004 | 0.05 | 0.6 | 0.008 | 0.0 | 0.0 | 4.86 | 8.12 | 0.6/1.7/2.3 |
| HyFLO + wheel | 0.001 | 0.04 | 0.3 | 0.003 | 0.0 | 0.0 | 4.34 | 7.76 | 0.6/1.7/1.8 |
| HyFLO + wheel + IMU | 0.001 | 0.03 | 0.2 | 0.003 | 0.0 | 0.0 | 4.29 | 7.11 | 0.6/1.7/1.8 |
| HyFLO + wheel + IMU + P4 | 0.001 | 0.03 | 0.2 | 0.003 | 0.0 | 0.0 | 6.41 | 10.52 | 0.7/3.1/2.4 |

### fast_rotation (deskew, 2.5 rad/s spins; rplidar 720 beams 10 Hz; 375 scans)

| configuration | ATE (m) | RPE (%) | heading (deg/100 m) | end error (m) | failure (%) | degenerate (%) | mean (ms) | p99 (ms) | M1/M3/M4 (ms) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| wheel dead reckoning | 0.149 | 10.06 | 73.0 | 2.709 | - | - | - | - | - |
| flow only (frame-to-frame) | 0.062 | 3.11 | 29.0 | 0.216 | 0.0 | 0.0 | 2.35 | 4.10 | 0.6/1.7/0.0 |
| HyFLO lidar only | 0.030 | 1.51 | 14.1 | 0.002 | 2.1 | 0.0 | 5.60 | 8.87 | 0.6/1.7/3.2 |
| HyFLO + wheel | 0.003 | 0.16 | 1.5 | 0.002 | 0.0 | 0.0 | 4.29 | 6.53 | 0.7/1.5/2.0 |
| HyFLO + wheel + IMU | 0.002 | 0.10 | 0.8 | 0.001 | 0.0 | 0.0 | 4.34 | 6.94 | 0.7/1.5/2.0 |
| HyFLO + wheel + IMU + P4 | 0.002 | 0.08 | 0.7 | 0.002 | 0.0 | 0.0 | 6.08 | 8.80 | 0.7/2.5/2.7 |

### low_rate_5hz (large inter-scan motion; rplidar 720 beams 5 Hz; 472 scans)

| configuration | ATE (m) | RPE (%) | heading (deg/100 m) | end error (m) | failure (%) | degenerate (%) | mean (ms) | p99 (ms) | M1/M3/M4 (ms) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| wheel dead reckoning | 1.415 | 6.01 | 79.6 | 5.087 | - | - | - | - | - |
| flow only (frame-to-frame) | 0.117 | 0.56 | 6.9 | 0.422 | 0.0 | 0.0 | 2.30 | 4.57 | 0.5/1.8/0.0 |
| HyFLO lidar only | 0.010 | 0.15 | 1.8 | 0.053 | 0.0 | 0.0 | 5.16 | 8.80 | 0.7/1.8/2.5 |
| HyFLO + wheel | 0.002 | 0.06 | 0.5 | 0.002 | 0.0 | 0.0 | 5.05 | 8.43 | 0.7/1.9/2.3 |
| HyFLO + wheel + IMU | 0.002 | 0.05 | 0.3 | 0.002 | 0.0 | 0.0 | 4.41 | 7.06 | 0.6/1.7/1.9 |
| HyFLO + wheel + IMU + P4 | 0.002 | 0.05 | 0.3 | 0.002 | 0.0 | 0.0 | 6.71 | 16.30 | 0.7/2.8/3.0 |

### office_hokuyo (1081 beams at 40 Hz (cost); hokuyo 1081 beams 40 Hz; 3782 scans)

| configuration | ATE (m) | RPE (%) | heading (deg/100 m) | end error (m) | failure (%) | degenerate (%) | mean (ms) | p99 (ms) | M1/M3/M4 (ms) |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| wheel dead reckoning | 1.395 | 6.05 | 80.2 | 5.014 | - | - | - | - | - |
| flow only (frame-to-frame) | 0.093 | 0.55 | 4.3 | 0.320 | 0.0 | 0.0 | 2.83 | 5.05 | 0.9/1.9/0.0 |
| HyFLO lidar only | 0.001 | 0.02 | 0.1 | 0.002 | 0.0 | 0.0 | 5.09 | 8.13 | 0.9/1.8/2.2 |
| HyFLO + wheel | 0.002 | 0.03 | 0.2 | 0.005 | 0.0 | 0.0 | 4.16 | 6.52 | 0.9/1.6/1.5 |
| HyFLO + wheel + IMU | 0.002 | 0.02 | 0.1 | 0.004 | 0.0 | 0.0 | 4.26 | 6.79 | 0.9/1.5/1.7 |
| HyFLO + wheel + IMU + P4 | 0.002 | 0.02 | 0.1 | 0.004 | 0.0 | 0.0 | 5.51 | 9.02 | 1.0/2.3/2.1 |

