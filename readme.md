# IMU Heading 标定模块使用指南

## 简介

IMU 航向角（Heading）标定工具，用于计算 IMU 坐标系相对于车辆基座坐标系（base）的偏航角（Yaw）安装偏差。支持四种标定方法，其中方法 3 和方法 4 为新增的基于加速度计的标定方法，无需 GPS 轨迹数据。

![imu_heading](./images/imu_heading.png)

---

## 环境依赖

- **CMake** >= 3.5
- **Eigen3**
- **jsoncpp**
- **C++14**

---

## 编译

```bash
cd imu_heading/auto_calib
mkdir -p build && cd build
cmake .. && make
```

编译产物：
- 静态库：`lib/librec_parser.a`
- 可执行文件：`bin/run_imu_heading`

---

## 使用方法

```bash
./bin/run_imu_heading <method_id> <data_dir>
```

### 四种标定方法

| method_id | 方法名称 | 输入文件 | 说明 |
|:---------:|---------|----------|------|
| 1 | 直线行驶法 | `novatel-utm.csv` | 车辆沿直线行驶，用 RANSAC 拟合轨迹线，对比 GNSS 航向角计算偏航偏差 |
| 2 | 任意行驶法 | `novatel-utm.csv` | 自由驾驶，通过 LineCluster 聚类提取直线段，加权平均计算偏航偏差 |
| **3** | **加速度偏航标定** | `imu-raw.csv` | 基于 IMU 加速度计数据，用静止均值估计水平面，从运动加速度计算 base→IMU 偏航角 |
| **4** | **重力对齐加速度偏航标定** | `imu-raw.csv` | 在方法 3 基础上，用重力矢量构建水平坐标系（gravity-aligned），更加鲁棒 |

### 运行示例

```bash
# 方法 1：直线行驶标定
./bin/run_imu_heading 1 ./data

# 方法 2：任意行驶标定
./bin/run_imu_heading 2 ./data

# 方法 3：加速度偏航标定（新增）
./bin/run_imu_heading 3 ./data

# 方法 4：重力对齐加速度偏航标定（新增）
./bin/run_imu_heading 4 ./data
```

### 输出结果

标定结果保存在 `<data_dir>/calibration/imu_heading.csv`：

```csv
roll_offset_degree,pitch_offset_degree,yaw_offset_degree,roll_offset_rad,pitch_offset_rad,yaw_offset_rad
-0.583853,0.310852,0.476561,-0.010190,0.005425,0.008318
```

---

## 输入数据格式

### 方法 1、2 输入：`novatel-utm.csv`

NovAtel GPS 接收机输出的 UTM 坐标系数据：

```csv
gps_time,x,y,z,ve(m/3),vn(m/s),vu(m/s),roll(rad),pitch(rad),yaw(rad)
2020-10-13-16-03-08-029,11723345.529519,3123918.419629,16.632183,0.613949,-0.610014,...
```

| 字段 | 说明 | 单位 |
|------|------|------|
| gps_time | GPS 时间戳 | - |
| x, y, z | UTM 坐标 | m |
| ve, vn, vu | 东/北/天方向速度 | m/s |
| roll, pitch, yaw | GNSS 输出的姿态角 | rad |

### 方法 3、4 输入：`imu-raw.csv`

原始 IMU 数据 + CAN 车速信号（从 MCAP 录制数据中提取）：

```csv
timestamp,ax,ay,az,gx,gy,gz,vehicle_speed
```

| 字段 | 说明 | 单位 | 来源 |
|------|------|------|------|
| timestamp | 时间戳 | - | IMU |
| ax, ay, az | 三轴加速度计读数 | m/s² | IMU |
| gx, gy, gz | 三轴陀螺仪读数 | rad/s | IMU |
| vehicle_speed | 车辆纵向车速（前进为正，后退为负） | m/s | CAN 总线 |

> **说明**：`vehicle_speed` 列填入 CAN 总线车速原始值，代码中 `ClassifyMotionDirection()` 用 ±0.5 m/s 阈值自动分类为前进(1)/静止(0)/后退(-1)。**不要填加速度值**——匀速行驶时加速度为 0，会被误判为静止，导致数据丢失。**也不需要预计算符号**——直接填入车速原值即可。

---

## Docker 环境

### 镜像信息

| 项目 | 详情 |
|------|------|
| 镜像名 | `opencalib_ros2:base_v1` |
| 基础系统 | Ubuntu 24.04 (Noble Numbat) |
| ROS 版本 | ROS2 Jazzy |
| 大小 | 1.79 GB |
| 工作目录 | `/workspace` |

### 镜像构建过程

```
ubuntu:24.04
  → 安装 ROS2 Jazzy (ros-core → ros-base)
  → 安装 colcon 构建工具链
  → 安装依赖库:
    - libeigen3-dev (Eigen3 线性代数)
    - libceres-dev (Ceres 非线性优化)
    - libgoogle-glog-dev / libgflags-dev (日志与配置)
    - libatlas-base-dev / libsuitesparse-dev (矩阵运算)
    - build-essential, cmake (编译工具)
```

### 容器配置

| 容器名 | 镜像 | 状态 |
|--------|------|------|
| `calib_env_base` | `opencalib_ros2:base_v1` | 运行中 |

挂载卷映射：

| 宿主机路径 | 容器内路径 | 用途 |
|-----------|-----------|------|
| `~/Desktop/sensor_calib/SensorsCalibration` | `/workspace/SensorsCalibration` | 项目代码 |
| `~/Desktop/imu_base_ws/data` | `/workspace/data` | 标定数据 |
| `/tmp/.X11-unix` | `/tmp/.X11-unix` | GUI 显示 |

### 常用 Docker 命令

```bash
# 进入容器
docker exec -it calib_env_base bash

# 启动容器（如果已停止）
docker start calib_env_base

# 查看容器状态
docker ps -a | grep calib_env_base

# 查看镜像
docker images | grep opencalib_ros2
```

---

## 改进与优化内容

### 新增：Method 3 — 加速度偏航标定

**原理**：利用 IMU 加速度计数据，在静止时段计算加速度计均值（估计水平面），在运动时段提取水平加速度分量，通过 `atan2(ay, ax)` 计算 base→IMU 的偏航角。

**算法流程**：
1. 扫描全部 IMU 数据，识别静止时段（`motion_direction == 0` 且 gyro 范数 < 0.05 rad/s）
2. 计算静止时段加速度计均值 `acc_static_mean`（用于去除重力分量）
3. 对每个运动样本（`motion_direction != 0`），计算线性加速度 `linear_acc = acc_raw - acc_static_mean`
4. 取水平分量 `(linear_acc.x, linear_acc.y)` 计算 `yaw = atan2(ay, ax)`
5. 对后退样本（`motion_direction < 0`）做 180° 翻转：`yaw = NormalizeAngle(yaw + π)`
6. 使用圆形均值（CircularMean）聚合所有样本
7. 输出 `yaw_imu_to_base = -yaw_base_to_imu`

**关键参数**：

| 参数 | 默认值 | 说明 |
|------|--------|------|
| `kMinStaticSampleNum` | 1000 | 最小静止样本数（1s @ 1000Hz） |
| `kMinMovingSampleNum` | 1000 | 最小运动样本数 |
| `kMinHorizontalAccel` | 0.25 m/s² | 最小水平加速度 |
| `kMaxHorizontalAccel` | 2.0 m/s² | 最大水平加速度 |
| `kMaxGyroNorm` | 0.05 rad/s | 最大陀螺仪范数（静止判定） |
| `kMaxDirectionDiffRad` | 2° | 正负加速度方向一致性阈值 |
| `kMaxYawStdRad` | 3° | 偏航角标准差上限 |

### 新增：Method 4 — 重力对齐加速度偏航标定

**与 Method 3 的区别**：Method 3 直接用 `(ax, ay)` 作为水平分量，要求 IMU 安装接近水平。Method 4 用重力矢量构建水平坐标系，将线性加速度投影到真实水平面上，适用于 IMU 安装角度较大的场景。

**核心改进**：
1. 用静止加速度均值 `acc_static_mean` 作为重力方向（垂直轴）
2. 构建正交水平坐标系 `(horizontal_x, horizontal_y)`
3. 将线性加速度投影到水平面：`horizontal_acc = (linear_acc·horizontal_x, linear_acc·horizontal_y)`
4. 后续计算与 Method 3 一致

### 改动文件清单

| 文件 | 改动内容 |
|------|---------|
| [imu_heading.hpp](auto_calib/include/imu_heading.hpp) | 新增 `AccelerationYawCalibration()`、`AccelerationYawCalibrationGravityAligned()`、`RunAccelerationYawCalibration()` 方法声明 |
| [imu_heading.cpp](auto_calib/src/imu_heading.cpp) | 新增约 200 行加速度偏航标定算法实现（含数据加载、静止检测、圆形统计、一致性校验等） |
| [run_imu_heading.cpp](auto_calib/src/run_imu_heading.cpp) | 支持 method 3/4，根据 method_id 自动选择输入文件（`novatel-utm.csv` 或 `imu-raw.csv`） |
| [CMakeLists.txt](auto_calib/CMakeLists.txt) | 移除不需要的 PCL/Boost 依赖 |

---

## 标定数据采集指南

### 方法 1、2 数据采集
标定车辆沿直线行驶，记录 IMU 和 GPS 数据（需要 NovAtel 接收机输出 UTM 坐标和姿态角）。

### 方法 3、4 数据采集

**运动激励要求**：车辆保持方向盘正中（直线），先静止约 2 秒，然后平缓加油前进，再平缓刹车减速（或倒车后退），确保前进和后退两段都有足够的加速度数据。

**MCAP 数据转换管线**：

```
MCAP 录制
  ├── IMU 数据 (ax, ay, az, gx, gy, gz)
  └── CAN 车速信号 (vehicle_speed, m/s)
          │
          ▼
     mcap → CSV 转换脚本
          │
          ▼
    imu-raw.csv:
    timestamp,ax,ay,az,gx,gy,gz,vehicle_speed
    （直接填入 CAN 车速原值，无需预处理）
          │
          ▼
    ClassifyMotionDirection() 用 ±0.5 m/s 阈值
    自动分类 → 前进(1) / 静止(0) / 后退(-1)
          │
          ▼
    RunAccelerationYawCalibration() 标定
```

**采集步骤**：
1. 车辆停在平地上，方向盘回正
2. 开始录制 IMU + CAN 车速
3. 保持静止 2~3 秒（用于重力估计）
4. 缓慢踩油门，直线加速到 10~15 km/h（加速度 0.3~1.5 m/s²，不要猛踩）
5. 松油门，轻踩刹车减速到停止
6. 停止录制
7. 用 mcap 转换脚本提取 IMU 数据和 CAN 车速，生成 `imu-raw.csv`

---

## 相关论文

[OpenCalib: A Multi-sensor Calibration Toolbox for Autonomous Driving](https://arxiv.org/abs/2205.14087)