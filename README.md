# imu_nav：纯惯性导航（Pure INS）

本仓库是一个基于 IMU 数据的**纯惯性导航（Strapdown INS）**C++ 实验工程，包含：

- 纯惯性机械编排（姿态/速度/位置）
- 静止粗对准（static coarse alignment）
- IMU 标定/补偿（加计/陀螺：零偏、比例因子，含加计交叉耦合项）
- 零速检测与零速更新（ZUPT，简化实现：静止阶段将速度置零）
- 配套 MATLAB 脚本用于轨迹绘制与误差分析

> 说明：这是一个“可跑通”的实验项目，默认假设你具备一定的惯导基础。工程当前以 **NED 导航坐标系**为核心表达（速度 `vel_n`、姿态 `Cb_n/Qb_n` 等）。

> 运行注意：程序使用大量**相对路径**（例如 `./config/pureImu.ini`、`./assets/...`），建议从仓库根目录运行可执行文件。

---

## 1. 目录结构

```
imu_nav/
├─ CMakeLists.txt
├─ config/
│  └─ pureImu.ini                # 配置文件
├─ src/
│  ├─ PureImu.cpp                # 主程序（演示入口）
│  ├─ IMU/
│  │  ├─ inerNav.h / inerNav.cpp  # 纯惯性机械编排、补偿、粗对准、ZUPT
│  │  ├─ fileLoader.h / .cpp      # IMU 数据读取（文本/二进制）
│  │  └─ filesaver.h / .cpp       # 导航结果保存
│  └─ COMMON/
│     ├─ Attitude.h / .cpp        # 欧拉角/四元数/方向余弦矩阵互转
│     ├─ const_info.h / .cpp      # GRS80 椭球、正常重力、常量
│     └─ MyTime.h                 # GPSTime
├─ external/
│  └─ simpleini/                  # ini 解析库
├─ assets.zip                     # 数据文件压缩包（见下方说明）
├─ assets/                        # 本地解压后得到（仓库默认不跟踪）
└─ plot-matlab/                   # MATLAB 绘图与对比脚本
```

---

## 2. 核心算法概览

核心实现位于 `src/IMU/inerNav.*`，其 INS 更新流程由 `InerNav::update()` 调度：

1. **速度更新** `velUpdate()`
   
   - 使用中间时刻量（两历元外推）构造 `pva_mid`（位置、速度）
   - 正常重力：`GRS80_G(lat, h)`
   - 地球自转与运输率：`wie_mid`、`wen_mid`
- 重力/科氏项补偿（代码中对应 `dv_gc`）：
   
     $$\Delta v_{gc} = \Big(g_n - (2\,\omega_{ie} + \omega_{en}) \times v_n\Big)\,\Delta t$$
   - 比力项（代码中对应 `dv_fb`/`dv_fn`）：
  - 使用双子样圆锥/划桨补偿形式（与实现一致）：
   
    $$\Delta v_{fb}=\Delta v_k+\tfrac12(\Delta\theta_k\times\Delta v_k)+\tfrac{1}{12}\Big(\Delta\theta_{k-1}\times\Delta v_k+\Delta v_{k-1}\times\Delta\theta_k\Big)$$
   
  - 通过 `Cb_n`（b→n）旋转到导航系，并做一阶小角度修正（实现中为 `I - 0.5*ssERM`）：
   
    $$\Delta v_{fn}=\big(I-\tfrac12\,ssERM\big)\,C_b^n\,\Delta v_{fb}$$
   
2. **位置更新** `blhUpdate()`
   - 以 `blh = [lat, lon, h]`（纬经高，纬经为 rad）积分更新
   - 曲率半径：`GRS80.Rm(lat)`、`GRS80.Rn(lat)`
   - 使用梯形积分（使用前后速度均值）

3. **姿态更新** `attitudeUpdate()`
   
- 机体系等效旋转矢量（代码中 `Abk1_k.EqualRotateVec`）：
   
  $$\Delta\theta_k = \Delta\theta_k^{imu} + \tfrac{1}{12}\,(\Delta\theta_{k-1}^{imu}\times\Delta\theta_{k}^{imu})$$
   
  （对应实现：`imu_cur.dangel + (1/12) * imu_pre.dangel × imu_cur.dangel`）
   
- 导航系等效旋转矢量（代码中 `Ank1_k.EqualRotateVec`）：
   
  $$\Delta\phi_n = -(\omega_{ie}+\omega_{en})\,\Delta t$$
   
- 四元数组合（实现中为四元数乘法链）：
   
     $$q_b^n(k)=q_{n(k-1)\to n(k)}\otimes q_b^n(k-1)\otimes q_{b(k-1)\to b(k)}$$
   - 更新 DCM 与欧拉角（ZYX）

### 2.1 传感器补偿与坐标约定

- 坐标系（代码注释与变量名直接体现）：
  - `n`：导航坐标系（**NED**，North-East-Down），`vel_n` 为 n 系速度
  - `b`：机体坐标系
  - `Cb_n`：方向余弦矩阵（**b → n**）
  - `Qb_n`：姿态四元数（**b → n**）
  - 欧拉角：`yaw/pitch/roll`，在 `COMMON/Attitude.*` 中按 **ZYX** 约定实现

- `InerNav::compensate(IMUData&, need_trans)` 会对 `dvel/dangel` 做标定补偿
  - 加计（实现为矩阵求逆乘法）：

    $$a_{comp}=(I+S_a+N_a)^{-1}(a-b_a)$$

  - 陀螺：

    $$\omega_{comp}=(I+S_g)^{-1}(\omega-b_g)$$
- 若 `need_trans=true`，会执行一个**轴变换**（代码注释写为 `ENU->NED`）：
  - `x' = y, y' = x, z' = -z`（对加计与陀螺一致）
  - 该变换通常与具体设备/日志坐标定义有关，请结原始数据确认。

> 单位提醒：`FileLoader` 会按 `ACC_SCALE/GYRO_SCALE` 将原始计数转换为物理量，且在某些格式分支里会额外做角度单位转换（例如 `#RAWIMUA` 分支对陀螺比例因子乘 `π/180`）。如果你替换数据源，建议首先核对：
> - `dvel` 是否为 **速度增量**（m/s）
> - `dangel` 是否为 **角增量**（建议为 rad）

### 2.2 静止粗对准（Static coarse alignment）

`InerNav::staticCoarseAlign(lat, imudata, pva)`：

- 根据重力向量与地球自转向量在导航系的理论方向（`gn`、`wie_n`），以及 IMU 测得的比力/角速度方向（`gb`、`wieb`），构造姿态矩阵：
  - `Cb_n = A * B`
- 然后从 `Cb_n` 反解欧拉角并转为四元数。

### 2.3 零速检测与 ZUPT（简化）

- 零速检测：`InerNav::isZeroVel()`
- 零速检测：`InerNav::isZeroVel()`（代码用加速度模长与角速度模长阈值判断）

  $$\big|\|a\|-9.806\big|<\texttt{STATIC_THRESHOLD_ACCEL}$$
  $$\|\omega\|<\texttt{STATIC_THRESHOLD_GYRO}$$
- ZUPT 更新：`update_with_zupt()`
  - **直接将 `vel_n = 0`**，再进行位置/姿态更新
  - 这不是完整的滤波式 ZUPT（无误差状态/协方差），但可用于抑制漂移做演示。

---

## 3. 构建与运行

### 3.1 依赖

- C++11 编译器
- CMake（`CMakeLists.txt`：`cmake_minimum_required(VERSION 3.16)`）
- [Eigen3](https://eigen.tuxfamily.org/)（头文件库）

本项目会优先使用系统已安装的 Eigen3（`find_package(Eigen3 CONFIG)`）。如果你的环境未安装 Eigen3，请在配置阶段显式指定头文件路径：

```bash
cmake -S . -B build -DEIGEN3_INCLUDE_DIR=/path/to/eigen
```

其中 `EIGEN3_INCLUDE_DIR` 应当指向包含 `Eigen/Dense` 的目录。

### 3.2 编译

在仓库根目录（以下为常见 CMake 构建方式）：

```bash
cmake -S . -B build
cmake --build build --config Release
```

可执行文件默认输出到 `build/bin/`（将构建产物留在构建目录，避免污染仓库）。

### 3.3 运行演示

运行 `PureImu` 后会出现交互菜单（见 `src/PureImu.cpp`）：

```text
--------------------------------
please chooic demo:
1. demarcate demo
2. align demo
3. pure imu simulate demo
4. pure imu real data demo
5. pure imu real data with zupt demo
if you want to exit, please input -1
--------------------------------
enter your choice (1-5):
```

执行方式示例：

- Windows：`bin\PureImu.exe`
- Linux/macOS：`./bin/PureImu`

1. demarcate demo（标定演示）
2. align demo（静止粗对准演示）
3. pure imu simulate demo（示例二进制数据）
4. pure imu real data demo（实测数据）
5. pure imu real data with zupt demo（实测 + ZUPT）

配置文件：`config/pureImu.ini`

- 示例二进制数据：`assets/pure_imu/IMU.bin` → 输出 `assets/results/sim_res.ASC`
- 实测数据：`assets/pure_imu/group33.ASC` → 输出 `assets/results/pure_imu_group33.ASC`
- 实测+ZUPT：输出 `assets/results/pure_imu_group33_zupt.ASC`

---

## 数据文件（assets）获取方式

由于 `assets/` 下包含单文件超过 100MB 的数据（GitHub 普通 Git 无法直接上传），本仓库仅上传 `assets.zip`。

使用方法：

1. 从仓库根目录解压：

   - Windows（PowerShell）：
     ```powershell
     Expand-Archive -Path .\assets.zip -DestinationPath .\
     ```
   - Linux/macOS：
     ```bash
     unzip assets.zip
     ```

2. 解压后应得到 `./assets/` 目录（程序使用相对路径读取）。

文件校验（可选）：

- `assets.zip` SHA256：`5BCFF2FF673DDA8A649244F82AF534B6AF0F20BF672041AF12FF1469B95FB4CA`

---

## 4. 输入/输出数据格式

### 4.1 IMU 文本输入（示例：NovAtel RAWIMU）

`FileLoader` 支持读取包含 `IMU` 字段的文本行，并根据首字段区分：

- `%RAWIMUSA`
- `%RAWIMUSXA`
- `#RAWIMUA`

解析后填充 `IMUData`：

- `gpstime.week`、`gpstime.sow`
- `frq`（由调用方传入）
- `dvel`、`dangel`（按型号选择比例因子 `ACC_SCALE/GYRO_SCALE`）

其中 `type`（IMU 型号/格式）在代码注释中给出：

- `0`：星网宇达 XW-7681
- `1`：Novatel SPAN-100C
- `2`：CI-1230

> 注意：在 `#RAWIMUA` 分支中，代码将陀螺比例因子额外乘以 `π/180`（deg→rad）。

### 4.2 IMU 二进制输入

当 `FileLoader(filename, true)` 时读取二进制结构：

```c
struct BinaryIMURecord {
  double time;
  double gyro[3];
  double accel[3];
};
```

对应示例文件：`assets/pure_imu/IMU.bin`。

### 4.3 导航结果输出（CSV/ASC）

`FileSaver::saveSingleInT()` 输出列为：

```
week, sow,
lat_deg, lon_deg, h_m,
vn, ve, vd,
roll_deg, pitch_deg, yaw_deg
```

（速度为 NED 系，`vd` 向下为正；姿态欧拉角为 ZYX 定义，单位度。）

---

## 5. MATLAB 绘图与对比

位于 `plot-matlab/`：

- `compare.m`：读取参考与结果并调用绘图
- `plot_NED.m`：轨迹绘制（内部将 LLA 转到局部 ENU/NED 用于可视化；具体见脚本实现）
- `plot_error.m`：误差统计与误差曲线
- `Read_simu_ref.m`：读取示例参考二进制 `assets/results/PureINS.bin`

---

## 6. 已知限制

- 纯惯性解算不可避免会漂移；本仓库的 ZUPT 为简化实现，仅适用于确实静止的片段。
- 粗对准 `staticCoarseAlign` 依赖静止段 IMU 平均观测与已知纬度；不包含外部辅助时，航向可观性有限。

---

## 7. 引用与参考

本仓库实现细节参考了常见 Strapdown INS 机械编排公式（重力、地球自转/运输率、圆锥与划桨补偿等）。建议进一步阅读：

- Titterton & Weston, *Strapdown Inertial Navigation Technology*
- Groves, *Principles of GNSS, Inertial, and Multisensor Integrated Navigation Systems*

---

## 8. License

本项目代码使用 MIT License，详见 [LICENSE](./LICENSE)。

> 注意：`external/` 下第三方代码与 `assets/` 数据/图片如包含各自许可证或分发限制，请遵循其原始授权条款。
