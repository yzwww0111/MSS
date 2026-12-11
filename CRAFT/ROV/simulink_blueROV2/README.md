# BlueROV2 纯 Simulink 仿真流程（适配 MATLAB R2026a）

本目录基于 [`CRAFT/ROV/SIMblueROV2.m`](../SIMblueROV2.m) 与 [`CRAFT/ROV/models/blueROV2.m`](../models/blueROV2.m)，采用 **100% 原生 Simulink 矩阵/张量基础模块**（零 `MATLAB Function` 包装、零额外工具箱依赖）构建完整闭环仿真流程及各分模块独立测试模型。

---

## 一、顶层 5 大模块架构（`SIMblueROV2_System.slx`）

| 模块 | 采样率 | 内部核心功能 | 预留接口（输入 → 输出） |
|---|---|---|---|
| **1. `Guidance`（制导）** | `0.05 s` | 梯形深度参考查表 + `ALOS_Guidance`（航路点切换与蟹角自适应）+ `LOS_Observer`（二阶临界阻尼滤波器 + 艏摇速率限幅） | `eta(6)` → `z_d, zdot_d, psi_d, r_d, y_e` |
| **2. `Controller`（控制器）** | `0.05 s` | `Depth_Heading_Control`（梯度下降深度控制 + 航向 PID）+ `Thrust_Allocation`（5 轴伪逆分配 + T200 双向二次推力反解与 RPM 限幅） | `z_d, zdot_d, psi_d, r_d, nu(6), eta(6), nu_c(6)` → `tau_ctrl(6), tau_cmd(6), rpm_cmd(6), rpm(6)` |
| **3. `Environment`（环境）** | 海流连续 / 波浪 `0.10 s` | `Ocean_Current`（3D 海流 NED→BODY 矩阵变换）+ `Wave_Disturbance`（3D 张量查表实现一阶波浪力 RAO + 二阶平均漂移力 RAO + 深度衰减 + 梯形遭遇相位累积） | `eta(6), nu(6)` → `nu_c(6), nu_c_dot(6), tau_wave1(6), tau_wave2(6)` |
| **4. `BlueROV2_Model`（模型）** | 连续 (`ode4`, `h=0.05s`) | 矩阵-向量形式 6 自由度动力学（`CRB_Term`, `CA_Term`, `Damping_Term`, `Kinematics_And_Restoring`）与运动学积分 | `tau_ext(6), nu_c(6), nu_c_dot(6)` → `nu(6), eta(6)` |
| **5. `Signal_Logging`（信号记录）** | `0.05 s` | 导出 45 列 `simdata_slx`（与原 `SIMblueROV2.m` 第 2~46 列完全对齐）+ 深度/航向/推进器实时 `Scope` | 10 路核心信号 → `simdata_slx` & `Scope` |

---

## 二、独立分模块测试模型（`testbenches/`）

每个功能模块均同步生成可脱离大系统单独运行的测试工程，内部调用与主系统**完全相同**的 `populate_*` 构建函数，仅替换为独立激励源：

- `testbenches/test_Guidance.slx`：输入合成北东曲线轨迹，独立验证深度曲线、航路点切换与 ALOS 滤波；
- `testbenches/test_Controller.slx`：输入阶跃深度/航向指令与固定状态反馈，独立验证深度梯度下降、航向 PID 及 T200 推力分配/限幅；
- `testbenches/test_Environment.slx`：输入深度渐变 + 姿态振荡轨迹，独立验证海流坐标变换、遭遇相位积分与波浪深度衰减；
- `testbenches/test_BlueROV2_Model.slx`：输入开环前推/垂荡阶跃 + 艏摇正弦力矩，独立验证 6 自由度动力学与运动学响应。

---

## 三、本地桌面克隆与一键验证步骤（MATLAB R2026a）

### 1. 在本地桌面创建文件夹并克隆分支

**Windows（PowerShell / Git Bash）**：
```powershell
mkdir "$HOME\Desktop\MSS_Simulink_BlueROV2"
cd "$HOME\Desktop\MSS_Simulink_BlueROV2"
git clone -b feat/simulink-bluerov2 https://github.com/yzwww0111/MSS.git .
```

**macOS / Linux**：
```bash
mkdir -p ~/Desktop/MSS_Simulink_BlueROV2 && cd ~/Desktop/MSS_Simulink_BlueROV2
git clone -b feat/simulink-bluerov2 https://github.com/yzwww0111/MSS.git .
```

### 2. 在 MATLAB R2026a 中一键生成并验证一致性

在 MATLAB 命令行依次运行：
```matlab
% 1) 添加 MSS 仓库路径（将路径替换为你的桌面目录）
addpath(genpath(fullfile(getenv('USERPROFILE'), 'Desktop', 'MSS_Simulink_BlueROV2')));
% (macOS/Linux 可改为: addpath(genpath('~/Desktop/MSS_Simulink_BlueROV2'));)

% 2) 一键生成顶层 SIMblueROV2_System.slx 及 4 个独立测试模型 test_*.slx
build_all_SIMblueROV2();

% 3) 自动运行 4 个独立分模块对比 + 250s 全闭环对比（打印误差并画叠加图）
report = verify_SIMblueROV2();
```

如需单独打开并运行某个分模块测试工程，例如：
```matlab
open_system('test_BlueROV2_Model');
```
