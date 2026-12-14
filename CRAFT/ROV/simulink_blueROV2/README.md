# BlueROV2 纯 Simulink 仿真流程（适配 MATLAB R2026a）

本目录基于 [`CRAFT/ROV/SIMblueROV2.m`](../SIMblueROV2.m) 与 [`CRAFT/ROV/models/blueROV2.m`](../models/blueROV2.m)，采用 **100% 原生 Simulink 基础库与矩阵/张量模块**（零 `MATLAB Function` 包装、零额外工具箱依赖），实现完整闭环仿真及全套 1 级/2 级独立测试工程。

---

## 一、核心设计亮点

1. **精简 4 模块顶层 + 原生信号线记录（`logsout`）**：
   - 取消笨重的独立信号记录子系统，全部 14 路核心信号（`z_d`, `zdot_d`, `psi_d`, `r_d`, `y_e`, `tau_ctrl`, `tau_cmd`, `rpm_cmd`, `rpm`, `nu_c`, `tau_wave1`, `tau_wave2`, `nu`, `eta`）均通过 **Simulink Signal Logging** 直接记录到 `logsout`，可在 Simulation Data Inspector (SDI) 中一键查看。
   - 状态反馈（`nu`, `eta`）在 `BlueROV2_Model` 右侧通过独立 `Goto_nu` / `Goto_eta` 引出，并标注 **[状态观测器预留接入点]**，后续替换控制器或串联状态观测器无需重新理线。
2. **按理论公式分层（1 级 → 2 级 → 3 级）+ 全模块附公式注释**：
   - 尽量调用 Simulink 原生库模块（`Discrete-Time Integrator` 含内置饱和限幅、`Math Function (hypot/mod/exp/transpose)`、`Sqrt (signedSqrt)`、`Dot Product`、`n-D Lookup Table`、`Sum of Elements`、矩阵乘 `Matrix(K*u)` / `Matrix(*)`），大幅减少模块数量。
   - 每个 1 级、2 级、3 级子模块顶部均附有清晰数学公式注释。
3. **单个 `.slx` 直接打开即可运行**：
   - 每个 `.slx` 文件均配置了自定位 `PreLoadFcn` 与 `InitFcn` 回调：双击打开任意 `.slx`（包括主系统和所有 19 个测试工程）会自动查找并执行 `init_SIMblueROV2.m`，直接点击 **Run** 即可运行。
4. **全套独立测试模块（4 个 1 级 + 15 个 2 级）**：
   - 每个测试工程均调用与主系统完全一致的 `populate_*` 内部实现，并在画布顶部附带**理论公式与使用说明**。

---

## 二、理论分级目录与对应独立测试模块

| 1 级模块 | 2 级理论子模块 | 2 级独立测试工程 (`testbenches/level2/`) |
|---|---|---|
| **1. `Guidance`**<br>(`test_L1_Guidance.slx`) | `Depth_Reference`（梯形平滑深度轨迹） | `test_L2_Depth_Reference.slx` |
| | `ALOS_Guidance`（自适应视线制导 + 2D 矩阵旋转） | `test_L2_ALOS_Guidance.slx` |
| | `LOS_Observer`（二阶临界阻尼 LOS 观测器） | `test_L2_LOS_Observer.slx` |
| **2. `Controller`**<br>(`test_L1_Controller.slx`) | `Depth_Gradient_Controller`（梯度下降深度控制） | `test_L2_Depth_Gradient_Controller.slx` |
| | `Heading_PID_Controller`（航向 PID 控制） | `test_L2_Heading_PID_Controller.slx` |
| | `Thrust_Allocation`（5 轴伪逆 + T200 `signedSqrt`） | `test_L2_Thrust_Allocation.slx` |
| **3. `Environment`**<br>(`test_L1_Environment.slx`) | `Ocean_Current`（3D 海流 NED→BODY 变换） | `test_L2_Ocean_Current.slx` |
| | `Wave_Encounter_Kinematics`（遭遇频率/相位/衰减） | `test_L2_Wave_Encounter_Kinematics.slx` |
| | `Wave_Force_1stOrder_RAO`（一阶波浪力 3D 张量 RAO） | `test_L2_Wave_Force_1stOrder_RAO.slx` |
| | `Wave_Drift_2ndOrder_RAO`（二阶漂移力 3D 张量 RAO） | `test_L2_Wave_Drift_2ndOrder_RAO.slx` |
| **4. `BlueROV2_Model`**<br>(`test_L1_BlueROV2_Model.slx`) | `RigidBody_Coriolis_CRB`（刚体科氏项 $C_{RB}\nu_r$） | `test_L2_RigidBody_Coriolis_CRB.slx` |
| | `AddedMass_Coriolis_CA`（附加质量科氏项 $C_A\nu_r$） | `test_L2_AddedMass_Coriolis_CA.slx` |
| | `Hydrodynamic_Damping_D`（线性 + 二次旋转阻尼） | `test_L2_Hydrodynamic_Damping_D.slx` |
| | `Restoring_Forces_g`（静水恢复力/力矩 $g(\eta)$） | `test_L2_Restoring_Forces_g.slx` |
| | `Kinematics_6DOF`（6 自由度运动学 $\dot{\eta}=J(\eta)\nu$） | `test_L2_Kinematics_6DOF.slx` |

---

## 三、本地更新 / 克隆与一键验证（MATLAB R2026a）

若你之前已克隆到桌面文件夹，直接拉取最新更新即可：
```powershell
cd "$HOME\Desktop\MSS_Simulink_BlueROV2"
git pull origin feat/simulink-bluerov2
```

若是首次克隆：
```powershell
mkdir "$HOME\Desktop\MSS_Simulink_BlueROV2"
cd "$HOME\Desktop\MSS_Simulink_BlueROV2"
git clone -b feat/simulink-bluerov2 https://github.com/yzwww0111/MSS.git .
```

在 **MATLAB R2026a** 命令行运行：
```matlab
% 1) 添加路径（只需在首次生成 .slx 时执行；生成后双击任意 .slx 均可直接运行）
addpath(genpath(fullfile(getenv('USERPROFILE'), 'Desktop', 'MSS_Simulink_BlueROV2')));

% 2) 一键生成主模型 SIMblueROV2_System.slx + 4 个 1 级测试 + 15 个 2 级测试
build_all_SIMblueROV2();

% 3) 自动对比 4 个 1 级测试 + 15 个 2 级运行检查 + 250s 全闭环 (基于 logsout)
report = verify_SIMblueROV2();
```
