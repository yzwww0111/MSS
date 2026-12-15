# 论文导读与投稿指南（中文导览）

> **英文手稿源文件**：[main.tex](./01_LaTeX_Source/main.tex) | **参考文献库**：[references.bib](./01_LaTeX_Source/references.bib) | **矢量图目录**：[01_LaTeX_Source/figures/](./01_LaTeX_Source/figures/) | **高清 PNG 图集**：[02_Figures_HighRes_PNG/](./02_Figures_HighRes_PNG/)

## 一、论文题目与拟投高影响因子期刊建议
- **英文题目**：*Online RBFNN-Enhanced Nonlinear Model Predictive Control for 3-D Path Following of an Over-Actuated BlueROV2 under Ocean Currents, Wave Loads, and Hydrodynamic Uncertainties*
- **中文译题**：海流、波浪载荷与水动力不确定性下过驱动 BlueROV2 三维路径跟踪的在线 RBFNN 增强型非线性模型预测控制
- **推荐目标 SCI 期刊（一区 Top / 高影响因子）**：
  1. ***Ocean Engineering***（Elsevier，中科院一区 Top，IF ~4.6）——最契合本仓库 Fossen (2025) 功率等效 Capytaine 模型与水下机器人控制方向。
  2. ***IEEE Journal of Oceanic Engineering (IEEE JOE)***（IEEE，海洋工程顶刊，IF ~4.1）——高度重视严格 Lyapunov 证明与高保真六自由度波流验证。
  3. ***Control Engineering Practice***（IFAC/Elsevier，中科院二区/Top，IF ~5.4）——高度重视 20 Hz 实时迭代 RTI-SQP 可行性与真实推进器物理约束。
  4. ***IEEE Transactions on Industrial Electronics (IEEE TIE)***（中科院一区 Top，IF ~7.5）——若后续补充水池实物实验或硬件在环（HIL）验证，可直接冲击该刊。

## 二、论文核心创新结构速览
1. **物理-学习混合预测建模（Section 2 & 3.1）**
   - 保留 MSS-Capytaine 功率等效 6-DOF 标称水动力模型，仅将水动力参数摄动（$+25\%$ 附加质量、$+30\%$ 阻尼、$+0.8\,\text{N}$ 浮力偏移）、未知 3-D 时变海流以及 JONSWAP 一阶/二阶方向波浪力统一归并到加速度空间集总扰动 $\mathbf{d}(\mathbf{x}, t)$。
   - 设计**速度预测观测器 + 在线投影高斯 RBFNN 学习器**（$\sigma$-修正防漂移 + Frobenius 范数球投影），避免对噪声加速度直接求导；在预测时域内动态沿预测状态 $\mathbf{z}_{j|k}$ 评估 $\hat{\mathbf{d}}(\mathbf{x}_{j|k}) = \hat{\mathbf{W}}_k^T \boldsymbol{\Phi}(\mathbf{z}_{j|k}) + \mathbf{K}_r \tilde{\boldsymbol{\nu}}_k$，同时捕获**状态相关非线性水动力残差**与**高频波浪/突流瞬态**。
2. **控制与六推进器分配一体化 RTI-SQP NMPC（Section 3.2）**
   - 直接将 6 个 Blue Robotics T200 推进器的独立推力 $\mathbf{f}_T \in [\mathbf{f}_{\min}, \mathbf{f}_{\max}]^6$ 作为优化决策变量，内置非对称正反向推力-转速物理饱和盒式约束与推力变化率惩罚，搭配离散代数 Riccati 方程（DARE）终端代价 $\mathbf{P}_f$。
   - 采用**凝聚 Gauss-Newton RTI-SQP + 无工具箱 FISTA 加速投影梯度箱式 QP 求解器**，平均单步计算耗时约 $3.6\,\text{ms}$，远低于 $50\,\text{ms}$（20 Hz）实时采样周期。
3. **双定理严格稳定性证明（Section 4）**
   - **Theorem 1（在线 RBFNN 一致最终有界性 UUB）**：构造联合速度误差与权重误差的二次型 Lyapunov 函数 $V_L(\tilde{\boldsymbol{\nu}}, \tilde{\mathbf{W}})$，利用迹循环恒等式精确抵消交叉项，证明残差估计误差指数收敛至紧致球 $\bar{\delta}_{\mathrm{LB}}$。
   - **Theorem 2（闭环递推可行性与输入到状态实用稳定性 ISpS）**：基于移位热启动与局部 DARE 终端反馈构造可行候选序列，证明最优值函数 $J_k^*$ 满足 ISS-Lyapunov 下降不等式，且稳态跟踪误差球半径随 $\bar{\delta}_{\mathrm{LB}} \ll \bar{d}_{\mathrm{nom}}$ 显著收缩。

## 三、Overleaf 一键编译说明
1. 将整个 `Intelligent Control Theory/02_Paper_Manuscript/01_LaTeX_Source/` 文件夹（包含 `main.tex`、`references.bib` 和 `figures/` 下的全部 `.pdf` 矢量图）打包为 `.zip` 上传至 [Overleaf](https://www.overleaf.com/)。
2. 编译器选择 `pdfLaTeX`，点击 **Recompile** 即可生成完整排版 PDF。
3. 若需按目标期刊官方模板排版（如 Elsevier `elsarticle` 或 `IEEEtran`），只需替换 `\documentclass` 与作者栏格式，正文所有公式、定理、表格与矢量图均可零修改复用。
