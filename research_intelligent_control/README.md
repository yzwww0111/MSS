# Intelligent Control Research Package for BlueROV2 (MSS)

本目录收录了面向 **BlueROV2 六自由度水下航行器三维轨迹跟踪智能控制（非线性模型预测控制 NMPC + 在线学习型智能控制）** 的完整科研资产，包含**顶刊控制文献精选库**、**高影响因子 SCI 风格完整 LaTeX 论文手稿**以及**可直接运行的 Python / MATLAB R2026a 复现代码与发表级高清图表**。

---

## 目录结构

```text
research_intelligent_control/
├── README.md                                  # 本说明文档
├── literature/
│   ├── Control_Literature_Collection.md       # 28 篇控制与海洋机器人顶刊文献精选、公式拆解与研究空白分析
│   └── references.bib                         # 100% 核验过的标准 BibTeX 文献库
├── paper/
│   ├── main.tex                               # 英文 SCI 高影响因子期刊完整 LaTeX 手稿（Elsevier/Ocean Engineering & IEEE 通用格式）
│   ├── references.bib                         # 论文引用 BibTeX 数据库
│   └── figures/                               # 真实仿真生成的 6 组发表级矢量图（.pdf + 300 DPI .png）
└── code/
    ├── python_sim/
    │   ├── run_bluerov2_lbnmpc_benchmark.py   # 100% 加载 MSS blueROV2.mat 运行 4 控制器对比仿真并自动出图
    │   └── results_summary.json               # 真实仿真定量评估指标（与论文表格严格一致）
    └── matlab/
        ├── run_all_benchmarks.m               # 本地 MATLAB R2026a 一键运行 4 控制器对比并出图
        ├── rti_nmpc_step.m                    # 实时迭代 RTI-SQP 约束 NMPC 求解器（含 6-T200 推力盒式约束）
        ├── rbfnn_disturbance_learner.m        # Lyapunov 稳定的在线投影 RBFNN 残差动力学与扰动学习器
        └── eso_disturbance_observer.m         # 对比基线：二阶线性扩张状态观测器（ESO）
```

---

## 快速复现指南

### 1. 在本地 MATLAB R2026a 中一键复现全部对比实验
在仓库根目录打开 MATLAB，运行：
```matlab
addpath(genpath(fullfile(pwd, 'research_intelligent_control', 'code', 'matlab')));
results = run_all_benchmarks();
```
> 无需 Optimization Toolbox 或 Model Predictive Control Toolbox！`rti_nmpc_step.m` 内置纯矩阵 FISTA 加速投影梯度箱式 QP 求解器与无工具箱 Riccati 终端权矩阵迭代，直接调用 `CRAFT/ROV/models/blueROV2.m` 及 `LIBRARY/` 即可运行。

### 2. 编译 LaTeX 论文手稿
可将 `research_intelligent_control/paper/` 整个文件夹上传至 **Overleaf**，或本地使用 TeX Live / MiKTeX 编译：
```bash
cd research_intelligent_control/paper
pdflatex main.tex
bibtex main
pdflatex main.tex
pdflatex main.tex
```
