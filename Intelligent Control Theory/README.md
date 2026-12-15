# Intelligent Control Theory — 智能控制理论文献库、SCI 论文与 BlueROV2 仿真复现包

本目录系统收纳了面向 **BlueROV2 六自由度水下航行器三维轨迹跟踪智能控制（非线性模型预测控制 NMPC + 在线学习型智能控制）** 的全套科研资产，按 **文献库 → 论文手稿 → 仿真代码 → 实验数据** 四大模块进行细致分类，便于日常文献归档、Overleaf 论文投稿与本地 MATLAB R2026a 一键复现。

---

## 目录精细分类总览

```text
Intelligent Control Theory/
├── README.md                                                        # 本总览与使用指南
│
├── 01_Literature_Collection/                                        # 【一】高质量控制类顶刊文献库（28 篇）
│   ├── 00_Master_Control_Literature_Review.md                       #   总综述、横向对比矩阵与研究空白总结
│   ├── 01_NMPC_Stability_and_RTI/
│   │   └── NMPC_Foundations_Notes.md                                #   专题 1：NMPC 稳定性、ISS 与 RTI-SQP（5 篇）
│   ├── 02_Learning_Based_and_Neural_MPC/
│   │   └── Learning_MPC_Notes.md                                    #   专题 2：学习型 MPC / GP-MPC / Neural-MPC（6 篇）
│   ├── 03_Underwater_Vehicle_MPC/
│   │   └── AUV_ROV_MPC_Notes.md                                     #   专题 3：水下航行器 (AUV/ROV) 约束 MPC（6 篇）
│   ├── 04_Disturbance_Observer_and_Adaptive_NN/
│   │   └── DOB_ESO_RBFNN_Notes.md                                   #   专题 4：ADRC/ESO 与 RBFNN/RL 自适应控制（7 篇）
│   ├── 05_Marine_Modeling_and_ALOS_Guidance/
│   │   └── Hydrodynamics_ALOS_Notes.md                              #   专题 5：Capytaine 功率等效建模与 ALOS 制导（4 篇）
│   └── 06_BibTeX_Database/
│       └── references.bib                                           #   28 篇 100% 核验标准 SCI BibTeX 数据库
│
├── 02_Paper_Manuscript/                                             # 【二】高影响因子 SCI 论文完整手稿
│   ├── 00_Paper_Overview_CN.md                                      #   中文论文导读、定理速览与目标期刊投稿建议
│   ├── 01_LaTeX_Source/                                             #   Overleaf 一键编译目录（可直接打包上传）
│   │   ├── main.tex                                                 #     英文 SCI 完整 LaTeX 手稿
│   │   ├── references.bib                                           #     论文引用 BibTeX
│   │   └── figures/                                                 #     6 组发表级矢量图 (.pdf)
│   └── 02_Figures_HighRes_PNG/                                      #   6 组 300 DPI 高清图 (.png，便于 Word/PPT 展示)
│
├── 03_Simulation_Code/                                              # 【三】高保真 6-DOF BlueROV2 对比仿真代码
│   ├── 01_MATLAB_R2026a/                                            #   本地 MATLAB R2026a 零工具箱一键复现包
│   │   ├── run_all_benchmarks.m                                     #     主运行脚本（场景 1 & 2 四控制器对比）
│   │   ├── controllers/
│   │   │   └── rti_nmpc_step.m                                      #     RTI-SQP 约束 NMPC + FISTA 箱式 QP 求解器
│   │   └── observers_and_learners/
│   │       ├── rbfnn_disturbance_learner.m                          #     Lyapunov 在线投影 RBFNN 残差学习器
│   │       └── eso_disturbance_observer.m                           #     对比基线：二阶线性 ESO
│   └── 02_Python_Benchmark/
│       └── run_bluerov2_lbnmpc_benchmark.py                         #   Python 高保真复现与论文自动出图脚本
│
└── 04_Experimental_Data/                                            # 【四】真实仿真定量评估数据
    └── results_summary.json                                         #   场景 1 & 2 四控制器精确 RMSE/IAE/能耗/耗时
```

---

## 快速使用指南

### 1. 本地 MATLAB R2026a 一键运行 4 控制器对比实验
在仓库根目录打开 MATLAB，运行：
```matlab
addpath(genpath(fullfile(pwd, 'Intelligent Control Theory', '03_Simulation_Code', '01_MATLAB_R2026a')));
results = run_all_benchmarks();
```

### 2. Overleaf 一键编译论文 PDF
将 `Intelligent Control Theory/02_Paper_Manuscript/01_LaTeX_Source/` 文件夹打包为 `.zip` 直接上传至 Overleaf，编译器选择 `pdfLaTeX` 即可导出完整排版论文 PDF。

### 3. 查阅与扩展文献库
- 总览全部 28 篇文献与对比矩阵：[00_Master_Control_Literature_Review.md](./01_Literature_Collection/00_Master_Control_Literature_Review.md)
- 按子方向精读专题笔记：进入 `01_Literature_Collection/01_*` ~ `05_*` 对应子文件夹，后续新读论文可按专题直接归档并追加至 `06_BibTeX_Database/references.bib`。
