# 专题三：水下航行器（AUV / ROV）约束模型预测控制

> 所属总库：[00_Master_Control_Literature_Review.md](../00_Master_Control_Literature_Review.md) | BibTeX：[references.bib](../06_BibTeX_Database/references.bib)

本专题收录 **6 篇** 水下航行器与海洋机电系统约束 MPC 领域的代表性顶刊论文，明确水下约束预测控制的现有基准与未解难题。

---

## 1. 核心文献速览

| # | BibTeX Key | 作者与年份 | 期刊 | 核心方法与研究对象 |
| :-: | :--- | :--- | :--- | :--- |
| 1 | `Shen2018LMPC` | Shen, Shi & Buckham (2018) | *IEEE TIE* 65(7), 5796–5805 | Saab SeaEye Falcon AUV 轨迹跟踪 **Lyapunov-Based MPC (LMPC)**，将推力分配与推力饱和直接融入在线优化 |
| 2 | `Shen2020Distributed` | Shen & Shi (2020) | *Automatica* 115, 108863 | AUV 轨迹跟踪 NMPC 分布式并行求解架构，显著降低在线计算负担 |
| 3 | `Li2017Underactuated` | Li & Yan (2017) | *IEEE/ASME TMECH* 22(3), 1185–1194 | 带输入约束欠驱动 AUV 的递推可行与稳定模型预测镇定控制 |
| 4 | `Wei2021Formation` | Wei, Shen & Shi (2021) | *IEEE TSMC: Systems* 51(8), 5198–5208 | 外部扰动下多 AUV 分布式鲁棒 LMPC 协同编队跟踪 |
| 5 | `Yan2020DisturbedMPC` | Yan, Gong, Zhang & Wu (2020) | *Ocean Engineering* 217, 107884 | 外部海流扰动下 AUV 轨迹跟踪 MPC 设计与验证 |
| 6 | `Shi2017MarineSurvey` | Shi, Shen, Fang & Li (2017) | *IEEE/ASME TMECH* 22(3), 1121–1131 | 海洋机电系统（USV/AUV/ROV/滑翔机）先进控制权威综述 |

---

## 2. 本论文相对现有 AUV-MPC 工作的核心推进

1. **一体化 6 推进器非对称饱和建模**：借鉴 `Shen2018LMPC` 将推力分配嵌入优化的思想，本论文进一步纳入 Blue Robotics T200 的**正反向非对称二次推力-转速物理模型**（$k_+ = 0.01466 \ne k_- = 0.01169$）与降额限幅包络。
2. **补齐水动力模型失配与波浪载荷短板**：上述经典文献大多依赖标称简化水动力模型，对 $+25\%\text{--}30\%$ 附加质量/阻尼失配及真实 JONSWAP 方向波浪一阶/二阶 RAO 激励缺少在线学习型前瞻补偿；本论文通过在预测模型内动态评估在线 RBFNN 残差 $\hat{\mathbf{d}}(\mathbf{x}_{j|k})$，在严苛不确定场景下相对标称 NMPC 将三维跟踪误差降低 **29.2%**、航向误差降低 **87.4%**。
