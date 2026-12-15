# 专题四：扰动观测器（DOB / ESO）与神经网络自适应智能控制

> 所属总库：[00_Master_Control_Literature_Review.md](../00_Master_Control_Literature_Review.md) | BibTeX：[references.bib](../06_BibTeX_Database/references.bib)

本专题收录 **7 篇** 抗干扰观测器（ADRC/ESO/DOB）与神经网络/滑模/强化学习自适应控制顶刊论文，为本论文 **Theorem 1（在线投影 RBFNN 的 UUB 证明）** 与 **ESO-NMPC 消融对比实验** 提供理论依据。

---

## 1. 核心文献速览

| # | BibTeX Key | 作者与年份 | 期刊 | 核心方法与贡献 |
| :-: | :--- | :--- | :--- | :--- |
| 1 | `Han2009ADRC` | Han (2009) | *IEEE TIE* 56(3), 900–906 | 自抗扰控制（ADRC）奠基论文：提出将内外不确定性统一归并为总扰动并用 ESO 实时估计 |
| 2 | `Chen2016DOBC` | Chen, Yang, Guo & Li (2016) | *IEEE TIE* 63(2), 1083–1095 | DOBC/ADRC 权威综述，给出观测器前馈与各类标称/优化控制器无静差复合的通用结构 |
| 3 | `Cui2017ESOISMC` | Cui, Chen, Yang & Chen (2017) | *IEEE TIE* 64(8), 6785–6795 | 水下机器人 ESO + 积分滑模抗干扰控制，有效消除未知扰动稳态静差 |
| 4 | `Narendra1990NN` | Narendra & Parthasarathy (1990) | *IEEE TNN* 1(1), 4–27 | 神经网络用于非线性动态系统在线辨识与控制的开山之作 |
| 5 | `Sanner1992Gaussian` | Sanner & Slotine (1992) | *IEEE TNN* 3(6), 837–863 | 高斯径向基函数网络（RBFNN）直接自适应控制，建立 Lyapunov 权重更新与 UUB 证明 |
| 6 | `Cui2017RLNN` | Cui, Yang, Li & Sharma (2017) | *IEEE TSMC: Systems* 47(6), 1019–1029 | 面向带执行器非线性 AUV 的 Critic-Action 双神经网络强化学习自适应跟踪控制 |
| 7 | `Qiao2019ITSMC` | Qiao & Zhang (2019) | *IEEE JOE* 44(1), 29–53 | UUV 双环积分终端滑模 + 自适应动态不确定性补偿 |

---

## 2. 消融实验核心洞察：为何在线 RBFNN-LB 显著优于线性 ESO？

在本论文的 6-DOF BlueROV2 严苛不确定场景（Scenario 2）实测中：
- **纯时间域线性 ESO**（`ESO-NMPC`）的 6-DOF 集总扰动估计 RMSE 为 `0.2879`；它在高频波浪激励下会引入观测器相位滞后并放大控制能耗，且无法感知预测时域内随航向 $\psi$ 和速度 $\boldsymbol{\nu}$ 变化的水动力残差。
- **本文在线投影 RBFNN + 速度创新学习器**（`LB-NMPC`）将 6-DOF 扰动估计 RMSE 降至 `0.0521`（相对 ESO 降低 **81.9%**！），同时在权重范数上严格保持一致最终有界（$\|\hat{\mathbf{W}}\|_F < 0.9 \ll \bar{W} = 9.0$），验证了 `Sanner1992Gaussian` 与 `Han2009ADRC` 思想融合进 NMPC 预测时域后的显著协同增益。
