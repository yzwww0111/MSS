# 专题二：学习型模型预测控制（Learning-Based / Neural / Data-Driven MPC）

> 所属总库：[00_Master_Control_Literature_Review.md](../00_Master_Control_Literature_Review.md) | BibTeX：[references.bib](../06_BibTeX_Database/references.bib)

本专题收录 **6 篇** 机器人与控制领域最具代表性的学习型 MPC 顶刊论文，厘清“物理标称模型 + 机器学习残差动力学”的技术演进脉络。

---

## 1. 核心文献速览

| # | BibTeX Key | 作者与年份 | 期刊 | 核心方法与性能突破 |
| :-: | :--- | :--- | :--- | :--- |
| 1 | `Hewing2020LearningMPC` | Hewing, Wabersich, Menner & Zeilinger (2020) | *Annu. Rev. Control Robot. Auton. Syst.* 3, 269–296 | 顶刊综述：划分学习型 MPC 三大范式（学动力学、学代价/参数、MPC 安全滤波器） |
| 2 | `Brunke2022SafeLearning` | Brunke, Greeff, Hall, Yuan, Zhou, Panerati & Schoellig (2022) | *Annu. Rev. Control Robot. Auton. Syst.* 5, 411–444 | 统一控制理论与安全强化学习（Safe RL）的约束认证语言体系 |
| 3 | `Kabzan2019Racing` | Kabzan, Hewing, Liniger & Zeilinger (2019) | *IEEE RA-L* 4(4), 3363–3370 | 标称赛车模型 + 在线稀疏高斯过程（GP）残差学习 + NMPC，圈速提升 10% |
| 4 | `Torrente2021DataDriven` | Torrente, Kaufmann, Föhn & Scaramuzza (2021) | *IEEE RA-L* 6(2), 3769–3776 | 四旋翼稀疏 GP 气动阻力残差 + RTI-SQP NMPC，高速跟踪误差降低 70% |
| 5 | `Salzmann2023NeuralMPC` | Salzmann, Kaufmann, Arrizabalaga et al. (2023) | *IEEE RA-L* 8(4), 2397–2404 | Real-Time Neural-MPC：嵌入式 50 Hz 集成深度神经网络动力学，误差降低 82% |
| 6 | `Grandia2023Perceptive` | Grandia, Jenelten, Yang, Farshidian & Hutter (2023) | *IEEE T-RO* 39(5), 3402–3421 | 复杂扰动下高维非线性机器人的实时感知-规划-控制一体化 NMPC |

---

## 2. 技术对比与本论文的创新演进

- **为何采用混合建模 $x_{k+1} = f_{\mathrm{nom}}(x_k, u_k) + g_{\mathrm{learn}}(x_k)$？**
  `Hewing2020LearningMPC` 与 `Torrente2021DataDriven` 均证明：直接端到端学习完整非线性动力学需要海量样本且外推极不安全；保留物理标称模型（本文的 Capytaine 6-DOF BlueROV2 模型）仅学习**残差动力学**可大幅提升样本效率与泛化安全性。
- **为何本文选用“在线投影 RBFNN”替代 GP-MPC 或离线 Deep Neural-MPC？**
  1. 相比 `Kabzan2019Racing` / `Torrente2021DataDriven` 的 GP-MPC：GP 推理需矩阵求逆（$O(N^2\text{--}N^3)$）且难以实时跟踪突发阵风/高频海浪；轻量级 16 节点 RBFNN 单步仅需 $O(L)$ 向量内积，且可直接导出严格的连续/离散 Lyapunov 权重更新律。
  2. 相比 `Salzmann2023NeuralMPC` 的离线深网：离线模型无法在线适应水下作业时突发的挂载浮力偏移（$+0.8\,\text{N}$）、海流转向或水动力摄动；本文的在线自适应 RBFNN 无需离线预训练即可在运行中实时收敛。
