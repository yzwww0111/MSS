# 专题一：非线性模型预测控制（NMPC）稳定性、ISS 与实时迭代求解

> 所属总库：[00_Master_Control_Literature_Review.md](../00_Master_Control_Literature_Review.md) | BibTeX：[references.bib](../06_BibTeX_Database/references.bib)

本专题收录 **5 篇** 奠基性 NMPC 理论与实时算法文献，构成本论文 **Theorem 2（递推可行性与 ISpS 稳定性）** 与 **RTI-SQP 毫秒级求解器** 的理论支柱。

---

## 1. 核心文献速览

| # | BibTeX Key | 作者与年份 | 期刊 / 出版社 | 核心贡献与理论定位 |
| :-: | :--- | :--- | :--- | :--- |
| 1 | `Mayne2000Constrained` | Mayne, Rawlings, Rao & Scokaert (2000) | *Automatica* 36(6), 789–814 | 确立约束 MPC 稳定性的三大标准要素（终端代价 $V_f$、终端集 $\mathcal{X}_f$、局部控制律 $\kappa_f$） |
| 2 | `Mayne2014MPC` | Mayne (2014) | *Automatica* 50(12), 2967–2986 | 系统总结鲁棒 Tube-MPC、随机 MPC、经济 MPC 与嵌入式实时 MPC 前沿方向 |
| 3 | `Rawlings2017MPC` | Rawlings, Mayne & Diehl (2017) | *Nob Hill Publishing* (2nd Ed.) | MPC 权威参考教材：非线性稳定性、次优 MPC、MHE 与 ISS 理论 |
| 4 | `Diehl2005RTI` | Diehl, Bock & Schlöder (2005) | *SIAM J. Control Optim.* 43(5), 1714–1736 | 提出 **Real-Time Iteration (RTI) SQP**：每步仅解一次 Gauss-Newton QP 并移位热启动 |
| 5 | `Limon2009ISS` | Limon, Alamo, Raimondo et al. (2009) | *Springer LNCIS* 384, 1–26 | 建立基于 **输入到状态稳定（ISS / ISpS）** 的鲁棒 NMPC 统一稳定性证明框架 |

---

## 2. 关键理论公式与本论文对应关系

1. **Mayne 终端稳定条件**（对应本论文 Assumption 2）：
   $$V_f\big(f(x, \kappa_f(x))\big) - V_f(x) \le -\ell\big(x, \kappa_f(x)\big), \quad \forall x \in \mathcal{X}_f$$
   本论文通过对 BlueROV2 巡航平衡点线性化模型求解离散代数 Riccati 方程（DARE）直接获得终端权矩阵 $\mathbf{P}_f$，构造 $V_f(\mathbf{e}) = \mathbf{e}^T \mathbf{P}_f \mathbf{e}$。

2. **Diehl 实时迭代（RTI-SQP）**（对应本论文 Section 3.2 与 `rti_nmpc_step.m`）：
   - 利用上一采样周期的最优控制序列移位构造热启动 $\bar{\mathbf{U}}_k$；
   - 沿 $\bar{\mathbf{U}}_k$ 前向滚动预测非线性残差 $\bar{\mathbf{e}}_k$，构造单步凝聚箱式二次规划（QP）：
     $$\min_{\delta\mathbf{U}} \; \frac{1}{2}\delta\mathbf{U}^T \mathbf{H}_k \delta\mathbf{U} + \mathbf{g}_k^T \delta\mathbf{U}, \quad \text{s.t. } \mathbf{l}_k \le \delta\mathbf{U} \le \mathbf{u}_k$$
   - 采用 FISTA 加速投影梯度求解，在 20 Hz ($50\,\text{ms}$) 海洋控制周期下实现约 $3.6\,\text{ms}$ 的实时计算。

3. **Limon ISS-Lyapunov 鲁棒稳定框架**（对应本论文 Theorem 2）：
   $$J_{k+1}^*(\mathbf{e}_{k+1}) - J_k^*(\mathbf{e}_k) \le -\alpha_1(\|\mathbf{e}_k\|_2) + \sigma_{\mathrm{ISS}}(\bar{\delta})$$
   该不等式直接揭示了**在线残差学习的核心价值**：将未补偿扰动上界 $\bar{d}_{\mathrm{nom}}$ 压缩至残差学习误差上界 $\bar{\delta}_{\mathrm{LB}} \ll \bar{d}_{\mathrm{nom}}$，从而严格缩小闭环稳态误差球半径。
