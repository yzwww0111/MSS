# 专题五：海洋航行器水动力建模与自适应视线（ALOS）制导律

> 所属总库：[00_Master_Control_Literature_Review.md](../00_Master_Control_Literature_Review.md) | BibTeX：[references.bib](../06_BibTeX_Database/references.bib)

本专题收录 **4 篇** Fossen 团队的海洋航行器建模与制导权威文献，与本 Git 仓库 `yzwww0111/MSS` 中的 `blueROV2.m`、`computeManeuveringModel.m` 和 `SIMblueROV2.m` 直接一一对应。

---

## 1. 核心文献速览

| # | BibTeX Key | 作者与年份 | 期刊 / 出版社 | 核心贡献与仓库代码对应 |
| :-: | :--- | :--- | :--- | :--- |
| 1 | `Fossen2021Handbook` | Fossen (2021) | *John Wiley & Sons* (2nd Ed.) | 6-DOF 海洋航行器标准矢量动力学、海流相对速度建模与波浪 RAO 理论基石 |
| 2 | `Fossen2023ALOS` | Fossen (2023) | *IEEE TCST* 31(6), 2887–2894 | 提出自适应视线（ALOS）制导律在线补偿未知漂角，对应仓库 `GNC/ALOSpsi.m` |
| 3 | `Fossen2024ALOS3D` | Fossen (2024) | *Automatica* 163, 111556 | 将 ALOS 扩展至三维路径跟踪并证明一致半全局指数稳定（USGES） |
| 4 | `Fossen2025PowerBased` | Fossen (2025) | *Ocean Engineering* 341, 122494 | 基于波浪谱加权功率等效从频域 Capytaine 势流数据导出操纵系数，对应 `HYDRO/computeManeuveringModel.m` 与 `blueROV2.m` |

---

## 2. 本论文的高保真物理基准价值

区别于许多仅用手工假设对角矩阵与简单正弦干扰的水下控制论文，本论文直接基于 `Fossen2025PowerBased` 的功率等效 Capytaine `blueROV2.mat` 完整耦合矩阵（含非对角附加质量、旋转二次阻尼、静水复原力矩与真实 JONSWAP 方向谱一阶/二阶波浪 RAO），在完全相同的 `Fossen2023ALOS` 制导外环下公平对比四类内环控制器，使得仿真基准具有极高的海洋工程可信度与审稿说服力。
