function [xdot, info, vesselOut, B] = blueROV2HeavyCable(x, tau_v_cmd, tau_w_cmd, t, case_id)
% blueROV2HeavyCable  全驱动 BlueROV2 Heavy + 主动放缆机构 + 水下变长度悬跨光缆 6+1 自由度耦合动力学模型
%
% 本文件基于 Thor I. Fossen 的 MSS 官方模型 blueROV2Heavy.m 扩展构建，专门用于论文 Section 2 建模与仿真：
%   - 6-DOF 全驱动水下机器人 (8个 T200 推进器, 含随放缆长度时变的质量、重心与静水恢复力矩)
%   - 1-DOF 主动放缆电机/卷筒旋转动力学 (含随放缆层数时变的卷绕半径 r_w(Lp) 与转动惯量 J_w(Lp))
%   - 水下变长度悬跨段粘弹性光缆张力模型 (满足端口哈密顿功率守恒, 计算出缆口偏心三维张力干扰力螺旋 tau_c)
%
% 输入参数 (Inputs):
%   x         : 15x1 系统状态向量 (SI 国际单位, NED 北东地坐标系):
%                 x(1:6)   = nu  = [u; v; w; p; q; r]          体坐标系线速度(m/s)与角速度(rad/s)
%                 x(7:12)  = eta = [x; y; z; phi; theta; psi]  NED位置(m, z向下为水深)与欧拉角(rad)
%                 x(13)    = Lp                                已放出无应变光缆长度 (m)
%                 x(14)    = omega_w                           主动放缆卷筒角速度 (rad/s)
%                 x(15)    = delta_c                           水下悬跨段动态弹性伸长量 (m)
%   tau_v_cmd : 6x1 控制器指令广义力螺旋 [X; Y; Z; K; M; N] (N, N*m)
%   tau_w_cmd : 1x1 主动放缆电机控制转矩指令 (N*m)
%   t         : 当前仿真时间 (s)
%   case_id   : 仿真工况编号 (1 = 平底+突发海流冲击; 2 = 三维起伏海脊/海沟协同展缆)
%
% 输出参数 (Outputs):
%   xdot      : 15x1 状态时间导数向量
%   info      : 结构体，包含实时张力 T_c、海底深度 z_b、耦合力螺旋 tau_cable、时变质量矩阵 M 等诊断量
%   vesselOut : MSS 水动力参数结构体 (来自 blueROV2Heavy.mat)
%   B         : 6x8 T200 推进器推力配置矩阵 (Skaldebo et al., 2023)

persistent vessel B_thruster B_pinv params

% ==============================================================================
% 1. 初始化加载 MSS 官方 BlueROV2 Heavy 水动力数据库与展缆器物理参数
% ==============================================================================
if isempty(vessel)
    matFile = resolveHydroVesselFile('blueROV2Heavy.mat');
    rovData = load(matFile, 'vessel');
    vessel = rovData.vessel;
    % 使用 Fossen (2025) 能量谱加权法计算等效附加质量 MA 与阻尼矩阵 D (omega_p = 1.0 rad/s)
    vessel = computeManeuveringModel(vessel, 1.0, ...
        vessel.powerBased.T_1236, vessel.powerBased.delta_zeta_45, 0);

    % Skaldebo et al. (2023) Eq. (24): BlueROV2 Heavy 的 8 推进器空间布置矩阵 (6x8, 满秩 rank=6)
    % 前4列为45度矢量水平推进器，后4列为垂向推进器 (可独立全驱动控制横滚、俯仰与垂荡)
    B_thruster = [ ...
         0.707   0.707  -0.707  -0.707   0       0       0       0;
        -0.707   0.707  -0.707   0.707   0       0       0       0;
         0       0       0       0      -1       1       1      -1;
         0.06   -0.06    0.06   -0.06   -0.218  -0.218   0.218   0.218;
         0.06   -0.06    0.06   -0.06    0.120  -0.120   0.120  -0.120;
        -0.1888  0.1888  0.1888 -0.1888  0       0       0       0];
    B_pinv = B_thruster' / (B_thruster * B_thruster');

    % --- 挂载式主动放缆器与细径铠装光缆参数 ---
    params.d_quad_trans  = [14.0; 18.0; 22.0];      % 平动二次水动力阻尼系数 (N/(m/s)^2)
    params.thrust_min    = -39.0;                   % T200 16V 单推反向推力饱和限幅 (N)
    params.thrust_max    =  48.5;                   % T200 16V 单推正向推力饱和限幅 (N)

    params.m_pod_dry     = 1.60;                    % 放缆舱净干重(浮力材配平后, kg)
    params.nabla_pod     = 0.00290;                 % 放缆舱排水体积 (m^3)
    params.L_total       = 60.0;                    % 储缆总长度 (m)
    params.rho_cable     = 0.045;                   % 光缆空气线密度 (kg/m), 满载缆重 2.70 kg
    params.d_cable       = 0.0045;                  % 光缆直径 4.5 mm
    params.EA_cable      = 260.0;                   % 悬跨段轴向-悬链复合刚度参数 (N)
    params.c_cable       = 26.0;                    % 悬跨段粘弹阻尼系数 (N*s/m)
    params.r_spool       = [-0.08; 0.0; 0.09];      % 储缆卷筒质心在体坐标系 {b} 中的位置 (m)
    params.r_fairlead    = [-0.22; 0.0; 0.12];      % 尾部出缆导向口(Fairlead)在 {b} 中的偏心位置 (m)

    % --- 主动放缆卷筒旋转动力学参数 (含伺服减速器折算至卷筒轴等效惯量与阻尼) ---
    params.J_w0          = 0.085;                   % 卷筒+伺服减速器折算等效转动惯量 (kg*m^2)
    params.r_w_max       = 0.065;                   % 满缆外层卷绕半径 (m)
    params.r_w_min       = 0.045;                   % 空卷筒芯半径 (m)
    params.b_w           = 0.380;                   % 伺服传动等效粘性阻尼系数 (N*m*s/rad)
    params.tau_f_coulomb = 0.120;                   % 动密封库仑摩擦转矩 (N*m)
    params.tau_w_limit   = 5.50;                    % 放缆伺服电机最大输出转矩 (N*m)

    area_c = 0.25 * pi * params.d_cable^2;
    params.w0_cable = max(0.05, (params.rho_cable - vessel.main.rho * area_c) * vessel.main.g);
end

if nargin < 5 || isempty(case_id)
    case_id = 1;
end

vesselOut = vessel;
B = B_thruster;

% ==============================================================================
% 2. 提取状态量与计算随放缆长度 Lp 时变的质量/重心/卷筒几何特性 (论文 Section 2.1 & 2.2)
% ==============================================================================
nu      = x(1:6);
eta     = x(7:12);
Lp      = x(13);
omega_w = x(14);
delta_c = x(15);

phi = eta(4); theta = eta(5); psi = eta(6);
[J_kin, R_nb, ~] = eulerang(phi, theta, psi);

% 储缆舱剩余光缆质量 m_rem(Lp)、有效卷绕半径 r_w(Lp) 与卷筒总转动惯量 J_w(Lp)
Lp_clamped = min(max(Lp, 0.0), params.L_total);
frac_rem   = 1.0 - Lp_clamped / params.L_total;
m_rem      = params.rho_cable * params.L_total * frac_rem;
r_w        = params.r_w_min + (params.r_w_max - params.r_w_min) * frac_rem;
J_w        = params.J_w0 + 0.5 * m_rem * (r_w^2);

% ROV + 放缆舱 + 剩余光缆的时变总质量 m_total(Lp) 与合成重心偏移 r_bG(Lp)
m_pod_total = params.m_pod_dry + m_rem;
m_total     = vessel.main.m + m_pod_total;
r_bg        = (vessel.main.m * vessel.r_bG(:) + m_pod_total * params.r_spool) / m_total;

% 刚体惯性张量 (平行轴定理计入偏心卷筒惯量贡献) 并变换到体坐标系原点 CO
I_rov = diag([vessel.MRB(4,4), vessel.MRB(5,5), vessel.MRB(6,6)]);
r_sp  = params.r_spool;
I_pod = m_pod_total * ((r_sp' * r_sp) * eye(3) - (r_sp * r_sp'));
MRB_cg = [m_total * eye(3), zeros(3,3);
          zeros(3,3),       I_rov + I_pod];
H_bg = Hmtrx(r_bg);
MRB  = H_bg' * MRB_cg * H_bg;

M_total = MRB + vessel.MA;
W_total = m_total * vessel.main.g;
B_total = vessel.main.rho * vessel.main.g * (vessel.main.nabla + params.nabla_pod);

% ==============================================================================
% 3. 海底地形模型与三维时变海流场 (论文 Section 4 工况 1 & 工况 2)
% ==============================================================================
p_f     = eta(1:3) + R_nb * params.r_fairlead;                   % 出缆口在 NED 系中的三维坐标
v_f_b   = nu(1:3) + cross(nu(4:6), params.r_fairlead);           % 出缆口在 {b} 系中的线速度
v_f_ned = R_nb * v_f_b;                                          % 出缆口在 NED 系中的线速度

[z_b, dz_dx] = seabedProfile(p_f(1), case_id);                   % 海底深度 z_b(x)
v_cur_ned    = oceanCurrentProfile(t, case_id);                  % NED 海流速度矢量

nu_c      = [R_nb' * v_cur_ned; zeros(3,1)];
nu_r      = nu - nu_c;                                           % 相对水流速度向量

% ==============================================================================
% 4. 水下变长度悬跨段光缆张力与出缆口 6-DOF 耦合力螺旋 (论文 Section 2.3)
% ==============================================================================
h_alt = max(0.35, z_b - p_f(3));                                 % 出缆口离底高度 h(t) > 0
L_eff = 2.5 + 2.15 * h_alt;                                      % 悬跨段有效弹性柔度长度
K_c   = params.EA_cable / L_eff;                                 % 变长悬跨复合刚度

% 悬链线出缆口切向牵引方向单位向量 e_pull (NED 系)
gamma_c = atan2(0.85 * h_alt, 1.45 * h_alt);
e_pull  = [cos(gamma_c) * cos(psi);
           cos(gamma_c) * sin(psi);
          -sin(gamma_c)];

% 端口哈密顿功率匹配速度差: delta_dot = v_pull - r_w * omega_w
v_pull    = e_pull' * v_f_ned;
v_payout  = r_w * omega_w;
delta_dot = v_pull - v_payout;

% 莫里森水动力流体阻力引起的附加张力项
v_rel_c      = v_f_ned - v_cur_ned;
proj_rel     = min(max(e_pull' * v_rel_c, -0.5), 1.5);
f_drag_cable = 0.65 * h_alt * norm(v_rel_c) * proj_rel;

% 悬跨段出缆总张力 T_c >= 0 (非负单向受拉约束)
T_raw = params.w0_cable * h_alt + K_c * delta_c + params.c_cable * delta_dot + f_drag_cable;
T_c   = max(0.0, T_raw);

% 光缆在出缆点对 ROV 施加的偏心拉力与力矩 tau_cable = [R^T T_f; r_f x (R^T T_f)]
T_f_ned   = -T_c * e_pull;
T_f_body  = R_nb' * T_f_ned;
tau_cable = [T_f_body; cross(params.r_fairlead, T_f_body)];

% ==============================================================================
% 5. 推进器推力分配饱和 + 6-DOF ROV 动力学与 1-DOF 主动放缆绞车动力学求解
% ==============================================================================
f_cmd         = B_pinv * tau_v_cmd(:);
f_thr         = min(max(f_cmd, params.thrust_min), params.thrust_max);
tau_v_applied = B_thruster * f_thr;

% 科氏向心力矩阵 C(nu_r) 与非线性阻尼矩阵 D(nu_r) (调用 MSS m2c 与 gvect 函数)
C_mat = m2c(MRB, nu_r) + m2c(vessel.MA, nu_r);
D_mat = vessel.D;
for i = 1:3
    D_mat(i,i) = D_mat(i,i) + params.d_quad_trans(i) * abs(nu_r(i));
end
kappa = vessel.powerBased.nonlinear_456;
for i = 4:6
    D_mat(i,i) = D_mat(i,i) * (1.0 + kappa(i-3) * abs(nu_r(i)));
end

g_eta = gvect(W_total, B_total, theta, phi, r_bg, vessel.r_bB(:));

% 未建模高频微幅水动力扰动
tau_wave_dist = [0.45*sin(1.1*t); 0.35*cos(0.9*t); 0.50*sin(1.3*t); ...
                 0.04*sin(1.5*t); 0.06*cos(1.2*t); 0.04*sin(0.8*t)];

% 求解 6-DOF 加速度 nu_dot 与位姿导数 eta_dot
nu_dot  = M_total \ (tau_v_applied + tau_cable + tau_wave_dist - (C_mat + D_mat) * nu_r - g_eta);
eta_dot = J_kin * nu;

% 求解 1-DOF 主动放缆电机/卷筒角加速度 omega_w_dot (含排线换层阻滞脉冲 d_w)
tau_w_applied = min(max(tau_w_cmd, -params.tau_w_limit), params.tau_w_limit);
tau_fric      = params.tau_f_coulomb * tanh(10.0 * omega_w);
snag_pulse    = -3.10 * exp(-((t - 18.2) / 0.42)^2) + 1.15 * exp(-((t - 25.2) / 0.55)^2);
d_w           = 0.04 * sin(3.5 * Lp) + snag_pulse;
omega_w_dot   = (tau_w_applied + r_w * T_c - params.b_w * omega_w - tau_fric + d_w) / J_w;
Lp_dot        = r_w * omega_w;

xdot = [nu_dot; eta_dot; Lp_dot; omega_w_dot; delta_dot];

% 打包诊断与控制器观测所需物理量
info.T_c           = T_c;
info.K_c           = K_c;
info.h_alt         = h_alt;
info.z_b           = z_b;
info.dz_dx         = dz_dx;
info.e_pull        = e_pull;
info.v_pull        = v_pull;
info.v_payout      = v_payout;
info.tau_cable     = tau_cable;
info.tau_v_applied = tau_v_applied;
info.tau_w_applied = tau_w_applied;
info.f_thr         = f_thr;
info.M             = M_total;
info.C_nom         = m2c(MRB, nu) + m2c(vessel.MA, nu);
D_nom = vessel.D;
for i = 1:3
    D_nom(i,i) = D_nom(i,i) + params.d_quad_trans(i) * abs(nu(i));
end
for i = 4:6
    D_nom(i,i) = D_nom(i,i) * (1.0 + kappa(i-3) * abs(nu(i)));
end
info.D_nom         = D_nom;
info.g_nom         = g_eta;
info.r_w           = r_w;
info.J_w           = J_w;
info.b_w           = params.b_w;
info.tau_fric_nom  = tau_fric;
info.r_fairlead    = params.r_fairlead;
info.w0_cable      = params.w0_cable;
info.tau_w_limit   = params.tau_w_limit;
end

% ==============================================================================
% 辅助子函数: 海底地形剖面与三维时变海流场
% ==============================================================================
function [z_b, dz_dx] = seabedProfile(x, case_id)
    if case_id == 1
        z_b   = 8.0;
        dz_dx = 0.0;
    else
        % 工况2: 三维起伏海脊(隆起) + 海沟(下陷)地形
        ridge   = -1.35 * exp(-((x - 9.0) / 3.8)^2);
        dridge  = ridge * (-2.0 * (x - 9.0) / (3.8^2));
        trench  =  1.25 * exp(-((x - 20.0) / 4.2)^2);
        dtrench = trench * (-2.0 * (x - 20.0) / (4.2^2));
        wave    =  0.25 * sin(0.35 * x);
        dwave   =  0.25 * 0.35 * cos(0.35 * x);
        z_b     = 8.0 + ridge + trench + wave;
        dz_dx   = dridge + dtrench + dwave;
    end
end

function v_cur = oceanCurrentProfile(t, case_id)
    if case_id == 1
        % 工况1: 16s ~ 26s 突发强海流剪切阵风冲击
        gust  = exp(-((t - 18.0) / 1.6)^2) - 0.75 * exp(-((t - 25.0) / 1.8)^2);
        v_cur = [-0.10 - 0.52 * gust + 0.05 * sin(1.2 * t);
                  0.06 + 0.28 * gust;
                  0.02 + 0.22 * gust];
    else
        % 工况2: 地形剪切流与 19s 海沟涌流冲击
        gust  = exp(-((t - 19.0) / 1.7)^2);
        v_cur = [-0.12 - 0.45 * gust + 0.05 * sin(0.8 * t);
                  0.10 + 0.20 * cos(0.5 * t);
                  0.04 * sin(0.7 * t) + 0.20 * gust];
    end
end
