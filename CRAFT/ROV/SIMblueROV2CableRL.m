function SIMblueROV2CableRL(case_id, headless_save_dir)
% SIMblueROV2CableRL  全驱动 BlueROV2 Heavy + 主动放缆机构 6+1 自由度在线 Actor-Critic 强化学习协同控制仿真
%
% 本脚本是论文 Section 3 & Section 4 的完整 MATLAB/Octave 仿真主程序，直接兼容 Thor I. Fossen 的 MSS 工具箱。
% 您可以在 MATLAB 中直接打开本文件并点击绿色【运行 (Run)】按钮，或在命令行输入：
%   >> SIMblueROV2CableRL(1)   % 运行工况 1: 平坦海底 + 突发强海流与排线阻滞冲击对比实验
%   >> SIMblueROV2CableRL(2)   % 运行工况 2: 三维起伏海脊/海沟地形跟随与俯仰-放缆协同实验
%
% 本脚本同屏对比论文中的 4 种控制器：
%   1. Decoupled PID       : 传统解耦 6-DOF ROV PID + 独立绞车恒张力 PID (工业基线)
%   2. NDO-SMC             : 非线性扰动观测器 + 滑模协同控制 (传统非线性鲁棒基线)
%   3. AC-RL (w/o BLF)     : 无障碍李雅普诺夫函数的在线 Actor-Critic 强化学习控制 (消融对比)
%   4. Proposed NDO-BLF-AC : 本文路线 B 完整方法 (NDO + 非对称障碍李雅普诺夫函数 ABLF + 在线 Actor-Critic RL)
%
% 配套动力学模型文件: MSS/CRAFT/ROV/models/blueROV2HeavyCable.m

% ==============================================================================
% 0. 自动检测并挂载 MSS 工具箱路径 (无需手动先运行 mssPath，开箱即用)
% ==============================================================================
thisFileDir = fileparts(mfilename('fullpath'));
mssRootDir  = fileparts(fileparts(thisFileDir)); % 定位到 MSS 根目录
if exist(fullfile(mssRootDir, 'LIBRARY'), 'dir')
    addpath(genpath(fullfile(mssRootDir, 'LIBRARY')));
    addpath(genpath(fullfile(mssRootDir, 'GNC')));
    addpath(genpath(fullfile(mssRootDir, 'HYDRO')));
    addpath(genpath(fullfile(mssRootDir, 'CRAFT', 'ROV')));
end

if nargin < 1 || isempty(case_id)
    case_id = 2; % 默认展示最具视觉冲击力的工况 2 (三维起伏海脊/海沟 + 在线 RL 权重收敛)
end
if nargin < 2
    headless_save_dir = '';
end

clear blueROV2HeavyCable;

% ==============================================================================
% 1. 仿真全局参数配置
% ==============================================================================
dt      = 0.02;                      % 控制与 RK4 积分步长 (s), 50 Hz
T_final = 45.0;                      % 仿真总时长 (s)
t_vec   = (0:dt:T_final)';
N_steps = length(t_vec);

ctrlNames = {'Decoupled PID', 'NDO-SMC', 'AC-RL (w/o BLF)', 'Proposed NDO-BLF-AC'};
nCtrls    = length(ctrlNames);
results   = cell(nCtrls, 1);

fprintf('================================================================================\n');
fprintf('  BlueROV2 Heavy + 主动放缆器 在线 Actor-Critic 强化学习协同控制仿真 (Case %d)\n', case_id);
fprintf('================================================================================\n');

% ==============================================================================
% 2. 依次运行 4 种控制器并记录全状态轨迹与评价指标
% ==============================================================================
for cIdx = 1:nCtrls
    cName = ctrlNames{cIdx};
    fprintf('正在运行控制器 [%d/%d]: %-22s ... ', cIdx, nCtrls, cName);
    results{cIdx} = runSingleController(cName, case_id, t_vec, dt, N_steps);
    fprintf('完成! Pos_RMSE = %.4f m, T_RMSE = %.3f N, 张力范围 = [%.2f, %.2f] N\n', ...
        results{cIdx}.rmse_pos, results{cIdx}.rmse_T, results{cIdx}.min_T, results{cIdx}.max_T);
end

% 打印论文 Section 4 量化对比汇总表
fprintf('\n-----------------------------------------------------------------------------------------\n');
fprintf('%-22s | %-10s | %-11s | %-10s | %-16s | %-8s\n', ...
    'Controller', 'PosRMSE(m)', 'AttRMSE(deg)', 'T_RMSE(N)', 'Min/Max T (N)', 'Cost J_u');
fprintf('-----------------------------------------------------------------------------------------\n');
for cIdx = 1:nCtrls
    r = results{cIdx};
    fprintf('%-22s | %-10.4f | %-11.3f | %-10.3f | [%5.2f, %6.2f]  | %-8.2f\n', ...
        ctrlNames{cIdx}, r.rmse_pos, r.rmse_att, r.rmse_T, r.min_T, r.max_T, r.energy);
end
fprintf('-----------------------------------------------------------------------------------------\n');

% ==============================================================================
% 3. 绘制论文级对比曲线图 (自动适配 MATLAB 桌面窗口或无头服务器导出)
% ==============================================================================
if ~isempty(headless_save_dir)
    if exist('OCTAVE_VERSION', 'builtin')
        graphics_toolkit('gnuplot');
    end
    figVis = 'off';
else
    figVis = 'on';
end

colors = {[0.50 0.50 0.50], [0.17 0.63 0.17], [1.00 0.50 0.05], [0.12 0.47 0.71]};
lstyles = {'--', '-.', ':', '-'};
lwidths = [1.4, 1.5, 1.8, 2.1];

fig1 = figure('Name', sprintf('BlueROV2 Cable Dispenser RL Benchmark (Case %d)', case_id), ...
    'NumberTitle', 'off', 'Visible', figVis, 'Position', [80, 80, 1200, 760]);

% --- 子图 (a): 三维轨迹误差或地形跟随剖面 ---
subplot(2,2,1); hold on; grid on;
if case_id == 2
    refR = results{4};
    plot(refR.eta_d(:,1), refR.z_b, 'Color', [0.36 0.25 0.20], 'LineWidth', 2.0);
    plot(refR.eta_d(:,1), refR.eta_d(:,3), 'k--', 'LineWidth', 1.3);
    plot(results{1}.eta(:,1), results{1}.eta(:,3), '--', 'Color', colors{1}, 'LineWidth', 1.5);
    plot(results{4}.eta(:,1), results{4}.eta(:,3), '-',  'Color', colors{4}, 'LineWidth', 2.1);
    set(gca, 'YDir', 'reverse');
    xlabel('North Distance x (m)'); ylabel('Depth z (m)');
    title('(a) Undulating Seabed & ROV Altitude Tracking');
    legend({'Seabed z_b', 'Desired Path', 'Decoupled PID', 'Proposed NDO-BLF-AC'}, 'Location', 'southwest');
else
    for cIdx = 1:nCtrls
        plot(t_vec, results{cIdx}.e_pos_norm, lstyles{cIdx}, 'Color', colors{cIdx}, 'LineWidth', lwidths(cIdx));
    end
    xlabel('Time (s)'); ylabel('||e_{pos}|| (m)');
    title('(a) 3D Position Tracking Error Norm');
    legend(ctrlNames, 'Location', 'northeast');
end

% --- 子图 (b): 出缆口动态张力 T_c(t) 与非对称安全边界 [7, 15] N ---
subplot(2,2,2); hold on; grid on;
for cIdx = 1:nCtrls
    plot(t_vec, results{cIdx}.T_c, lstyles{cIdx}, 'Color', colors{cIdx}, 'LineWidth', lwidths(cIdx));
end
plot(t_vec, 12.0 * ones(size(t_vec)), 'k--', 'LineWidth', 1.0);
plot(t_vec, 15.0 * ones(size(t_vec)), 'r--', 'LineWidth', 1.4);
plot(t_vec,  7.0 * ones(size(t_vec)), 'm--', 'LineWidth', 1.4);
ylim([5.5, 22.5]);
xlabel('Time (s)'); ylabel('Fairlead Tension T_c (N)');
title('(b) Cable Tension & Asymmetric BLF Bounds [7, 15] N');
legend([ctrlNames, {'Target T_d=12N', 'T_{max}=15N', 'T_{min}=7N'}], 'Location', 'northeast');

% --- 子图 (c): 在线 Critic-Actor RBF 神经网络权重收敛曲线 ---
subplot(2,2,3); hold on; grid on;
prop = results{4};
for j = 1:5
    plot(t_vec, prop.Wc_top(:,j), 'LineWidth', 1.3);
end
plot(t_vec, prop.Wc_norm, 'k-',  'LineWidth', 1.9);
plot(t_vec, prop.Wa_norm, 'r--', 'LineWidth', 1.6);
xlabel('Time (s)'); ylabel('RBFNN Weights');
title('(c) Online Critic & Actor Neural Network Weight Convergence');
legend({'W_{c,1}', 'W_{c,2}', 'W_{c,3}', 'W_{c,4}', 'W_{c,5}', '||W_c||', '||W_a||'}, 'Location', 'east');

% --- 子图 (d): 主动放缆电机转矩与 T200 推进器推力 ---
subplot(2,2,4); hold on; grid on;
plot(t_vec, prop.f_thr(:,1), 'LineWidth', 1.3);
plot(t_vec, prop.f_thr(:,2), 'LineWidth', 1.3);
plot(t_vec, prop.f_thr(:,5), 'LineWidth', 1.3);
plot(t_vec, prop.tau_w * 8.0, 'r-.', 'LineWidth', 1.7);
xlabel('Time (s)'); ylabel('Force (N) / Scaled Torque (8 \times N\cdotm)');
title('(d) BlueROV2 Heavy T200 Thrusts & Active Winch Torque');
legend({'T200 #1 (Horiz)', 'T200 #2 (Horiz)', 'T200 #5 (Vert)', '8 \times \tau_w'}, 'Location', 'northeast');

if ~isempty(headless_save_dir)
    if ~exist(headless_save_dir, 'dir')
        mkdir(headless_save_dir);
    end
    outPng = fullfile(headless_save_dir, sprintf('matlab_case%d_benchmark.png', case_id));
    try
        print(fig1, outPng, '-dpng', '-r150');
        fprintf('已导出图像至: %s\n', outPng);
    catch
        save(fullfile(headless_save_dir, sprintf('matlab_case%d_results.mat', case_id)), 'results', 't_vec', 'ctrlNames');
        fprintf('无显示服务器环境下已保存仿真结果数据至 .mat 文件。\n');
    end
    close(fig1);
end

end

% ==============================================================================
% 核心单次仿真循环: 包含 4 种控制器的完整数学实现
% ==============================================================================
function res = runSingleController(ctrlName, case_id, t_vec, dt, N_steps)
    clear blueROV2HeavyCable;

    % 1. 初始平衡状态构造 (赋予初始位姿偏差检验瞬态收敛与张力不越界特性)
    ref0 = generateReference(0.0, case_id);
    x    = zeros(15, 1);
    x(7:12) = ref0.eta_d + [-0.18; 0.14; -0.15; 0.0; deg2rad(3.0); 0.0];
    [~, info0] = blueROV2HeavyCable(x, zeros(6,1), 0.0, 0.0, case_id);
    T_init = 12.8; % 初始张力 12.8 N 位于安全区间 (7, 15) N 内
    x(15)  = max(0.0, (T_init - info0.w0_cable * info0.h_alt) / info0.K_c);

    % 2. 控制器内部记忆变量初始化
    % --- PID 状态 ---
    int_e_eta = zeros(6,1);
    int_e_T   = 0.0;
    prev_e_T  = 0.0;
    g_nom0    = info0.g_nom;

    % --- NDO 非线性扰动观测器状态 (论文 Section 3.2) ---
    if strcmp(ctrlName, 'NDO-SMC')
        L_v = diag([3.5, 3.5, 4.0, 4.5, 4.5, 4.0]);
        L_w = 5.0;
    else
        L_v = diag([5.5, 5.5, 6.0, 6.0, 6.5, 5.5]);
        L_w = 4.5;
    end
    z_obs_v    = zeros(6,1);
    z_obs_w    = 0.0;
    last_tau_v = zeros(6,1);
    last_tau_w = 0.0;

    % --- 一阶指令滤波器 / 反步法虚拟控制记忆 ---
    alpha_v_mem = [];
    alpha_w_mem = [];

    % --- 在线 Critic-Actor 正定二次-高斯 RBF 神经网络初始化 (论文 Section 3.3) ---
    rng(42);
    n_feat  = 8;
    n_nodes = 20;
    centers = -0.9 + 1.8 * rand(n_nodes, n_feat);
    centers(1,:) = 0.0;
    width_rbf = 2.60;
    W_c = 0.18 + 0.24 * rand(n_nodes, 1);   % Critic 价值网络初始正权重
    W_a = W_c;                              % Actor 策略网络初始权重
    Q_diag     = [7.0; 7.0; 9.0; 6.0; 3.5; 3.5; 14.0; 3.0];
    R_inv_diag = [0.75; 0.75; 0.90; 0.22; 0.28; 0.22; 0.25];

    % 3. 数据记录矩阵预分配
    res.eta        = zeros(N_steps, 6);
    res.eta_d      = zeros(N_steps, 6);
    res.e_pos_norm = zeros(N_steps, 1);
    res.e_att_deg  = zeros(N_steps, 1);
    res.T_c        = zeros(N_steps, 1);
    res.z_b        = zeros(N_steps, 1);
    res.f_thr      = zeros(N_steps, 8);
    res.tau_w      = zeros(N_steps, 1);
    res.Wc_norm    = zeros(N_steps, 1);
    res.Wa_norm    = zeros(N_steps, 1);
    res.Wc_top     = zeros(N_steps, 5);

    % 4. 主时间推进循环 (50 Hz)
    for k = 1:N_steps
        t   = t_vec(k);
        ref = generateReference(t, case_id);
        [~, info] = blueROV2HeavyCable(x, zeros(6,1), 0.0, t, case_id);

        nu      = x(1:6);
        eta     = x(7:12);
        omega_w = x(14);
        T_c     = info.T_c;

        [J_kin, R_nb, ~] = eulerang(eta(4), eta(5), eta(6));
        e_eta      = eta - ref.eta_d;
        e_eta(4:6) = ssa(e_eta(4:6));
        e_T        = T_c - ref.T_d;

        % ======================================================================
        % 分支 1: 传统工业解耦 PID 控制器 (无车-缆速度前馈、无扰动观测器)
        % ======================================================================
        if strcmp(ctrlName, 'Decoupled PID')
            int_e_eta = min(max(int_e_eta + dt * e_eta, -1.5), 1.5);
            nu_d      = J_kin \ ref.eta_d_dot;
            e_nu      = nu - nu_d;

            Kp_rov = diag([22.0, 22.0, 28.0, 5.5, 6.0, 5.5]);
            Ki_rov = diag([2.2,  2.2,  3.0,  0.5, 0.6, 0.5]);
            Kd_rov = diag([16.0, 18.0, 24.0, 2.2, 2.4, 2.0]);

            tau_v_cmd = J_kin' * (-Kp_rov * e_eta - Ki_rov * int_e_eta) - Kd_rov * e_nu + g_nom0;

            int_e_T = min(max(int_e_T + dt * e_T, -8.0), 8.0);
            de_T    = 0.0;
            if k > 1
                de_T = (e_T - prev_e_T) / dt;
            end
            prev_e_T  = e_T;
            tau_w_cmd = -0.055 * ref.T_d + 0.065 * e_T + 0.045 * int_e_T + 0.004 * de_T - 0.02 * omega_w;

        % ======================================================================
        % 分支 2: NDO + 滑模协同控制 (NDO-SMC)
        % ======================================================================
        elseif strcmp(ctrlName, 'NDO-SMC')
            f_nom_v = -(info.C_nom + info.D_nom) * nu - info.g_nom + info.tau_cable;
            f_nom_w = info.r_w * T_c - info.b_w * omega_w - info.tau_fric_nom;

            if k > 1
                d_v_hat = z_obs_v + L_v * (info.M * nu);
                z_obs_v = z_obs_v - dt * L_v * (f_nom_v + last_tau_v + d_v_hat);
                d_w_hat = z_obs_w + L_w * (info.J_w * omega_w);
                z_obs_w = z_obs_w - dt * L_w * (f_nom_w + last_tau_w + d_w_hat);
            else
                d_v_hat = zeros(6,1); d_w_hat = 0.0;
            end

            Lam     = diag([1.6, 1.6, 1.8, 2.5, 2.6, 2.2]);
            alpha_v = J_kin \ (ref.eta_d_dot - Lam * e_eta);
            if isempty(alpha_v_mem)
                alpha_v_dot = zeros(6,1);
            else
                alpha_v_dot = min(max((alpha_v - alpha_v_mem) / dt, -5.0), 5.0);
            end
            alpha_v_mem = alpha_v;

            s_v  = nu - alpha_v;
            K_s  = diag([16.0, 16.0, 20.0, 2.0, 2.2, 1.8]);
            K_sw = [15.5; 15.5; 18.5; 1.8; 2.0; 1.5];
            tau_v_cmd = info.M * alpha_v_dot + (info.C_nom + info.D_nom) * nu + info.g_nom ...
                        - info.tau_cable - d_v_hat - K_s * s_v - K_sw .* tanh(s_v / 0.025);

            v_pull_des = info.e_pull' * ref.eta_d_dot(1:3);
            alpha_w    = (v_pull_des + 0.022 * e_T) / info.r_w;
            if isempty(alpha_w_mem)
                alpha_w_dot = 0.0;
            else
                alpha_w_dot = min(max((alpha_w - alpha_w_mem) / dt, -35.0), 35.0);
            end
            alpha_w_mem = alpha_w;
            s_w = omega_w - alpha_w;

            tau_w_cmd = info.J_w * alpha_w_dot - info.r_w * T_c + info.b_w * omega_w ...
                        + info.tau_fric_nom - d_w_hat - 0.45 * s_w - 0.65 * tanh(s_w / 0.05);

        % ======================================================================
        % 分支 3 & 4: 在线 Actor-Critic 强化学习最优协同控制 (路线 B)
        %   use_blf = false -> AC-RL (w/o BLF)
        %   use_blf = true  -> Proposed NDO-BLF-AC (本文方法)
        % ======================================================================
        else
            use_blf = strcmp(ctrlName, 'Proposed NDO-BLF-AC');

            % --- Step 1: NDO 在线集总扰动观测与前馈补偿 ---
            f_nom_v = -(info.C_nom + info.D_nom) * nu - info.g_nom + info.tau_cable;
            f_nom_w = info.r_w * T_c - info.b_w * omega_w - info.tau_fric_nom;
            if k > 1
                d_v_hat = z_obs_v + L_v * (info.M * nu);
                z_obs_v = z_obs_v - dt * L_v * (f_nom_v + last_tau_v + d_v_hat);
                d_w_hat = z_obs_w + L_w * (info.J_w * omega_w);
                z_obs_w = z_obs_w - dt * L_w * (f_nom_w + last_tau_w + d_w_hat);
            else
                d_v_hat = zeros(6,1); d_w_hat = 0.0;
            end

            % --- Step 2: 非对称障碍李雅普诺夫函数 (ABLF) 张力误差变换 ---
            if ~use_blf
                xi_T  = e_T;
                dxi_T = 1.0;
            else
                if e_T >= 0.0
                    e_safe = min(e_T, 0.96 * ref.k_a);
                    denom  = max(1e-3, ref.k_a^2 - e_safe^2);
                    xi_T   = (ref.k_a^2) * e_safe / denom;
                    dxi_T  = (ref.k_a^2) * (ref.k_a^2 + e_safe^2) / (denom^2);
                else
                    e_safe = max(e_T, -0.96 * ref.k_b);
                    denom  = max(1e-3, ref.k_b^2 - e_safe^2);
                    xi_T   = (ref.k_b^2) * e_safe / denom;
                    dxi_T  = (ref.k_b^2) * (ref.k_b^2 + e_safe^2) / (denom^2);
                end
            end

            % 车-缆双向顺应协同 + 一阶指令滤波反步虚拟速度
            excess_xi = xi_T - e_T;
            if use_blf
                comp_surge = -0.025 * tanh(0.18 * excess_xi);
            else
                comp_surge = 0.0;
            end
            eta_dot_coord = ref.eta_d_dot;
            eta_dot_coord(1:3) = eta_dot_coord(1:3) + comp_surge * info.e_pull;

            K1_rov      = diag([2.4, 2.4, 2.8, 3.6, 3.8, 3.2]);
            alpha_v_raw = J_kin \ (eta_dot_coord - K1_rov * e_eta);
            if isempty(alpha_v_mem)
                alpha_v_mem = alpha_v_raw;
            end
            alpha_v_dot = (alpha_v_raw - alpha_v_mem) / 0.08;
            alpha_v_mem = alpha_v_mem + dt * alpha_v_dot;
            e_nu        = nu - alpha_v_mem;

            v_f_b       = nu(1:3) + cross(nu(4:6), info.r_fairlead);
            v_pull_est  = info.e_pull' * (R_nb * v_f_b);
            alpha_w_raw = (v_pull_est + 0.014 * xi_T) / info.r_w;
            if isempty(alpha_w_mem)
                alpha_w_mem = alpha_w_raw;
            end
            alpha_w_dot = min(max((alpha_w_raw - alpha_w_mem) / 0.06, -25.0), 25.0);
            alpha_w_mem = alpha_w_mem + dt * alpha_w_dot;
            e_omega     = omega_w - alpha_w_mem;

            % --- Step 3: Critic-Actor RBF 神经网络计算 HJB 最优协同控制项 ---
            z_feat = [ ...
                min(max(e_eta(1) / 0.30, -1.5), 1.5);
                min(max(e_eta(2) / 0.30, -1.5), 1.5);
                min(max(e_eta(3) / 0.30, -1.5), 1.5);
                min(max(e_eta(5) / 0.22, -1.5), 1.5);
                min(max(e_nu(1)  / 0.30, -1.5), 1.5);
                min(max((e_nu(3) + 0.4 * e_nu(5)) / 0.30, -1.5), 1.5);
                min(max(xi_T / 10.0, -1.8), 1.8);
                min(max(e_omega / 3.5, -1.5), 1.5)];

            % 正定二次-高斯混合基函数雅可比矩阵 dPhi/dz (n_nodes x n_feat)
            diff_c   = repmat(z_feat', n_nodes, 1) - centers;
            dist_sq  = sum(diff_c.^2, 2);
            z_sq     = z_feat' * z_feat;
            exp_term = exp(-dist_sq / (width_rbf^2));
            dphi_dz  = repmat(exp_term, 1, n_feat) .* (repmat(z_feat', n_nodes, 1) - (z_sq / (width_rbf^2)) * diff_c);

            % 车-缆交叉耦合输入矩阵 G_c (8 x 7)
            e_pull_b   = R_nb' * info.e_pull;
            M_diag_inv = 1.0 ./ diag(info.M);
            G_c        = zeros(n_feat, 7);
            G_c(5, 1)  = M_diag_inv(1) / 0.30;
            G_c(6, 3)  = M_diag_inv(3) / 0.30;
            G_c(6, 5)  = 0.4 * M_diag_inv(5) / 0.30;
            dxi_c      = min(dxi_T, 4.0);
            G_c(7, 1:3)= (0.08 * dxi_c * (e_pull_b .* M_diag_inv(1:3)))';
            G_c(7, 7)  = -0.14 * dxi_c * info.r_w / info.J_w;
            G_c(8, 7)  = 1.0 / (3.5 * info.J_w);

            grad_V_actor = dphi_dz' * W_a;
            u_rl         = -0.5 * R_inv_diag .* (G_c' * grad_V_actor);
            u_rl(1:6)    = min(max(u_rl(1:6), -10.0), 10.0);
            u_rl(7)      = min(max(u_rl(7),   -2.0),  2.0);

            % --- Step 4: 在线更新 Critic 权重 W_c 与 Actor 权重 W_a ---
            f_z          = -[2.4; 2.4; 2.8; 3.6; 2.8; 2.8; 3.2; 3.6] .* z_feat + G_c * u_rl;
            sigma_vec    = dphi_dz * f_z;
            running_cost = sum(Q_diag .* (z_feat.^2)) + 0.08 * sum((u_rl.^2) ./ R_inv_diag);
            bellman_err  = W_c' * sigma_vec + running_cost;

            denom_n = (1.0 + (sigma_vec' * sigma_vec))^2;
            dW_c    = -1.45 * (sigma_vec / denom_n) * bellman_err - 0.030 * (W_c - 0.25);
            dW_a    = -1.15 * (2.40 * (W_a - W_c) + 0.03 * (W_a - 0.25));

            W_c = min(max(W_c + dt * dW_c, 0.02), 5.0);
            W_a = min(max(W_a + dt * dW_a, 0.02), 5.0);

            % --- Step 5: 合成总控制输入 ---
            K2_rov = diag([22.0, 22.0, 28.0, 2.8, 3.2, 2.5]);
            tau_v_cmd = info.M * alpha_v_dot + (info.C_nom + info.D_nom) * nu + info.g_nom ...
                        - info.tau_cable - d_v_hat - J_kin' * e_eta - K2_rov * e_nu + u_rl(1:6);

            if use_blf
                blf_cross = 0.12 * xi_T;
                k_omega   = 0.55;
            else
                blf_cross = 0.025 * xi_T;
                k_omega   = 0.20;
            end
            tau_w_cmd = info.J_w * alpha_w_dot - info.r_w * T_c + info.b_w * omega_w ...
                        + info.tau_fric_nom - d_w_hat - k_omega * e_omega + blf_cross + u_rl(7);
        end

        % 5. 四阶龙格-库塔 (RK4) 状态积分一步
        [k1, stepInfo] = blueROV2HeavyCable(x, tau_v_cmd, tau_w_cmd, t, case_id);
        [k2, ~]        = blueROV2HeavyCable(x + 0.5*dt*k1, tau_v_cmd, tau_w_cmd, t + 0.5*dt, case_id);
        [k3, ~]        = blueROV2HeavyCable(x + 0.5*dt*k2, tau_v_cmd, tau_w_cmd, t + 0.5*dt, case_id);
        [k4, ~]        = blueROV2HeavyCable(x + dt*k3, tau_v_cmd, tau_w_cmd, t + dt, case_id);
        x_next         = x + (dt / 6.0) * (k1 + 2.0*k2 + 2.0*k3 + k4);
        x_next(10:12)  = ssa(x_next(10:12));
        x_next(13)     = max(0.0, x_next(13));

        last_tau_v = stepInfo.tau_v_applied;
        last_tau_w = stepInfo.tau_w_applied;

        % 6. 保存当前步数据
        res.eta(k,:)      = eta';
        res.eta_d(k,:)    = ref.eta_d';
        res.e_pos_norm(k) = norm(e_eta(1:3));
        res.e_att_deg(k)  = rad2deg(norm(e_eta(4:6)));
        res.T_c(k)        = stepInfo.T_c;
        res.z_b(k)        = stepInfo.z_b;
        res.f_thr(k,:)    = stepInfo.f_thr';
        res.tau_w(k)      = stepInfo.tau_w_applied;
        res.Wc_norm(k)    = norm(W_c);
        res.Wa_norm(k)    = norm(W_a);
        res.Wc_top(k,:)   = W_c(1:5)';

        x = x_next;
    end

    % 7. 统计全时段性能指标
    res.rmse_pos = sqrt(mean(res.e_pos_norm.^2));
    res.rmse_att = sqrt(mean(res.e_att_deg.^2));
    res.rmse_T   = sqrt(mean((res.T_c - 12.0).^2));
    res.max_T    = max(res.T_c);
    res.min_T    = min(res.T_c);
    effort_vec   = 0.01 * sum(res.f_thr.^2, 2) + 2.0 * (res.tau_w.^2);
    res.energy   = trapz(t_vec, effort_vec);
end

% ==============================================================================
% 期望三维地形跟随轨迹与目标张力生成器
% ==============================================================================
function ref = generateReference(t, case_id)
    ref.T_d   = 12.0;
    ref.T_min = 7.0;
    ref.T_max = 15.0;
    ref.k_b   = ref.T_d - ref.T_min;
    ref.k_a   = ref.T_max - ref.T_d;
    h_d       = 2.0;

    v_cruise = 0.55;
    ramp     = 1.0 - exp(-0.5 * t);
    x_d      = v_cruise * (t - (1.0 - exp(-0.5 * t)) / 0.5);
    dx_d     = v_cruise * ramp;

    if case_id == 1
        y_d = 0.0; dy_d = 0.0; psi_d = 0.0;
        z_b = 8.0; dz_dx = 0.0; d2z_dx2 = 0.0;
    else
        y_d   = 1.2 * sin(0.09 * t);
        dy_d  = 1.2 * 0.09 * cos(0.09 * t);
        psi_d = atan2(dy_d, max(0.15, dx_d));
        [z_b, dz_dx]     = localSeabed(x_d);
        [~, dz_plus]     = localSeabed(x_d + 0.05);
        [~, dz_minus]    = localSeabed(x_d - 0.05);
        d2z_dx2          = (dz_plus - dz_minus) / 0.10;
    end

    z_d      = z_b - h_d;
    dz_d     = dz_dx * dx_d;
    theta_d  = min(max(-0.55 * atan(dz_dx), -0.28), 0.28);
    dtheta_d = min(max(-0.55 * d2z_dx2 * dx_d / (1.0 + dz_dx^2), -0.15), 0.15);

    ref.eta_d     = [x_d; y_d; z_d; 0.0; theta_d; psi_d];
    ref.eta_d_dot = [dx_d; dy_d; dz_d; 0.0; dtheta_d; 0.0];
end

function [z_b, dz_dx] = localSeabed(x)
    ridge   = -1.35 * exp(-((x - 9.0) / 3.8)^2);
    dridge  = ridge * (-2.0 * (x - 9.0) / (3.8^2));
    trench  =  1.25 * exp(-((x - 20.0) / 4.2)^2);
    dtrench = trench * (-2.0 * (x - 20.0) / (4.2^2));
    wave    =  0.25 * sin(0.35 * x);
    dwave   =  0.25 * 0.35 * cos(0.35 * x);
    z_b     = 8.0 + ridge + trench + wave;
    dz_dx   = dridge + dtrench + dwave;
end
