function results = run_all_benchmarks(makePlots)
% run_all_benchmarks  One-click MATLAB R2026a reproduction script for the paper:
% "Online RBFNN-Enhanced Nonlinear Model Predictive Control for 3-D Path
%  Following of an Over-Actuated BlueROV2 under Ocean Currents, Wave Loads,
%  and Hydrodynamic Uncertainties"
%
% Benchmarks 4 controllers on the MSS-Capytaine 6-DOF BlueROV2 plant:
%   1) ALOS-PID      (Original MSS SIMblueROV2.m baseline)
%   2) Nominal-NMPC  (RTI-SQP NMPC without online learning)
%   3) ESO-NMPC      (Linear Extended State Observer + RTI-SQP NMPC)
%   4) LB-NMPC       (Proposed Online Projected RBFNN + RTI-SQP NMPC)
%
% Usage:
%   results = run_all_benchmarks();       % Run Scenarios 1 & 2 and plot figures
%   results = run_all_benchmarks(false);  % Run headless and print metrics table

if nargin < 1
    makePlots = true;
end

% Add local MATLAB subfolders and MSS repository paths first to avoid shadowing
thisDir = fileparts(mfilename('fullpath'));
mssRoot = fileparts(fileparts(fileparts(thisDir)));
addpath(genpath(thisDir), '-begin');
addpath(genpath(fullfile(mssRoot, 'LIBRARY')), '-begin');
addpath(genpath(fullfile(mssRoot, 'HYDRO')), '-begin');
addpath(genpath(fullfile(mssRoot, 'GNC')), '-begin');
addpath(genpath(fullfile(mssRoot, 'CRAFT', 'ROV')), '-begin');

% Load nominal BlueROV2 model via MSS
x0_dummy = [0.2; zeros(5,1); 0; 0; 1.4; 0; 0; pi/2];
[~, vessel, B_thr] = blueROV2(x0_dummy, zeros(6,1), 0.06, deg2rad(30), 0.02, 3.0);

params = buildParams(vessel, B_thr, 0.05);
controllers = {'ALOS-PID', 'Nominal-NMPC', 'ESO-NMPC', 'LB-NMPC'};

scSpecs = { ...
    'Scenario1', struct('delta_MA', 0.00, 'delta_D', 0.00, 'delta_B_N', 0.00, ...
                        'Hs', 0.20, 'severeCurrent', false, 'rpmScale', 1.00); ...
    'Scenario2', struct('delta_MA', 0.25, 'delta_D', 0.30, 'delta_B_N', 0.80, ...
                        'Hs', 0.35, 'severeCurrent', true,  'rpmScale', 0.65)};

results = struct();
for s = 1:size(scSpecs, 1)
    scName = scSpecs{s, 1};
    scCfg  = scSpecs{s, 2};
    fprintf('\n==================== %s ====================\n', scName);
    for c = 1:numel(controllers)
        ctrlName = controllers{c};
        fieldKey = strrep(ctrlName, '-', '_');
        res = simulateOne(vessel, params, scCfg, ctrlName);
        results.(scName).(fieldKey) = res;
        m = res.metrics;
        fprintf('  %-13s | RMSE_ye=%.4f m | RMSE_ez=%.4f m | RMSE_3D=%.4f m | RMSE_psi=%.3f deg | Effort=%.1f | t_mean=%.2f ms\n', ...
            ctrlName, m.RMSE_ye, m.RMSE_ez, m.RMSE_3D, m.RMSE_psi, m.Effort, m.MeanTimeMs);
    end
end

if makePlots
    plotBenchmarkFigures(results);
end
end

% ==============================================================================
function params = buildParams(vessel, B_thr, h)
params.h = h;
params.m = vessel.main.m;
params.g = vessel.main.g;
params.rho = vessel.main.rho;
params.nabla = vessel.main.nabla;
params.W = params.m * params.g;
params.buoyancy = params.rho * params.g * params.nabla;
params.netBuoyancy = params.buoyancy - params.W;
params.k44 = vessel.main.k44;
params.k55 = vessel.main.k55;
params.k66 = vessel.main.k66;
params.r_bG = vessel.r_bG(:);
params.r_bB = vessel.r_bB(:);
params.MRB = vessel.MRB;
params.MA  = vessel.MA;
params.M   = vessel.M;
params.Minv = vessel.Minv;
params.D   = vessel.D;
params.G   = vessel.G;
params.kappa = vessel.powerBased.nonlinear_456(:);
params.B   = B_thr;

params.k_pos = 0.01466;
params.k_neg = 0.01169;
params.rpm_min = -3464.7;
params.rpm_max =  3533.4;

% NMPC tuning
params.Np = 12;
params.Nc = 4;
params.moveIdx = min(1:params.Np, params.Nc);
params.Q    = diag([28, 22, 18, 8, 2, 10, 95, 18, 85]);
params.R    = diag([0.08, 0.08, 0.08, 0.08, 0.06, 0.06]);
params.R_du = diag(0.12 * ones(1,6));

% Discrete-time algebraic Riccati terminal weight P_f
A_c = zeros(9, 9);
A_c(1:6, 1:6) = -params.Minv * params.D;
A_c(1:6, 8)   = -params.Minv * [0; 0; 0; params.G(4,4); 0; 0];
A_c(7, 3)     = 1.0;
A_c(8, 4)     = 1.0;
A_c(9, 6)     = 1.0;
B_c = [params.Minv * params.B; zeros(3, 6)];
A_d = eye(9) + h * A_c;
B_d = h * B_c;
if exist('dlqr', 'file')
    [~, params.P_f] = dlqr(A_d, B_d, params.Q, params.R);
else
    % Fallback Riccati iteration (toolbox-free!)
    P = params.Q;
    for k = 1:300
        P = params.Q + A_d' * P * A_d - (A_d' * P * B_d) / (params.R + B_d' * P * B_d) * (B_d' * P * A_d);
    end
    params.P_f = 0.5 * (P + P');
end
end

% ==============================================================================
function res = simulateOne(vessel, params, scCfg, ctrlName)
clear ALOSpsi;
h = params.h;
T_final = 250;
t = (0:h:T_final)';
N = numel(t);

% Apply thruster force bounds for this scenario
n_max = (params.rpm_max * scCfg.rpmScale) / 60;
n_min = (params.rpm_min * scCfg.rpmScale) / 60;
params.f_max = params.k_pos * n_max^2 * ones(6, 1);
params.f_min = -params.k_neg * n_min^2 * ones(6, 1);

wpt.pos.x = [0  0   9  16  16];
wpt.pos.y = [0  9  19  19   0];
depthTime = [0 20 105 150 220];
depthCommand = [1.4 1.4 6 6 2.3];
[z_d, zdot_d] = depthReferenceLocal(t, depthTime, depthCommand, 6);

% Initialize MSS directional wave model
environment.Hs = scCfg.Hs;
environment.w0 = 3.0;
environment.beta_wave = deg2rad(75);
environment.spectrumType = 'JONSWAP';
environment.spreadingFlag = true;
environment.numFreqIntervals = 60;
environment.numDirections = 18;
rng(1);
[~, waveModel] = waveInitialization(vessel, environment);
raoSteps = max(1, round(0.1 / h));

psi0 = atan2(wpt.pos.y(2) - wpt.pos.y(1), wpt.pos.x(2) - wpt.pos.x(1));
x = [0.20; zeros(5,1); wpt.pos.x(1); wpt.pos.y(1); depthCommand(1); 0; 0; psi0];

% Baseline ALOS-PID configuration
allocAxes = [1 2 3 4 6];
B_c = params.B(allocAxes, :);
B_inv = B_c' * invQR(B_c * B_c');
w_d = 0; z_int = 0; psi_int = 0; u_int = 0;
Kp_z = 0.09; T_z = 60; k_grad = 1.2;
Kp_w = 2.0 * params.M(3,3);
Kp_u = 18.0; Ki_u = 3.5;
wn_psi = 2.5; zeta_psi = 1.0;
Kp_psi = params.M(6,6) * wn_psi^2;
Kd_psi = params.M(6,6) * 2 * zeta_psi * wn_psi;
Ki_psi = 0.08 * Kp_psi * wn_psi;

psi_d = psi0; r_d = 0;
Delta_h = 3; gamma_h = 0.025; R_switch = 1.5; K_f = 0.4; r_max = deg2rad(30);

% NMPC warm-start & estimators
f_eq = [0; 0; 0; 0; 0.5*params.netBuoyancy; 0.5*params.netBuoyancy];
nmpcState.U_prev = repmat(f_eq', params.Nc, 1);
nmpcState.f_prev = f_eq;

esoState.beta1 = 2 * 3.2; esoState.beta2 = 3.2^2;
esoState.nu_hat = x(1:6); esoState.d_hat = zeros(6,1);

rng(42);
nCenters = 16;
scales = [0.45, 0.25, 0.25, 0.35, 0.35, 0.60, 0.25, 0.25, 1.0, 1.0];
rbfState.centers = (2*rand(nCenters, 10) - 1) .* scales;
rbfState.centers(1,:) = [0.22 0 0 0 0 0 0 0 0  1];
rbfState.centers(2,:) = [0.22 0 0 0 0 0 0 0 1  0];
rbfState.centers(3,:) = [0.22 0 0 0 0 0 0 0 0 -1];
rbfState.centers(4,:) = [0.22 0 0 0 0 0 0 0 -1 0];
rbfState.width = 1.15; rbfState.gamma_w = 22.0; rbfState.sigma_w = 0.03;
rbfState.L_v = 7.0; rbfState.K_r = 4.8; rbfState.w_max = 9.0;
rbfState.W = zeros(nCenters + 1, 6);
rbfState.nu_hat = x(1:6); rbfState.e_nu = zeros(6, 1);

% Logs
eta_log = zeros(N, 6); ye_log = zeros(N, 1); ez_log = zeros(N, 1);
epsi_log = zeros(N, 1); tau_log = zeros(N, 6); rpm_log = zeros(N, 6);
dhat_log = zeros(N, 6); wnorm_log = zeros(N, 1); timeMs_log = zeros(N, 1);

tau_wave1 = zeros(6,1); tau_wave2 = zeros(6,1);
tau_prev = [0; 0; params.netBuoyancy; 0; 0; 0];
u_cruise = 0.215;

for i = 1:N
    ti = t(i);
    nu = x(1:6); eta = x(7:12);
    R = Rzyx(eta(4), eta(5), eta(6));

    if ~scCfg.severeCurrent
        Vc = 0.06; betaVc = deg2rad(30); vD_c = 0.02;
        v_c_n = [Vc*cos(betaVc); Vc*sin(betaVc); vD_c];
        v_c_dot_n = zeros(3,1);
        tau_gust = zeros(6,1);
    else
        Vc = 0.14 + 0.05*sin(0.05*ti);
        Vc_dot = 0.0025*cos(0.05*ti);
        betaVc = deg2rad(30) + deg2rad(25)*sin(0.03*ti);
        betaVc_dot = deg2rad(25)*0.03*cos(0.03*ti);
        vD_c = 0.03 + 0.02*cos(0.04*ti);
        vD_c_dot = -0.0008*sin(0.04*ti);
        v_c_n = [Vc*cos(betaVc); Vc*sin(betaVc); vD_c];
        v_c_dot_n = [Vc_dot*cos(betaVc) - Vc*sin(betaVc)*betaVc_dot;
                     Vc_dot*sin(betaVc) + Vc*cos(betaVc)*betaVc_dot;
                     vD_c_dot];
        gate = 0.5 * (tanh((ti - 110)/1.5) - tanh((ti - 160)/1.5));
        tau_gust = gate * [-1.4; 1.8; 2.2; 0.18; 0; 0.25];
    end

    if mod(i-1, raoSteps) == 0
        U_g = [cos(eta(6)), sin(eta(6))] * R(1:2,:) * nu(1:3);
        [tau_wave1, ~, waveModel] = waveForceRAO(ti, waveModel, U_g, eta(6), environment.beta_wave, eta(3));
        tau_wave2 = waveDriftRAO(waveModel, eta(6), environment.beta_wave, eta(3));
    end

    [psi_ref, y_e] = ALOSpsi(eta(1), eta(2), Delta_h, gamma_h, h, R_switch, wpt);
    e_z = eta(3) - z_d(i);
    e_psi = ssa(eta(6) - psi_d);

    d_hat = zeros(6,1); wNorm = 0;
    if strcmp(ctrlName, 'ESO-NMPC')
        [d_hat, esoState] = eso_disturbance_observer(x, tau_prev, esoState, params);
    elseif strcmp(ctrlName, 'LB-NMPC')
        [d_hat, wNorm, rbfState] = rbfnn_disturbance_learner(x, tau_prev, rbfState, params);
    end

    if strcmp(ctrlName, 'ALOS-PID')
        ts = tic;
        alpha_z = zdot_d(i) - Kp_z * (e_z + z_int / T_z);
        sigma = R(3,:) * [nu(1:2); w_d] - alpha_z;
        gradJ = sigma * R(3,3);
        w_c_est = 0;
        if ~scCfg.severeCurrent
            nu_c_tmp = [R' * v_c_n; 0; 0; 0];
            w_c_est = nu_c_tmp(3);
            tau1_cmd = 0.9;
        else
            e_u = u_cruise - nu(1);
            tau1_cmd = params.D(1,1) * u_cruise + Kp_u * e_u + Ki_u * u_int;
            u_int = min(2.5, max(-2.5, u_int + h * e_u));
        end
        tau3 = params.netBuoyancy * R(3,3) + params.D(3,3) * (w_d - w_c_est) + Kp_w * (w_d - nu(3));
        tau6 = -Kp_psi * e_psi - Kd_psi * (nu(6) - r_d) - Ki_psi * psi_int;
        tau_cmd = [tau1_cmd; 0; tau3; 0; 0; tau6];
        f_cmd = B_inv * tau_cmd(allocAxes);
        solveMs = toc(ts) * 1000;
        z_int = z_int + h * e_z;
        w_d = w_d - h * k_grad * gradJ;
        psi_int = psi_int + h * e_psi;
    else
        xi_ref_seq = zeros(params.Np, 9);
        for j = 1:params.Np
            idx_j = min(i + j, N);
            psi_j = ssa(psi_d + j * h * r_d);
            xi_ref_seq(j, :) = [u_cruise, 0, zdot_d(idx_j), 0, 0, r_d, z_d(idx_j), 0, psi_j];
        end
        if strcmp(ctrlName, 'Nominal-NMPC')
            d_func = @(xp) zeros(6,1);
        elseif strcmp(ctrlName, 'ESO-NMPC')
            d_func = @(xp) d_hat;
        else
            d_func = @(xp) predictRbf(xp, rbfState);
        end
        [f_cmd, nmpcState, solveMs] = rti_nmpc_step(x, xi_ref_seq, d_func, nmpcState, params);
    end

    % Thruster quadratic law + saturation
    k_vec = params.k_pos * ones(6,1);
    k_vec(f_cmd < 0) = params.k_neg;
    rpm_cmd = 60 * sign(f_cmd) .* sqrt(abs(f_cmd) ./ k_vec);
    rpm_act = satlim(rpm_cmd, params.rpm_min * scCfg.rpmScale, params.rpm_max * scCfg.rpmScale);
    n_act = rpm_act / 60;
    tau_act = params.B * (k_vec .* n_act .* abs(n_act));
    tau_ext = tau_act + tau_wave1 + tau_wave2 + tau_gust;

    eta_log(i,:) = eta'; ye_log(i) = y_e; ez_log(i) = e_z;
    epsi_log(i) = rad2deg(e_psi); tau_log(i,:) = tau_act';
    rpm_log(i,:) = rpm_act'; dhat_log(i,:) = d_hat';
    wnorm_log(i) = wNorm; timeMs_log(i) = solveMs;

    % RK4 plant propagation with hydrodynamic uncertainty
    k1 = perturbedPlantRHS(x,            tau_ext, v_c_n, v_c_dot_n, params, scCfg);
    k2 = perturbedPlantRHS(x + 0.5*h*k1, tau_ext, v_c_n, v_c_dot_n, params, scCfg);
    k3 = perturbedPlantRHS(x + 0.5*h*k2, tau_ext, v_c_n, v_c_dot_n, params, scCfg);
    k4 = perturbedPlantRHS(x +     h*k3, tau_ext, v_c_n, v_c_dot_n, params, scCfg);
    x = x + (h/6) * (k1 + 2*k2 + 2*k3 + k4);
    tau_prev = tau_act;

    [psi_d, r_d] = LOSobserver(psi_d, r_d, psi_ref, h, K_f);
    r_d = sat(r_d, r_max);
end

e3d = sqrt(ye_log.^2 + ez_log.^2);
res.t = t; res.z_d = z_d; res.eta = eta_log; res.y_e = ye_log;
res.e_z = ez_log; res.e_psi = epsi_log; res.tau = tau_log;
res.rpm = rpm_log; res.wnorm = wnorm_log; res.timeMs = timeMs_log;
res.wpt = wpt;
res.metrics = struct( ...
    'RMSE_ye', sqrt(mean(ye_log.^2)), ...
    'RMSE_ez', sqrt(mean(ez_log.^2)), ...
    'RMSE_3D', sqrt(mean(e3d.^2)), ...
    'RMSE_psi', sqrt(mean(epsi_log.^2)), ...
    'Effort', trapz(t, sum(tau_log.^2, 2)), ...
    'MeanTimeMs', mean(timeMs_log));
end

function xdot = perturbedPlantRHS(x, tau_ext, v_c_n, v_c_dot_n, params, scCfg)
nu = x(1:6); eta = x(7:12); nu2 = nu(4:6);
R = Rzyx(eta(4), eta(5), eta(6));
v_c_b = R' * v_c_n;
nu_c = [v_c_b; 0; 0; 0];
nu_c_dot = [-Smtrx(nu2) * v_c_b + R' * v_c_dot_n; 0; 0; 0];
nu_r = nu - nu_c;

[~, CRB] = rbody(params.m, params.k44, params.k55, params.k66, nu2, params.r_bG);
MA_t = params.MA * (1 + scCfg.delta_MA);
M_t  = params.MRB + MA_t;
CA   = m2c(MA_t, nu_r);
D_nl = params.D * (1 + scCfg.delta_D);
for idx = 4:6
    D_nl(idx, idx) = D_nl(idx, idx) * (1 + params.kappa(idx-3) * abs(nu_r(idx)));
end
g_eta = gvect(params.W, params.buoyancy + scCfg.delta_B_N, eta(5), eta(4), params.r_bG, params.r_bB);
nudot = nu_c_dot + M_t \ (tau_ext - (CRB + CA + D_nl) * nu_r - g_eta);
J = eulerang(eta(4), eta(5), eta(6));
xdot = [nudot; J * nu];
end

function d = predictRbf(x, rbfState)
z = [x(1:6); x(10); x(11); sin(x(12)); cos(x(12))];
diff = rbfState.centers - z';
inv_s = [2.0, 3.0, 3.0, 2.0, 2.0, 1.5, 3.0, 3.0, 1.0, 1.0];
dist2 = sum((diff .* inv_s).^2, 2);
phi_b = [1.0; exp(-dist2 / (2.0 * rbfState.width^2))];
d = min(5.0, max(-5.0, rbfState.W' * phi_b + rbfState.K_r * rbfState.e_nu));
end

function [z, zdot] = depthReferenceLocal(t, depthTime, depthCommand, blendTime)
z = depthCommand(1) * ones(size(t));
zdot = zeros(size(t));
for j = 1:numel(depthTime)-1
    duration = depthTime(j+1) - depthTime(j);
    blend = min(blendTime, duration/2);
    speed = (depthCommand(j+1) - depthCommand(j)) / (duration - blend);
    elapsed = min(max(t - depthTime(j), 0), duration);
    rampUp = min(elapsed, blend);
    cruise = min(max(elapsed - blend, 0), duration - 2*blend);
    remRamp = min(duration - elapsed, blend);
    z = z + speed * (cruise + (rampUp.^2 + blend^2 - remRamp.^2) / (2*blend));
    zdot = zdot + speed * min(rampUp, remRamp) / blend;
end
end

function plotBenchmarkFigures(results)
sc2 = results.Scenario2;
t = sc2.LB_NMPC.t;
wpt = sc2.LB_NMPC.wpt;

figure('Name', 'Scenario 2: 3-D Tracking Comparison', 'Color', 'w', 'Position', [80 80 1100 680]);
subplot(2,2,1);
plot(wpt.pos.y, wpt.pos.x, 'ko--', 'LineWidth', 1.2); hold on;
plot(sc2.ALOS_PID.eta(:,2), sc2.ALOS_PID.eta(:,1), ':', 'LineWidth', 1.4);
plot(sc2.Nominal_NMPC.eta(:,2), sc2.Nominal_NMPC.eta(:,1), '-.', 'LineWidth', 1.4);
plot(sc2.ESO_NMPC.eta(:,2), sc2.ESO_NMPC.eta(:,1), '--', 'LineWidth', 1.4);
plot(sc2.LB_NMPC.eta(:,2), sc2.LB_NMPC.eta(:,1), '-', 'LineWidth', 1.9);
xlabel('East (m)'); ylabel('North (m)'); axis equal; grid on;
legend('Waypoints','ALOS-PID','Nominal-NMPC','ESO-NMPC','Proposed LB-NMPC');
title('Scenario 2: Horizontal Path');

subplot(2,2,2);
plot(t, sc2.LB_NMPC.z_d, 'k-', 'LineWidth', 1.5); hold on;
plot(t, sc2.ALOS_PID.eta(:,3), ':', 'LineWidth', 1.3);
plot(t, sc2.Nominal_NMPC.eta(:,3), '-.', 'LineWidth', 1.3);
plot(t, sc2.ESO_NMPC.eta(:,3), '--', 'LineWidth', 1.3);
plot(t, sc2.LB_NMPC.eta(:,3), '-', 'LineWidth', 1.8);
set(gca, 'YDir', 'reverse'); xlabel('Time (s)'); ylabel('Depth (m)'); grid on;
title('Scenario 2: Depth Tracking');

subplot(2,2,3);
plot(t, sqrt(sc2.ALOS_PID.y_e.^2 + sc2.ALOS_PID.e_z.^2), ':', 'LineWidth', 1.3); hold on;
plot(t, sqrt(sc2.Nominal_NMPC.y_e.^2 + sc2.Nominal_NMPC.e_z.^2), '-.', 'LineWidth', 1.3);
plot(t, sqrt(sc2.ESO_NMPC.y_e.^2 + sc2.ESO_NMPC.e_z.^2), '--', 'LineWidth', 1.3);
plot(t, sqrt(sc2.LB_NMPC.y_e.^2 + sc2.LB_NMPC.e_z.^2), '-', 'LineWidth', 1.8);
xlabel('Time (s)'); ylabel('3-D Error (m)'); grid on;
title('Scenario 2: Composite 3-D Tracking Error');

subplot(2,2,4);
plot(t, sc2.LB_NMPC.wnorm, 'LineWidth', 1.8);
xlabel('Time (s)'); ylabel('||W_{hat}||_F'); grid on;
title('Online RBFNN Weight Norm (UUB Verification)');
end
