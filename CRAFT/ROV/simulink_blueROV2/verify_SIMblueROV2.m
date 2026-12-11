function report = verify_SIMblueROV2(makePlots)
% verify_SIMblueROV2  End-to-end automated verification comparing:
%   Part A: Each of the 4 standalone Simulink testbenches against the
%           corresponding original MSS .m functions:
%             1. test_Guidance.slx       vs depthReference + ALOSpsi + LOSobserver
%             2. test_Controller.slx     vs SIMblueROV2 controller + thrust allocator
%             3. test_Environment.slx    vs oceanCurrents + waveForceRAO + waveDriftRAO
%             4. test_BlueROV2_Model.slx vs rk4(@blueROV2, ...)
%   Part B: Full closed-loop SIMblueROV2_System.slx (250 s) vs original
%           CRAFT/ROV/SIMblueROV2.m numerical loop across all 45 signals.
%
% Usage:
%   report = verify_SIMblueROV2();       % Build (if missing), verify, and plot
%   report = verify_SIMblueROV2(false);  % Verify without opening figures

if nargin < 1
    makePlots = true;
end

thisDir = fileparts(mfilename('fullpath'));
tbDir   = fullfile(thisDir, 'testbenches');
addpath(thisDir);
addpath(fullfile(thisDir, 'builders'));
addpath(tbDir);

% Build models automatically if not yet generated locally
if ~exist(fullfile(thisDir, 'SIMblueROV2_System.slx'), 'file') || ...
   ~exist(fullfile(tbDir, 'test_Guidance.slx'), 'file')
    build_all_SIMblueROV2(false);
end

simParams = init_SIMblueROV2();

fprintf('\n==================================================================\n');
fprintf(' PART A: STANDALONE MODULE TESTBENCH VERIFICATION\n');
fprintf('==================================================================\n');

report.guidance    = verifyGuidanceTestbench(simParams);
report.controller  = verifyControllerTestbench(simParams);
report.environment = verifyEnvironmentTestbench(simParams);
report.plant       = verifyPlantTestbench(simParams);

fprintf('\n==================================================================\n');
fprintf(' PART B: FULL CLOSED-LOOP SYSTEM VERIFICATION (250 s)\n');
fprintf('==================================================================\n');

report.fullSystem  = verifyFullSystem(simParams, makePlots);

fprintf('\n==================================================================\n');
fprintf(' VERIFICATION SUMMARY\n');
fprintf('==================================================================\n');
fprintf('  [Guidance Testbench]    max abs err = %.3e\n', report.guidance.maxErr);
fprintf('  [Controller Testbench]  max abs err = %.3e\n', report.controller.maxErr);
fprintf('  [Environment Testbench] max abs err = %.3e\n', report.environment.maxErr);
fprintf('  [Plant Testbench]       max abs err = %.3e\n', report.plant.maxErr);
fprintf('  [Full System eta]       max abs err = %.3e (m / rad)\n', report.fullSystem.maxErr_eta);
fprintf('  [Full System nu]        max abs err = %.3e (m/s / rad/s)\n', report.fullSystem.maxErr_nu);
fprintf('  [Full System rpm]       max abs err = %.3e (rpm)\n', report.fullSystem.maxErr_rpm);
fprintf('  [Full System waves]     max abs err = %.3e (N / Nm)\n', report.fullSystem.maxErr_wave);
fprintf('==================================================================\n');

end

% ==============================================================================
% A1. VERIFY test_Guidance.slx
% ==============================================================================
function res = verifyGuidanceTestbench(simParams)
simOut = sim('test_Guidance', 'ReturnWorkspaceOutputs', 'on');
data = getLoggedVar(simOut, 'test_guid_out');
t = (0:simParams.h:(size(data,1)-1)*simParams.h)';
eta_in = data(:, 1:6);
slx_out = data(:, 7:11); % [z_d, zdot_d, psi_d, r_d, y_e]

clear ALOSpsi;
n = size(data, 1);
ref_out = zeros(n, 5);
psi_d = simParams.guid.psi0;
r_d = 0;

for i = 1:n
    z_d = interp1(simParams.guid.t_ref, simParams.guid.z_d, min(t(i), simParams.guid.t_ref(end)));
    zdot_d = interp1(simParams.guid.t_ref, simParams.guid.zdot_d, min(t(i), simParams.guid.t_ref(end)));
    [psi_ref, y_e] = ALOSpsi(eta_in(i,1), eta_in(i,2), ...
        simParams.guid.Delta_h, simParams.guid.gamma_h, simParams.guid.Ts, ...
        simParams.guid.R_switch, simParams.guid.wpt);
    ref_out(i, :) = [z_d, zdot_d, psi_d, r_d, y_e];
    [psi_d, r_d] = LOSobserver(psi_d, r_d, psi_ref, simParams.guid.Ts, simParams.guid.K_f);
    r_d = sat(r_d, simParams.guid.r_max);
end

err = max(abs(slx_out - ref_out), [], 1);
res.perChannel = err;
res.maxErr = max(err);
fprintf('  test_Guidance       : maxErr = %.3e  [z_d=%.1e, zdot_d=%.1e, psi_d=%.1e, r_d=%.1e, y_e=%.1e]\n', ...
    res.maxErr, err(1), err(2), err(3), err(4), err(5));
end

% ==============================================================================
% A2. VERIFY test_Controller.slx
% ==============================================================================
function res = verifyControllerTestbench(simParams)
simOut = sim('test_Controller', 'ReturnWorkspaceOutputs', 'on');
data = getLoggedVar(simOut, 'test_ctrl_out');
n = size(data, 1);

z_d_in    = data(:, 1);
zdot_d_in = data(:, 2);
psi_d_in  = data(:, 3);
r_d_in    = data(:, 4);
nu_in     = data(:, 5:10);
eta_in    = data(:, 11:16);
nu_c_in   = data(:, 17:22);
slx_out   = data(:, 23:46); % [tau_ctrl(6), tau_cmd(6), rpm_cmd(6), rpm(6)]

ref_out = zeros(n, 24);
z_int = 0; w_d = 0; psi_int = 0;
c = simParams.ctrl;
a = simParams.alloc;

for i = 1:n
    nu = nu_in(i,:)'; eta = eta_in(i,:)'; nu_c = nu_c_in(i,:)';
    R = Rzyx(eta(4), eta(5), eta(6));
    e_z = eta(3) - z_d_in(i);
    alpha_z = zdot_d_in(i) - c.Kp_z * (e_z + z_int / c.T_z);
    sigma = R(3,:) * [nu(1:2); w_d] - alpha_z;
    gradJ = sigma * R(3,3);
    tau3 = c.netBuoyancy * R(3,3) + c.D33 * (w_d - nu_c(3)) + c.Kp_w * (w_d - nu(3));
    e_psi = ssa(eta(6) - psi_d_in(i));
    tau6 = -c.Kp_psi * e_psi - c.Kd_psi * (nu(6) - r_d_in(i)) - c.Ki_psi * psi_int;
    tau_cmd = [c.tau1; 0; tau3; 0; 0; tau6];

    thrust_cmd = a.B_inv * tau_cmd(a.axes);
    k = a.k_pos * ones(6,1);
    k(thrust_cmd < 0) = a.k_neg;
    rpm_cmd = 60 * sign(thrust_cmd) .* sqrt(abs(thrust_cmd) ./ k);
    rpm = satlim(rpm_cmd, a.rpm_min, a.rpm_max);
    n_rps = rpm / 60;
    tau_ctrl = a.B * (k .* n_rps .* abs(n_rps));

    ref_out(i, :) = [tau_ctrl', tau_cmd', rpm_cmd', rpm'];

    z_int   = z_int + c.Ts * e_z;
    w_d     = w_d - c.Ts * c.k_grad * gradJ;
    psi_int = psi_int + c.Ts * e_psi;
end

err = abs(slx_out - ref_out);
res.maxErr_tau  = max(max(err(:, 1:12)));
res.maxErr_rpm  = max(max(err(:, 13:24)));
res.maxErr      = max(err(:));
fprintf('  test_Controller     : maxErr = %.3e  [tau=%.1e, rpm=%.1e]\n', ...
    res.maxErr, res.maxErr_tau, res.maxErr_rpm);
end

% ==============================================================================
% A3. VERIFY test_Environment.slx
% ==============================================================================
function res = verifyEnvironmentTestbench(simParams)
simOut = sim('test_Environment', 'ReturnWorkspaceOutputs', 'on');
data = getLoggedVar(simOut, 'test_env_out');
n = size(data, 1);
t = (0:simParams.h:(n-1)*simParams.h)';

eta_in = data(:, 1:6);
nu_in  = data(:, 7:12);
slx_out = data(:, 13:36); % [nu_c(6), nu_c_dot(6), tau_wave1(6), tau_wave2(6)]

% Re-initialize reference waveModel identically
rng(1);
[~, waveModel] = waveInitialization(simParams.plant.vessel, simParams.wave.environment);
RAO_steps = max(1, round(simParams.wave.Ts / simParams.h));
Vr = hypot(simParams.curr.Vc, simParams.curr.vD_c);
gammaVc = atan2(simParams.curr.vD_c, simParams.curr.Vc);

ref_out = zeros(n, 24);
tau_w1 = zeros(6,1); tau_w2 = zeros(6,1);

for i = 1:n
    eta = eta_in(i,:)'; nu = nu_in(i,:)';
    [nu_c, nu_c_dot] = oceanCurrents(Vr, simParams.curr.betaVc, gammaVc, eta(4:6), nu(4:6));
    if mod(i-1, RAO_steps) == 0
        R = Rzyx(eta(4), eta(5), eta(6));
        U = [cos(eta(6)), sin(eta(6))] * R(1:2,:) * nu(1:3);
        [tau_w1, ~, waveModel] = waveForceRAO(t(i), waveModel, U, eta(6), simParams.wave.beta_wave, eta(3));
        tau_w2 = waveDriftRAO(waveModel, eta(6), simParams.wave.beta_wave, eta(3));
    end
    ref_out(i, :) = [nu_c', nu_c_dot', tau_w1', tau_w2'];
end

err = abs(slx_out - ref_out);
res.maxErr_curr  = max(max(err(:, 1:12)));
res.maxErr_wave1 = max(max(err(:, 13:18)));
res.maxErr_wave2 = max(max(err(:, 19:24)));
res.maxErr       = max(err(:));
fprintf('  test_Environment    : maxErr = %.3e  [curr=%.1e, wave1=%.1e, wave2=%.1e]\n', ...
    res.maxErr, res.maxErr_curr, res.maxErr_wave1, res.maxErr_wave2);
end

% ==============================================================================
% A4. VERIFY test_BlueROV2_Model.slx
% ==============================================================================
function res = verifyPlantTestbench(simParams)
simOut = sim('test_BlueROV2_Model', 'ReturnWorkspaceOutputs', 'on');
data = getLoggedVar(simOut, 'test_plant_out');
n = size(data, 1);
h = simParams.h;
t = (0:h:(n-1)*h)';
slx_x = data(:, 7:18); % [nu(6), eta(6)]

% Analytical open-loop wrench matching test_BlueROV2_Model.slx sources
tau_fn = @(tk) [1.5*(tk >= 2); 0; 2.5*(tk >= 8); 0; 0; 0.15*sin(0.25*tk)];
f_ode  = @(tk, xk) blueROV2(xk, tau_fn(tk), 0, 0, 0, simParams.wave.environment.w0);

ref_x = zeros(n, 12);
x = simParams.plant.x0;
for i = 1:n
    ref_x(i, :) = x';
    if i < n
        tk = t(i);
        k1 = f_ode(tk, x);
        k2 = f_ode(tk + h/2, x + (h/2)*k1);
        k3 = f_ode(tk + h/2, x + (h/2)*k2);
        k4 = f_ode(tk + h,   x + h*k3);
        x = x + (h/6)*(k1 + 2*k2 + 2*k3 + k4);
    end
end

err = abs(slx_x - ref_x);
res.maxErr_nu  = max(max(err(:, 1:6)));
res.maxErr_eta = max(max(err(:, 7:12)));
res.maxErr     = max(err(:));
fprintf('  test_BlueROV2_Model : maxErr = %.3e  [nu=%.1e, eta=%.1e]\n', ...
    res.maxErr, res.maxErr_nu, res.maxErr_eta);
end

% ==============================================================================
% B. VERIFY FULL CLOSED-LOOP SYSTEM (SIMblueROV2_System.slx vs SIMblueROV2.m)
% ==============================================================================
function res = verifyFullSystem(simParams, makePlots)
simOut = sim('SIMblueROV2_System', 'ReturnWorkspaceOutputs', 'on');
slx_data = getLoggedVar(simOut, 'simdata_slx'); % [N x 45]

% Run exact reference loop from CRAFT/ROV/SIMblueROV2.m (without spawning 6 figs)
ref_full = runReferenceSIMblueROV2(simParams);  % [N x 46]
ref_data = ref_full(:, 2:46);                   % [N x 45] (excluding z_ref col 1)

t = simParams.guid.t_ref;
diffMat = abs(slx_data - ref_data);

res.maxErr_z_d   = max(diffMat(:, 1));
res.maxErr_psi_d = max(diffMat(:, 2));
res.maxErr_y_e   = max(diffMat(:, 3));
res.maxErr_nu    = max(max(diffMat(:, 4:9)));
res.maxErr_eta   = max(max(diffMat(:, 10:15)));
res.maxErr_tau   = max(max(diffMat(:, 16:21)));
res.maxErr_wave  = max(max(diffMat(:, 22:33)));
res.maxErr_rpm   = max(max(diffMat(:, 34:45)));
res.maxErr_all   = max(diffMat(:));
res.slx_data     = slx_data;
res.ref_data     = ref_data;

fprintf('  z_d   max err : %.3e m\n',       res.maxErr_z_d);
fprintf('  psi_d max err : %.3e rad\n',     res.maxErr_psi_d);
fprintf('  y_e   max err : %.3e m\n',       res.maxErr_y_e);
fprintf('  nu    max err : %.3e m/s|rad/s\n', res.maxErr_nu);
fprintf('  eta   max err : %.3e m|rad\n',   res.maxErr_eta);
fprintf('  tau   max err : %.3e N|Nm\n',    res.maxErr_tau);
fprintf('  wave  max err : %.3e N|Nm\n',    res.maxErr_wave);
fprintf('  rpm   max err : %.3e rpm\n',     res.maxErr_rpm);

if makePlots
    plotComparison(t, ref_data, slx_data, simParams);
end
end

% ==============================================================================
% EXACT REFERENCE LOOP OF CRAFT/ROV/SIMblueROV2.m
% ==============================================================================
function simdata = runReferenceSIMblueROV2(simParams)
clear ALOSpsi;
h = simParams.h;
t = simParams.guid.t_ref;
nTimeSteps = length(t);

Vc = simParams.curr.Vc;
betaVc = simParams.curr.betaVc;
vD_c = simParams.curr.vD_c;
Vr = hypot(Vc, vD_c);
gammaVc = atan2(vD_c, Vc);

vessel = simParams.plant.vessel;
w0 = simParams.wave.environment.w0;
rng(1);
[environment, waveModel] = waveInitialization(vessel, simParams.wave.environment);
RAO_update_steps = max(1, round(simParams.RAO_update_period / h));

a = simParams.alloc;
c = simParams.ctrl;
g = simParams.guid;

x = simParams.plant.x0;
w_d = 0; z_int = 0; psi_d = g.psi0; r_d = 0; psi_int = 0;
simdata = zeros(nTimeSteps, 46);
tau_wave1 = zeros(6,1); tau_wave2 = zeros(6,1);

for i = 1:nTimeSteps
    nu = x(1:6);
    eta = x(7:12);
    phi = eta(4); theta = eta(5); psi = eta(6);
    R = Rzyx(phi, theta, psi);

    e_z = eta(3) - g.z_d(i);
    alpha_z = g.zdot_d(i) - c.Kp_z * (e_z + z_int / c.T_z);
    sigma = R(3,:) * [nu(1:2); w_d] - alpha_z;
    gradJ = sigma * R(3,3);

    nu_c = oceanCurrents(Vr, betaVc, gammaVc, eta(4:6), nu(4:6));
    tau3 = c.netBuoyancy * R(3,3) + c.D33 * (w_d - nu_c(3)) + c.Kp_w * (w_d - nu(3));

    [psi_ref, y_e] = ALOSpsi(eta(1), eta(2), g.Delta_h, g.gamma_h, h, g.R_switch, g.wpt);
    e_psi = ssa(psi - psi_d);
    tau6 = -c.Kp_psi * e_psi - c.Kd_psi * (nu(6) - r_d) - c.Ki_psi * psi_int;
    tau_cmd = [c.tau1; 0; tau3; 0; 0; tau6];

    thrust_cmd = a.B_inv * tau_cmd(a.axes);
    k = a.k_pos * ones(6,1);
    k(thrust_cmd < 0) = a.k_neg;
    rpm_cmd = 60 * sign(thrust_cmd) .* sqrt(abs(thrust_cmd) ./ k);
    rpm = satlim(rpm_cmd, a.rpm_min, a.rpm_max);
    n_rps = rpm / 60;
    tau = a.B * (k .* n_rps .* abs(n_rps));

    if mod(i-1, RAO_update_steps) == 0
        U = [cos(psi), sin(psi)] * R(1:2,:) * nu(1:3);
        [tau_wave1, ~, waveModel] = waveForceRAO(t(i), waveModel, U, psi, environment.beta_wave, eta(3));
        tau_wave2 = waveDriftRAO(waveModel, psi, environment.beta_wave, eta(3));
    end

    simdata(i,:) = [g.z_ref(i) g.z_d(i) psi_d y_e x' tau_cmd' ...
        tau_wave1' tau_wave2' rpm_cmd' rpm'];

    tau_ext = tau + tau_wave1 + tau_wave2;
    x = rk4(@blueROV2, h, x, tau_ext, Vc, betaVc, vD_c, w0);

    z_int = z_int + h * e_z;
    w_d = w_d - h * c.k_grad * gradJ;
    [psi_d, r_d] = LOSobserver(psi_d, r_d, psi_ref, h, g.K_f);
    r_d = sat(r_d, g.r_max);
    psi_int = psi_int + h * e_psi;
end
end

% ==============================================================================
% OVERLAY COMPARISON PLOTS
% ==============================================================================
function plotComparison(t, ref_data, slx_data, simParams)
figure('Name', 'SIMblueROV2: Original .m vs Pure Simulink Verification', ...
       'NumberTitle', 'off', 'Position', [80 80 1280 760]);

% 1. Depth tracking
subplot(2,2,1);
plot(t, ref_data(:,12), 'b-', 'LineWidth', 1.8); hold on;
plot(t, slx_data(:,12), 'r--', 'LineWidth', 1.4);
plot(t, ref_data(:,1),  'k:', 'LineWidth', 1.2);
set(gca, 'YDir', 'reverse'); grid on;
xlabel('Time (s)'); ylabel('Depth (m)');
title(sprintf('Depth (max err = %.2e m)', max(abs(slx_data(:,12)-ref_data(:,12)))));
legend('Original .m', 'Pure Simulink', 'Depth setpoint');

% 2. North-East Path
subplot(2,2,2);
plot(ref_data(:,11), ref_data(:,10), 'b-', 'LineWidth', 1.8); hold on;
plot(slx_data(:,11), slx_data(:,10), 'r--', 'LineWidth', 1.4);
plot(simParams.guid.wpt.pos.y, simParams.guid.wpt.pos.x, 'ko:', 'LineWidth', 1.0);
axis equal; grid on;
xlabel('East (m)'); ylabel('North (m)');
title(sprintf('NE Path (max err = %.2e m)', max(max(abs(slx_data(:,10:11)-ref_data(:,10:11))))));
legend('Original .m', 'Pure Simulink', 'Waypoints');

% 3. Heading tracking
subplot(2,2,3);
plot(t, rad2deg(ref_data(:,15)), 'b-', 'LineWidth', 1.8); hold on;
plot(t, rad2deg(slx_data(:,15)), 'r--', 'LineWidth', 1.4);
plot(t, rad2deg(ref_data(:,2)),  'k:', 'LineWidth', 1.2);
grid on;
xlabel('Time (s)'); ylabel('Heading (deg)');
title(sprintf('Heading (max err = %.2e deg)', max(abs(rad2deg(slx_data(:,15)-ref_data(:,15))))));
legend('Original .m', 'Pure Simulink', 'ALOS psi_d');

% 4. Thruster 1 & 5 RPM
subplot(2,2,4);
plot(t, ref_data(:,40), 'b-', 'LineWidth', 1.5); hold on;
plot(t, slx_data(:,40), 'r--', 'LineWidth', 1.2);
plot(t, ref_data(:,44), 'g-', 'LineWidth', 1.5);
plot(t, slx_data(:,44), 'm--', 'LineWidth', 1.2);
grid on;
xlabel('Time (s)'); ylabel('Thruster Speed (rpm)');
title(sprintf('Thruster RPM (max err = %.2e rpm)', max(max(abs(slx_data(:,40:45)-ref_data(:,40:45))))));
legend('T1 .m', 'T1 Simulink', 'T5 .m', 'T5 Simulink');
end

function val = getLoggedVar(simOut, varName)
if isa(simOut, 'Simulink.SimulationOutput') && any(strcmp(simOut.who, varName))
    val = simOut.get(varName);
else
    val = evalin('base', varName);
end
end
