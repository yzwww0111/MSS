function report = verify_SIMblueROV2(makePlots, runAllL2Smoke)
% verify_SIMblueROV2  End-to-end automated verification (using native Simulink
% Signal Logging `logsout`) comparing:
%   Part A: 4 Level-1 standalone testbenches (test_L1_*) vs original MSS .m
%   Part B: 15 Level-2 standalone testbenches (test_L2_*) compile & run check
%   Part C: Full closed-loop SIMblueROV2_System.slx (250 s) vs original
%           CRAFT/ROV/SIMblueROV2.m across all 45 channels via `logsout`.
%
% Usage:
%   report = verify_SIMblueROV2();            % Verify all & plot overlays
%   report = verify_SIMblueROV2(false, true); % Headless verification

if nargin < 1, makePlots = true; end
if nargin < 2, runAllL2Smoke = true; end

thisDir = fileparts(mfilename('fullpath'));
l1Dir   = fullfile(thisDir, 'testbenches', 'level1');
l2Dir   = fullfile(thisDir, 'testbenches', 'level2');
addpath(thisDir);
addpath(fullfile(thisDir, 'builders'));

% Build models automatically if not yet generated locally
if ~exist(fullfile(thisDir, 'SIMblueROV2_System.slx'), 'file') || ...
   ~exist(fullfile(l1Dir, 'test_L1_Guidance.slx'), 'file') || ...
   ~exist(fullfile(l2Dir, 'test_L2_Depth_Reference.slx'), 'file')
    build_all_SIMblueROV2(false);
end
addpath(l1Dir);
addpath(l2Dir);

simParams = init_SIMblueROV2();

fprintf('\n==================================================================\n');
fprintf(' PART A: LEVEL-1 STANDALONE TESTBENCH VERIFICATION (logsout)\n');
fprintf('==================================================================\n');
report.guidance    = verifyL1Guidance(simParams);
report.controller  = verifyL1Controller(simParams);
report.environment = verifyL1Environment(simParams);
report.plant       = verifyL1Plant(simParams);

if runAllL2Smoke
    fprintf('\n==================================================================\n');
    fprintf(' PART B: 15 LEVEL-2 STANDALONE TESTBENCH RUN CHECK\n');
    fprintf('==================================================================\n');
    l2Models = { ...
        'test_L2_Depth_Reference', 'test_L2_ALOS_Guidance', 'test_L2_LOS_Observer', ...
        'test_L2_Depth_Gradient_Controller', 'test_L2_Heading_PID_Controller', 'test_L2_Thrust_Allocation', ...
        'test_L2_Ocean_Current', 'test_L2_Wave_Encounter_Kinematics', ...
        'test_L2_Wave_Force_1stOrder_RAO', 'test_L2_Wave_Drift_2ndOrder_RAO', ...
        'test_L2_RigidBody_Coriolis_CRB', 'test_L2_AddedMass_Coriolis_CA', ...
        'test_L2_Hydrodynamic_Damping_D', 'test_L2_Restoring_Forces_g', 'test_L2_Kinematics_6DOF'};
    report.l2Passed = true(1, numel(l2Models));
    for k = 1:numel(l2Models)
        try
            simOut = sim(l2Models{k}, 'ReturnWorkspaceOutputs', 'on');
            logs = simOut.get('logsout');
            fprintf('  [PASS] %-36s (%d logged signals)\n', l2Models{k}, logs.numElements);
        catch ME
            report.l2Passed(k) = false;
            fprintf('  [FAIL] %-36s : %s\n', l2Models{k}, ME.message);
        end
    end
end

fprintf('\n==================================================================\n');
fprintf(' PART C: FULL CLOSED-LOOP SYSTEM VERIFICATION (250 s, logsout)\n');
fprintf('==================================================================\n');
report.fullSystem = verifyFullSystem(simParams, makePlots);

fprintf('\n==================================================================\n');
fprintf(' VERIFICATION SUMMARY\n');
fprintf('==================================================================\n');
fprintf('  [L1 Guidance]        max abs err = %.3e\n', report.guidance.maxErr);
fprintf('  [L1 Controller]      max abs err = %.3e\n', report.controller.maxErr);
fprintf('  [L1 Environment]     max abs err = %.3e\n', report.environment.maxErr);
fprintf('  [L1 BlueROV2_Model]  max abs err = %.3e\n', report.plant.maxErr);
if runAllL2Smoke
    fprintf('  [L2 Testbenches]     %d / %d passed\n', sum(report.l2Passed), numel(report.l2Passed));
end
fprintf('  [Full System eta]    max abs err = %.3e (m / rad)\n', report.fullSystem.maxErr_eta);
fprintf('  [Full System nu]     max abs err = %.3e (m/s / rad/s)\n', report.fullSystem.maxErr_nu);
fprintf('  [Full System rpm]    max abs err = %.3e (rpm)\n', report.fullSystem.maxErr_rpm);
fprintf('  [Full System waves]  max abs err = %.3e (N / Nm)\n', report.fullSystem.maxErr_wave);
fprintf('==================================================================\n');
end

% ==============================================================================
% A1. VERIFY test_L1_Guidance.slx
% ==============================================================================
function res = verifyL1Guidance(simParams)
simOut = sim('test_L1_Guidance', 'ReturnWorkspaceOutputs', 'on');
logs = simOut.get('logsout');
t = (0:simParams.h:80)';

eta_in  = getSignal(logs, 'eta_in', t);
slx_out = [getSignal(logs,'z_d',t), getSignal(logs,'zdot_d',t), ...
           getSignal(logs,'psi_d',t), getSignal(logs,'r_d',t), getSignal(logs,'y_e',t)];

clear ALOSpsi;
n = numel(t);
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
fprintf('  test_L1_Guidance       : maxErr = %.3e  [z_d=%.1e, zdot_d=%.1e, psi_d=%.1e, r_d=%.1e, y_e=%.1e]\n', ...
    res.maxErr, err(1), err(2), err(3), err(4), err(5));
end

% ==============================================================================
% A2. VERIFY test_L1_Controller.slx
% ==============================================================================
function res = verifyL1Controller(simParams)
simOut = sim('test_L1_Controller', 'ReturnWorkspaceOutputs', 'on');
logs = simOut.get('logsout');
t = (0:simParams.h:30)';
n = numel(t);

z_d_in    = getSignal(logs, 'z_d_in', t);
zdot_d_in = getSignal(logs, 'zdot_d_in', t);
psi_d_in  = getSignal(logs, 'psi_d_in', t);
r_d_in    = getSignal(logs, 'r_d_in', t);
nu_in     = getSignal(logs, 'nu_in', t);
eta_in    = getSignal(logs, 'eta_in', t);
nu_c_in   = getSignal(logs, 'nu_c_in', t);
slx_out   = [getSignal(logs,'tau_ctrl',t), getSignal(logs,'tau_cmd',t), ...
             getSignal(logs,'rpm_cmd',t),  getSignal(logs,'rpm',t)];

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
res.maxErr_tau = max(max(err(:, 1:12)));
res.maxErr_rpm = max(max(err(:, 13:24)));
res.maxErr     = max(err(:));
fprintf('  test_L1_Controller     : maxErr = %.3e  [tau=%.1e, rpm=%.1e]\n', ...
    res.maxErr, res.maxErr_tau, res.maxErr_rpm);
end

% ==============================================================================
% A3. VERIFY test_L1_Environment.slx
% ==============================================================================
function res = verifyL1Environment(simParams)
simOut = sim('test_L1_Environment', 'ReturnWorkspaceOutputs', 'on');
logs = simOut.get('logsout');
t = (0:simParams.h:40)';
n = numel(t);

eta_in  = getSignal(logs, 'eta_in', t);
nu_in   = getSignal(logs, 'nu_in', t);
slx_out = [getSignal(logs,'nu_c',t), getSignal(logs,'nu_c_dot',t), ...
           getSignal(logs,'tau_wave1',t), getSignal(logs,'tau_wave2',t)];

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
fprintf('  test_L1_Environment    : maxErr = %.3e  [curr=%.1e, wave1=%.1e, wave2=%.1e]\n', ...
    res.maxErr, res.maxErr_curr, res.maxErr_wave1, res.maxErr_wave2);
end

% ==============================================================================
% A4. VERIFY test_L1_BlueROV2_Model.slx
% ==============================================================================
function res = verifyL1Plant(simParams)
simOut = sim('test_L1_BlueROV2_Model', 'ReturnWorkspaceOutputs', 'on');
logs = simOut.get('logsout');
h = simParams.h;
t = (0:h:40)';
n = numel(t);
slx_x = [getSignal(logs, 'nu', t), getSignal(logs, 'eta', t)];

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
fprintf('  test_L1_BlueROV2_Model : maxErr = %.3e  [nu=%.1e, eta=%.1e]\n', ...
    res.maxErr, res.maxErr_nu, res.maxErr_eta);
end

% ==============================================================================
% C. VERIFY FULL CLOSED-LOOP SYSTEM (SIMblueROV2_System.slx vs SIMblueROV2.m)
% ==============================================================================
function res = verifyFullSystem(simParams, makePlots)
prevAnim = simParams.anim.enable;
simParams.anim.enable = logical(makePlots);
assignin('base', 'simParams', simParams);
cleanupAnim = onCleanup(@() assignin('base', 'simParams', setfield(simParams, 'anim', setfield(simParams.anim, 'enable', prevAnim)))); %#ok<SFLD,NASGU>

simOut = sim('SIMblueROV2_System', 'ReturnWorkspaceOutputs', 'on');
logs = simOut.get('logsout');
t = simParams.guid.t_ref;

slx_data = [ ...
    getSignal(logs, 'z_d', t), ...
    getSignal(logs, 'psi_d', t), ...
    getSignal(logs, 'y_e', t), ...
    getSignal(logs, 'nu', t), ...
    getSignal(logs, 'eta', t), ...
    getSignal(logs, 'tau_cmd', t), ...
    getSignal(logs, 'tau_wave1', t), ...
    getSignal(logs, 'tau_wave2', t), ...
    getSignal(logs, 'rpm_cmd', t), ...
    getSignal(logs, 'rpm', t)];

ref_full = runReferenceSIMblueROV2(simParams);
ref_data = ref_full(:, 2:46);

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
% ROBUST SIGNAL LOGGING EXTRACTOR (handles scalar/1-D/2-D & ZOH multi-rate)
% ==============================================================================
function mat = getSignal(logsout, sigName, t_target)
elem = logsout.getElement(sigName);
ts   = elem.Values;
t_s  = ts.Time(:);
raw  = ts.Data;

if numel(t_s) == 1
    % Constant block (SampleTime = Inf) logs a single sample at t = 0
    row = reshape(raw, 1, []);
    mat = repmat(row, numel(t_target), 1);
    return;
end

if ndims(raw) == 3
    % [M x 1 x N] -> [N x M]
    mat = permute(raw, [3 1 2]);
    mat = reshape(mat, size(mat, 1), []);
elseif isvector(raw)
    mat = raw(:);
else
    mat = raw;
end

if numel(t_s) ~= numel(t_target) || max(abs(t_s - t_target)) > 1e-9
    % Zero-order hold resampling for multi-rate signals (e.g. Ts=0.10s -> 0.05s)
    mat = interp1(t_s, mat, t_target, 'previous', 'extrap');
end
end

% ==============================================================================
% OVERLAY COMPARISON PLOTS
% ==============================================================================
function plotComparison(t, ref_data, slx_data, simParams)
figure('Name', 'SIMblueROV2: Original .m vs Pure Simulink Verification (logsout)', ...
       'NumberTitle', 'off', 'Position', [80 80 1280 760]);

subplot(2,2,1);
plot(t, ref_data(:,12), 'b-', 'LineWidth', 1.8); hold on;
plot(t, slx_data(:,12), 'r--', 'LineWidth', 1.4);
plot(t, ref_data(:,1),  'k:', 'LineWidth', 1.2);
set(gca, 'YDir', 'reverse'); grid on;
xlabel('Time (s)'); ylabel('Depth (m)');
title(sprintf('Depth (max err = %.2e m)', max(abs(slx_data(:,12)-ref_data(:,12)))));
legend('Original .m', 'Pure Simulink', 'Depth setpoint');

subplot(2,2,2);
plot(ref_data(:,11), ref_data(:,10), 'b-', 'LineWidth', 1.8); hold on;
plot(slx_data(:,11), slx_data(:,10), 'r--', 'LineWidth', 1.4);
plot(simParams.guid.wpt.pos.y, simParams.guid.wpt.pos.x, 'ko:', 'LineWidth', 1.0);
axis equal; grid on;
xlabel('East (m)'); ylabel('North (m)');
title(sprintf('NE Path (max err = %.2e m)', max(max(abs(slx_data(:,10:11)-ref_data(:,10:11))))));
legend('Original .m', 'Pure Simulink', 'Waypoints');

subplot(2,2,3);
plot(t, rad2deg(ref_data(:,15)), 'b-', 'LineWidth', 1.8); hold on;
plot(t, rad2deg(slx_data(:,15)), 'r--', 'LineWidth', 1.4);
plot(t, rad2deg(ref_data(:,2)),  'k:', 'LineWidth', 1.2);
grid on;
xlabel('Time (s)'); ylabel('Heading (deg)');
title(sprintf('Heading (max err = %.2e deg)', max(abs(rad2deg(slx_data(:,15)-ref_data(:,15))))));
legend('Original .m', 'Pure Simulink', 'ALOS psi_d');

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
