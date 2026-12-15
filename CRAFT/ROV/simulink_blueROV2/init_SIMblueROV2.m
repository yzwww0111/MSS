function simParams = init_SIMblueROV2()
% init_SIMblueROV2  Initialize all workspace parameters for the pure Simulink
% implementation of SIMblueROV2.m (BlueROV2, 6 T200 thrusters, MATLAB R2026a).
%
% Usage:
%   simParams = init_SIMblueROV2();
%
% Every numeric value and initialization sequence matches CRAFT/ROV/SIMblueROV2.m
% and CRAFT/ROV/models/blueROV2.m so that the Simulink model reproduces the
% original .m simulation results.

% Ensure THIS repo's MSS folders take priority over any MATLAB Add-Ons copy
thisDir = fileparts(mfilename('fullpath'));
mssRoot = fileparts(fileparts(fileparts(thisDir)));
bPath = which('blueROV2');
if isempty(bPath) || ~startsWith(bPath, mssRoot, 'IgnoreCase', true)
    for sub = {'LIBRARY', 'HYDRO', 'GNC', 'CRAFT'}
        sd = fullfile(mssRoot, sub{1});
        if exist(sd, 'dir')
            addpath(genpath(sd), '-begin');
        end
    end
end
buildersDir = fullfile(thisDir, 'builders');
if exist(buildersDir, 'dir') && isempty(which('populate_Guidance'))
    addpath(buildersDir, '-begin');
end

% ------------------------------------------------------------------------------
% 1. SIMULATION TIMING
% ------------------------------------------------------------------------------
h = 0.05;                            % Fixed-step RK4 / discrete control step (s)
T_final = 250;                       % Final simulation time (s)
RAO_update_period = 0.1;             % Wave RAO update interval (s)

simParams.h = h;
simParams.T_final = T_final;
simParams.RAO_update_period = RAO_update_period;

% ------------------------------------------------------------------------------
% 2. WAYPOINTS & DEPTH SCHEDULE
% ------------------------------------------------------------------------------
wpt.pos.x = [0  0   9  16  16];      % North waypoints (m)
wpt.pos.y = [0  9  19  19   0];      % East waypoints (m)
depthTime = [0 20 105 150 220];      % Depth command breakpoints (s)
depthCommand = [1.4 1.4 6 6 2.3];    % Shallow, descend, hold, and ascend (m)
depthBlendTime = 6;                  % Positive depth-rate blend duration (s)

t_ref = (0:h:T_final)';
z_ref = interp1(depthTime, depthCommand, ...
    min(max(t_ref, depthTime(1)), depthTime(end)), 'linear');
[z_d_table, zdot_d_table] = localDepthReference(t_ref, depthTime, depthCommand, depthBlendTime);

% Precompute ALOS waypoint segment table [4 x nWpt] = [xk; yk; pi_h; d]
% Last column extends along final bearing by R = 1e10 (exact match to ALOSpsi.m)
nWpt = numel(wpt.pos.x);
bearing_last = atan2(wpt.pos.y(nWpt) - wpt.pos.y(nWpt-1), ...
                     wpt.pos.x(nWpt) - wpt.pos.x(nWpt-1));
R_ext = 1e10;
wpt_x_ext = [wpt.pos.x(:); wpt.pos.x(nWpt) + R_ext * cos(bearing_last)];
wpt_y_ext = [wpt.pos.y(:); wpt.pos.y(nWpt) + R_ext * sin(bearing_last)];

seg_xk   = wpt.pos.x(:)';
seg_yk   = wpt.pos.y(:)';
seg_dx   = (wpt_x_ext(2:end) - wpt_x_ext(1:end-1))';
seg_dy   = (wpt_y_ext(2:end) - wpt_y_ext(1:end-1))';
seg_pi_h = atan2(seg_dy, seg_dx);
seg_d    = hypot(seg_dx, seg_dy);
seg_table = [seg_xk; seg_yk; seg_pi_h; seg_d]; % [4 x nWpt]

% ------------------------------------------------------------------------------
% 3. OCEAN CURRENT & WAVE ENVIRONMENT
% ------------------------------------------------------------------------------
Vc = 0.06;                           % Horizontal current speed (m/s)
betaVc = deg2rad(30);                % Current direction in NED (rad)
vD_c = 0.02;                         % Vertical current velocity, down (m/s)

environment.Hs = 0.20;               % Significant wave height (m)
environment.w0 = 3;                  % Wave peak and PM weighting parameter (rad/s)
environment.beta_wave = deg2rad(75); % Mean wave direction in NED (rad)
environment.spectrumType = 'JONSWAP';
environment.spreadingFlag = true;
environment.numFreqIntervals = 100;
environment.numDirections = 24;

% ------------------------------------------------------------------------------
% 4. VESSEL HYDRODYNAMICS & INITIAL STATE (FROM blueROV2.m)
% ------------------------------------------------------------------------------
psi0 = atan2(wpt.pos.y(2) - wpt.pos.y(1), wpt.pos.x(2) - wpt.pos.x(1));
nu0 = [0.2; 0; 0; 0; 0; 0];
eta0 = [wpt.pos.x(1); wpt.pos.y(1); depthCommand(1); 0; 0; psi0];
x0 = [nu0; eta0];

clear blueROV2;
[~, vessel, B] = blueROV2(x0, zeros(6,1), Vc, betaVc, vD_c, environment.w0);

rng(1); % Reproducible wave realization (matches SIMblueROV2.m)
[environment, waveModel] = waveInitialization(vessel, environment);

% ------------------------------------------------------------------------------
% 5. PLANT CONSTANTS (Pure Matrix Parameters for BlueROV2_Model)
% ------------------------------------------------------------------------------
m = vessel.main.m;
g = vessel.main.g;
rho = vessel.main.rho;
nabla = vessel.main.nabla;
W = m * g;
buoyancy = rho * g * nabla;
r_bG = vessel.r_bG(:);
r_bB = vessel.r_bB(:);

simParams.plant.nu0 = nu0;
simParams.plant.eta0 = eta0;
simParams.plant.x0 = x0;
simParams.plant.m = m;
simParams.plant.g = g;
simParams.plant.W = W;
simParams.plant.buoyancy = buoyancy;
simParams.plant.W_minus_B = W - buoyancy;
simParams.plant.r_bG = r_bG;
simParams.plant.r_bB = r_bB;
simParams.plant.moment_arm_g = r_bG * W - r_bB * buoyancy; % g(4:6) = r3 x moment_arm_g
simParams.plant.I_G = m * diag([vessel.main.k44^2, vessel.main.k55^2, vessel.main.k66^2]);
simParams.plant.H_rG = Hmtrx(r_bG);
simParams.plant.H_rG_T = simParams.plant.H_rG';
simParams.plant.M = vessel.M;
simParams.plant.Minv = vessel.Minv;
simParams.plant.MA_sym = 0.5 * (vessel.MA + vessel.MA');
simParams.plant.D = vessel.D;
simParams.plant.d_nl_456 = diag(vessel.D(4:6,4:6)) .* vessel.powerBased.nonlinear_456(:);
simParams.plant.P_rot_to_6 = [zeros(3,3); eye(3)]; % Maps 3x1 rotational vector -> 6x1
simParams.plant.vessel = vessel; % Retained for plotting & verification metadata

% ------------------------------------------------------------------------------
% 6. THRUST ALLOCATION CONSTANTS (6 T200 Thrusters, 5-Axis Allocation)
% ------------------------------------------------------------------------------
allocationAxes = [1 2 3 4 6];
B_c = B(allocationAxes, :);
B_inv = B_c' * invQR(B_c * B_c');

simParams.alloc.axes = allocationAxes;
simParams.alloc.nThrusters = size(B, 2);
simParams.alloc.B = B;
simParams.alloc.B_inv = B_inv;
simParams.alloc.k_pos = 0.01466;
simParams.alloc.k_neg = 0.01169;
simParams.alloc.k_pos_vec = simParams.alloc.k_pos * ones(size(B,2), 1);
simParams.alloc.k_neg_vec = simParams.alloc.k_neg * ones(size(B,2), 1);
simParams.alloc.rpm_min = -3464.7;
simParams.alloc.rpm_max = 3533.4;

% ------------------------------------------------------------------------------
% 7. CONTROLLER CONSTANTS (Depth Gradient + Heading PID)
% ------------------------------------------------------------------------------
netBuoyancy = buoyancy - W;
wn_psi = 2.5;
zeta_psi = 1.0;
Kp_psi = vessel.M(6,6) * wn_psi^2;
Kd_psi = vessel.M(6,6) * 2 * zeta_psi * wn_psi;
Ki_psi = 0.08 * Kp_psi * wn_psi;

simParams.ctrl.Ts = h;
simParams.ctrl.tau1 = 0.9;
simParams.ctrl.Kp_z = 0.09;
simParams.ctrl.T_z = 60;
simParams.ctrl.k_grad = 1.2;
simParams.ctrl.Kp_w = 2.0 * vessel.M(3,3);
simParams.ctrl.netBuoyancy = netBuoyancy;
simParams.ctrl.D33 = vessel.D(3,3);
simParams.ctrl.Kp_psi = Kp_psi;
simParams.ctrl.Kd_psi = Kd_psi;
simParams.ctrl.Ki_psi = Ki_psi;
simParams.ctrl.K_tau3 = [netBuoyancy, vessel.D(3,3), 2.0 * vessel.M(3,3)]; % [1x3] matrix gain
simParams.ctrl.K_pid_psi = -[Kp_psi, Kd_psi, Ki_psi];                      % [1x3] matrix gain

% ------------------------------------------------------------------------------
% 8. REFERENCE & ALOS GUIDANCE CONSTANTS
% ------------------------------------------------------------------------------
K_f = 0.4;
wn_obs = K_f + sqrt(K_f);

simParams.guid.Ts = h;
simParams.guid.wpt = wpt;
simParams.guid.wpt_x = wpt.pos.x(:);
simParams.guid.wpt_y = wpt.pos.y(:);
simParams.guid.nWpt = nWpt;
simParams.guid.seg_table = seg_table;           % [4 x nWpt] = [xk; yk; pi_h; d]
simParams.guid.Delta_h = 3;
simParams.guid.Delta_h_sq = 3^2;
simParams.guid.gamma_h = 0.025;
simParams.guid.R_switch = 1.5;
simParams.guid.K_f = K_f;
simParams.guid.wn_obs = wn_obs;
simParams.guid.wn_obs_sq = wn_obs^2;
simParams.guid.two_wn_obs = 2 * wn_obs;
simParams.guid.r_max = deg2rad(30);
simParams.guid.psi0 = psi0;
simParams.guid.depthTime = depthTime;
simParams.guid.depthCommand = depthCommand;
simParams.guid.depthBlendTime = depthBlendTime;
simParams.guid.t_ref = t_ref;
simParams.guid.z_ref = z_ref;
simParams.guid.z_d = z_d_table;
simParams.guid.zdot_d = zdot_d_table;

% ------------------------------------------------------------------------------
% 9. OCEAN CURRENT CONSTANTS
% ------------------------------------------------------------------------------
simParams.curr.Vc = Vc;
simParams.curr.betaVc = betaVc;
simParams.curr.vD_c = vD_c;
simParams.curr.v_c_n = [Vc * cos(betaVc); Vc * sin(betaVc); vD_c];

% ------------------------------------------------------------------------------
% 10. WAVE DISTURBANCE CONSTANTS (1st-order Force RAO & 2nd-order Mean Drift)
% ------------------------------------------------------------------------------
nFreq = numel(waveModel.Omega);
nDir = numel(waveModel.mu);
nAng = numel(waveModel.raoAngles);

RAO_re_2d = zeros(6 * nFreq, nAng);
RAO_im_2d = zeros(6 * nFreq, nAng);
for dof = 1:6
    rows = (dof - 1) * nFreq + (1:nFreq);
    RAO_re_2d(rows, :) = waveModel.RAO_re{dof};
    RAO_im_2d(rows, :) = waveModel.RAO_im{dof};
end

driftCoeff_2d = zeros(3 * nFreq, nAng);
for j = 1:3
    rows = (j - 1) * nFreq + (1:nFreq);
    driftCoeff_2d(rows, :) = waveModel.driftCoeff{j};
end

dTheta = waveModel.raoAngles(2) - waveModel.raoAngles(1);

simParams.wave.Ts = RAO_update_period;
simParams.wave.halfTs = 0.5 * RAO_update_period;
simParams.wave.environment = environment;
simParams.wave.beta_wave = environment.beta_wave;
simParams.wave.g = waveModel.g;
simParams.wave.Omega = waveModel.Omega(:);                       % [nFreq x 1]
simParams.wave.Omega_grid = repmat(waveModel.Omega(:), 1, nDir); % [nFreq x nDir]
simParams.wave.waveNumber = (waveModel.Omega(:).^2) / waveModel.g; % [nFreq x 1]
simParams.wave.mu = waveModel.mu(:)';                            % [1 x nDir]
simParams.wave.Amp = waveModel.Amp;                              % [nFreq x nDir]
simParams.wave.AmpSq = waveModel.Amp.^2;                         % [nFreq x nDir]
simParams.wave.randomPhases = waveModel.randomPhases;            % [nFreq x nDir]
simParams.wave.zeros_grid = zeros(nFreq, nDir);                  % [nFreq x nDir]
simParams.wave.ones_nFreq_1 = ones(nFreq, 1);                    % [nFreq x 1]
simParams.wave.ones_1_nDir = ones(1, nDir);                      % [1 x nDir]
simParams.wave.ones_6nFreq_1 = ones(6 * nFreq, 1);               % [6*nFreq x 1]
simParams.wave.ones_3nFreq_1 = ones(3 * nFreq, 1);               % [3*nFreq x 1]
simParams.wave.raoAngles = waveModel.raoAngles(:);               % [nAng x 1]
simParams.wave.dTheta = dTheta;
simParams.wave.inv_dTheta = 1 / dTheta;
simParams.wave.maxAngIdx0 = nAng - 2;                            % max 0-based floor index
simParams.wave.raoReferenceDepth = waveModel.raoReferenceDepth;
simParams.wave.RAO_re_2d = RAO_re_2d;                            % [6*nFreq x nAng]
simParams.wave.RAO_im_2d = RAO_im_2d;                            % [6*nFreq x nAng]
simParams.wave.driftCoeff_2d = driftCoeff_2d;                    % [3*nFreq x nAng]
simParams.wave.nFreq = nFreq;
simParams.wave.nDir = nDir;
simParams.wave.P_126 = [1 0 0; 0 1 0; 0 0 0; 0 0 0; 0 0 0; 0 0 1]; % [6 x 3]

% ------------------------------------------------------------------------------
% 11. REAL-TIME 3-D ANIMATION VIEWER SETTINGS
% ------------------------------------------------------------------------------
simParams.anim.enable = true;        % Set false for headless/fast batch runs
simParams.anim.Ts = 0.20;            % Animation refresh interval (s)
simParams.anim.vehicleScale = 3.0;   % Visual scale factor for 0.45m ROV in 20m arena
simParams.anim.pauseSec = 0.0;       % Optional extra wall-clock delay per frame (s)

% Export to base workspace for Simulink block parameters
assignin('base', 'simParams', simParams);
fprintf('[init_SIMblueROV2] Initialized simParams for BlueROV2 (h=%.2fs, T=%.0fs, RAO Ts=%.2fs).\n', ...
    h, T_final, RAO_update_period);

end

% ------------------------------------------------------------------------------
% LOCAL HELPER: TRAPEZOIDAL DEPTH REFERENCE (Identical to SIMblueROV2.m)
% ------------------------------------------------------------------------------
function [z, zdot] = localDepthReference(t, depthTime, depthCommand, blendTime)
z = depthCommand(1) * ones(size(t));
zdot = zeros(size(t));

for j = 1:numel(depthTime)-1
    duration = depthTime(j+1) - depthTime(j);
    blend = min(blendTime, duration/2);
    speed = (depthCommand(j+1) - depthCommand(j)) / (duration - blend);
    elapsed = min(max(t - depthTime(j), 0), duration);

    rampUp = min(elapsed, blend);
    cruise = min(max(elapsed - blend, 0), duration - 2*blend);
    remainingRamp = min(duration - elapsed, blend);
    z = z + speed * (cruise + (rampUp.^2 + blend^2 - remainingRamp.^2) / (2*blend));
    zdot = zdot + speed * min(rampUp, remainingRamp) / blend;
end
end
