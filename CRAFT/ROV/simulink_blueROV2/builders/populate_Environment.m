function populate_Environment(subPath)
% populate_Environment  Populate a pure-Simulink Environment subsystem combining:
%   1. Ocean_Current    (Continuous) : 3-D irrotational NED current -> BODY
%      nu_c, nu_c_dot (matches LIBRARY/environment/oceanCurrents.m)
%   2. Wave_Disturbance (Ts = 0.10s) : 1st-order directional wave force RAO +
%      2nd-order mean wave drift RAO with depth attenuation and trapezoidal
%      encounter phase accumulation (matches waveForceRAO.m & waveDriftRAO.m)
%
% Reserved Interfaces:
%   Input  1: eta       (6)  NED pose [N E D phi theta psi]'
%   Input  2: nu        (6)  Body velocities [u v w p q r]'
%   Output 1: nu_c      (6)  Body current velocity [u_c v_c w_c 0 0 0]'
%   Output 2: nu_c_dot  (6)  Body current acceleration derivative (6x1)
%   Output 3: tau_wave1 (6)  1st-order wave load at CG (N, Nm)
%   Output 4: tau_wave2 (6)  2nd-order mean wave-drift load at CG (N, Nm)
%
% Pure Simulink matrix/tensor operations only (zero MATLAB Function wrappers).

slx_clearSubsystem(subPath);

% ------------------------------------------------------------------------------
% TOP-LEVEL PORTS OF ENVIRONMENT
% ------------------------------------------------------------------------------
add_block('simulink/Ports & Subsystems/In1', [subPath '/eta'], ...
    'Port', '1', 'PortDimensions', '6', 'SampleTime', '-1', ...
    'Position', [25 103 55 117]);
add_block('simulink/Ports & Subsystems/In1', [subPath '/nu'], ...
    'Port', '2', 'PortDimensions', '6', 'SampleTime', '-1', ...
    'Position', [25 223 55 237]);

add_block('simulink/Ports & Subsystems/Out1', [subPath '/nu_c'], ...
    'Port', '1', 'PortDimensions', '6', 'Position', [520 53 550 67]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/nu_c_dot'], ...
    'Port', '2', 'PortDimensions', '6', 'Position', [520 113 550 127]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/tau_wave1'], ...
    'Port', '3', 'PortDimensions', '6', 'Position', [520 213 550 227]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/tau_wave2'], ...
    'Port', '4', 'PortDimensions', '6', 'Position', [520 273 550 287]);

% ------------------------------------------------------------------------------
% 1. OCEAN CURRENT SUBSYSTEM (Continuous, synced with RK4 stages)
% ------------------------------------------------------------------------------
currPath = [subPath '/Ocean_Current'];
add_block('simulink/Ports & Subsystems/Subsystem', currPath, ...
    'Position', [175 40 390 140], 'BackgroundColor', 'cyan');
buildOceanCurrent(currPath);

% ------------------------------------------------------------------------------
% 2. WAVE DISTURBANCE SUBSYSTEM (Discrete Ts = 0.10 s, 3-D Tensor Matrix Ops)
% ------------------------------------------------------------------------------
wavePath = [subPath '/Wave_Disturbance'];
add_block('simulink/Ports & Subsystems/Subsystem', wavePath, ...
    'Position', [175 195 390 305], 'BackgroundColor', 'yellow');
buildWaveDisturbance(wavePath);

% Connect internals
add_line(subPath, 'eta/1', 'Ocean_Current/1',    'autorouting', 'on');
add_line(subPath, 'nu/1',  'Ocean_Current/2',    'autorouting', 'on');
add_line(subPath, 'eta/1', 'Wave_Disturbance/1', 'autorouting', 'on');
add_line(subPath, 'nu/1',  'Wave_Disturbance/2', 'autorouting', 'on');

add_line(subPath, 'Ocean_Current/1',    'nu_c/1',      'autorouting', 'on');
add_line(subPath, 'Ocean_Current/2',    'nu_c_dot/1',  'autorouting', 'on');
add_line(subPath, 'Wave_Disturbance/1', 'tau_wave1/1', 'autorouting', 'on');
add_line(subPath, 'Wave_Disturbance/2', 'tau_wave2/1', 'autorouting', 'on');

end

% ==============================================================================
% SUB-BUILDER 1: Ocean_Current (LIBRARY/environment/oceanCurrents.m)
%   v_c_b     = R(eta)' * v_c_n
%   nu_c      = [v_c_b; 0; 0; 0]
%   nu_c_dot  = [-S(nu2) * v_c_b; 0; 0; 0] = [v_c_b x nu2; 0; 0; 0]
% ==============================================================================
function buildOceanCurrent(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1', [p '/eta'], ...
    'Port', '1', 'PortDimensions', '6', 'Position', [20 63 50 77]);
add_block('simulink/Ports & Subsystems/In1', [p '/nu'], ...
    'Port', '2', 'PortDimensions', '6', 'Position', [20 193 50 207]);
add_block('simulink/Ports & Subsystems/Out1', [p '/nu_c'], ...
    'Port', '1', 'PortDimensions', '6', 'Position', [660 83 690 97]);
add_block('simulink/Ports & Subsystems/Out1', [p '/nu_c_dot'], ...
    'Port', '2', 'PortDimensions', '6', 'Position', [660 193 690 207]);

add_block('simulink/Signal Routing/Selector', [p '/Sel_att'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '[4 5 6]', 'Position', [90 51 130 89]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_nu2'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '[4 5 6]', 'Position', [90 181 130 219]);

slx_addRzyx(p, 'Rzyx_Curr', [170 45 240 95]);
add_block('simulink/Math Operations/Math Function', [p '/R_trans'], ...
    'Operator', 'transpose', 'Position', [275 55 310 85]);
add_block('simulink/Sources/Constant', [p '/v_c_n'], ...
    'Value', 'simParams.curr.v_c_n', 'Position', [245 110 335 135]);
add_block('simulink/Math Operations/Product', [p '/v_c_b'], ...
    'Inputs', '**', 'Multiplication', 'Matrix(*)', 'Position', [365 60 405 110]);

% -S(nu2) * v_c_b = v_c_b x nu2
slx_addCross3(p, 'Cross_vcb_nu2', [450 165 520 215]);

add_block('simulink/Sources/Constant', [p '/Zero3'], ...
    'Value', 'zeros(3,1)', 'Position', [455 115 515 140]);
add_block('simulink/Signal Routing/Mux', [p '/Mux_nuc'], ...
    'Inputs', '2', 'Position', [585 65 590 115]);
add_block('simulink/Signal Routing/Mux', [p '/Mux_nucdot'], ...
    'Inputs', '2', 'Position', [585 175 590 225]);

% Wiring
add_line(p, 'eta/1',         'Sel_att/1');
add_line(p, 'nu/1',          'Sel_nu2/1');
add_line(p, 'Sel_att/1',     'Rzyx_Curr/1');
add_line(p, 'Rzyx_Curr/1',   'R_trans/1');
add_line(p, 'R_trans/1',     'v_c_b/1',        'autorouting', 'on');
add_line(p, 'v_c_n/1',       'v_c_b/2',        'autorouting', 'on');
add_line(p, 'v_c_b/1',       'Mux_nuc/1',      'autorouting', 'on');
add_line(p, 'Zero3/1',       'Mux_nuc/2',      'autorouting', 'on');
add_line(p, 'Mux_nuc/1',     'nu_c/1');

add_line(p, 'v_c_b/1',       'Cross_vcb_nu2/1','autorouting', 'on');
add_line(p, 'Sel_nu2/1',     'Cross_vcb_nu2/2','autorouting', 'on');
add_line(p, 'Cross_vcb_nu2/1','Mux_nucdot/1',  'autorouting', 'on');
add_line(p, 'Zero3/1',       'Mux_nucdot/2',   'autorouting', 'on');
add_line(p, 'Mux_nucdot/1',  'nu_c_dot/1');
end

% ==============================================================================
% SUB-BUILDER 2: Wave_Disturbance (waveForceRAO.m + waveDriftRAO.m, Ts = 0.10 s)
%   Uses pure 2-D/3-D matrix/tensor Simulink blocks:
%     - U = [cos(psi), sin(psi)] * R(1:2,:) * nu(1:3)
%     - beta_RAO [1x24] = mod(beta_wave - psi + mu, 2*pi)
%     - Omega_e [100x24] = Omega_grid - (waveNumber * U) * cos(beta_RAO)
%     - Exact trapezoidal phase accumulation (IC = randomPhases at t=0)
%     - Depth attenuation exp(-k*Delta_d) and exp(-2*k*Delta_d)
%     - 3-D n-D Lookup Tables for RAO_re [100x25x6], RAO_im [100x25x6],
%       driftCoeff [100x25x3], summed along dims 1 & 2 via Sum of Elements
% ==============================================================================
function buildWaveDisturbance(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1', [p '/eta'], ...
    'Port', '1', 'PortDimensions', '6', 'Position', [20 113 50 127]);
add_block('simulink/Ports & Subsystems/In1', [p '/nu'], ...
    'Port', '2', 'PortDimensions', '6', 'Position', [20 223 50 237]);

% Sample states at RAO update rate Ts = 0.10 s
add_block('simulink/Discrete/Zero-Order Hold', [p '/ZOH_eta'], ...
    'SampleTime', 'simParams.wave.Ts', 'Position', [80 105 115 135]);
add_block('simulink/Discrete/Zero-Order Hold', [p '/ZOH_nu'], ...
    'SampleTime', 'simParams.wave.Ts', 'Position', [80 215 115 245]);

add_block('simulink/Ports & Subsystems/Out1', [p '/tau_wave1'], ...
    'Port', '1', 'PortDimensions', '6', 'Position', [1320 153 1350 167]);
add_block('simulink/Ports & Subsystems/Out1', [p '/tau_wave2'], ...
    'Port', '2', 'PortDimensions', '6', 'Position', [1320 433 1350 447]);

% Extract z, att, psi, nu1
add_block('simulink/Signal Routing/Selector', [p '/Sel_z'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '3', 'Position', [150 40 190 70]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_att'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '[4 5 6]', 'Position', [150 105 190 135]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_psi'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '6', 'Position', [150 160 190 190]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_nu1'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '[1 2 3]', 'Position', [150 215 190 245]);

% --- FORWARD GROUND SPEED U = [cos(psi), sin(psi)] * R(1:2,:) * nu1 ---
slx_addRzyx(p, 'Rzyx_Wave', [225 100 295 145]);
add_block('simulink/Math Operations/Product', [p '/v_ned'], ...
    'Inputs', '**', 'Multiplication', 'Matrix(*)', 'Position', [330 115 365 160]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_vNE'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '3', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '[1 2]', 'Position', [395 120 430 155]);
add_block('simulink/Math Operations/Trigonometric Function', [p '/sc_psi'], ...
    'Operator', 'sincos', 'Position', [240 175 275 215]);
add_block('simulink/Signal Routing/Mux', [p '/Mux_cs'], ...
    'Inputs', '2', 'Position', [395 175 400 215]); % [cos(psi); sin(psi)]
add_block('simulink/Math Operations/Dot Product', [p '/Dot_U'], ...
    'Position', [465 140 500 180]);

% --- RELATIVE DIRECTIONS beta_RAO [1 x 24] & GRID [100 x 24] ---
add_block('simulink/Sources/Constant', [p '/Beta_Wave'], ...
    'Value', 'simParams.wave.beta_wave', 'Position', [225 265 315 290]);
add_block('simulink/Math Operations/Sum', [p '/Beta_Rel'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [345 265 375 305]);
add_block('simulink/Sources/Constant', [p '/Mu_Row'], ...
    'Value', 'simParams.wave.mu', 'VectorParams1D', 'off', ...
    'Position', [285 320 375 345]);
add_block('simulink/Math Operations/Sum', [p '/Beta_Plus_Mu'], ...
    'IconShape', 'rectangular', 'Inputs', '++', 'Position', [415 280 445 320]);
add_block('simulink/Sources/Constant', [p '/TwoPi'], ...
    'Value', '2*pi', 'Position', [410 335 450 360]);
add_block('simulink/Math Operations/Math Function', [p '/Beta_RAO'], ...
    'Operator', 'mod', 'Position', [485 290 525 335]); % [1 x 24]

add_block('simulink/Sources/Constant', [p '/Ones_nFreq'], ...
    'Value', 'simParams.wave.ones_nFreq_1', 'VectorParams1D', 'off', ...
    'Position', [475 370 565 395]);
add_block('simulink/Math Operations/Product', [p '/Beta_RAO_Grid'], ...
    'Inputs', '**', 'Multiplication', 'Matrix(*)', ...
    'Position', [600 320 640 365]); % [100 x 24]

% --- ENCOUNTER FREQUENCY Omega_e [100 x 24] & TRAPEZOIDAL PHASE ---
add_block('simulink/Math Operations/Trigonometric Function', [p '/Cos_Beta'], ...
    'Operator', 'cos', 'Position', [560 225 595 255]); % [1 x 24]
add_block('simulink/Sources/Constant', [p '/WaveNum'], ...
    'Value', 'simParams.wave.waveNumber', 'VectorParams1D', 'off', ...
    'Position', [450 80 540 105]); % [100 x 1]
add_block('simulink/Math Operations/Product', [p '/k_U'], ...
    'Inputs', '**', 'Multiplication', 'Element-wise(.*)', ...
    'Position', [565 130 595 170]); % [100 x 1]
add_block('simulink/Math Operations/Product', [p '/Doppler_Shift'], ...
    'Inputs', '**', 'Multiplication', 'Matrix(*)', ...
    'Position', [635 155 675 205]); % [100 x 24]
add_block('simulink/Sources/Constant', [p '/Omega_Grid'], ...
    'Value', 'simParams.wave.Omega_grid', 'VectorParams1D', 'off', ...
    'Position', [585 90 675 115]); % [100 x 24]
add_block('simulink/Math Operations/Sum', [p '/Omega_e'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', ...
    'Position', [715 130 745 180]); % [100 x 24]

% Exact trapezoidal accumulation matching waveEncounterPhase.m:
%   t = 0:   phase(0) = randomPhases
%   t >= Ts: phase(k) = phase(k-1) + (Ts/2)*(Omega_e(k-1) + Omega_e(k))
add_block('simulink/Discrete/Unit Delay', [p '/Delay_Omega_e'], ...
    'InitialCondition', 'simParams.wave.zeros_grid', ...
    'SampleTime', 'simParams.wave.Ts', 'Position', [775 200 810 230]);
add_block('simulink/Math Operations/Sum', [p '/Sum_Oe_Trap'], ...
    'IconShape', 'rectangular', 'Inputs', '++', 'Position', [840 155 870 195]);
add_block('simulink/Math Operations/Gain', [p '/Half_Ts'], ...
    'Gain', 'simParams.wave.halfTs', 'Position', [895 160 940 190]);
add_block('simulink/Sources/Step', [p '/Enable_After_t0'], ...
    'Time', 'simParams.wave.halfTs', 'Before', '0', 'After', '1', ...
    'SampleTime', 'simParams.wave.Ts', 'Position', [895 215 935 245]);
add_block('simulink/Math Operations/Product', [p '/Delta_Phase'], ...
    'Inputs', '**', 'Multiplication', 'Element-wise(.*)', ...
    'Position', [965 165 995 205]);
add_block('simulink/Math Operations/Sum', [p '/Phase_Accum'], ...
    'IconShape', 'rectangular', 'Inputs', '++', 'Position', [1030 155 1060 195]);
add_block('simulink/Discrete/Unit Delay', [p '/Delay_Phase'], ...
    'InitialCondition', 'simParams.wave.randomPhases', ...
    'SampleTime', 'simParams.wave.Ts', 'Position', [1030 220 1065 250]);

add_block('simulink/Math Operations/Trigonometric Function', [p '/SinCos_Phase'], ...
    'Operator', 'sincos', 'Position', [1095 150 1130 200]); % 1=sin, 2=cos

% --- DEPTH ATTENUATION [100 x 24] ---
add_block('simulink/Sources/Constant', [p '/RefDepth'], ...
    'Value', 'simParams.wave.raoReferenceDepth', 'Position', [225 10 325 34]);
add_block('simulink/Math Operations/Sum', [p '/DepthDiff'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [365 25 395 65]);
add_block('simulink/Discontinuities/Saturation', [p '/DepthInc'], ...
    'UpperLimit', 'inf', 'LowerLimit', '0', 'Position', [425 30 455 60]);
add_block('simulink/Math Operations/Gain', [p '/Neg_k'], ...
    'Gain', '-1', 'Position', [580 35 615 65]);
add_block('simulink/Math Operations/Product', [p '/Neg_k_dz'], ...
    'Inputs', '**', 'Multiplication', 'Element-wise(.*)', 'Position', [645 30 675 70]);
add_block('simulink/Math Operations/Math Function', [p '/Exp_Att1'], ...
    'Operator', 'exp', 'Position', [705 35 740 65]); % [100 x 1]
add_block('simulink/Sources/Constant', [p '/Ones_nDir'], ...
    'Value', 'simParams.wave.ones_1_nDir', 'VectorParams1D', 'off', ...
    'Position', [700 85 780 110]); % [1 x 24]
add_block('simulink/Math Operations/Product', [p '/Att1_Grid'], ...
    'Inputs', '**', 'Multiplication', 'Matrix(*)', 'Position', [810 40 850 85]); % [100 x 24]
add_block('simulink/Math Operations/Math Function', [p '/Att2_Grid'], ...
    'Operator', 'square', 'Position', [880 75 915 105]); % [100 x 24]

% --- 1ST-ORDER WAVE FORCE (3-D Tensor Lookup across all 6 DOFs at once) ---
f1Path = [p '/Wave_Force_1stOrder'];
add_block('simulink/Ports & Subsystems/Subsystem', f1Path, ...
    'Position', [1175 110 1290 215], 'BackgroundColor', 'yellow');
buildWaveForce1stOrder(f1Path);

% --- 2ND-ORDER MEAN DRIFT FORCE (3-D Tensor Lookup across DOFs 1, 2, 6) ---
f2Path = [p '/Wave_Drift_2ndOrder'];
add_block('simulink/Ports & Subsystems/Subsystem', f2Path, ...
    'Position', [1175 390 1290 485], 'BackgroundColor', 'yellow');
buildWaveDrift2ndOrder(f2Path);

% Wiring
add_line(p, 'eta/1',     'ZOH_eta/1');
add_line(p, 'nu/1',      'ZOH_nu/1');
add_line(p, 'ZOH_eta/1', 'Sel_z/1',   'autorouting', 'on');
add_line(p, 'ZOH_eta/1', 'Sel_att/1', 'autorouting', 'on');
add_line(p, 'ZOH_eta/1', 'Sel_psi/1', 'autorouting', 'on');
add_line(p, 'ZOH_nu/1',  'Sel_nu1/1', 'autorouting', 'on');

% U
add_line(p, 'Sel_att/1',   'Rzyx_Wave/1');
add_line(p, 'Rzyx_Wave/1', 'v_ned/1',   'autorouting', 'on');
add_line(p, 'Sel_nu1/1',   'v_ned/2',   'autorouting', 'on');
add_line(p, 'v_ned/1',     'Sel_vNE/1');
add_line(p, 'Sel_psi/1',   'sc_psi/1',  'autorouting', 'on');
add_line(p, 'sc_psi/2',    'Mux_cs/1',  'autorouting', 'on'); % cos(psi)
add_line(p, 'sc_psi/1',    'Mux_cs/2',  'autorouting', 'on'); % sin(psi)
add_line(p, 'Sel_vNE/1',   'Dot_U/1',   'autorouting', 'on');
add_line(p, 'Mux_cs/1',    'Dot_U/2',   'autorouting', 'on');

% beta_RAO & Beta_RAO_Grid
add_line(p, 'Beta_Wave/1',     'Beta_Rel/1',       'autorouting', 'on');
add_line(p, 'Sel_psi/1',       'Beta_Rel/2',       'autorouting', 'on');
add_line(p, 'Beta_Rel/1',      'Beta_Plus_Mu/1',   'autorouting', 'on');
add_line(p, 'Mu_Row/1',        'Beta_Plus_Mu/2',   'autorouting', 'on');
add_line(p, 'Beta_Plus_Mu/1',  'Beta_RAO/1',       'autorouting', 'on');
add_line(p, 'TwoPi/1',         'Beta_RAO/2',       'autorouting', 'on');
add_line(p, 'Ones_nFreq/1',    'Beta_RAO_Grid/1',  'autorouting', 'on');
add_line(p, 'Beta_RAO/1',      'Beta_RAO_Grid/2',  'autorouting', 'on');

% Omega_e & trapezoidal phase
add_line(p, 'Beta_RAO/1',       'Cos_Beta/1',      'autorouting', 'on');
add_line(p, 'WaveNum/1',        'k_U/1',           'autorouting', 'on');
add_line(p, 'Dot_U/1',          'k_U/2',           'autorouting', 'on');
add_line(p, 'k_U/1',            'Doppler_Shift/1', 'autorouting', 'on');
add_line(p, 'Cos_Beta/1',       'Doppler_Shift/2', 'autorouting', 'on');
add_line(p, 'Omega_Grid/1',     'Omega_e/1',       'autorouting', 'on');
add_line(p, 'Doppler_Shift/1',  'Omega_e/2',       'autorouting', 'on');

add_line(p, 'Omega_e/1',        'Delay_Omega_e/1', 'autorouting', 'on');
add_line(p, 'Omega_e/1',        'Sum_Oe_Trap/1',   'autorouting', 'on');
add_line(p, 'Delay_Omega_e/1',  'Sum_Oe_Trap/2',   'autorouting', 'on');
add_line(p, 'Sum_Oe_Trap/1',    'Half_Ts/1',       'autorouting', 'on');
add_line(p, 'Half_Ts/1',        'Delta_Phase/1',   'autorouting', 'on');
add_line(p, 'Enable_After_t0/1','Delta_Phase/2',   'autorouting', 'on');
add_line(p, 'Delay_Phase/1',    'Phase_Accum/1',   'autorouting', 'on');
add_line(p, 'Delta_Phase/1',    'Phase_Accum/2',   'autorouting', 'on');
add_line(p, 'Phase_Accum/1',    'Delay_Phase/1',   'autorouting', 'on');
add_line(p, 'Phase_Accum/1',    'SinCos_Phase/1',  'autorouting', 'on');

% Depth attenuation
add_line(p, 'Sel_z/1',     'DepthDiff/1', 'autorouting', 'on');
add_line(p, 'RefDepth/1',  'DepthDiff/2', 'autorouting', 'on');
add_line(p, 'DepthDiff/1', 'DepthInc/1',  'autorouting', 'on');
add_line(p, 'WaveNum/1',   'Neg_k/1',     'autorouting', 'on');
add_line(p, 'Neg_k/1',     'Neg_k_dz/1',  'autorouting', 'on');
add_line(p, 'DepthInc/1',  'Neg_k_dz/2',  'autorouting', 'on');
add_line(p, 'Neg_k_dz/1',  'Exp_Att1/1',  'autorouting', 'on');
add_line(p, 'Exp_Att1/1',  'Att1_Grid/1', 'autorouting', 'on');
add_line(p, 'Ones_nDir/1', 'Att1_Grid/2', 'autorouting', 'on');
add_line(p, 'Att1_Grid/1', 'Att2_Grid/1', 'autorouting', 'on');

% Connect 1st-order & 2nd-order sub-blocks
add_line(p, 'Beta_RAO_Grid/1', 'Wave_Force_1stOrder/1', 'autorouting', 'on');
add_line(p, 'Att1_Grid/1',     'Wave_Force_1stOrder/2', 'autorouting', 'on');
add_line(p, 'SinCos_Phase/2',  'Wave_Force_1stOrder/3', 'autorouting', 'on'); % cosPhase
add_line(p, 'SinCos_Phase/1',  'Wave_Force_1stOrder/4', 'autorouting', 'on'); % sinPhase
add_line(p, 'Wave_Force_1stOrder/1', 'tau_wave1/1');

add_line(p, 'Beta_RAO_Grid/1', 'Wave_Drift_2ndOrder/1', 'autorouting', 'on');
add_line(p, 'Att2_Grid/1',     'Wave_Drift_2ndOrder/2', 'autorouting', 'on');
add_line(p, 'Wave_Drift_2ndOrder/1', 'tau_wave2/1');
end

% ==============================================================================
% SUB-BUILDER 2A: Wave_Force_1stOrder (All 6 DOFs in parallel 3-D tensor ops)
% ==============================================================================
function buildWaveForce1stOrder(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1', [p '/beta_grid'], ...
    'Port', '1', 'Position', [20 83 50 97]);
add_block('simulink/Ports & Subsystems/In1', [p '/att1_grid'], ...
    'Port', '2', 'Position', [20 203 50 217]);
add_block('simulink/Ports & Subsystems/In1', [p '/cosPhase'], ...
    'Port', '3', 'Position', [20 283 50 297]);
add_block('simulink/Ports & Subsystems/In1', [p '/sinPhase'], ...
    'Port', '4', 'Position', [20 353 50 367]);
add_block('simulink/Ports & Subsystems/Out1', [p '/tau_wave1'], ...
    'Port', '1', 'PortDimensions', '6', 'Position', [840 183 870 197]);

% Pre-multiply 2-D weights: W_cos = att1 .* Amp .* cosPhase, W_sin = att1 .* Amp .* sinPhase
add_block('simulink/Sources/Constant', [p '/Amp'], ...
    'Value', 'simParams.wave.Amp', 'VectorParams1D', 'off', ...
    'Position', [75 235 160 260]);
add_block('simulink/Math Operations/Product', [p '/W_cos_2d'], ...
    'Inputs', '***', 'Multiplication', 'Element-wise(.*)', ...
    'Position', [205 225 235 280]);
add_block('simulink/Math Operations/Product', [p '/W_sin_2d'], ...
    'Inputs', '***', 'Multiplication', 'Element-wise(.*)', ...
    'Position', [205 310 235 365]);

% Broadcast [100x24] -> [100x24x6] along dim 3 via Matrix Concatenate
add_block('simulink/Math Operations/Matrix Concatenate', [p '/Stack_beta'], ...
    'NumInputs', '6', 'Mode', 'Multidimensional array', 'ConcatenateDimension', '3', ...
    'Position', [150 55 185 135]);
add_block('simulink/Math Operations/Matrix Concatenate', [p '/Stack_Wcos'], ...
    'NumInputs', '6', 'Mode', 'Multidimensional array', 'ConcatenateDimension', '3', ...
    'Position', [290 215 325 295]);
add_block('simulink/Math Operations/Matrix Concatenate', [p '/Stack_Wsin'], ...
    'NumInputs', '6', 'Mode', 'Multidimensional array', 'ConcatenateDimension', '3', ...
    'Position', [290 310 325 390]);

% Constant 3-D index grids for 3-D Lookup Tables
add_block('simulink/Sources/Constant', [p '/FreqIdx6'], ...
    'Value', 'simParams.wave.freqIdx_6', 'VectorParams1D', 'off', ...
    'Position', [150 10 250 35]);
add_block('simulink/Sources/Constant', [p '/DofIdx6'], ...
    'Value', 'simParams.wave.dofIdx_6', 'VectorParams1D', 'off', ...
    'Position', [150 155 250 180]);

% 3-D Lookup Tables: RAO_re & RAO_im [100 x 25 x 6] -> [100 x 24 x 6]
add_block('simulink/Lookup Tables/n-D Lookup Table', [p '/LUT_RAO_re'], ...
    'NumberOfTableDimensions', '3', ...
    'BreakpointsForDimension1', '1:simParams.wave.nFreq', ...
    'BreakpointsForDimension2', 'simParams.wave.raoAngles', ...
    'BreakpointsForDimension3', '1:6', ...
    'Table', 'simParams.wave.RAO_re', ...
    'InterpMethod', 'Linear point-slope', 'ExtrapMethod', 'Clip', ...
    'Position', [370 50 455 120]);
add_block('simulink/Lookup Tables/n-D Lookup Table', [p '/LUT_RAO_im'], ...
    'NumberOfTableDimensions', '3', ...
    'BreakpointsForDimension1', '1:simParams.wave.nFreq', ...
    'BreakpointsForDimension2', 'simParams.wave.raoAngles', ...
    'BreakpointsForDimension3', '1:6', ...
    'Table', 'simParams.wave.RAO_im', ...
    'InterpMethod', 'Linear point-slope', 'ExtrapMethod', 'Clip', ...
    'Position', [370 135 455 205]);

% forceComponents = RAO_re .* W_cos - RAO_im .* W_sin  [100 x 24 x 6]
add_block('simulink/Math Operations/Product', [p '/Re_Term'], ...
    'Inputs', '**', 'Multiplication', 'Element-wise(.*)', ...
    'Position', [505 110 535 150]);
add_block('simulink/Math Operations/Product', [p '/Im_Term'], ...
    'Inputs', '**', 'Multiplication', 'Element-wise(.*)', ...
    'Position', [505 220 535 260]);
add_block('simulink/Math Operations/Sum', [p '/Net_Force_3d'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', ...
    'Position', [580 165 610 215]);

% Reduce dims 1 & 2 -> [1 x 1 x 6] -> 1-D vector (6)
add_block('simulink/Math Operations/Sum of Elements', [p '/Sum_Freq'], ...
    'Inputs', '+', 'CollapseMode', 'Specified dimension', 'CollapseDim', '1', ...
    'Position', [645 170 680 210]);
add_block('simulink/Math Operations/Sum of Elements', [p '/Sum_Dir'], ...
    'Inputs', '+', 'CollapseMode', 'Specified dimension', 'CollapseDim', '2', ...
    'Position', [710 170 745 210]);
add_block('simulink/Math Operations/Reshape', [p '/To_6x1'], ...
    'OutputDimensionality', '1-D array', 'Position', [775 175 815 205]);

% Wiring
add_line(p, 'att1_grid/1', 'W_cos_2d/1', 'autorouting', 'on');
add_line(p, 'Amp/1',       'W_cos_2d/2', 'autorouting', 'on');
add_line(p, 'cosPhase/1',  'W_cos_2d/3', 'autorouting', 'on');

add_line(p, 'att1_grid/1', 'W_sin_2d/1', 'autorouting', 'on');
add_line(p, 'Amp/1',       'W_sin_2d/2', 'autorouting', 'on');
add_line(p, 'sinPhase/1',  'W_sin_2d/3', 'autorouting', 'on');

for k = 1:6
    add_line(p, 'beta_grid/1', ['Stack_beta/' num2str(k)], 'autorouting', 'on');
    add_line(p, 'W_cos_2d/1',  ['Stack_Wcos/' num2str(k)], 'autorouting', 'on');
    add_line(p, 'W_sin_2d/1',  ['Stack_Wsin/' num2str(k)], 'autorouting', 'on');
end

add_line(p, 'FreqIdx6/1',   'LUT_RAO_re/1', 'autorouting', 'on');
add_line(p, 'Stack_beta/1', 'LUT_RAO_re/2', 'autorouting', 'on');
add_line(p, 'DofIdx6/1',    'LUT_RAO_re/3', 'autorouting', 'on');

add_line(p, 'FreqIdx6/1',   'LUT_RAO_im/1', 'autorouting', 'on');
add_line(p, 'Stack_beta/1', 'LUT_RAO_im/2', 'autorouting', 'on');
add_line(p, 'DofIdx6/1',    'LUT_RAO_im/3', 'autorouting', 'on');

add_line(p, 'LUT_RAO_re/1', 'Re_Term/1', 'autorouting', 'on');
add_line(p, 'Stack_Wcos/1', 'Re_Term/2', 'autorouting', 'on');
add_line(p, 'LUT_RAO_im/1', 'Im_Term/1', 'autorouting', 'on');
add_line(p, 'Stack_Wsin/1', 'Im_Term/2', 'autorouting', 'on');

add_line(p, 'Re_Term/1',      'Net_Force_3d/1', 'autorouting', 'on');
add_line(p, 'Im_Term/1',      'Net_Force_3d/2', 'autorouting', 'on');
add_line(p, 'Net_Force_3d/1', 'Sum_Freq/1');
add_line(p, 'Sum_Freq/1',     'Sum_Dir/1');
add_line(p, 'Sum_Dir/1',      'To_6x1/1');
add_line(p, 'To_6x1/1',       'tau_wave1/1');
end

% ==============================================================================
% SUB-BUILDER 2B: Wave_Drift_2ndOrder (DOFs 1, 2, 6 -> 6x1 via P_126 matrix)
% ==============================================================================
function buildWaveDrift2ndOrder(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1', [p '/beta_grid'], ...
    'Port', '1', 'Position', [20 83 50 97]);
add_block('simulink/Ports & Subsystems/In1', [p '/att2_grid'], ...
    'Port', '2', 'Position', [20 203 50 217]);
add_block('simulink/Ports & Subsystems/Out1', [p '/tau_wave2'], ...
    'Port', '1', 'PortDimensions', '6', 'Position', [820 143 850 157]);

add_block('simulink/Sources/Constant', [p '/AmpSq'], ...
    'Value', 'simParams.wave.AmpSq', 'VectorParams1D', 'off', ...
    'Position', [75 245 160 270]);
add_block('simulink/Math Operations/Product', [p '/W_drift_2d'], ...
    'Inputs', '**', 'Multiplication', 'Element-wise(.*)', ...
    'Position', [205 215 235 260]);

add_block('simulink/Math Operations/Matrix Concatenate', [p '/Stack_beta3'], ...
    'NumInputs', '3', 'Mode', 'Multidimensional array', 'ConcatenateDimension', '3', ...
    'Position', [150 65 185 120]);
add_block('simulink/Math Operations/Matrix Concatenate', [p '/Stack_Wdrift'], ...
    'NumInputs', '3', 'Mode', 'Multidimensional array', 'ConcatenateDimension', '3', ...
    'Position', [285 210 320 265]);

add_block('simulink/Sources/Constant', [p '/FreqIdx3'], ...
    'Value', 'simParams.wave.freqIdx_3', 'VectorParams1D', 'off', ...
    'Position', [150 15 250 40]);
add_block('simulink/Sources/Constant', [p '/DofIdx3'], ...
    'Value', 'simParams.wave.dofIdx_3', 'VectorParams1D', 'off', ...
    'Position', [150 140 250 165]);

add_block('simulink/Lookup Tables/n-D Lookup Table', [p '/LUT_Drift'], ...
    'NumberOfTableDimensions', '3', ...
    'BreakpointsForDimension1', '1:simParams.wave.nFreq', ...
    'BreakpointsForDimension2', 'simParams.wave.raoAngles', ...
    'BreakpointsForDimension3', '1:3', ...
    'Table', 'simParams.wave.driftCoeff', ...
    'InterpMethod', 'Linear point-slope', 'ExtrapMethod', 'Clip', ...
    'Position', [360 65 445 135]);

add_block('simulink/Math Operations/Product', [p '/Drift_3d'], ...
    'Inputs', '**', 'Multiplication', 'Element-wise(.*)', ...
    'Position', [495 130 525 170]);
add_block('simulink/Math Operations/Sum of Elements', [p '/Sum_Freq'], ...
    'Inputs', '+', 'CollapseMode', 'Specified dimension', 'CollapseDim', '1', ...
    'Position', [560 130 595 170]);
add_block('simulink/Math Operations/Sum of Elements', [p '/Sum_Dir'], ...
    'Inputs', '+', 'CollapseMode', 'Specified dimension', 'CollapseDim', '2', ...
    'Position', [625 130 660 170]);
add_block('simulink/Math Operations/Reshape', [p '/To_3x1'], ...
    'OutputDimensionality', '1-D array', 'Position', [685 135 720 165]);
add_block('simulink/Math Operations/Gain', [p '/Map_126'], ...
    'Gain', 'simParams.wave.P_126', 'Multiplication', 'Matrix(K*u)', ...
    'Position', [745 130 795 170]);

% Wiring
add_line(p, 'att2_grid/1', 'W_drift_2d/1', 'autorouting', 'on');
add_line(p, 'AmpSq/1',     'W_drift_2d/2', 'autorouting', 'on');
for k = 1:3
    add_line(p, 'beta_grid/1',  ['Stack_beta3/' num2str(k)],  'autorouting', 'on');
    add_line(p, 'W_drift_2d/1', ['Stack_Wdrift/' num2str(k)], 'autorouting', 'on');
end

add_line(p, 'FreqIdx3/1',    'LUT_Drift/1', 'autorouting', 'on');
add_line(p, 'Stack_beta3/1', 'LUT_Drift/2', 'autorouting', 'on');
add_line(p, 'DofIdx3/1',     'LUT_Drift/3', 'autorouting', 'on');

add_line(p, 'LUT_Drift/1',    'Drift_3d/1', 'autorouting', 'on');
add_line(p, 'Stack_Wdrift/1', 'Drift_3d/2', 'autorouting', 'on');
add_line(p, 'Drift_3d/1',     'Sum_Freq/1');
add_line(p, 'Sum_Freq/1',     'Sum_Dir/1');
add_line(p, 'Sum_Dir/1',      'To_3x1/1');
add_line(p, 'To_3x1/1',       'Map_126/1');
add_line(p, 'Map_126/1',      'tau_wave2/1');
end
