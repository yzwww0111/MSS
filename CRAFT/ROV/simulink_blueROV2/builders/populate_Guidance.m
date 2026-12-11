function populate_Guidance(subPath)
% populate_Guidance  Populate a pure-Simulink Guidance subsystem matching:
%   - depthReference (trapezoidal depth setpoint z_d, zdot_d)
%   - ALOSpsi.m      (adaptive LOS waypoint switching + crab angle estimator)
%   - LOSobserver.m  (2nd-order critically damped heading observer + rate sat)
%
% Reserved Interfaces:
%   Input  1: eta    (6)  [N, E, D, phi, theta, psi]'
%   Output 1: z_d    (1)  Desired depth (m)
%   Output 2: zdot_d (1)  Desired depth rate (m/s)
%   Output 3: psi_d  (1)  Filtered desired heading (rad)
%   Output 4: r_d    (1)  Filtered desired yaw rate (rad/s)
%   Output 5: y_e    (1)  Cross-track error (m)
%
% Pure Simulink blocks only (zero MATLAB Function wrappers). Ts = 0.05 s.

slx_clearSubsystem(subPath);

% ------------------------------------------------------------------------------
% TOP-LEVEL PORTS OF GUIDANCE
% ------------------------------------------------------------------------------
add_block('simulink/Ports & Subsystems/In1', [subPath '/eta'], ...
    'Port', '1', 'PortDimensions', '6', 'SampleTime', '-1', ...
    'Position', [30 223 60 237]);
add_block('simulink/Discrete/Zero-Order Hold', [subPath '/ZOH_eta'], ...
    'SampleTime', 'simParams.guid.Ts', ...
    'Position', [95 215 130 245]);

add_block('simulink/Ports & Subsystems/Out1', [subPath '/z_d'], ...
    'Port', '1', 'PortDimensions', '1', 'Position', [700 43 730 57]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/zdot_d'], ...
    'Port', '2', 'PortDimensions', '1', 'Position', [700 103 730 117]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/psi_d'], ...
    'Port', '3', 'PortDimensions', '1', 'Position', [700 203 730 217]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/r_d'], ...
    'Port', '4', 'PortDimensions', '1', 'Position', [700 263 730 277]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/y_e'], ...
    'Port', '5', 'PortDimensions', '1', 'Position', [700 323 730 337]);

% ------------------------------------------------------------------------------
% 1. DEPTH REFERENCE (Trapezoidal profile lookup at discrete Ts = 0.05s)
% ------------------------------------------------------------------------------
add_block('simulink/Sources/Digital Clock', [subPath '/Clock_Guid'], ...
    'SampleTime', 'simParams.guid.Ts', 'Position', [195 65 255 95]);

add_block('simulink/Lookup Tables/1-D Lookup Table', [subPath '/LUT_z_d'], ...
    'BreakpointsForDimension1', 'simParams.guid.t_ref', ...
    'Table', 'simParams.guid.z_d', ...
    'InterpMethod', 'Linear point-slope', ...
    'ExtrapMethod', 'Clip', ...
    'Position', [340 25 430 75]);

add_block('simulink/Lookup Tables/1-D Lookup Table', [subPath '/LUT_zdot_d'], ...
    'BreakpointsForDimension1', 'simParams.guid.t_ref', ...
    'Table', 'simParams.guid.zdot_d', ...
    'InterpMethod', 'Linear point-slope', ...
    'ExtrapMethod', 'Clip', ...
    'Position', [340 85 430 135]);

add_line(subPath, 'Clock_Guid/1', 'LUT_z_d/1',    'autorouting', 'on');
add_line(subPath, 'Clock_Guid/1', 'LUT_zdot_d/1', 'autorouting', 'on');
add_line(subPath, 'LUT_z_d/1',    'z_d/1',        'autorouting', 'on');
add_line(subPath, 'LUT_zdot_d/1', 'zdot_d/1',     'autorouting', 'on');

% ------------------------------------------------------------------------------
% 2. ALOS WAYPOINT GUIDANCE SUBSYSTEM (Bit-exact match to GNC/ALOSpsi.m)
% ------------------------------------------------------------------------------
alosPath = [subPath '/ALOS_Guidance'];
add_block('simulink/Ports & Subsystems/Subsystem', alosPath, ...
    'Position', [200 185 390 295], 'BackgroundColor', 'lightBlue');
buildALOS(alosPath);

% ------------------------------------------------------------------------------
% 3. LOS OBSERVER SUBSYSTEM (Bit-exact match to GNC/LOSobserver.m + sat)
% ------------------------------------------------------------------------------
obsPath = [subPath '/LOS_Observer'];
add_block('simulink/Ports & Subsystems/Subsystem', obsPath, ...
    'Position', [465 185 635 285], 'BackgroundColor', 'lightBlue');
buildLOSObserver(obsPath);

% Connect Guidance internals
add_line(subPath, 'eta/1',           'ZOH_eta/1');
add_line(subPath, 'ZOH_eta/1',       'ALOS_Guidance/1', 'autorouting', 'on');
add_line(subPath, 'ALOS_Guidance/1', 'LOS_Observer/1',  'autorouting', 'on'); % psi_ref
add_line(subPath, 'ALOS_Guidance/2', 'y_e/1',           'autorouting', 'on'); % y_e
add_line(subPath, 'LOS_Observer/1',  'psi_d/1',         'autorouting', 'on'); % psi_d
add_line(subPath, 'LOS_Observer/2',  'r_d/1',           'autorouting', 'on'); % r_d

end

% ==============================================================================
% SUB-BUILDER: ALOS_Guidance (GNC/ALOSpsi.m)
% ==============================================================================
function buildALOS(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1', [p '/eta'], ...
    'Port', '1', 'PortDimensions', '6', 'Position', [20 123 50 137]);
add_block('simulink/Ports & Subsystems/Out1', [p '/psi_ref'], ...
    'Port', '1', 'PortDimensions', '1', 'Position', [960 153 990 167]);
add_block('simulink/Ports & Subsystems/Out1', [p '/y_e'], ...
    'Port', '2', 'PortDimensions', '1', 'Position', [960 253 990 267]);

% Extract North-East position [x; y] = eta(1:2)
add_block('simulink/Signal Routing/Selector', [p '/Sel_NE'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', ...
    'InputPortWidth', '6', 'IndexOptions', 'Index vector (dialog)', ...
    'Indices', '[1 2]', 'Position', [85 111 125 149]);

% Waypoint segment lookup: seg_table [4 x nWpt] = [xk; yk; pi_h; d]
add_block('simulink/Sources/Constant', [p '/SegTable'], ...
    'Value', 'simParams.guid.seg_table', 'VectorParams1D', 'off', ...
    'Position', [85 265 185 295]);
add_block('simulink/Discrete/Unit Delay', [p '/State_k'], ...
    'InitialCondition', '1', 'SampleTime', 'simParams.guid.Ts', ...
    'Position', [130 340 165 370]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_Seg'], ...
    'NumberOfDimensions', '2', 'IndexMode', 'One-based', ...
    'IndexOptionArray', {'Select all', 'Index vector (port)'}, ...
    'IndexParamArray', {'1', '1'}, ...
    'OutputSizeArray', {'1', '1'}, ...
    'Position', [235 270 285 330]);
add_block('simulink/Math Operations/Reshape', [p '/Seg_1D'], ...
    'OutputDimensionality', '1-D array', 'Position', [315 285 355 315]);
add_block('simulink/Signal Routing/Demux', [p '/Demux_Seg'], ...
    'Outputs', '[2 1 1]', 'Position', [385 240 390 360]); % [xk;yk], pi_h, d

% Relative position [dx; dy] = [x; y] - [xk; yk]
add_block('simulink/Math Operations/Sum', [p '/PosErr'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', ...
    'Position', [450 120 480 165]);
add_block('simulink/Signal Routing/Demux', [p '/Demux_dxy'], ...
    'Outputs', '2', 'Position', [510 115 515 170]);

% Rotation by pi_h -> along-track x_e and cross-track y_e
add_block('simulink/Math Operations/Trigonometric Function', [p '/sc_pih'], ...
    'Operator', 'sincos', 'Position', [450 280 485 320]);

% x_e = dx*cos(pi_h) + dy*sin(pi_h)
add_block('simulink/Math Operations/Product', [p '/dx_c'], 'Inputs', '**', 'Position', [565 70 595 100]);
add_block('simulink/Math Operations/Product', [p '/dy_s'], 'Inputs', '**', 'Position', [565 115 595 145]);
add_block('simulink/Math Operations/Sum', [p '/Sum_xe'], 'IconShape', 'rectangular', 'Inputs', '++', 'Position', [635 85 665 130]);

% y_e = -dx*sin(pi_h) + dy*cos(pi_h)
add_block('simulink/Math Operations/Product', [p '/dx_s'], 'Inputs', '**', 'Position', [565 175 595 205]);
add_block('simulink/Math Operations/Product', [p '/dy_c'], 'Inputs', '**', 'Position', [565 220 595 250]);
add_block('simulink/Math Operations/Sum', [p '/Sum_ye'], 'IconShape', 'rectangular', 'Inputs', '-+', 'Position', [635 190 665 235]);

% Waypoint switching: k_next = k + double((d - x_e < R_switch) && (k < nWpt))
add_block('simulink/Math Operations/Sum', [p '/RemDist'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [705 335 735 375]);
add_block('simulink/Sources/Constant', [p '/R_switch'], ...
    'Value', 'simParams.guid.R_switch', 'Position', [690 390 755 414]);
add_block('simulink/Logic and Bit Operations/Relational Operator', [p '/Cmp_Dist'], ...
    'Operator', '<', 'Position', [785 347 815 378]);

add_block('simulink/Sources/Constant', [p '/nWpt'], ...
    'Value', 'simParams.guid.nWpt', 'Position', [690 430 755 454]);
add_block('simulink/Logic and Bit Operations/Relational Operator', [p '/Cmp_k'], ...
    'Operator', '<', 'Position', [785 415 815 446]);

add_block('simulink/Logic and Bit Operations/Logical Operator', [p '/And_Switch'], ...
    'Operator', 'AND', 'Inputs', '2', 'Position', [845 375 875 415]);
add_block('simulink/Signal Attributes/Data Type Conversion', [p '/Bool2Dbl'], ...
    'OutDataTypeStr', 'double', 'Position', [900 382 945 408]);
add_block('simulink/Math Operations/Sum', [p '/Inc_k'], ...
    'IconShape', 'rectangular', 'Inputs', '++', 'Position', [965 375 995 415]);

% Adaptive crab angle estimator:
%   beta_hat(k+1) = beta_hat(k) + h * gamma_h * Delta_h * y_e / sqrt(Delta_h^2 + y_e^2)
add_block('simulink/Discrete/Unit Delay', [p '/State_beta'], ...
    'InitialCondition', '0', 'SampleTime', 'simParams.guid.Ts', ...
    'Position', [740 280 775 310]);
add_block('simulink/Math Operations/Math Function', [p '/ye_sq'], ...
    'Operator', 'square', 'Position', [705 240 735 266]);
add_block('simulink/Math Operations/Bias', [p '/Add_DeltaSq'], ...
    'Bias', 'simParams.guid.Delta_h_sq', 'Position', [755 238 800 268]);
add_block('simulink/Math Operations/Sqrt', [p '/Sqrt_Den'], ...
    'Position', [820 238 850 268]);
add_block('simulink/Math Operations/Product', [p '/ye_div_den'], ...
    'Inputs', '*/', 'Position', [870 225 900 260]);
add_block('simulink/Math Operations/Gain', [p '/Gain_beta'], ...
    'Gain', 'simParams.guid.Ts * simParams.guid.gamma_h * simParams.guid.Delta_h', ...
    'Position', [920 227 965 258]);
add_block('simulink/Math Operations/Sum', [p '/Sum_beta'], ...
    'IconShape', 'rectangular', 'Inputs', '++', 'Position', [810 295 840 335]);

% ALOS law: psi_ref = pi_h - beta_hat - atan(y_e / Delta_h)
add_block('simulink/Math Operations/Gain', [p '/Inv_Delta'], ...
    'Gain', '1 / simParams.guid.Delta_h', 'Position', [715 160 765 190]);
add_block('simulink/Math Operations/Trigonometric Function', [p '/Atan_ye'], ...
    'Operator', 'atan', 'Position', [790 160 825 190]);
add_block('simulink/Math Operations/Sum', [p '/Sum_psiref'], ...
    'IconShape', 'rectangular', 'Inputs', '+--', 'Position', [875 135 905 185]);

% Wiring
add_line(p, 'eta/1',      'Sel_NE/1');
add_line(p, 'SegTable/1', 'Sel_Seg/1', 'autorouting', 'on');
add_line(p, 'State_k/1',  'Sel_Seg/2', 'autorouting', 'on');
add_line(p, 'Sel_Seg/1',  'Seg_1D/1');
add_line(p, 'Seg_1D/1',   'Demux_Seg/1');

add_line(p, 'Sel_NE/1',    'PosErr/1', 'autorouting', 'on');
add_line(p, 'Demux_Seg/1', 'PosErr/2', 'autorouting', 'on');
add_line(p, 'PosErr/1',    'Demux_dxy/1');
add_line(p, 'Demux_Seg/2', 'sc_pih/1', 'autorouting', 'on');

% x_e, y_e
add_line(p, 'Demux_dxy/1', 'dx_c/1', 'autorouting', 'on');
add_line(p, 'sc_pih/2',    'dx_c/2', 'autorouting', 'on');
add_line(p, 'Demux_dxy/2', 'dy_s/1', 'autorouting', 'on');
add_line(p, 'sc_pih/1',    'dy_s/2', 'autorouting', 'on');
add_line(p, 'dx_c/1',      'Sum_xe/1', 'autorouting', 'on');
add_line(p, 'dy_s/1',      'Sum_xe/2', 'autorouting', 'on');

add_line(p, 'Demux_dxy/1', 'dx_s/1', 'autorouting', 'on');
add_line(p, 'sc_pih/1',    'dx_s/2', 'autorouting', 'on');
add_line(p, 'Demux_dxy/2', 'dy_c/1', 'autorouting', 'on');
add_line(p, 'sc_pih/2',    'dy_c/2', 'autorouting', 'on');
add_line(p, 'dx_s/1',      'Sum_ye/1', 'autorouting', 'on');
add_line(p, 'dy_c/1',      'Sum_ye/2', 'autorouting', 'on');

% Waypoint switching feedback loop
add_line(p, 'Demux_Seg/3', 'RemDist/1',    'autorouting', 'on'); % d
add_line(p, 'Sum_xe/1',    'RemDist/2',    'autorouting', 'on'); % x_e
add_line(p, 'RemDist/1',   'Cmp_Dist/1',   'autorouting', 'on');
add_line(p, 'R_switch/1',  'Cmp_Dist/2',   'autorouting', 'on');
add_line(p, 'State_k/1',   'Cmp_k/1',      'autorouting', 'on');
add_line(p, 'nWpt/1',      'Cmp_k/2',      'autorouting', 'on');
add_line(p, 'Cmp_Dist/1',  'And_Switch/1', 'autorouting', 'on');
add_line(p, 'Cmp_k/1',     'And_Switch/2', 'autorouting', 'on');
add_line(p, 'And_Switch/1','Bool2Dbl/1',   'autorouting', 'on');
add_line(p, 'State_k/1',   'Inc_k/1',      'autorouting', 'on');
add_line(p, 'Bool2Dbl/1',  'Inc_k/2',      'autorouting', 'on');
add_line(p, 'Inc_k/1',     'State_k/1',    'autorouting', 'on');

% Beta_hat feedback loop
add_line(p, 'Sum_ye/1',      'ye_sq/1',      'autorouting', 'on');
add_line(p, 'ye_sq/1',       'Add_DeltaSq/1','autorouting', 'on');
add_line(p, 'Add_DeltaSq/1', 'Sqrt_Den/1',   'autorouting', 'on');
add_line(p, 'Sum_ye/1',      'ye_div_den/1', 'autorouting', 'on');
add_line(p, 'Sqrt_Den/1',    'ye_div_den/2', 'autorouting', 'on');
add_line(p, 'ye_div_den/1',  'Gain_beta/1',  'autorouting', 'on');
add_line(p, 'State_beta/1',  'Sum_beta/1',   'autorouting', 'on');
add_line(p, 'Gain_beta/1',   'Sum_beta/2',   'autorouting', 'on');
add_line(p, 'Sum_beta/1',    'State_beta/1', 'autorouting', 'on');

% Outputs psi_ref & y_e
add_line(p, 'Sum_ye/1',    'Inv_Delta/1',   'autorouting', 'on');
add_line(p, 'Inv_Delta/1', 'Atan_ye/1',     'autorouting', 'on');
add_line(p, 'Demux_Seg/2', 'Sum_psiref/1',  'autorouting', 'on'); % pi_h
add_line(p, 'State_beta/1','Sum_psiref/2',  'autorouting', 'on'); % beta_hat
add_line(p, 'Atan_ye/1',   'Sum_psiref/3',  'autorouting', 'on'); % atan(y_e/Delta_h)
add_line(p, 'Sum_psiref/1','psi_ref/1',     'autorouting', 'on');
add_line(p, 'Sum_ye/1',    'y_e/1',         'autorouting', 'on');
end

% ==============================================================================
% SUB-BUILDER: LOS_Observer (GNC/LOSobserver.m + sat(r_d, r_max))
% ==============================================================================
function buildLOSObserver(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1', [p '/psi_ref'], ...
    'Port', '1', 'PortDimensions', '1', 'Position', [20 83 50 97]);
add_block('simulink/Ports & Subsystems/Out1', [p '/psi_d'], ...
    'Port', '1', 'PortDimensions', '1', 'Position', [710 43 740 57]);
add_block('simulink/Ports & Subsystems/Out1', [p '/r_d'], ...
    'Port', '2', 'PortDimensions', '1', 'Position', [710 183 740 197]);

% States at step k: psi_d (IC = psi0), r_d (IC = 0)
add_block('simulink/Discrete/Unit Delay', [p '/State_psi_d'], ...
    'InitialCondition', 'simParams.guid.psi0', 'SampleTime', 'simParams.guid.Ts', ...
    'Position', [580 35 615 65]);
add_block('simulink/Discrete/Unit Delay', [p '/State_r_d'], ...
    'InitialCondition', '0', 'SampleTime', 'simParams.guid.Ts', ...
    'Position', [580 175 615 205]);

% angleError = ssa(psi_ref - psi_d)
add_block('simulink/Math Operations/Sum', [p '/Err_psi'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [100 75 130 115]);
slx_addSSA(p, 'SSA_Obs', [165 75 230 115]);

% rate_dot = wn^2 * angleError - 2*wn * r_d
add_block('simulink/Math Operations/Gain', [p '/Gain_wn2'], ...
    'Gain', 'simParams.guid.wn_obs_sq', 'Position', [270 80 325 110]);
add_block('simulink/Math Operations/Gain', [p '/Gain_2wn'], ...
    'Gain', 'simParams.guid.two_wn_obs', 'Position', [270 140 325 170]);
add_block('simulink/Math Operations/Sum', [p '/RateDot'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [365 95 395 145]);

% Forward Euler + Saturation:
%   psi_d_next = psi_d + h * r_d
%   r_d_next   = sat(r_d + h * rate_dot, r_max)
add_block('simulink/Math Operations/Gain', [p '/Gain_h_psi'], ...
    'Gain', 'simParams.guid.Ts', 'Position', [430 35 475 65]);
add_block('simulink/Math Operations/Sum', [p '/Next_psi_d'], ...
    'IconShape', 'rectangular', 'Inputs', '++', 'Position', [510 30 540 70]);

add_block('simulink/Math Operations/Gain', [p '/Gain_h_r'], ...
    'Gain', 'simParams.guid.Ts', 'Position', [430 105 475 135]);
add_block('simulink/Math Operations/Sum', [p '/Next_r_raw'], ...
    'IconShape', 'rectangular', 'Inputs', '++', 'Position', [500 170 530 210]);
add_block('simulink/Discontinuities/Saturation', [p '/Sat_r_d'], ...
    'UpperLimit', 'simParams.guid.r_max', 'LowerLimit', '-simParams.guid.r_max', ...
    'Position', [540 175 565 205]);

% Wiring
add_line(p, 'psi_ref/1',     'Err_psi/1',    'autorouting', 'on');
add_line(p, 'State_psi_d/1', 'Err_psi/2',    'autorouting', 'on');
add_line(p, 'Err_psi/1',     'SSA_Obs/1',    'autorouting', 'on');
add_line(p, 'SSA_Obs/1',     'Gain_wn2/1',   'autorouting', 'on');
add_line(p, 'State_r_d/1',   'Gain_2wn/1',   'autorouting', 'on');
add_line(p, 'Gain_wn2/1',    'RateDot/1',    'autorouting', 'on');
add_line(p, 'Gain_2wn/1',    'RateDot/2',    'autorouting', 'on');

add_line(p, 'State_r_d/1',   'Gain_h_psi/1', 'autorouting', 'on');
add_line(p, 'State_psi_d/1', 'Next_psi_d/1', 'autorouting', 'on');
add_line(p, 'Gain_h_psi/1',  'Next_psi_d/2', 'autorouting', 'on');
add_line(p, 'Next_psi_d/1',  'State_psi_d/1','autorouting', 'on');

add_line(p, 'RateDot/1',     'Gain_h_r/1',   'autorouting', 'on');
add_line(p, 'State_r_d/1',   'Next_r_raw/1', 'autorouting', 'on');
add_line(p, 'Gain_h_r/1',    'Next_r_raw/2', 'autorouting', 'on');
add_line(p, 'Next_r_raw/1',  'Sat_r_d/1',    'autorouting', 'on');
add_line(p, 'Sat_r_d/1',     'State_r_d/1',  'autorouting', 'on');

add_line(p, 'State_psi_d/1', 'psi_d/1',      'autorouting', 'on');
add_line(p, 'State_r_d/1',   'r_d/1',        'autorouting', 'on');
end
