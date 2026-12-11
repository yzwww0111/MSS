function populate_Controller(subPath)
% populate_Controller  Populate a pure-Simulink Controller subsystem combining:
%   1. Depth_Heading_Control: Gradient-based depth controller + Heading PID
%      (matches SIMblueROV2.m lines 122-150 & 178-182)
%   2. Thrust_Allocation: 5-axis minimum-norm allocation + T200 signed
%      quadratic thrust inversion, RPM clipping, and forward mapping
%      (matches SIMblueROV2.m lines 153-159)
%
% Reserved Interfaces:
%   Input  1: z_d      (1)  Desired depth (m)
%   Input  2: zdot_d   (1)  Desired depth rate (m/s)
%   Input  3: psi_d    (1)  Desired heading (rad)
%   Input  4: r_d      (1)  Desired yaw rate (rad/s)
%   Input  5: nu       (6)  Body velocities [u v w p q r]'
%   Input  6: eta      (6)  NED pose [N E D phi theta psi]'
%   Input  7: nu_c     (6)  Body current velocity [u_c v_c w_c 0 0 0]'
%   Output 1: tau_ctrl (6)  Applied thruster wrench at CG (N, Nm)
%   Output 2: tau_cmd  (6)  Commanded wrench [X_d 0 Z_d 0 0 N_d]'
%   Output 3: rpm_cmd  (6)  Commanded thruster speeds (rpm)
%   Output 4: rpm      (6)  Saturated applied thruster speeds (rpm)
%
% Pure Simulink blocks only (zero MATLAB Function wrappers). Ts = 0.05 s.

slx_clearSubsystem(subPath);

% ------------------------------------------------------------------------------
% TOP-LEVEL PORTS OF CONTROLLER
% ------------------------------------------------------------------------------
inNames = {'z_d','zdot_d','psi_d','r_d','nu','eta','nu_c'};
inDims  = {'1',  '1',     '1',    '1',  '6', '6',  '6'};
for i = 1:numel(inNames)
    y = 35 + (i - 1) * 45;
    add_block('simulink/Ports & Subsystems/In1', [subPath '/' inNames{i}], ...
        'Port', num2str(i), 'PortDimensions', inDims{i}, 'SampleTime', '-1', ...
        'Position', [25 y 55 y+14]);
end

% Sample continuous feedback signals cleanly at controller rate Ts = 0.05 s
add_block('simulink/Discrete/Zero-Order Hold', [subPath '/ZOH_nu'], ...
    'SampleTime', 'simParams.ctrl.Ts', 'Position', [95 208 130 238]);
add_block('simulink/Discrete/Zero-Order Hold', [subPath '/ZOH_eta'], ...
    'SampleTime', 'simParams.ctrl.Ts', 'Position', [95 253 130 283]);
add_block('simulink/Discrete/Zero-Order Hold', [subPath '/ZOH_nu_c'], ...
    'SampleTime', 'simParams.ctrl.Ts', 'Position', [95 298 130 328]);

outNames = {'tau_ctrl','tau_cmd','rpm_cmd','rpm'};
for j = 1:numel(outNames)
    y = 65 + (j - 1) * 65;
    add_block('simulink/Ports & Subsystems/Out1', [subPath '/' outNames{j}], ...
        'Port', num2str(j), 'PortDimensions', '6', ...
        'Position', [700 y 730 y+14]);
end

% ------------------------------------------------------------------------------
% 1. DEPTH GRADIENT + HEADING PID CONTROL
% ------------------------------------------------------------------------------
ctrlPath = [subPath '/Depth_Heading_Control'];
add_block('simulink/Ports & Subsystems/Subsystem', ctrlPath, ...
    'Position', [195 30 400 340], 'BackgroundColor', 'green');
buildDepthHeadingCtrl(ctrlPath);

% ------------------------------------------------------------------------------
% 2. THRUST ALLOCATION & T200 THRUSTER MODEL
% ------------------------------------------------------------------------------
allocPath = [subPath '/Thrust_Allocation'];
add_block('simulink/Ports & Subsystems/Subsystem', allocPath, ...
    'Position', [465 95 645 265], 'BackgroundColor', 'orange');
buildThrustAllocation(allocPath);

% Connect internals
add_line(subPath, 'z_d/1',    'Depth_Heading_Control/1', 'autorouting', 'on');
add_line(subPath, 'zdot_d/1', 'Depth_Heading_Control/2', 'autorouting', 'on');
add_line(subPath, 'psi_d/1',  'Depth_Heading_Control/3', 'autorouting', 'on');
add_line(subPath, 'r_d/1',    'Depth_Heading_Control/4', 'autorouting', 'on');

add_line(subPath, 'nu/1',       'ZOH_nu/1');
add_line(subPath, 'eta/1',      'ZOH_eta/1');
add_line(subPath, 'nu_c/1',     'ZOH_nu_c/1');
add_line(subPath, 'ZOH_nu/1',   'Depth_Heading_Control/5', 'autorouting', 'on');
add_line(subPath, 'ZOH_eta/1',  'Depth_Heading_Control/6', 'autorouting', 'on');
add_line(subPath, 'ZOH_nu_c/1', 'Depth_Heading_Control/7', 'autorouting', 'on');

add_line(subPath, 'Depth_Heading_Control/1', 'Thrust_Allocation/1', 'autorouting', 'on');
add_line(subPath, 'Depth_Heading_Control/1', 'tau_cmd/1',           'autorouting', 'on');
add_line(subPath, 'Thrust_Allocation/1',     'tau_ctrl/1',          'autorouting', 'on');
add_line(subPath, 'Thrust_Allocation/2',     'rpm_cmd/1',           'autorouting', 'on');
add_line(subPath, 'Thrust_Allocation/3',     'rpm/1',               'autorouting', 'on');

end

% ==============================================================================
% SUB-BUILDER 1: Depth_Heading_Control
% ==============================================================================
function buildDepthHeadingCtrl(p)
slx_clearSubsystem(p);

inSpecs = {'z_d','1'; 'zdot_d','1'; 'psi_d','1'; 'r_d','1'; 'nu','6'; 'eta','6'; 'nu_c','6'};
for i = 1:size(inSpecs, 1)
    y = 30 + (i - 1) * 65;
    add_block('simulink/Ports & Subsystems/In1', [p '/' inSpecs{i,1}], ...
        'Port', num2str(i), 'PortDimensions', inSpecs{i,2}, ...
        'Position', [20 y 50 y+14]);
end
add_block('simulink/Ports & Subsystems/Out1', [p '/tau_cmd'], ...
    'Port', '1', 'PortDimensions', '6', 'Position', [1060 223 1090 237]);

% Extract needed scalar/vector channels
add_block('simulink/Signal Routing/Selector', [p '/Sel_uv'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '[1 2]', 'Position', [110 275 150 305]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_w'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '3', 'Position', [110 315 150 345]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_r'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '6', 'Position', [110 355 150 385]);

add_block('simulink/Signal Routing/Selector', [p '/Sel_z'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '3', 'Position', [110 405 150 435]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_att'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '[4 5 6]', 'Position', [110 445 150 475]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_psi'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '6', 'Position', [110 485 150 515]);

add_block('simulink/Signal Routing/Selector', [p '/Sel_wc'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '3', 'Position', [110 535 150 565]);

% Compute R(3,:) = r3 (1-D length 3) and R(3,3) via reusable matrix Rzyx
slx_addRzyx(p, 'Rzyx_Ctrl', [195 435 265 485]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_R3'], ...
    'NumberOfDimensions', '2', 'IndexMode', 'One-based', ...
    'IndexOptionArray', {'Index vector (dialog)', 'Select all'}, ...
    'IndexParamArray', {'3', '1'}, 'OutputSizeArray', {'1', '1'}, ...
    'Position', [305 440 355 480]);
add_block('simulink/Math Operations/Reshape', [p '/r3_vec'], ...
    'OutputDimensionality', '1-D array', 'Position', [380 445 420 475]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_R33'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '3', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '3', 'Position', [450 445 490 475]);

% --- DEPTH OUTER LOOP & GRADIENT DESCENT ---
% e_z = eta(3) - z_d
add_block('simulink/Math Operations/Sum', [p '/Sum_ez'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [260 25 290 65]);

% Discrete state z_int (Forward Euler: z_int_next = z_int + h * e_z)
add_block('simulink/Discrete/Unit Delay', [p '/State_z_int'], ...
    'InitialCondition', '0', 'SampleTime', 'simParams.ctrl.Ts', 'Position', [360 80 395 110]);
add_block('simulink/Math Operations/Gain', [p '/Gain_h_ez'], ...
    'Gain', 'simParams.ctrl.Ts', 'Position', [320 130 365 160]);
add_block('simulink/Math Operations/Sum', [p '/Next_z_int'], ...
    'IconShape', 'rectangular', 'Inputs', '++', 'Position', [405 125 435 165]);

% alpha_z = zdot_d - Kp_z * (e_z + z_int / T_z)
add_block('simulink/Math Operations/Gain', [p '/Gain_invTz'], ...
    'Gain', '1 / simParams.ctrl.T_z', 'Position', [445 80 490 110]);
add_block('simulink/Math Operations/Sum', [p '/Sum_ez_int'], ...
    'IconShape', 'rectangular', 'Inputs', '++', 'Position', [520 35 550 75]);
add_block('simulink/Math Operations/Gain', [p '/Gain_Kpz'], ...
    'Gain', 'simParams.ctrl.Kp_z', 'Position', [575 40 620 70]);
add_block('simulink/Math Operations/Sum', [p '/Sum_alpha_z'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [650 80 680 120]);

% Discrete state w_d (Forward Euler: w_d_next = w_d - h * k_grad * gradJ)
add_block('simulink/Discrete/Unit Delay', [p '/State_w_d'], ...
    'InitialCondition', '0', 'SampleTime', 'simParams.ctrl.Ts', 'Position', [450 225 485 255]);
add_block('simulink/Signal Routing/Mux', [p '/Mux_uvwd'], ...
    'Inputs', '2', 'Position', [520 205 525 265]); % [u; v; w_d]
add_block('simulink/Math Operations/Dot Product', [p '/Dot_zdot_pred'], ...
    'Position', [575 215 610 255]);
add_block('simulink/Math Operations/Sum', [p '/Sum_sigma'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [715 190 745 230]);
add_block('simulink/Math Operations/Product', [p '/Prod_gradJ'], ...
    'Inputs', '**', 'Position', [780 195 810 235]);
add_block('simulink/Math Operations/Gain', [p '/Gain_h_kgrad'], ...
    'Gain', 'simParams.ctrl.Ts * simParams.ctrl.k_grad', 'Position', [835 200 885 230]);
add_block('simulink/Math Operations/Sum', [p '/Next_w_d'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [520 295 550 335]);

% Heave force: tau3 = netBuoyancy * R(3,3) + D(3,3)*(w_d - nu_c(3)) + Kp_w*(w_d - w)
add_block('simulink/Math Operations/Gain', [p '/Gain_netB'], ...
    'Gain', 'simParams.ctrl.netBuoyancy', 'Position', [620 385 680 415]);
add_block('simulink/Math Operations/Sum', [p '/Diff_wd_wc'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [620 330 650 365]);
add_block('simulink/Math Operations/Gain', [p '/Gain_D33'], ...
    'Gain', 'simParams.ctrl.D33', 'Position', [680 332 730 362]);
add_block('simulink/Math Operations/Sum', [p '/Diff_wd_w'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [620 275 650 310]);
add_block('simulink/Math Operations/Gain', [p '/Gain_Kpw'], ...
    'Gain', 'simParams.ctrl.Kp_w', 'Position', [680 277 730 307]);
add_block('simulink/Math Operations/Sum', [p '/Sum_tau3'], ...
    'IconShape', 'rectangular', 'Inputs', '+++', 'Position', [800 315 830 375]);

% --- HEADING PID CONTROLLER ---
% e_psi = ssa(psi - psi_d)
add_block('simulink/Math Operations/Sum', [p '/Diff_psi'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [260 515 290 555]);
slx_addSSA(p, 'SSA_Ctrl', [325 515 390 555]);

% Discrete state psi_int (Forward Euler: psi_int_next = psi_int + h * e_psi)
add_block('simulink/Discrete/Unit Delay', [p '/State_psi_int'], ...
    'InitialCondition', '0', 'SampleTime', 'simParams.ctrl.Ts', 'Position', [450 580 485 610]);
add_block('simulink/Math Operations/Gain', [p '/Gain_h_epsi'], ...
    'Gain', 'simParams.ctrl.Ts', 'Position', [420 630 465 660]);
add_block('simulink/Math Operations/Sum', [p '/Next_psi_int'], ...
    'IconShape', 'rectangular', 'Inputs', '++', 'Position', [510 625 540 665]);

% tau6 = -Kp_psi * e_psi - Kd_psi * (r - r_d) - Ki_psi * psi_int
add_block('simulink/Math Operations/Gain', [p '/Gain_Kp_psi'], ...
    'Gain', 'simParams.ctrl.Kp_psi', 'Position', [520 520 580 550]);
add_block('simulink/Math Operations/Sum', [p '/Diff_r'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [450 475 480 510]);
add_block('simulink/Math Operations/Gain', [p '/Gain_Kd_psi'], ...
    'Gain', 'simParams.ctrl.Kd_psi', 'Position', [520 477 580 507]);
add_block('simulink/Math Operations/Gain', [p '/Gain_Ki_psi'], ...
    'Gain', 'simParams.ctrl.Ki_psi', 'Position', [520 580 580 610]);
add_block('simulink/Math Operations/Sum', [p '/Sum_tau6'], ...
    'IconShape', 'rectangular', 'Inputs', '---', 'Position', [665 510 695 570]);

% --- ASSEMBLE tau_cmd = [tau1; 0; tau3; 0; 0; tau6] ---
add_block('simulink/Sources/Constant', [p '/Const_tau1'], ...
    'Value', 'simParams.ctrl.tau1', 'Position', [845 110 915 135]);
add_block('simulink/Sources/Constant', [p '/Const_Zero'], ...
    'Value', '0', 'Position', [865 155 915 180]);
add_block('simulink/Signal Routing/Mux', [p '/Mux_tau_cmd'], ...
    'Inputs', '6', 'Position', [985 155 990 305]);

% Wiring: Input selectors
add_line(p, 'nu/1',   'Sel_uv/1',  'autorouting', 'on');
add_line(p, 'nu/1',   'Sel_w/1',   'autorouting', 'on');
add_line(p, 'nu/1',   'Sel_r/1',   'autorouting', 'on');
add_line(p, 'eta/1',  'Sel_z/1',   'autorouting', 'on');
add_line(p, 'eta/1',  'Sel_att/1', 'autorouting', 'on');
add_line(p, 'eta/1',  'Sel_psi/1', 'autorouting', 'on');
add_line(p, 'nu_c/1', 'Sel_wc/1',  'autorouting', 'on');

% R(3,:) and R(3,3)
add_line(p, 'Sel_att/1',   'Rzyx_Ctrl/1', 'autorouting', 'on');
add_line(p, 'Rzyx_Ctrl/1', 'Sel_R3/1',    'autorouting', 'on');
add_line(p, 'Sel_R3/1',    'r3_vec/1',    'autorouting', 'on');
add_line(p, 'r3_vec/1',    'Sel_R33/1',   'autorouting', 'on');

% Depth outer loop & gradient descent
add_line(p, 'Sel_z/1',       'Sum_ez/1',       'autorouting', 'on');
add_line(p, 'z_d/1',         'Sum_ez/2',       'autorouting', 'on');
add_line(p, 'Sum_ez/1',      'Gain_h_ez/1',    'autorouting', 'on');
add_line(p, 'State_z_int/1', 'Next_z_int/1',   'autorouting', 'on');
add_line(p, 'Gain_h_ez/1',   'Next_z_int/2',   'autorouting', 'on');
add_line(p, 'Next_z_int/1',  'State_z_int/1',  'autorouting', 'on');

add_line(p, 'State_z_int/1', 'Gain_invTz/1',   'autorouting', 'on');
add_line(p, 'Sum_ez/1',      'Sum_ez_int/1',   'autorouting', 'on');
add_line(p, 'Gain_invTz/1',  'Sum_ez_int/2',   'autorouting', 'on');
add_line(p, 'Sum_ez_int/1',  'Gain_Kpz/1',     'autorouting', 'on');
add_line(p, 'zdot_d/1',      'Sum_alpha_z/1',  'autorouting', 'on');
add_line(p, 'Gain_Kpz/1',    'Sum_alpha_z/2',  'autorouting', 'on');

add_line(p, 'Sel_uv/1',       'Mux_uvwd/1',      'autorouting', 'on');
add_line(p, 'State_w_d/1',    'Mux_uvwd/2',      'autorouting', 'on');
add_line(p, 'r3_vec/1',       'Dot_zdot_pred/1', 'autorouting', 'on');
add_line(p, 'Mux_uvwd/1',     'Dot_zdot_pred/2', 'autorouting', 'on');
add_line(p, 'Dot_zdot_pred/1','Sum_sigma/1',     'autorouting', 'on');
add_line(p, 'Sum_alpha_z/1',  'Sum_sigma/2',     'autorouting', 'on');
add_line(p, 'Sum_sigma/1',    'Prod_gradJ/1',    'autorouting', 'on');
add_line(p, 'Sel_R33/1',      'Prod_gradJ/2',    'autorouting', 'on');
add_line(p, 'Prod_gradJ/1',   'Gain_h_kgrad/1',  'autorouting', 'on');
add_line(p, 'State_w_d/1',    'Next_w_d/1',      'autorouting', 'on');
add_line(p, 'Gain_h_kgrad/1', 'Next_w_d/2',      'autorouting', 'on');
add_line(p, 'Next_w_d/1',     'State_w_d/1',     'autorouting', 'on');

% tau3
add_line(p, 'Sel_R33/1',     'Gain_netB/1',   'autorouting', 'on');
add_line(p, 'State_w_d/1',   'Diff_wd_wc/1',  'autorouting', 'on');
add_line(p, 'Sel_wc/1',      'Diff_wd_wc/2',  'autorouting', 'on');
add_line(p, 'Diff_wd_wc/1',  'Gain_D33/1',    'autorouting', 'on');
add_line(p, 'State_w_d/1',   'Diff_wd_w/1',   'autorouting', 'on');
add_line(p, 'Sel_w/1',       'Diff_wd_w/2',   'autorouting', 'on');
add_line(p, 'Diff_wd_w/1',   'Gain_Kpw/1',    'autorouting', 'on');
add_line(p, 'Gain_netB/1',   'Sum_tau3/1',    'autorouting', 'on');
add_line(p, 'Gain_D33/1',    'Sum_tau3/2',    'autorouting', 'on');
add_line(p, 'Gain_Kpw/1',    'Sum_tau3/3',    'autorouting', 'on');

% Heading PID
add_line(p, 'Sel_psi/1',       'Diff_psi/1',      'autorouting', 'on');
add_line(p, 'psi_d/1',         'Diff_psi/2',      'autorouting', 'on');
add_line(p, 'Diff_psi/1',      'SSA_Ctrl/1',      'autorouting', 'on');
add_line(p, 'SSA_Ctrl/1',      'Gain_h_epsi/1',   'autorouting', 'on');
add_line(p, 'State_psi_int/1', 'Next_psi_int/1',  'autorouting', 'on');
add_line(p, 'Gain_h_epsi/1',   'Next_psi_int/2',  'autorouting', 'on');
add_line(p, 'Next_psi_int/1',  'State_psi_int/1', 'autorouting', 'on');

add_line(p, 'SSA_Ctrl/1',      'Gain_Kp_psi/1', 'autorouting', 'on');
add_line(p, 'Sel_r/1',         'Diff_r/1',      'autorouting', 'on');
add_line(p, 'r_d/1',           'Diff_r/2',      'autorouting', 'on');
add_line(p, 'Diff_r/1',        'Gain_Kd_psi/1', 'autorouting', 'on');
add_line(p, 'State_psi_int/1', 'Gain_Ki_psi/1', 'autorouting', 'on');
add_line(p, 'Gain_Kp_psi/1',   'Sum_tau6/1',    'autorouting', 'on');
add_line(p, 'Gain_Kd_psi/1',   'Sum_tau6/2',    'autorouting', 'on');
add_line(p, 'Gain_Ki_psi/1',   'Sum_tau6/3',    'autorouting', 'on');

% Mux tau_cmd
add_line(p, 'Const_tau1/1', 'Mux_tau_cmd/1', 'autorouting', 'on');
add_line(p, 'Const_Zero/1', 'Mux_tau_cmd/2', 'autorouting', 'on');
add_line(p, 'Sum_tau3/1',   'Mux_tau_cmd/3', 'autorouting', 'on');
add_line(p, 'Const_Zero/1', 'Mux_tau_cmd/4', 'autorouting', 'on');
add_line(p, 'Const_Zero/1', 'Mux_tau_cmd/5', 'autorouting', 'on');
add_line(p, 'Sum_tau6/1',   'Mux_tau_cmd/6', 'autorouting', 'on');
add_line(p, 'Mux_tau_cmd/1','tau_cmd/1',     'autorouting', 'on');
end

% ==============================================================================
% SUB-BUILDER 2: Thrust_Allocation (6 T200 Thrusters, Pure Vectorized Matrix)
% ==============================================================================
function buildThrustAllocation(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1', [p '/tau_cmd'], ...
    'Port', '1', 'PortDimensions', '6', 'Position', [20 123 50 137]);
add_block('simulink/Ports & Subsystems/Out1', [p '/tau_ctrl'], ...
    'Port', '1', 'PortDimensions', '6', 'Position', [960 123 990 137]);
add_block('simulink/Ports & Subsystems/Out1', [p '/rpm_cmd'], ...
    'Port', '2', 'PortDimensions', '6', 'Position', [960 223 990 237]);
add_block('simulink/Ports & Subsystems/Out1', [p '/rpm'], ...
    'Port', '3', 'PortDimensions', '6', 'Position', [960 283 990 297]);

% 1. 5-axis minimum-norm allocation: thrust_cmd = B_inv * tau_cmd([1 2 3 4 6])
add_block('simulink/Signal Routing/Selector', [p '/Sel_5axes'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', 'simParams.alloc.axes', ...
    'Position', [95 111 140 149]);
add_block('simulink/Math Operations/Gain', [p '/Gain_Binv'], ...
    'Gain', 'simParams.alloc.B_inv', 'Multiplication', 'Matrix(K*u)', ...
    'Position', [185 110 250 150]);

% 2. Direction-dependent thrust coefficient k (elementwise vector Switch)
add_block('simulink/Sources/Constant', [p '/k_pos'], ...
    'Value', 'simParams.alloc.k_pos_vec', 'Position', [230 205 320 230]);
add_block('simulink/Sources/Constant', [p '/k_neg'], ...
    'Value', 'simParams.alloc.k_neg_vec', 'Position', [230 275 320 300]);
add_block('simulink/Signal Routing/Switch', [p '/Select_k'], ...
    'Criteria', 'u2 >= Threshold', 'Threshold', '0', ...
    'Position', [365 220 400 280]);

% 3. Signed quadratic inversion: rpm_cmd = 60 * sign(f) .* sqrt(abs(f) ./ k)
add_block('simulink/Math Operations/Sign', [p '/Sign_f'], ...
    'Position', [320 45 350 75]);
add_block('simulink/Math Operations/Abs', [p '/Abs_f'], ...
    'Position', [320 115 350 145]);
add_block('simulink/Math Operations/Product', [p '/Div_f_k'], ...
    'Inputs', '*/', 'Multiplication', 'Element-wise(.*)', ...
    'Position', [445 120 475 160]);
add_block('simulink/Math Operations/Sqrt', [p '/Sqrt_fk'], ...
    'Position', [510 125 540 155]);
add_block('simulink/Math Operations/Product', [p '/Signed_n'], ...
    'Inputs', '**', 'Multiplication', 'Element-wise(.*)', ...
    'Position', [575 100 605 145]);
add_block('simulink/Math Operations/Gain', [p '/To_RPM'], ...
    'Gain', '60', 'Position', [635 107 675 138]);

% 4. RPM saturation & forward quadratic thrust: tau = B * (k .* n .* abs(n))
add_block('simulink/Discontinuities/Saturation', [p '/Sat_RPM'], ...
    'UpperLimit', 'simParams.alloc.rpm_max', 'LowerLimit', 'simParams.alloc.rpm_min', ...
    'Position', [710 107 740 138]);
add_block('simulink/Math Operations/Gain', [p '/To_RPS'], ...
    'Gain', '1/60', 'Position', [775 107 815 138]);
add_block('simulink/Math Operations/Abs', [p '/Abs_n'], ...
    'Position', [780 160 810 190]);
add_block('simulink/Math Operations/Product', [p '/Thrust_Applied'], ...
    'Inputs', '***', 'Multiplication', 'Element-wise(.*)', ...
    'Position', [845 100 875 160]);
add_block('simulink/Math Operations/Gain', [p '/Gain_B'], ...
    'Gain', 'simParams.alloc.B', 'Multiplication', 'Matrix(K*u)', ...
    'Position', [895 110 940 150]);

% Wiring
add_line(p, 'tau_cmd/1',    'Sel_5axes/1');
add_line(p, 'Sel_5axes/1',  'Gain_Binv/1');

add_line(p, 'k_pos/1',      'Select_k/1', 'autorouting', 'on');
add_line(p, 'Gain_Binv/1',  'Select_k/2', 'autorouting', 'on');
add_line(p, 'k_neg/1',      'Select_k/3', 'autorouting', 'on');

add_line(p, 'Gain_Binv/1',  'Sign_f/1',   'autorouting', 'on');
add_line(p, 'Gain_Binv/1',  'Abs_f/1',    'autorouting', 'on');
add_line(p, 'Abs_f/1',      'Div_f_k/1',  'autorouting', 'on');
add_line(p, 'Select_k/1',   'Div_f_k/2',  'autorouting', 'on');
add_line(p, 'Div_f_k/1',    'Sqrt_fk/1',  'autorouting', 'on');
add_line(p, 'Sign_f/1',     'Signed_n/1', 'autorouting', 'on');
add_line(p, 'Sqrt_fk/1',    'Signed_n/2', 'autorouting', 'on');
add_line(p, 'Signed_n/1',   'To_RPM/1',   'autorouting', 'on');

add_line(p, 'To_RPM/1',     'Sat_RPM/1',  'autorouting', 'on');
add_line(p, 'To_RPM/1',     'rpm_cmd/1',  'autorouting', 'on');
add_line(p, 'Sat_RPM/1',    'rpm/1',      'autorouting', 'on');
add_line(p, 'Sat_RPM/1',    'To_RPS/1',   'autorouting', 'on');
add_line(p, 'To_RPS/1',     'Abs_n/1',    'autorouting', 'on');
add_line(p, 'Select_k/1',   'Thrust_Applied/1', 'autorouting', 'on');
add_line(p, 'To_RPS/1',     'Thrust_Applied/2', 'autorouting', 'on');
add_line(p, 'Abs_n/1',      'Thrust_Applied/3', 'autorouting', 'on');
add_line(p, 'Thrust_Applied/1', 'Gain_B/1');
add_line(p, 'Gain_B/1',     'tau_ctrl/1');
end
