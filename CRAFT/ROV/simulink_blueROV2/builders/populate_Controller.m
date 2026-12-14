function populate_Controller(subPath, targetL2)
% populate_Controller  Populate the Level-1 Controller subsystem (or a single
% Level-2 sub-module when targetL2 is provided) using pure Simulink library blocks.
%
% Theoretical Level-2 Classification:
%   1. Depth_Gradient_Controller : Outer-loop depth PI + gradient descent w_d -> tau3
%   2. Heading_PID_Controller    : Shortest-angle heading PID -> tau6
%   3. Thrust_Allocation         : 5-axis minimum-norm B_inv + T200 signedSqrt/sat -> tau_ctrl, rpm
%
% Usage:
%   populate_Controller(subPath)
%   populate_Controller(subPath, 'Depth_Gradient_Controller')
%   populate_Controller(subPath, 'Heading_PID_Controller')
%   populate_Controller(subPath, 'Thrust_Allocation')

if nargin >= 2 && ~isempty(targetL2)
    switch targetL2
        case 'Depth_Gradient_Controller', buildDepthGradientCtrl(subPath);
        case 'Heading_PID_Controller',    buildHeadingPIDCtrl(subPath);
        case 'Thrust_Allocation',         buildThrustAllocation(subPath);
        otherwise
            error('populate_Controller:UnknownL2', 'Unknown Level-2 module: %s', targetL2);
    end
    return;
end

slx_clearSubsystem(subPath);

% ------------------------------------------------------------------------------
% TOP-LEVEL PORTS OF CONTROLLER (Ts = 0.05 s)
% ------------------------------------------------------------------------------
inNames = {'z_d','zdot_d','psi_d','r_d','nu','eta','nu_c'};
inDims  = {'1',  '1',     '1',    '1',  '6', '6',  '6'};
for i = 1:numel(inNames)
    y = 35 + (i - 1) * 50;
    add_block('simulink/Ports & Subsystems/In1', [subPath '/' inNames{i}], ...
        'Port', num2str(i), 'PortDimensions', inDims{i}, 'SampleTime', '-1', ...
        'Position', [25 y 55 y+14]);
end

% Sample continuous feedback signals cleanly at controller rate Ts = 0.05 s
add_block('simulink/Discrete/Zero-Order Hold', [subPath '/ZOH_nu'], ...
    'SampleTime', 'simParams.ctrl.Ts', 'Position', [95 228 130 258]);
add_block('simulink/Discrete/Zero-Order Hold', [subPath '/ZOH_eta'], ...
    'SampleTime', 'simParams.ctrl.Ts', 'Position', [95 278 130 308]);
add_block('simulink/Discrete/Zero-Order Hold', [subPath '/ZOH_nu_c'], ...
    'SampleTime', 'simParams.ctrl.Ts', 'Position', [95 328 130 358]);

outNames = {'tau_ctrl','tau_cmd','rpm_cmd','rpm'};
for j = 1:numel(outNames)
    y = 75 + (j - 1) * 70;
    add_block('simulink/Ports & Subsystems/Out1', [subPath '/' outNames{j}], ...
        'Port', num2str(j), 'PortDimensions', '6', ...
        'Position', [825 y 855 y+14]);
end

% ------------------------------------------------------------------------------
% LEVEL-2 SUBSYSTEMS
% ------------------------------------------------------------------------------
depthCtrlPath = [subPath '/Depth_Gradient_Controller'];
add_block('simulink/Ports & Subsystems/Subsystem', depthCtrlPath, ...
    'Position', [200 30 410 190], 'BackgroundColor', 'green');
buildDepthGradientCtrl(depthCtrlPath);

headCtrlPath = [subPath '/Heading_PID_Controller'];
add_block('simulink/Ports & Subsystems/Subsystem', headCtrlPath, ...
    'Position', [200 225 410 365], 'BackgroundColor', 'green');
buildHeadingPIDCtrl(headCtrlPath);

% Assemble 6x1 tau_cmd = [tau1; 0; tau3; 0; 0; tau6]
add_block('simulink/Sources/Constant', [subPath '/Const_tau1'], ...
    'Value', 'simParams.ctrl.tau1', 'Position', [445 55 510 80]);
add_block('simulink/Sources/Constant', [subPath '/Const_Zero'], ...
    'Value', '0', 'Position', [460 115 510 140]);
add_block('simulink/Signal Routing/Mux', [subPath '/Mux_tau_cmd'], ...
    'Inputs', '6', 'Position', [545 80 550 260]);

allocPath = [subPath '/Thrust_Allocation'];
add_block('simulink/Ports & Subsystems/Subsystem', allocPath, ...
    'Position', [600 95 775 265], 'BackgroundColor', 'orange');
buildThrustAllocation(allocPath);

% Wiring
add_line(subPath, 'nu/1',   'ZOH_nu/1');
add_line(subPath, 'eta/1',  'ZOH_eta/1');
add_line(subPath, 'nu_c/1', 'ZOH_nu_c/1');

% Depth_Gradient_Controller inputs: z_d, zdot_d, nu, eta, nu_c
add_line(subPath, 'z_d/1',      'Depth_Gradient_Controller/1', 'autorouting', 'on');
add_line(subPath, 'zdot_d/1',   'Depth_Gradient_Controller/2', 'autorouting', 'on');
add_line(subPath, 'ZOH_nu/1',   'Depth_Gradient_Controller/3', 'autorouting', 'on');
add_line(subPath, 'ZOH_eta/1',  'Depth_Gradient_Controller/4', 'autorouting', 'on');
add_line(subPath, 'ZOH_nu_c/1', 'Depth_Gradient_Controller/5', 'autorouting', 'on');

% Heading_PID_Controller inputs: psi_d, r_d, nu, eta
add_line(subPath, 'psi_d/1',    'Heading_PID_Controller/1', 'autorouting', 'on');
add_line(subPath, 'r_d/1',      'Heading_PID_Controller/2', 'autorouting', 'on');
add_line(subPath, 'ZOH_nu/1',   'Heading_PID_Controller/3', 'autorouting', 'on');
add_line(subPath, 'ZOH_eta/1',  'Heading_PID_Controller/4', 'autorouting', 'on');

% tau_cmd assembly -> Thrust_Allocation
add_line(subPath, 'Const_tau1/1',                'Mux_tau_cmd/1', 'autorouting', 'on');
add_line(subPath, 'Const_Zero/1',                'Mux_tau_cmd/2', 'autorouting', 'on');
add_line(subPath, 'Depth_Gradient_Controller/1', 'Mux_tau_cmd/3', 'autorouting', 'on');
add_line(subPath, 'Const_Zero/1',                'Mux_tau_cmd/4', 'autorouting', 'on');
add_line(subPath, 'Const_Zero/1',                'Mux_tau_cmd/5', 'autorouting', 'on');
add_line(subPath, 'Heading_PID_Controller/1',    'Mux_tau_cmd/6', 'autorouting', 'on');

add_line(subPath, 'Mux_tau_cmd/1',       'Thrust_Allocation/1', 'autorouting', 'on');
add_line(subPath, 'Mux_tau_cmd/1',       'tau_cmd/1',           'autorouting', 'on');
add_line(subPath, 'Thrust_Allocation/1', 'tau_ctrl/1',          'autorouting', 'on');
add_line(subPath, 'Thrust_Allocation/2', 'rpm_cmd/1',           'autorouting', 'on');
add_line(subPath, 'Thrust_Allocation/3', 'rpm/1',               'autorouting', 'on');

slx_addAnnotation(subPath, ...
    sprintf(['【1级模块】控制系统 (Controller, Ts = 0.05 s)\n' ...
             '  L2-1 Depth_Gradient_Controller : 梯度下降深度控制器 (输出 τ_3)\n' ...
             '  L2-2 Heading_PID_Controller    : 航向 PID 控制器 (输出 τ_6)\n' ...
             '  L2-3 Thrust_Allocation         : 5轴最小范数推力分配 + T200 二次特性 (输出 τ_ctrl, rpm)\n' ...
             '  指令拼装: τ_cmd = [τ_1; 0; τ_3; 0; 0; τ_6], 其中恒定前推力 τ_1 = 0.9 N']), ...
    [25 -95], 'green');
end

% ==============================================================================
% LEVEL-2 (1/3): Depth_Gradient_Controller (Native Discrete-Time Integrators)
% ==============================================================================
function buildDepthGradientCtrl(p)
slx_clearSubsystem(p);

inSpecs = {'z_d','1'; 'zdot_d','1'; 'nu','6'; 'eta','6'; 'nu_c','6'};
for i = 1:size(inSpecs, 1)
    y = 30 + (i - 1) * 75;
    add_block('simulink/Ports & Subsystems/In1', [p '/' inSpecs{i,1}], ...
        'Port', num2str(i), 'PortDimensions', inSpecs{i,2}, ...
        'Position', [20 y 50 y+14]);
end
add_block('simulink/Ports & Subsystems/Out1', [p '/tau3'], ...
    'Port', '1', 'PortDimensions', '1', 'Position', [910 283 940 297]);

% Channel selectors
add_block('simulink/Signal Routing/Selector', [p '/Sel_uv'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '[1 2]', 'Position', [100 160 140 190]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_w'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '3', 'Position', [100 205 140 235]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_z'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '3', 'Position', [100 250 140 280]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_att'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '[4 5 6]', 'Position', [100 295 140 325]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_wc'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '3', 'Position', [100 340 140 370]);

% Rotation matrix 3rd row r3 = R(3,:) and R(3,3)
slx_addRzyx(p, 'Rzyx_Depth', [185 285 255 335]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_R3'], ...
    'NumberOfDimensions', '2', 'IndexMode', 'One-based', ...
    'IndexOptionArray', {'Index vector (dialog)', 'Select all'}, ...
    'IndexParamArray', {'3', '1'}, 'OutputSizeArray', {'1', '1'}, ...
    'Position', [285 290 335 330]);
add_block('simulink/Math Operations/Reshape', [p '/r3_vec'], ...
    'OutputDimensionality', '1-D array', 'Position', [360 295 400 325]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_R33'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '3', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '3', 'Position', [425 295 465 325]);

% Outer-loop PI virtual reference:
%   e_z = z - z_d,  z_int[k+1] = z_int[k] + h*e_z
%   alpha_z = zdot_d - Kp_z * (e_z + z_int / T_z)
add_block('simulink/Math Operations/Sum', [p '/Sum_ez'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [220 25 250 65]);
add_block('simulink/Discrete/Discrete-Time Integrator', [p '/Int_z_int'], ...
    'IntegratorMethod', 'Integration: Forward Euler', ...
    'InitialCondition', '0', 'SampleTime', 'simParams.ctrl.Ts', ...
    'Position', [300 75 340 115]);
add_block('simulink/Math Operations/Gain', [p '/Gain_invTz'], ...
    'Gain', '1 / simParams.ctrl.T_z', 'Position', [375 80 420 110]);
add_block('simulink/Math Operations/Sum', [p '/Sum_ez_int'], ...
    'IconShape', 'rectangular', 'Inputs', '++', 'Position', [455 35 485 75]);
add_block('simulink/Math Operations/Gain', [p '/Gain_Kpz'], ...
    'Gain', 'simParams.ctrl.Kp_z', 'Position', [510 40 555 70]);
add_block('simulink/Math Operations/Sum', [p '/Sum_alpha_z'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [590 75 620 115]);

% Gradient descent on J = 0.5*sigma^2:
%   sigma = R(3,:) · [u; v; w_d] - alpha_z,  gradJ = sigma * R(3,3)
%   w_d[k+1] = w_d[k] + h * k_grad * (-gradJ)
add_block('simulink/Discrete/Discrete-Time Integrator', [p '/Int_w_d'], ...
    'IntegratorMethod', 'Integration: Forward Euler', ...
    'Gainval', 'simParams.ctrl.k_grad', ...
    'InitialCondition', '0', 'SampleTime', 'simParams.ctrl.Ts', ...
    'Position', [455 180 495 220]);
add_block('simulink/Signal Routing/Mux', [p '/Mux_uvwd'], ...
    'Inputs', '2', 'Position', [535 160 540 215]);
add_block('simulink/Math Operations/Dot Product', [p '/Dot_zdot_pred'], ...
    'Position', [580 175 615 215]);
add_block('simulink/Math Operations/Sum', [p '/Sum_sigma'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [660 150 690 190]);
add_block('simulink/Math Operations/Product', [p '/Prod_gradJ'], ...
    'Inputs', '**', 'Position', [730 160 760 200]);
add_block('simulink/Math Operations/Unary Minus', [p '/Neg_gradJ'], ...
    'Position', [790 167 820 193]);

% Heave force: tau3 = netBuoyancy*R(3,3) + D33*(w_d - w_c) + Kp_w*(w_d - w)
add_block('simulink/Math Operations/Gain', [p '/Gain_netB'], ...
    'Gain', 'simParams.ctrl.netBuoyancy', 'Position', [645 340 705 370]);
add_block('simulink/Math Operations/Sum', [p '/Diff_wd_wc'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [645 280 675 315]);
add_block('simulink/Math Operations/Gain', [p '/Gain_D33'], ...
    'Gain', 'simParams.ctrl.D33', 'Position', [705 282 755 312]);
add_block('simulink/Math Operations/Sum', [p '/Diff_wd_w'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [645 225 675 260]);
add_block('simulink/Math Operations/Gain', [p '/Gain_Kpw'], ...
    'Gain', 'simParams.ctrl.Kp_w', 'Position', [705 227 755 257]);
add_block('simulink/Math Operations/Sum', [p '/Sum_tau3'], ...
    'IconShape', 'rectangular', 'Inputs', '+++', 'Position', [820 260 850 320]);

% Wiring
add_line(p, 'nu/1',   'Sel_uv/1',  'autorouting', 'on');
add_line(p, 'nu/1',   'Sel_w/1',   'autorouting', 'on');
add_line(p, 'eta/1',  'Sel_z/1',   'autorouting', 'on');
add_line(p, 'eta/1',  'Sel_att/1', 'autorouting', 'on');
add_line(p, 'nu_c/1', 'Sel_wc/1',  'autorouting', 'on');

add_line(p, 'Sel_att/1',    'Rzyx_Depth/1');
add_line(p, 'Rzyx_Depth/1', 'Sel_R3/1');
add_line(p, 'Sel_R3/1',     'r3_vec/1');
add_line(p, 'r3_vec/1',     'Sel_R33/1');

add_line(p, 'Sel_z/1',      'Sum_ez/1',      'autorouting', 'on');
add_line(p, 'z_d/1',        'Sum_ez/2',      'autorouting', 'on');
add_line(p, 'Sum_ez/1',     'Int_z_int/1',   'autorouting', 'on');
add_line(p, 'Int_z_int/1',  'Gain_invTz/1');
add_line(p, 'Sum_ez/1',     'Sum_ez_int/1',  'autorouting', 'on');
add_line(p, 'Gain_invTz/1', 'Sum_ez_int/2',  'autorouting', 'on');
add_line(p, 'Sum_ez_int/1', 'Gain_Kpz/1');
add_line(p, 'zdot_d/1',     'Sum_alpha_z/1', 'autorouting', 'on');
add_line(p, 'Gain_Kpz/1',   'Sum_alpha_z/2', 'autorouting', 'on');

add_line(p, 'Sel_uv/1',        'Mux_uvwd/1',      'autorouting', 'on');
add_line(p, 'Int_w_d/1',       'Mux_uvwd/2',      'autorouting', 'on');
add_line(p, 'r3_vec/1',        'Dot_zdot_pred/1', 'autorouting', 'on');
add_line(p, 'Mux_uvwd/1',      'Dot_zdot_pred/2', 'autorouting', 'on');
add_line(p, 'Dot_zdot_pred/1', 'Sum_sigma/1',     'autorouting', 'on');
add_line(p, 'Sum_alpha_z/1',   'Sum_sigma/2',     'autorouting', 'on');
add_line(p, 'Sum_sigma/1',     'Prod_gradJ/1',    'autorouting', 'on');
add_line(p, 'Sel_R33/1',       'Prod_gradJ/2',    'autorouting', 'on');
add_line(p, 'Prod_gradJ/1',    'Neg_gradJ/1',     'autorouting', 'on');
add_line(p, 'Neg_gradJ/1',     'Int_w_d/1',       'autorouting', 'on');

add_line(p, 'Sel_R33/1',    'Gain_netB/1',  'autorouting', 'on');
add_line(p, 'Int_w_d/1',    'Diff_wd_wc/1', 'autorouting', 'on');
add_line(p, 'Sel_wc/1',     'Diff_wd_wc/2', 'autorouting', 'on');
add_line(p, 'Diff_wd_wc/1', 'Gain_D33/1');
add_line(p, 'Int_w_d/1',    'Diff_wd_w/1',  'autorouting', 'on');
add_line(p, 'Sel_w/1',      'Diff_wd_w/2',  'autorouting', 'on');
add_line(p, 'Diff_wd_w/1',  'Gain_Kpw/1');
add_line(p, 'Gain_netB/1',  'Sum_tau3/1',   'autorouting', 'on');
add_line(p, 'Gain_D33/1',   'Sum_tau3/2',   'autorouting', 'on');
add_line(p, 'Gain_Kpw/1',   'Sum_tau3/3',   'autorouting', 'on');
add_line(p, 'Sum_tau3/1',   'tau3/1');

slx_addAnnotation(p, ...
    sprintf(['【2级子模块】梯度下降深度控制器 (Depth_Gradient_Controller)\n' ...
             '公式:\n' ...
             '  e_z = z - z_d,  α_z = zdot_d - K_{p,z}·(e_z + z_int / T_z),  z_int[k+1] = z_int[k] + h·e_z\n' ...
             '  σ = R(3,:) · [u; v; w_d] - α_z,  ∇J = σ · R(3,3),  w_d[k+1] = w_d[k] - h · k_grad · ∇J\n' ...
             '  τ_3 = (B - W)·R(3,3) + D₃₃·(w_d - w_c) + K_{p,w}·(w_d - w)']), ...
    [20 -100], 'white');
end

% ==============================================================================
% LEVEL-2 (2/3): Heading_PID_Controller (Native Discrete-Time Integrator)
% ==============================================================================
function buildHeadingPIDCtrl(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1', [p '/psi_d'], ...
    'Port', '1', 'PortDimensions', '1', 'Position', [20 53 50 67]);
add_block('simulink/Ports & Subsystems/In1', [p '/r_d'], ...
    'Port', '2', 'PortDimensions', '1', 'Position', [20 133 50 147]);
add_block('simulink/Ports & Subsystems/In1', [p '/nu'], ...
    'Port', '3', 'PortDimensions', '6', 'Position', [20 183 50 197]);
add_block('simulink/Ports & Subsystems/In1', [p '/eta'], ...
    'Port', '4', 'PortDimensions', '6', 'Position', [20 233 50 247]);
add_block('simulink/Ports & Subsystems/Out1', [p '/tau6'], ...
    'Port', '1', 'PortDimensions', '1', 'Position', [620 123 650 137]);

add_block('simulink/Signal Routing/Selector', [p '/Sel_r'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '6', 'Position', [95 175 135 205]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_psi'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '6', 'Position', [95 225 135 255]);

% e_psi = ssa(psi - psi_d)
add_block('simulink/Math Operations/Sum', [p '/Diff_psi'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [185 45 215 85]);
slx_addSSA(p, 'SSA_Head', [250 45 315 85]);

% Integral state: psi_int[k+1] = psi_int[k] + h * e_psi
add_block('simulink/Discrete/Discrete-Time Integrator', [p '/Int_psi_int'], ...
    'IntegratorMethod', 'Integration: Forward Euler', ...
    'InitialCondition', '0', 'SampleTime', 'simParams.ctrl.Ts', ...
    'Position', [355 210 395 250]);

% Rate error: r - r_d
add_block('simulink/Math Operations/Sum', [p '/Diff_r'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [265 135 295 175]);

% PID Gains & Summation: tau6 = -Kp*e_psi - Kd*(r - r_d) - Ki*psi_int
add_block('simulink/Math Operations/Gain', [p '/Gain_Kp_psi'], ...
    'Gain', 'simParams.ctrl.Kp_psi', 'Position', [425 50 485 80]);
add_block('simulink/Math Operations/Gain', [p '/Gain_Kd_psi'], ...
    'Gain', 'simParams.ctrl.Kd_psi', 'Position', [425 140 485 170]);
add_block('simulink/Math Operations/Gain', [p '/Gain_Ki_psi'], ...
    'Gain', 'simParams.ctrl.Ki_psi', 'Position', [425 215 485 245]);
add_block('simulink/Math Operations/Sum', [p '/Sum_tau6'], ...
    'IconShape', 'rectangular', 'Inputs', '---', 'Position', [540 100 570 160]);

% Wiring
add_line(p, 'nu/1',           'Sel_r/1');
add_line(p, 'eta/1',          'Sel_psi/1');
add_line(p, 'Sel_psi/1',      'Diff_psi/1',    'autorouting', 'on');
add_line(p, 'psi_d/1',        'Diff_psi/2',    'autorouting', 'on');
add_line(p, 'Diff_psi/1',     'SSA_Head/1');
add_line(p, 'SSA_Head/1',     'Gain_Kp_psi/1', 'autorouting', 'on');
add_line(p, 'SSA_Head/1',     'Int_psi_int/1', 'autorouting', 'on');
add_line(p, 'Int_psi_int/1',  'Gain_Ki_psi/1');
add_line(p, 'Sel_r/1',        'Diff_r/1',      'autorouting', 'on');
add_line(p, 'r_d/1',          'Diff_r/2',      'autorouting', 'on');
add_line(p, 'Diff_r/1',       'Gain_Kd_psi/1');
add_line(p, 'Gain_Kp_psi/1',  'Sum_tau6/1',    'autorouting', 'on');
add_line(p, 'Gain_Kd_psi/1',  'Sum_tau6/2',    'autorouting', 'on');
add_line(p, 'Gain_Ki_psi/1',  'Sum_tau6/3',    'autorouting', 'on');
add_line(p, 'Sum_tau6/1',     'tau6/1');

slx_addAnnotation(p, ...
    sprintf(['【2级子模块】航向 PID 控制器 (Heading_PID_Controller)\n' ...
             '公式:\n' ...
             '  e_ψ = ssa(ψ - ψ_d),  ψ_int[k+1] = ψ_int[k] + h · e_ψ\n' ...
             '  τ_6 = -K_{p,ψ}·e_ψ - K_{d,ψ}·(r - r_d) - K_{i,ψ}·ψ_int']), ...
    [20 -85], 'white');
end

% ==============================================================================
% LEVEL-2 (3/3): Thrust_Allocation (Matrix B_inv/B + Native signedSqrt)
% ==============================================================================
function buildThrustAllocation(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1', [p '/tau_cmd'], ...
    'Port', '1', 'PortDimensions', '6', 'Position', [20 83 50 97]);
add_block('simulink/Ports & Subsystems/Out1', [p '/tau_ctrl'], ...
    'Port', '1', 'PortDimensions', '6', 'Position', [845 83 875 97]);
add_block('simulink/Ports & Subsystems/Out1', [p '/rpm_cmd'], ...
    'Port', '2', 'PortDimensions', '6', 'Position', [845 173 875 187]);
add_block('simulink/Ports & Subsystems/Out1', [p '/rpm'], ...
    'Port', '3', 'PortDimensions', '6', 'Position', [845 233 875 247]);

% 1. 5-axis minimum-norm allocation: f_cmd = B_inv * tau_cmd([1 2 3 4 6])
add_block('simulink/Signal Routing/Selector', [p '/Sel_5axes'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', 'simParams.alloc.axes', ...
    'Position', [90 71 135 109]);
add_block('simulink/Math Operations/Gain', [p '/Gain_Binv'], ...
    'Gain', 'simParams.alloc.B_inv', 'Multiplication', 'Matrix(K*u)', ...
    'Position', [180 70 245 110]);

% 2. Direction-dependent thrust coefficient k (k_pos if f >= 0 else k_neg)
add_block('simulink/Sources/Constant', [p '/k_pos'], ...
    'Value', 'simParams.alloc.k_pos_vec', 'Position', [195 155 285 180]);
add_block('simulink/Sources/Constant', [p '/k_neg'], ...
    'Value', 'simParams.alloc.k_neg_vec', 'Position', [195 225 285 250]);
add_block('simulink/Signal Routing/Switch', [p '/Select_k'], ...
    'Criteria', 'u2 >= Threshold', 'Threshold', '0', ...
    'Position', [330 170 365 230]);

% 3. Native signedSqrt: rpm_cmd = 60 * signedSqrt(f_cmd ./ k)
add_block('simulink/Math Operations/Product', [p '/Div_f_k'], ...
    'Inputs', '*/', 'Multiplication', 'Element-wise(.*)', ...
    'Position', [410 75 440 115]);
add_block('simulink/Math Operations/Sqrt', [p '/SignedSqrt_n'], ...
    'Operator', 'signedSqrt', ...
    'Position', [475 80 515 110]);
add_block('simulink/Math Operations/Gain', [p '/To_RPM'], ...
    'Gain', '60', 'Position', [545 80 585 110]);

% 4. RPM saturation & forward quadratic thrust: tau_ctrl = B * (k .* n .* |n|)
add_block('simulink/Discontinuities/Saturation', [p '/Sat_RPM'], ...
    'UpperLimit', 'simParams.alloc.rpm_max', 'LowerLimit', 'simParams.alloc.rpm_min', ...
    'Position', [620 80 650 110]);
add_block('simulink/Math Operations/Gain', [p '/To_RPS'], ...
    'Gain', '1/60', 'Position', [680 80 715 110]);
add_block('simulink/Math Operations/Abs', [p '/Abs_n'], ...
    'Position', [680 130 710 160]);
add_block('simulink/Math Operations/Product', [p '/Thrust_Applied'], ...
    'Inputs', '***', 'Multiplication', 'Element-wise(.*)', ...
    'Position', [740 70 770 130]);
add_block('simulink/Math Operations/Gain', [p '/Gain_B'], ...
    'Gain', 'simParams.alloc.B', 'Multiplication', 'Matrix(K*u)', ...
    'Position', [790 75 830 115]);

% Wiring
add_line(p, 'tau_cmd/1',        'Sel_5axes/1');
add_line(p, 'Sel_5axes/1',      'Gain_Binv/1');
add_line(p, 'k_pos/1',          'Select_k/1',       'autorouting', 'on');
add_line(p, 'Gain_Binv/1',      'Select_k/2',       'autorouting', 'on');
add_line(p, 'k_neg/1',          'Select_k/3',       'autorouting', 'on');
add_line(p, 'Gain_Binv/1',      'Div_f_k/1',        'autorouting', 'on');
add_line(p, 'Select_k/1',       'Div_f_k/2',        'autorouting', 'on');
add_line(p, 'Div_f_k/1',        'SignedSqrt_n/1');
add_line(p, 'SignedSqrt_n/1',   'To_RPM/1');
add_line(p, 'To_RPM/1',         'Sat_RPM/1',        'autorouting', 'on');
add_line(p, 'To_RPM/1',         'rpm_cmd/1',        'autorouting', 'on');
add_line(p, 'Sat_RPM/1',        'rpm/1',            'autorouting', 'on');
add_line(p, 'Sat_RPM/1',        'To_RPS/1');
add_line(p, 'To_RPS/1',         'Abs_n/1',          'autorouting', 'on');
add_line(p, 'Select_k/1',       'Thrust_Applied/1', 'autorouting', 'on');
add_line(p, 'To_RPS/1',         'Thrust_Applied/2', 'autorouting', 'on');
add_line(p, 'Abs_n/1',          'Thrust_Applied/3', 'autorouting', 'on');
add_line(p, 'Thrust_Applied/1', 'Gain_B/1');
add_line(p, 'Gain_B/1',         'tau_ctrl/1');

slx_addAnnotation(p, ...
    sprintf(['【2级子模块】推力分配与 T200 推进器特性 (Thrust_Allocation)\n' ...
             '公式 (6台 T200 推进器, 5独立轴 [1 2 3 4 6]):\n' ...
             '  f_cmd   = B_c⁺ · τ_cmd([1 2 3 4 6]),  B_c⁺ = B_c^T (B_c B_c^T)⁻¹\n' ...
             '  rpm_cmd = 60 · sign(f_cmd) · √(|f_cmd| / k),   rpm = sat(rpm_cmd, [rpm_min, rpm_max])\n' ...
             '  τ_ctrl  = B · (k ⊙ n ⊙ |n|),   n = rpm / 60']), ...
    [20 -105], 'white');
end
