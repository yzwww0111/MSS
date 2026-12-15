function populate_Controller(subPath, targetL2)
% populate_Controller  Populate the Level-1 Controller subsystem with deep,
% clean hierarchical modularization (L1 -> L2 -> L3 -> L4 -> L5):
%
%   L2-1 Depth_Gradient_Controller
%         ├── L3-1 Depth_OuterLoop_PI       (外环深度 PI 虚拟参考速度 α_z)
%         ├── L3-2 Heave_Gradient_Descent   (含 L4 Rzyx_Row3 -> L5 Rzyx + 梯度下降 w_d)
%         └── L3-3 Heave_Force_Synthesis    (1×3 矩阵增益合成 τ_3)
%   L2-2 Heading_PID_Controller
%         ├── L3-1 Heading_Error_Calc       (含 L4 SSA_Head 计算 e_ψ, e_r)
%         └── L3-2 PID_Wrench_Law           (1×3 矩阵增益合成 τ_6)
%   L2-3 Thrust_Allocation
%         ├── L3-1 PseudoInverse_Allocator  (5 轴伪逆 B_c⁺ + 方向系数 k)
%         ├── L3-2 T200_Inverse_And_Sat     (signedSqrt 反解 + RPM 限幅)
%         └── L3-3 T200_Forward_Wrench      (B·(k⊙n⊙|n|) 正算真实推力)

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

inNames = {'z_d','zdot_d','psi_d','r_d','nu','eta','nu_c'};
inDims  = {'1',  '1',     '1',    '1',  '6', '6',  '6'};
for i = 1:numel(inNames)
    y = 35 + (i - 1) * 50;
    add_block('simulink/Ports & Subsystems/In1', [subPath '/' inNames{i}], ...
        'Port', num2str(i), 'PortDimensions', inDims{i}, 'SampleTime', '-1', 'Position', [25 y 55 y+14]);
end

add_block('simulink/Discrete/Zero-Order Hold', [subPath '/ZOH_nu'],   'SampleTime', 'simParams.ctrl.Ts', 'Position', [95 228 130 258]);
add_block('simulink/Discrete/Zero-Order Hold', [subPath '/ZOH_eta'],  'SampleTime', 'simParams.ctrl.Ts', 'Position', [95 278 130 308]);
add_block('simulink/Discrete/Zero-Order Hold', [subPath '/ZOH_nu_c'], 'SampleTime', 'simParams.ctrl.Ts', 'Position', [95 328 130 358]);

outNames = {'tau_ctrl','tau_cmd','rpm_cmd','rpm'};
for j = 1:numel(outNames)
    y = 75 + (j - 1) * 70;
    add_block('simulink/Ports & Subsystems/Out1', [subPath '/' outNames{j}], ...
        'Port', num2str(j), 'PortDimensions', '6', 'Position', [825 y 855 y+14]);
end

depthCtrlPath = [subPath '/Depth_Gradient_Controller'];
add_block('simulink/Ports & Subsystems/Subsystem', depthCtrlPath, ...
    'Position', [200 30 410 190], 'BackgroundColor', 'green');
buildDepthGradientCtrl(depthCtrlPath);

headCtrlPath = [subPath '/Heading_PID_Controller'];
add_block('simulink/Ports & Subsystems/Subsystem', headCtrlPath, ...
    'Position', [200 225 410 365], 'BackgroundColor', 'green');
buildHeadingPIDCtrl(headCtrlPath);

add_block('simulink/Sources/Constant', [subPath '/Const_tau1'], 'Value', 'simParams.ctrl.tau1', 'Position', [445 55 510 80]);
add_block('simulink/Sources/Constant', [subPath '/Const_Zero'], 'Value', '0', 'Position', [460 115 510 140]);
add_block('simulink/Signal Routing/Mux', [subPath '/Mux_tau_cmd'], 'Inputs', '6', 'Position', [545 80 550 260]);

allocPath = [subPath '/Thrust_Allocation'];
add_block('simulink/Ports & Subsystems/Subsystem', allocPath, ...
    'Position', [600 95 775 265], 'BackgroundColor', 'orange');
buildThrustAllocation(allocPath);

add_line(subPath, 'nu/1',   'ZOH_nu/1');
add_line(subPath, 'eta/1',  'ZOH_eta/1');
add_line(subPath, 'nu_c/1', 'ZOH_nu_c/1');

add_line(subPath, 'z_d/1',      'Depth_Gradient_Controller/1', 'autorouting', 'on');
add_line(subPath, 'zdot_d/1',   'Depth_Gradient_Controller/2', 'autorouting', 'on');
add_line(subPath, 'ZOH_nu/1',   'Depth_Gradient_Controller/3', 'autorouting', 'on');
add_line(subPath, 'ZOH_eta/1',  'Depth_Gradient_Controller/4', 'autorouting', 'on');
add_line(subPath, 'ZOH_nu_c/1', 'Depth_Gradient_Controller/5', 'autorouting', 'on');

add_line(subPath, 'psi_d/1',    'Heading_PID_Controller/1', 'autorouting', 'on');
add_line(subPath, 'r_d/1',      'Heading_PID_Controller/2', 'autorouting', 'on');
add_line(subPath, 'ZOH_nu/1',   'Heading_PID_Controller/3', 'autorouting', 'on');
add_line(subPath, 'ZOH_eta/1',  'Heading_PID_Controller/4', 'autorouting', 'on');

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
             '  L2-1 Depth_Gradient_Controller : 深度外环 PI + 垂荡梯度下降 + 矩阵增益力合成\n' ...
             '  L2-2 Heading_PID_Controller    : 航向误差计算 + 矩阵增益 PID 力矩合成\n' ...
             '  L2-3 Thrust_Allocation         : 5 轴伪逆分配 + T200 反解限幅 + 正算真实推力']), ...
    [25 -95], 'green');
end

% ==============================================================================
% LEVEL-2 (1/3): Depth_Gradient_Controller -> 3 clean Level-3 sub-modules
% ==============================================================================
function buildDepthGradientCtrl(p)
slx_clearSubsystem(p);

inSpecs = {'z_d','1'; 'zdot_d','1'; 'nu','6'; 'eta','6'; 'nu_c','6'};
for i = 1:size(inSpecs, 1)
    y = 35 + (i - 1) * 55;
    add_block('simulink/Ports & Subsystems/In1', [p '/' inSpecs{i,1}], ...
        'Port', num2str(i), 'PortDimensions', inSpecs{i,2}, 'Position', [20 y 50 y+14]);
end
add_block('simulink/Ports & Subsystems/Out1', [p '/tau3'], ...
    'Port', '1', 'PortDimensions', '1', 'Position', [775 153 805 167]);

% L3-1: Depth_OuterLoop_PI ([z_d, zdot_d, eta] -> alpha_z)
piPath = [p '/Depth_OuterLoop_PI'];
add_block('simulink/Ports & Subsystems/Subsystem', piPath, ...
    'Position', [130 30 305 130], 'BackgroundColor', 'green');
buildL3DepthOuterPI(piPath);

% L3-2: Heave_Gradient_Descent ([alpha_z, nu, eta] -> [w_d, R33])
gdPath = [p '/Heave_Gradient_Descent'];
add_block('simulink/Ports & Subsystems/Subsystem', gdPath, ...
    'Position', [355 85 535 200], 'BackgroundColor', 'green');
buildL3HeaveGradDescent(gdPath);

% L3-3: Heave_Force_Synthesis ([w_d, R33, nu, nu_c] -> tau3)
fsPath = [p '/Heave_Force_Synthesis'];
add_block('simulink/Ports & Subsystems/Subsystem', fsPath, ...
    'Position', [585 110 735 245], 'BackgroundColor', 'green');
buildL3HeaveForceSynth(fsPath);

add_line(p, 'z_d/1',    'Depth_OuterLoop_PI/1', 'autorouting', 'on');
add_line(p, 'zdot_d/1', 'Depth_OuterLoop_PI/2', 'autorouting', 'on');
add_line(p, 'eta/1',    'Depth_OuterLoop_PI/3', 'autorouting', 'on');

add_line(p, 'Depth_OuterLoop_PI/1', 'Heave_Gradient_Descent/1', 'autorouting', 'on');
add_line(p, 'nu/1',                 'Heave_Gradient_Descent/2', 'autorouting', 'on');
add_line(p, 'eta/1',                'Heave_Gradient_Descent/3', 'autorouting', 'on');

add_line(p, 'Heave_Gradient_Descent/1', 'Heave_Force_Synthesis/1', 'autorouting', 'on'); % w_d
add_line(p, 'Heave_Gradient_Descent/2', 'Heave_Force_Synthesis/2', 'autorouting', 'on'); % R33
add_line(p, 'nu/1',                     'Heave_Force_Synthesis/3', 'autorouting', 'on');
add_line(p, 'nu_c/1',                   'Heave_Force_Synthesis/4', 'autorouting', 'on');
add_line(p, 'Heave_Force_Synthesis/1',  'tau3/1');

slx_addAnnotation(p, ...
    sprintf(['【2级子模块】梯度下降深度控制器 (Depth_Gradient_Controller) — 3 个 3 级子模块\n' ...
             '  L3-1 Depth_OuterLoop_PI     : α_z = zdot_d - K_{p,z}(e_z + z_int / T_z)\n' ...
             '  L3-2 Heave_Gradient_Descent : σ = R(3,:)·[u;v;w_d] - α_z,  w_d[k+1] = w_d - h·k_grad·σ·R₃₃\n' ...
             '  L3-3 Heave_Force_Synthesis  : τ_3 = K_tau3 · [R₃₃; w_d - w_c; w_d - w]']), ...
    [20 -95], 'white');
end

% --- L3-1: Depth_OuterLoop_PI ---
function buildL3DepthOuterPI(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/z_d'],     'Port', '1', 'PortDimensions', '1', 'Position', [20 43 50 57]);
add_block('simulink/Ports & Subsystems/In1',  [p '/zdot_d'],  'Port', '2', 'PortDimensions', '1', 'Position', [20 143 50 157]);
add_block('simulink/Ports & Subsystems/In1',  [p '/eta'],     'Port', '3', 'PortDimensions', '6', 'Position', [20 93 50 107]);
add_block('simulink/Ports & Subsystems/Out1', [p '/alpha_z'], 'Port', '1', 'PortDimensions', '1', 'Position', [540 113 570 127]);

add_block('simulink/Signal Routing/Selector', [p '/Sel_z'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '3', 'Position', [85 85 125 115]);
add_block('simulink/Math Operations/Sum', [p '/Sum_ez'], 'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [165 40 195 80]);
add_block('simulink/Discrete/Discrete-Time Integrator', [p '/Int_z_int'], ...
    'IntegratorMethod', 'Integration: Forward Euler', 'InitialCondition', '0', ...
    'SampleTime', 'simParams.ctrl.Ts', 'Position', [235 80 275 120]);
add_block('simulink/Math Operations/Gain', [p '/Gain_invTz'], 'Gain', '1 / simParams.ctrl.T_z', 'Position', [305 85 350 115]);
add_block('simulink/Math Operations/Sum',  [p '/Sum_ez_int'], 'IconShape', 'rectangular', 'Inputs', '++', 'Position', [380 45 410 85]);
add_block('simulink/Math Operations/Gain', [p '/Gain_Kpz'],   'Gain', 'simParams.ctrl.Kp_z', 'Position', [435 50 475 80]);
add_block('simulink/Math Operations/Sum',  [p '/Sum_alpha'],  'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [495 100 525 140]);

add_line(p, 'eta/1',        'Sel_z/1');
add_line(p, 'Sel_z/1',      'Sum_ez/1',     'autorouting', 'on');
add_line(p, 'z_d/1',        'Sum_ez/2',     'autorouting', 'on');
add_line(p, 'Sum_ez/1',     'Int_z_int/1',  'autorouting', 'on');
add_line(p, 'Int_z_int/1',  'Gain_invTz/1');
add_line(p, 'Sum_ez/1',     'Sum_ez_int/1', 'autorouting', 'on');
add_line(p, 'Gain_invTz/1', 'Sum_ez_int/2', 'autorouting', 'on');
add_line(p, 'Sum_ez_int/1', 'Gain_Kpz/1');
add_line(p, 'zdot_d/1',     'Sum_alpha/1',  'autorouting', 'on');
add_line(p, 'Gain_Kpz/1',   'Sum_alpha/2',  'autorouting', 'on');
add_line(p, 'Sum_alpha/1',  'alpha_z/1');

slx_addAnnotation(p, ...
    sprintf('【3级子模块】深度外环 PI 虚拟速度 (Depth_OuterLoop_PI)\n公式: e_z = z - z_d,  z_int[k+1] = z_int + h·e_z,  α_z = zdot_d - K_{p,z}(e_z + z_int/T_z)'), ...
    [20 -55], 'lightBlue');
end

% --- L3-2: Heave_Gradient_Descent (contains L4 Rzyx_Row3 -> L5 Rzyx) ---
function buildL3HeaveGradDescent(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/alpha_z'], 'Port', '1', 'PortDimensions', '1', 'Position', [20 43 50 57]);
add_block('simulink/Ports & Subsystems/In1',  [p '/nu'],      'Port', '2', 'PortDimensions', '6', 'Position', [20 113 50 127]);
add_block('simulink/Ports & Subsystems/In1',  [p '/eta'],     'Port', '3', 'PortDimensions', '6', 'Position', [20 193 50 207]);
add_block('simulink/Ports & Subsystems/Out1', [p '/w_d'],     'Port', '1', 'PortDimensions', '1', 'Position', [645 103 675 117]);
add_block('simulink/Ports & Subsystems/Out1', [p '/R33'],     'Port', '2', 'PortDimensions', '1', 'Position', [645 203 675 217]);

add_block('simulink/Signal Routing/Selector', [p '/Sel_uv'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '[1 2]', 'Position', [90 105 130 135]);

r3Path = [p '/Rzyx_Row3'];
add_block('simulink/Ports & Subsystems/Subsystem', r3Path, ...
    'Position', [100 175 230 235], 'BackgroundColor', 'lightBlue');
buildL4RzyxRow3(r3Path);

add_block('simulink/Discrete/Discrete-Time Integrator', [p '/Int_w_d'], ...
    'IntegratorMethod', 'Integration: Forward Euler', 'Gainval', 'simParams.ctrl.k_grad', ...
    'InitialCondition', '0', 'SampleTime', 'simParams.ctrl.Ts', 'Position', [225 90 270 130]);
add_block('simulink/Signal Routing/Mux', [p '/Mux_uvwd'], 'Inputs', '2', 'Position', [305 75 310 130]);
add_block('simulink/Math Operations/Dot Product', [p '/Dot_zdot'], 'Position', [350 90 385 130]);
add_block('simulink/Math Operations/Sum', [p '/Sum_sigma'], 'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [425 70 455 110]);
add_block('simulink/Math Operations/Product', [p '/Prod_gradJ'], 'Inputs', '**', 'Position', [490 80 520 120]);
add_block('simulink/Math Operations/Unary Minus', [p '/Neg_gradJ'], 'Position', [550 87 580 113]);

add_line(p, 'nu/1',          'Sel_uv/1');
add_line(p, 'eta/1',         'Rzyx_Row3/1');
add_line(p, 'Sel_uv/1',      'Mux_uvwd/1',  'autorouting', 'on');
add_line(p, 'Int_w_d/1',     'Mux_uvwd/2',  'autorouting', 'on');
add_line(p, 'Rzyx_Row3/1',   'Dot_zdot/1',  'autorouting', 'on');
add_line(p, 'Mux_uvwd/1',    'Dot_zdot/2',  'autorouting', 'on');
add_line(p, 'Dot_zdot/1',    'Sum_sigma/1', 'autorouting', 'on');
add_line(p, 'alpha_z/1',     'Sum_sigma/2', 'autorouting', 'on');
add_line(p, 'Sum_sigma/1',   'Prod_gradJ/1','autorouting', 'on');
add_line(p, 'Rzyx_Row3/2',   'Prod_gradJ/2','autorouting', 'on');
add_line(p, 'Prod_gradJ/1',  'Neg_gradJ/1');
add_line(p, 'Neg_gradJ/1',   'Int_w_d/1',   'autorouting', 'on');
add_line(p, 'Int_w_d/1',     'w_d/1',       'autorouting', 'on');
add_line(p, 'Rzyx_Row3/2',   'R33/1',       'autorouting', 'on');

slx_addAnnotation(p, ...
    sprintf('【3级子模块】垂荡速度梯度下降 (Heave_Gradient_Descent)\n公式: σ = R(3,:)·[u; v; w_d] - α_z,  ∇J = σ·R₃₃,  w_d[k+1] = w_d - h·k_grad·∇J'), ...
    [20 -55], 'lightBlue');
end

% --- L4: Rzyx_Row3 (contains L5 Rzyx) ---
function buildL4RzyxRow3(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/eta'], 'Port', '1', 'PortDimensions', '6', 'Position', [20 53 50 67]);
add_block('simulink/Ports & Subsystems/Out1', [p '/r3'],  'Port', '1', 'PortDimensions', '3', 'Position', [450 43 480 57]);
add_block('simulink/Ports & Subsystems/Out1', [p '/R33'], 'Port', '2', 'PortDimensions', '1', 'Position', [450 103 480 117]);

add_block('simulink/Signal Routing/Selector', [p '/Sel_att'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '[4 5 6]', 'Position', [85 45 125 75]);
slx_addRzyx(p, 'Rzyx_L5', [160 35 230 85]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_R3'], ...
    'NumberOfDimensions', '2', 'IndexMode', 'One-based', ...
    'IndexOptionArray', {'Index vector (dialog)', 'Select all'}, ...
    'IndexParamArray', {'3', '1'}, 'OutputSizeArray', {'1', '1'}, 'Position', [265 40 315 80]);
add_block('simulink/Math Operations/Reshape', [p '/r3_vec'], ...
    'OutputDimensionality', '1-D array', 'Position', [340 45 375 75]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_R33'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '3', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '3', 'Position', [395 95 430 125]);

add_line(p, 'eta/1',     'Sel_att/1');
add_line(p, 'Sel_att/1', 'Rzyx_L5/1');
add_line(p, 'Rzyx_L5/1', 'Sel_R3/1');
add_line(p, 'Sel_R3/1',  'r3_vec/1');
add_line(p, 'r3_vec/1',  'r3/1',     'autorouting', 'on');
add_line(p, 'r3_vec/1',  'Sel_R33/1','autorouting', 'on');
add_line(p, 'Sel_R33/1', 'R33/1');

slx_addAnnotation(p, ...
    sprintf('【4级子模块】旋转矩阵第 3 行提取 (Rzyx_Row3, 含 5 级 Rzyx)\n公式: r₃ = R(3,:)^T = [-sinθ; cosθ·sinφ; cosθ·cosφ],  R₃₃ = cosθ·cosφ'), ...
    [20 -55], 'lightBlue');
end

% --- L3-3: Heave_Force_Synthesis (1x3 Matrix Gain!) ---
function buildL3HeaveForceSynth(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/w_d'],  'Port', '1', 'PortDimensions', '1', 'Position', [20 83 50 97]);
add_block('simulink/Ports & Subsystems/In1',  [p '/R33'],  'Port', '2', 'PortDimensions', '1', 'Position', [20 33 50 47]);
add_block('simulink/Ports & Subsystems/In1',  [p '/nu'],   'Port', '3', 'PortDimensions', '6', 'Position', [20 183 50 197]);
add_block('simulink/Ports & Subsystems/In1',  [p '/nu_c'], 'Port', '4', 'PortDimensions', '6', 'Position', [20 133 50 147]);
add_block('simulink/Ports & Subsystems/Out1', [p '/tau3'], 'Port', '1', 'PortDimensions', '1', 'Position', [450 98 480 112]);

add_block('simulink/Signal Routing/Selector', [p '/Sel_wc'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '3', 'Position', [85 125 125 155]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_w'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '3', 'Position', [85 175 125 205]);
add_block('simulink/Math Operations/Sum', [p '/Diff_wd_wc'], 'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [175 95 205 135]);
add_block('simulink/Math Operations/Sum', [p '/Diff_wd_w'],  'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [175 155 205 195]);
add_block('simulink/Signal Routing/Mux',  [p '/Mux_vec3'],   'Inputs', '3', 'Position', [255 45 260 165]);
add_block('simulink/Math Operations/Gain', [p '/Gain_Ktau3'], ...
    'Gain', 'simParams.ctrl.K_tau3', 'Multiplication', 'Matrix(K*u)', 'Position', [300 85 365 125]);
add_block('simulink/Math Operations/Reshape', [p '/To_Scalar'], ...
    'OutputDimensionality', '1-D array', 'Position', [390 90 425 120]);

add_line(p, 'nu_c/1',      'Sel_wc/1');
add_line(p, 'nu/1',        'Sel_w/1');
add_line(p, 'w_d/1',       'Diff_wd_wc/1', 'autorouting', 'on');
add_line(p, 'Sel_wc/1',    'Diff_wd_wc/2', 'autorouting', 'on');
add_line(p, 'w_d/1',       'Diff_wd_w/1',  'autorouting', 'on');
add_line(p, 'Sel_w/1',     'Diff_wd_w/2',  'autorouting', 'on');
add_line(p, 'R33/1',       'Mux_vec3/1',   'autorouting', 'on');
add_line(p, 'Diff_wd_wc/1','Mux_vec3/2',   'autorouting', 'on');
add_line(p, 'Diff_wd_w/1', 'Mux_vec3/3',   'autorouting', 'on');
add_line(p, 'Mux_vec3/1',  'Gain_Ktau3/1');
add_line(p, 'Gain_Ktau3/1','To_Scalar/1');
add_line(p, 'To_Scalar/1', 'tau3/1');

slx_addAnnotation(p, ...
    sprintf('【3级子模块】垂荡控制力矩阵合成 (Heave_Force_Synthesis)\n公式: τ_3 = [B-W, D₃₃, K_{p,w}] · [R₃₃; w_d - w_c; w_d - w]'), ...
    [20 -55], 'lightBlue');
end

% ==============================================================================
% LEVEL-2 (2/3): Heading_PID_Controller -> 2 clean Level-3 sub-modules
% ==============================================================================
function buildHeadingPIDCtrl(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/psi_d'], 'Port', '1', 'PortDimensions', '1', 'Position', [20 43 50 57]);
add_block('simulink/Ports & Subsystems/In1',  [p '/r_d'],   'Port', '2', 'PortDimensions', '1', 'Position', [20 93 50 107]);
add_block('simulink/Ports & Subsystems/In1',  [p '/nu'],    'Port', '3', 'PortDimensions', '6', 'Position', [20 143 50 157]);
add_block('simulink/Ports & Subsystems/In1',  [p '/eta'],   'Port', '4', 'PortDimensions', '6', 'Position', [20 193 50 207]);
add_block('simulink/Ports & Subsystems/Out1', [p '/tau6'],  'Port', '1', 'PortDimensions', '1', 'Position', [520 113 550 127]);

errPath = [p '/Heading_Error_Calc'];
add_block('simulink/Ports & Subsystems/Subsystem', errPath, ...
    'Position', [120 45 280 200], 'BackgroundColor', 'green');
buildL3HeadingErr(errPath);

lawPath = [p '/PID_Wrench_Law'];
add_block('simulink/Ports & Subsystems/Subsystem', lawPath, ...
    'Position', [335 70 475 170], 'BackgroundColor', 'green');
buildL3PIDWrenchLaw(lawPath);

add_line(p, 'psi_d/1',             'Heading_Error_Calc/1', 'autorouting', 'on');
add_line(p, 'r_d/1',               'Heading_Error_Calc/2', 'autorouting', 'on');
add_line(p, 'nu/1',                'Heading_Error_Calc/3', 'autorouting', 'on');
add_line(p, 'eta/1',               'Heading_Error_Calc/4', 'autorouting', 'on');
add_line(p, 'Heading_Error_Calc/1','PID_Wrench_Law/1',     'autorouting', 'on');
add_line(p, 'Heading_Error_Calc/2','PID_Wrench_Law/2',     'autorouting', 'on');
add_line(p, 'PID_Wrench_Law/1',    'tau6/1');

slx_addAnnotation(p, ...
    sprintf(['【2级子模块】航向 PID 控制器 (Heading_PID_Controller) — 2 个 3 级子模块\n' ...
             '  L3-1 Heading_Error_Calc : e_ψ = ssa(ψ - ψ_d),  e_r = r - r_d\n' ...
             '  L3-2 PID_Wrench_Law     : τ_6 = -[K_{p,ψ}, K_{d,ψ}, K_{i,ψ}] · [e_ψ; e_r; ψ_int]']), ...
    [20 -80], 'white');
end

function buildL3HeadingErr(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/psi_d'], 'Port', '1', 'PortDimensions', '1', 'Position', [20 43 50 57]);
add_block('simulink/Ports & Subsystems/In1',  [p '/r_d'],   'Port', '2', 'PortDimensions', '1', 'Position', [20 133 50 147]);
add_block('simulink/Ports & Subsystems/In1',  [p '/nu'],    'Port', '3', 'PortDimensions', '6', 'Position', [20 183 50 197]);
add_block('simulink/Ports & Subsystems/In1',  [p '/eta'],   'Port', '4', 'PortDimensions', '6', 'Position', [20 93 50 107]);
add_block('simulink/Ports & Subsystems/Out1', [p '/e_psi'], 'Port', '1', 'PortDimensions', '1', 'Position', [360 58 390 72]);
add_block('simulink/Ports & Subsystems/Out1', [p '/e_r'],   'Port', '2', 'PortDimensions', '1', 'Position', [360 153 390 167]);

add_block('simulink/Signal Routing/Selector', [p '/Sel_psi'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '6', 'Position', [90 85 130 115]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_r'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '6', 'Position', [90 175 130 205]);
add_block('simulink/Math Operations/Sum', [p '/Diff_psi'], 'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [175 45 205 85]);
slx_addSSA(p, 'SSA_Head', [240 45 305 85]);
add_block('simulink/Math Operations/Sum', [p '/Diff_r'], 'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [240 140 270 180]);

add_line(p, 'eta/1',     'Sel_psi/1');
add_line(p, 'nu/1',      'Sel_r/1');
add_line(p, 'Sel_psi/1', 'Diff_psi/1', 'autorouting', 'on');
add_line(p, 'psi_d/1',   'Diff_psi/2', 'autorouting', 'on');
add_line(p, 'Diff_psi/1','SSA_Head/1');
add_line(p, 'SSA_Head/1','e_psi/1');
add_line(p, 'Sel_r/1',   'Diff_r/1',   'autorouting', 'on');
add_line(p, 'r_d/1',     'Diff_r/2',   'autorouting', 'on');
add_line(p, 'Diff_r/1',  'e_r/1');

slx_addAnnotation(p, ...
    sprintf('【3级子模块】航向与艏摇速率误差 (Heading_Error_Calc)\n公式: e_ψ = ssa(ψ - ψ_d),  e_r = r - r_d'), ...
    [20 -55], 'lightBlue');
end

function buildL3PIDWrenchLaw(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/e_psi'], 'Port', '1', 'PortDimensions', '1', 'Position', [20 43 50 57]);
add_block('simulink/Ports & Subsystems/In1',  [p '/e_r'],   'Port', '2', 'PortDimensions', '1', 'Position', [20 103 50 117]);
add_block('simulink/Ports & Subsystems/Out1', [p '/tau6'],  'Port', '1', 'PortDimensions', '1', 'Position', [390 98 420 112]);

add_block('simulink/Discrete/Discrete-Time Integrator', [p '/Int_psi_int'], ...
    'IntegratorMethod', 'Integration: Forward Euler', 'InitialCondition', '0', ...
    'SampleTime', 'simParams.ctrl.Ts', 'Position', [115 140 155 180]);
add_block('simulink/Signal Routing/Mux', [p '/Mux_pid'], 'Inputs', '3', 'Position', [205 45 210 165]);
add_block('simulink/Math Operations/Gain', [p '/Gain_Kpid'], ...
    'Gain', 'simParams.ctrl.K_pid_psi', 'Multiplication', 'Matrix(K*u)', 'Position', [245 85 315 125]);
add_block('simulink/Math Operations/Reshape', [p '/To_Scalar'], ...
    'OutputDimensionality', '1-D array', 'Position', [335 90 365 120]);

add_line(p, 'e_psi/1',       'Mux_pid/1',    'autorouting', 'on');
add_line(p, 'e_r/1',         'Mux_pid/2',    'autorouting', 'on');
add_line(p, 'e_psi/1',       'Int_psi_int/1','autorouting', 'on');
add_line(p, 'Int_psi_int/1', 'Mux_pid/3',    'autorouting', 'on');
add_line(p, 'Mux_pid/1',     'Gain_Kpid/1');
add_line(p, 'Gain_Kpid/1',   'To_Scalar/1');
add_line(p, 'To_Scalar/1',   'tau6/1');

slx_addAnnotation(p, ...
    sprintf('【3级子模块】航向 PID 矩阵增益律 (PID_Wrench_Law)\n公式: τ_6 = -[K_{p,ψ}, K_{d,ψ}, K_{i,ψ}] · [e_ψ; e_r; ψ_int],  ψ_int[k+1] = ψ_int + h·e_ψ'), ...
    [20 -55], 'lightBlue');
end

% ==============================================================================
% LEVEL-2 (3/3): Thrust_Allocation -> 3 clean Level-3 sub-modules
% ==============================================================================
function buildThrustAllocation(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/tau_cmd'],  'Port', '1', 'PortDimensions', '6', 'Position', [20 83 50 97]);
add_block('simulink/Ports & Subsystems/Out1', [p '/tau_ctrl'], 'Port', '1', 'PortDimensions', '6', 'Position', [740 83 770 97]);
add_block('simulink/Ports & Subsystems/Out1', [p '/rpm_cmd'],  'Port', '2', 'PortDimensions', '6', 'Position', [740 163 770 177]);
add_block('simulink/Ports & Subsystems/Out1', [p '/rpm'],      'Port', '3', 'PortDimensions', '6', 'Position', [740 213 770 227]);

p1 = [p '/PseudoInverse_Allocator'];
add_block('simulink/Ports & Subsystems/Subsystem', p1, 'Position', [100 50 265 140], 'BackgroundColor', 'orange');
buildL3PseudoInvAlloc(p1);

p2 = [p '/T200_Inverse_And_Sat'];
add_block('simulink/Ports & Subsystems/Subsystem', p2, 'Position', [325 50 490 145], 'BackgroundColor', 'orange');
buildL3T200InvSat(p2);

p3 = [p '/T200_Forward_Wrench'];
add_block('simulink/Ports & Subsystems/Subsystem', p3, 'Position', [545 50 700 135], 'BackgroundColor', 'orange');
buildL3T200FwdWrench(p3);

add_line(p, 'tau_cmd/1',                 'PseudoInverse_Allocator/1');
add_line(p, 'PseudoInverse_Allocator/1', 'T200_Inverse_And_Sat/1', 'autorouting', 'on'); % f_cmd
add_line(p, 'PseudoInverse_Allocator/2', 'T200_Inverse_And_Sat/2', 'autorouting', 'on'); % k
add_line(p, 'T200_Inverse_And_Sat/1',    'T200_Forward_Wrench/1',  'autorouting', 'on'); % rpm
add_line(p, 'PseudoInverse_Allocator/2', 'T200_Forward_Wrench/2',  'autorouting', 'on'); % k
add_line(p, 'T200_Forward_Wrench/1',     'tau_ctrl/1');
add_line(p, 'T200_Inverse_And_Sat/2',    'rpm_cmd/1',              'autorouting', 'on');
add_line(p, 'T200_Inverse_And_Sat/1',    'rpm/1',                  'autorouting', 'on');

slx_addAnnotation(p, ...
    sprintf(['【2级子模块】推力分配与 T200 特性 (Thrust_Allocation) — 3 个 3 级子模块\n' ...
             '  L3-1 PseudoInverse_Allocator : f_cmd = B_c⁺·τ_cmd([1 2 3 4 6]),  按正反转选择推力系数 k\n' ...
             '  L3-2 T200_Inverse_And_Sat    : rpm_cmd = 60·signedSqrt(f_cmd./k),  rpm = sat(rpm_cmd)\n' ...
             '  L3-3 T200_Forward_Wrench     : τ_ctrl = B·(k ⊙ n ⊙ |n|)']), ...
    [20 -95], 'white');
end

function buildL3PseudoInvAlloc(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/tau_cmd'], 'Port', '1', 'PortDimensions', '6', 'Position', [20 63 50 77]);
add_block('simulink/Ports & Subsystems/Out1', [p '/f_cmd'],   'Port', '1', 'PortDimensions', '6', 'Position', [420 63 450 77]);
add_block('simulink/Ports & Subsystems/Out1', [p '/k_vec'],   'Port', '2', 'PortDimensions', '6', 'Position', [420 153 450 167]);

add_block('simulink/Signal Routing/Selector', [p '/Sel_5axes'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', 'simParams.alloc.axes', 'Position', [85 51 130 89]);
add_block('simulink/Math Operations/Gain', [p '/Gain_Binv'], ...
    'Gain', 'simParams.alloc.B_inv', 'Multiplication', 'Matrix(K*u)', 'Position', [175 50 240 90]);
add_block('simulink/Sources/Constant', [p '/k_pos'], 'Value', 'simParams.alloc.k_pos_vec', 'Position', [175 125 265 150]);
add_block('simulink/Sources/Constant', [p '/k_neg'], 'Value', 'simParams.alloc.k_neg_vec', 'Position', [175 185 265 210]);
add_block('simulink/Signal Routing/Switch', [p '/Select_k'], ...
    'Criteria', 'u2 >= Threshold', 'Threshold', '0', 'Position', [320 135 355 190]);

add_line(p, 'tau_cmd/1',   'Sel_5axes/1');
add_line(p, 'Sel_5axes/1', 'Gain_Binv/1');
add_line(p, 'Gain_Binv/1', 'f_cmd/1',    'autorouting', 'on');
add_line(p, 'k_pos/1',     'Select_k/1', 'autorouting', 'on');
add_line(p, 'Gain_Binv/1', 'Select_k/2', 'autorouting', 'on');
add_line(p, 'k_neg/1',     'Select_k/3', 'autorouting', 'on');
add_line(p, 'Select_k/1',  'k_vec/1');

slx_addAnnotation(p, ...
    sprintf('【3级子模块】5 轴最小范数伪逆分配 (PseudoInverse_Allocator)\n公式: f_cmd = B_c⁺ · τ_cmd([1 2 3 4 6]),  k = k_pos (f≥0) / k_neg (f<0)'), ...
    [20 -55], 'lightBlue');
end

function buildL3T200InvSat(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/f_cmd'],   'Port', '1', 'PortDimensions', '6', 'Position', [20 43 50 57]);
add_block('simulink/Ports & Subsystems/In1',  [p '/k_vec'],   'Port', '2', 'PortDimensions', '6', 'Position', [20 93 50 107]);
add_block('simulink/Ports & Subsystems/Out1', [p '/rpm'],     'Port', '1', 'PortDimensions', '6', 'Position', [420 58 450 72]);
add_block('simulink/Ports & Subsystems/Out1', [p '/rpm_cmd'], 'Port', '2', 'PortDimensions', '6', 'Position', [420 118 450 132]);

add_block('simulink/Math Operations/Product', [p '/Div_f_k'], 'Inputs', '*/', 'Multiplication', 'Element-wise(.*)', 'Position', [100 45 130 85]);
add_block('simulink/Math Operations/Sqrt', [p '/SignedSqrt_n'], 'Operator', 'signedSqrt', 'Position', [170 50 210 80]);
add_block('simulink/Math Operations/Gain', [p '/To_RPM'], 'Gain', '60', 'Position', [245 50 285 80]);
add_block('simulink/Discontinuities/Saturation', [p '/Sat_RPM'], ...
    'UpperLimit', 'simParams.alloc.rpm_max', 'LowerLimit', 'simParams.alloc.rpm_min', 'Position', [335 50 365 80]);

add_line(p, 'f_cmd/1',       'Div_f_k/1', 'autorouting', 'on');
add_line(p, 'k_vec/1',       'Div_f_k/2', 'autorouting', 'on');
add_line(p, 'Div_f_k/1',     'SignedSqrt_n/1');
add_line(p, 'SignedSqrt_n/1','To_RPM/1');
add_line(p, 'To_RPM/1',      'Sat_RPM/1', 'autorouting', 'on');
add_line(p, 'To_RPM/1',      'rpm_cmd/1', 'autorouting', 'on');
add_line(p, 'Sat_RPM/1',     'rpm/1');

slx_addAnnotation(p, ...
    sprintf('【3级子模块】T200 转速反解与饱和限幅 (T200_Inverse_And_Sat)\n公式: rpm_cmd = 60 · signedSqrt(f_cmd ./ k),  rpm = sat(rpm_cmd, [rpm_min, rpm_max])'), ...
    [20 -55], 'lightBlue');
end

function buildL3T200FwdWrench(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/rpm'],      'Port', '1', 'PortDimensions', '6', 'Position', [20 43 50 57]);
add_block('simulink/Ports & Subsystems/In1',  [p '/k_vec'],    'Port', '2', 'PortDimensions', '6', 'Position', [20 123 50 137]);
add_block('simulink/Ports & Subsystems/Out1', [p '/tau_ctrl'], 'Port', '1', 'PortDimensions', '6', 'Position', [390 68 420 82]);

add_block('simulink/Math Operations/Gain', [p '/To_RPS'], 'Gain', '1/60', 'Position', [95 35 135 65]);
add_block('simulink/Math Operations/Abs',  [p '/Abs_n'],  'Position', [170 75 200 105]);
add_block('simulink/Math Operations/Product', [p '/Thrust_Applied'], 'Inputs', '***', 'Multiplication', 'Element-wise(.*)', 'Position', [240 45 270 105]);
add_block('simulink/Math Operations/Gain', [p '/Gain_B'], 'Gain', 'simParams.alloc.B', 'Multiplication', 'Matrix(K*u)', 'Position', [305 55 360 95]);

add_line(p, 'rpm/1',            'To_RPS/1');
add_line(p, 'To_RPS/1',         'Abs_n/1',          'autorouting', 'on');
add_line(p, 'k_vec/1',          'Thrust_Applied/1', 'autorouting', 'on');
add_line(p, 'To_RPS/1',         'Thrust_Applied/2', 'autorouting', 'on');
add_line(p, 'Abs_n/1',          'Thrust_Applied/3', 'autorouting', 'on');
add_line(p, 'Thrust_Applied/1', 'Gain_B/1');
add_line(p, 'Gain_B/1',         'tau_ctrl/1');

slx_addAnnotation(p, ...
    sprintf('【3级子模块】推进器实际广义力正算 (T200_Forward_Wrench)\n公式: n = rpm / 60,  τ_ctrl = B · (k ⊙ n ⊙ |n|)'), ...
    [20 -55], 'lightBlue');
end
