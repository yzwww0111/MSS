function populate_Guidance(subPath, targetL2)
% populate_Guidance  Populate the Level-1 Guidance subsystem with deep, clean
% hierarchical modularization (L1 -> L2 -> L3 -> L4):
%
%   L2-1 Depth_Reference
%   L2-2 ALOS_Guidance
%         ├── L3-1 Waypoint_Manager         (航段查表 + 距离切换判据)
%         ├── L3-2 PathFrame_Error          (包含 L4 PathFrame_Rotation_2D 矩阵旋转)
%         └── L3-3 Crab_Estimator_And_Law   (包含 L4 Crab_Angle_Adaptation 蟹角自适应)
%   L2-3 LOS_Observer
%         ├── L3-1 Observer_Acceleration    (包含 L4 SSA_Obs 最小有符号角)
%         └── L3-2 Observer_Integrators     (前向欧拉双积分 + 角速率限幅)

if nargin >= 2 && ~isempty(targetL2)
    switch targetL2
        case 'Depth_Reference', buildDepthReference(subPath);
        case 'ALOS_Guidance',   buildALOS(subPath);
        case 'LOS_Observer',    buildLOSObserver(subPath);
        otherwise
            error('populate_Guidance:UnknownL2', 'Unknown Level-2 module: %s', targetL2);
    end
    return;
end

slx_clearSubsystem(subPath);

% Top-level ports (Ts = 0.05 s)
add_block('simulink/Ports & Subsystems/In1', [subPath '/eta'], ...
    'Port', '1', 'PortDimensions', '6', 'SampleTime', '-1', 'Position', [30 223 60 237]);
add_block('simulink/Discrete/Zero-Order Hold', [subPath '/ZOH_eta'], ...
    'SampleTime', 'simParams.guid.Ts', 'Position', [95 215 130 245]);

add_block('simulink/Ports & Subsystems/Out1', [subPath '/z_d'],    'Port', '1', 'PortDimensions', '1', 'Position', [710 48 740 62]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/zdot_d'], 'Port', '2', 'PortDimensions', '1', 'Position', [710 103 740 117]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/psi_d'],  'Port', '3', 'PortDimensions', '1', 'Position', [710 198 740 212]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/r_d'],    'Port', '4', 'PortDimensions', '1', 'Position', [710 253 740 267]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/y_e'],    'Port', '5', 'PortDimensions', '1', 'Position', [710 313 740 327]);

% Level-2 Subsystems
depthPath = [subPath '/Depth_Reference'];
add_block('simulink/Ports & Subsystems/Subsystem', depthPath, ...
    'Position', [210 35 400 130], 'BackgroundColor', 'lightBlue');
buildDepthReference(depthPath);

alosPath = [subPath '/ALOS_Guidance'];
add_block('simulink/Ports & Subsystems/Subsystem', alosPath, ...
    'Position', [210 180 400 295], 'BackgroundColor', 'lightBlue');
buildALOS(alosPath);

obsPath = [subPath '/LOS_Observer'];
add_block('simulink/Ports & Subsystems/Subsystem', obsPath, ...
    'Position', [475 180 645 275], 'BackgroundColor', 'lightBlue');
buildLOSObserver(obsPath);

add_line(subPath, 'eta/1',             'ZOH_eta/1');
add_line(subPath, 'ZOH_eta/1',         'ALOS_Guidance/1', 'autorouting', 'on');
add_line(subPath, 'Depth_Reference/1', 'z_d/1',           'autorouting', 'on');
add_line(subPath, 'Depth_Reference/2', 'zdot_d/1',        'autorouting', 'on');
add_line(subPath, 'ALOS_Guidance/1',   'LOS_Observer/1',  'autorouting', 'on');
add_line(subPath, 'ALOS_Guidance/2',   'y_e/1',           'autorouting', 'on');
add_line(subPath, 'LOS_Observer/1',    'psi_d/1',         'autorouting', 'on');
add_line(subPath, 'LOS_Observer/2',    'r_d/1',           'autorouting', 'on');

slx_addAnnotation(subPath, ...
    sprintf(['【1级模块】制导系统 (Guidance, Ts = 0.05 s)\n' ...
             '  L2-1 Depth_Reference : 梯形平滑深度轨迹 z_d(t), zdot_d(t)\n' ...
             '  L2-2 ALOS_Guidance   : 航路点管理 + 路径误差矩阵旋转 + 蟹角自适应制导律\n' ...
             '  L2-3 LOS_Observer    : 二阶临界阻尼LOS观测器 (加速度计算 + 双积分限幅)']), ...
    [25 -85], 'lightBlue');
end

% ==============================================================================
% LEVEL-2 (1/3): Depth_Reference (3 blocks — already ultra-clean)
% ==============================================================================
function buildDepthReference(p)
slx_clearSubsystem(p);

add_block('simulink/Sources/Digital Clock', [p '/Clock_Guid'], ...
    'SampleTime', 'simParams.guid.Ts', 'Position', [40 65 100 95]);
add_block('simulink/Lookup Tables/1-D Lookup Table', [p '/LUT_z_d'], ...
    'BreakpointsForDimension1', 'simParams.guid.t_ref', 'Table', 'simParams.guid.z_d', ...
    'InterpMethod', 'Linear point-slope', 'ExtrapMethod', 'Clip', 'Position', [185 25 275 75]);
add_block('simulink/Lookup Tables/1-D Lookup Table', [p '/LUT_zdot_d'], ...
    'BreakpointsForDimension1', 'simParams.guid.t_ref', 'Table', 'simParams.guid.zdot_d', ...
    'InterpMethod', 'Linear point-slope', 'ExtrapMethod', 'Clip', 'Position', [185 95 275 145]);
add_block('simulink/Ports & Subsystems/Out1', [p '/z_d'],    'Port', '1', 'PortDimensions', '1', 'Position', [345 43 375 57]);
add_block('simulink/Ports & Subsystems/Out1', [p '/zdot_d'], 'Port', '2', 'PortDimensions', '1', 'Position', [345 113 375 127]);

add_line(p, 'Clock_Guid/1', 'LUT_z_d/1',    'autorouting', 'on');
add_line(p, 'Clock_Guid/1', 'LUT_zdot_d/1', 'autorouting', 'on');
add_line(p, 'LUT_z_d/1',    'z_d/1');
add_line(p, 'LUT_zdot_d/1', 'zdot_d/1');

slx_addAnnotation(p, ...
    sprintf(['【2级子模块】深度参考轨迹 (Depth_Reference)\n' ...
             '公式: 对分段深度指令施加梯形速度过渡 (blend = 6 s) 并积分，查表输出平滑 z_d(t) 与 zdot_d(t)']), ...
    [20 -65], 'white');
end

% ==============================================================================
% LEVEL-2 (2/3): ALOS_Guidance -> 3 clean Level-3 sub-modules
% ==============================================================================
function buildALOS(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/eta'],     'Port', '1', 'PortDimensions', '6', 'Position', [25 78 55 92]);
add_block('simulink/Ports & Subsystems/Out1', [p '/psi_ref'], 'Port', '1', 'PortDimensions', '1', 'Position', [770 128 800 142]);
add_block('simulink/Ports & Subsystems/Out1', [p '/y_e'],     'Port', '2', 'PortDimensions', '1', 'Position', [770 218 800 232]);

% L3-1: Waypoint_Manager (x_e -> [p_k, pi_h])
wmPath = [p '/Waypoint_Manager'];
add_block('simulink/Ports & Subsystems/Subsystem', wmPath, ...
    'Position', [120 145 300 245], 'BackgroundColor', 'lightBlue');
buildL3WaypointManager(wmPath);

% L3-2: PathFrame_Error ([eta, p_k, pi_h] -> [x_e, y_e])
pePath = [p '/PathFrame_Error'];
add_block('simulink/Ports & Subsystems/Subsystem', pePath, ...
    'Position', [365 65 535 190], 'BackgroundColor', 'lightBlue');
buildL3PathFrameError(pePath);

% L3-3: Crab_Estimator_And_Law ([pi_h, y_e] -> psi_ref)
clPath = [p '/Crab_Estimator_And_Law'];
add_block('simulink/Ports & Subsystems/Subsystem', clPath, ...
    'Position', [585 90 735 180], 'BackgroundColor', 'lightBlue');
buildL3CrabLaw(clPath);

% Wiring (3 clean modules!)
add_line(p, 'eta/1',              'PathFrame_Error/1',        'autorouting', 'on');
add_line(p, 'Waypoint_Manager/1', 'PathFrame_Error/2',        'autorouting', 'on'); % p_k
add_line(p, 'Waypoint_Manager/2', 'PathFrame_Error/3',        'autorouting', 'on'); % pi_h
add_line(p, 'PathFrame_Error/1',  'Waypoint_Manager/1',       'autorouting', 'on'); % x_e feedback (broken by Unit Delay)
add_line(p, 'Waypoint_Manager/2', 'Crab_Estimator_And_Law/1', 'autorouting', 'on'); % pi_h
add_line(p, 'PathFrame_Error/2',  'Crab_Estimator_And_Law/2', 'autorouting', 'on'); % y_e
add_line(p, 'Crab_Estimator_And_Law/1', 'psi_ref/1',          'autorouting', 'on');
add_line(p, 'PathFrame_Error/2',        'y_e/1',              'autorouting', 'on');

slx_addAnnotation(p, ...
    sprintf(['【2级子模块】自适应视线制导律 (ALOS_Guidance, Fossen 2023) — 3 个 3 级子模块\n' ...
             '  L3-1 Waypoint_Manager       : 航段表查表 [x_k; y_k; π_h; d_k] + 切换判据 (d_k - x_e < R_switch)\n' ...
             '  L3-2 PathFrame_Error        : [x_e; y_e] = R₂(π_h)^T · [N - x_k; E - y_k]\n' ...
             '  L3-3 Crab_Estimator_And_Law : ψ_ref = π_h - β̂ - atan(y_e / Δ_h),  β̂ 自适应更新']), ...
    [20 -95], 'white');
end

% --- L3-1: Waypoint_Manager ---
function buildL3WaypointManager(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/x_e'],  'Port', '1', 'PortDimensions', '1', 'Position', [20 203 50 217]);
add_block('simulink/Ports & Subsystems/Out1', [p '/p_k'],  'Port', '1', 'PortDimensions', '2', 'Position', [620 48 650 62]);
add_block('simulink/Ports & Subsystems/Out1', [p '/pi_h'], 'Port', '2', 'PortDimensions', '1', 'Position', [620 98 650 112]);

add_block('simulink/Sources/Constant', [p '/SegTable'], ...
    'Value', 'simParams.guid.seg_table', 'VectorParams1D', 'off', 'Position', [45 45 150 75]);
add_block('simulink/Discrete/Unit Delay', [p '/State_k'], ...
    'InitialCondition', '1', 'SampleTime', 'simParams.guid.Ts', 'Position', [100 110 135 140]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_Seg'], ...
    'NumberOfDimensions', '2', 'IndexMode', 'One-based', ...
    'IndexOptionArray', {'Select all', 'Index vector (port)'}, ...
    'IndexParamArray', {'1', '1'}, 'OutputSizeArray', {'1', '1'}, 'Position', [195 55 245 115]);
add_block('simulink/Math Operations/Reshape', [p '/Seg_1D'], ...
    'OutputDimensionality', '1-D array', 'Position', [275 70 315 100]);
add_block('simulink/Signal Routing/Demux', [p '/Demux_Seg'], ...
    'Outputs', '[2 1 1]', 'Position', [345 40 350 140]); % p_k, pi_h, d

% Switching logic: k_next = k + double((d - x_e < R_switch) && (k < nWpt))
add_block('simulink/Math Operations/Sum', [p '/RemDist'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [400 175 430 215]);
add_block('simulink/Sources/Constant', [p '/R_switch'], ...
    'Value', 'simParams.guid.R_switch', 'Position', [380 230 450 255]);
add_block('simulink/Logic and Bit Operations/Relational Operator', [p '/Cmp_Dist'], ...
    'Operator', '<', 'Position', [475 188 505 218]);
add_block('simulink/Sources/Constant', [p '/nWpt'], ...
    'Value', 'simParams.guid.nWpt', 'Position', [380 270 450 295]);
add_block('simulink/Logic and Bit Operations/Relational Operator', [p '/Cmp_k'], ...
    'Operator', '<', 'Position', [475 255 505 285]);
add_block('simulink/Logic and Bit Operations/Logical Operator', [p '/And_Sw'], ...
    'Operator', 'AND', 'Inputs', '2', 'Position', [530 215 560 255]);
add_block('simulink/Signal Attributes/Data Type Conversion', [p '/Bool2Dbl'], ...
    'OutDataTypeStr', 'double', 'Position', [580 222 625 248]);
add_block('simulink/Math Operations/Sum', [p '/Inc_k'], ...
    'IconShape', 'rectangular', 'Inputs', '++', 'Position', [645 215 675 255]);

add_line(p, 'SegTable/1',  'Sel_Seg/1', 'autorouting', 'on');
add_line(p, 'State_k/1',   'Sel_Seg/2', 'autorouting', 'on');
add_line(p, 'Sel_Seg/1',   'Seg_1D/1');
add_line(p, 'Seg_1D/1',    'Demux_Seg/1');
add_line(p, 'Demux_Seg/1', 'p_k/1',     'autorouting', 'on');
add_line(p, 'Demux_Seg/2', 'pi_h/1',    'autorouting', 'on');

add_line(p, 'Demux_Seg/3', 'RemDist/1', 'autorouting', 'on');
add_line(p, 'x_e/1',       'RemDist/2', 'autorouting', 'on');
add_line(p, 'RemDist/1',   'Cmp_Dist/1','autorouting', 'on');
add_line(p, 'R_switch/1',  'Cmp_Dist/2','autorouting', 'on');
add_line(p, 'State_k/1',   'Cmp_k/1',   'autorouting', 'on');
add_line(p, 'nWpt/1',      'Cmp_k/2',   'autorouting', 'on');
add_line(p, 'Cmp_Dist/1',  'And_Sw/1',  'autorouting', 'on');
add_line(p, 'Cmp_k/1',     'And_Sw/2',  'autorouting', 'on');
add_line(p, 'And_Sw/1',    'Bool2Dbl/1');
add_line(p, 'State_k/1',   'Inc_k/1',   'autorouting', 'on');
add_line(p, 'Bool2Dbl/1',  'Inc_k/2',   'autorouting', 'on');
add_line(p, 'Inc_k/1',     'State_k/1', 'autorouting', 'on');

slx_addAnnotation(p, ...
    sprintf(['【3级子模块】航路点管理与切换 (Waypoint_Manager)\n' ...
             '公式: [p_k; π_h; d_k] = SegTable(:, k);  k[k+1] = k + (d_k - x_e < R_switch ∧ k < N_wpt)']), ...
    [20 -65], 'lightBlue');
end

% --- L3-2: PathFrame_Error (contains L4 PathFrame_Rotation_2D) ---
function buildL3PathFrameError(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/eta'],  'Port', '1', 'PortDimensions', '6', 'Position', [20 43 50 57]);
add_block('simulink/Ports & Subsystems/In1',  [p '/p_k'],  'Port', '2', 'PortDimensions', '2', 'Position', [20 103 50 117]);
add_block('simulink/Ports & Subsystems/In1',  [p '/pi_h'], 'Port', '3', 'PortDimensions', '1', 'Position', [20 163 50 177]);
add_block('simulink/Ports & Subsystems/Out1', [p '/x_e'],  'Port', '1', 'PortDimensions', '1', 'Position', [520 73 550 87]);
add_block('simulink/Ports & Subsystems/Out1', [p '/y_e'],  'Port', '2', 'PortDimensions', '1', 'Position', [520 133 550 147]);

add_block('simulink/Signal Routing/Selector', [p '/Sel_NE'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '[1 2]', 'Position', [90 31 130 69]);
add_block('simulink/Math Operations/Sum', [p '/PosErr'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [180 55 210 100]);

rot2Path = [p '/PathFrame_Rotation_2D'];
add_block('simulink/Ports & Subsystems/Subsystem', rot2Path, ...
    'Position', [265 65 395 145], 'BackgroundColor', 'lightBlue');
buildL4PathRot2D(rot2Path);

add_block('simulink/Signal Routing/Demux', [p '/Demux_xeye'], ...
    'Outputs', '2', 'Position', [445 65 450 145]);

add_line(p, 'eta/1',                   'Sel_NE/1');
add_line(p, 'Sel_NE/1',                'PosErr/1',                'autorouting', 'on');
add_line(p, 'p_k/1',                   'PosErr/2',                'autorouting', 'on');
add_line(p, 'PosErr/1',                'PathFrame_Rotation_2D/1', 'autorouting', 'on');
add_line(p, 'pi_h/1',                  'PathFrame_Rotation_2D/2', 'autorouting', 'on');
add_line(p, 'PathFrame_Rotation_2D/1', 'Demux_xeye/1');
add_line(p, 'Demux_xeye/1',            'x_e/1',                   'autorouting', 'on');
add_line(p, 'Demux_xeye/2',            'y_e/1',                   'autorouting', 'on');

slx_addAnnotation(p, ...
    sprintf(['【3级子模块】路径坐标系跟踪误差 (PathFrame_Error)\n' ...
             '公式: [x_e; y_e] = R₂(π_h)^T · ([N; E] - p_k)']), ...
    [20 -65], 'lightBlue');
end

% --- L4: PathFrame_Rotation_2D ---
function buildL4PathRot2D(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/dp'],    'Port', '1', 'PortDimensions', '2', 'Position', [20 43 50 57]);
add_block('simulink/Ports & Subsystems/In1',  [p '/pi_h'],  'Port', '2', 'PortDimensions', '1', 'Position', [20 133 50 147]);
add_block('simulink/Ports & Subsystems/Out1', [p '/xe_ye'], 'Port', '1', 'PortDimensions', '2', 'Position', [450 83 480 97]);

add_block('simulink/Math Operations/Trigonometric Function', [p '/sc_pih'], ...
    'Operator', 'sincos', 'Position', [90 120 125 160]);
add_block('simulink/Math Operations/Unary Minus', [p '/neg_sin'], 'Position', [165 100 195 126]);
add_block('simulink/Signal Routing/Mux', [p '/Mux_R2T'], 'Inputs', '4', 'Position', [235 90 240 175]);
add_block('simulink/Math Operations/Reshape', [p '/R2T'], ...
    'OutputDimensionality', 'Customize', 'OutputDimensions', '[2, 2]', 'Position', [275 117 315 147]);
add_block('simulink/Math Operations/Product', [p '/MatMul'], ...
    'Inputs', '**', 'Multiplication', 'Matrix(*)', 'Position', [365 65 405 115]);

add_line(p, 'pi_h/1',    'sc_pih/1');
add_line(p, 'sc_pih/1',  'neg_sin/1', 'autorouting', 'on');
add_line(p, 'sc_pih/2',  'Mux_R2T/1', 'autorouting', 'on');
add_line(p, 'neg_sin/1', 'Mux_R2T/2', 'autorouting', 'on');
add_line(p, 'sc_pih/1',  'Mux_R2T/3', 'autorouting', 'on');
add_line(p, 'sc_pih/2',  'Mux_R2T/4', 'autorouting', 'on');
add_line(p, 'Mux_R2T/1', 'R2T/1');
add_line(p, 'R2T/1',     'MatMul/1',  'autorouting', 'on');
add_line(p, 'dp/1',      'MatMul/2',  'autorouting', 'on');
add_line(p, 'MatMul/1',  'xe_ye/1');

slx_addAnnotation(p, ...
    sprintf('【4级数学子模块】二维路径旋转矩阵 (PathFrame_Rotation_2D)\n公式: [x_e; y_e] = [cos(π_h), sin(π_h); -sin(π_h), cos(π_h)] · Δp'), ...
    [20 -55], 'lightBlue');
end

% --- L3-3: Crab_Estimator_And_Law (contains L4 Crab_Angle_Adaptation) ---
function buildL3CrabLaw(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/pi_h'],    'Port', '1', 'PortDimensions', '1', 'Position', [20 43 50 57]);
add_block('simulink/Ports & Subsystems/In1',  [p '/y_e'],     'Port', '2', 'PortDimensions', '1', 'Position', [20 133 50 147]);
add_block('simulink/Ports & Subsystems/Out1', [p '/psi_ref'], 'Port', '1', 'PortDimensions', '1', 'Position', [450 83 480 97]);

crabPath = [p '/Crab_Angle_Adaptation'];
add_block('simulink/Ports & Subsystems/Subsystem', crabPath, ...
    'Position', [130 90 285 150], 'BackgroundColor', 'lightBlue');
buildL4CrabAdaptation(crabPath);

add_block('simulink/Math Operations/Gain', [p '/Inv_Delta'], ...
    'Gain', '1 / simParams.guid.Delta_h', 'Position', [130 180 185 210]);
add_block('simulink/Math Operations/Trigonometric Function', [p '/Atan_ye'], ...
    'Operator', 'atan', 'Position', [225 180 265 210]);
add_block('simulink/Math Operations/Sum', [p '/Sum_psiref'], ...
    'IconShape', 'rectangular', 'Inputs', '+--', 'Position', [355 60 385 120]);

add_line(p, 'y_e/1',                   'Crab_Angle_Adaptation/1', 'autorouting', 'on');
add_line(p, 'y_e/1',                   'Inv_Delta/1',             'autorouting', 'on');
add_line(p, 'Inv_Delta/1',             'Atan_ye/1');
add_line(p, 'pi_h/1',                  'Sum_psiref/1',            'autorouting', 'on');
add_line(p, 'Crab_Angle_Adaptation/1', 'Sum_psiref/2',            'autorouting', 'on');
add_line(p, 'Atan_ye/1',               'Sum_psiref/3',            'autorouting', 'on');
add_line(p, 'Sum_psiref/1',            'psi_ref/1');

slx_addAnnotation(p, ...
    sprintf(['【3级子模块】ALOS 航向律合成 (Crab_Estimator_And_Law)\n' ...
             '公式: ψ_ref = π_h - β̂ - atan(y_e / Δ_h)']), ...
    [20 -65], 'lightBlue');
end

% --- L4: Crab_Angle_Adaptation ---
function buildL4CrabAdaptation(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/y_e'],      'Port', '1', 'PortDimensions', '1', 'Position', [20 53 50 67]);
add_block('simulink/Ports & Subsystems/Out1', [p '/beta_hat'], 'Port', '1', 'PortDimensions', '1', 'Position', [370 63 400 77]);

add_block('simulink/Sources/Constant', [p '/Delta_h'], ...
    'Value', 'simParams.guid.Delta_h', 'Position', [35 110 95 135]);
add_block('simulink/Math Operations/Math Function', [p '/Hypot_Den'], ...
    'Operator', 'hypot', 'Position', [135 80 175 120]);
add_block('simulink/Math Operations/Product', [p '/ye_div_den'], ...
    'Inputs', '*/', 'Position', [215 50 245 90]);
add_block('simulink/Discrete/Discrete-Time Integrator', [p '/Int_beta_hat'], ...
    'IntegratorMethod', 'Integration: Forward Euler', ...
    'Gainval', 'simParams.guid.gamma_h * simParams.guid.Delta_h', ...
    'InitialCondition', '0', 'SampleTime', 'simParams.guid.Ts', 'Position', [285 50 325 90]);

add_line(p, 'y_e/1',         'Hypot_Den/1',   'autorouting', 'on');
add_line(p, 'Delta_h/1',     'Hypot_Den/2',   'autorouting', 'on');
add_line(p, 'y_e/1',         'ye_div_den/1',  'autorouting', 'on');
add_line(p, 'Hypot_Den/1',   'ye_div_den/2',  'autorouting', 'on');
add_line(p, 'ye_div_den/1',  'Int_beta_hat/1');
add_line(p, 'Int_beta_hat/1','beta_hat/1');

slx_addAnnotation(p, ...
    sprintf('【4级数学子模块】蟹角自适应律 (Crab_Angle_Adaptation)\n公式: β̂[k+1] = β̂[k] + h · γ_h · Δ_h · y_e / hypot(Δ_h, y_e)'), ...
    [20 -55], 'lightBlue');
end

% ==============================================================================
% LEVEL-2 (3/3): LOS_Observer -> 2 clean Level-3 sub-modules
% ==============================================================================
function buildLOSObserver(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/psi_ref'], 'Port', '1', 'PortDimensions', '1', 'Position', [20 63 50 77]);
add_block('simulink/Ports & Subsystems/Out1', [p '/psi_d'],   'Port', '1', 'PortDimensions', '1', 'Position', [540 63 570 77]);
add_block('simulink/Ports & Subsystems/Out1', [p '/r_d'],     'Port', '2', 'PortDimensions', '1', 'Position', [540 123 570 137]);

accPath = [p '/Observer_Acceleration'];
add_block('simulink/Ports & Subsystems/Subsystem', accPath, ...
    'Position', [120 45 280 145], 'BackgroundColor', 'lightBlue');
buildL3ObsAccel(accPath);

intPath = [p '/Observer_Integrators'];
add_block('simulink/Ports & Subsystems/Subsystem', intPath, ...
    'Position', [340 45 480 145], 'BackgroundColor', 'lightBlue');
buildL3ObsIntegrators(intPath);

add_line(p, 'psi_ref/1',               'Observer_Acceleration/1', 'autorouting', 'on');
add_line(p, 'Observer_Integrators/1',  'Observer_Acceleration/2', 'autorouting', 'on');
add_line(p, 'Observer_Integrators/2',  'Observer_Acceleration/3', 'autorouting', 'on');
add_line(p, 'Observer_Acceleration/1', 'Observer_Integrators/1',  'autorouting', 'on');
add_line(p, 'Observer_Integrators/1',  'psi_d/1',                 'autorouting', 'on');
add_line(p, 'Observer_Integrators/2',  'r_d/1',                   'autorouting', 'on');

slx_addAnnotation(p, ...
    sprintf(['【2级子模块】二阶临界阻尼LOS观测器 (LOS_Observer) — 2 个 3 级子模块\n' ...
             '  L3-1 Observer_Acceleration : ṙ_d = ω_n²·ssa(ψ_ref - ψ_d) - 2ω_n·r_d\n' ...
             '  L3-2 Observer_Integrators  : 前向欧拉双积分 + 角速率限幅 ±r_max']), ...
    [20 -80], 'white');
end

function buildL3ObsAccel(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/psi_ref'],  'Port', '1', 'PortDimensions', '1', 'Position', [20 33 50 47]);
add_block('simulink/Ports & Subsystems/In1',  [p '/psi_d'],    'Port', '2', 'PortDimensions', '1', 'Position', [20 83 50 97]);
add_block('simulink/Ports & Subsystems/In1',  [p '/r_d'],      'Port', '3', 'PortDimensions', '1', 'Position', [20 143 50 157]);
add_block('simulink/Ports & Subsystems/Out1', [p '/rate_dot'], 'Port', '1', 'PortDimensions', '1', 'Position', [435 83 465 97]);

add_block('simulink/Math Operations/Sum', [p '/Err_psi'], 'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [95 45 125 85]);
slx_addSSA(p, 'SSA_Obs', [160 45 225 85]);
add_block('simulink/Math Operations/Gain', [p '/Gain_wn2'], 'Gain', 'simParams.guid.wn_obs_sq', 'Position', [265 50 320 80]);
add_block('simulink/Math Operations/Gain', [p '/Gain_2wn'], 'Gain', 'simParams.guid.two_wn_obs', 'Position', [265 135 320 165]);
add_block('simulink/Math Operations/Sum',  [p '/RateDot'],  'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [365 65 395 115]);

add_line(p, 'psi_ref/1',  'Err_psi/1',  'autorouting', 'on');
add_line(p, 'psi_d/1',    'Err_psi/2',  'autorouting', 'on');
add_line(p, 'Err_psi/1',  'SSA_Obs/1');
add_line(p, 'SSA_Obs/1',  'Gain_wn2/1');
add_line(p, 'r_d/1',      'Gain_2wn/1', 'autorouting', 'on');
add_line(p, 'Gain_wn2/1', 'RateDot/1',  'autorouting', 'on');
add_line(p, 'Gain_2wn/1', 'RateDot/2',  'autorouting', 'on');
add_line(p, 'RateDot/1',  'rate_dot/1');

slx_addAnnotation(p, ...
    sprintf('【3级子模块】临界阻尼角加速度 (Observer_Acceleration)\n公式: ṙ_d = ω_n² · ssa(ψ_ref - ψ_d) - 2ω_n · r_d'), ...
    [20 -55], 'lightBlue');
end

function buildL3ObsIntegrators(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/rate_dot'], 'Port', '1', 'PortDimensions', '1', 'Position', [20 63 50 77]);
add_block('simulink/Ports & Subsystems/Out1', [p '/psi_d'],    'Port', '1', 'PortDimensions', '1', 'Position', [340 53 370 67]);
add_block('simulink/Ports & Subsystems/Out1', [p '/r_d'],      'Port', '2', 'PortDimensions', '1', 'Position', [340 113 370 127]);

add_block('simulink/Discrete/Discrete-Time Integrator', [p '/Int_r_d'], ...
    'IntegratorMethod', 'Integration: Forward Euler', 'InitialCondition', '0', ...
    'SampleTime', 'simParams.guid.Ts', 'LimitOutput', 'on', ...
    'UpperSaturationLimit', 'simParams.guid.r_max', 'LowerSaturationLimit', '-simParams.guid.r_max', ...
    'Position', [115 50 160 90]);
add_block('simulink/Discrete/Discrete-Time Integrator', [p '/Int_psi_d'], ...
    'IntegratorMethod', 'Integration: Forward Euler', 'InitialCondition', 'simParams.guid.psi0', ...
    'SampleTime', 'simParams.guid.Ts', 'Position', [230 40 275 80]);

add_line(p, 'rate_dot/1',  'Int_r_d/1');
add_line(p, 'Int_r_d/1',   'Int_psi_d/1', 'autorouting', 'on');
add_line(p, 'Int_psi_d/1', 'psi_d/1');
add_line(p, 'Int_r_d/1',   'r_d/1',       'autorouting', 'on');

slx_addAnnotation(p, ...
    sprintf('【3级子模块】前向欧拉双积分与限幅 (Observer_Integrators)\n公式: r_d[k+1] = sat(r_d + h·ṙ_d, ±r_max),  ψ_d[k+1] = ψ_d + h·r_d'), ...
    [20 -55], 'lightBlue');
end
