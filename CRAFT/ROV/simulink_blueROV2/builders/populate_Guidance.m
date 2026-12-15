function populate_Guidance(subPath, targetL2)
% populate_Guidance  Level-1 Guidance subsystem (L1 -> L2 -> L3 -> L4)
% with Chinese functional tags on every block and detailed formula notes.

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
slx_tag(subPath, '制导系统 (深度+航向)');

add_block('simulink/Ports & Subsystems/In1', [subPath '/eta'], ...
    'Port', '1', 'PortDimensions', '6', 'SampleTime', '-1', 'Position', [30 223 60 237]);
add_block('simulink/Discrete/Zero-Order Hold', [subPath '/ZOH_eta'], ...
    'SampleTime', 'simParams.guid.Ts', 'Position', [95 215 130 245]);
slx_tag([subPath '/ZOH_eta'], '0.05s 离散采样');

add_block('simulink/Ports & Subsystems/Out1', [subPath '/z_d'],    'Port', '1', 'PortDimensions', '1', 'Position', [710 48 740 62]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/zdot_d'], 'Port', '2', 'PortDimensions', '1', 'Position', [710 103 740 117]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/psi_d'],  'Port', '3', 'PortDimensions', '1', 'Position', [710 198 740 212]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/r_d'],    'Port', '4', 'PortDimensions', '1', 'Position', [710 253 740 267]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/y_e'],    'Port', '5', 'PortDimensions', '1', 'Position', [710 313 740 327]);

depthPath = [subPath '/Depth_Reference'];
add_block('simulink/Ports & Subsystems/Subsystem', depthPath, ...
    'Position', [210 35 400 130], 'BackgroundColor', 'lightBlue');
buildDepthReference(depthPath);
slx_tag(depthPath, '① 深度参考轨迹');

alosPath = [subPath '/ALOS_Guidance'];
add_block('simulink/Ports & Subsystems/Subsystem', alosPath, ...
    'Position', [210 180 400 295], 'BackgroundColor', 'lightBlue');
buildALOS(alosPath);
slx_tag(alosPath, '② ALOS航路点制导');

obsPath = [subPath '/LOS_Observer'];
add_block('simulink/Ports & Subsystems/Subsystem', obsPath, ...
    'Position', [475 180 645 275], 'BackgroundColor', 'lightBlue');
buildLOSObserver(obsPath);
slx_tag(obsPath, '③ LOS航向平滑观测器');

add_line(subPath, 'eta/1',             'ZOH_eta/1');
add_line(subPath, 'ZOH_eta/1',         'ALOS_Guidance/1', 'autorouting', 'on');
add_line(subPath, 'Depth_Reference/1', 'z_d/1',           'autorouting', 'on');
add_line(subPath, 'Depth_Reference/2', 'zdot_d/1',        'autorouting', 'on');
add_line(subPath, 'ALOS_Guidance/1',   'LOS_Observer/1',  'autorouting', 'on');
add_line(subPath, 'ALOS_Guidance/2',   'y_e/1',           'autorouting', 'on');
add_line(subPath, 'LOS_Observer/1',    'psi_d/1',         'autorouting', 'on');
add_line(subPath, 'LOS_Observer/2',    'r_d/1',           'autorouting', 'on');

slx_addAnnotation(subPath, ...
    sprintf(['【1级模块】制导系统 (Guidance, 离散采样 Ts = 0.05 s)\n' ...
             '功能: 根据当前位姿 η 生成平滑的期望深度与期望航向，供控制器跟踪。\n' ...
             '分块说明:\n' ...
             '  ① Depth_Reference : 离线梯形速度积分查表 -> 输出平滑深度 z_d(t) 与速率 zdot_d(t)\n' ...
             '  ② ALOS_Guidance   : 航路点切换 + 横向误差 + 蟹角自适应 -> 输出原始航向 ψ_ref 与误差 y_e\n' ...
             '  ③ LOS_Observer    : 二阶临界阻尼平滑滤波 -> 将跳变的 ψ_ref 滤成平滑 ψ_d 与限幅速率 r_d']), ...
    [25 -115], 'lightBlue');
end

% ==============================================================================
% LEVEL-2 (1/3): Depth_Reference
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

slx_tag([p '/Clock_Guid'], '① 离散时钟 t_k (0.05s)');
slx_tag([p '/LUT_z_d'],    '② 期望深度查表 z_d(t)');
slx_tag([p '/LUT_zdot_d'], '③ 期望垂向速度查表 zdot_d(t)');

add_line(p, 'Clock_Guid/1', 'LUT_z_d/1',    'autorouting', 'on');
add_line(p, 'Clock_Guid/1', 'LUT_zdot_d/1', 'autorouting', 'on');
add_line(p, 'LUT_z_d/1',    'z_d/1');
add_line(p, 'LUT_zdot_d/1', 'zdot_d/1');

slx_addAnnotation(p, ...
    sprintf(['【2级子模块】深度参考轨迹 (Depth_Reference)\n' ...
             '功能: 把折线深度指令 (1.4→6.0→2.3 m) 经梯形速度平滑(过渡6s)积分成圆滑曲线，避免下潜冲击。\n' ...
             '分块与公式:\n' ...
             '  ① Clock_Guid : 生成离散仿真时间 t_k = k·h (h = 0.05 s)\n' ...
             '  ② LUT_z_d    : 查表输出平滑期望深度 z_d(t) (m)\n' ...
             '  ③ LUT_zdot_d : 查表输出配套期望下潜速率 zdot_d(t) (m/s)，供深度控制器做前馈']), ...
    [20 -105], 'white');
end

% ==============================================================================
% LEVEL-2 (2/3): ALOS_Guidance -> 3 clean Level-3 sub-modules
% ==============================================================================
function buildALOS(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/eta'],     'Port', '1', 'PortDimensions', '6', 'Position', [25 78 55 92]);
add_block('simulink/Ports & Subsystems/Out1', [p '/psi_ref'], 'Port', '1', 'PortDimensions', '1', 'Position', [770 128 800 142]);
add_block('simulink/Ports & Subsystems/Out1', [p '/y_e'],     'Port', '2', 'PortDimensions', '1', 'Position', [770 218 800 232]);

wmPath = [p '/Waypoint_Manager'];
add_block('simulink/Ports & Subsystems/Subsystem', wmPath, ...
    'Position', [120 145 300 245], 'BackgroundColor', 'lightBlue');
buildL3WaypointManager(wmPath);
slx_tag(wmPath, '① 航路点管理与切换');

pePath = [p '/PathFrame_Error'];
add_block('simulink/Ports & Subsystems/Subsystem', pePath, ...
    'Position', [365 65 535 190], 'BackgroundColor', 'lightBlue');
buildL3PathFrameError(pePath);
slx_tag(pePath, '② 路径坐标系误差计算');

clPath = [p '/Crab_Estimator_And_Law'];
add_block('simulink/Ports & Subsystems/Subsystem', clPath, ...
    'Position', [585 90 735 180], 'BackgroundColor', 'lightBlue');
buildL3CrabLaw(clPath);
slx_tag(clPath, '③ 蟹角估计与航向律');

add_line(p, 'eta/1',              'PathFrame_Error/1',        'autorouting', 'on');
add_line(p, 'Waypoint_Manager/1', 'PathFrame_Error/2',        'autorouting', 'on');
add_line(p, 'Waypoint_Manager/2', 'PathFrame_Error/3',        'autorouting', 'on');
add_line(p, 'PathFrame_Error/1',  'Waypoint_Manager/1',       'autorouting', 'on');
add_line(p, 'Waypoint_Manager/2', 'Crab_Estimator_And_Law/1', 'autorouting', 'on');
add_line(p, 'PathFrame_Error/2',  'Crab_Estimator_And_Law/2', 'autorouting', 'on');
add_line(p, 'Crab_Estimator_And_Law/1', 'psi_ref/1',          'autorouting', 'on');
add_line(p, 'PathFrame_Error/2',        'y_e/1',              'autorouting', 'on');

slx_addAnnotation(p, ...
    sprintf(['【2级子模块】自适应视线制导律 (ALOS_Guidance, Fossen 2023)\n' ...
             '功能: 以多段直线航路点为目标，计算偏离航线的横向误差并在线补偿海流侧漂，输出目标航向角 ψ_ref。\n' ...
             '分块与公式:\n' ...
             '  ① Waypoint_Manager       : 记住当前航段号 k，到达切换半径 (d_k - x_e < 1.5m) 自动切到下一段\n' ...
             '  ② PathFrame_Error        : [x_e; y_e] = R₂(π_h)^T · ([N; E] - p_k)，算沿轨距离与横向误差\n' ...
             '  ③ Crab_Estimator_And_Law : ψ_ref = π_h - β̂ - atan(y_e/Δ_h)，用 β̂ 顶流消静差']), ...
    [20 -115], 'white');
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
    'Outputs', '[2 1 1]', 'Position', [345 40 350 140]);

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

slx_tag([p '/SegTable'],  '① 航段总表[xk;yk;πh;d]');
slx_tag([p '/State_k'],   '② 当前航段号 k (初值1)');
slx_tag([p '/Sel_Seg'],   '③ 按列号k取当前航段');
slx_tag([p '/Demux_Seg'], '④ 拆为起点/航向/段长');
slx_tag([p '/RemDist'],   '⑤ 剩余距离 d - x_e');
slx_tag([p '/R_switch'],  '⑥ 切换半径 1.5m');
slx_tag([p '/Cmp_Dist'],  '⑥ 剩余距离 < 1.5m?');
slx_tag([p '/nWpt'],      '⑦ 总航路点数 5');
slx_tag([p '/Cmp_k'],     '⑦ k < 5 (未到终点)?');
slx_tag([p '/And_Sw'],    '⑧ 两条件同时满足');
slx_tag([p '/Bool2Dbl'],  '⑧ 逻辑转数字 0/1');
slx_tag([p '/Inc_k'],     '⑨ 切换: k = k + 1');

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
             '功能: 记住 ROV 正在走第 k 段航线，输出该段起点 p_k 与航向角 π_h；快到达终点时自动切下一段。\n' ...
             '分块与公式对照:\n' ...
             '  ①~④ 航段查表: [x_k; y_k; π_h; d_k] = SegTable(:, k)，k 存在 Unit Delay (初值=1)\n' ...
             '  ⑤~⑥ 到达判据: 剩余距离 d_k - x_e < R_switch (1.5 m)\n' ...
             '  ⑦~⑧ 边界保护: 且 k < N_wpt (5)，防止越界，逻辑与结果转为 0 或 1\n' ...
             '  ⑨   航段切换: k[下一拍] = k + double(条件成立)\n' ...
             '输入: x_e (沿轨已走距离, m)   输出: p_k (本段起点 [xk;yk], m),  pi_h (本段方向角, rad)']), ...
    [20 -145], 'lightBlue');
end

% --- L3-2: PathFrame_Error ---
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

add_block('simulink/Signal Routing/Demux', [p '/Demux_xeye'], 'Outputs', '2', 'Position', [445 65 450 145]);

slx_tag([p '/Sel_NE'],     '① 取北东坐标 [N;E]');
slx_tag([p '/PosErr'],     '② 相对起点 Δp=p-p_k');
slx_tag(rot2Path,          '③ 二维矩阵旋转 R₂^T·Δp');
slx_tag([p '/Demux_xeye'], '④ 拆为沿轨x_e与横向y_e');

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
             '功能: 把 ROV 当前位置投影到航线坐标系，算出“沿航线走了多远 x_e”和“偏离航线多远 y_e”。\n' ...
             '分块与公式:\n' ...
             '  ①② 位置差: Δp = [N - x_k; E - y_k]\n' ...
             '  ③④ 矩阵旋转: [x_e; y_e] = R₂(π_h)^T · Δp']), ...
    [20 -105], 'lightBlue');
end

% --- L4: PathFrame_Rotation_2D ---
function buildL4PathRot2D(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/dp'],    'Port', '1', 'PortDimensions', '2', 'Position', [20 43 50 57]);
add_block('simulink/Ports & Subsystems/In1',  [p '/pi_h'],  'Port', '2', 'PortDimensions', '1', 'Position', [20 133 50 147]);
add_block('simulink/Ports & Subsystems/Out1', [p '/xe_ye'], 'Port', '1', 'PortDimensions', '2', 'Position', [450 83 480 97]);

add_block('simulink/Math Operations/Trigonometric Function', [p '/sc_pih'], 'Operator', 'sincos', 'Position', [90 120 125 160]);
add_block('simulink/Math Operations/Unary Minus', [p '/neg_sin'], 'Position', [165 100 195 126]);
add_block('simulink/Signal Routing/Mux', [p '/Mux_R2T'], 'Inputs', '4', 'Position', [235 90 240 175]);
add_block('simulink/Math Operations/Reshape', [p '/R2T'], 'OutputDimensionality', 'Customize', 'OutputDimensions', '[2, 2]', 'Position', [275 117 315 147]);
add_block('simulink/Math Operations/Product', [p '/MatMul'], 'Inputs', '**', 'Multiplication', 'Matrix(*)', 'Position', [365 65 405 115]);

slx_tag([p '/sc_pih'],  '① sin/cos(π_h)');
slx_tag([p '/neg_sin'], '② 取负 -sin(π_h)');
slx_tag([p '/R2T'],     '③ 组装 2×2 旋转矩阵');
slx_tag([p '/MatMul'],  '④ 矩阵乘 R₂^T·Δp');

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
    sprintf(['【4级数学子模块】二维路径旋转矩阵 (PathFrame_Rotation_2D)\n' ...
             '公式: [x_e; y_e] = [cos(π_h), sin(π_h); -sin(π_h), cos(π_h)] · Δp']), ...
    [20 -65], 'lightBlue');
end

% --- L3-3: Crab_Estimator_And_Law ---
function buildL3CrabLaw(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/pi_h'],    'Port', '1', 'PortDimensions', '1', 'Position', [20 43 50 57]);
add_block('simulink/Ports & Subsystems/In1',  [p '/y_e'],     'Port', '2', 'PortDimensions', '1', 'Position', [20 133 50 147]);
add_block('simulink/Ports & Subsystems/Out1', [p '/psi_ref'], 'Port', '1', 'PortDimensions', '1', 'Position', [450 83 480 97]);

crabPath = [p '/Crab_Angle_Adaptation'];
add_block('simulink/Ports & Subsystems/Subsystem', crabPath, ...
    'Position', [130 90 285 150], 'BackgroundColor', 'lightBlue');
buildL4CrabAdaptation(crabPath);

add_block('simulink/Math Operations/Gain', [p '/Inv_Delta'], 'Gain', '1 / simParams.guid.Delta_h', 'Position', [130 180 185 210]);
add_block('simulink/Math Operations/Trigonometric Function', [p '/Atan_ye'], 'Operator', 'atan', 'Position', [225 180 265 210]);
add_block('simulink/Math Operations/Sum', [p '/Sum_psiref'], 'IconShape', 'rectangular', 'Inputs', '+--', 'Position', [355 60 385 120]);

slx_tag(crabPath,          '① 蟹角自适应估计 β̂');
slx_tag([p '/Inv_Delta'],  '② 除以视线距离 y_e/Δ_h');
slx_tag([p '/Atan_ye'],    '③ 反正切瞄准角 atan');
slx_tag([p '/Sum_psiref'], '④ 合成 ψ_ref=π_h-β̂-atan');

add_line(p, 'y_e/1',                   'Crab_Angle_Adaptation/1', 'autorouting', 'on');
add_line(p, 'y_e/1',                   'Inv_Delta/1',             'autorouting', 'on');
add_line(p, 'Inv_Delta/1',             'Atan_ye/1');
add_line(p, 'pi_h/1',                  'Sum_psiref/1',            'autorouting', 'on');
add_line(p, 'Crab_Angle_Adaptation/1', 'Sum_psiref/2',            'autorouting', 'on');
add_line(p, 'Atan_ye/1',               'Sum_psiref/3',            'autorouting', 'on');
add_line(p, 'Sum_psiref/1',            'psi_ref/1');

slx_addAnnotation(p, ...
    sprintf(['【3级子模块】ALOS 航向律合成 (Crab_Estimator_And_Law)\n' ...
             '功能: 把航段方向 π_h 减去蟹角估计 β̂（顶侧流）再减去瞄准纠偏角，得到目标航向 ψ_ref。\n' ...
             '分块与公式:\n' ...
             '  ①   蟹角估计 β̂ (消除海流侧漂稳态误差)\n' ...
             '  ②③ 视线纠偏角 atan(y_e / Δ_h),  Δ_h = 3 m\n' ...
             '  ④   总公式: ψ_ref = π_h - β̂ - atan(y_e / Δ_h)']), ...
    [20 -115], 'lightBlue');
end

% --- L4: Crab_Angle_Adaptation ---
function buildL4CrabAdaptation(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/y_e'],      'Port', '1', 'PortDimensions', '1', 'Position', [20 53 50 67]);
add_block('simulink/Ports & Subsystems/Out1', [p '/beta_hat'], 'Port', '1', 'PortDimensions', '1', 'Position', [370 63 400 77]);

add_block('simulink/Sources/Constant', [p '/Delta_h'], 'Value', 'simParams.guid.Delta_h', 'Position', [35 110 95 135]);
add_block('simulink/Math Operations/Math Function', [p '/Hypot_Den'], 'Operator', 'hypot', 'Position', [135 80 175 120]);
add_block('simulink/Math Operations/Product', [p '/ye_div_den'], 'Inputs', '*/', 'Position', [215 50 245 90]);
add_block('simulink/Discrete/Discrete-Time Integrator', [p '/Int_beta_hat'], ...
    'IntegratorMethod', 'Integration: Forward Euler', 'Gainval', 'simParams.guid.gamma_h * simParams.guid.Delta_h', ...
    'InitialCondition', '0', 'SampleTime', 'simParams.guid.Ts', 'Position', [285 50 325 90]);

slx_tag([p '/Delta_h'],      '① 前视距离 Δ_h=3m');
slx_tag([p '/Hypot_Den'],    '② 模长 √(Δ_h²+y_e²)');
slx_tag([p '/ye_div_den'],   '③ 归一化误差');
slx_tag([p '/Int_beta_hat'], '④ 前向欧拉积分得 β̂');

add_line(p, 'y_e/1',         'Hypot_Den/1',   'autorouting', 'on');
add_line(p, 'Delta_h/1',     'Hypot_Den/2',   'autorouting', 'on');
add_line(p, 'y_e/1',         'ye_div_den/1',  'autorouting', 'on');
add_line(p, 'Hypot_Den/1',   'ye_div_den/2',  'autorouting', 'on');
add_line(p, 'ye_div_den/1',  'Int_beta_hat/1');
add_line(p, 'Int_beta_hat/1','beta_hat/1');

slx_addAnnotation(p, ...
    sprintf(['【4级数学子模块】蟹角自适应更新律 (Crab_Angle_Adaptation)\n' ...
             '功能: 只要横向误差 y_e ≠ 0 就缓慢积分累加 β̂，直至顶住侧流、y_e 归零。\n' ...
             '公式: β̂[k+1] = β̂[k] + h · γ_h · Δ_h · y_e / √(Δ_h² + y_e²)']), ...
    [20 -85], 'lightBlue');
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
add_block('simulink/Ports & Subsystems/Subsystem', accPath, 'Position', [120 45 280 145], 'BackgroundColor', 'lightBlue');
buildL3ObsAccel(accPath);
slx_tag(accPath, '① 临界阻尼角加速度');

intPath = [p '/Observer_Integrators'];
add_block('simulink/Ports & Subsystems/Subsystem', intPath, 'Position', [340 45 480 145], 'BackgroundColor', 'lightBlue');
buildL3ObsIntegrators(intPath);
slx_tag(intPath, '② 离散双积分与限幅');

add_line(p, 'psi_ref/1',               'Observer_Acceleration/1', 'autorouting', 'on');
add_line(p, 'Observer_Integrators/1',  'Observer_Acceleration/2', 'autorouting', 'on');
add_line(p, 'Observer_Integrators/2',  'Observer_Acceleration/3', 'autorouting', 'on');
add_line(p, 'Observer_Acceleration/1', 'Observer_Integrators/1',  'autorouting', 'on');
add_line(p, 'Observer_Integrators/1',  'psi_d/1',                 'autorouting', 'on');
add_line(p, 'Observer_Integrators/2',  'r_d/1',                   'autorouting', 'on');

slx_addAnnotation(p, ...
    sprintf(['【2级子模块】二阶临界阻尼 LOS 观测器 (LOS_Observer)\n' ...
             '功能: 把航路点切换时突变的航向指令 ψ_ref 在线滤成无超调的平滑航向 ψ_d 与限幅角速率 r_d。\n' ...
             '分块与公式 (ω_n = K_f + √K_f):\n' ...
             '  ① Observer_Acceleration : ṙ_d = ω_n²·ssa(ψ_ref - ψ_d) - 2ω_n·r_d\n' ...
             '  ② Observer_Integrators  : r_d[k+1] = sat(r_d + h·ṙ_d, ±30°/s),  ψ_d[k+1] = ψ_d + h·r_d']), ...
    [20 -110], 'white');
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

slx_tag([p '/Err_psi'],  '① 航向差 ψ_ref-ψ_d');
slx_tag([p '/SSA_Obs'],  '② 折回[-π,π)防绕圈');
slx_tag([p '/Gain_wn2'], '③ 弹性项 ω_n²·e');
slx_tag([p '/Gain_2wn'], '④ 阻尼项 2ω_n·r_d');
slx_tag([p '/RateDot'],  '⑤ 角加速度 ṙ_d');

add_line(p, 'psi_ref/1',  'Err_psi/1',  'autorouting', 'on');
add_line(p, 'psi_d/1',    'Err_psi/2',  'autorouting', 'on');
add_line(p, 'Err_psi/1',  'SSA_Obs/1');
add_line(p, 'SSA_Obs/1',  'Gain_wn2/1');
add_line(p, 'r_d/1',      'Gain_2wn/1', 'autorouting', 'on');
add_line(p, 'Gain_wn2/1', 'RateDot/1',  'autorouting', 'on');
add_line(p, 'Gain_2wn/1', 'RateDot/2',  'autorouting', 'on');
add_line(p, 'RateDot/1',  'rate_dot/1');

slx_addAnnotation(p, ...
    sprintf(['【3级子模块】临界阻尼角加速度 (Observer_Acceleration)\n' ...
             '功能: 由二阶临界阻尼传递函数 ω_n²/(s+ω_n)² 导出，计算当前拍的期望转向角加速度。\n' ...
             '公式: ①~⑤ ṙ_d = ω_n² · ssa(ψ_ref - ψ_d) - 2ω_n · r_d']), ...
    [20 -85], 'lightBlue');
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

slx_tag([p '/Int_r_d'],   '① 积分得 r_d (限幅±30°/s)');
slx_tag([p '/Int_psi_d'], '② 积分得平滑航向 ψ_d');

add_line(p, 'rate_dot/1',  'Int_r_d/1');
add_line(p, 'Int_r_d/1',   'Int_psi_d/1', 'autorouting', 'on');
add_line(p, 'Int_psi_d/1', 'psi_d/1');
add_line(p, 'Int_r_d/1',   'r_d/1',       'autorouting', 'on');

slx_addAnnotation(p, ...
    sprintf(['【3级子模块】前向欧拉双积分与限幅 (Observer_Integrators)\n' ...
             '功能: 对角加速度 ṙ_d 做两级离散前向欧拉积分，并把期望转向角速率限制在 ±30°/s 内。\n' ...
             '公式: ① r_d[k+1] = sat(r_d + h·ṙ_d, ±r_max)   ② ψ_d[k+1] = ψ_d + h·r_d']), ...
    [20 -85], 'lightBlue');
end
