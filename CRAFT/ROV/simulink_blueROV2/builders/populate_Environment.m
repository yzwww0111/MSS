function populate_Environment(subPath, targetL2)
% populate_Environment  Level-1 Environment subsystem (L1 -> L2 -> L3 -> L4)
% with Chinese functional tags on every block and detailed formula notes.

if nargin >= 2 && ~isempty(targetL2)
    switch targetL2
        case 'Ocean_Current',             buildOceanCurrent(subPath);
        case 'Wave_Encounter_Kinematics', buildWaveKinematics(subPath);
        case 'Wave_Force_1stOrder_RAO',   buildWaveForce1stOrder(subPath);
        case 'Wave_Drift_2ndOrder_RAO',   buildWaveDrift2ndOrder(subPath);
        otherwise
            error('populate_Environment:UnknownL2', 'Unknown Level-2 module: %s', targetL2);
    end
    return;
end

slx_clearSubsystem(subPath);
slx_tag(subPath, '海洋环境 (海流+波浪)');

add_block('simulink/Ports & Subsystems/In1',  [subPath '/eta'],       'Port', '1', 'PortDimensions', '6', 'SampleTime', '-1', 'Position', [25 113 55 127]);
add_block('simulink/Ports & Subsystems/In1',  [subPath '/nu'],        'Port', '2', 'PortDimensions', '6', 'SampleTime', '-1', 'Position', [25 253 55 267]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/nu_c'],      'Port', '1', 'PortDimensions', '6', 'Position', [740 53 770 67]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/nu_c_dot'],  'Port', '2', 'PortDimensions', '6', 'Position', [740 113 770 127]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/tau_wave1'], 'Port', '3', 'PortDimensions', '6', 'Position', [740 228 770 242]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/tau_wave2'], 'Port', '4', 'PortDimensions', '6', 'Position', [740 368 770 382]);

currPath = [subPath '/Ocean_Current'];
kinPath  = [subPath '/Wave_Encounter_Kinematics'];
f1Path   = [subPath '/Wave_Force_1stOrder_RAO'];
f2Path   = [subPath '/Wave_Drift_2ndOrder_RAO'];

add_block('simulink/Ports & Subsystems/Subsystem', currPath, 'Position', [175 40 390 140], 'BackgroundColor', 'cyan');
add_block('simulink/Ports & Subsystems/Subsystem', kinPath,  'Position', [175 190 390 385], 'BackgroundColor', 'yellow');
add_block('simulink/Ports & Subsystems/Subsystem', f1Path,   'Position', [475 180 680 290], 'BackgroundColor', 'yellow');
add_block('simulink/Ports & Subsystems/Subsystem', f2Path,   'Position', [475 325 680 420], 'BackgroundColor', 'yellow');

buildOceanCurrent(currPath);
buildWaveKinematics(kinPath);
buildWaveForce1stOrder(f1Path);
buildWaveDrift2ndOrder(f2Path);

slx_tag(currPath, '① 3D海流变换(连续)');
slx_tag(kinPath,  '② 波浪遭遇运动学(0.1s)');
slx_tag(f1Path,   '③ 一阶波浪力RAO(0.1s)');
slx_tag(f2Path,   '④ 二阶平均漂移力(0.1s)');

add_line(subPath, 'eta/1', 'Ocean_Current/1',             'autorouting', 'on');
add_line(subPath, 'nu/1',  'Ocean_Current/2',             'autorouting', 'on');
add_line(subPath, 'eta/1', 'Wave_Encounter_Kinematics/1', 'autorouting', 'on');
add_line(subPath, 'nu/1',  'Wave_Encounter_Kinematics/2', 'autorouting', 'on');
add_line(subPath, 'Ocean_Current/1', 'nu_c/1',     'autorouting', 'on');
add_line(subPath, 'Ocean_Current/2', 'nu_c_dot/1', 'autorouting', 'on');
add_line(subPath, 'Wave_Encounter_Kinematics/1', 'Wave_Force_1stOrder_RAO/1', 'autorouting', 'on');
add_line(subPath, 'Wave_Encounter_Kinematics/2', 'Wave_Force_1stOrder_RAO/2', 'autorouting', 'on');
add_line(subPath, 'Wave_Encounter_Kinematics/4', 'Wave_Force_1stOrder_RAO/3', 'autorouting', 'on');
add_line(subPath, 'Wave_Encounter_Kinematics/5', 'Wave_Force_1stOrder_RAO/4', 'autorouting', 'on');
add_line(subPath, 'Wave_Encounter_Kinematics/1', 'Wave_Drift_2ndOrder_RAO/1', 'autorouting', 'on');
add_line(subPath, 'Wave_Encounter_Kinematics/3', 'Wave_Drift_2ndOrder_RAO/2', 'autorouting', 'on');
add_line(subPath, 'Wave_Force_1stOrder_RAO/1', 'tau_wave1/1', 'autorouting', 'on');
add_line(subPath, 'Wave_Drift_2ndOrder_RAO/1', 'tau_wave2/1', 'autorouting', 'on');

slx_addAnnotation(subPath, ...
    sprintf(['【1级模块】海洋环境与波浪干扰 (Environment)\n' ...
             '功能: 计算体坐标系海流速度/表观加速度，以及多向不规则波浪产生的一阶波浪力与二阶慢漂力。\n' ...
             '分块说明:\n' ...
             '  ① Ocean_Current             (连续)  : 把地球系 3D 恒定海流投影到艇体坐标系 (ν_c, ν̇_c)\n' ...
             '  ② Wave_Encounter_Kinematics (0.10s) : 算多普勒遭遇频率 Ω_e、梯形相位 Φ 与深水衰减 att₁/att₂\n' ...
             '  ③ Wave_Force_1stOrder_RAO   (0.10s) : 6自由度 2D 矩阵插值合成一阶交变波浪力 τ_wave1\n' ...
             '  ④ Wave_Drift_2ndOrder_RAO   (0.10s) : [1,2,6]轴 2D 矩阵插值合成二阶平均漂移力 τ_wave2']), ...
    [25 -125], 'cyan');
end

% ==============================================================================
% LEVEL-2 (1/4): Ocean_Current
% ==============================================================================
function buildOceanCurrent(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/eta'],      'Port', '1', 'PortDimensions', '6', 'Position', [20 68 50 82]);
add_block('simulink/Ports & Subsystems/In1',  [p '/nu'],       'Port', '2', 'PortDimensions', '6', 'Position', [20 173 50 187]);
add_block('simulink/Ports & Subsystems/Out1', [p '/nu_c'],     'Port', '1', 'PortDimensions', '6', 'Position', [520 58 550 72]);
add_block('simulink/Ports & Subsystems/Out1', [p '/nu_c_dot'], 'Port', '2', 'PortDimensions', '6', 'Position', [520 158 550 172]);

c1 = [p '/NED_To_Body_Current'];
c2 = [p '/Coriolis_Current_Rate'];
add_block('simulink/Ports & Subsystems/Subsystem', c1, 'Position', [115 35 280 115], 'BackgroundColor', 'cyan');
add_block('simulink/Ports & Subsystems/Subsystem', c2, 'Position', [320 120 480 205], 'BackgroundColor', 'cyan');
buildL3NEDToBodyCurr(c1);
buildL3CoriolisCurrRate(c2);
slx_tag(c1, '① 海流NED→体坐标系投影');
slx_tag(c2, '② 海流体坐标表观加速度');

add_line(p, 'eta/1',                 'NED_To_Body_Current/1');
add_line(p, 'NED_To_Body_Current/1', 'nu_c/1',                  'autorouting', 'on');
add_line(p, 'NED_To_Body_Current/2', 'Coriolis_Current_Rate/1', 'autorouting', 'on');
add_line(p, 'nu/1',                  'Coriolis_Current_Rate/2', 'autorouting', 'on');
add_line(p, 'Coriolis_Current_Rate/1','nu_c_dot/1');

slx_addAnnotation(p, ...
    sprintf(['【2级子模块】三维不可旋海流变换 (Ocean_Current, 连续时间)\n' ...
             '功能: 虽然地球系海流 v_c^n 恒定，但艇体旋转时在体坐标系下海流分量会变化，需同步算 ν_c 与 ν̇_c。\n' ...
             '分块与公式:\n' ...
             '  ① NED_To_Body_Current   : v_c^b = R(φ,θ,ψ)^T·v_c^n,  ν_c = [v_c^b; 0₃]\n' ...
             '  ② Coriolis_Current_Rate : ν̇_c = [-S(ν₂)·v_c^b; 0₃] = [v_c^b × ν₂; 0₃]']), ...
    [20 -105], 'white');
end

function buildL3NEDToBodyCurr(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/eta'],   'Port', '1', 'PortDimensions', '6', 'Position', [20 53 50 67]);
add_block('simulink/Ports & Subsystems/Out1', [p '/nu_c'],  'Port', '1', 'PortDimensions', '6', 'Position', [545 68 575 82]);
add_block('simulink/Ports & Subsystems/Out1', [p '/v_c_b'], 'Port', '2', 'PortDimensions', '3', 'Position', [545 128 575 142]);

add_block('simulink/Signal Routing/Selector', [p '/Sel_att'], 'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[4 5 6]', 'Position', [85 45 125 75]);
slx_addRzyx(p, 'Rzyx_Curr', [160 35 230 85]);
add_block('simulink/Math Operations/Math Function', [p '/R_trans'], 'Operator', 'transpose', 'Position', [260 45 295 75]);
add_block('simulink/Sources/Constant', [p '/v_c_n'], 'Value', 'simParams.curr.v_c_n', 'Position', [235 100 325 125]);
add_block('simulink/Math Operations/Product', [p '/v_c_b_mul'], 'Inputs', '**', 'Multiplication', 'Matrix(*)', 'Position', [355 50 395 100]);
add_block('simulink/Sources/Constant', [p '/Zero3'], 'Value', 'zeros(3,1)', 'Position', [355 120 415 145]);
add_block('simulink/Signal Routing/Mux', [p '/Mux_nuc'], 'Inputs', '2', 'Position', [475 50 480 100]);

slx_tag([p '/Sel_att'],   '① 提取姿态 [φ;θ;ψ]');
slx_tag([p '/R_trans'],   '② 转置 R^T (NED→BODY)');
slx_tag([p '/v_c_n'],     '③ 地球系恒定海流 v_c^n');
slx_tag([p '/v_c_b_mul'], '④ 矩阵乘 R^T·v_c^n');
slx_tag([p '/Mux_nuc'],   '⑤ 补3个0得6维ν_c');

add_line(p, 'eta/1',       'Sel_att/1');
add_line(p, 'Sel_att/1',   'Rzyx_Curr/1');
add_line(p, 'Rzyx_Curr/1', 'R_trans/1');
add_line(p, 'R_trans/1',   'v_c_b_mul/1', 'autorouting', 'on');
add_line(p, 'v_c_n/1',     'v_c_b_mul/2', 'autorouting', 'on');
add_line(p, 'v_c_b_mul/1', 'Mux_nuc/1',   'autorouting', 'on');
add_line(p, 'Zero3/1',     'Mux_nuc/2',   'autorouting', 'on');
add_line(p, 'Mux_nuc/1',   'nu_c/1');
add_line(p, 'v_c_b_mul/1', 'v_c_b/1',     'autorouting', 'on');

slx_addAnnotation(p, ...
    sprintf(['【3级子模块】NED→体坐标系海流投影 (NED_To_Body_Current)\n' ...
             '公式: ①~④ v_c^b = R(φ,θ,ψ)^T · v_c^n   ⑤ ν_c = [v_c^b; 0₃ₓ₁]']), ...
    [20 -65], 'lightBlue');
end

function buildL3CoriolisCurrRate(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/v_c_b'],    'Port', '1', 'PortDimensions', '3', 'Position', [20 43 50 57]);
add_block('simulink/Ports & Subsystems/In1',  [p '/nu'],       'Port', '2', 'PortDimensions', '6', 'Position', [20 113 50 127]);
add_block('simulink/Ports & Subsystems/Out1', [p '/nu_c_dot'], 'Port', '1', 'PortDimensions', '6', 'Position', [385 68 415 82]);

add_block('simulink/Signal Routing/Selector', [p '/Sel_nu2'], 'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[4 5 6]', 'Position', [85 105 125 135]);
slx_addCross3(p, 'Cross_vcb_nu2', [170 40 245 95]);
add_block('simulink/Sources/Constant', [p '/Zero3'], 'Value', 'zeros(3,1)', 'Position', [180 120 240 145]);
add_block('simulink/Signal Routing/Mux', [p '/Mux_nucdot'], 'Inputs', '2', 'Position', [310 50 315 100]);

slx_tag([p '/Sel_nu2'],    '① 提取角速度 ν₂=[p;q;r]');
slx_tag([p '/Mux_nucdot'], '② 补3个0得6维ν̇_c');

add_line(p, 'nu/1',           'Sel_nu2/1');
add_line(p, 'v_c_b/1',        'Cross_vcb_nu2/1', 'autorouting', 'on');
add_line(p, 'Sel_nu2/1',      'Cross_vcb_nu2/2', 'autorouting', 'on');
add_line(p, 'Cross_vcb_nu2/1','Mux_nucdot/1',    'autorouting', 'on');
add_line(p, 'Zero3/1',        'Mux_nucdot/2',    'autorouting', 'on');
add_line(p, 'Mux_nucdot/1',   'nu_c_dot/1');

slx_addAnnotation(p, ...
    sprintf(['【3级子模块】海流体坐标系表观加速度 (Coriolis_Current_Rate)\n' ...
             '公式: 对 v_c^b = R^T·v_c^n 求导(v̇_c^n=0)得 v̇_c^b = -S(ν₂)·v_c^b = v_c^b × ν₂']), ...
    [20 -65], 'lightBlue');
end

% ==============================================================================
% LEVEL-2 (2/4): Wave_Encounter_Kinematics
% ==============================================================================
function buildWaveKinematics(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/eta'], 'Port', '1', 'PortDimensions', '6', 'Position', [20 88 50 102]);
add_block('simulink/Ports & Subsystems/In1',  [p '/nu'],  'Port', '2', 'PortDimensions', '6', 'Position', [20 183 50 197]);
add_block('simulink/Discrete/Zero-Order Hold',[p '/ZOH_eta'], 'SampleTime', 'simParams.wave.Ts', 'Position', [80 80 115 110]);
add_block('simulink/Discrete/Zero-Order Hold',[p '/ZOH_nu'],  'SampleTime', 'simParams.wave.Ts', 'Position', [80 175 115 205]);
slx_tag([p '/ZOH_eta'], '0.10s采样');
slx_tag([p '/ZOH_nu'],  '0.10s采样');

add_block('simulink/Ports & Subsystems/Out1', [p '/beta_RAO'],  'Port', '1', 'Position', [650 53 680 67]);
add_block('simulink/Ports & Subsystems/Out1', [p '/att1_grid'], 'Port', '2', 'Position', [650 233 680 247]);
add_block('simulink/Ports & Subsystems/Out1', [p '/att2_grid'], 'Port', '3', 'Position', [650 283 680 297]);
add_block('simulink/Ports & Subsystems/Out1', [p '/cosPhase'],  'Port', '4', 'Position', [650 118 680 132]);
add_block('simulink/Ports & Subsystems/Out1', [p '/sinPhase'],  'Port', '5', 'Position', [650 168 680 182]);

w1 = [p '/GroundSpeed_And_Direction'];
w2 = [p '/Encounter_Phase_Integrator'];
w3 = [p '/Depth_Attenuation'];
add_block('simulink/Ports & Subsystems/Subsystem', w1, 'Position', [175 75 355 185], 'BackgroundColor', 'yellow');
add_block('simulink/Ports & Subsystems/Subsystem', w2, 'Position', [420 95 600 195], 'BackgroundColor', 'yellow');
add_block('simulink/Ports & Subsystems/Subsystem', w3, 'Position', [420 220 600 305], 'BackgroundColor', 'yellow');
buildL3GroundSpeedDir(w1);
buildL3EncounterPhase(w2);
buildL3DepthAttenuation(w3);

slx_tag(w1, '① 对地航速U与相对浪向');
slx_tag(w2, '② 遭遇频率与梯形相位积分');
slx_tag(w3, '③ 深水波指数深度衰减');

add_line(p, 'eta/1',     'ZOH_eta/1');
add_line(p, 'nu/1',      'ZOH_nu/1');
add_line(p, 'ZOH_eta/1', 'GroundSpeed_And_Direction/1', 'autorouting', 'on');
add_line(p, 'ZOH_nu/1',  'GroundSpeed_And_Direction/2', 'autorouting', 'on');
add_line(p, 'ZOH_eta/1', 'Depth_Attenuation/1',         'autorouting', 'on');
add_line(p, 'GroundSpeed_And_Direction/1', 'Encounter_Phase_Integrator/1', 'autorouting', 'on');
add_line(p, 'GroundSpeed_And_Direction/2', 'Encounter_Phase_Integrator/2', 'autorouting', 'on');
add_line(p, 'GroundSpeed_And_Direction/2', 'beta_RAO/1',                   'autorouting', 'on');
add_line(p, 'Encounter_Phase_Integrator/1','cosPhase/1',                   'autorouting', 'on');
add_line(p, 'Encounter_Phase_Integrator/2','sinPhase/1',                   'autorouting', 'on');
add_line(p, 'Depth_Attenuation/1',         'att1_grid/1',                  'autorouting', 'on');
add_line(p, 'Depth_Attenuation/2',         'att2_grid/1',                  'autorouting', 'on');

slx_addAnnotation(p, ...
    sprintf(['【2级子模块】波浪遭遇运动学与深度衰减 (Wave_Encounter_Kinematics, Ts = 0.10 s)\n' ...
             '功能: 为 100 频率 × 24 方向的多向波浪计算相对浪向、多普勒遭遇相位与下潜后的水深衰减。\n' ...
             '分块与公式:\n' ...
             '  ① GroundSpeed_And_Direction  : U = [cosψ,sinψ]·R(1:2,:)·ν₁,  β_RAO = mod(β_wave-ψ+μ, 2π)\n' ...
             '  ② Encounter_Phase_Integrator : Ω_e = Ω - k·U·cos(β_RAO),  Φ[m] = Φ[m-1] + (Ts/2)(Ω_e[m-1]+Ω_e[m])\n' ...
             '  ③ Depth_Attenuation          : att₁ = exp(-k·max(z - z_ref, 0)),  att₂ = att₁²']), ...
    [20 -115], 'white');
end

function buildL3GroundSpeedDir(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/eta'],      'Port', '1', 'PortDimensions', '6', 'Position', [20 83 50 97]);
add_block('simulink/Ports & Subsystems/In1',  [p '/nu'],       'Port', '2', 'PortDimensions', '6', 'Position', [20 183 50 197]);
add_block('simulink/Ports & Subsystems/Out1', [p '/U'],        'Port', '1', 'PortDimensions', '1', 'Position', [490 93 520 107]);
add_block('simulink/Ports & Subsystems/Out1', [p '/beta_RAO'], 'Port', '2', 'Position', [490 253 520 267]);

add_block('simulink/Signal Routing/Selector', [p '/Sel_att'], 'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[4 5 6]', 'Position', [90 45 130 75]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_psi'], 'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', 'IndexOptions', 'Index vector (dialog)', 'Indices', '6', 'Position', [90 110 130 140]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_nu1'], 'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[1 2 3]', 'Position', [90 175 130 205]);

slx_addRzyx(p, 'Rzyx_Wave', [165 40 235 85]);
add_block('simulink/Math Operations/Product', [p '/v_ned'], 'Inputs', '**', 'Multiplication', 'Matrix(*)', 'Position', [270 55 305 100]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_vNE'], 'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '3', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[1 2]', 'Position', [335 60 370 95]);
add_block('simulink/Math Operations/Trigonometric Function', [p '/sc_psi'], 'Operator', 'sincos', 'Position', [180 115 215 155]);
add_block('simulink/Signal Routing/Mux', [p '/Mux_cs'], 'Inputs', '2', 'Position', [335 115 340 155]);
add_block('simulink/Math Operations/Dot Product', [p '/Dot_U'], 'Position', [405 80 440 120]);

add_block('simulink/Sources/Constant', [p '/Beta_Wave'], 'Value', 'simParams.wave.beta_wave', 'Position', [150 215 240 240]);
add_block('simulink/Math Operations/Sum', [p '/Beta_Rel'], 'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [270 215 300 255]);
add_block('simulink/Sources/Constant', [p '/Mu_Row'], 'Value', 'simParams.wave.mu', 'VectorParams1D', 'off', 'Position', [210 270 300 295]);
add_block('simulink/Math Operations/Sum', [p '/Beta_Plus_Mu'], 'IconShape', 'rectangular', 'Inputs', '++', 'Position', [340 230 370 270]);
add_block('simulink/Sources/Constant', [p '/TwoPi'], 'Value', '2*pi', 'Position', [335 285 375 310]);
add_block('simulink/Math Operations/Math Function', [p '/Beta_RAO_mod'], 'Operator', 'mod', 'Position', [410 240 450 285]);

slx_tag([p '/v_ned'],        '① 地球系速度 R·ν₁');
slx_tag([p '/Dot_U'],        '② 投影到船头方向得 U');
slx_tag([p '/Beta_Rel'],     '③ 相对主浪向 β_wave-ψ');
slx_tag([p '/Beta_Plus_Mu'], '④ 加24个方向分布角 μ');
slx_tag([p '/Beta_RAO_mod'], '⑤ 取模到 [0, 2π)');

add_line(p, 'eta/1', 'Sel_att/1', 'autorouting', 'on');
add_line(p, 'eta/1', 'Sel_psi/1', 'autorouting', 'on');
add_line(p, 'nu/1',  'Sel_nu1/1');
add_line(p, 'Sel_att/1', 'Rzyx_Wave/1');
add_line(p, 'Rzyx_Wave/1', 'v_ned/1', 'autorouting', 'on');
add_line(p, 'Sel_nu1/1',   'v_ned/2', 'autorouting', 'on');
add_line(p, 'v_ned/1',     'Sel_vNE/1');
add_line(p, 'Sel_psi/1',   'sc_psi/1', 'autorouting', 'on');
add_line(p, 'sc_psi/2',    'Mux_cs/1', 'autorouting', 'on');
add_line(p, 'sc_psi/1',    'Mux_cs/2', 'autorouting', 'on');
add_line(p, 'Sel_vNE/1',   'Dot_U/1',  'autorouting', 'on');
add_line(p, 'Mux_cs/1',    'Dot_U/2',  'autorouting', 'on');
add_line(p, 'Dot_U/1',     'U/1');
add_line(p, 'Beta_Wave/1',    'Beta_Rel/1',     'autorouting', 'on');
add_line(p, 'Sel_psi/1',      'Beta_Rel/2',     'autorouting', 'on');
add_line(p, 'Beta_Rel/1',     'Beta_Plus_Mu/1', 'autorouting', 'on');
add_line(p, 'Mu_Row/1',       'Beta_Plus_Mu/2', 'autorouting', 'on');
add_line(p, 'Beta_Plus_Mu/1', 'Beta_RAO_mod/1', 'autorouting', 'on');
add_line(p, 'TwoPi/1',        'Beta_RAO_mod/2', 'autorouting', 'on');
add_line(p, 'Beta_RAO_mod/1', 'beta_RAO/1');

slx_addAnnotation(p, ...
    sprintf(['【3级子模块】对地前向速度与相对浪向 (GroundSpeed_And_Direction)\n' ...
             '公式: ①② U = [cosψ, sinψ]·R(1:2,:)·ν₁   ③~⑤ β_RAO = mod(β_wave - ψ + μ, 2π) ∈ [0, 2π)^{1×24}']), ...
    [20 -65], 'lightBlue');
end

function buildL3EncounterPhase(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/U'],        'Port', '1', 'PortDimensions', '1', 'Position', [20 83 50 97]);
add_block('simulink/Ports & Subsystems/In1',  [p '/beta_RAO'], 'Port', '2', 'Position', [20 153 50 167]);
add_block('simulink/Ports & Subsystems/Out1', [p '/cosPhase'], 'Port', '1', 'Position', [775 73 805 87]);
add_block('simulink/Ports & Subsystems/Out1', [p '/sinPhase'], 'Port', '2', 'Position', [775 123 805 137]);

add_block('simulink/Math Operations/Trigonometric Function', [p '/Cos_Beta'], 'Operator', 'cos', 'Position', [100 145 135 175]);
add_block('simulink/Sources/Constant', [p '/WaveNum'], 'Value', 'simParams.wave.waveNumber', 'VectorParams1D', 'off', 'Position', [25 30 115 55]);
add_block('simulink/Math Operations/Product', [p '/k_U'], 'Inputs', '**', 'Multiplication', 'Element-wise(.*)', 'Position', [150 60 180 100]);
add_block('simulink/Math Operations/Product', [p '/Doppler_Shift'], 'Inputs', '**', 'Multiplication', 'Matrix(*)', 'Position', [215 80 255 130]);
add_block('simulink/Sources/Constant', [p '/Omega_Grid'], 'Value', 'simParams.wave.Omega_grid', 'VectorParams1D', 'off', 'Position', [165 25 255 50]);
add_block('simulink/Math Operations/Sum', [p '/Omega_e'], 'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [295 60 325 110]);

add_block('simulink/Discrete/Unit Delay', [p '/Delay_Omega_e'], 'InitialCondition', 'simParams.wave.zeros_grid', 'SampleTime', 'simParams.wave.Ts', 'Position', [360 130 395 160]);
add_block('simulink/Math Operations/Sum', [p '/Sum_Oe_Trap'], 'IconShape', 'rectangular', 'Inputs', '++', 'Position', [425 85 455 125]);
add_block('simulink/Math Operations/Gain', [p '/Half_Ts'], 'Gain', 'simParams.wave.halfTs', 'Position', [480 90 525 120]);
add_block('simulink/Sources/Step', [p '/Enable_After_t0'], 'Time', 'simParams.wave.halfTs', 'Before', '0', 'After', '1', 'SampleTime', 'simParams.wave.Ts', 'Position', [480 145 520 175]);
add_block('simulink/Math Operations/Product', [p '/Delta_Phase'], 'Inputs', '**', 'Multiplication', 'Element-wise(.*)', 'Position', [550 95 580 135]);
add_block('simulink/Math Operations/Sum', [p '/Phase_Accum'], 'IconShape', 'rectangular', 'Inputs', '++', 'Position', [615 85 645 125]);
add_block('simulink/Discrete/Unit Delay', [p '/Delay_Phase'], 'InitialCondition', 'simParams.wave.randomPhases', 'SampleTime', 'simParams.wave.Ts', 'Position', [615 150 650 180]);
add_block('simulink/Math Operations/Trigonometric Function', [p '/SinCos_Phase'], 'Operator', 'sincos', 'Position', [685 80 720 130]);

slx_tag([p '/Doppler_Shift'],  '① 多普勒频移 k·U·cosβ');
slx_tag([p '/Omega_e'],        '② 遭遇频率 Ω_e [100×24]');
slx_tag([p '/Delay_Omega_e'],  '③ 上一拍 Ω_e[m-1]');
slx_tag([p '/Half_Ts'],        '④ 梯形系数 Ts/2');
slx_tag([p '/Enable_After_t0'],'④ t=0时不累加');
slx_tag([p '/Delay_Phase'],    '⑤ 上一拍相位(初值随机)');
slx_tag([p '/Phase_Accum'],    '⑥ 梯形累积相位 Φ');
slx_tag([p '/SinCos_Phase'],   '⑦ 输出 cosΦ 与 sinΦ');

add_line(p, 'beta_RAO/1',       'Cos_Beta/1');
add_line(p, 'WaveNum/1',        'k_U/1',           'autorouting', 'on');
add_line(p, 'U/1',              'k_U/2',           'autorouting', 'on');
add_line(p, 'k_U/1',            'Doppler_Shift/1', 'autorouting', 'on');
add_line(p, 'Cos_Beta/1',       'Doppler_Shift/2', 'autorouting', 'on');
add_line(p, 'Omega_Grid/1',     'Omega_e/1',       'autorouting', 'on');
add_line(p, 'Doppler_Shift/1',  'Omega_e/2',       'autorouting', 'on');
add_line(p, 'Omega_e/1',        'Delay_Omega_e/1', 'autorouting', 'on');
add_line(p, 'Omega_e/1',        'Sum_Oe_Trap/1',   'autorouting', 'on');
add_line(p, 'Delay_Omega_e/1',  'Sum_Oe_Trap/2',   'autorouting', 'on');
add_line(p, 'Sum_Oe_Trap/1',    'Half_Ts/1');
add_line(p, 'Half_Ts/1',        'Delta_Phase/1',   'autorouting', 'on');
add_line(p, 'Enable_After_t0/1','Delta_Phase/2',   'autorouting', 'on');
add_line(p, 'Delay_Phase/1',    'Phase_Accum/1',   'autorouting', 'on');
add_line(p, 'Delta_Phase/1',    'Phase_Accum/2',   'autorouting', 'on');
add_line(p, 'Phase_Accum/1',    'Delay_Phase/1',   'autorouting', 'on');
add_line(p, 'Phase_Accum/1',    'SinCos_Phase/1');
add_line(p, 'SinCos_Phase/2',   'cosPhase/1',      'autorouting', 'on');
add_line(p, 'SinCos_Phase/1',   'sinPhase/1',      'autorouting', 'on');

slx_addAnnotation(p, ...
    sprintf(['【3级子模块】遭遇频率与梯形相位积分 (Encounter_Phase_Integrator, Ts = 0.10 s)\n' ...
             '功能: 航行时会产生多普勒频移，采用梯形规则积分遭遇频率，避免转向时波浪相位突变。\n' ...
             '公式: ①② Ω_e = Ω - (Ω²/g)·U·cos(β_RAO)   ③~⑦ Φ[m] = Φ[m-1] + (Ts/2)·(Ω_e[m-1] + Ω_e[m])']), ...
    [20 -90], 'lightBlue');
end

function buildL3DepthAttenuation(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/eta'],       'Port', '1', 'PortDimensions', '6', 'Position', [20 43 50 57]);
add_block('simulink/Ports & Subsystems/Out1', [p '/att1_grid'], 'Port', '1', 'Position', [655 58 685 72]);
add_block('simulink/Ports & Subsystems/Out1', [p '/att2_grid'], 'Port', '2', 'Position', [655 118 685 132]);

add_block('simulink/Signal Routing/Selector', [p '/Sel_z'], 'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', 'IndexOptions', 'Index vector (dialog)', 'Indices', '3', 'Position', [85 35 125 65]);
add_block('simulink/Sources/Constant', [p '/RefDepth'], 'Value', 'simParams.wave.raoReferenceDepth', 'Position', [65 85 165 110]);
add_block('simulink/Math Operations/Sum', [p '/DepthDiff'], 'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [195 45 225 85]);
add_block('simulink/Discontinuities/Saturation', [p '/DepthInc'], 'UpperLimit', 'inf', 'LowerLimit', '0', 'Position', [255 50 285 80]);
add_block('simulink/Sources/Constant', [p '/NegWaveNum'], 'Value', '-simParams.wave.waveNumber', 'VectorParams1D', 'off', 'Position', [215 115 320 140]);
add_block('simulink/Math Operations/Product', [p '/Neg_k_dz'], 'Inputs', '**', 'Multiplication', 'Element-wise(.*)', 'Position', [355 55 385 95]);
add_block('simulink/Math Operations/Math Function', [p '/Exp_Att1'], 'Operator', 'exp', 'Position', [415 60 450 90]);
add_block('simulink/Sources/Constant', [p '/Ones_nDir'], 'Value', 'simParams.wave.ones_1_nDir', 'VectorParams1D', 'off', 'Position', [390 115 475 140]);
add_block('simulink/Math Operations/Product', [p '/Att1_Grid'], 'Inputs', '**', 'Multiplication', 'Matrix(*)', 'Position', [510 50 550 95]);
add_block('simulink/Math Operations/Math Function', [p '/Att2_Grid'], 'Operator', 'square', 'Position', [580 110 615 140]);

slx_tag([p '/Sel_z'],     '① 提取深度 z');
slx_tag([p '/DepthInc'],  '② 深度增量 Δz≥0');
slx_tag([p '/Exp_Att1'],  '③ 一阶衰减 exp(-kΔz)');
slx_tag([p '/Att1_Grid'], '④ 扩展为 [100×24]');
slx_tag([p '/Att2_Grid'], '⑤ 二阶衰减 att₁²');

add_line(p, 'eta/1',       'Sel_z/1');
add_line(p, 'Sel_z/1',     'DepthDiff/1', 'autorouting', 'on');
add_line(p, 'RefDepth/1',  'DepthDiff/2', 'autorouting', 'on');
add_line(p, 'DepthDiff/1', 'DepthInc/1');
add_line(p, 'NegWaveNum/1','Neg_k_dz/1',  'autorouting', 'on');
add_line(p, 'DepthInc/1',  'Neg_k_dz/2',  'autorouting', 'on');
add_line(p, 'Neg_k_dz/1',  'Exp_Att1/1');
add_line(p, 'Exp_Att1/1',  'Att1_Grid/1', 'autorouting', 'on');
add_line(p, 'Ones_nDir/1', 'Att1_Grid/2', 'autorouting', 'on');
add_line(p, 'Att1_Grid/1', 'att1_grid/1', 'autorouting', 'on');
add_line(p, 'Att1_Grid/1', 'Att2_Grid/1', 'autorouting', 'on');
add_line(p, 'Att2_Grid/1', 'att2_grid/1');

slx_addAnnotation(p, ...
    sprintf(['【3级子模块】深水波指数深度衰减 (Depth_Attenuation)\n' ...
             '功能: ROV 下潜越深，波浪扰动按指数迅速减弱。\n' ...
             '公式: ①~④ att₁ = exp(-k·max(z - z_ref, 0))   ⑤ att₂ = att₁² = exp(-2k·Δz)']), ...
    [20 -85], 'lightBlue');
end

% ==============================================================================
% LEVEL-2 (3/4): Wave_Force_1stOrder_RAO
% ==============================================================================
function buildWaveForce1stOrder(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/beta_RAO'], 'Port', '1', 'Position', [20 68 50 82]);
add_block('simulink/Ports & Subsystems/In1',  [p '/att1_grid'],'Port', '2', 'Position', [20 158 50 172]);
add_block('simulink/Ports & Subsystems/In1',  [p '/cosPhase'], 'Port', '3', 'Position', [20 203 50 217]);
add_block('simulink/Ports & Subsystems/In1',  [p '/sinPhase'], 'Port', '4', 'Position', [20 248 50 262]);
add_block('simulink/Ports & Subsystems/Out1', [p '/tau_wave1'],'Port', '1', 'PortDimensions', '6', 'Position', [625 138 655 152]);

f1 = [p '/RAO_Heading_Interpolation'];
f2 = [p '/Spectral_Weighting'];
f3 = [p '/Force_Matrix_Reduction'];
add_block('simulink/Ports & Subsystems/Subsystem', f1, 'Position', [130 35 320 120], 'BackgroundColor', 'yellow');
add_block('simulink/Ports & Subsystems/Subsystem', f2, 'Position', [130 150 320 265], 'BackgroundColor', 'yellow');
add_block('simulink/Ports & Subsystems/Subsystem', f3, 'Position', [400 85 575 210], 'BackgroundColor', 'yellow');
buildL3RAOHeadingInterp(f1);
buildL3SpectralWeighting(f2);
buildL3ForceReduction(f3);

slx_tag(f1, '① RAO实部/虚部浪向插值');
slx_tag(f2, '② 波幅与相位加权堆叠');
slx_tag(f3, '③ 复数合成与矩阵求和');

add_line(p, 'beta_RAO/1',  'RAO_Heading_Interpolation/1');
add_line(p, 'att1_grid/1', 'Spectral_Weighting/1', 'autorouting', 'on');
add_line(p, 'cosPhase/1',  'Spectral_Weighting/2', 'autorouting', 'on');
add_line(p, 'sinPhase/1',  'Spectral_Weighting/3', 'autorouting', 'on');
add_line(p, 'RAO_Heading_Interpolation/1', 'Force_Matrix_Reduction/1', 'autorouting', 'on');
add_line(p, 'RAO_Heading_Interpolation/2', 'Force_Matrix_Reduction/2', 'autorouting', 'on');
add_line(p, 'Spectral_Weighting/1',        'Force_Matrix_Reduction/3', 'autorouting', 'on');
add_line(p, 'Spectral_Weighting/2',        'Force_Matrix_Reduction/4', 'autorouting', 'on');
add_line(p, 'Force_Matrix_Reduction/1',    'tau_wave1/1');

slx_addAnnotation(p, ...
    sprintf(['【2级子模块】一阶波浪力 2D 矩阵合成 (Wave_Force_1stOrder_RAO)\n' ...
             '功能: 把 100 频率 × 24 方向的一阶波浪力 RAO 全部堆叠成 [600×24] 矩阵一次并行算完 6 自由度。\n' ...
             '分块与公式:\n' ...
             '  ① RAO_Heading_Interpolation : 按 24 个浪向插值得到 RAO_re, RAO_im [600×24]\n' ...
             '  ② Spectral_Weighting        : W_cos/sin = repmat(att₁·Amp·cos/sinΦ, 6, 1)\n' ...
             '  ③ Force_Matrix_Reduction    : τ_wave1 = Σ_ω Σ_μ (RAO_re⊙W_cos - RAO_im⊙W_sin) ∈ ℝ^{6×1}']), ...
    [20 -115], 'white');
end

function buildL3RAOHeadingInterp(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/beta_RAO'], 'Port', '1', 'Position', [20 73 50 87]);
add_block('simulink/Ports & Subsystems/Out1', [p '/RAO_re'],   'Port', '1', 'Position', [340 43 370 57]);
add_block('simulink/Ports & Subsystems/Out1', [p '/RAO_im'],   'Port', '2', 'Position', [340 113 370 127]);

slx_addAngleInterp2D(p, 'Interp_RAO_re', [130 25 275 80], 'simParams.wave.RAO_re_2d', 'simParams.wave.ones_6nFreq_1');
slx_addAngleInterp2D(p, 'Interp_RAO_im', [130 95 275 150], 'simParams.wave.RAO_im_2d', 'simParams.wave.ones_6nFreq_1');
slx_tag([p '/Interp_RAO_re'], '① 实部矩阵插值 [600×24]');
slx_tag([p '/Interp_RAO_im'], '② 虚部矩阵插值 [600×24]');

add_line(p, 'beta_RAO/1',      'Interp_RAO_re/1', 'autorouting', 'on');
add_line(p, 'beta_RAO/1',      'Interp_RAO_im/1', 'autorouting', 'on');
add_line(p, 'Interp_RAO_re/1', 'RAO_re/1');
add_line(p, 'Interp_RAO_im/1', 'RAO_im/1');

slx_addAnnotation(p, ...
    sprintf('【3级子模块】一阶 RAO 实部/虚部浪向插值 (RAO_Heading_Interpolation)\n功能: 分别对 6 自由度堆叠实部/虚部 RAO 表做 2D 线性插值，避免相位角 2π 跳变问题。'), ...
    [20 -65], 'lightBlue');
end

function buildL3SpectralWeighting(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/att1_grid'], 'Port', '1', 'Position', [20 53 50 67]);
add_block('simulink/Ports & Subsystems/In1',  [p '/cosPhase'],  'Port', '2', 'Position', [20 113 50 127]);
add_block('simulink/Ports & Subsystems/In1',  [p '/sinPhase'],  'Port', '3', 'Position', [20 193 50 207]);
add_block('simulink/Ports & Subsystems/Out1', [p '/W_cos_600'], 'Port', '1', 'Position', [390 73 420 87]);
add_block('simulink/Ports & Subsystems/Out1', [p '/W_sin_600'], 'Port', '2', 'Position', [390 173 420 187]);

add_block('simulink/Sources/Constant', [p '/Amp'], 'Value', 'simParams.wave.Amp', 'VectorParams1D', 'off', 'Position', [65 135 150 160]);
add_block('simulink/Math Operations/Product', [p '/W_cos_2d'], 'Inputs', '***', 'Multiplication', 'Element-wise(.*)', 'Position', [195 55 225 110]);
add_block('simulink/Math Operations/Product', [p '/W_sin_2d'], 'Inputs', '***', 'Multiplication', 'Element-wise(.*)', 'Position', [195 155 225 210]);
add_block('simulink/Math Operations/Matrix Concatenate', [p '/Stack_Wcos'], 'NumInputs', '6', 'Mode', 'Multidimensional array', 'ConcatenateDimension', '1', 'Position', [285 45 320 120]);
add_block('simulink/Math Operations/Matrix Concatenate', [p '/Stack_Wsin'], 'NumInputs', '6', 'Mode', 'Multidimensional array', 'ConcatenateDimension', '1', 'Position', [285 145 320 220]);

slx_tag([p '/Amp'],        '① 波谱幅值 Amp');
slx_tag([p '/W_cos_2d'],   '② att₁·Amp·cosΦ');
slx_tag([p '/W_sin_2d'],   '② att₁·Amp·sinΦ');
slx_tag([p '/Stack_Wcos'], '③ 竖向堆叠6份[600×24]');
slx_tag([p '/Stack_Wsin'], '③ 竖向堆叠6份[600×24]');

add_line(p, 'att1_grid/1', 'W_cos_2d/1', 'autorouting', 'on');
add_line(p, 'Amp/1',       'W_cos_2d/2', 'autorouting', 'on');
add_line(p, 'cosPhase/1',  'W_cos_2d/3', 'autorouting', 'on');
add_line(p, 'att1_grid/1', 'W_sin_2d/1', 'autorouting', 'on');
add_line(p, 'Amp/1',       'W_sin_2d/2', 'autorouting', 'on');
add_line(p, 'sinPhase/1',  'W_sin_2d/3', 'autorouting', 'on');
for k = 1:6
    add_line(p, 'W_cos_2d/1', ['Stack_Wcos/' num2str(k)], 'autorouting', 'on');
    add_line(p, 'W_sin_2d/1', ['Stack_Wsin/' num2str(k)], 'autorouting', 'on');
end
add_line(p, 'Stack_Wcos/1', 'W_cos_600/1');
add_line(p, 'Stack_Wsin/1', 'W_sin_600/1');

slx_addAnnotation(p, ...
    sprintf('【3级子模块】波浪谱幅值加权与 6 轴堆叠 (Spectral_Weighting)\n公式: ①~③ W_cos = repmat(att₁⊙Amp⊙cosΦ, 6, 1),  W_sin = repmat(att₁⊙Amp⊙sinΦ, 6, 1)'), ...
    [20 -65], 'lightBlue');
end

function buildL3ForceReduction(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/RAO_re'],    'Port', '1', 'Position', [20 33 50 47]);
add_block('simulink/Ports & Subsystems/In1',  [p '/RAO_im'],    'Port', '2', 'Position', [20 123 50 137]);
add_block('simulink/Ports & Subsystems/In1',  [p '/W_cos_600'], 'Port', '3', 'Position', [20 73 50 87]);
add_block('simulink/Ports & Subsystems/In1',  [p '/W_sin_600'], 'Port', '4', 'Position', [20 163 50 177]);
add_block('simulink/Ports & Subsystems/Out1', [p '/tau_wave1'], 'Port', '1', 'PortDimensions', '6', 'Position', [520 98 550 112]);

add_block('simulink/Math Operations/Product', [p '/Re_Term'], 'Inputs', '**', 'Multiplication', 'Element-wise(.*)', 'Position', [100 35 130 80]);
add_block('simulink/Math Operations/Product', [p '/Im_Term'], 'Inputs', '**', 'Multiplication', 'Element-wise(.*)', 'Position', [100 125 130 170]);
add_block('simulink/Math Operations/Sum', [p '/Net_Force_2d'], 'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [180 80 210 130]);
add_block('simulink/Math Operations/Sum of Elements', [p '/Sum_Dir'], 'Inputs', '+', 'CollapseMode', 'Specified dimension', 'CollapseDim', '2', 'Position', [245 85 280 125]);
add_block('simulink/Math Operations/Reshape', [p '/To_nFreq_x_6'], 'OutputDimensionality', 'Customize', 'OutputDimensions', '[simParams.wave.nFreq, 6]', 'Position', [310 90 355 120]);
add_block('simulink/Math Operations/Sum of Elements', [p '/Sum_Freq'], 'Inputs', '+', 'CollapseMode', 'Specified dimension', 'CollapseDim', '1', 'Position', [385 85 420 125]);
add_block('simulink/Math Operations/Reshape', [p '/To_6x1'], 'OutputDimensionality', '1-D array', 'Position', [450 90 485 120]);

slx_tag([p '/Re_Term'],      '① 实部项 Re⊙W_cos');
slx_tag([p '/Im_Term'],      '① 虚部项 Im⊙W_sin');
slx_tag([p '/Net_Force_2d'], '② 复数实部 Re-Im');
slx_tag([p '/Sum_Dir'],      '③ 沿24方向求和');
slx_tag([p '/To_nFreq_x_6'], '④ 整形为[100×6]');
slx_tag([p '/Sum_Freq'],     '⑤ 沿100频率求和');

add_line(p, 'RAO_re/1',       'Re_Term/1',      'autorouting', 'on');
add_line(p, 'W_cos_600/1',    'Re_Term/2',      'autorouting', 'on');
add_line(p, 'RAO_im/1',       'Im_Term/1',      'autorouting', 'on');
add_line(p, 'W_sin_600/1',    'Im_Term/2',      'autorouting', 'on');
add_line(p, 'Re_Term/1',      'Net_Force_2d/1', 'autorouting', 'on');
add_line(p, 'Im_Term/1',      'Net_Force_2d/2', 'autorouting', 'on');
add_line(p, 'Net_Force_2d/1', 'Sum_Dir/1');
add_line(p, 'Sum_Dir/1',      'To_nFreq_x_6/1');
add_line(p, 'To_nFreq_x_6/1', 'Sum_Freq/1');
add_line(p, 'Sum_Freq/1',     'To_6x1/1');
add_line(p, 'To_6x1/1',       'tau_wave1/1');

slx_addAnnotation(p, ...
    sprintf('【3级子模块】一阶波浪力矩阵归约求和 (Force_Matrix_Reduction)\n公式: ①~⑤ τ_wave1 = Σ_ω Σ_μ (RAO_re⊙W_cos - RAO_im⊙W_sin) ∈ ℝ^{6×1}'), ...
    [20 -65], 'lightBlue');
end

% ==============================================================================
% LEVEL-2 (4/4): Wave_Drift_2ndOrder_RAO
% ==============================================================================
function buildWaveDrift2ndOrder(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/beta_RAO'], 'Port', '1', 'Position', [20 68 50 82]);
add_block('simulink/Ports & Subsystems/In1',  [p '/att2_grid'],'Port', '2', 'Position', [20 148 50 162]);
add_block('simulink/Ports & Subsystems/Out1', [p '/tau_wave2'],'Port', '1', 'PortDimensions', '6', 'Position', [540 108 570 122]);

slx_addAngleInterp2D(p, 'Drift_Heading_Interpolation', [120 45 290 105], 'simParams.wave.driftCoeff_2d', 'simParams.wave.ones_3nFreq_1');
d2 = [p '/Drift_Matrix_Reduction'];
add_block('simulink/Ports & Subsystems/Subsystem', d2, 'Position', [340 65 500 165], 'BackgroundColor', 'yellow');
buildL3DriftReduction(d2);

slx_tag([p '/Drift_Heading_Interpolation'], '① 漂移系数浪向插值[300×24]');
slx_tag(d2, '② 能量加权求和与6维映射');

add_line(p, 'beta_RAO/1',                    'Drift_Heading_Interpolation/1');
add_line(p, 'Drift_Heading_Interpolation/1', 'Drift_Matrix_Reduction/1', 'autorouting', 'on');
add_line(p, 'att2_grid/1',                   'Drift_Matrix_Reduction/2', 'autorouting', 'on');
add_line(p, 'Drift_Matrix_Reduction/1',      'tau_wave2/1');

slx_addAnnotation(p, ...
    sprintf(['【2级子模块】二阶平均波浪漂移力 (Wave_Drift_2ndOrder_RAO)\n' ...
             '功能: 计算与波幅平方 Amp² 成正比的定常平均漂移力（作用于纵荡、横荡、艏摇三轴）。\n' ...
             '分块与公式:\n' ...
             '  ① Drift_Heading_Interpolation : 3 轴漂移系数表 [300×24] 浪向插值\n' ...
             '  ② Drift_Matrix_Reduction      : τ_wave2 = P₁₂₆ · Σ_ω Σ_μ (H_drift ⊙ att₂ ⊙ Amp²)']), ...
    [20 -105], 'white');
end

function buildL3DriftReduction(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/Drift_coeff'],'Port', '1', 'Position', [20 43 50 57]);
add_block('simulink/Ports & Subsystems/In1',  [p '/att2_grid'],  'Port', '2', 'Position', [20 123 50 137]);
add_block('simulink/Ports & Subsystems/Out1', [p '/tau_wave2'],  'Port', '1', 'PortDimensions', '6', 'Position', [650 83 680 97]);

add_block('simulink/Sources/Constant', [p '/AmpSq'], 'Value', 'simParams.wave.AmpSq', 'VectorParams1D', 'off', 'Position', [55 165 140 190]);
add_block('simulink/Math Operations/Product', [p '/W_drift_2d'], 'Inputs', '**', 'Multiplication', 'Element-wise(.*)', 'Position', [175 125 205 170]);
add_block('simulink/Math Operations/Matrix Concatenate', [p '/Stack_Wdrift'], 'NumInputs', '3', 'Mode', 'Multidimensional array', 'ConcatenateDimension', '1', 'Position', [235 120 270 175]);
add_block('simulink/Math Operations/Product', [p '/Drift_2d'], 'Inputs', '**', 'Multiplication', 'Element-wise(.*)', 'Position', [320 65 350 105]);
add_block('simulink/Math Operations/Sum of Elements', [p '/Sum_Dir'], 'Inputs', '+', 'CollapseMode', 'Specified dimension', 'CollapseDim', '2', 'Position', [380 65 415 105]);
add_block('simulink/Math Operations/Reshape', [p '/To_nFreq_x_3'], 'OutputDimensionality', 'Customize', 'OutputDimensions', '[simParams.wave.nFreq, 3]', 'Position', [440 70 480 100]);
add_block('simulink/Math Operations/Sum of Elements', [p '/Sum_Freq'], 'Inputs', '+', 'CollapseMode', 'Specified dimension', 'CollapseDim', '1', 'Position', [500 65 535 105]);
add_block('simulink/Math Operations/Reshape', [p '/To_3x1'], 'OutputDimensionality', '1-D array', 'Position', [555 70 585 100]);
add_block('simulink/Math Operations/Gain', [p '/Map_126'], 'Gain', 'simParams.wave.P_126', 'Multiplication', 'Matrix(K*u)', 'Position', [600 65 635 105]);

slx_tag([p '/W_drift_2d'],   '① 能量权重 att₂·Amp²');
slx_tag([p '/Stack_Wdrift'], '② 堆叠3轴 [300×24]');
slx_tag([p '/Drift_2d'],     '③ 漂移分量矩阵');
slx_tag([p '/Sum_Dir'],      '④ 沿方向求和');
slx_tag([p '/Sum_Freq'],     '⑤ 沿频率求和得[X;Y;N]');
slx_tag([p '/Map_126'],      '⑥ 矩阵P₁₂₆映射到6维');

add_line(p, 'att2_grid/1',  'W_drift_2d/1', 'autorouting', 'on');
add_line(p, 'AmpSq/1',      'W_drift_2d/2', 'autorouting', 'on');
for k = 1:3
    add_line(p, 'W_drift_2d/1', ['Stack_Wdrift/' num2str(k)], 'autorouting', 'on');
end
add_line(p, 'Drift_coeff/1',  'Drift_2d/1',     'autorouting', 'on');
add_line(p, 'Stack_Wdrift/1', 'Drift_2d/2',     'autorouting', 'on');
add_line(p, 'Drift_2d/1',     'Sum_Dir/1');
add_line(p, 'Sum_Dir/1',      'To_nFreq_x_3/1');
add_line(p, 'To_nFreq_x_3/1', 'Sum_Freq/1');
add_line(p, 'Sum_Freq/1',     'To_3x1/1');
add_line(p, 'To_3x1/1',       'Map_126/1');
add_line(p, 'Map_126/1',      'tau_wave2/1');

slx_addAnnotation(p, ...
    sprintf('【3级子模块】二阶漂移力能量加权与归约 (Drift_Matrix_Reduction)\n公式: ①~⑥ τ_wave2 = P₁₂₆ · Σ_ω Σ_μ (H_drift ⊙ att₂ ⊙ Amp²) ∈ ℝ^{6×1}'), ...
    [20 -65], 'lightBlue');
end
