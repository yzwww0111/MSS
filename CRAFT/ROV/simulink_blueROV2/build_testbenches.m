function build_testbenches(openModels)
% build_testbenches  Generate standalone, directly runnable Simulink testbenches
% for EVERY Level-1 module (4) and EVERY Level-2 sub-module (15).
%
% Each testbench:
%   - Reuses the exact same internal pure-Simulink implementation as
%     SIMblueROV2_System.slx (zero duplication).
%   - Auto-initializes via PreLoadFcn/InitFcn (double-click .slx and press Run).
%   - Logs all input & output signals via native Signal Logging (logsout) + Scope.
%   - Includes a detailed Chinese/math annotation block explaining the exact
%     theoretical formulas, port definitions, and how to customize test inputs.
%
% Output Folders:
%   CRAFT/ROV/simulink_blueROV2/testbenches/level1/   (4 Level-1 testbenches)
%   CRAFT/ROV/simulink_blueROV2/testbenches/level2/  (15 Level-2 testbenches)

if nargin < 1
    openModels = false;
end

thisDir = fileparts(mfilename('fullpath'));
addpath(thisDir);
addpath(fullfile(thisDir, 'builders'));

l1Dir = fullfile(thisDir, 'testbenches', 'level1');
l2Dir = fullfile(thisDir, 'testbenches', 'level2');
if ~exist(l1Dir, 'dir'), mkdir(l1Dir); end
if ~exist(l2Dir, 'dir'), mkdir(l2Dir); end

init_SIMblueROV2();

fprintf('--- Building 4 Level-1 Standalone Testbenches ---\n');
buildL1Guidance(l1Dir, openModels);
buildL1Controller(l1Dir, openModels);
buildL1Environment(l1Dir, openModels);
buildL1BlueROV2Model(l1Dir, openModels);

fprintf('--- Building 15 Level-2 Standalone Testbenches ---\n');
% Guidance (3)
buildL2DepthReference(l2Dir, openModels);
buildL2ALOSGuidance(l2Dir, openModels);
buildL2LOSObserver(l2Dir, openModels);
% Controller (3)
buildL2DepthGradientCtrl(l2Dir, openModels);
buildL2HeadingPIDCtrl(l2Dir, openModels);
buildL2ThrustAllocation(l2Dir, openModels);
% Environment (4)
buildL2OceanCurrent(l2Dir, openModels);
buildL2WaveKinematics(l2Dir, openModels);
buildL2WaveForce1st(l2Dir, openModels);
buildL2WaveDrift2nd(l2Dir, openModels);
% BlueROV2_Model (5)
buildL2CRB(l2Dir, openModels);
buildL2CA(l2Dir, openModels);
buildL2Damping(l2Dir, openModels);
buildL2Restoring(l2Dir, openModels);
buildL2Kinematics6DOF(l2Dir, openModels);

fprintf('[build_testbenches] Built 4 Level-1 + 15 Level-2 standalone testbenches!\n');
end

% ==============================================================================
% LEVEL-1 TESTBENCHES (4)
% ==============================================================================
function buildL1Guidance(outDir, openModel)
m = startTestModel('test_L1_Guidance', '80');

add_block('simulink/Sources/Ramp', [m '/North_Ramp'], ...
    'Slope', '0.18', 'Start', '20', 'InitialOutput', '0', 'Position', [50 40 85 70]);
add_block('simulink/Sources/Ramp', [m '/East_Ramp'], ...
    'Slope', '0.35', 'Start', '0', 'InitialOutput', '0', 'Position', [50 90 85 120]);
add_block('simulink/Sources/Sine Wave', [m '/East_Wave'], ...
    'Amplitude', '0.8', 'Frequency', '0.15', 'Position', [50 140 85 170]);
add_block('simulink/Math Operations/Sum', [m '/East_Pos'], ...
    'IconShape', 'rectangular', 'Inputs', '++', 'Position', [125 100 155 140]);
add_block('simulink/Sources/Constant', [m '/Const_Rest4'], ...
    'Value', '[2; 0; 0; 0]', 'Position', [80 195 155 225]);
add_block('simulink/Signal Routing/Mux', [m '/Mux_eta'], ...
    'Inputs', '3', 'Position', [195 85 200 185]);

uut = [m '/Guidance'];
add_block('simulink/Ports & Subsystems/Subsystem', uut, ...
    'Position', [285 60 475 230], 'BackgroundColor', 'lightBlue');
populate_Guidance(uut);

attachScopesAndLog(m, uut, {'z_d','zdot_d','psi_d','r_d','y_e'}, 560);
add_line(m, 'East_Ramp/1',   'East_Pos/1', 'autorouting', 'on');
add_line(m, 'East_Wave/1',   'East_Pos/2', 'autorouting', 'on');
add_line(m, 'North_Ramp/1',  'Mux_eta/1',  'autorouting', 'on');
add_line(m, 'East_Pos/1',    'Mux_eta/2',  'autorouting', 'on');
add_line(m, 'Const_Rest4/1', 'Mux_eta/3',  'autorouting', 'on');
add_line(m, 'Mux_eta/1',     'Guidance/1', 'autorouting', 'on');
slx_logPort([m '/Mux_eta'], 1, 'eta_in');

slx_addAnnotation(m, ...
    sprintf(['【1级测试模块】Guidance 独立测试 (Depth_Reference + ALOS + LOS_Observer)\n' ...
             '公式: ψ_ref = π_h - β̂ - atan(y_e/Δ_h);  ψ̈_d + 2ω_n·ψ̇_d + ω_n²·ssa(ψ_d - ψ_ref) = 0\n' ...
             '使用方法: 直接点击 Run 运行；可修改左侧 North_Ramp / East_Ramp 改变测试轨迹，结果在 Scope 与 logsout 中查看']), ...
    [20 -85], 'lightBlue');

finishTestModel(m, outDir, openModel);
end

function buildL1Controller(outDir, openModel)
m = startTestModel('test_L1_Controller', '30');

add_block('simulink/Sources/Step', [m '/Step_z_d'], ...
    'Time', '5', 'Before', '1.4', 'After', '3.0', 'SampleTime', 'simParams.ctrl.Ts', 'Position', [50 35 90 65]);
add_block('simulink/Sources/Constant', [m '/Const_zdot_d'], 'Value', '0.05', 'Position', [50 85 95 110]);
add_block('simulink/Sources/Step', [m '/Step_psi_d'], ...
    'Time', '10', 'Before', '0', 'After', '0.5', 'SampleTime', 'simParams.ctrl.Ts', 'Position', [50 130 90 160]);
add_block('simulink/Sources/Constant', [m '/Const_r_d'], 'Value', '0', 'Position', [50 180 95 205]);
add_block('simulink/Sources/Constant', [m '/Test_nu'], ...
    'Value', '[0.25; -0.02; 0.03; 0.01; -0.02; 0.05]', 'Position', [30 225 175 250]);
add_block('simulink/Sources/Constant', [m '/Test_eta'], ...
    'Value', '[1; 2; 1.6; 0.04; -0.05; 0.1]', 'Position', [30 270 175 295]);
add_block('simulink/Sources/Constant', [m '/Test_nu_c'], ...
    'Value', '[0.05; 0.02; 0.01; 0; 0; 0]', 'Position', [30 315 175 340]);

uut = [m '/Controller'];
add_block('simulink/Ports & Subsystems/Subsystem', uut, ...
    'Position', [265 40 480 340], 'BackgroundColor', 'green');
populate_Controller(uut);

srcBlks = {'Step_z_d','Const_zdot_d','Step_psi_d','Const_r_d','Test_nu','Test_eta','Test_nu_c'};
inNames = {'z_d_in','zdot_d_in','psi_d_in','r_d_in','nu_in','eta_in','nu_c_in'};
for i = 1:numel(srcBlks)
    add_line(m, [srcBlks{i} '/1'], ['Controller/' num2str(i)], 'autorouting', 'on');
    slx_logPort([m '/' srcBlks{i}], 1, inNames{i});
end
attachScopesAndLog(m, uut, {'tau_ctrl','tau_cmd','rpm_cmd','rpm'}, 575);

slx_addAnnotation(m, ...
    sprintf(['【1级测试模块】Controller 独立测试 (深度梯度控制 + 航向PID + T200推力分配)\n' ...
             '公式: τ_3 = (B-W)R₃₃ + D₃₃(w_d-w_c) + K_{p,w}(w_d-w);  τ_6 = -K_p·e_ψ - K_d(r-r_d) - K_i·ψ_int;  τ_ctrl = B(k·n·|n|)\n' ...
             '使用方法: 直接点击 Run 运行；可修改左侧 Step_z_d / Step_psi_d 或工作区 simParams.ctrl 增益测试控制响应']), ...
    [20 -85], 'green');

finishTestModel(m, outDir, openModel);
end

function buildL1Environment(outDir, openModel)
m = startTestModel('test_L1_Environment', '40');

add_block('simulink/Sources/Constant',  [m '/NE_Zero'],   'Value', '[0; 0]', 'Position', [40 30 95 55]);
add_block('simulink/Sources/Ramp',      [m '/Depth_Ramp'], 'Slope', '0.08', 'Start', '0', 'InitialOutput', '1.4', 'Position', [50 75 85 105]);
add_block('simulink/Sources/Sine Wave', [m '/Roll_Sine'],  'Amplitude', '0.08', 'Frequency', '0.4', 'Position', [50 120 85 150]);
add_block('simulink/Sources/Sine Wave', [m '/Pitch_Sine'], 'Amplitude', '0.06', 'Frequency', '0.3', 'Position', [50 165 85 195]);
add_block('simulink/Sources/Ramp',      [m '/Yaw_Ramp'],   'Slope', '0.05', 'Start', '0', 'InitialOutput', '0.2', 'Position', [50 210 85 240]);
add_block('simulink/Signal Routing/Mux', [m '/Mux_eta'],   'Inputs', '5', 'Position', [155 45 160 225]);
add_block('simulink/Sources/Constant',   [m '/Test_nu'],   'Value', '[0.25; 0.03; 0.08; 0.02; -0.01; 0.05]', 'Position', [30 280 175 305]);

uut = [m '/Environment'];
add_block('simulink/Ports & Subsystems/Subsystem', uut, ...
    'Position', [255 95 470 275], 'BackgroundColor', 'cyan');
populate_Environment(uut);

etaParts = {'NE_Zero','Depth_Ramp','Roll_Sine','Pitch_Sine','Yaw_Ramp'};
for i = 1:numel(etaParts)
    add_line(m, [etaParts{i} '/1'], ['Mux_eta/' num2str(i)], 'autorouting', 'on');
end
add_line(m, 'Mux_eta/1', 'Environment/1', 'autorouting', 'on');
add_line(m, 'Test_nu/1', 'Environment/2', 'autorouting', 'on');
slx_logPort([m '/Mux_eta'], 1, 'eta_in');
slx_logPort([m '/Test_nu'], 1, 'nu_in');
attachScopesAndLog(m, uut, {'nu_c','nu_c_dot','tau_wave1','tau_wave2'}, 560);

slx_addAnnotation(m, ...
    sprintf(['【1级测试模块】Environment 独立测试 (3D海流 + 1阶/2阶波浪RAO干扰)\n' ...
             '公式: v_c^b = R^T·v_c^n;  Ω_e = Ω - (Ω²/g)·U·cos(β_RAO);  τ_wave1/2 = Σ att·RAO·Amp\n' ...
             '使用方法: 直接点击 Run 运行；Depth_Ramp 演示下潜时波浪力随深度的指数衰减 exp(-k·Δz)']), ...
    [20 -85], 'cyan');

finishTestModel(m, outDir, openModel);
end

function buildL1BlueROV2Model(outDir, openModel)
m = startTestModel('test_L1_BlueROV2_Model', '40');

add_block('simulink/Sources/Step', [m '/Surge_Step'], 'Time', '2', 'Before', '0', 'After', '1.5', 'Position', [45 35 85 65]);
add_block('simulink/Sources/Constant', [m '/Zero_1'], 'Value', '0', 'Position', [45 80 85 105]);
add_block('simulink/Sources/Step', [m '/Heave_Step'], 'Time', '8', 'Before', '0', 'After', '2.5', 'Position', [45 120 85 150]);
add_block('simulink/Sources/Sine Wave', [m '/Yaw_Torque'], 'Amplitude', '0.15', 'Frequency', '0.25', 'Position', [45 165 85 195]);
add_block('simulink/Signal Routing/Mux', [m '/Mux_tau'], 'Inputs', '6', 'Position', [155 40 160 200]);
add_block('simulink/Sources/Constant', [m '/Zero_nuc'], 'Value', 'zeros(6,1)', 'Position', [65 235 155 260]);
add_block('simulink/Sources/Constant', [m '/Zero_nucdot'], 'Value', 'zeros(6,1)', 'Position', [65 280 155 305]);

uut = [m '/BlueROV2_Model'];
add_block('simulink/Ports & Subsystems/Subsystem', uut, ...
    'Position', [265 95 485 285], 'BackgroundColor', 'gray');
populate_BlueROV2_Model(uut);

add_line(m, 'Surge_Step/1', 'Mux_tau/1', 'autorouting', 'on');
add_line(m, 'Zero_1/1',     'Mux_tau/2', 'autorouting', 'on');
add_line(m, 'Heave_Step/1', 'Mux_tau/3', 'autorouting', 'on');
add_line(m, 'Zero_1/1',     'Mux_tau/4', 'autorouting', 'on');
add_line(m, 'Zero_1/1',     'Mux_tau/5', 'autorouting', 'on');
add_line(m, 'Yaw_Torque/1', 'Mux_tau/6', 'autorouting', 'on');
add_line(m, 'Mux_tau/1',     'BlueROV2_Model/1', 'autorouting', 'on');
add_line(m, 'Zero_nuc/1',    'BlueROV2_Model/2', 'autorouting', 'on');
add_line(m, 'Zero_nucdot/1', 'BlueROV2_Model/3', 'autorouting', 'on');
slx_logPort([m '/Mux_tau'], 1, 'tau_ext_in');
attachScopesAndLog(m, uut, {'nu','eta'}, 570);

slx_addAnnotation(m, ...
    sprintf(['【1级测试模块】BlueROV2_Model 开环动力学测试\n' ...
             '公式: ν̇ = ν̇_c + M⁻¹(τ_ext - C_RB·ν_r - C_A·ν_r - D(ν_r)·ν_r - g(η)),  η̇ = J(η)·ν\n' ...
             '使用方法: 直接点击 Run 运行开环阶跃/正弦推力响应；可修改 Surge_Step / Heave_Step / Yaw_Torque 测试6自由度运动']), ...
    [20 -85], 'gray');

finishTestModel(m, outDir, openModel);
end

% ==============================================================================
% LEVEL-2 TESTBENCHES (15): GUIDANCE (3)
% ==============================================================================
function buildL2DepthReference(outDir, openModel)
m = startTestModel('test_L2_Depth_Reference', '250');

uut = [m '/Depth_Reference'];
add_block('simulink/Ports & Subsystems/Subsystem', uut, ...
    'Position', [150 60 350 170], 'BackgroundColor', 'lightBlue');
populate_Guidance(uut, 'Depth_Reference');

attachScopesAndLog(m, uut, {'z_d','zdot_d'}, 450);

slx_addAnnotation(m, ...
    sprintf(['【2级测试模块】深度参考轨迹 Depth_Reference\n' ...
             '理论公式: 对分段深度指令 depthCommand 在每个区间施加时长 blendTime=6s 的梯形速度过渡，\n' ...
             '          积分得到 C¹ 连续期望深度 z_d(t) 与期望下潜速率 zdot_d(t)\n' ...
             '使用方法: 直接打开点击 Run；如需修改深度曲线，编辑 init_SIMblueROV2.m 中的 depthTime / depthCommand 后重新初始化']), ...
    [20 -95], 'lightBlue');

finishTestModel(m, outDir, openModel);
end

function buildL2ALOSGuidance(outDir, openModel)
m = startTestModel('test_L2_ALOS_Guidance', '80');

add_block('simulink/Sources/Ramp', [m '/North_Ramp'], 'Slope', '0.18', 'Start', '20', 'InitialOutput', '0', 'Position', [45 45 80 75]);
add_block('simulink/Sources/Ramp', [m '/East_Ramp'],  'Slope', '0.35', 'Start', '0',  'InitialOutput', '0', 'Position', [45 100 80 130]);
add_block('simulink/Sources/Constant', [m '/Rest4'],  'Value', '[1.4; 0; 0; 0]', 'Position', [35 155 110 180]);
add_block('simulink/Signal Routing/Mux', [m '/Mux_eta'], 'Inputs', '3', 'Position', [150 60 155 165]);
add_block('simulink/Discrete/Zero-Order Hold', [m '/ZOH'], 'SampleTime', 'simParams.guid.Ts', 'Position', [185 98 220 128]);

uut = [m '/ALOS_Guidance'];
add_block('simulink/Ports & Subsystems/Subsystem', uut, ...
    'Position', [275 55 475 170], 'BackgroundColor', 'lightBlue');
populate_Guidance(uut, 'ALOS_Guidance');

add_line(m, 'North_Ramp/1', 'Mux_eta/1', 'autorouting', 'on');
add_line(m, 'East_Ramp/1',  'Mux_eta/2', 'autorouting', 'on');
add_line(m, 'Rest4/1',      'Mux_eta/3', 'autorouting', 'on');
add_line(m, 'Mux_eta/1',    'ZOH/1');
add_line(m, 'ZOH/1',        'ALOS_Guidance/1');
slx_logPort([m '/ZOH'], 1, 'eta_in');
attachScopesAndLog(m, uut, {'psi_ref','y_e'}, 560);

slx_addAnnotation(m, ...
    sprintf(['【2级测试模块】自适应视线制导律 ALOS_Guidance (Fossen 2023)\n' ...
             '理论公式: [x_e; y_e] = R₂(π_h)^T·[N-x_k; E-y_k];  ψ_ref = π_h - β̂ - atan(y_e/Δ_h);\n' ...
             '          β̂[k+1] = β̂[k] + h·γ_h·Δ_h·y_e / hypot(Δ_h, y_e);  切换条件: d_k - x_e < R_switch\n' ...
             '使用方法: 直接点击 Run；修改 North_Ramp / East_Ramp 可观察航路点切换瞬间的 ψ_ref 阶跃与横向误差 y_e']), ...
    [20 -100], 'lightBlue');

finishTestModel(m, outDir, openModel);
end

function buildL2LOSObserver(outDir, openModel)
m = startTestModel('test_L2_LOS_Observer', '25');

add_block('simulink/Sources/Step', [m '/Step_psi_ref'], ...
    'Time', '3', 'Before', 'simParams.guid.psi0', 'After', 'simParams.guid.psi0 + pi/2', ...
    'SampleTime', 'simParams.guid.Ts', 'Position', [60 90 110 120]);

uut = [m '/LOS_Observer'];
add_block('simulink/Ports & Subsystems/Subsystem', uut, ...
    'Position', [200 55 390 160], 'BackgroundColor', 'lightBlue');
populate_Guidance(uut, 'LOS_Observer');

add_line(m, 'Step_psi_ref/1', 'LOS_Observer/1');
slx_logPort([m '/Step_psi_ref'], 1, 'psi_ref_in');
attachScopesAndLog(m, uut, {'psi_d','r_d'}, 480);

slx_addAnnotation(m, ...
    sprintf(['【2级测试模块】二阶临界阻尼LOS观测器 LOS_Observer\n' ...
             '理论公式 (ω_n = K_f + √K_f): ψ_d[k+1] = ψ_d[k] + h·r_d[k],\n' ...
             '          r_d[k+1] = sat(r_d[k] + h·(ω_n²·ssa(ψ_ref - ψ_d) - 2ω_n·r_d), ±r_max)\n' ...
             '使用方法: 直接点击 Run；在 t=3s 注入 90° 航向阶跃，观察 ψ_d 的无超调平滑过渡与 r_d 的 ±30°/s 限幅']), ...
    [20 -100], 'lightBlue');

finishTestModel(m, outDir, openModel);
end

% ==============================================================================
% LEVEL-2 TESTBENCHES (15): CONTROLLER (3)
% ==============================================================================
function buildL2DepthGradientCtrl(outDir, openModel)
m = startTestModel('test_L2_Depth_Gradient_Controller', '30');

add_block('simulink/Sources/Step', [m '/Step_z_d'], ...
    'Time', '5', 'Before', '1.4', 'After', '3.0', 'SampleTime', 'simParams.ctrl.Ts', 'Position', [50 35 90 65]);
add_block('simulink/Sources/Constant', [m '/Const_zdot_d'], 'Value', '0.05', 'Position', [50 90 95 115]);
add_block('simulink/Sources/Constant', [m '/Test_nu'],   'Value', '[0.2; 0; 0.02; 0; 0; 0]', 'Position', [30 140 165 165]);
add_block('simulink/Sources/Constant', [m '/Test_eta'],  'Value', '[0; 0; 1.6; 0.03; -0.05; 0]', 'Position', [30 190 165 215]);
add_block('simulink/Sources/Constant', [m '/Test_nu_c'], 'Value', '[0.05; 0.02; 0.02; 0; 0; 0]', 'Position', [30 240 165 265]);

uut = [m '/Depth_Gradient_Controller'];
add_block('simulink/Ports & Subsystems/Subsystem', uut, ...
    'Position', [250 40 475 265], 'BackgroundColor', 'green');
populate_Controller(uut, 'Depth_Gradient_Controller');

srcs = {'Step_z_d','Const_zdot_d','Test_nu','Test_eta','Test_nu_c'};
for i = 1:numel(srcs)
    add_line(m, [srcs{i} '/1'], ['Depth_Gradient_Controller/' num2str(i)], 'autorouting', 'on');
    slx_logPort([m '/' srcs{i}], 1, [srcs{i} '_in']);
end
attachScopesAndLog(m, uut, {'tau3'}, 565);

slx_addAnnotation(m, ...
    sprintf(['【2级测试模块】梯度下降深度控制器 Depth_Gradient_Controller\n' ...
             '理论公式: α_z = zdot_d - K_{p,z}(e_z + z_int/T_z);  σ = R(3,:)·[u;v;w_d] - α_z;  w_d[k+1] = w_d[k] - h·k_grad·σ·R₃₃;\n' ...
             '          τ_3 = (B-W)·R₃₃ + D₃₃(w_d - w_c) + K_{p,w}(w_d - w)\n' ...
             '使用方法: 直接点击 Run；在 t=5s 阶跃改变期望深度 z_d，观察垂荡控制力 τ_3 的变化（可调整 simParams.ctrl.Kp_z 等）']), ...
    [20 -100], 'green');

finishTestModel(m, outDir, openModel);
end

function buildL2HeadingPIDCtrl(outDir, openModel)
m = startTestModel('test_L2_Heading_PID_Controller', '20');

add_block('simulink/Sources/Step', [m '/Step_psi_d'], ...
    'Time', '4', 'Before', '0', 'After', '0.5', 'SampleTime', 'simParams.ctrl.Ts', 'Position', [50 40 90 70]);
add_block('simulink/Sources/Constant', [m '/Const_r_d'], 'Value', '0', 'Position', [50 95 95 120]);
add_block('simulink/Sources/Constant', [m '/Test_nu'],  'Value', '[0.2; 0; 0; 0; 0; 0.05]', 'Position', [30 145 165 170]);
add_block('simulink/Sources/Constant', [m '/Test_eta'], 'Value', '[0; 0; 1.4; 0; 0; 0.1]',  'Position', [30 195 165 220]);

uut = [m '/Heading_PID_Controller'];
add_block('simulink/Ports & Subsystems/Subsystem', uut, ...
    'Position', [250 40 465 225], 'BackgroundColor', 'green');
populate_Controller(uut, 'Heading_PID_Controller');

srcs = {'Step_psi_d','Const_r_d','Test_nu','Test_eta'};
for i = 1:numel(srcs)
    add_line(m, [srcs{i} '/1'], ['Heading_PID_Controller/' num2str(i)], 'autorouting', 'on');
    slx_logPort([m '/' srcs{i}], 1, [srcs{i} '_in']);
end
attachScopesAndLog(m, uut, {'tau6'}, 555);

slx_addAnnotation(m, ...
    sprintf(['【2级测试模块】航向 PID 控制器 Heading_PID_Controller\n' ...
             '理论公式: e_ψ = ssa(ψ - ψ_d),  ψ_int[k+1] = ψ_int[k] + h·e_ψ,\n' ...
             '          τ_6 = -K_{p,ψ}·e_ψ - K_{d,ψ}·(r - r_d) - K_{i,ψ}·ψ_int\n' ...
             '使用方法: 直接点击 Run；在 t=4s 施加 0.5 rad 航向阶跃，观察艏摇力矩 τ_6 的比例/微分/积分响应']), ...
    [20 -100], 'green');

finishTestModel(m, outDir, openModel);
end

function buildL2ThrustAllocation(outDir, openModel)
m = startTestModel('test_L2_Thrust_Allocation', '20');

add_block('simulink/Sources/Constant',  [m '/Tau1'], 'Value', '0.9', 'Position', [45 30 90 55]);
add_block('simulink/Sources/Constant',  [m '/Zero'], 'Value', '0',   'Position', [45 75 90 100]);
add_block('simulink/Sources/Ramp',      [m '/Tau3_Ramp'], 'Slope', '2.5', 'Start', '0', 'InitialOutput', '-5', 'Position', [50 115 85 145]);
add_block('simulink/Sources/Sine Wave', [m '/Tau6_Sine'], 'Amplitude', '1.2', 'Frequency', '0.6', 'Position', [50 165 85 195]);
add_block('simulink/Signal Routing/Mux', [m '/Mux_tau_cmd'], 'Inputs', '6', 'Position', [150 35 155 200]);

uut = [m '/Thrust_Allocation'];
add_block('simulink/Ports & Subsystems/Subsystem', uut, ...
    'Position', [240 50 450 190], 'BackgroundColor', 'orange');
populate_Controller(uut, 'Thrust_Allocation');

add_line(m, 'Tau1/1',      'Mux_tau_cmd/1', 'autorouting', 'on');
add_line(m, 'Zero/1',      'Mux_tau_cmd/2', 'autorouting', 'on');
add_line(m, 'Tau3_Ramp/1', 'Mux_tau_cmd/3', 'autorouting', 'on');
add_line(m, 'Zero/1',      'Mux_tau_cmd/4', 'autorouting', 'on');
add_line(m, 'Zero/1',      'Mux_tau_cmd/5', 'autorouting', 'on');
add_line(m, 'Tau6_Sine/1', 'Mux_tau_cmd/6', 'autorouting', 'on');
add_line(m, 'Mux_tau_cmd/1', 'Thrust_Allocation/1');
slx_logPort([m '/Mux_tau_cmd'], 1, 'tau_cmd_in');
attachScopesAndLog(m, uut, {'tau_ctrl','rpm_cmd','rpm'}, 540);

slx_addAnnotation(m, ...
    sprintf(['【2级测试模块】5轴推力分配与 T200 特性 Thrust_Allocation\n' ...
             '理论公式: f_cmd = B_c⁺·τ_cmd([1 2 3 4 6]);  rpm_cmd = 60·signedSqrt(f_cmd./k);\n' ...
             '          rpm = sat(rpm_cmd, [-3464.7, 3533.4]);  τ_ctrl = B·(k ⊙ n ⊙ |n|)\n' ...
             '使用方法: 直接点击 Run；加大 Tau3_Ramp 斜率可测试推进器饱和限幅及由此产生的实际推力截断']), ...
    [20 -100], 'orange');

finishTestModel(m, outDir, openModel);
end

% ==============================================================================
% LEVEL-2 TESTBENCHES (15): ENVIRONMENT (4)
% ==============================================================================
function buildL2OceanCurrent(outDir, openModel)
m = startTestModel('test_L2_Ocean_Current', '20');

add_block('simulink/Sources/Constant',  [m '/Pos0'],  'Value', '[0; 0; 2]', 'Position', [40 35 105 60]);
add_block('simulink/Sources/Sine Wave', [m '/Phi'],   'Amplitude', '0.1', 'Frequency', '0.5', 'Position', [50 80 85 110]);
add_block('simulink/Sources/Sine Wave', [m '/Theta'], 'Amplitude', '0.1', 'Frequency', '0.4', 'Position', [50 125 85 155]);
add_block('simulink/Sources/Ramp',      [m '/Psi'],   'Slope', '0.3', 'Start', '0', 'InitialOutput', '0', 'Position', [50 170 85 200]);
add_block('simulink/Signal Routing/Mux', [m '/Mux_eta'], 'Inputs', '4', 'Position', [150 45 155 195]);
add_block('simulink/Sources/Constant',   [m '/Test_nu'], 'Value', '[0.2; 0; 0; 0.05; -0.04; 0.3]', 'Position', [30 230 165 255]);

uut = [m '/Ocean_Current'];
add_block('simulink/Ports & Subsystems/Subsystem', uut, ...
    'Position', [245 75 450 215], 'BackgroundColor', 'cyan');
populate_Environment(uut, 'Ocean_Current');

add_line(m, 'Pos0/1',    'Mux_eta/1', 'autorouting', 'on');
add_line(m, 'Phi/1',     'Mux_eta/2', 'autorouting', 'on');
add_line(m, 'Theta/1',   'Mux_eta/3', 'autorouting', 'on');
add_line(m, 'Psi/1',     'Mux_eta/4', 'autorouting', 'on');
add_line(m, 'Mux_eta/1', 'Ocean_Current/1', 'autorouting', 'on');
add_line(m, 'Test_nu/1', 'Ocean_Current/2', 'autorouting', 'on');
slx_logPort([m '/Mux_eta'], 1, 'eta_in');
slx_logPort([m '/Test_nu'], 1, 'nu_in');
attachScopesAndLog(m, uut, {'nu_c','nu_c_dot'}, 540);

slx_addAnnotation(m, ...
    sprintf(['【2级测试模块】三维不可旋海流变换 Ocean_Current\n' ...
             '理论公式: v_c^b = R(φ,θ,ψ)^T·v_c^n,  ν_c = [v_c^b; 0₃],  ν̇_c = [v_c^b × ν₂; 0₃]\n' ...
             '使用方法: 直接点击 Run；通过旋转航向 Psi 与姿态角，验证体坐标系海流分量及科氏加速度项 ν̇_c']), ...
    [20 -95], 'cyan');

finishTestModel(m, outDir, openModel);
end

function buildL2WaveKinematics(outDir, openModel)
m = startTestModel('test_L2_Wave_Encounter_Kinematics', '20');

add_block('simulink/Sources/Constant', [m '/NE0'], 'Value', '[0; 0]', 'Position', [45 35 95 60]);
add_block('simulink/Sources/Ramp', [m '/Depth_Ramp'], 'Slope', '0.15', 'Start', '0', 'InitialOutput', '1.4', 'Position', [50 80 85 110]);
add_block('simulink/Sources/Constant', [m '/RP0'], 'Value', '[0; 0]', 'Position', [45 125 95 150]);
add_block('simulink/Sources/Ramp', [m '/Psi_Ramp'], 'Slope', '0.1', 'Start', '0', 'InitialOutput', '0', 'Position', [50 165 85 195]);
add_block('simulink/Signal Routing/Mux', [m '/Mux_eta'], 'Inputs', '4', 'Position', [145 45 150 190]);
add_block('simulink/Sources/Constant', [m '/Test_nu'], 'Value', '[0.25; 0; 0; 0; 0; 0.1]', 'Position', [30 225 165 250]);

uut = [m '/Wave_Encounter_Kinematics'];
add_block('simulink/Ports & Subsystems/Subsystem', uut, ...
    'Position', [240 60 470 235], 'BackgroundColor', 'yellow');
populate_Environment(uut, 'Wave_Encounter_Kinematics');

add_line(m, 'NE0/1',        'Mux_eta/1', 'autorouting', 'on');
add_line(m, 'Depth_Ramp/1', 'Mux_eta/2', 'autorouting', 'on');
add_line(m, 'RP0/1',        'Mux_eta/3', 'autorouting', 'on');
add_line(m, 'Psi_Ramp/1',   'Mux_eta/4', 'autorouting', 'on');
add_line(m, 'Mux_eta/1',    'Wave_Encounter_Kinematics/1', 'autorouting', 'on');
add_line(m, 'Test_nu/1',    'Wave_Encounter_Kinematics/2', 'autorouting', 'on');
slx_logPort([m '/Mux_eta'], 1, 'eta_in');

% Terminate matrix outputs cleanly while logging them to logsout
outNames = {'beta_RAO','att1_grid','att2_grid','cosPhase','sinPhase'};
for j = 1:numel(outNames)
    y = 65 + (j - 1) * 35;
    tBlk = [m '/Term_' outNames{j}];
    add_block('simulink/Sinks/Terminator', tBlk, 'Position', [560 y 580 y+20]);
    add_line(m, ['Wave_Encounter_Kinematics/' num2str(j)], ['Term_' outNames{j} '/1'], 'autorouting', 'on');
    slx_logPort(uut, j, outNames{j});
end

slx_addAnnotation(m, ...
    sprintf(['【2级测试模块】波浪遭遇运动学与深度衰减 Wave_Encounter_Kinematics (Ts = 0.10 s)\n' ...
             '理论公式: Ω_e = Ω - (Ω²/g)·U·cos(β_RAO);  Φ[k] = Φ[k-1] + (Ts/2)(Ω_e[k-1]+Ω_e[k]);  att₁ = exp(-k·Δz)\n' ...
             '使用方法: 直接点击 Run；输出为 [1×24] 浪向与 [100×24] 网格矩阵，已全部记录至 logsout 供 MATLAB 命令行检查']), ...
    [20 -95], 'yellow');

finishTestModel(m, outDir, openModel);
end

function buildL2WaveForce1st(outDir, openModel)
m = startTestModel('test_L2_Wave_Force_1stOrder_RAO', '20');

% Drive with synthetic [1 x 24] beta_RAO and [100 x 24] grids
add_block('simulink/Sources/Constant', [m '/Beta_Row'], ...
    'Value', 'mod(simParams.wave.beta_wave + simParams.wave.mu, 2*pi)', ...
    'VectorParams1D', 'off', 'SampleTime', 'simParams.wave.Ts', 'Position', [25 35 190 65]);
add_block('simulink/Sources/Constant', [m '/Att1_Grid'], ...
    'Value', 'ones(simParams.wave.nFreq, simParams.wave.nDir)', ...
    'VectorParams1D', 'off', 'SampleTime', 'simParams.wave.Ts', 'Position', [25 90 190 120]);
add_block('simulink/Sources/Digital Clock', [m '/Clock_Wave'], ...
    'SampleTime', 'simParams.wave.Ts', 'Position', [25 160 85 190]);
add_block('simulink/Math Operations/Gain', [m '/Omega_t'], ...
    'Gain', 'simParams.wave.Omega_grid', 'Position', [115 155 180 195]);
add_block('simulink/Math Operations/Trigonometric Function', [m '/SC_Phase'], ...
    'Operator', 'sincos', 'Position', [205 150 240 200]);

uut = [m '/Wave_Force_1stOrder_RAO'];
add_block('simulink/Ports & Subsystems/Subsystem', uut, ...
    'Position', [300 50 515 205], 'BackgroundColor', 'yellow');
populate_Environment(uut, 'Wave_Force_1stOrder_RAO');

add_line(m, 'Clock_Wave/1', 'Omega_t/1');
add_line(m, 'Omega_t/1',    'SC_Phase/1');
add_line(m, 'Beta_Row/1',   'Wave_Force_1stOrder_RAO/1', 'autorouting', 'on');
add_line(m, 'Att1_Grid/1',  'Wave_Force_1stOrder_RAO/2', 'autorouting', 'on');
add_line(m, 'SC_Phase/2',   'Wave_Force_1stOrder_RAO/3', 'autorouting', 'on');
add_line(m, 'SC_Phase/1',   'Wave_Force_1stOrder_RAO/4', 'autorouting', 'on');
attachScopesAndLog(m, uut, {'tau_wave1'}, 595);

slx_addAnnotation(m, ...
    sprintf(['【2级测试模块】一阶波浪力 2D 矩阵 RAO 合成 Wave_Force_1stOrder_RAO\n' ...
             '理论公式: τ_wave1(i) = Σ_ω Σ_μ att₁·Amp·[Re(RAO_i)·cos(Φ) - Im(RAO_i)·sin(Φ)]  (i = 1..6)\n' ...
             '使用方法: 直接点击 Run；在参考水深(att₁=1)、零航速条件下验证6自由度一阶波浪力时历']), ...
    [20 -95], 'yellow');

finishTestModel(m, outDir, openModel);
end

function buildL2WaveDrift2nd(outDir, openModel)
m = startTestModel('test_L2_Wave_Drift_2ndOrder_RAO', '20');

add_block('simulink/Sources/Ramp', [m '/Beta_Sweep'], ...
    'Slope', '0.3', 'Start', '0', 'InitialOutput', '0', 'Position', [25 45 65 75]);
add_block('simulink/Sources/Constant', [m '/TwoPi'], 'Value', '2*pi', 'Position', [25 90 65 115]);
add_block('simulink/Math Operations/Math Function', [m '/Mod_Beta'], ...
    'Operator', 'mod', 'Position', [95 55 130 95]);
add_block('simulink/Math Operations/Gain', [m '/To_Row'], ...
    'Gain', 'simParams.wave.ones_1_nDir', ...
    'Position', [155 55 215 95]);
add_block('simulink/Sources/Constant', [m '/Att2_Grid'], ...
    'Value', 'ones(simParams.wave.nFreq, simParams.wave.nDir)', ...
    'VectorParams1D', 'off', 'SampleTime', 'simParams.wave.Ts', 'Position', [55 140 215 170]);

uut = [m '/Wave_Drift_2ndOrder_RAO'];
add_block('simulink/Ports & Subsystems/Subsystem', uut, ...
    'Position', [285 55 500 185], 'BackgroundColor', 'yellow');
populate_Environment(uut, 'Wave_Drift_2ndOrder_RAO');

add_line(m, 'Beta_Sweep/1', 'Mod_Beta/1', 'autorouting', 'on');
add_line(m, 'TwoPi/1',      'Mod_Beta/2', 'autorouting', 'on');
add_line(m, 'Mod_Beta/1',   'To_Row/1');
add_line(m, 'To_Row/1',     'Wave_Drift_2ndOrder_RAO/1', 'autorouting', 'on');
add_line(m, 'Att2_Grid/1',  'Wave_Drift_2ndOrder_RAO/2', 'autorouting', 'on');
attachScopesAndLog(m, uut, {'tau_wave2'}, 585);

slx_addAnnotation(m, ...
    sprintf(['【2级测试模块】二阶平均波浪漂移力 Wave_Drift_2ndOrder_RAO\n' ...
             '理论公式: τ_wave2 = P₁₂₆ · Σ_ω Σ_μ att₂·H_drift(ω,β)·Amp²  (作用于纵荡/横荡/艏摇 [1,2,6])\n' ...
             '使用方法: 直接点击 Run；通过 Beta_Sweep 扫描浪向 0~2π，在 Scope 中观察各浪向下的二阶漂移力']), ...
    [20 -95], 'yellow');

finishTestModel(m, outDir, openModel);
end

% ==============================================================================
% LEVEL-2 TESTBENCHES (15): BLUEROV2_MODEL (5)
% ==============================================================================
function buildL2CRB(outDir, openModel)
m = startTestModel('test_L2_RigidBody_Coriolis_CRB', '15');

add_block('simulink/Sources/Constant', [m '/Test_nu_r'], ...
    'Value', '[0.5; -0.2; 0.1; 0.1; -0.05; 0.3]', 'Position', [35 55 185 85]);
add_block('simulink/Sources/Sine Wave', [m '/Yaw_Rate'], ...
    'Amplitude', '0.4', 'Frequency', '0.8', 'Position', [45 125 80 155]);
add_block('simulink/Sources/Constant', [m '/PQ_Const'], 'Value', '[0.1; -0.05]', 'Position', [35 170 110 195]);
add_block('simulink/Signal Routing/Mux', [m '/Mux_nu2'], 'Inputs', '2', 'Position', [155 130 160 190]);

uut = [m '/RigidBody_Coriolis_CRB'];
add_block('simulink/Ports & Subsystems/Subsystem', uut, ...
    'Position', [245 55 460 185], 'BackgroundColor', 'gray');
populate_BlueROV2_Model(uut, 'RigidBody_Coriolis_CRB');

add_line(m, 'PQ_Const/1',  'Mux_nu2/1', 'autorouting', 'on');
add_line(m, 'Yaw_Rate/1',  'Mux_nu2/2', 'autorouting', 'on');
add_line(m, 'Test_nu_r/1', 'RigidBody_Coriolis_CRB/1', 'autorouting', 'on');
add_line(m, 'Mux_nu2/1',   'RigidBody_Coriolis_CRB/2', 'autorouting', 'on');
slx_logPort([m '/Test_nu_r'], 1, 'nu_r_in');
slx_logPort([m '/Mux_nu2'],   1, 'nu2_in');
attachScopesAndLog(m, uut, {'CRB_nu_r'}, 545);

slx_addAnnotation(m, ...
    sprintf(['【2级测试模块】刚体科氏与向心力项 RigidBody_Coriolis_CRB (rbody.m)\n' ...
             '理论公式: v_G = H·ν_r;  C_RB(ν₂)·ν_r = H^T·[m·(ν₂×v_{G1}); v_{G2}×(I_G·ν₂)]\n' ...
             '使用方法: 直接点击 Run；修改 Test_nu_r 或 Yaw_Rate 观察刚体科氏力与陀螺力矩输出']), ...
    [20 -95], 'gray');

finishTestModel(m, outDir, openModel);
end

function buildL2CA(outDir, openModel)
m = startTestModel('test_L2_AddedMass_Coriolis_CA', '15');

add_block('simulink/Sources/Sine Wave', [m '/u_sine'], 'Amplitude', '0.5', 'Frequency', '0.6', 'Position', [45 35 80 65]);
add_block('simulink/Sources/Constant',  [m '/Rest5'],  'Value', '[-0.1; 0.15; 0.05; -0.05; 0.25]', 'Position', [35 90 175 115]);
add_block('simulink/Signal Routing/Mux', [m '/Mux_nur'], 'Inputs', '2', 'Position', [200 45 205 115]);

uut = [m '/AddedMass_Coriolis_CA'];
add_block('simulink/Ports & Subsystems/Subsystem', uut, ...
    'Position', [270 40 485 130], 'BackgroundColor', 'gray');
populate_BlueROV2_Model(uut, 'AddedMass_Coriolis_CA');

add_line(m, 'u_sine/1',  'Mux_nur/1', 'autorouting', 'on');
add_line(m, 'Rest5/1',   'Mux_nur/2', 'autorouting', 'on');
add_line(m, 'Mux_nur/1', 'AddedMass_Coriolis_CA/1');
slx_logPort([m '/Mux_nur'], 1, 'nu_r_in');
attachScopesAndLog(m, uut, {'CA_nu_r'}, 565);

slx_addAnnotation(m, ...
    sprintf(['【2级测试模块】附加质量科氏与向心力项 AddedMass_Coriolis_CA (m2c.m)\n' ...
             '理论公式: p_A = M_{A,sym}·ν_r = [p_{A1}; p_{A2}];  C_A(ν_r)·ν_r = [ν_{r2}×p_{A1}; ν_{r1}×p_{A1} + ν_{r2}×p_{A2}]\n' ...
             '使用方法: 直接点击 Run；在 Scope 中观察 Munk 力矩等附加质量科氏耦合项']), ...
    [20 -95], 'gray');

finishTestModel(m, outDir, openModel);
end

function buildL2Damping(outDir, openModel)
m = startTestModel('test_L2_Hydrodynamic_Damping_D', '15');

add_block('simulink/Sources/Ramp', [m '/Vel_Ramp'], ...
    'Slope', '0.1', 'Start', '0', 'InitialOutput', '-0.5', 'Position', [45 65 85 95]);
add_block('simulink/Math Operations/Gain', [m '/Vec6'], ...
    'Gain', '[1; 0.5; 0.5; 1; 1; 1]', 'Position', [125 60 195 100]);

uut = [m '/Hydrodynamic_Damping_D'];
add_block('simulink/Ports & Subsystems/Subsystem', uut, ...
    'Position', [260 40 480 120], 'BackgroundColor', 'gray');
populate_BlueROV2_Model(uut, 'Hydrodynamic_Damping_D');

add_line(m, 'Vel_Ramp/1', 'Vec6/1');
add_line(m, 'Vec6/1',     'Hydrodynamic_Damping_D/1');
slx_logPort([m '/Vec6'], 1, 'nu_r_in');
attachScopesAndLog(m, uut, {'D_nu_r'}, 560);

slx_addAnnotation(m, ...
    sprintf(['【2级测试模块】水动力线性与二次旋转阻尼 Hydrodynamic_Damping_D\n' ...
             '理论公式: D(ν_r)·ν_r = D_lin·ν_r + P_rot·(d_{nl,456} ⊙ ν_{r2} ⊙ |ν_{r2}|)\n' ...
             '使用方法: 直接点击 Run；观察平动通道的线性阻尼曲线与转动通道 [p,q,r] 的非线性二次阻尼曲线']), ...
    [20 -95], 'gray');

finishTestModel(m, outDir, openModel);
end

function buildL2Restoring(outDir, openModel)
m = startTestModel('test_L2_Restoring_Forces_g', '20');

add_block('simulink/Sources/Sine Wave', [m '/Roll_Sine'],  'Amplitude', '0.3', 'Frequency', '0.5', 'Position', [45 35 80 65]);
add_block('simulink/Sources/Sine Wave', [m '/Pitch_Sine'], 'Amplitude', '0.25', 'Frequency', '0.35', 'Position', [45 85 80 115]);
add_block('simulink/Sources/Constant',  [m '/Yaw0'],       'Value', '0', 'Position', [45 135 80 160]);
add_block('simulink/Signal Routing/Mux', [m '/Mux_att'],   'Inputs', '3', 'Position', [145 45 150 155]);

uut = [m '/Restoring_Forces_g'];
add_block('simulink/Ports & Subsystems/Subsystem', uut, ...
    'Position', [230 55 445 145], 'BackgroundColor', 'gray');
populate_BlueROV2_Model(uut, 'Restoring_Forces_g');

add_line(m, 'Roll_Sine/1',  'Mux_att/1', 'autorouting', 'on');
add_line(m, 'Pitch_Sine/1', 'Mux_att/2', 'autorouting', 'on');
add_line(m, 'Yaw0/1',       'Mux_att/3', 'autorouting', 'on');
add_line(m, 'Mux_att/1',    'Restoring_Forces_g/1');
slx_logPort([m '/Mux_att'], 1, 'att_in');
attachScopesAndLog(m, uut, {'g_eta'}, 530);

slx_addAnnotation(m, ...
    sprintf(['【2级测试模块】静水恢复力与力矩向量 Restoring_Forces_g (gvect.m)\n' ...
             '理论公式: g(η) = [-(W-B)·r₃; r₃ × (r_{bG}·W - r_{bB}·B)],  r₃ = R(3,:)^T\n' ...
             '使用方法: 直接点击 Run；修改 Roll_Sine / Pitch_Sine 幅值观察重力/浮力恢复力及稳心回复力矩']), ...
    [20 -95], 'gray');

finishTestModel(m, outDir, openModel);
end

function buildL2Kinematics6DOF(outDir, openModel)
m = startTestModel('test_L2_Kinematics_6DOF', '20');

add_block('simulink/Sources/Constant', [m '/Test_nu'], ...
    'Value', '[0.4; 0.05; 0.1; 0.02; -0.02; 0.15]', 'Position', [35 55 185 85]);
add_block('simulink/Sources/Sine Wave', [m '/Phi_s'],   'Amplitude', '0.1', 'Frequency', '0.4', 'Position', [45 115 80 145]);
add_block('simulink/Sources/Sine Wave', [m '/Theta_s'], 'Amplitude', '0.08', 'Frequency', '0.3', 'Position', [45 160 80 190]);
add_block('simulink/Sources/Ramp',      [m '/Psi_r'],   'Slope', '0.15', 'Start', '0', 'InitialOutput', '0', 'Position', [45 205 80 235]);
add_block('simulink/Signal Routing/Mux', [m '/Mux_att'], 'Inputs', '3', 'Position', [150 120 155 230]);

uut = [m '/Kinematics_6DOF'];
add_block('simulink/Ports & Subsystems/Subsystem', uut, ...
    'Position', [240 65 445 190], 'BackgroundColor', 'lightBlue');
populate_BlueROV2_Model(uut, 'Kinematics_6DOF');

add_line(m, 'Phi_s/1',    'Mux_att/1', 'autorouting', 'on');
add_line(m, 'Theta_s/1',  'Mux_att/2', 'autorouting', 'on');
add_line(m, 'Psi_r/1',    'Mux_att/3', 'autorouting', 'on');
add_line(m, 'Test_nu/1',  'Kinematics_6DOF/1', 'autorouting', 'on');
add_line(m, 'Mux_att/1',  'Kinematics_6DOF/2', 'autorouting', 'on');
slx_logPort([m '/Test_nu'], 1, 'nu_in');
slx_logPort([m '/Mux_att'], 1, 'att_in');
attachScopesAndLog(m, uut, {'eta_dot'}, 530);

slx_addAnnotation(m, ...
    sprintf(['【2级测试模块】六自由度运动学变换 Kinematics_6DOF (eulerang.m)\n' ...
             '理论公式: η̇ = [ṗ^n; Θ̇] = [R_zyx(φ,θ,ψ)·ν₁; T_zyx(φ,θ)·ν₂]\n' ...
             '使用方法: 直接点击 Run；观察体坐标系速度 ν 在变化欧拉角下投影到 NED 的位置与姿态变化率 η̇']), ...
    [20 -95], 'lightBlue');

finishTestModel(m, outDir, openModel);
end

% ==============================================================================
% COMMON HELPERS
% ==============================================================================
function mName = startTestModel(mName, stopTimeStr)
if bdIsLoaded(mName), close_system(mName, 0); end
wState = warning('off', 'Simulink:Engine:ModelNameShadowing');
cObj = onCleanup(@() warning(wState)); %#ok<NASGU>
new_system(mName);
slx_configureAutoInit(mName, stopTimeStr);
end

function attachScopesAndLog(mName, uutPath, outNames, xPos)
[~, uutShort] = fileparts(uutPath);
for j = 1:numel(outNames)
    y = 45 + (j - 1) * 55;
    sName = ['Scope_' outNames{j}];
    add_block('simulink/Sinks/Scope', [mName '/' sName], 'Position', [xPos y xPos+35 y+30]);
    hLine = add_line(mName, [uutShort '/' num2str(j)], [sName '/1'], 'autorouting', 'on');
    set_param(hLine, 'Name', outNames{j});
    slx_logPort(uutPath, j, outNames{j});
end
end

function finishTestModel(mName, outDir, openModel)
mFile = fullfile(outDir, [mName '.slx']);
save_system(mName, mFile);
fprintf('  [OK] Saved: %s\n', mFile);
if openModel
    open_system(mName);
else
    close_system(mName, 0);
end
end
