function build_SIMblueROV2_top(openModel, populateInternals)
% build_SIMblueROV2_top  Build the clean 4-module Top-Level Simulink system
% for BlueROV2 (SIMblueROV2_System.slx, MATLAB R2026a).
%
% Top-Level Architecture (4 Functional Modules + Native Signal Logging):
%   1. Guidance       (Ts = 0.05s) : eta -> [z_d, zdot_d, psi_d, r_d, y_e]
%   2. Controller     (Ts = 0.05s) : [z_d, zdot_d, psi_d, r_d, nu, eta, nu_c]
%                                    -> [tau_ctrl, tau_cmd, rpm_cmd, rpm]
%   3. Environment    (Mixed)      : [eta, nu]
%                                    -> [nu_c, nu_c_dot, tau_wave1, tau_wave2]
%   4. BlueROV2_Model (Continuous) : [tau_ext, nu_c, nu_c_dot] -> [nu, eta]
%
% Features:
%   - Signal Logging (logsout): All key signals are logged directly on signal
%     lines (no bulky Signal_Logging subsystem).
%   - Observer-Ready Feedback Corridor: State outputs (nu, eta) pass through
%     dedicated Feedback Goto tags on the right of BlueROV2_Model so you can
%     easily insert a state observer between BlueROV2_Model and Controller/Guidance.
%   - Standalone Runnable: PreLoadFcn & InitFcn automatically locate and run
%     init_SIMblueROV2.m when you open and run SIMblueROV2_System.slx directly.
%
% Usage:
%   build_SIMblueROV2_top();             % Build full runnable model & open
%   build_SIMblueROV2_top(false, true);  % Build full model without opening GUI

if nargin < 1, openModel = true; end
if nargin < 2, populateInternals = true; end

thisDir = fileparts(mfilename('fullpath'));
addpath(thisDir);
addpath(fullfile(thisDir, 'builders'));

modelName = 'SIMblueROV2_System';
modelFile = fullfile(thisDir, [modelName '.slx']);

init_SIMblueROV2();

if bdIsLoaded(modelName)
    close_system(modelName, 0);
end

wState = warning('off', 'Simulink:Engine:ModelNameShadowing');
cObj = onCleanup(@() warning(wState)); %#ok<NASGU>
new_system(modelName);

% ------------------------------------------------------------------------------
% 1. SOLVER, SIGNAL LOGGING (logsout) & STANDALONE AUTO-INIT CALLBACKS
% ------------------------------------------------------------------------------
slx_configureAutoInit(modelName, 'simParams.T_final');

% ------------------------------------------------------------------------------
% 2. CREATE THE 4 TOP-LEVEL MODULES (Clean Forward Chain + Environment Row)
% ------------------------------------------------------------------------------
guidPath  = [modelName '/Guidance'];
ctrlPath  = [modelName '/Controller'];
plantPath = [modelName '/BlueROV2_Model'];
envPath   = [modelName '/Environment'];

add_block('simulink/Ports & Subsystems/Subsystem', guidPath, ...
    'Position', [120 90 315 280], 'BackgroundColor', 'lightBlue');
add_block('simulink/Ports & Subsystems/Subsystem', ctrlPath, ...
    'Position', [480 80 700 310], 'BackgroundColor', 'green');
add_block('simulink/Ports & Subsystems/Subsystem', plantPath, ...
    'Position', [900 110 1120 310], 'BackgroundColor', 'gray');
add_block('simulink/Ports & Subsystems/Subsystem', envPath, ...
    'Position', [520 430 755 595], 'BackgroundColor', 'cyan');

if populateInternals
    populate_Guidance(guidPath);
    populate_Controller(ctrlPath);
    populate_Environment(envPath);
    populate_BlueROV2_Model(plantPath);
else
    createStubPorts(guidPath, ...
        {{'eta','6'}}, ...
        {{'z_d','1','simParams.guid.depthCommand(1)','simParams.guid.Ts'}, ...
         {'zdot_d','1','0','simParams.guid.Ts'}, ...
         {'psi_d','1','simParams.guid.psi0','simParams.guid.Ts'}, ...
         {'r_d','1','0','simParams.guid.Ts'}, ...
         {'y_e','1','0','simParams.guid.Ts'}});
    createStubPorts(ctrlPath, ...
        {{'z_d','1'},{'zdot_d','1'},{'psi_d','1'},{'r_d','1'}, ...
         {'nu','6'},{'eta','6'},{'nu_c','6'}}, ...
        {{'tau_ctrl','6','zeros(6,1)','simParams.ctrl.Ts'}, ...
         {'tau_cmd','6','zeros(6,1)','simParams.ctrl.Ts'}, ...
         {'rpm_cmd','6','zeros(6,1)','simParams.ctrl.Ts'}, ...
         {'rpm','6','zeros(6,1)','simParams.ctrl.Ts'}});
    createStubPorts(envPath, ...
        {{'eta','6'},{'nu','6'}}, ...
        {{'nu_c','6','zeros(6,1)','0'}, ...
         {'nu_c_dot','6','zeros(6,1)','0'}, ...
         {'tau_wave1','6','zeros(6,1)','simParams.wave.Ts'}, ...
         {'tau_wave2','6','zeros(6,1)','simParams.wave.Ts'}});
    createStubPorts(plantPath, ...
        {{'tau_ext','6'},{'nu_c','6'},{'nu_c_dot','6'}}, ...
        {{'nu','6','simParams.plant.nu0','0'}, ...
         {'eta','6','simParams.plant.eta0','0'}});
end

% ------------------------------------------------------------------------------
% 3. EXTERNAL WRENCH SUMMATION (tau_ext = tau_ctrl + tau_wave1 + tau_wave2)
% ------------------------------------------------------------------------------
add_block('simulink/Math Operations/Sum', [modelName '/Sum_Tau_Ext'], ...
    'Position', [795 100 825 190], ...
    'IconShape', 'rectangular', ...
    'Inputs', '+++');

% ------------------------------------------------------------------------------
% 4. CLEAN FEEDBACK BUS TAGS (Observer-Friendly, Zero Crossing Clutter)
% ------------------------------------------------------------------------------
% State feedback outputs (insert an Observer right before Goto_nu / Goto_eta!)
add_block('simulink/Signal Routing/Goto', [modelName '/Goto_nu'], ...
    'GotoTag', 'nu_fb', 'Position', [1210 148 1280 172], 'BackgroundColor', 'lightBlue');
add_block('simulink/Signal Routing/Goto', [modelName '/Goto_eta'], ...
    'GotoTag', 'eta_fb', 'Position', [1210 248 1280 272], 'BackgroundColor', 'lightBlue');
add_block('simulink/Signal Routing/Goto', [modelName '/Goto_nu_c'], ...
    'GotoTag', 'nu_c_fb', 'Position', [825 438 895 462], 'BackgroundColor', 'cyan');

% Local From tags next to Guidance, Controller, Environment
add_block('simulink/Signal Routing/From', [modelName '/From_eta_Guid'], ...
    'GotoTag', 'eta_fb', 'Position', [20 173 90 197], 'BackgroundColor', 'lightBlue');

add_block('simulink/Signal Routing/From', [modelName '/From_nu_Ctrl'], ...
    'GotoTag', 'nu_fb', 'Position', [375 218 445 242], 'BackgroundColor', 'lightBlue');
add_block('simulink/Signal Routing/From', [modelName '/From_eta_Ctrl'], ...
    'GotoTag', 'eta_fb', 'Position', [375 253 445 277], 'BackgroundColor', 'lightBlue');
add_block('simulink/Signal Routing/From', [modelName '/From_nuc_Ctrl'], ...
    'GotoTag', 'nu_c_fb', 'Position', [375 288 445 312], 'BackgroundColor', 'cyan');

add_block('simulink/Signal Routing/From', [modelName '/From_eta_Env'], ...
    'GotoTag', 'eta_fb', 'Position', [415 460 485 484], 'BackgroundColor', 'lightBlue');
add_block('simulink/Signal Routing/From', [modelName '/From_nu_Env'], ...
    'GotoTag', 'nu_fb', 'Position', [415 540 485 564], 'BackgroundColor', 'lightBlue');

% Neat terminators for diagnostic-only logged outputs (no unconnected warnings)
add_block('simulink/Sinks/Terminator', [modelName '/Term_ye'], ...
    'Position', [355 250 375 270]);
add_block('simulink/Sinks/Terminator', [modelName '/Term_tau_cmd'], ...
    'Position', [740 160 760 180]);
add_block('simulink/Sinks/Terminator', [modelName '/Term_rpm_cmd'], ...
    'Position', [740 218 760 238]);
add_block('simulink/Sinks/Terminator', [modelName '/Term_rpm'], ...
    'Position', [740 276 760 296]);

% ------------------------------------------------------------------------------
% 5. SIGNAL WIRING & NATIVE SIGNAL LINE LOGGING (logsout)
% ------------------------------------------------------------------------------
% Guidance -> Controller
connectNamed(modelName, 'Guidance/1', 'Controller/1', 'z_d');
connectNamed(modelName, 'Guidance/2', 'Controller/2', 'zdot_d');
connectNamed(modelName, 'Guidance/3', 'Controller/3', 'psi_d');
connectNamed(modelName, 'Guidance/4', 'Controller/4', 'r_d');
connectNamed(modelName, 'Guidance/5', 'Term_ye/1',    'y_e');

% Controller -> Sum_Tau_Ext & diagnostic terminators
connectNamed(modelName, 'Controller/1', 'Sum_Tau_Ext/1',  'tau_ctrl');
connectNamed(modelName, 'Controller/2', 'Term_tau_cmd/1', 'tau_cmd');
connectNamed(modelName, 'Controller/3', 'Term_rpm_cmd/1', 'rpm_cmd');
connectNamed(modelName, 'Controller/4', 'Term_rpm/1',     'rpm');

% Environment -> BlueROV2_Model & Sum_Tau_Ext
connectNamed(modelName, 'Environment/1', 'BlueROV2_Model/2', 'nu_c');
add_line(modelName,     'Environment/1', 'Goto_nu_c/1',      'autorouting', 'on');
connectNamed(modelName, 'Environment/2', 'BlueROV2_Model/3', 'nu_c_dot');
connectNamed(modelName, 'Environment/3', 'Sum_Tau_Ext/2',    'tau_wave1');
connectNamed(modelName, 'Environment/4', 'Sum_Tau_Ext/3',    'tau_wave2');

% Sum_Tau_Ext -> BlueROV2_Model -> Feedback Goto tags
connectNamed(modelName, 'Sum_Tau_Ext/1',    'BlueROV2_Model/1', 'tau_ext');
connectNamed(modelName, 'BlueROV2_Model/1', 'Goto_nu/1',        'nu');
connectNamed(modelName, 'BlueROV2_Model/2', 'Goto_eta/1',       'eta');

% From tags -> Guidance, Controller, Environment
add_line(modelName, 'From_eta_Guid/1', 'Guidance/1',    'autorouting', 'on');
add_line(modelName, 'From_nu_Ctrl/1',  'Controller/5',  'autorouting', 'on');
add_line(modelName, 'From_eta_Ctrl/1', 'Controller/6',  'autorouting', 'on');
add_line(modelName, 'From_nuc_Ctrl/1', 'Controller/7',  'autorouting', 'on');
add_line(modelName, 'From_eta_Env/1',  'Environment/1', 'autorouting', 'on');
add_line(modelName, 'From_nu_Env/1',   'Environment/2', 'autorouting', 'on');

% Enable native Simulink Signal Logging (logsout) on all 13 signals
slx_logPort(guidPath,  1, 'z_d');
slx_logPort(guidPath,  2, 'zdot_d');
slx_logPort(guidPath,  3, 'psi_d');
slx_logPort(guidPath,  4, 'r_d');
slx_logPort(guidPath,  5, 'y_e');

slx_logPort(ctrlPath,  1, 'tau_ctrl');
slx_logPort(ctrlPath,  2, 'tau_cmd');
slx_logPort(ctrlPath,  3, 'rpm_cmd');
slx_logPort(ctrlPath,  4, 'rpm');

slx_logPort(envPath,   1, 'nu_c');
slx_logPort(envPath,   3, 'tau_wave1');
slx_logPort(envPath,   4, 'tau_wave2');

slx_logPort(plantPath, 1, 'nu');
slx_logPort(plantPath, 2, 'eta');

% ------------------------------------------------------------------------------
% 6. TOP-LEVEL ANNOTATIONS (Architecture, Auto-Init & Observer Insertion Guide)
% ------------------------------------------------------------------------------
slx_addAnnotation(modelName, ...
    sprintf(['BlueROV2 纯 Simulink 闭环仿真系统 (SIMblueROV2_System, 对应 CRAFT/ROV/SIMblueROV2.m)\n' ...
             '• 求解器: Fixed-step ode4 (RK4), 步长 h = 0.05 s, 时长 T = 250 s\n' ...
             '• 自动初始化: 打开并点击 Run 即可运行 (PreLoadFcn/InitFcn 自动加载 init_SIMblueROV2.m -> simParams)\n' ...
             '• 信号记录: 已通过原生 Signal Logging 记录全部 14 路核心信号至 logsout (可在 Simulation Data Inspector 查看)']), ...
    [20 -35], 'white');

slx_addAnnotation(modelName, ...
    sprintf(['[状态观测器预留接入点]\n' ...
             '后续加入观测器时，只需在\n' ...
             'BlueROV2_Model 输出 (nu, eta) 与\n' ...
             'Goto_nu / Goto_eta 之间串联观测器即可']), ...
    [1140 315], 'yellow');

% ------------------------------------------------------------------------------
% 7. SAVE MODEL (+ APPLY CHINESE SIGNAL LABELS & 3-D ANIMATION)
% ------------------------------------------------------------------------------
save_system(modelName, modelFile);
if populateInternals
    annotate_and_add_anim(modelName, false);
end
modeStr = 'FULL 4-MODULE PURE-SIMULINK + 3D ANIMATION';
if ~populateInternals, modeStr = 'STUB SKELETON'; end
fprintf('[build_SIMblueROV2_top] Saved (%s): %s\n', modeStr, modelFile);

if openModel
    open_system(modelName);
else
    close_system(modelName, 0);
end

end

% ==============================================================================
% LOCAL HELPERS
% ==============================================================================
function connectNamed(modelName, srcPort, dstPort, sigName)
hLine = add_line(modelName, srcPort, dstPort, 'autorouting', 'on');
set_param(hLine, 'Name', sigName);
end

function createStubPorts(subPath, inList, outList)
slx_clearSubsystem(subPath);
for i = 1:numel(inList)
    y = 40 + (i - 1) * 50;
    add_block('simulink/Ports & Subsystems/In1', [subPath '/' inList{i}{1}], ...
        'Port', num2str(i), 'PortDimensions', inList{i}{2}, 'SampleTime', '-1', ...
        'Position', [40 y 70 y+14]);
    add_block('simulink/Sinks/Terminator', [subPath '/Term_' inList{i}{1}], ...
        'Position', [140 y-3 160 y+17]);
    add_line(subPath, [inList{i}{1} '/1'], ['Term_' inList{i}{1} '/1']);
end
for j = 1:numel(outList)
    y = 40 + (j - 1) * 50;
    add_block('simulink/Sources/Constant', [subPath '/Stub_' outList{j}{1}], ...
        'Value', outList{j}{3}, 'SampleTime', outList{j}{4}, ...
        'Position', [260 y-8 360 y+22]);
    add_block('simulink/Ports & Subsystems/Out1', [subPath '/' outList{j}{1}], ...
        'Port', num2str(j), 'PortDimensions', outList{j}{2}, ...
        'Position', [430 y 460 y+14]);
    add_line(subPath, ['Stub_' outList{j}{1} '/1'], [outList{j}{1} '/1']);
end
end
