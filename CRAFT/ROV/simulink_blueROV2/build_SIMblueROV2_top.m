function build_SIMblueROV2_top(openModel, populateInternals)
% build_SIMblueROV2_top  Build the streamlined 5-module Top-Level Simulink
% system for BlueROV2 (SIMblueROV2_System.slx, MATLAB R2026a).
%
% Top-Level Architecture (5 Subsystems + External Wrench Sum):
%   1. Guidance        (Ts = 0.05s) : eta -> [z_d, zdot_d, psi_d, r_d, y_e]
%   2. Controller      (Ts = 0.05s) : [z_d, zdot_d, psi_d, r_d, nu, eta, nu_c]
%                                     -> [tau_ctrl, tau_cmd, rpm_cmd, rpm]
%   3. Environment     (Mixed)      : [eta, nu]
%                                     -> [nu_c, nu_c_dot, tau_wave1, tau_wave2]
%   4. BlueROV2_Model  (Continuous) : [tau_ext, nu_c, nu_c_dot] -> [nu, eta]
%   5. Signal_Logging  (Ts = 0.05s) : logs 45-col simdata_slx + live Scopes
%
% Usage:
%   build_SIMblueROV2_top();             % Build full runnable model & open
%   build_SIMblueROV2_top(false, true);  % Build full model without opening GUI
%   build_SIMblueROV2_top(true, false);  % Build interface-only stub skeleton

if nargin < 1, openModel = true; end
if nargin < 2, populateInternals = true; end

thisDir = fileparts(mfilename('fullpath'));
addpath(thisDir);
addpath(fullfile(thisDir, 'builders'));

modelName = 'SIMblueROV2_System';
modelFile = fullfile(thisDir, [modelName '.slx']);

% Initialize parameters in base workspace
init_SIMblueROV2();

if bdIsLoaded(modelName)
    close_system(modelName, 0);
end

new_system(modelName);

% ------------------------------------------------------------------------------
% 1. SOLVER & MODEL CONFIGURATION (Matches rk4(..., h=0.05) in SIMblueROV2.m)
% ------------------------------------------------------------------------------
set_param(modelName, ...
    'SolverType', 'Fixed-step', ...
    'Solver', 'ode4', ...
    'FixedStep', 'simParams.h', ...
    'EnableMultiTasking', 'off', ...
    'StartTime', '0', ...
    'StopTime', 'simParams.T_final', ...
    'PreLoadFcn', 'init_SIMblueROV2;', ...
    'SaveTime', 'on', ...
    'TimeSaveName', 'tout', ...
    'SaveOutput', 'off');

% ------------------------------------------------------------------------------
% 2. CREATE THE 5 TOP-LEVEL SUBSYSTEMS
% ------------------------------------------------------------------------------
guidPath  = [modelName '/Guidance'];
ctrlPath  = [modelName '/Controller'];
envPath   = [modelName '/Environment'];
plantPath = [modelName '/BlueROV2_Model'];
logPath   = [modelName '/Signal_Logging'];

add_block('simulink/Ports & Subsystems/Subsystem', guidPath, ...
    'Position', [60 70 250 250], 'BackgroundColor', 'lightBlue');
add_block('simulink/Ports & Subsystems/Subsystem', ctrlPath, ...
    'Position', [340 60 555 280], 'BackgroundColor', 'green');
add_block('simulink/Ports & Subsystems/Subsystem', envPath, ...
    'Position', [340 365 555 525], 'BackgroundColor', 'cyan');
add_block('simulink/Ports & Subsystems/Subsystem', plantPath, ...
    'Position', [730 165 950 365], 'BackgroundColor', 'gray');
add_block('simulink/Ports & Subsystems/Subsystem', logPath, ...
    'Position', [1060 55 1255 465], 'BackgroundColor', 'white');

if populateInternals
    populate_Guidance(guidPath);
    populate_Controller(ctrlPath);
    populate_Environment(envPath);
    populate_BlueROV2_Model(plantPath);
    populate_Signal_Logging(logPath);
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
    populate_Signal_Logging(logPath);
end

% ------------------------------------------------------------------------------
% 3. TOTAL EXTERNAL WRENCH SUMMATION (tau_ext = tau_ctrl + tau_wave1 + tau_wave2)
% ------------------------------------------------------------------------------
add_block('simulink/Math Operations/Sum', [modelName '/Sum_Tau_Ext'], ...
    'Position', [635 160 665 240], ...
    'IconShape', 'rectangular', ...
    'Inputs', '+++');

% ------------------------------------------------------------------------------
% 4. TOP-LEVEL SIGNAL WIRING & LABELS
% ------------------------------------------------------------------------------
% Guidance -> Controller
connectNamed(modelName, 'Guidance/1', 'Controller/1', 'z_d');
connectNamed(modelName, 'Guidance/2', 'Controller/2', 'zdot_d');
connectNamed(modelName, 'Guidance/3', 'Controller/3', 'psi_d');
connectNamed(modelName, 'Guidance/4', 'Controller/4', 'r_d');

% Controller + Environment Waves -> Sum_Tau_Ext -> BlueROV2_Model
connectNamed(modelName, 'Controller/1',  'Sum_Tau_Ext/1', 'tau_ctrl');
connectNamed(modelName, 'Environment/3', 'Sum_Tau_Ext/2', 'tau_wave1');
connectNamed(modelName, 'Environment/4', 'Sum_Tau_Ext/3', 'tau_wave2');
connectNamed(modelName, 'Sum_Tau_Ext/1', 'BlueROV2_Model/1', 'tau_ext');

% Environment Current -> BlueROV2_Model & Controller
connectNamed(modelName, 'Environment/1', 'BlueROV2_Model/2', 'nu_c');
connectNamed(modelName, 'Environment/2', 'BlueROV2_Model/3', 'nu_c_dot');
add_line(modelName,     'Environment/1', 'Controller/7', 'autorouting', 'on');

% BlueROV2_Model State Feedback (nu, eta) -> Guidance, Controller, Environment
connectNamed(modelName, 'BlueROV2_Model/1', 'Controller/5',  'nu');
add_line(modelName,     'BlueROV2_Model/1', 'Environment/2', 'autorouting', 'on');

connectNamed(modelName, 'BlueROV2_Model/2', 'Guidance/1',    'eta');
add_line(modelName,     'BlueROV2_Model/2', 'Controller/6',  'autorouting', 'on');
add_line(modelName,     'BlueROV2_Model/2', 'Environment/1', 'autorouting', 'on');

% Signal Logging (10 signals -> 45-col simdata_slx)
add_line(modelName, 'Guidance/1',       'Signal_Logging/1',  'autorouting', 'on'); % z_d
add_line(modelName, 'Guidance/3',       'Signal_Logging/2',  'autorouting', 'on'); % psi_d
add_line(modelName, 'Guidance/5',       'Signal_Logging/3',  'autorouting', 'on'); % y_e
add_line(modelName, 'BlueROV2_Model/1', 'Signal_Logging/4',  'autorouting', 'on'); % nu (6)
add_line(modelName, 'BlueROV2_Model/2', 'Signal_Logging/5',  'autorouting', 'on'); % eta (6)
add_line(modelName, 'Controller/2',     'Signal_Logging/6',  'autorouting', 'on'); % tau_cmd (6)
add_line(modelName, 'Environment/3',    'Signal_Logging/7',  'autorouting', 'on'); % tau_wave1 (6)
add_line(modelName, 'Environment/4',    'Signal_Logging/8',  'autorouting', 'on'); % tau_wave2 (6)
add_line(modelName, 'Controller/3',     'Signal_Logging/9',  'autorouting', 'on'); % rpm_cmd (6)
add_line(modelName, 'Controller/4',     'Signal_Logging/10', 'autorouting', 'on'); % rpm (6)

% ------------------------------------------------------------------------------
% 5. SAVE MODEL
% ------------------------------------------------------------------------------
save_system(modelName, modelFile);
modeStr = 'FULL PURE-SIMULINK';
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
