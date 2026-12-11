function build_testbenches(openModels)
% build_testbenches  Create 4 standalone, detached Simulink testbench models—
% one for each functional module—sharing the EXACT same internal pure-Simulink
% implementation (populate_*) as SIMblueROV2_System.slx, but driven by
% independent custom test inputs so each module can be tested and tuned
% completely standalone!
%
% Generated Testbench Models (in CRAFT/ROV/simulink_blueROV2/testbenches/):
%   1. test_Guidance.slx       (Synthetic NE path -> Guidance -> Scopes + test_guid_out)
%   2. test_Controller.slx     (Step/sine setpoints + states -> Controller -> Scopes + test_ctrl_out)
%   3. test_Environment.slx    (Synthetic maneuvering pose/vel -> Environment -> Scopes + test_env_out)
%   4. test_BlueROV2_Model.slx (Open-loop wrench + current -> BlueROV2_Model -> Scopes + test_plant_out)
%
% Usage:
%   build_testbenches();       % Build all 4 testbenches without opening GUIs
%   build_testbenches(true);   % Build and open all 4 testbenches

if nargin < 1
    openModels = false;
end

thisDir = fileparts(mfilename('fullpath'));
addpath(thisDir);
addpath(fullfile(thisDir, 'builders'));

tbDir = fullfile(thisDir, 'testbenches');
if ~exist(tbDir, 'dir')
    mkdir(tbDir);
end

init_SIMblueROV2();

buildTestGuidance(tbDir, openModels);
buildTestController(tbDir, openModels);
buildTestEnvironment(tbDir, openModels);
buildTestBlueROV2Model(tbDir, openModels);

fprintf('[build_testbenches] Built all 4 standalone module testbenches in %s\n', tbDir);
end

% ==============================================================================
% 1. STANDALONE TESTBENCH: test_Guidance.slx
%    Drives Guidance with a synthetic moving North-East path (independent of
%    the ROV plant) so you can verify depth reference, waypoint switching,
%    cross-track error, crab-angle adaptation, and LOS heading filtering.
% ==============================================================================
function buildTestGuidance(tbDir, openModel)
mName = 'test_Guidance';
mFile = fullfile(tbDir, [mName '.slx']);
if bdIsLoaded(mName), close_system(mName, 0); end
new_system(mName);

configureCommonSolver(mName, '80');

% Independent synthetic trajectory eta(t) = [N(t); E(t); 2; 0; 0; 0]
% Moves East toward wpt 2 (0, 9), then diagonally toward wpt 3 (9, 19)
add_block('simulink/Sources/Ramp', [mName '/North_Ramp'], ...
    'Slope', '0.18', 'Start', '20', 'InitialOutput', '0', 'Position', [50 40 85 70]);
add_block('simulink/Sources/Ramp', [mName '/East_Ramp'], ...
    'Slope', '0.35', 'Start', '0', 'InitialOutput', '0', 'Position', [50 90 85 120]);
add_block('simulink/Sources/Sine Wave', [mName '/East_Wave'], ...
    'Amplitude', '0.8', 'Frequency', '0.15', 'Position', [50 140 85 170]);
add_block('simulink/Math Operations/Sum', [mName '/East_Pos'], ...
    'IconShape', 'rectangular', 'Inputs', '++', 'Position', [125 100 155 140]);
add_block('simulink/Sources/Constant', [mName '/Const_Zero4'], ...
    'Value', '[2; 0; 0; 0]', 'Position', [80 195 155 225]);
add_block('simulink/Signal Routing/Mux', [mName '/Mux_eta_test'], ...
    'Inputs', '3', 'Position', [195 85 200 185]);

% Unit Under Test: exact same Guidance module as SIMblueROV2_System
uutPath = [mName '/Guidance'];
add_block('simulink/Ports & Subsystems/Subsystem', uutPath, ...
    'Position', [285 60 475 230], 'BackgroundColor', 'lightBlue');
populate_Guidance(uutPath);

% Outputs: Scopes + To Workspace (logs [eta_in(6), z_d, zdot_d, psi_d, r_d, y_e] = 11 cols)
add_block('simulink/Signal Routing/Mux', [mName '/Mux_Out'], ...
    'Inputs', '6', 'Position', [580 55 585 245]);
add_block('simulink/Sinks/To Workspace', [mName '/ToWS_guid'], ...
    'VariableName', 'test_guid_out', 'SaveFormat', 'Array', ...
    'SampleTime', 'simParams.h', 'Position', [645 135 755 165]);
add_block('simulink/Sinks/Scope', [mName '/Scope_z_d'],   'Position', [665 35 700 65]);
add_block('simulink/Sinks/Scope', [mName '/Scope_psi_d'], 'Position', [665 85 700 115]);
add_block('simulink/Sinks/Scope', [mName '/Scope_y_e'],   'Position', [665 205 700 235]);

% Wiring
add_line(mName, 'East_Ramp/1',    'East_Pos/1', 'autorouting', 'on');
add_line(mName, 'East_Wave/1',    'East_Pos/2', 'autorouting', 'on');
add_line(mName, 'North_Ramp/1',   'Mux_eta_test/1', 'autorouting', 'on');
add_line(mName, 'East_Pos/1',     'Mux_eta_test/2', 'autorouting', 'on');
add_line(mName, 'Const_Zero4/1',  'Mux_eta_test/3', 'autorouting', 'on');
add_line(mName, 'Mux_eta_test/1', 'Guidance/1', 'autorouting', 'on');

add_line(mName, 'Mux_eta_test/1', 'Mux_Out/1', 'autorouting', 'on');
for k = 1:5
    add_line(mName, ['Guidance/' num2str(k)], ['Mux_Out/' num2str(k+1)], 'autorouting', 'on');
end
add_line(mName, 'Mux_Out/1',    'ToWS_guid/1');
add_line(mName, 'Guidance/1',   'Scope_z_d/1',   'autorouting', 'on');
add_line(mName, 'Guidance/3',   'Scope_psi_d/1', 'autorouting', 'on');
add_line(mName, 'Guidance/5',   'Scope_y_e/1',   'autorouting', 'on');

finalizeModel(mName, mFile, openModel);
end

% ==============================================================================
% 2. STANDALONE TESTBENCH: test_Controller.slx
%    Drives Controller with custom step depth & heading commands and synthetic
%    body velocities/attitude/current (no plant or guidance required).
% ==============================================================================
function buildTestController(tbDir, openModel)
mName = 'test_Controller';
mFile = fullfile(tbDir, [mName '.slx']);
if bdIsLoaded(mName), close_system(mName, 0); end
new_system(mName);

configureCommonSolver(mName, '30');

% Custom independent test inputs
add_block('simulink/Sources/Step', [mName '/Step_z_d'], ...
    'Time', '5', 'Before', '1.4', 'After', '3.0', ...
    'SampleTime', 'simParams.ctrl.Ts', 'Position', [50 35 90 65]);
add_block('simulink/Sources/Constant', [mName '/Const_zdot_d'], ...
    'Value', '0.05', 'Position', [50 85 95 110]);
add_block('simulink/Sources/Step', [mName '/Step_psi_d'], ...
    'Time', '10', 'Before', '0', 'After', '0.5', ...
    'SampleTime', 'simParams.ctrl.Ts', 'Position', [50 130 90 160]);
add_block('simulink/Sources/Constant', [mName '/Const_r_d'], ...
    'Value', '0', 'Position', [50 180 95 205]);
add_block('simulink/Sources/Constant', [mName '/Test_nu'], ...
    'Value', '[0.25; -0.02; 0.03; 0.01; -0.02; 0.05]', 'Position', [30 225 170 250]);
add_block('simulink/Sources/Constant', [mName '/Test_eta'], ...
    'Value', '[1; 2; 1.6; 0.04; -0.05; 0.1]', 'Position', [30 270 170 295]);
add_block('simulink/Sources/Constant', [mName '/Test_nu_c'], ...
    'Value', '[0.05; 0.02; 0.01; 0; 0; 0]', 'Position', [30 315 170 340]);

% Unit Under Test: exact same Controller module
uutPath = [mName '/Controller'];
add_block('simulink/Ports & Subsystems/Subsystem', uutPath, ...
    'Position', [265 40 480 340], 'BackgroundColor', 'green');
populate_Controller(uutPath);

% Log inputs + outputs ([4 scalars + 18 state inputs + 24 outputs] = 46 cols)
add_block('simulink/Signal Routing/Mux', [mName '/Mux_Out'], ...
    'Inputs', '11', 'Position', [585 40 590 360]);
add_block('simulink/Sinks/To Workspace', [mName '/ToWS_ctrl'], ...
    'VariableName', 'test_ctrl_out', 'SaveFormat', 'Array', ...
    'SampleTime', 'simParams.h', 'Position', [655 180 765 210]);
add_block('simulink/Sinks/Scope', [mName '/Scope_tau_ctrl'], 'Position', [675 65 710 95]);
add_block('simulink/Sinks/Scope', [mName '/Scope_rpm'],      'Position', [675 270 710 300]);

srcBlks = {'Step_z_d','Const_zdot_d','Step_psi_d','Const_r_d','Test_nu','Test_eta','Test_nu_c'};
for i = 1:numel(srcBlks)
    add_line(mName, [srcBlks{i} '/1'], ['Controller/' num2str(i)], 'autorouting', 'on');
    add_line(mName, [srcBlks{i} '/1'], ['Mux_Out/' num2str(i)],    'autorouting', 'on');
end
for j = 1:4
    add_line(mName, ['Controller/' num2str(j)], ['Mux_Out/' num2str(7+j)], 'autorouting', 'on');
end
add_line(mName, 'Mux_Out/1',    'ToWS_ctrl/1');
add_line(mName, 'Controller/1', 'Scope_tau_ctrl/1', 'autorouting', 'on');
add_line(mName, 'Controller/4', 'Scope_rpm/1',      'autorouting', 'on');

finalizeModel(mName, mFile, openModel);
end

% ==============================================================================
% 3. STANDALONE TESTBENCH: test_Environment.slx
%    Drives Environment (Current + Waves) with synthetic varying depth,
%    attitude, heading, and body velocity so you can inspect current body
%    projection and depth-attenuated 1st/2nd-order wave loads independently.
% ==============================================================================
function buildTestEnvironment(tbDir, openModel)
mName = 'test_Environment';
mFile = fullfile(tbDir, [mName '.slx']);
if bdIsLoaded(mName), close_system(mName, 0); end
new_system(mName);

configureCommonSolver(mName, '40');

% Synthetic pose eta(t): depth ramps 1.4 -> 4.6 m, roll/pitch oscillate, yaw rotates
add_block('simulink/Sources/Constant',  [mName '/NE_Zero'],  'Value', '[0; 0]', 'Position', [40 30 95 55]);
add_block('simulink/Sources/Ramp',      [mName '/Depth_Ramp'], 'Slope', '0.08', 'Start', '0', 'InitialOutput', '1.4', 'Position', [50 75 85 105]);
add_block('simulink/Sources/Sine Wave', [mName '/Roll_Sine'],  'Amplitude', '0.08', 'Frequency', '0.4', 'Position', [50 120 85 150]);
add_block('simulink/Sources/Sine Wave', [mName '/Pitch_Sine'], 'Amplitude', '0.06', 'Frequency', '0.3', 'Position', [50 165 85 195]);
add_block('simulink/Sources/Ramp',      [mName '/Yaw_Ramp'],   'Slope', '0.05', 'Start', '0', 'InitialOutput', '0.2', 'Position', [50 210 85 240]);
add_block('simulink/Signal Routing/Mux', [mName '/Mux_eta'], ...
    'Inputs', '5', 'Position', [155 45 160 225]);

% Synthetic velocity nu(t)
add_block('simulink/Sources/Constant', [mName '/Test_nu'], ...
    'Value', '[0.25; 0.03; 0.08; 0.02; -0.01; 0.05]', 'Position', [30 280 175 305]);

% Unit Under Test: exact same Environment module
uutPath = [mName '/Environment'];
add_block('simulink/Ports & Subsystems/Subsystem', uutPath, ...
    'Position', [255 95 470 275], 'BackgroundColor', 'cyan');
populate_Environment(uutPath);

% Log [eta(6), nu(6), nu_c(6), nu_c_dot(6), tau_wave1(6), tau_wave2(6)] = 36 cols
add_block('simulink/Signal Routing/Mux', [mName '/Mux_Out'], ...
    'Inputs', '6', 'Position', [570 65 575 305]);
add_block('simulink/Sinks/To Workspace', [mName '/ToWS_env'], ...
    'VariableName', 'test_env_out', 'SaveFormat', 'Array', ...
    'SampleTime', 'simParams.h', 'Position', [635 170 745 200]);
add_block('simulink/Sinks/Scope', [mName '/Scope_nu_c'],      'Position', [655 65 690 95]);
add_block('simulink/Sinks/Scope', [mName '/Scope_tau_wave1'], 'Position', [655 230 690 260]);
add_block('simulink/Sinks/Scope', [mName '/Scope_tau_wave2'], 'Position', [655 280 690 310]);

etaParts = {'NE_Zero','Depth_Ramp','Roll_Sine','Pitch_Sine','Yaw_Ramp'};
for i = 1:numel(etaParts)
    add_line(mName, [etaParts{i} '/1'], ['Mux_eta/' num2str(i)], 'autorouting', 'on');
end

add_line(mName, 'Mux_eta/1', 'Environment/1', 'autorouting', 'on');
add_line(mName, 'Test_nu/1', 'Environment/2', 'autorouting', 'on');

add_line(mName, 'Mux_eta/1', 'Mux_Out/1', 'autorouting', 'on');
add_line(mName, 'Test_nu/1', 'Mux_Out/2', 'autorouting', 'on');
for j = 1:4
    add_line(mName, ['Environment/' num2str(j)], ['Mux_Out/' num2str(2+j)], 'autorouting', 'on');
end
add_line(mName, 'Mux_Out/1',     'ToWS_env/1');
add_line(mName, 'Environment/1', 'Scope_nu_c/1',      'autorouting', 'on');
add_line(mName, 'Environment/3', 'Scope_tau_wave1/1', 'autorouting', 'on');
add_line(mName, 'Environment/4', 'Scope_tau_wave2/1', 'autorouting', 'on');

finalizeModel(mName, mFile, openModel);
end

% ==============================================================================
% 4. STANDALONE TESTBENCH: test_BlueROV2_Model.slx
%    Drives BlueROV2_Model in open loop with custom surge/heave/yaw wrench
%    pulses and zero (or constant) current so you can validate 6-DOF vehicle
%    response directly against rk4(@blueROV2, ...).
% ==============================================================================
function buildTestBlueROV2Model(tbDir, openModel)
mName = 'test_BlueROV2_Model';
mFile = fullfile(tbDir, [mName '.slx']);
if bdIsLoaded(mName), close_system(mName, 0); end
new_system(mName);

configureCommonSolver(mName, '40');

% Custom open-loop wrench tau_ext(t) = [X(t); 0; Z(t); 0; 0; N(t)]
add_block('simulink/Sources/Step', [mName '/Surge_Step'], ...
    'Time', '2', 'Before', '0', 'After', '1.5', 'Position', [45 35 85 65]);
add_block('simulink/Sources/Constant', [mName '/Zero_1'], ...
    'Value', '0', 'Position', [45 80 85 105]);
add_block('simulink/Sources/Step', [mName '/Heave_Step'], ...
    'Time', '8', 'Before', '0', 'After', '2.5', 'Position', [45 120 85 150]);
add_block('simulink/Sources/Sine Wave', [mName '/Yaw_Torque'], ...
    'Amplitude', '0.15', 'Frequency', '0.25', 'Position', [45 165 85 195]);
add_block('simulink/Signal Routing/Mux', [mName '/Mux_tau'], ...
    'Inputs', '6', 'Position', [155 40 160 200]);

% Constant test current inputs (zero by default for clean open-loop check)
add_block('simulink/Sources/Constant', [mName '/Zero_nuc'], ...
    'Value', 'zeros(6,1)', 'Position', [65 235 155 260]);
add_block('simulink/Sources/Constant', [mName '/Zero_nucdot'], ...
    'Value', 'zeros(6,1)', 'Position', [65 280 155 305]);

% Unit Under Test: exact same BlueROV2_Model
uutPath = [mName '/BlueROV2_Model'];
add_block('simulink/Ports & Subsystems/Subsystem', uutPath, ...
    'Position', [265 95 485 285], 'BackgroundColor', 'gray');
populate_BlueROV2_Model(uutPath);

% Log [tau_ext(6), nu(6), eta(6)] = 18 cols
add_block('simulink/Signal Routing/Mux', [mName '/Mux_Out'], ...
    'Inputs', '3', 'Position', [580 115 585 255]);
add_block('simulink/Sinks/To Workspace', [mName '/ToWS_plant'], ...
    'VariableName', 'test_plant_out', 'SaveFormat', 'Array', ...
    'SampleTime', 'simParams.h', 'Position', [645 170 760 200]);
add_block('simulink/Sinks/Scope', [mName '/Scope_nu'],  'Position', [665 85 700 115]);
add_block('simulink/Sinks/Scope', [mName '/Scope_eta'], 'Position', [665 245 700 275]);

add_line(mName, 'Surge_Step/1', 'Mux_tau/1', 'autorouting', 'on');
add_line(mName, 'Zero_1/1',     'Mux_tau/2', 'autorouting', 'on');
add_line(mName, 'Heave_Step/1', 'Mux_tau/3', 'autorouting', 'on');
add_line(mName, 'Zero_1/1',     'Mux_tau/4', 'autorouting', 'on');
add_line(mName, 'Zero_1/1',     'Mux_tau/5', 'autorouting', 'on');
add_line(mName, 'Yaw_Torque/1', 'Mux_tau/6', 'autorouting', 'on');

add_line(mName, 'Mux_tau/1',     'BlueROV2_Model/1', 'autorouting', 'on');
add_line(mName, 'Zero_nuc/1',    'BlueROV2_Model/2', 'autorouting', 'on');
add_line(mName, 'Zero_nucdot/1', 'BlueROV2_Model/3', 'autorouting', 'on');

add_line(mName, 'Mux_tau/1',        'Mux_Out/1', 'autorouting', 'on');
add_line(mName, 'BlueROV2_Model/1', 'Mux_Out/2', 'autorouting', 'on');
add_line(mName, 'BlueROV2_Model/2', 'Mux_Out/3', 'autorouting', 'on');
add_line(mName, 'Mux_Out/1',        'ToWS_plant/1');
add_line(mName, 'BlueROV2_Model/1', 'Scope_nu/1',  'autorouting', 'on');
add_line(mName, 'BlueROV2_Model/2', 'Scope_eta/1', 'autorouting', 'on');

finalizeModel(mName, mFile, openModel);
end

% ==============================================================================
% COMMON TESTBENCH HELPERS
% ==============================================================================
function configureCommonSolver(mName, stopTimeStr)
set_param(mName, ...
    'SolverType', 'Fixed-step', ...
    'Solver', 'ode4', ...
    'FixedStep', 'simParams.h', ...
    'EnableMultiTasking', 'off', ...
    'StartTime', '0', ...
    'StopTime', stopTimeStr, ...
    'PreLoadFcn', 'init_SIMblueROV2;', ...
    'SaveTime', 'on', ...
    'TimeSaveName', 'tout', ...
    'SaveOutput', 'off');
end

function finalizeModel(mName, mFile, openModel)
save_system(mName, mFile);
fprintf('  [OK] Saved standalone testbench: %s\n', mFile);
if openModel
    open_system(mName);
else
    close_system(mName, 0);
end
end
