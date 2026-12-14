function build_all_SIMblueROV2(openTopModel)
% build_all_SIMblueROV2  One-click builder for the complete pure-Simulink
% BlueROV2 project (MATLAB R2026a):
%   1. Initializes workspace parameters (init_SIMblueROV2)
%   2. Builds the 4-module integrated model:  SIMblueROV2_System.slx
%   3. Builds 4 Level-1 testbenches in ./testbenches/level1/
%   4. Builds 15 Level-2 testbenches in ./testbenches/level2/
%
% Every generated .slx file is standalone-runnable (auto-initializes on open/run)
% and uses native Simulink Signal Logging (logsout).
%
% Usage:
%   build_all_SIMblueROV2();       % Build all & open SIMblueROV2_System.slx
%   build_all_SIMblueROV2(false);  % Build all without opening GUI

if nargin < 1
    openTopModel = true;
end

thisDir = fileparts(mfilename('fullpath'));
addpath(thisDir);
addpath(fullfile(thisDir, 'builders'));

fprintf('==============================================================\n');
fprintf(' Building Pure-Simulink BlueROV2 Project (MATLAB %s)\n', version('-release'));
fprintf('==============================================================\n');

init_SIMblueROV2();
build_SIMblueROV2_top(openTopModel, true);
build_testbenches(false);

fprintf('==============================================================\n');
fprintf(' Build complete! Generated:\n');
fprintf('   - SIMblueROV2_System.slx (4-module top system, logsout)\n');
fprintf('   - testbenches/level1/    (4 Level-1 standalone testbenches)\n');
fprintf('   - testbenches/level2/    (15 Level-2 standalone testbenches)\n');
fprintf(' Run verify_SIMblueROV2() to verify against SIMblueROV2.m.\n');
fprintf('==============================================================\n');
end
