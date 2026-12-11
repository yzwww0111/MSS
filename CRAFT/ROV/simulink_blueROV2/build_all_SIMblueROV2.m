function build_all_SIMblueROV2(openTopModel)
% build_all_SIMblueROV2  One-click builder for the complete pure-Simulink
% BlueROV2 project (MATLAB R2026a):
%   1. Initializes workspace parameters (init_SIMblueROV2)
%   2. Builds the 5-module integrated model:  SIMblueROV2_System.slx
%   3. Builds all 4 standalone testbenches in ./testbenches/:
%        - test_Guidance.slx
%        - test_Controller.slx
%        - test_Environment.slx
%        - test_BlueROV2_Model.slx
%
% Usage:
%   build_all_SIMblueROV2();       % Build all & open SIMblueROV2_System.slx
%   build_all_SIMblueROV2(false);  % Build all in headless/batch mode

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
fprintf(' Build complete! Run verify_SIMblueROV2() to compare against\n');
fprintf(' the original CRAFT/ROV/SIMblueROV2.m simulation.\n');
fprintf('==============================================================\n');
end
