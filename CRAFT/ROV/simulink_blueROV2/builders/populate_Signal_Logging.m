function populate_Signal_Logging(subPath)
% populate_Signal_Logging  Populate the Signal_Logging subsystem that records
% all 45 simulation channels matching SIMblueROV2.m columns 2:46 into
% workspace array `simdata_slx` (at Ts = 0.05 s) plus quick-view Scopes.
%
% Column layout of simdata_slx [N x 45]:
%   col  1      : z_d
%   col  2      : psi_d
%   col  3      : y_e
%   col  4:9    : nu (6)
%   col 10:15   : eta (6)
%   col 16:21   : tau_cmd (6)
%   col 22:27   : tau_wave1 (6)
%   col 28:33   : tau_wave2 (6)
%   col 34:39   : rpm_cmd (6)
%   col 40:45   : rpm (6)
% Prepending simParams.guid.z_ref yields the exact 46-column `simdata` of SIMblueROV2.m.

slx_clearSubsystem(subPath);

ports = { ...
    'z_d', '1'; 'psi_d', '1'; 'y_e', '1'; ...
    'nu', '6'; 'eta', '6'; 'tau_cmd', '6'; ...
    'tau_wave1', '6'; 'tau_wave2', '6'; 'rpm_cmd', '6'; 'rpm', '6'};

nPorts = size(ports, 1);

add_block('simulink/Signal Routing/Mux', [subPath '/Mux_Log'], ...
    'Inputs', num2str(nPorts), ...
    'Position', [240 25 245 25 + nPorts*40]);

add_block('simulink/Sinks/To Workspace', [subPath '/ToWS_simdata'], ...
    'VariableName', 'simdata_slx', ...
    'SaveFormat', 'Array', ...
    'SampleTime', 'simParams.h', ...
    'Position', [330 205 445 235]);

% Quick live Scopes for key states (Depth, Heading, Body Velocities, Thruster RPM)
add_block('simulink/Signal Routing/Selector', [subPath '/Sel_z'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '3', ...
    'Position', [330 40 365 70]);
add_block('simulink/Signal Routing/Mux', [subPath '/Mux_Depth'], ...
    'Inputs', '2', 'Position', [405 30 410 75]);
add_block('simulink/Sinks/Scope', [subPath '/Scope_Depth'], ...
    'Position', [460 35 495 70]);

add_block('simulink/Signal Routing/Selector', [subPath '/Sel_psi'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '6', ...
    'Position', [330 110 365 140]);
add_block('simulink/Signal Routing/Mux', [subPath '/Mux_Heading'], ...
    'Inputs', '2', 'Position', [405 100 410 145]);
add_block('simulink/Sinks/Scope', [subPath '/Scope_Heading'], ...
    'Position', [460 105 495 140]);

add_block('simulink/Sinks/Scope', [subPath '/Scope_RPM'], ...
    'Position', [460 385 495 420]);

for i = 1:nPorts
    y = 35 + (i - 1) * 40;
    add_block('simulink/Ports & Subsystems/In1', [subPath '/' ports{i,1}], ...
        'Port', num2str(i), ...
        'PortDimensions', ports{i,2}, ...
        'SampleTime', '-1', ...
        'Position', [35 y 65 y+14]);
    add_line(subPath, [ports{i,1} '/1'], ['Mux_Log/' num2str(i)], 'autorouting', 'on');
end

add_line(subPath, 'Mux_Log/1', 'ToWS_simdata/1');

% Connect Scopes
add_line(subPath, 'eta/1',         'Sel_z/1',       'autorouting', 'on');
add_line(subPath, 'Sel_z/1',       'Mux_Depth/1',   'autorouting', 'on');
add_line(subPath, 'z_d/1',         'Mux_Depth/2',   'autorouting', 'on');
add_line(subPath, 'Mux_Depth/1',   'Scope_Depth/1');

add_line(subPath, 'eta/1',         'Sel_psi/1',     'autorouting', 'on');
add_line(subPath, 'Sel_psi/1',     'Mux_Heading/1', 'autorouting', 'on');
add_line(subPath, 'psi_d/1',       'Mux_Heading/2', 'autorouting', 'on');
add_line(subPath, 'Mux_Heading/1', 'Scope_Heading/1');

add_line(subPath, 'rpm/1',         'Scope_RPM/1',   'autorouting', 'on');
end
