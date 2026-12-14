function subPath = slx_addSSA(parentPath, name, pos)
% slx_addSSA  Create a pure Simulink smallest-signed-angle subsystem:
%   y = ssa(u) = mod(u + pi, 2*pi) - pi  in [-pi, pi)
%
% Matches LIBRARY/kinematics/ssa.m exactly.

subPath = [parentPath '/' name];
add_block('simulink/Ports & Subsystems/Subsystem', subPath, 'Position', pos);
slx_clearSubsystem(subPath);

add_block('simulink/Ports & Subsystems/In1', [subPath '/u'], ...
    'Port', '1', 'PortDimensions', '1', 'Position', [30 43 60 57]);
add_block('simulink/Math Operations/Bias', [subPath '/AddPi'], ...
    'Bias', 'pi', 'Position', [110 35 160 65]);
add_block('simulink/Sources/Constant', [subPath '/TwoPi'], ...
    'Value', '2*pi', 'Position', [110 95 160 125]);
add_block('simulink/Math Operations/Math Function', [subPath '/Mod2Pi'], ...
    'Operator', 'mod', 'Position', [215 47 255 93]);
add_block('simulink/Math Operations/Bias', [subPath '/SubPi'], ...
    'Bias', '-pi', 'Position', [305 55 355 85]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/y'], ...
    'Port', '1', 'PortDimensions', '1', 'Position', [410 63 440 77]);

add_line(subPath, 'u/1',      'AddPi/1',  'autorouting', 'on');
add_line(subPath, 'AddPi/1',  'Mod2Pi/1', 'autorouting', 'on');
add_line(subPath, 'TwoPi/1',  'Mod2Pi/2', 'autorouting', 'on');
add_line(subPath, 'Mod2Pi/1', 'SubPi/1',  'autorouting', 'on');
add_line(subPath, 'SubPi/1',  'y/1',      'autorouting', 'on');

slx_addAnnotation(subPath, ...
    sprintf('【3级数学子模块】最小有符号角 (Smallest Signed Angle, ssa)\n公式: y = mod(u + π, 2π) - π  ∈ [-π, π)'), ...
    [20 -50], 'lightBlue');
end
