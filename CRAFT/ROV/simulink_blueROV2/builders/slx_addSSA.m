function subPath = slx_addSSA(parentPath, name, pos)
% slx_addSSA  Smallest signed angle: y = mod(u + pi, 2*pi) - pi in [-pi, pi)

subPath = [parentPath '/' name];
add_block('simulink/Ports & Subsystems/Subsystem', subPath, 'Position', pos);
slx_clearSubsystem(subPath);
slx_tag(subPath, '最小有符号角 [-π,π)');

add_block('simulink/Ports & Subsystems/In1', [subPath '/u'], 'Port', '1', 'PortDimensions', '1', 'Position', [30 43 60 57]);
add_block('simulink/Math Operations/Bias', [subPath '/AddPi'], 'Bias', 'pi', 'Position', [110 35 160 65]);
add_block('simulink/Sources/Constant', [subPath '/TwoPi'], 'Value', '2*pi', 'Position', [110 95 160 125]);
add_block('simulink/Math Operations/Math Function', [subPath '/Mod2Pi'], 'Operator', 'mod', 'Position', [215 47 255 93]);
add_block('simulink/Math Operations/Bias', [subPath '/SubPi'], 'Bias', '-pi', 'Position', [305 55 355 85]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/y'], 'Port', '1', 'PortDimensions', '1', 'Position', [410 63 440 77]);

slx_tag([subPath '/AddPi'],  '① 平移 +π');
slx_tag([subPath '/TwoPi'],  '② 周期 2π');
slx_tag([subPath '/Mod2Pi'], '③ 对 2π 取模');
slx_tag([subPath '/SubPi'],  '④ 平移 -π');

add_line(subPath, 'u/1',      'AddPi/1',  'autorouting', 'on');
add_line(subPath, 'AddPi/1',  'Mod2Pi/1', 'autorouting', 'on');
add_line(subPath, 'TwoPi/1',  'Mod2Pi/2', 'autorouting', 'on');
add_line(subPath, 'Mod2Pi/1', 'SubPi/1',  'autorouting', 'on');
add_line(subPath, 'SubPi/1',  'y/1',      'autorouting', 'on');

slx_addAnnotation(subPath, ...
    sprintf(['【数学基础子模块】最小有符号角 (SSA)\n' ...
             '功能: 把任意角度差折回到 [-π, π) 区间，防止航向跨过 ±180° 时绕远路转一整圈。\n' ...
             '分块与公式:\n' ...
             '  ①~④ y = mod(u + π, 2π) - π  (例如 -340° 自动转为 +20°)']), ...
    [20 -85], 'lightBlue');
end
