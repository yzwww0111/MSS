function subPath = slx_addCross3(parentPath, name, pos)
% slx_addCross3  Pure core-Simulink 3-D cross product: c = a x b

subPath = [parentPath '/' name];
add_block('simulink/Ports & Subsystems/Subsystem', subPath, 'Position', pos);
slx_clearSubsystem(subPath);
slx_tag(subPath, '三维叉乘 a×b');

add_block('simulink/Ports & Subsystems/In1', [subPath '/a'], 'Port', '1', 'PortDimensions', '3', 'Position', [30 43 60 57]);
add_block('simulink/Ports & Subsystems/In1', [subPath '/b'], 'Port', '2', 'PortDimensions', '3', 'Position', [30 143 60 157]);

add_block('simulink/Signal Routing/Selector', [subPath '/a_231'], 'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '3', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[2 3 1]', 'Position', [130 26 170 64]);
add_block('simulink/Signal Routing/Selector', [subPath '/b_312'], 'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '3', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[3 1 2]', 'Position', [130 76 170 114]);
add_block('simulink/Signal Routing/Selector', [subPath '/a_312'], 'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '3', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[3 1 2]', 'Position', [130 136 170 174]);
add_block('simulink/Signal Routing/Selector', [subPath '/b_231'], 'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '3', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[2 3 1]', 'Position', [130 186 170 224]);

add_block('simulink/Math Operations/Product', [subPath '/Prod1'], 'Inputs', '**', 'Multiplication', 'Element-wise(.*)', 'Position', [240 47 270 93]);
add_block('simulink/Math Operations/Product', [subPath '/Prod2'], 'Inputs', '**', 'Multiplication', 'Element-wise(.*)', 'Position', [240 157 270 203]);
add_block('simulink/Math Operations/Sum', [subPath '/Diff'], 'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [330 95 360 155]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/c'], 'Port', '1', 'PortDimensions', '3', 'Position', [420 118 450 132]);

slx_tag([subPath '/a_231'], '① 重排 a[2,3,1]');
slx_tag([subPath '/b_312'], '① 重排 b[3,1,2]');
slx_tag([subPath '/a_312'], '② 重排 a[3,1,2]');
slx_tag([subPath '/b_231'], '② 重排 b[2,3,1]');
slx_tag([subPath '/Prod1'], '③ 正项逐元乘');
slx_tag([subPath '/Prod2'], '④ 负项逐元乘');
slx_tag([subPath '/Diff'],  '⑤ 相减得 a×b');

add_line(subPath, 'a/1', 'a_231/1', 'autorouting', 'on');
add_line(subPath, 'a/1', 'a_312/1', 'autorouting', 'on');
add_line(subPath, 'b/1', 'b_312/1', 'autorouting', 'on');
add_line(subPath, 'b/1', 'b_231/1', 'autorouting', 'on');
add_line(subPath, 'a_231/1', 'Prod1/1', 'autorouting', 'on');
add_line(subPath, 'b_312/1', 'Prod1/2', 'autorouting', 'on');
add_line(subPath, 'a_312/1', 'Prod2/1', 'autorouting', 'on');
add_line(subPath, 'b_231/1', 'Prod2/2', 'autorouting', 'on');
add_line(subPath, 'Prod1/1', 'Diff/1', 'autorouting', 'on');
add_line(subPath, 'Prod2/1', 'Diff/2', 'autorouting', 'on');
add_line(subPath, 'Diff/1',  'c/1',    'autorouting', 'on');

slx_addAnnotation(subPath, ...
    sprintf(['【数学基础子模块】三维向量叉乘 (Cross3)\n' ...
             '功能: 用向量重排代替 6 条标量乘法，直接算出两个 3×1 向量的叉积 c = a × b。\n' ...
             '分块与公式:\n' ...
             '  ①③ 正项: a([2,3,1]) ⊙ b([3,1,2]) = [a2·b3; a3·b1; a1·b2]\n' ...
             '  ②④ 负项: a([3,1,2]) ⊙ b([2,3,1]) = [a3·b2; a1·b3; a2·b1]\n' ...
             '  ⑤   相减: c = 正项 - 负项 = a × b']), ...
    [20 -105], 'lightBlue');
end
