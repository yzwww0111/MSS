function subPath = slx_addTzyx(parentPath, name, pos)
% slx_addTzyx  Euler-angle rate transformation matrix T(phi, theta) [3x3]

subPath = [parentPath '/' name];
add_block('simulink/Ports & Subsystems/Subsystem', subPath, 'Position', pos);
slx_clearSubsystem(subPath);
slx_tag(subPath, '欧拉角速率矩阵 Tzyx');

add_block('simulink/Ports & Subsystems/In1', [subPath '/att'], 'Port', '1', 'PortDimensions', '3', 'Position', [30 133 60 147]);
add_block('simulink/Signal Routing/Selector', [subPath '/Sel_phi_th'], 'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '3', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[1 2]', 'Position', [95 121 135 159]);
add_block('simulink/Signal Routing/Demux', [subPath '/Demux_pt'], 'Outputs', '2', 'Position', [165 100 170 180]);

add_block('simulink/Math Operations/Trigonometric Function', [subPath '/sc_phi'], 'Operator', 'sincos', 'Position', [220 40 255 80]);
add_block('simulink/Math Operations/Trigonometric Function', [subPath '/cos_th'], 'Operator', 'cos', 'Position', [220 130 255 160]);
add_block('simulink/Math Operations/Trigonometric Function', [subPath '/tan_th'], 'Operator', 'tan', 'Position', [220 190 255 220]);
add_block('simulink/Math Operations/Unary Minus', [subPath '/neg_sphi'], 'Position', [310 15 340 41]);

add_block('simulink/Math Operations/Product', [subPath '/sphi_tth'],   'Inputs', '**', 'Multiplication', 'Element-wise(.*)', 'Position', [320 65 350 95]);
add_block('simulink/Math Operations/Product', [subPath '/cphi_tth'],   'Inputs', '**', 'Multiplication', 'Element-wise(.*)', 'Position', [320 115 350 145]);
add_block('simulink/Math Operations/Product', [subPath '/sphi_d_cth'], 'Inputs', '*/', 'Multiplication', 'Element-wise(.*)', 'Position', [320 170 350 200]);
add_block('simulink/Math Operations/Product', [subPath '/cphi_d_cth'], 'Inputs', '*/', 'Multiplication', 'Element-wise(.*)', 'Position', [320 220 350 250]);

add_block('simulink/Sources/Constant', [subPath '/Zero'], 'Value', '0', 'Position', [310 275 340 299]);
add_block('simulink/Sources/Constant', [subPath '/One'],  'Value', '1', 'Position', [310 315 340 339]);
add_block('simulink/Signal Routing/Mux', [subPath '/Mux_T'], 'Inputs', '9', 'Position', [440 50 445 260]);
add_block('simulink/Math Operations/Reshape', [subPath '/Reshape_T'], 'OutputDimensionality', 'Customize', 'OutputDimensions', '[3, 3]', 'Position', [495 140 540 170]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/T'], 'Port', '1', 'PortDimensions', '[3, 3]', 'Position', [595 148 625 162]);

slx_tag([subPath '/Sel_phi_th'], '① 取 [φ, θ]');
slx_tag([subPath '/sc_phi'],     '② sin/cos(φ)');
slx_tag([subPath '/cos_th'],     '② cos(θ)');
slx_tag([subPath '/tan_th'],     '② tan(θ)');
slx_tag([subPath '/Reshape_T'],  '③ 组装 3×3 矩阵 T');

add_line(subPath, 'att/1', 'Sel_phi_th/1');
add_line(subPath, 'Sel_phi_th/1', 'Demux_pt/1');
add_line(subPath, 'Demux_pt/1', 'sc_phi/1', 'autorouting', 'on');
add_line(subPath, 'Demux_pt/2', 'cos_th/1', 'autorouting', 'on');
add_line(subPath, 'Demux_pt/2', 'tan_th/1', 'autorouting', 'on');
add_line(subPath, 'sc_phi/1', 'neg_sphi/1', 'autorouting', 'on');
add_line(subPath, 'sc_phi/1', 'sphi_tth/1', 'autorouting', 'on');
add_line(subPath, 'tan_th/1', 'sphi_tth/2', 'autorouting', 'on');
add_line(subPath, 'sc_phi/2', 'cphi_tth/1', 'autorouting', 'on');
add_line(subPath, 'tan_th/1', 'cphi_tth/2', 'autorouting', 'on');
add_line(subPath, 'sc_phi/1', 'sphi_d_cth/1', 'autorouting', 'on');
add_line(subPath, 'cos_th/1', 'sphi_d_cth/2', 'autorouting', 'on');
add_line(subPath, 'sc_phi/2', 'cphi_d_cth/1', 'autorouting', 'on');
add_line(subPath, 'cos_th/1', 'cphi_d_cth/2', 'autorouting', 'on');

tSrc = {'One/1','Zero/1','Zero/1', 'sphi_tth/1','sc_phi/2','sphi_d_cth/1', 'cphi_tth/1','neg_sphi/1','cphi_d_cth/1'};
for k = 1:9
    add_line(subPath, tSrc{k}, ['Mux_T/' num2str(k)], 'autorouting', 'on');
end
add_line(subPath, 'Mux_T/1', 'Reshape_T/1');
add_line(subPath, 'Reshape_T/1', 'T/1');

slx_addAnnotation(subPath, ...
    sprintf(['【数学基础子模块】欧拉角速率变换矩阵 (Tzyx)\n' ...
             '功能: 将体坐标系角速度 [p; q; r] 转换为欧拉角变化率 [φ̇; θ̇; ψ̇] = T(φ,θ)·[p; q; r]。\n' ...
             '分块与公式:\n' ...
             '  ①~③ T(φ,θ) = [1, sinφ·tanθ, cosφ·tanθ;  0, cosφ, -sinφ;  0, sinφ/cosθ, cosφ/cosθ]']), ...
    [20 -95], 'lightBlue');
end
