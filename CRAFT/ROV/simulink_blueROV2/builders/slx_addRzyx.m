function subPath = slx_addRzyx(parentPath, name, pos)
% slx_addRzyx  BODY-to-NED rotation matrix R = Rz(psi) * Ry(theta) * Rx(phi)

subPath = [parentPath '/' name];
add_block('simulink/Ports & Subsystems/Subsystem', subPath, 'Position', pos);
slx_clearSubsystem(subPath);
slx_tag(subPath, '旋转矩阵 Rzyx (3×3)');

add_block('simulink/Ports & Subsystems/In1', [subPath '/att'], 'Port', '1', 'PortDimensions', '3', 'Position', [30 183 60 197]);
add_block('simulink/Signal Routing/Demux', [subPath '/Demux_att'], 'Outputs', '3', 'Position', [100 110 105 270]);

add_block('simulink/Math Operations/Trigonometric Function', [subPath '/sc_phi'], 'Operator', 'sincos', 'Position', [160 40 195 80]);
add_block('simulink/Math Operations/Trigonometric Function', [subPath '/sc_th'],  'Operator', 'sincos', 'Position', [160 170 195 210]);
add_block('simulink/Math Operations/Trigonometric Function', [subPath '/sc_psi'], 'Operator', 'sincos', 'Position', [160 300 195 340]);

add_block('simulink/Math Operations/Unary Minus', [subPath '/neg_sphi'], 'Position', [240 20 270 46]);
add_block('simulink/Math Operations/Unary Minus', [subPath '/neg_sth'],  'Position', [240 150 270 176]);
add_block('simulink/Math Operations/Unary Minus', [subPath '/neg_spsi'], 'Position', [240 280 270 306]);

add_block('simulink/Sources/Constant', [subPath '/Zero'], 'Value', '0', 'Position', [240 380 270 404]);
add_block('simulink/Sources/Constant', [subPath '/One'],  'Value', '1', 'Position', [240 420 270 444]);

add_block('simulink/Signal Routing/Mux', [subPath '/Mux_Rx'], 'Inputs', '9', 'Position', [350 15 355 125]);
add_block('simulink/Math Operations/Reshape', [subPath '/Rx'], 'OutputDimensionality', 'Customize', 'OutputDimensions', '[3, 3]', 'Position', [405 55 445 85]);
add_block('simulink/Signal Routing/Mux', [subPath '/Mux_Ry'], 'Inputs', '9', 'Position', [350 145 355 255]);
add_block('simulink/Math Operations/Reshape', [subPath '/Ry'], 'OutputDimensionality', 'Customize', 'OutputDimensions', '[3, 3]', 'Position', [405 185 445 215]);
add_block('simulink/Signal Routing/Mux', [subPath '/Mux_Rz'], 'Inputs', '9', 'Position', [350 275 355 385]);
add_block('simulink/Math Operations/Reshape', [subPath '/Rz'], 'OutputDimensionality', 'Customize', 'OutputDimensions', '[3, 3]', 'Position', [405 315 445 345]);

add_block('simulink/Math Operations/Product', [subPath '/RyRx'],   'Inputs', '**', 'Multiplication', 'Matrix(*)', 'Position', [510 120 555 170]);
add_block('simulink/Math Operations/Product', [subPath '/RzRyRx'], 'Inputs', '**', 'Multiplication', 'Matrix(*)', 'Position', [620 185 665 235]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/R'], 'Port', '1', 'PortDimensions', '[3, 3]', 'Position', [730 203 760 217]);

slx_tag([subPath '/sc_phi'], '① sin/cos(φ)');
slx_tag([subPath '/sc_th'],  '① sin/cos(θ)');
slx_tag([subPath '/sc_psi'], '① sin/cos(ψ)');
slx_tag([subPath '/Rx'],     '② 横摇矩阵 Rx(φ)');
slx_tag([subPath '/Ry'],     '② 纵倾矩阵 Ry(θ)');
slx_tag([subPath '/Rz'],     '② 艏摇矩阵 Rz(ψ)');
slx_tag([subPath '/RyRx'],   '③ 矩阵乘 Ry·Rx');
slx_tag([subPath '/RzRyRx'], '④ 矩阵乘 Rz·Ry·Rx');

add_line(subPath, 'att/1', 'Demux_att/1', 'autorouting', 'on');
add_line(subPath, 'Demux_att/1', 'sc_phi/1', 'autorouting', 'on');
add_line(subPath, 'Demux_att/2', 'sc_th/1',  'autorouting', 'on');
add_line(subPath, 'Demux_att/3', 'sc_psi/1', 'autorouting', 'on');
add_line(subPath, 'sc_phi/1', 'neg_sphi/1', 'autorouting', 'on');
add_line(subPath, 'sc_th/1',  'neg_sth/1',  'autorouting', 'on');
add_line(subPath, 'sc_psi/1', 'neg_spsi/1', 'autorouting', 'on');

rxSrc = {'One/1','Zero/1','Zero/1', 'Zero/1','sc_phi/2','sc_phi/1', 'Zero/1','neg_sphi/1','sc_phi/2'};
rySrc = {'sc_th/2','Zero/1','neg_sth/1', 'Zero/1','One/1','Zero/1', 'sc_th/1','Zero/1','sc_th/2'};
rzSrc = {'sc_psi/2','sc_psi/1','Zero/1', 'neg_spsi/1','sc_psi/2','Zero/1', 'Zero/1','Zero/1','One/1'};
for k = 1:9
    add_line(subPath, rxSrc{k}, ['Mux_Rx/' num2str(k)], 'autorouting', 'on');
    add_line(subPath, rySrc{k}, ['Mux_Ry/' num2str(k)], 'autorouting', 'on');
    add_line(subPath, rzSrc{k}, ['Mux_Rz/' num2str(k)], 'autorouting', 'on');
end
add_line(subPath, 'Mux_Rx/1', 'Rx/1');
add_line(subPath, 'Mux_Ry/1', 'Ry/1');
add_line(subPath, 'Mux_Rz/1', 'Rz/1');
add_line(subPath, 'Ry/1',     'RyRx/1',   'autorouting', 'on');
add_line(subPath, 'Rx/1',     'RyRx/2',   'autorouting', 'on');
add_line(subPath, 'Rz/1',     'RzRyRx/1', 'autorouting', 'on');
add_line(subPath, 'RyRx/1',   'RzRyRx/2', 'autorouting', 'on');
add_line(subPath, 'RzRyRx/1', 'R/1',      'autorouting', 'on');

slx_addAnnotation(subPath, ...
    sprintf(['【数学基础子模块】体坐标系→NED 旋转矩阵 (Rzyx)\n' ...
             '功能: 由欧拉角 [φ; θ; ψ] 构造 3×3 正交旋转矩阵，用于把体坐标系速度/力投影到地球 NED 系。\n' ...
             '分块与公式:\n' ...
             '  ①② 构造三个基本旋转矩阵 Rx(φ)、Ry(θ)、Rz(ψ)\n' ...
             '  ③④ 矩阵连乘: R(φ,θ,ψ) = Rz(ψ) · Ry(θ) · Rx(φ) ∈ SO(3)']), ...
    [20 -100], 'lightBlue');
end
