function subPath = slx_addAngleInterp2D(parentPath, name, pos, tableVar, onesColVar)
% slx_addAngleInterp2D  Pure 2-D matrix heading linear interpolation

subPath = [parentPath '/' name];
add_block('simulink/Ports & Subsystems/Subsystem', subPath, 'Position', pos);
slx_clearSubsystem(subPath);
slx_tag(subPath, '2D矩阵浪向插值');

add_block('simulink/Ports & Subsystems/In1',  [subPath '/beta_RAO'], 'Port', '1', 'Position', [20 123 50 137]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/Y_interp'], 'Port', '1', 'Position', [780 123 810 137]);

add_block('simulink/Math Operations/Gain', [subPath '/Div_dTheta'], 'Gain', 'simParams.wave.inv_dTheta', 'Position', [90 115 150 145]);
add_block('simulink/Math Operations/Rounding Function', [subPath '/Floor_u'], 'Operator', 'floor', 'Position', [185 115 225 145]);
add_block('simulink/Discontinuities/Saturation', [subPath '/Clamp_k0'], 'UpperLimit', 'simParams.wave.maxAngIdx0', 'LowerLimit', '0', 'Position', [255 115 285 145]);

add_block('simulink/Math Operations/Sum', [subPath '/Frac_f'], 'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [325 215 355 255]);
add_block('simulink/Sources/Constant', [subPath '/Ones_M'], 'Value', onesColVar, 'VectorParams1D', 'off', 'Position', [300 275 405 300]);
add_block('simulink/Math Operations/Product', [subPath '/F_Mat'], 'Inputs', '**', 'Multiplication', 'Matrix(*)', 'Position', [445 230 485 280]);

add_block('simulink/Math Operations/Bias', [subPath '/Idx_1based'], 'Bias', '1', 'Position', [325 115 365 145]);
add_block('simulink/Math Operations/Reshape', [subPath '/Idx_1D'], 'OutputDimensionality', '1-D array', 'Position', [390 115 430 145]);
add_block('simulink/Math Operations/Bias', [subPath '/Idx_Next'], 'Bias', '1', 'Position', [455 150 495 180]);

add_block('simulink/Sources/Constant', [subPath '/Table_2D'], 'Value', tableVar, 'VectorParams1D', 'off', 'Position', [355 30 475 60]);
add_block('simulink/Signal Routing/Selector', [subPath '/Sel_Y0'], 'NumberOfDimensions', '2', 'IndexMode', 'One-based', ...
    'IndexOptionArray', {'Select all', 'Index vector (port)'}, 'IndexParamArray', {'1', '1'}, 'OutputSizeArray', {'1', '1'}, 'Position', [535 55 585 105]);
add_block('simulink/Signal Routing/Selector', [subPath '/Sel_Y1'], 'NumberOfDimensions', '2', 'IndexMode', 'One-based', ...
    'IndexOptionArray', {'Select all', 'Index vector (port)'}, 'IndexParamArray', {'1', '1'}, 'OutputSizeArray', {'1', '1'}, 'Position', [535 130 585 180]);

add_block('simulink/Math Operations/Sum', [subPath '/Diff_Y'], 'IconShape', 'rectangular', 'Inputs', '-+', 'Position', [620 120 650 165]);
add_block('simulink/Math Operations/Product', [subPath '/Delta_Y'], 'Inputs', '**', 'Multiplication', 'Element-wise(.*)', 'Position', [675 155 705 195]);
add_block('simulink/Math Operations/Sum', [subPath '/Sum_Y'], 'IconShape', 'rectangular', 'Inputs', '++', 'Position', [730 105 760 155]);

slx_tag([subPath '/Div_dTheta'], '① 角度归一化 u=β/dθ');
slx_tag([subPath '/Floor_u'],    '② 向下取整');
slx_tag([subPath '/Clamp_k0'],   '② 限幅 k0∈[0,35]');
slx_tag([subPath '/Frac_f'],     '③ 插值小数 f=u-k0');
slx_tag([subPath '/F_Mat'],      '③ 扩展成权重矩阵');
slx_tag([subPath '/Table_2D'],   '④ RAO/漂移总表');
slx_tag([subPath '/Sel_Y0'],     '⑤ 取左邻列 T(:,k0+1)');
slx_tag([subPath '/Sel_Y1'],     '⑤ 取右邻列 T(:,k0+2)');
slx_tag([subPath '/Sum_Y'],      '⑥ 线性插值结果');

add_line(subPath, 'beta_RAO/1',   'Div_dTheta/1');
add_line(subPath, 'Div_dTheta/1', 'Floor_u/1',    'autorouting', 'on');
add_line(subPath, 'Floor_u/1',    'Clamp_k0/1');
add_line(subPath, 'Div_dTheta/1', 'Frac_f/1',     'autorouting', 'on');
add_line(subPath, 'Clamp_k0/1',   'Frac_f/2',     'autorouting', 'on');
add_line(subPath, 'Ones_M/1',     'F_Mat/1',      'autorouting', 'on');
add_line(subPath, 'Frac_f/1',     'F_Mat/2',      'autorouting', 'on');
add_line(subPath, 'Clamp_k0/1',   'Idx_1based/1');
add_line(subPath, 'Idx_1based/1', 'Idx_1D/1');
add_line(subPath, 'Idx_1D/1',     'Idx_Next/1',   'autorouting', 'on');
add_line(subPath, 'Table_2D/1',   'Sel_Y0/1',     'autorouting', 'on');
add_line(subPath, 'Idx_1D/1',     'Sel_Y0/2',     'autorouting', 'on');
add_line(subPath, 'Table_2D/1',   'Sel_Y1/1',     'autorouting', 'on');
add_line(subPath, 'Idx_Next/1',   'Sel_Y1/2',     'autorouting', 'on');
add_line(subPath, 'Sel_Y0/1',     'Diff_Y/1',     'autorouting', 'on');
add_line(subPath, 'Sel_Y1/1',     'Diff_Y/2',     'autorouting', 'on');
add_line(subPath, 'Diff_Y/1',     'Delta_Y/1',    'autorouting', 'on');
add_line(subPath, 'F_Mat/1',      'Delta_Y/2',    'autorouting', 'on');
add_line(subPath, 'Sel_Y0/1',     'Sum_Y/1',      'autorouting', 'on');
add_line(subPath, 'Delta_Y/1',    'Sum_Y/2',      'autorouting', 'on');
add_line(subPath, 'Sum_Y/1',      'Y_interp/1');

slx_addAnnotation(subPath, ...
    sprintf(['【数学基础子模块】二维矩阵浪向线性插值 (AngleInterp_2D)\n' ...
             '功能: 对 24 个相对浪向 β_RAO 一次性在均匀角度表 (0°:10°:360°) 中做矩阵线性插值，无需循环。\n' ...
             '分块与公式:\n' ...
             '  ①② 索引: u = β_RAO / dθ,  k0 = sat(floor(u), [0, 35])\n' ...
             '  ③   权重: f = u - k0 ∈ [0,1],  扩展为 [M×24] 权重矩阵 1_M·f\n' ...
             '  ④~⑥ 插值: Y = T(:, k0+1) + [T(:, k0+2) - T(:, k0+1)] ⊙ (1_M·f)']), ...
    [20 -115], 'lightBlue');
end
