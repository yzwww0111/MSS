function subPath = slx_addAngleInterp2D(parentPath, name, pos, tableVar, onesColVar)
% slx_addAngleInterp2D  Level-3 pure-Simulink 2-D matrix linear interpolation
% along the uniform periodic heading axis raoAngles (0 : dTheta : 2*pi).
%
% Given a [M x nAng] table T and a [1 x nDir] query angle vector beta_RAO:
%   u    = beta_RAO / dTheta
%   k0   = sat(floor(u), [0, nAng - 2])
%   f    = u - k0                                     ([1 x nDir])
%   Y    = T(:, k0+1) + (T(:, k0+2) - T(:, k0+1)) .* (1_M * f)   ([M x nDir])
%
% Pure 2-D matrix operations (zero 3-D signals, zero MATLAB Function wrappers).

subPath = [parentPath '/' name];
add_block('simulink/Ports & Subsystems/Subsystem', subPath, 'Position', pos);
slx_clearSubsystem(subPath);

add_block('simulink/Ports & Subsystems/In1', [subPath '/beta_RAO'], ...
    'Port', '1', 'Position', [20 123 50 137]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/Y_interp'], ...
    'Port', '1', 'Position', [780 123 810 137]);

% 1. Normalized grid coordinate u = beta_RAO / dTheta
add_block('simulink/Math Operations/Gain', [subPath '/Div_dTheta'], ...
    'Gain', 'simParams.wave.inv_dTheta', 'Position', [90 115 150 145]);
add_block('simulink/Math Operations/Rounding Function', [subPath '/Floor_u'], ...
    'Operator', 'floor', 'Position', [185 115 225 145]);
add_block('simulink/Discontinuities/Saturation', [subPath '/Clamp_k0'], ...
    'UpperLimit', 'simParams.wave.maxAngIdx0', 'LowerLimit', '0', ...
    'Position', [255 115 285 145]);

% Fraction f = u - k0  ([1 x nDir])
add_block('simulink/Math Operations/Sum', [subPath '/Frac_f'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [325 215 355 255]);
add_block('simulink/Sources/Constant', [subPath '/Ones_M'], ...
    'Value', onesColVar, 'VectorParams1D', 'off', 'Position', [300 275 405 300]);
add_block('simulink/Math Operations/Product', [subPath '/F_Mat'], ...
    'Inputs', '**', 'Multiplication', 'Matrix(*)', 'Position', [445 230 485 280]);

% 1-based column indices idx = k0 + 1, idx1 = k0 + 2 (1-D length nDir)
add_block('simulink/Math Operations/Bias', [subPath '/Idx_1based'], ...
    'Bias', '1', 'Position', [325 115 365 145]);
add_block('simulink/Math Operations/Reshape', [subPath '/Idx_1D'], ...
    'OutputDimensionality', '1-D array', 'Position', [390 115 430 145]);
add_block('simulink/Math Operations/Bias', [subPath '/Idx_Next'], ...
    'Bias', '1', 'Position', [455 150 495 180]);

% Table constant [M x nAng] and column Selectors -> [M x nDir]
add_block('simulink/Sources/Constant', [subPath '/Table_2D'], ...
    'Value', tableVar, 'VectorParams1D', 'off', 'Position', [355 30 475 60]);
add_block('simulink/Signal Routing/Selector', [subPath '/Sel_Y0'], ...
    'NumberOfDimensions', '2', 'IndexMode', 'One-based', ...
    'IndexOptionArray', {'Select all', 'Index vector (port)'}, ...
    'IndexParamArray', {'1', '1'}, 'OutputSizeArray', {'1', '1'}, ...
    'Position', [535 55 585 105]);
add_block('simulink/Signal Routing/Selector', [subPath '/Sel_Y1'], ...
    'NumberOfDimensions', '2', 'IndexMode', 'One-based', ...
    'IndexOptionArray', {'Select all', 'Index vector (port)'}, ...
    'IndexParamArray', {'1', '1'}, 'OutputSizeArray', {'1', '1'}, ...
    'Position', [535 130 585 180]);

% Y_interp = Y0 + (Y1 - Y0) .* F_Mat
add_block('simulink/Math Operations/Sum', [subPath '/Diff_Y'], ...
    'IconShape', 'rectangular', 'Inputs', '-+', 'Position', [620 120 650 165]);
add_block('simulink/Math Operations/Product', [subPath '/Delta_Y'], ...
    'Inputs', '**', 'Multiplication', 'Element-wise(.*)', 'Position', [675 155 705 195]);
add_block('simulink/Math Operations/Sum', [subPath '/Sum_Y'], ...
    'IconShape', 'rectangular', 'Inputs', '++', 'Position', [730 105 760 155]);

% Wiring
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
    sprintf(['【3级数学子模块】二维矩阵浪向线性插值 (AngleInterp_2D)\n' ...
             '公式 (均匀角度网格 dθ = 2π/(N_ang-1)):\n' ...
             '  u = β_RAO / dθ,  k₀ = sat(floor(u), [0, N_ang-2]),  f = u - k₀\n' ...
             '  Y = T(:, k₀+1) + [T(:, k₀+2) - T(:, k₀+1)] ⊙ (1_M · f)']), ...
    [20 -85], 'lightBlue');
end
