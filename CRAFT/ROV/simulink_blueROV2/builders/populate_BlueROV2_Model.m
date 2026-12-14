function populate_BlueROV2_Model(subPath, targetL2)
% populate_BlueROV2_Model  Populate the Level-1 6-DOF BlueROV2 plant model
% (or a single Level-2 sub-module when targetL2 is provided) using pure
% Simulink matrix-vector blocks matching CRAFT/ROV/models/blueROV2.m.
%
% Theoretical Level-2 Classification (Fossen 2027 6-DOF Maneuvering Model):
%   1. RigidBody_Coriolis_CRB  : C_RB(nu2) * nu_r
%   2. AddedMass_Coriolis_CA   : C_A(nu_r) * nu_r
%   3. Hydrodynamic_Damping_D  : D(nu_r) * nu_r  (linear + quadratic rotational)
%   4. Restoring_Forces_g      : g(eta)          (weight & buoyancy restoring)
%   5. Kinematics_6DOF         : eta_dot = J(eta) * nu
%
% Usage:
%   populate_BlueROV2_Model(subPath)
%   populate_BlueROV2_Model(subPath, 'RigidBody_Coriolis_CRB')
%   populate_BlueROV2_Model(subPath, 'AddedMass_Coriolis_CA')
%   populate_BlueROV2_Model(subPath, 'Hydrodynamic_Damping_D')
%   populate_BlueROV2_Model(subPath, 'Restoring_Forces_g')
%   populate_BlueROV2_Model(subPath, 'Kinematics_6DOF')

if nargin >= 2 && ~isempty(targetL2)
    switch targetL2
        case 'RigidBody_Coriolis_CRB', buildCRB(subPath);
        case 'AddedMass_Coriolis_CA',  buildCA(subPath);
        case 'Hydrodynamic_Damping_D', buildDamping(subPath);
        case 'Restoring_Forces_g',     buildRestoring(subPath);
        case 'Kinematics_6DOF',        buildKinematics(subPath);
        otherwise
            error('populate_BlueROV2_Model:UnknownL2', 'Unknown Level-2 module: %s', targetL2);
    end
    return;
end

slx_clearSubsystem(subPath);

% ------------------------------------------------------------------------------
% PORTS
% ------------------------------------------------------------------------------
add_block('simulink/Ports & Subsystems/In1', [subPath '/tau_ext'], ...
    'Port', '1', 'PortDimensions', '6', 'SampleTime', '-1', ...
    'Position', [25 73 55 87]);
add_block('simulink/Ports & Subsystems/In1', [subPath '/nu_c'], ...
    'Port', '2', 'PortDimensions', '6', 'SampleTime', '-1', ...
    'Position', [25 203 55 217]);
add_block('simulink/Ports & Subsystems/In1', [subPath '/nu_c_dot'], ...
    'Port', '3', 'PortDimensions', '6', 'SampleTime', '-1', ...
    'Position', [25 33 55 47]);

add_block('simulink/Ports & Subsystems/Out1', [subPath '/nu'], ...
    'Port', '1', 'PortDimensions', '6', 'Position', [940 113 970 127]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/eta'], ...
    'Port', '2', 'PortDimensions', '6', 'Position', [940 443 970 457]);

% ------------------------------------------------------------------------------
% CONTINUOUS STATE INTEGRATORS (nu, eta)
% ------------------------------------------------------------------------------
add_block('simulink/Continuous/Integrator', [subPath '/Int_nu'], ...
    'InitialCondition', 'simParams.plant.nu0', ...
    'Position', [790 100 830 140]);
add_block('simulink/Continuous/Integrator', [subPath '/Int_eta'], ...
    'InitialCondition', 'simParams.plant.eta0', ...
    'Position', [790 430 830 470]);

% Relative velocity: nu_r = nu - nu_c
add_block('simulink/Math Operations/Sum', [subPath '/RelVel'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [130 185 160 225]);

add_block('simulink/Signal Routing/Selector', [subPath '/Sel_nu2'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '[4 5 6]', ...
    'Position', [130 250 165 280]);
add_block('simulink/Signal Routing/Selector', [subPath '/Sel_att'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '[4 5 6]', ...
    'Position', [130 400 165 430]);

% ------------------------------------------------------------------------------
% 5 THEORETICAL LEVEL-2 SUBSYSTEMS
% ------------------------------------------------------------------------------
crbPath = [subPath '/RigidBody_Coriolis_CRB'];
add_block('simulink/Ports & Subsystems/Subsystem', crbPath, ...
    'Position', [255 110 445 170], 'BackgroundColor', 'gray');
buildCRB(crbPath);

caPath = [subPath '/AddedMass_Coriolis_CA'];
add_block('simulink/Ports & Subsystems/Subsystem', caPath, ...
    'Position', [255 190 445 250], 'BackgroundColor', 'gray');
buildCA(caPath);

dampPath = [subPath '/Hydrodynamic_Damping_D'];
add_block('simulink/Ports & Subsystems/Subsystem', dampPath, ...
    'Position', [255 270 445 330], 'BackgroundColor', 'gray');
buildDamping(dampPath);

restPath = [subPath '/Restoring_Forces_g'];
add_block('simulink/Ports & Subsystems/Subsystem', restPath, ...
    'Position', [255 350 445 410], 'BackgroundColor', 'gray');
buildRestoring(restPath);

kinPath = [subPath '/Kinematics_6DOF'];
add_block('simulink/Ports & Subsystems/Subsystem', kinPath, ...
    'Position', [255 430 445 495], 'BackgroundColor', 'lightBlue');
buildKinematics(kinPath);

% ------------------------------------------------------------------------------
% EQUATION OF MOTION: nu_dot = nu_c_dot + Minv * (tau_ext - CRB - CA - D - g)
% ------------------------------------------------------------------------------
add_block('simulink/Math Operations/Sum', [subPath '/Net_Wrench'], ...
    'IconShape', 'rectangular', 'Inputs', '+----', 'Position', [540 75 575 265]);
add_block('simulink/Math Operations/Gain', [subPath '/Gain_Minv'], ...
    'Gain', 'simParams.plant.Minv', 'Multiplication', 'Matrix(K*u)', ...
    'Position', [620 150 680 190]);
add_block('simulink/Math Operations/Sum', [subPath '/Sum_nudot'], ...
    'IconShape', 'rectangular', 'Inputs', '++', 'Position', [715 95 745 145]);

% Wiring
add_line(subPath, 'Int_nu/1',  'nu/1');
add_line(subPath, 'Int_eta/1', 'eta/1');

add_line(subPath, 'Int_nu/1',  'RelVel/1',  'autorouting', 'on');
add_line(subPath, 'nu_c/1',    'RelVel/2',  'autorouting', 'on');
add_line(subPath, 'Int_nu/1',  'Sel_nu2/1', 'autorouting', 'on');
add_line(subPath, 'Int_eta/1', 'Sel_att/1', 'autorouting', 'on');

add_line(subPath, 'RelVel/1',  'RigidBody_Coriolis_CRB/1', 'autorouting', 'on');
add_line(subPath, 'Sel_nu2/1', 'RigidBody_Coriolis_CRB/2', 'autorouting', 'on');
add_line(subPath, 'RelVel/1',  'AddedMass_Coriolis_CA/1',  'autorouting', 'on');
add_line(subPath, 'RelVel/1',  'Hydrodynamic_Damping_D/1', 'autorouting', 'on');
add_line(subPath, 'Sel_att/1', 'Restoring_Forces_g/1',     'autorouting', 'on');

add_line(subPath, 'Int_nu/1',  'Kinematics_6DOF/1', 'autorouting', 'on');
add_line(subPath, 'Sel_att/1', 'Kinematics_6DOF/2', 'autorouting', 'on');

add_line(subPath, 'tau_ext/1',                'Net_Wrench/1', 'autorouting', 'on');
add_line(subPath, 'RigidBody_Coriolis_CRB/1', 'Net_Wrench/2', 'autorouting', 'on');
add_line(subPath, 'AddedMass_Coriolis_CA/1',  'Net_Wrench/3', 'autorouting', 'on');
add_line(subPath, 'Hydrodynamic_Damping_D/1', 'Net_Wrench/4', 'autorouting', 'on');
add_line(subPath, 'Restoring_Forces_g/1',     'Net_Wrench/5', 'autorouting', 'on');

add_line(subPath, 'Net_Wrench/1', 'Gain_Minv/1');
add_line(subPath, 'nu_c_dot/1',   'Sum_nudot/1', 'autorouting', 'on');
add_line(subPath, 'Gain_Minv/1',  'Sum_nudot/2', 'autorouting', 'on');
add_line(subPath, 'Sum_nudot/1',  'Int_nu/1');
add_line(subPath, 'Kinematics_6DOF/1', 'Int_eta/1', 'autorouting', 'on');

slx_addAnnotation(subPath, ...
    sprintf(['【1级模块】BlueROV2 六自由度动力学与运动学模型 (BlueROV2_Model, ode4)\n' ...
             '控制方程 (Fossen 2027):\n' ...
             '  ν_r = ν - ν_c\n' ...
             '  ν̇   = ν̇_c + M⁻¹ · [τ_ext - C_RB(ν₂)·ν_r - C_A(ν_r)·ν_r - D(ν_r)·ν_r - g(η)]\n' ...
             '  η̇   = J(η) · ν']), ...
    [25 -100], 'gray');
end

% ==============================================================================
% LEVEL-2 (1/5): RigidBody_Coriolis_CRB
% ==============================================================================
function buildCRB(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1', [p '/nu_r'], ...
    'Port', '1', 'PortDimensions', '6', 'Position', [20 73 50 87]);
add_block('simulink/Ports & Subsystems/In1', [p '/nu2'], ...
    'Port', '2', 'PortDimensions', '3', 'Position', [20 183 50 197]);
add_block('simulink/Ports & Subsystems/Out1', [p '/CRB_nu_r'], ...
    'Port', '1', 'PortDimensions', '6', 'Position', [660 123 690 137]);

add_block('simulink/Math Operations/Gain', [p '/Gain_H'], ...
    'Gain', 'simParams.plant.H_rG', 'Multiplication', 'Matrix(K*u)', ...
    'Position', [95 60 155 100]);
add_block('simulink/Signal Routing/Demux', [p '/Demux_vG'], ...
    'Outputs', '[3 3]', 'Position', [185 50 190 110]);

slx_addCross3(p, 'Cross_Linear', [265 45 340 95]);
add_block('simulink/Math Operations/Gain', [p '/Gain_m'], ...
    'Gain', 'simParams.plant.m', 'Position', [375 55 430 85]);

add_block('simulink/Math Operations/Gain', [p '/Gain_IG'], ...
    'Gain', 'simParams.plant.I_G', 'Multiplication', 'Matrix(K*u)', ...
    'Position', [150 170 215 210]);
slx_addCross3(p, 'Cross_Gyro', [265 150 340 200]);

add_block('simulink/Signal Routing/Mux', [p '/Mux_CRB_CG'], ...
    'Inputs', '2', 'Position', [475 95 480 165]);
add_block('simulink/Math Operations/Gain', [p '/Gain_HT'], ...
    'Gain', 'simParams.plant.H_rG_T', 'Multiplication', 'Matrix(K*u)', ...
    'Position', [530 110 605 150]);

add_line(p, 'nu_r/1',         'Gain_H/1');
add_line(p, 'Gain_H/1',       'Demux_vG/1');
add_line(p, 'nu2/1',          'Cross_Linear/1', 'autorouting', 'on');
add_line(p, 'Demux_vG/1',     'Cross_Linear/2', 'autorouting', 'on');
add_line(p, 'Cross_Linear/1', 'Gain_m/1');
add_line(p, 'nu2/1',          'Gain_IG/1',      'autorouting', 'on');
add_line(p, 'Demux_vG/2',     'Cross_Gyro/1',   'autorouting', 'on');
add_line(p, 'Gain_IG/1',      'Cross_Gyro/2',   'autorouting', 'on');
add_line(p, 'Gain_m/1',       'Mux_CRB_CG/1',   'autorouting', 'on');
add_line(p, 'Cross_Gyro/1',   'Mux_CRB_CG/2',   'autorouting', 'on');
add_line(p, 'Mux_CRB_CG/1',   'Gain_HT/1');
add_line(p, 'Gain_HT/1',      'CRB_nu_r/1');

slx_addAnnotation(p, ...
    sprintf(['【2级子模块】刚体科氏与向心力项 (RigidBody_Coriolis_CRB, rbody.m)\n' ...
             '公式 (螺旋变换 H = H(r_bG)):\n' ...
             '  v_G = H · ν_r = [v_{G1}; v_{G2}]\n' ...
             '  C_RB(ν₂)·ν_r = H^T · [ m·(ν₂ × v_{G1}) ; v_{G2} × (I_G · ν₂) ]']), ...
    [20 -85], 'white');
end

% ==============================================================================
% LEVEL-2 (2/5): AddedMass_Coriolis_CA
% ==============================================================================
function buildCA(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1', [p '/nu_r'], ...
    'Port', '1', 'PortDimensions', '6', 'Position', [20 123 50 137]);
add_block('simulink/Ports & Subsystems/Out1', [p '/CA_nu_r'], ...
    'Port', '1', 'PortDimensions', '6', 'Position', [620 123 650 137]);

add_block('simulink/Signal Routing/Demux', [p '/Demux_nur'], ...
    'Outputs', '[3 3]', 'Position', [100 35 105 95]);
add_block('simulink/Math Operations/Gain', [p '/Gain_MA'], ...
    'Gain', 'simParams.plant.MA_sym', 'Multiplication', 'Matrix(K*u)', ...
    'Position', [105 130 175 170]);
add_block('simulink/Signal Routing/Demux', [p '/Demux_pA'], ...
    'Outputs', '[3 3]', 'Position', [215 120 220 180]);

slx_addCross3(p, 'Cross_nu2_p1', [300 30 375 80]);
slx_addCross3(p, 'Cross_nu1_p1', [300 105 375 155]);
slx_addCross3(p, 'Cross_nu2_p2', [300 180 375 230]);

add_block('simulink/Math Operations/Sum', [p '/Sum_Moment'], ...
    'IconShape', 'rectangular', 'Inputs', '++', 'Position', [430 140 460 190]);
add_block('simulink/Signal Routing/Mux', [p '/Mux_CA'], ...
    'Inputs', '2', 'Position', [530 95 535 165]);

add_line(p, 'nu_r/1',         'Demux_nur/1',    'autorouting', 'on');
add_line(p, 'nu_r/1',         'Gain_MA/1',      'autorouting', 'on');
add_line(p, 'Gain_MA/1',      'Demux_pA/1');
add_line(p, 'Demux_nur/2',    'Cross_nu2_p1/1', 'autorouting', 'on');
add_line(p, 'Demux_pA/1',     'Cross_nu2_p1/2', 'autorouting', 'on');
add_line(p, 'Demux_nur/1',    'Cross_nu1_p1/1', 'autorouting', 'on');
add_line(p, 'Demux_pA/1',     'Cross_nu1_p1/2', 'autorouting', 'on');
add_line(p, 'Demux_nur/2',    'Cross_nu2_p2/1', 'autorouting', 'on');
add_line(p, 'Demux_pA/2',     'Cross_nu2_p2/2', 'autorouting', 'on');
add_line(p, 'Cross_nu1_p1/1', 'Sum_Moment/1',   'autorouting', 'on');
add_line(p, 'Cross_nu2_p2/1', 'Sum_Moment/2',   'autorouting', 'on');
add_line(p, 'Cross_nu2_p1/1', 'Mux_CA/1',       'autorouting', 'on');
add_line(p, 'Sum_Moment/1',   'Mux_CA/2',       'autorouting', 'on');
add_line(p, 'Mux_CA/1',       'CA_nu_r/1');

slx_addAnnotation(p, ...
    sprintf(['【2级子模块】附加质量科氏与向心力项 (AddedMass_Coriolis_CA, m2c.m)\n' ...
             '公式 (广义动量 p_A = M_{A,sym} · ν_r = [p_{A1}; p_{A2}]):\n' ...
             '  C_A(ν_r)·ν_r = [ ν_{r2} × p_{A1} ; (ν_{r1} × p_{A1}) + (ν_{r2} × p_{A2}) ]']), ...
    [20 -80], 'white');
end

% ==============================================================================
% LEVEL-2 (3/5): Hydrodynamic_Damping_D
% ==============================================================================
function buildDamping(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1', [p '/nu_r'], ...
    'Port', '1', 'PortDimensions', '6', 'Position', [20 83 50 97]);
add_block('simulink/Ports & Subsystems/Out1', [p '/D_nu_r'], ...
    'Port', '1', 'PortDimensions', '6', 'Position', [560 93 590 107]);

add_block('simulink/Math Operations/Gain', [p '/Gain_Dlin'], ...
    'Gain', 'simParams.plant.D', 'Multiplication', 'Matrix(K*u)', ...
    'Position', [150 40 220 80]);

add_block('simulink/Signal Routing/Selector', [p '/Sel_nur2'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '[4 5 6]', ...
    'Position', [115 130 155 165]);
add_block('simulink/Math Operations/Abs', [p '/Abs_nur2'], ...
    'Position', [195 165 225 195]);
add_block('simulink/Sources/Constant', [p '/d_nl_456'], ...
    'Value', 'simParams.plant.d_nl_456', 'Position', [150 215 245 240]);
add_block('simulink/Math Operations/Product', [p '/Quad_Damp'], ...
    'Inputs', '***', 'Multiplication', 'Element-wise(.*)', ...
    'Position', [290 135 320 195]);
add_block('simulink/Math Operations/Gain', [p '/Pad_6'], ...
    'Gain', 'simParams.plant.P_rot_to_6', 'Multiplication', 'Matrix(K*u)', ...
    'Position', [365 145 430 185]);

add_block('simulink/Math Operations/Sum', [p '/Sum_D'], ...
    'IconShape', 'rectangular', 'Inputs', '++', 'Position', [480 75 510 125]);

add_line(p, 'nu_r/1',      'Gain_Dlin/1', 'autorouting', 'on');
add_line(p, 'nu_r/1',      'Sel_nur2/1',  'autorouting', 'on');
add_line(p, 'Sel_nur2/1',  'Abs_nur2/1',  'autorouting', 'on');
add_line(p, 'Sel_nur2/1',  'Quad_Damp/1', 'autorouting', 'on');
add_line(p, 'Abs_nur2/1',  'Quad_Damp/2', 'autorouting', 'on');
add_line(p, 'd_nl_456/1',  'Quad_Damp/3', 'autorouting', 'on');
add_line(p, 'Quad_Damp/1', 'Pad_6/1');
add_line(p, 'Gain_Dlin/1', 'Sum_D/1',     'autorouting', 'on');
add_line(p, 'Pad_6/1',     'Sum_D/2',     'autorouting', 'on');
add_line(p, 'Sum_D/1',     'D_nu_r/1');

slx_addAnnotation(p, ...
    sprintf(['【2级子模块】水动力线性与二次旋转阻尼 (Hydrodynamic_Damping_D)\n' ...
             '公式:\n' ...
             '  D(ν_r)·ν_r = D_lin · ν_r + P_rot · (d_{nl,456} ⊙ ν_{r2} ⊙ |ν_{r2}|)']), ...
    [20 -75], 'white');
end

% ==============================================================================
% LEVEL-2 (4/5): Restoring_Forces_g
% ==============================================================================
function buildRestoring(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1', [p '/att'], ...
    'Port', '1', 'PortDimensions', '3', 'Position', [20 83 50 97]);
add_block('simulink/Ports & Subsystems/Out1', [p '/g_eta'], ...
    'Port', '1', 'PortDimensions', '6', 'Position', [620 93 650 107]);

slx_addRzyx(p, 'Rzyx_Rest', [95 65 170 115]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_r3'], ...
    'NumberOfDimensions', '2', 'IndexMode', 'One-based', ...
    'IndexOptionArray', {'Index vector (dialog)', 'Select all'}, ...
    'IndexParamArray', {'3', '1'}, 'OutputSizeArray', {'1', '1'}, ...
    'Position', [205 70 255 110]);
add_block('simulink/Math Operations/Reshape', [p '/r3_1D'], ...
    'OutputDimensionality', '1-D array', 'Position', [285 75 325 105]);

add_block('simulink/Math Operations/Gain', [p '/g_force'], ...
    'Gain', '-simParams.plant.W_minus_B', 'Position', [375 35 450 65]);
add_block('simulink/Sources/Constant', [p '/MomentArm'], ...
    'Value', 'simParams.plant.moment_arm_g', 'Position', [290 140 385 165]);
slx_addCross3(p, 'g_moment', [405 105 475 155]);

add_block('simulink/Signal Routing/Mux', [p '/Mux_g'], ...
    'Inputs', '2', 'Position', [540 70 545 130]);

add_line(p, 'att/1',       'Rzyx_Rest/1');
add_line(p, 'Rzyx_Rest/1', 'Sel_r3/1');
add_line(p, 'Sel_r3/1',    'r3_1D/1');
add_line(p, 'r3_1D/1',     'g_force/1',  'autorouting', 'on');
add_line(p, 'r3_1D/1',     'g_moment/1', 'autorouting', 'on');
add_line(p, 'MomentArm/1', 'g_moment/2', 'autorouting', 'on');
add_line(p, 'g_force/1',   'Mux_g/1',    'autorouting', 'on');
add_line(p, 'g_moment/1',  'Mux_g/2',    'autorouting', 'on');
add_line(p, 'Mux_g/1',     'g_eta/1');

slx_addAnnotation(p, ...
    sprintf(['【2级子模块】静水恢复力与力矩向量 (Restoring_Forces_g, gvect.m)\n' ...
             '公式 (r₃ = R(3,:)^T = [-sinθ; cosθ·sinφ; cosθ·cosφ]):\n' ...
             '  g(η) = [ -(W - B) · r₃ ; r₃ × (r_{bG}·W - r_{bB}·B) ]']), ...
    [20 -80], 'white');
end

% ==============================================================================
% LEVEL-2 (5/5): Kinematics_6DOF
% ==============================================================================
function buildKinematics(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1', [p '/nu'], ...
    'Port', '1', 'PortDimensions', '6', 'Position', [20 63 50 77]);
add_block('simulink/Ports & Subsystems/In1', [p '/att'], ...
    'Port', '2', 'PortDimensions', '3', 'Position', [20 173 50 187]);
add_block('simulink/Ports & Subsystems/Out1', [p '/eta_dot'], ...
    'Port', '1', 'PortDimensions', '6', 'Position', [520 93 550 107]);

add_block('simulink/Signal Routing/Demux', [p '/Demux_nu'], ...
    'Outputs', '[3 3]', 'Position', [95 40 100 100]);

slx_addRzyx(p, 'Rzyx_Kin', [150 115 225 165]);
slx_addTzyx(p, 'Tzyx_Kin', [150 185 225 235]);

add_block('simulink/Math Operations/Product', [p '/p_dot'], ...
    'Inputs', '**', 'Multiplication', 'Matrix(*)', 'Position', [305 45 345 90]);
add_block('simulink/Math Operations/Product', [p '/att_dot'], ...
    'Inputs', '**', 'Multiplication', 'Matrix(*)', 'Position', [305 135 345 180]);
add_block('simulink/Signal Routing/Mux', [p '/Mux_etadot'], ...
    'Inputs', '2', 'Position', [435 70 440 130]);

add_line(p, 'nu/1',       'Demux_nu/1');
add_line(p, 'att/1',      'Rzyx_Kin/1',   'autorouting', 'on');
add_line(p, 'att/1',      'Tzyx_Kin/1',   'autorouting', 'on');
add_line(p, 'Rzyx_Kin/1', 'p_dot/1',      'autorouting', 'on');
add_line(p, 'Demux_nu/1', 'p_dot/2',      'autorouting', 'on');
add_line(p, 'Tzyx_Kin/1', 'att_dot/1',    'autorouting', 'on');
add_line(p, 'Demux_nu/2', 'att_dot/2',    'autorouting', 'on');
add_line(p, 'p_dot/1',    'Mux_etadot/1', 'autorouting', 'on');
add_line(p, 'att_dot/1',  'Mux_etadot/2', 'autorouting', 'on');
add_line(p, 'Mux_etadot/1', 'eta_dot/1');

slx_addAnnotation(p, ...
    sprintf(['【2级子模块】六自由度运动学变换 (Kinematics_6DOF, eulerang.m)\n' ...
             '公式:\n' ...
             '  η̇ = [ ṗ^n ; Θ̇ ] = [ R_zyx(φ,θ,ψ)·ν₁ ; T_zyx(φ,θ)·ν₂ ]']), ...
    [20 -80], 'white');
end
