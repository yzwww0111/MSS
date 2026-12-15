function populate_BlueROV2_Model(subPath, targetL2)
% populate_BlueROV2_Model  Populate the Level-1 6-DOF BlueROV2 plant model
% with deep, clean hierarchical modularization (L1 -> L2 -> L3 -> L4):
%
%   L2-1 RigidBody_Coriolis_CRB
%         ├── L3-1 Screw_Velocity_Transform   (v_G = H·ν_r -> [v_{G1}, v_{G2}])
%         ├── L3-2 CG_Coriolis_Wrench         (含 L4 Cross3: [m(ν₂×v_{G1}); v_{G2}×(I_G·ν₂)])
%         └── L3-3 Screw_Wrench_Transform     (H^T · τ_{RB,CG})
%   L2-2 AddedMass_Coriolis_CA
%         ├── L3-1 AddedMass_Momentum         (p_A = M_{A,sym}·ν_r -> [p_{A1}, p_{A2}])
%         └── L3-2 Kirchhoff_Cross_Wrench     (含 L4 Cross3: [ν_{r2}×p_{A1}; ν_{r1}×p_{A1}+ν_{r2}×p_{A2}])
%   L2-3 Hydrodynamic_Damping_D
%         ├── L3-1 Linear_Damping             (D_lin · ν_r)
%         └── L3-2 Quadratic_Rotational_Damp  (P_rot · (d_{nl,456} ⊙ ν_{r2} ⊙ |ν_{r2}|))
%   L2-4 Restoring_Forces_g
%         ├── L3-1 Gravity_Direction_r3       (含 L4 Rzyx: r₃ = R(3,:)^T)
%         └── L3-2 Buoyancy_Wrench_Calc       (含 L4 Cross3: [-(W-B)r₃; r₃×(r_{bG}W - r_{bB}B)])
%   L2-5 Kinematics_6DOF
%         ├── L3-1 Translational_Kinematics   (含 L4 Rzyx: ṗ^n = R·ν₁)
%         └── L3-2 Attitude_Kinematics        (含 L4 Tzyx: Θ̇ = T·ν₂)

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

add_block('simulink/Ports & Subsystems/In1',  [subPath '/tau_ext'],  'Port', '1', 'PortDimensions', '6', 'SampleTime', '-1', 'Position', [25 73 55 87]);
add_block('simulink/Ports & Subsystems/In1',  [subPath '/nu_c'],     'Port', '2', 'PortDimensions', '6', 'SampleTime', '-1', 'Position', [25 203 55 217]);
add_block('simulink/Ports & Subsystems/In1',  [subPath '/nu_c_dot'], 'Port', '3', 'PortDimensions', '6', 'SampleTime', '-1', 'Position', [25 33 55 47]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/nu'],       'Port', '1', 'PortDimensions', '6', 'Position', [940 113 970 127]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/eta'],      'Port', '2', 'PortDimensions', '6', 'Position', [940 443 970 457]);

add_block('simulink/Continuous/Integrator', [subPath '/Int_nu'],  'InitialCondition', 'simParams.plant.nu0',  'Position', [790 100 830 140]);
add_block('simulink/Continuous/Integrator', [subPath '/Int_eta'], 'InitialCondition', 'simParams.plant.eta0', 'Position', [790 430 830 470]);

add_block('simulink/Math Operations/Sum', [subPath '/RelVel'], 'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [130 185 160 225]);
add_block('simulink/Signal Routing/Selector', [subPath '/Sel_nu2'], 'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[4 5 6]', 'Position', [130 250 165 280]);
add_block('simulink/Signal Routing/Selector', [subPath '/Sel_att'], 'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[4 5 6]', 'Position', [130 400 165 430]);

crbPath  = [subPath '/RigidBody_Coriolis_CRB'];
caPath   = [subPath '/AddedMass_Coriolis_CA'];
dampPath = [subPath '/Hydrodynamic_Damping_D'];
restPath = [subPath '/Restoring_Forces_g'];
kinPath  = [subPath '/Kinematics_6DOF'];

add_block('simulink/Ports & Subsystems/Subsystem', crbPath,  'Position', [255 110 445 170], 'BackgroundColor', 'gray');
add_block('simulink/Ports & Subsystems/Subsystem', caPath,   'Position', [255 190 445 250], 'BackgroundColor', 'gray');
add_block('simulink/Ports & Subsystems/Subsystem', dampPath, 'Position', [255 270 445 330], 'BackgroundColor', 'gray');
add_block('simulink/Ports & Subsystems/Subsystem', restPath, 'Position', [255 350 445 410], 'BackgroundColor', 'gray');
add_block('simulink/Ports & Subsystems/Subsystem', kinPath,  'Position', [255 430 445 495], 'BackgroundColor', 'lightBlue');

buildCRB(crbPath);
buildCA(caPath);
buildDamping(dampPath);
buildRestoring(restPath);
buildKinematics(kinPath);

add_block('simulink/Math Operations/Sum',  [subPath '/Net_Wrench'], 'IconShape', 'rectangular', 'Inputs', '+----', 'Position', [540 75 575 265]);
add_block('simulink/Math Operations/Gain', [subPath '/Gain_Minv'],  'Gain', 'simParams.plant.Minv', 'Multiplication', 'Matrix(K*u)', 'Position', [620 150 680 190]);
add_block('simulink/Math Operations/Sum',  [subPath '/Sum_nudot'],  'IconShape', 'rectangular', 'Inputs', '++', 'Position', [715 95 745 145]);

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
add_line(subPath, 'Int_nu/1',  'Kinematics_6DOF/1',        'autorouting', 'on');
add_line(subPath, 'Sel_att/1', 'Kinematics_6DOF/2',        'autorouting', 'on');

add_line(subPath, 'tau_ext/1',                'Net_Wrench/1', 'autorouting', 'on');
add_line(subPath, 'RigidBody_Coriolis_CRB/1', 'Net_Wrench/2', 'autorouting', 'on');
add_line(subPath, 'AddedMass_Coriolis_CA/1',  'Net_Wrench/3', 'autorouting', 'on');
add_line(subPath, 'Hydrodynamic_Damping_D/1', 'Net_Wrench/4', 'autorouting', 'on');
add_line(subPath, 'Restoring_Forces_g/1',     'Net_Wrench/5', 'autorouting', 'on');

add_line(subPath, 'Net_Wrench/1',      'Gain_Minv/1');
add_line(subPath, 'nu_c_dot/1',        'Sum_nudot/1', 'autorouting', 'on');
add_line(subPath, 'Gain_Minv/1',       'Sum_nudot/2', 'autorouting', 'on');
add_line(subPath, 'Sum_nudot/1',       'Int_nu/1');
add_line(subPath, 'Kinematics_6DOF/1', 'Int_eta/1',   'autorouting', 'on');

slx_addAnnotation(subPath, ...
    sprintf(['【1级模块】BlueROV2 六自由度动力学与运动学模型 (BlueROV2_Model, ode4)\n' ...
             '控制方程 (Fossen 2027):\n' ...
             '  ν_r = ν - ν_c\n' ...
             '  ν̇   = ν̇_c + M⁻¹ · [τ_ext - C_RB(ν₂)·ν_r - C_A(ν_r)·ν_r - D(ν_r)·ν_r - g(η)]\n' ...
             '  η̇   = J(η) · ν']), ...
    [25 -100], 'gray');
end

% ==============================================================================
% LEVEL-2 (1/5): RigidBody_Coriolis_CRB -> 3 clean Level-3 sub-modules
% ==============================================================================
function buildCRB(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/nu_r'],     'Port', '1', 'PortDimensions', '6', 'Position', [20 68 50 82]);
add_block('simulink/Ports & Subsystems/In1',  [p '/nu2'],      'Port', '2', 'PortDimensions', '3', 'Position', [20 158 50 172]);
add_block('simulink/Ports & Subsystems/Out1', [p '/CRB_nu_r'], 'Port', '1', 'PortDimensions', '6', 'Position', [710 103 740 117]);

s1 = [p '/Screw_Velocity_Transform'];
s2 = [p '/CG_Coriolis_Wrench'];
s3 = [p '/Screw_Wrench_Transform'];
add_block('simulink/Ports & Subsystems/Subsystem', s1, 'Position', [100 35 265 115], 'BackgroundColor', 'gray');
add_block('simulink/Ports & Subsystems/Subsystem', s2, 'Position', [320 55 485 165], 'BackgroundColor', 'gray');
add_block('simulink/Ports & Subsystems/Subsystem', s3, 'Position', [535 70 675 150], 'BackgroundColor', 'gray');
buildL3ScrewVel(s1);
buildL3CGCoriolis(s2);
buildL3ScrewWrench(s3);

add_line(p, 'nu_r/1',                    'Screw_Velocity_Transform/1');
add_line(p, 'Screw_Velocity_Transform/1','CG_Coriolis_Wrench/1', 'autorouting', 'on');
add_line(p, 'Screw_Velocity_Transform/2','CG_Coriolis_Wrench/2', 'autorouting', 'on');
add_line(p, 'nu2/1',                     'CG_Coriolis_Wrench/3', 'autorouting', 'on');
add_line(p, 'CG_Coriolis_Wrench/1',      'Screw_Wrench_Transform/1');
add_line(p, 'Screw_Wrench_Transform/1',  'CRB_nu_r/1');

slx_addAnnotation(p, ...
    sprintf(['【2级子模块】刚体科氏与向心力项 (RigidBody_Coriolis_CRB) — 3 个 3 级子模块\n' ...
             '  L3-1 Screw_Velocity_Transform : [v_{G1}; v_{G2}] = H(r_{bG}) · ν_r\n' ...
             '  L3-2 CG_Coriolis_Wrench       : τ_{RB,CG} = [m·(ν₂×v_{G1}); v_{G2}×(I_G·ν₂)]\n' ...
             '  L3-3 Screw_Wrench_Transform   : C_RB·ν_r = H(r_{bG})^T · τ_{RB,CG}']), ...
    [20 -95], 'white');
end

function buildL3ScrewVel(p)
slx_clearSubsystem(p);
add_block('simulink/Ports & Subsystems/In1',  [p '/nu_r'], 'Port', '1', 'PortDimensions', '6', 'Position', [20 58 50 72]);
add_block('simulink/Ports & Subsystems/Out1', [p '/v_G1'], 'Port', '1', 'PortDimensions', '3', 'Position', [285 38 315 52]);
add_block('simulink/Ports & Subsystems/Out1', [p '/v_G2'], 'Port', '2', 'PortDimensions', '3', 'Position', [285 78 315 92]);
add_block('simulink/Math Operations/Gain', [p '/Gain_H'], 'Gain', 'simParams.plant.H_rG', 'Multiplication', 'Matrix(K*u)', 'Position', [100 45 165 85]);
add_block('simulink/Signal Routing/Demux', [p '/Demux_vG'], 'Outputs', '[3 3]', 'Position', [215 35 220 95]);
add_line(p, 'nu_r/1', 'Gain_H/1'); add_line(p, 'Gain_H/1', 'Demux_vG/1');
add_line(p, 'Demux_vG/1', 'v_G1/1', 'autorouting', 'on'); add_line(p, 'Demux_vG/2', 'v_G2/1', 'autorouting', 'on');
slx_addAnnotation(p, sprintf('【3级子模块】质心螺旋速度变换 (Screw_Velocity_Transform)\n公式: [v_{G1}; v_{G2}] = H(r_{bG}) · ν_r'), [20 -55], 'lightBlue');
end

function buildL3CGCoriolis(p)
slx_clearSubsystem(p);
add_block('simulink/Ports & Subsystems/In1',  [p '/v_G1'],     'Port', '1', 'PortDimensions', '3', 'Position', [20 43 50 57]);
add_block('simulink/Ports & Subsystems/In1',  [p '/v_G2'],     'Port', '2', 'PortDimensions', '3', 'Position', [20 113 50 127]);
add_block('simulink/Ports & Subsystems/In1',  [p '/nu2'],      'Port', '3', 'PortDimensions', '3', 'Position', [20 173 50 187]);
add_block('simulink/Ports & Subsystems/Out1', [p '/tau_RB_CG'],'Port', '1', 'PortDimensions', '6', 'Position', [450 93 480 107]);

slx_addCross3(p, 'Cross_Linear', [175 30 250 80]);
add_block('simulink/Math Operations/Gain', [p '/Gain_m'], 'Gain', 'simParams.plant.m', 'Position', [285 40 340 70]);
add_block('simulink/Math Operations/Gain', [p '/Gain_IG'], 'Gain', 'simParams.plant.I_G', 'Multiplication', 'Matrix(K*u)', 'Position', [85 160 150 200]);
slx_addCross3(p, 'Cross_Gyro', [175 120 250 170]);
add_block('simulink/Signal Routing/Mux', [p '/Mux_CRB_CG'], 'Inputs', '2', 'Position', [385 65 390 135]);

add_line(p, 'nu2/1',         'Cross_Linear/1', 'autorouting', 'on');
add_line(p, 'v_G1/1',        'Cross_Linear/2', 'autorouting', 'on');
add_line(p, 'Cross_Linear/1','Gain_m/1');
add_line(p, 'nu2/1',         'Gain_IG/1',      'autorouting', 'on');
add_line(p, 'v_G2/1',        'Cross_Gyro/1',   'autorouting', 'on');
add_line(p, 'Gain_IG/1',     'Cross_Gyro/2',   'autorouting', 'on');
add_line(p, 'Gain_m/1',      'Mux_CRB_CG/1',   'autorouting', 'on');
add_line(p, 'Cross_Gyro/1',  'Mux_CRB_CG/2',   'autorouting', 'on');
add_line(p, 'Mux_CRB_CG/1',  'tau_RB_CG/1');
slx_addAnnotation(p, sprintf('【3级子模块】质心处刚体科氏与陀螺力矩 (CG_Coriolis_Wrench, 含 4 级 Cross3)\n公式: τ_{RB,CG} = [m·(ν₂ × v_{G1}); v_{G2} × (I_G · ν₂)]'), [20 -55], 'lightBlue');
end

function buildL3ScrewWrench(p)
slx_clearSubsystem(p);
add_block('simulink/Ports & Subsystems/In1',  [p '/tau_RB_CG'], 'Port', '1', 'PortDimensions', '6', 'Position', [20 43 50 57]);
add_block('simulink/Ports & Subsystems/Out1', [p '/CRB_nu_r'],  'Port', '1', 'PortDimensions', '6', 'Position', [250 43 280 57]);
add_block('simulink/Math Operations/Gain', [p '/Gain_HT'], 'Gain', 'simParams.plant.H_rG_T', 'Multiplication', 'Matrix(K*u)', 'Position', [115 30 190 70]);
add_line(p, 'tau_RB_CG/1', 'Gain_HT/1'); add_line(p, 'Gain_HT/1', 'CRB_nu_r/1');
slx_addAnnotation(p, sprintf('【3级子模块】螺旋力变换回原点 CO (Screw_Wrench_Transform)\n公式: C_RB·ν_r = H(r_{bG})^T · τ_{RB,CG}'), [20 -55], 'lightBlue');
end

% ==============================================================================
% LEVEL-2 (2/5): AddedMass_Coriolis_CA -> 2 clean Level-3 sub-modules
% ==============================================================================
function buildCA(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/nu_r'],    'Port', '1', 'PortDimensions', '6', 'Position', [20 93 50 107]);
add_block('simulink/Ports & Subsystems/Out1', [p '/CA_nu_r'], 'Port', '1', 'PortDimensions', '6', 'Position', [520 93 550 107]);

a1 = [p '/AddedMass_Momentum'];
a2 = [p '/Kirchhoff_Cross_Wrench'];
add_block('simulink/Ports & Subsystems/Subsystem', a1, 'Position', [110 85 270 170], 'BackgroundColor', 'gray');
add_block('simulink/Ports & Subsystems/Subsystem', a2, 'Position', [320 55 480 155], 'BackgroundColor', 'gray');
buildL3AddedMassMom(a1);
buildL3KirchhoffWrench(a2);

add_line(p, 'nu_r/1',               'AddedMass_Momentum/1',     'autorouting', 'on');
add_line(p, 'nu_r/1',               'Kirchhoff_Cross_Wrench/1', 'autorouting', 'on');
add_line(p, 'AddedMass_Momentum/1', 'Kirchhoff_Cross_Wrench/2', 'autorouting', 'on'); % p_A1
add_line(p, 'AddedMass_Momentum/2', 'Kirchhoff_Cross_Wrench/3', 'autorouting', 'on'); % p_A2
add_line(p, 'Kirchhoff_Cross_Wrench/1', 'CA_nu_r/1');

slx_addAnnotation(p, ...
    sprintf(['【2级子模块】附加质量科氏与向心力项 (AddedMass_Coriolis_CA) — 2 个 3 级子模块\n' ...
             '  L3-1 AddedMass_Momentum     : [p_{A1}; p_{A2}] = M_{A,sym} · ν_r\n' ...
             '  L3-2 Kirchhoff_Cross_Wrench : C_A·ν_r = [ν_{r2}×p_{A1}; ν_{r1}×p_{A1} + ν_{r2}×p_{A2}]']), ...
    [20 -80], 'white');
end

function buildL3AddedMassMom(p)
slx_clearSubsystem(p);
add_block('simulink/Ports & Subsystems/In1',  [p '/nu_r'], 'Port', '1', 'PortDimensions', '6', 'Position', [20 58 50 72]);
add_block('simulink/Ports & Subsystems/Out1', [p '/p_A1'], 'Port', '1', 'PortDimensions', '3', 'Position', [285 38 315 52]);
add_block('simulink/Ports & Subsystems/Out1', [p '/p_A2'], 'Port', '2', 'PortDimensions', '3', 'Position', [285 78 315 92]);
add_block('simulink/Math Operations/Gain', [p '/Gain_MA'], 'Gain', 'simParams.plant.MA_sym', 'Multiplication', 'Matrix(K*u)', 'Position', [100 45 170 85]);
add_block('simulink/Signal Routing/Demux', [p '/Demux_pA'], 'Outputs', '[3 3]', 'Position', [220 35 225 95]);
add_line(p, 'nu_r/1', 'Gain_MA/1'); add_line(p, 'Gain_MA/1', 'Demux_pA/1');
add_line(p, 'Demux_pA/1', 'p_A1/1', 'autorouting', 'on'); add_line(p, 'Demux_pA/2', 'p_A2/1', 'autorouting', 'on');
slx_addAnnotation(p, sprintf('【3级子模块】附加质量广义动量 (AddedMass_Momentum)\n公式: [p_{A1}; p_{A2}] = M_{A,sym} · ν_r'), [20 -55], 'lightBlue');
end

function buildL3KirchhoffWrench(p)
slx_clearSubsystem(p);
add_block('simulink/Ports & Subsystems/In1',  [p '/nu_r'],    'Port', '1', 'PortDimensions', '6', 'Position', [20 58 50 72]);
add_block('simulink/Ports & Subsystems/In1',  [p '/p_A1'],    'Port', '2', 'PortDimensions', '3', 'Position', [20 128 50 142]);
add_block('simulink/Ports & Subsystems/In1',  [p '/p_A2'],    'Port', '3', 'PortDimensions', '3', 'Position', [20 198 50 212]);
add_block('simulink/Ports & Subsystems/Out1', [p '/CA_nu_r'], 'Port', '1', 'PortDimensions', '6', 'Position', [450 113 480 127]);

add_block('simulink/Signal Routing/Demux', [p '/Demux_nur'], 'Outputs', '[3 3]', 'Position', [90 35 95 95]);
slx_addCross3(p, 'Cross_nu2_p1', [175 25 250 75]);
slx_addCross3(p, 'Cross_nu1_p1', [175 100 250 150]);
slx_addCross3(p, 'Cross_nu2_p2', [175 175 250 225]);
add_block('simulink/Math Operations/Sum', [p '/Sum_Moment'], 'IconShape', 'rectangular', 'Inputs', '++', 'Position', [305 135 335 185]);
add_block('simulink/Signal Routing/Mux',  [p '/Mux_CA'], 'Inputs', '2', 'Position', [390 85 395 155]);

add_line(p, 'nu_r/1',         'Demux_nur/1');
add_line(p, 'Demux_nur/2',    'Cross_nu2_p1/1', 'autorouting', 'on');
add_line(p, 'p_A1/1',         'Cross_nu2_p1/2', 'autorouting', 'on');
add_line(p, 'Demux_nur/1',    'Cross_nu1_p1/1', 'autorouting', 'on');
add_line(p, 'p_A1/1',         'Cross_nu1_p1/2', 'autorouting', 'on');
add_line(p, 'Demux_nur/2',    'Cross_nu2_p2/1', 'autorouting', 'on');
add_line(p, 'p_A2/1',         'Cross_nu2_p2/2', 'autorouting', 'on');
add_line(p, 'Cross_nu1_p1/1', 'Sum_Moment/1',   'autorouting', 'on');
add_line(p, 'Cross_nu2_p2/1', 'Sum_Moment/2',   'autorouting', 'on');
add_line(p, 'Cross_nu2_p1/1', 'Mux_CA/1',       'autorouting', 'on');
add_line(p, 'Sum_Moment/1',   'Mux_CA/2',       'autorouting', 'on');
add_line(p, 'Mux_CA/1',       'CA_nu_r/1');
slx_addAnnotation(p, sprintf('【3级子模块】基尔霍夫附加质量叉乘项 (Kirchhoff_Cross_Wrench, 含 4 级 Cross3)\n公式: C_A·ν_r = [ν_{r2} × p_{A1}; (ν_{r1} × p_{A1}) + (ν_{r2} × p_{A2})]'), [20 -55], 'lightBlue');
end

% ==============================================================================
% LEVEL-2 (3/5): Hydrodynamic_Damping_D -> 2 clean Level-3 sub-modules + Sum
% ==============================================================================
function buildDamping(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/nu_r'],   'Port', '1', 'PortDimensions', '6', 'Position', [20 88 50 102]);
add_block('simulink/Ports & Subsystems/Out1', [p '/D_nu_r'], 'Port', '1', 'PortDimensions', '6', 'Position', [450 88 480 102]);

d1 = [p '/Linear_Damping'];
d2 = [p '/Quadratic_Rotational_Damp'];
add_block('simulink/Ports & Subsystems/Subsystem', d1, 'Position', [115 30 285 95], 'BackgroundColor', 'gray');
add_block('simulink/Ports & Subsystems/Subsystem', d2, 'Position', [115 115 285 180], 'BackgroundColor', 'gray');
buildL3LinDamp(d1);
buildL3QuadDamp(d2);

add_block('simulink/Math Operations/Sum', [p '/Sum_D'], 'IconShape', 'rectangular', 'Inputs', '++', 'Position', [355 70 385 120]);

add_line(p, 'nu_r/1', 'Linear_Damping/1',            'autorouting', 'on');
add_line(p, 'nu_r/1', 'Quadratic_Rotational_Damp/1', 'autorouting', 'on');
add_line(p, 'Linear_Damping/1',            'Sum_D/1', 'autorouting', 'on');
add_line(p, 'Quadratic_Rotational_Damp/1', 'Sum_D/2', 'autorouting', 'on');
add_line(p, 'Sum_D/1', 'D_nu_r/1');

slx_addAnnotation(p, ...
    sprintf(['【2级子模块】水动力阻尼项 (Hydrodynamic_Damping_D) — 2 个 3 级子模块\n' ...
             '  L3-1 Linear_Damping            : D_lin · ν_r\n' ...
             '  L3-2 Quadratic_Rotational_Damp : P_rot · (d_{nl,456} ⊙ ν_{r2} ⊙ |ν_{r2}|)']), ...
    [20 -80], 'white');
end

function buildL3LinDamp(p)
slx_clearSubsystem(p);
add_block('simulink/Ports & Subsystems/In1',  [p '/nu_r'],  'Port', '1', 'PortDimensions', '6', 'Position', [20 43 50 57]);
add_block('simulink/Ports & Subsystems/Out1', [p '/D_lin'], 'Port', '1', 'PortDimensions', '6', 'Position', [250 43 280 57]);
add_block('simulink/Math Operations/Gain', [p '/Gain_Dlin'], 'Gain', 'simParams.plant.D', 'Multiplication', 'Matrix(K*u)', 'Position', [115 30 190 70]);
add_line(p, 'nu_r/1', 'Gain_Dlin/1'); add_line(p, 'Gain_Dlin/1', 'D_lin/1');
slx_addAnnotation(p, sprintf('【3级子模块】线性水动力阻尼 (Linear_Damping)\n公式: D_lin · ν_r'), [20 -55], 'lightBlue');
end

function buildL3QuadDamp(p)
slx_clearSubsystem(p);
add_block('simulink/Ports & Subsystems/In1',  [p '/nu_r'],   'Port', '1', 'PortDimensions', '6', 'Position', [20 53 50 67]);
add_block('simulink/Ports & Subsystems/Out1', [p '/D_quad'], 'Port', '1', 'PortDimensions', '6', 'Position', [450 68 480 82]);

add_block('simulink/Signal Routing/Selector', [p '/Sel_nur2'], 'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', 'IndexOptions', 'Index vector (dialog)', 'Indices', '[4 5 6]', 'Position', [90 45 130 75]);
add_block('simulink/Math Operations/Abs', [p '/Abs_nur2'], 'Position', [170 75 200 105]);
add_block('simulink/Sources/Constant', [p '/d_nl_456'], 'Value', 'simParams.plant.d_nl_456', 'Position', [125 125 220 150]);
add_block('simulink/Math Operations/Product', [p '/Quad_Damp'], 'Inputs', '***', 'Multiplication', 'Element-wise(.*)', 'Position', [265 45 295 105]);
add_block('simulink/Math Operations/Gain', [p '/Pad_6'], 'Gain', 'simParams.plant.P_rot_to_6', 'Multiplication', 'Matrix(K*u)', 'Position', [340 55 405 95]);

add_line(p, 'nu_r/1',      'Sel_nur2/1');
add_line(p, 'Sel_nur2/1',  'Abs_nur2/1',  'autorouting', 'on');
add_line(p, 'Sel_nur2/1',  'Quad_Damp/1', 'autorouting', 'on');
add_line(p, 'Abs_nur2/1',  'Quad_Damp/2', 'autorouting', 'on');
add_line(p, 'd_nl_456/1',  'Quad_Damp/3', 'autorouting', 'on');
add_line(p, 'Quad_Damp/1', 'Pad_6/1');
add_line(p, 'Pad_6/1',     'D_quad/1');
slx_addAnnotation(p, sprintf('【3级子模块】二次旋转阻尼 (Quadratic_Rotational_Damp)\n公式: P_rot · (d_{nl,456} ⊙ ν_{r2} ⊙ |ν_{r2}|)'), [20 -55], 'lightBlue');
end

% ==============================================================================
% LEVEL-2 (4/5): Restoring_Forces_g -> 2 clean Level-3 sub-modules
% ==============================================================================
function buildRestoring(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/att'],   'Port', '1', 'PortDimensions', '3', 'Position', [20 73 50 87]);
add_block('simulink/Ports & Subsystems/Out1', [p '/g_eta'], 'Port', '1', 'PortDimensions', '6', 'Position', [520 73 550 87]);

g1 = [p '/Gravity_Direction_r3'];
g2 = [p '/Buoyancy_Wrench_Calc'];
add_block('simulink/Ports & Subsystems/Subsystem', g1, 'Position', [110 40 275 120], 'BackgroundColor', 'gray');
add_block('simulink/Ports & Subsystems/Subsystem', g2, 'Position', [325 40 480 120], 'BackgroundColor', 'gray');
buildL3GravDir(g1);
buildL3BuoyWrench(g2);

add_line(p, 'att/1',                'Gravity_Direction_r3/1');
add_line(p, 'Gravity_Direction_r3/1','Buoyancy_Wrench_Calc/1');
add_line(p, 'Buoyancy_Wrench_Calc/1','g_eta/1');

slx_addAnnotation(p, ...
    sprintf(['【2级子模块】静水恢复力与力矩 (Restoring_Forces_g) — 2 个 3 级子模块\n' ...
             '  L3-1 Gravity_Direction_r3 : r₃ = R(3,:)^T (含 4 级 Rzyx)\n' ...
             '  L3-2 Buoyancy_Wrench_Calc : g(η) = [-(W-B)·r₃; r₃ × (r_{bG}·W - r_{bB}·B)]']), ...
    [20 -80], 'white');
end

function buildL3GravDir(p)
slx_clearSubsystem(p);
add_block('simulink/Ports & Subsystems/In1',  [p '/att'], 'Port', '1', 'PortDimensions', '3', 'Position', [20 53 50 67]);
add_block('simulink/Ports & Subsystems/Out1', [p '/r3'],  'Port', '1', 'PortDimensions', '3', 'Position', [370 53 400 67]);
slx_addRzyx(p, 'Rzyx_Rest', [95 35 170 85]);
add_block('simulink/Signal Routing/Selector', [p '/Sel_r3'], 'NumberOfDimensions', '2', 'IndexMode', 'One-based', ...
    'IndexOptionArray', {'Index vector (dialog)', 'Select all'}, 'IndexParamArray', {'3', '1'}, 'OutputSizeArray', {'1', '1'}, 'Position', [205 40 255 80]);
add_block('simulink/Math Operations/Reshape', [p '/r3_1D'], 'OutputDimensionality', '1-D array', 'Position', [285 45 325 75]);
add_line(p, 'att/1', 'Rzyx_Rest/1'); add_line(p, 'Rzyx_Rest/1', 'Sel_r3/1');
add_line(p, 'Sel_r3/1', 'r3_1D/1'); add_line(p, 'r3_1D/1', 'r3/1');
slx_addAnnotation(p, sprintf('【3级子模块】重力方向向量提取 (Gravity_Direction_r3, 含 4 级 Rzyx)\n公式: r₃ = R(3,:)^T = [-sinθ; cosθ·sinφ; cosθ·cosφ]'), [20 -55], 'lightBlue');
end

function buildL3BuoyWrench(p)
slx_clearSubsystem(p);
add_block('simulink/Ports & Subsystems/In1',  [p '/r3'],    'Port', '1', 'PortDimensions', '3', 'Position', [20 63 50 77]);
add_block('simulink/Ports & Subsystems/Out1', [p '/g_eta'], 'Port', '1', 'PortDimensions', '6', 'Position', [380 73 410 87]);
add_block('simulink/Math Operations/Gain', [p '/g_force'], 'Gain', '-simParams.plant.W_minus_B', 'Position', [145 25 220 55]);
add_block('simulink/Sources/Constant', [p '/MomentArm'], 'Value', 'simParams.plant.moment_arm_g', 'Position', [45 125 140 150]);
slx_addCross3(p, 'g_moment', [170 85 245 135]);
add_block('simulink/Signal Routing/Mux', [p '/Mux_g'], 'Inputs', '2', 'Position', [305 50 310 110]);
add_line(p, 'r3/1',        'g_force/1',  'autorouting', 'on');
add_line(p, 'r3/1',        'g_moment/1', 'autorouting', 'on');
add_line(p, 'MomentArm/1', 'g_moment/2', 'autorouting', 'on');
add_line(p, 'g_force/1',   'Mux_g/1',    'autorouting', 'on');
add_line(p, 'g_moment/1',  'Mux_g/2',    'autorouting', 'on');
add_line(p, 'Mux_g/1',     'g_eta/1');
slx_addAnnotation(p, sprintf('【3级子模块】重力浮力恢复力合成 (Buoyancy_Wrench_Calc, 含 4 级 Cross3)\n公式: g(η) = [-(W - B)·r₃; r₃ × (r_{bG}·W - r_{bB}·B)]'), [20 -55], 'lightBlue');
end

% ==============================================================================
% LEVEL-2 (5/5): Kinematics_6DOF -> 2 clean Level-3 sub-modules
% ==============================================================================
function buildKinematics(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1',  [p '/nu'],      'Port', '1', 'PortDimensions', '6', 'Position', [20 68 50 82]);
add_block('simulink/Ports & Subsystems/In1',  [p '/att'],     'Port', '2', 'PortDimensions', '3', 'Position', [20 158 50 172]);
add_block('simulink/Ports & Subsystems/Out1', [p '/eta_dot'], 'Port', '1', 'PortDimensions', '6', 'Position', [480 103 510 117]);

add_block('simulink/Signal Routing/Demux', [p '/Demux_nu'], 'Outputs', '[3 3]', 'Position', [90 45 95 105]);

k1 = [p '/Translational_Kinematics'];
k2 = [p '/Attitude_Kinematics'];
add_block('simulink/Ports & Subsystems/Subsystem', k1, 'Position', [165 30 345 100], 'BackgroundColor', 'lightBlue');
add_block('simulink/Ports & Subsystems/Subsystem', k2, 'Position', [165 125 345 195], 'BackgroundColor', 'lightBlue');
buildL3TransKin(k1);
buildL3AttKin(k2);

add_block('simulink/Signal Routing/Mux', [p '/Mux_etadot'], 'Inputs', '2', 'Position', [410 75 415 145]);

add_line(p, 'nu/1',       'Demux_nu/1');
add_line(p, 'Demux_nu/1', 'Translational_Kinematics/1', 'autorouting', 'on');
add_line(p, 'att/1',      'Translational_Kinematics/2', 'autorouting', 'on');
add_line(p, 'Demux_nu/2', 'Attitude_Kinematics/1',      'autorouting', 'on');
add_line(p, 'att/1',      'Attitude_Kinematics/2',      'autorouting', 'on');
add_line(p, 'Translational_Kinematics/1', 'Mux_etadot/1', 'autorouting', 'on');
add_line(p, 'Attitude_Kinematics/1',      'Mux_etadot/2', 'autorouting', 'on');
add_line(p, 'Mux_etadot/1', 'eta_dot/1');

slx_addAnnotation(p, ...
    sprintf(['【2级子模块】六自由度运动学变换 (Kinematics_6DOF) — 2 个 3 级子模块\n' ...
             '  L3-1 Translational_Kinematics : ṗ^n = R_zyx(φ,θ,ψ) · ν₁\n' ...
             '  L3-2 Attitude_Kinematics      : Θ̇   = T_zyx(φ,θ) · ν₂']), ...
    [20 -80], 'white');
end

function buildL3TransKin(p)
slx_clearSubsystem(p);
add_block('simulink/Ports & Subsystems/In1',  [p '/nu1'],   'Port', '1', 'PortDimensions', '3', 'Position', [20 43 50 57]);
add_block('simulink/Ports & Subsystems/In1',  [p '/att'],   'Port', '2', 'PortDimensions', '3', 'Position', [20 103 50 117]);
add_block('simulink/Ports & Subsystems/Out1', [p '/p_dot'], 'Port', '1', 'PortDimensions', '3', 'Position', [320 68 350 82]);
slx_addRzyx(p, 'Rzyx_Kin', [100 85 175 135]);
add_block('simulink/Math Operations/Product', [p '/MatMul_R'], 'Inputs', '**', 'Multiplication', 'Matrix(*)', 'Position', [230 50 270 100]);
add_line(p, 'att/1', 'Rzyx_Kin/1');
add_line(p, 'Rzyx_Kin/1', 'MatMul_R/1', 'autorouting', 'on');
add_line(p, 'nu1/1',      'MatMul_R/2', 'autorouting', 'on');
add_line(p, 'MatMul_R/1', 'p_dot/1');
slx_addAnnotation(p, sprintf('【3级子模块】平动运动学 (Translational_Kinematics, 含 4 级 Rzyx)\n公式: ṗ^n = R_zyx(φ,θ,ψ) · ν₁'), [20 -55], 'lightBlue');
end

function buildL3AttKin(p)
slx_clearSubsystem(p);
add_block('simulink/Ports & Subsystems/In1',  [p '/nu2'],     'Port', '1', 'PortDimensions', '3', 'Position', [20 43 50 57]);
add_block('simulink/Ports & Subsystems/In1',  [p '/att'],     'Port', '2', 'PortDimensions', '3', 'Position', [20 103 50 117]);
add_block('simulink/Ports & Subsystems/Out1', [p '/att_dot'], 'Port', '1', 'PortDimensions', '3', 'Position', [320 68 350 82]);
slx_addTzyx(p, 'Tzyx_Kin', [100 85 175 135]);
add_block('simulink/Math Operations/Product', [p '/MatMul_T'], 'Inputs', '**', 'Multiplication', 'Matrix(*)', 'Position', [230 50 270 100]);
add_line(p, 'att/1', 'Tzyx_Kin/1');
add_line(p, 'Tzyx_Kin/1', 'MatMul_T/1', 'autorouting', 'on');
add_line(p, 'nu2/1',      'MatMul_T/2', 'autorouting', 'on');
add_line(p, 'MatMul_T/1', 'att_dot/1');
slx_addAnnotation(p, sprintf('【3级子模块】姿态角运动学 (Attitude_Kinematics, 含 4 级 Tzyx)\n公式: Θ̇ = T_zyx(φ,θ) · ν₂'), [20 -55], 'lightBlue');
end
