function populate_BlueROV2_Model(subPath)
% populate_BlueROV2_Model  Populate a pure-Simulink 6-DOF BlueROV2 dynamics
% and kinematics model matching CRAFT/ROV/models/blueROV2.m exactly:
%
%   nu_r    = nu - nu_c
%   nu_dot  = nu_c_dot + Minv * (tau_ext - CRB(nu2)*nu_r - CA(nu_r)*nu_r
%                                - D(nu_r)*nu_r - g(eta))
%   eta_dot = [R(eta)*nu1; T(eta)*nu2]
%
% Uses compact matrix-vector operations and vectorized 3-D cross products
% (zero 6x6 scalar-wiring spaghetti, zero MATLAB Function wrappers).
%
% Reserved Interfaces:
%   Input  1: tau_ext  (6)  Total external wrench at CG (N, Nm)
%   Input  2: nu_c     (6)  Body current velocity (m/s, rad/s)
%   Input  3: nu_c_dot (6)  Body current derivative (m/s^2, rad/s^2)
%   Output 1: nu       (6)  Body velocities [u v w p q r]'
%   Output 2: eta      (6)  NED pose [N E D phi theta psi]'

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
    'Port', '1', 'PortDimensions', '6', 'Position', [920 113 950 127]);
add_block('simulink/Ports & Subsystems/Out1', [subPath '/eta'], ...
    'Port', '2', 'PortDimensions', '6', 'Position', [920 353 950 367]);

% ------------------------------------------------------------------------------
% CONTINUOUS STATE INTEGRATORS (nu, eta)
% ------------------------------------------------------------------------------
add_block('simulink/Continuous/Integrator', [subPath '/Int_nu'], ...
    'InitialCondition', 'simParams.plant.nu0', ...
    'Position', [775 100 815 140]);
add_block('simulink/Continuous/Integrator', [subPath '/Int_eta'], ...
    'InitialCondition', 'simParams.plant.eta0', ...
    'Position', [775 340 815 380]);

% Relative velocity: nu_r = nu - nu_c
add_block('simulink/Math Operations/Sum', [subPath '/RelVel'], ...
    'IconShape', 'rectangular', 'Inputs', '+-', 'Position', [130 185 160 225]);

% Split nu (6) -> [nu1; nu2] and eta (6) -> [pos; att]
add_block('simulink/Signal Routing/Selector', [subPath '/Sel_nu2'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '[4 5 6]', ...
    'Position', [130 250 165 280]);
add_block('simulink/Signal Routing/Selector', [subPath '/Sel_att'], ...
    'NumberOfDimensions', '1', 'IndexMode', 'One-based', 'InputPortWidth', '6', ...
    'IndexOptions', 'Index vector (dialog)', 'Indices', '[4 5 6]', ...
    'Position', [130 430 165 460]);

% ------------------------------------------------------------------------------
% FORCE & KINEMATICS SUB-BLOCKS (Compact Matrix Form)
% ------------------------------------------------------------------------------
% 1. Rigid-Body Coriolis: CRB(nu2) * nu_r
crbPath = [subPath '/CRB_Term'];
add_block('simulink/Ports & Subsystems/Subsystem', crbPath, ...
    'Position', [260 130 420 190], 'BackgroundColor', 'gray');
buildCRB(crbPath);

% 2. Added-Mass Coriolis: CA(nu_r) * nu_r
caPath = [subPath '/CA_Term'];
add_block('simulink/Ports & Subsystems/Subsystem', caPath, ...
    'Position', [260 210 420 270], 'BackgroundColor', 'gray');
buildCA(caPath);

% 3. Linear + Quadratic Rotational Damping: D(nu_r) * nu_r
dampPath = [subPath '/Damping_Term'];
add_block('simulink/Ports & Subsystems/Subsystem', dampPath, ...
    'Position', [260 290 420 350], 'BackgroundColor', 'gray');
buildDamping(dampPath);

% 4. Kinematics (Rzyx, Tzyx) + Hydrostatic Restoring Vector g(eta)
kinPath = [subPath '/Kinematics_And_Restoring'];
add_block('simulink/Ports & Subsystems/Subsystem', kinPath, ...
    'Position', [260 390 450 485], 'BackgroundColor', 'lightBlue');
buildKinematicsAndRestoring(kinPath);

% ------------------------------------------------------------------------------
% EQUATION OF MOTION SUMMATION
%   nu_dot = nu_c_dot + Minv * (tau_ext - CRB*nu_r - CA*nu_r - D*nu_r - g)
% ------------------------------------------------------------------------------
add_block('simulink/Math Operations/Sum', [subPath '/Net_Wrench'], ...
    'IconShape', 'rectangular', 'Inputs', '+----', 'Position', [520 75 555 235]);
add_block('simulink/Math Operations/Gain', [subPath '/Gain_Minv'], ...
    'Gain', 'simParams.plant.Minv', 'Multiplication', 'Matrix(K*u)', ...
    'Position', [600 135 660 175]);
add_block('simulink/Math Operations/Sum', [subPath '/Sum_nudot'], ...
    'IconShape', 'rectangular', 'Inputs', '++', 'Position', [700 95 730 145]);

% ------------------------------------------------------------------------------
% WIRING
% ------------------------------------------------------------------------------
add_line(subPath, 'Int_nu/1',  'nu/1');
add_line(subPath, 'Int_eta/1', 'eta/1');

add_line(subPath, 'Int_nu/1',  'RelVel/1',  'autorouting', 'on');
add_line(subPath, 'nu_c/1',    'RelVel/2',  'autorouting', 'on');
add_line(subPath, 'Int_nu/1',  'Sel_nu2/1', 'autorouting', 'on');
add_line(subPath, 'Int_eta/1', 'Sel_att/1', 'autorouting', 'on');

% Force terms
add_line(subPath, 'RelVel/1',  'CRB_Term/1',     'autorouting', 'on');
add_line(subPath, 'Sel_nu2/1', 'CRB_Term/2',     'autorouting', 'on');
add_line(subPath, 'RelVel/1',  'CA_Term/1',      'autorouting', 'on');
add_line(subPath, 'RelVel/1',  'Damping_Term/1', 'autorouting', 'on');

% Kinematics & Restoring
add_line(subPath, 'Int_nu/1',  'Kinematics_And_Restoring/1', 'autorouting', 'on');
add_line(subPath, 'Sel_att/1', 'Kinematics_And_Restoring/2', 'autorouting', 'on');

% Dynamics equation
add_line(subPath, 'tau_ext/1',                  'Net_Wrench/1', 'autorouting', 'on');
add_line(subPath, 'CRB_Term/1',                 'Net_Wrench/2', 'autorouting', 'on');
add_line(subPath, 'CA_Term/1',                  'Net_Wrench/3', 'autorouting', 'on');
add_line(subPath, 'Damping_Term/1',             'Net_Wrench/4', 'autorouting', 'on');
add_line(subPath, 'Kinematics_And_Restoring/2', 'Net_Wrench/5', 'autorouting', 'on'); % g(eta)

add_line(subPath, 'Net_Wrench/1', 'Gain_Minv/1');
add_line(subPath, 'nu_c_dot/1',   'Sum_nudot/1', 'autorouting', 'on');
add_line(subPath, 'Gain_Minv/1',  'Sum_nudot/2', 'autorouting', 'on');
add_line(subPath, 'Sum_nudot/1',  'Int_nu/1');

% Kinematics integrator
add_line(subPath, 'Kinematics_And_Restoring/1', 'Int_eta/1', 'autorouting', 'on'); % eta_dot

end

% ==============================================================================
% SUB-BUILDER 1: CRB_Term (Matches LIBRARY/modeling/rbody.m)
%   v_G      = H_rG * nu_r = [v_G1; v_G2]
%   CRB_CG*v = [ m*(nu2 x v_G1) ; v_G2 x (I_G * nu2) ]
%   out      = H_rG' * (CRB_CG * v_G)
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

% Wiring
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
end

% ==============================================================================
% SUB-BUILDER 2: CA_Term (Matches LIBRARY/modeling/m2c.m)
%   p_A = MA_sym * nu_r = [p_A1; p_A2]
%   CA * nu_r = [ nu_r2 x p_A1 ; (nu_r1 x p_A1) + (nu_r2 x p_A2) ]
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

% Wiring
add_line(p, 'nu_r/1',        'Demux_nur/1',    'autorouting', 'on');
add_line(p, 'nu_r/1',        'Gain_MA/1',      'autorouting', 'on');
add_line(p, 'Gain_MA/1',     'Demux_pA/1');

add_line(p, 'Demux_nur/2',   'Cross_nu2_p1/1', 'autorouting', 'on');
add_line(p, 'Demux_pA/1',    'Cross_nu2_p1/2', 'autorouting', 'on');

add_line(p, 'Demux_nur/1',   'Cross_nu1_p1/1', 'autorouting', 'on');
add_line(p, 'Demux_pA/1',    'Cross_nu1_p1/2', 'autorouting', 'on');

add_line(p, 'Demux_nur/2',   'Cross_nu2_p2/1', 'autorouting', 'on');
add_line(p, 'Demux_pA/2',    'Cross_nu2_p2/2', 'autorouting', 'on');

add_line(p, 'Cross_nu1_p1/1','Sum_Moment/1',   'autorouting', 'on');
add_line(p, 'Cross_nu2_p2/1','Sum_Moment/2',   'autorouting', 'on');

add_line(p, 'Cross_nu2_p1/1','Mux_CA/1',       'autorouting', 'on');
add_line(p, 'Sum_Moment/1',  'Mux_CA/2',       'autorouting', 'on');
add_line(p, 'Mux_CA/1',      'CA_nu_r/1');
end

% ==============================================================================
% SUB-BUILDER 3: Damping_Term (Matches blueROV2.m lines 97-101)
%   D_nu_r = D_lin * nu_r + [0; 0; 0; d_nl_456 .* nu_r2 .* abs(nu_r2)]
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

% Wiring
add_line(p, 'nu_r/1',       'Gain_Dlin/1', 'autorouting', 'on');
add_line(p, 'nu_r/1',       'Sel_nur2/1',  'autorouting', 'on');
add_line(p, 'Sel_nur2/1',   'Abs_nur2/1',  'autorouting', 'on');
add_line(p, 'Sel_nur2/1',   'Quad_Damp/1', 'autorouting', 'on');
add_line(p, 'Abs_nur2/1',   'Quad_Damp/2', 'autorouting', 'on');
add_line(p, 'd_nl_456/1',   'Quad_Damp/3', 'autorouting', 'on');
add_line(p, 'Quad_Damp/1',  'Pad_6/1');
add_line(p, 'Gain_Dlin/1',  'Sum_D/1',     'autorouting', 'on');
add_line(p, 'Pad_6/1',      'Sum_D/2',     'autorouting', 'on');
add_line(p, 'Sum_D/1',      'D_nu_r/1');
end

% ==============================================================================
% SUB-BUILDER 4: Kinematics_And_Restoring (eulerang.m + gvect.m)
%   p_dot    = R(att) * nu1
%   att_dot  = T(att) * nu2
%   g(1:3)   = -(W - B) * r3
%   g(4:6)   = r3 x (r_bG*W - r_bB*B)
% ==============================================================================
function buildKinematicsAndRestoring(p)
slx_clearSubsystem(p);

add_block('simulink/Ports & Subsystems/In1', [p '/nu'], ...
    'Port', '1', 'PortDimensions', '6', 'Position', [20 73 50 87]);
add_block('simulink/Ports & Subsystems/In1', [p '/att'], ...
    'Port', '2', 'PortDimensions', '3', 'Position', [20 213 50 227]);
add_block('simulink/Ports & Subsystems/Out1', [p '/eta_dot'], ...
    'Port', '1', 'PortDimensions', '6', 'Position', [660 93 690 107]);
add_block('simulink/Ports & Subsystems/Out1', [p '/g_eta'], ...
    'Port', '2', 'PortDimensions', '6', 'Position', [660 283 690 297]);

add_block('simulink/Signal Routing/Demux', [p '/Demux_nu'], ...
    'Outputs', '[3 3]', 'Position', [95 50 100 110]);

slx_addRzyx(p, 'Rzyx_Plant', [150 140 225 190]);
slx_addTzyx(p, 'Tzyx_Plant', [150 215 225 265]);

% eta_dot = [R*nu1; T*nu2]
add_block('simulink/Math Operations/Product', [p '/p_dot'], ...
    'Inputs', '**', 'Multiplication', 'Matrix(*)', 'Position', [305 55 345 100]);
add_block('simulink/Math Operations/Product', [p '/att_dot'], ...
    'Inputs', '**', 'Multiplication', 'Matrix(*)', 'Position', [305 125 345 170]);
add_block('simulink/Signal Routing/Mux', [p '/Mux_etadot'], ...
    'Inputs', '2', 'Position', [575 70 580 130]);

% Restoring forces g(eta) directly from 3rd row r3 of R
add_block('simulink/Signal Routing/Selector', [p '/Sel_r3'], ...
    'NumberOfDimensions', '2', 'IndexMode', 'One-based', ...
    'IndexOptionArray', {'Index vector (dialog)', 'Select all'}, ...
    'IndexParamArray', {'3', '1'}, 'OutputSizeArray', {'1', '1'}, ...
    'Position', [275 270 325 310]);
add_block('simulink/Math Operations/Reshape', [p '/r3_1D'], ...
    'OutputDimensionality', '1-D array', 'Position', [350 275 390 305]);
add_block('simulink/Math Operations/Gain', [p '/g_force'], ...
    'Gain', '-simParams.plant.W_minus_B', 'Position', [435 235 505 265]);
add_block('simulink/Sources/Constant', [p '/MomentArm'], ...
    'Value', 'simParams.plant.moment_arm_g', 'Position', [345 335 435 360]);
slx_addCross3(p, 'g_moment', [455 295 525 345]);
add_block('simulink/Signal Routing/Mux', [p '/Mux_g'], ...
    'Inputs', '2', 'Position', [575 260 580 320]);

% Wiring
add_line(p, 'nu/1',         'Demux_nu/1');
add_line(p, 'att/1',        'Rzyx_Plant/1', 'autorouting', 'on');
add_line(p, 'att/1',        'Tzyx_Plant/1', 'autorouting', 'on');

add_line(p, 'Rzyx_Plant/1', 'p_dot/1',      'autorouting', 'on');
add_line(p, 'Demux_nu/1',   'p_dot/2',      'autorouting', 'on');
add_line(p, 'Tzyx_Plant/1', 'att_dot/1',    'autorouting', 'on');
add_line(p, 'Demux_nu/2',   'att_dot/2',    'autorouting', 'on');
add_line(p, 'p_dot/1',      'Mux_etadot/1', 'autorouting', 'on');
add_line(p, 'att_dot/1',    'Mux_etadot/2', 'autorouting', 'on');
add_line(p, 'Mux_etadot/1', 'eta_dot/1');

add_line(p, 'Rzyx_Plant/1', 'Sel_r3/1',     'autorouting', 'on');
add_line(p, 'Sel_r3/1',     'r3_1D/1');
add_line(p, 'r3_1D/1',      'g_force/1',    'autorouting', 'on');
add_line(p, 'r3_1D/1',      'g_moment/1',   'autorouting', 'on');
add_line(p, 'MomentArm/1',  'g_moment/2',   'autorouting', 'on');
add_line(p, 'g_force/1',    'Mux_g/1',      'autorouting', 'on');
add_line(p, 'g_moment/1',   'Mux_g/2',      'autorouting', 'on');
add_line(p, 'Mux_g/1',      'g_eta/1');
end
