function sfun_BlueROV2_3DAnim(block)
% sfun_BlueROV2_3DAnim  Level-2 MATLAB S-Function for real-time 3-D animation
% of BlueROV2 vs. its 3-D waypoint + depth reference trajectory (East-North-Depth).
%
% Inputs:
%   Port 1: eta   (6)  [North, East, Depth, phi, theta, psi]'
%   Port 2: z_d   (1)  Desired depth setpoint (m)
%   Port 3: psi_d (1)  Desired heading setpoint (rad)
%   Port 4: y_e   (1)  Cross-track error (m)
%
% Dialog Parameters:
%   Param 1: simParams (workspace struct from init_SIMblueROV2)
%
% Visualization sink only — has zero effect on simulation physics or control.

setup(block);
end

% ==============================================================================
% SETUP
% ==============================================================================
function setup(block)
block.NumDialogPrms = 1;
block.NumInputPorts  = 4;
block.NumOutputPorts = 0;

block.SetPreCompInpPortInfoToDynamic;
dims = [6, 1, 1, 1];
for i = 1:4
    block.InputPort(i).Dimensions        = dims(i);
    block.InputPort(i).DatatypeID        = 0; % double
    block.InputPort(i).Complexity        = 'Real';
    block.InputPort(i).DirectFeedthrough = false;
    block.InputPort(i).SamplingMode      = 'Sample';
end

sp = block.DialogPrm(1).Data;
Ts = 0.20;
if isstruct(sp) && isfield(sp, 'anim') && isfield(sp.anim, 'Ts')
    Ts = sp.anim.Ts;
end
block.SampleTimes = [Ts 0];
block.SimStateCompliance = 'DefaultSimState';

block.RegBlockMethod('Start',     @Start);
block.RegBlockMethod('Outputs',   @Outputs);
block.RegBlockMethod('Update',    @Update);
block.RegBlockMethod('Terminate', @Terminate);
end

function Outputs(~)
% Visualization sink only; all rendering happens in Update().
end

% ==============================================================================
% START: Build 3-D Underwater Arena, Reference Path & BlueROV2 Mesh
% ==============================================================================
function Start(block)
sp = block.DialogPrm(1).Data;
if ~isstruct(sp) || ~isfield(sp, 'anim') || ~sp.anim.enable
    set_param(block.BlockHandle, 'UserData', []);
    return;
end

figTag = 'BlueROV2_3D_RealTime_Anim';
fig = findall(0, 'Type', 'figure', 'Tag', figTag);
if isempty(fig)
    fig = figure('Name', 'BlueROV2 三维实时航行动画 (East-North-Depth)', ...
        'NumberTitle', 'off', 'Tag', figTag, ...
        'Color', [0.96 0.98 1.0], 'Position', [100 80 1050 700]);
else
    fig = fig(1);
    figure(fig);
    clf(fig);
end

ax = axes('Parent', fig);
hold(ax, 'on');
grid(ax, 'on');
box(ax, 'on');

% Coordinates: X = East (m), Y = North (m), Z = Depth (m, positive DOWN)
set(ax, 'ZDir', 'reverse');
xlabel(ax, '东向 East (m)', 'FontWeight', 'bold');
ylabel(ax, '北向 North (m)', 'FontWeight', 'bold');
zlabel(ax, '深度 Depth (m, 向下为正)', 'FontWeight', 'bold');
view(ax, -38, 26);

wptN = sp.guid.wpt.pos.x(:);
wptE = sp.guid.wpt.pos.y(:);

% Water surface plane (Depth = 0)
eMin = min(wptE) - 4; eMax = max(wptE) + 4;
nMin = min(wptN) - 4; nMax = max(wptN) + 4;
zMax = max(sp.guid.depthCommand) + 1.5;
patch(ax, [eMin eMax eMax eMin], [nMin nMin nMax nMax], [0 0 0 0], ...
    [0.55 0.82 0.98], 'FaceAlpha', 0.16, 'EdgeColor', [0.3 0.6 0.9], ...
    'DisplayName', '水面 (Depth = 0 m)');

% Horizontal waypoint path projected at reference shallow/deep levels & 3-D guides
plot3(ax, wptE, wptN, zeros(size(wptE)), 'k:', 'LineWidth', 1.0, ...
    'DisplayName', '航路点水面投影');
for k = 1:numel(wptE)
    plot3(ax, [wptE(k) wptE(k)], [wptN(k) wptN(k)], [0 zMax], ...
        ':', 'Color', [0.6 0.6 0.6], 'LineWidth', 0.8, 'HandleVisibility', 'off');
    text(ax, wptE(k), wptN(k), 0.1, sprintf(' W%d', k), ...
        'FontWeight', 'bold', 'Color', [0.2 0.2 0.2]);
end

% Dynamic trails:
%   1) Reference 3-D trace: (E_actual, N_actual, z_d) — shows exact desired depth along path
%   2) Actual 3-D ROV path: (E, N, D)
hRefTrail = animatedline(ax, 'Color', [0.1 0.55 0.95], 'LineStyle', '--', ...
    'LineWidth', 1.6, 'DisplayName', '期望深度轨迹 (N, E, z_d)');
hActTrail = animatedline(ax, 'Color', [0.88 0.18 0.15], 'LineStyle', '-', ...
    'LineWidth', 2.2, 'DisplayName', 'ROV 实际三维轨迹');

% Vertical depth-error drop line between actual ROV and (N, E, z_d)
hErrLine = plot3(ax, [0 0], [0 0], [0 0], 'm-', 'LineWidth', 1.5, ...
    'DisplayName', '实时深度误差 (z vs z_d)');
hTargetDot = plot3(ax, 0, 0, 0, 'bo', 'MarkerFaceColor', [0.1 0.55 0.95], ...
    'MarkerSize', 6, 'HandleVisibility', 'off');

% Build local 3-D BlueROV2 rigid-body box geometry in BODY [F, S, D] axes
s = sp.anim.vehicleScale;
L = 0.457 * s;   % Surge length (forward)
W = 0.338 * s;   % Sway width (starboard)
H = 0.254 * s;   % Heave height (down)

% Main chassis box (lower dark frame + upper yellow buoyancy foam)
[V_bot, F_box] = makeBoxMesh([-L/2 L/2], [-W/2 W/2], [0 H/2]);
[V_top, ~]     = makeBoxMesh([-L/2 L/2], [-W/2 W/2], [-H/2 0]);

hBodyBot = patch(ax, 'Vertices', V_bot, 'Faces', F_box, ...
    'FaceColor', [0.15 0.25 0.45], 'EdgeColor', [0.05 0.1 0.2], ...
    'FaceAlpha', 0.90, 'DisplayName', 'BlueROV2 机身');
hBodyTop = patch(ax, 'Vertices', V_top, 'Faces', F_box, ...
    'FaceColor', [0.98 0.78 0.10], 'EdgeColor', [0.55 0.42 0.0], ...
    'FaceAlpha', 0.95, 'HandleVisibility', 'off');

% Body-fixed coordinate axes (X_b = Red Forward, Y_b = Green Starboard, Z_b = Blue Down)
axisLen = 0.9 * L;
hAxisX = plot3(ax, [0 0], [0 0], [0 0], 'r-', 'LineWidth', 2.4, 'DisplayName', '艇体前向 X_b');
hAxisY = plot3(ax, [0 0], [0 0], [0 0], 'g-', 'LineWidth', 2.0, 'HandleVisibility', 'off');
hAxisZ = plot3(ax, [0 0], [0 0], [0 0], 'b-', 'LineWidth', 2.0, 'HandleVisibility', 'off');

xlim(ax, [eMin eMax]);
ylim(ax, [nMin nMax]);
zlim(ax, [-0.3 zMax]);
daspect(ax, [1 1 0.45]); % Slight vertical stretch so 6m depth is crystal clear
legend(ax, 'Location', 'northeastoutside');
hTitle = title(ax, 'BlueROV2 三维实时仿真 — t = 0.0 s', 'FontSize', 12);

ud.fig        = fig;
ud.ax         = ax;
ud.hRefTrail  = hRefTrail;
ud.hActTrail  = hActTrail;
ud.hErrLine   = hErrLine;
ud.hTargetDot = hTargetDot;
ud.hBodyBot   = hBodyBot;
ud.hBodyTop   = hBodyTop;
ud.hAxisX     = hAxisX;
ud.hAxisY     = hAxisY;
ud.hAxisZ     = hAxisZ;
ud.hTitle     = hTitle;
ud.V_bot      = V_bot;
ud.V_top      = V_top;
ud.axisLen    = axisLen;
ud.pauseSec   = sp.anim.pauseSec;

set_param(block.BlockHandle, 'UserData', ud);
end

% ==============================================================================
% UPDATE: Transform 3-D ROV Mesh & Append Trail Each Frame
% ==============================================================================
function Update(block)
ud = get_param(block.BlockHandle, 'UserData');
if isempty(ud) || ~isvalid(ud.fig)
    return;
end

eta   = block.InputPort(1).Data;
z_d   = block.InputPort(2).Data;
psi_d = block.InputPort(3).Data;
y_e   = block.InputPort(4).Data;
t     = block.CurrentTime;

N = eta(1); E = eta(2); D = eta(3);
phi = eta(4); theta = eta(5); psi = eta(6);

% BODY [F, S, D] -> NED [N, E, D]
R = Rzyx(phi, theta, psi);

% Plot axes are [X=East, Y=North, Z=Depth] -> swap rows 1 & 2 of NED
P_swap = [0 1 0; 1 0 0; 0 0 1];
R_plot = P_swap * R;
pos_plot = [E; N; D];

% Update 3-D BlueROV2 body patches
V_bot_w = (R_plot * ud.V_bot' + pos_plot)';
V_top_w = (R_plot * ud.V_top' + pos_plot)';
set(ud.hBodyBot, 'Vertices', V_bot_w);
set(ud.hBodyTop, 'Vertices', V_top_w);

% Update body-fixed RGB triad
xb = pos_plot + R_plot * [ud.axisLen; 0; 0];
yb = pos_plot + R_plot * [0; ud.axisLen * 0.7; 0];
zb = pos_plot + R_plot * [0; 0; ud.axisLen * 0.6];
set(ud.hAxisX, 'XData', [E xb(1)], 'YData', [N xb(2)], 'ZData', [D xb(3)]);
set(ud.hAxisY, 'XData', [E yb(1)], 'YData', [N yb(2)], 'ZData', [D yb(3)]);
set(ud.hAxisZ, 'XData', [E zb(1)], 'YData', [N zb(2)], 'ZData', [D zb(3)]);

% Append actual and desired-depth 3-D trails
addpoints(ud.hActTrail, E, N, D);
addpoints(ud.hRefTrail, E, N, z_d);

% Update vertical depth error connector
set(ud.hErrLine,   'XData', [E E], 'YData', [N N], 'ZData', [D z_d]);
set(ud.hTargetDot, 'XData', E,     'YData', N,     'ZData', z_d);

% Update HUD title
set(ud.hTitle, 'String', sprintf( ...
    'BlueROV2 三维实时仿真  |  t = %.1f s  |  深度 z = %.2f m (目标 %.2f m)  |  航向 ψ = %.1f° (目标 %.1f°)  |  横向误差 y_e = %.2f m', ...
    t, D, z_d, rad2deg(psi), rad2deg(psi_d), y_e));

drawnow limitrate;
if ud.pauseSec > 0
    pause(ud.pauseSec);
end
end

% ==============================================================================
% TERMINATE: Final Frame Flush
% ==============================================================================
function Terminate(block)
ud = get_param(block.BlockHandle, 'UserData');
if ~isempty(ud) && isvalid(ud.fig)
    drawnow;
end
end

% ==============================================================================
% HELPER: 8-vertex, 6-face rectangular box mesh
% ==============================================================================
function [V, F] = makeBoxMesh(xr, yr, zr)
V = [ ...
    xr(1) yr(1) zr(1);
    xr(2) yr(1) zr(1);
    xr(2) yr(2) zr(1);
    xr(1) yr(2) zr(1);
    xr(1) yr(1) zr(2);
    xr(2) yr(1) zr(2);
    xr(2) yr(2) zr(2);
    xr(1) yr(2) zr(2)];
F = [ ...
    1 2 3 4;
    5 6 7 8;
    1 2 6 5;
    2 3 7 6;
    3 4 8 7;
    4 1 5 8];
end
