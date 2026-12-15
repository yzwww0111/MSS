function [f_opt, nmpcState, solveMs] = rti_nmpc_step(x, xi_ref_seq, d_func, nmpcState, params)
% rti_nmpc_step  Real-Time Iteration (RTI-SQP) Constrained NMPC for 6-DOF BlueROV2.
%
% Directly optimizes 6 Blue Robotics T200 thruster forces f_T in [f_min, f_max]^6
% over prediction horizon Np with move blocking (Nc control moves), discrete-time
% LQR terminal cost P_f, and online disturbance/residual model d_func(x_pred).
%
% Inputs:
%   x          - 12x1 current BlueROV2 state [nu(6); eta(6)]
%   xi_ref_seq - Np x 9 desired reference sequence [u, v, w, p, q, r, z, phi, psi]
%   d_func     - function handle @(x_pred) returning 6x1 acceleration disturbance
%   nmpcState  - struct holding warm-start U_prev (Nc x 6) and f_prev (6x1)
%   params     - struct from init_lbnmpc_params
%
% Outputs:
%   f_opt      - 6x1 optimal first-step thruster force command (N)
%   nmpcState  - updated warm-start struct
%   solveMs    - per-step computation time (ms)

tStart = tic;

Np = params.Np;
Nc = params.Nc;
h  = params.h;
moveIdx = params.moveIdx;

nu = x(1:6);
theta_fixed = x(11);
xi0 = [nu; x(9); x(10); x(12)];

% Shift warm-start control sequence
U_bar = [nmpcState.U_prev(2:end, :); nmpcState.U_prev(end, :)];

% Forward nonlinear rollout along U_bar
xi_bar = zeros(Np + 1, 9);
xi_bar(1, :) = xi0';
[A0, B0] = linearizeNominal9(x, params);

for j = 1:Np
    uj = U_bar(moveIdx(j), :)';
    xj = [xi_bar(j, 1:6)'; 0; 0; xi_bar(j, 7); xi_bar(j, 8); theta_fixed; xi_bar(j, 9)];
    dj = d_func(xj);
    xi_bar(j + 1, :) = stepModel9(xi_bar(j, :)', theta_fixed, uj, dj, params)';
end

% Condensed sensitivity matrix S: delta_Xi = S * delta_U  (9*Np x 6*Nc)
n_u = 6 * Nc;
S = zeros(9 * Np, n_u);
for j = 1:Np
    rows = (9*(j-1)+1) : (9*j);
    if j > 1
        prevRows = (9*(j-2)+1) : (9*(j-1));
        S(rows, :) = A0 * S(prevRows, :);
    end
    m = moveIdx(j);
    cols = (6*(m-1)+1) : (6*m);
    S(rows, cols) = S(rows, cols) + B0;
end

% Tracking residuals e_bar with heading angle wrapping
e_bar = zeros(9 * Np, 1);
qDiag = diag(params.Q);
q_stage = repmat(qDiag, Np - 1, 1);
for j = 1:Np
    ej = xi_bar(j + 1, :)' - xi_ref_seq(j, :)';
    ej(9) = ssa(ej(9));
    rows = (9*(j-1)+1) : (9*j);
    e_bar(rows) = ej;
end

% Assemble condensed Gauss-Newton Hessian H and gradient g
S_stage = S(1 : 9*(Np-1), :);
e_stage = e_bar(1 : 9*(Np-1));
H = (S_stage' .* q_stage') * S_stage;
g = (S_stage' .* q_stage') * e_stage;

% Terminal LQR cost P_f
S_term = S(9*(Np-1)+1 : end, :);
e_term = e_bar(9*(Np-1)+1 : end);
H = H + S_term' * params.P_f * S_term;
g = g + S_term' * params.P_f * e_term;

% Control effort & move-rate regularization
u_bar_flat = reshape(U_bar', [], 1);
for m = 1:Nc
    w_mult = sum(moveIdx == m);
    sl = (6*(m-1)+1) : (6*m);
    H(sl, sl) = H(sl, sl) + w_mult * params.R + params.R_du;
    u_prev_m = nmpcState.f_prev;
    if m > 1
        u_prev_m = U_bar(m - 1, :)';
    end
    g(sl) = g(sl) + w_mult * (params.R * U_bar(m, :)') + params.R_du * (U_bar(m, :)' - u_prev_m);
    if m > 1
        sl_p = (6*(m-2)+1) : (6*(m-1));
        H(sl_p, sl_p) = H(sl_p, sl_p) + params.R_du;
        H(sl, sl_p)   = H(sl, sl_p)   - params.R_du;
        H(sl_p, sl)   = H(sl_p, sl)   - params.R_du;
        g(sl_p)       = g(sl_p)       - params.R_du * (U_bar(m, :)' - u_prev_m);
    end
end

% Box bounds on delta_U
lb = repmat(params.f_min, Nc, 1) - u_bar_flat;
ub = repmat(params.f_max, Nc, 1) - u_bar_flat;

% Fast FISTA accelerated projected gradient on strictly convex box QP
H = 0.5 * (H + H') + 1e-6 * eye(n_u);
L = max(sum(abs(H), 2));
stepSize = 1.0 / L;
y = zeros(n_u, 1);
dU = zeros(n_u, 1);
t_fista = 1.0;
for iter = 1:30
    grad = H * y + g;
    dU_next = min(ub, max(lb, y - stepSize * grad));
    t_next = 0.5 * (1.0 + sqrt(1.0 + 4.0 * t_fista^2));
    y = dU_next + ((t_fista - 1.0) / t_next) * (dU_next - dU);
    dU = dU_next;
    t_fista = t_next;
end

U_opt = reshape(u_bar_flat + dU, 6, Nc)';
nmpcState.U_prev = U_opt;
nmpcState.f_prev = U_opt(1, :)';
f_opt = U_opt(1, :)';
solveMs = toc(tStart) * 1000.0;
end

% ------------------------------------------------------------------------------
function xi_next = stepModel9(xi, theta_fixed, f_T, d_hat, params)
nu = xi(1:6);
z_pos = xi(7); phi = xi(8); psi = xi(9);
x_full = [nu; 0; 0; z_pos; phi; theta_fixed; psi];
tau = params.B * f_T;
nudot = nominalNudot(x_full, tau, params) + d_hat;
R = Rzyx(phi, theta_fixed, psi);
T_att = Tzyx(phi, theta_fixed);
att_dot = T_att * nu(4:6);
xi_next = xi;
xi_next(1:6) = nu + params.h * nudot;
xi_next(7)   = z_pos + params.h * (R(3, :) * nu(1:3));
xi_next(8)   = phi + params.h * att_dot(1);
xi_next(9)   = ssa(psi + params.h * att_dot(3));
end

function [A_d, B_d] = linearizeNominal9(x, params)
nu = x(1:6);
phi = x(10); theta = x(11); psi = x(12);
R = Rzyx(phi, theta, psi);
D_eff = params.D;
for idx = 4:6
    D_eff(idx, idx) = params.D(idx, idx) * (1 + 2 * params.kappa(idx-3) * abs(nu(idx)));
end
A_c = zeros(9, 9);
A_c(1:6, 1:6) = -params.Minv * D_eff;
A_c(1:6, 8)   = -params.Minv * [0; 0; 0; params.G(4,4); 0; 0];
A_c(7, 1:3)   = R(3, :);
A_c(8, 4)     = 1.0;
A_c(9, 6)     = cos(phi) / max(cos(theta), 0.2);

B_c = zeros(9, 6);
B_c(1:6, :) = params.Minv * params.B;

A_d = eye(9) + params.h * A_c;
B_d = params.h * B_c;
end

function nudot = nominalNudot(x, tau, params)
nu = x(1:6);
eta = x(7:12);
[~, CRB] = rbody(params.m, params.k44, params.k55, params.k66, nu(4:6), params.r_bG);
CA = m2c(params.MA, nu);
D_nl = params.D;
for idx = 4:6
    D_nl(idx, idx) = params.D(idx, idx) * (1 + params.kappa(idx-3) * abs(nu(idx)));
end
g_eta = gvect(params.W, params.buoyancy, eta(5), eta(4), params.r_bG, params.r_bB);
nudot = params.Minv * (tau - (CRB + CA + D_nl) * nu - g_eta);
end
