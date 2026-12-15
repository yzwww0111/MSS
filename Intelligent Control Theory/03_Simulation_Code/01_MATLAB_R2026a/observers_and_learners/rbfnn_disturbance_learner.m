function [d_hat, wNorm, rbfState] = rbfnn_disturbance_learner(x, tau_prev, rbfState, params)
% rbfnn_disturbance_learner  Lyapunov-stable Online Projected RBFNN Residual
% Dynamics & Disturbance Learner for 6-DOF BlueROV2.
%
% Observer dynamics:
%   nu_hat_dot = f_nom(x, tau_prev) + W_hat' * Phi(z) + L_v * (nu - nu_hat)
% Projected sigma-modification adaptive weight update:
%   W_hat_dot  = Proj_{Omega_W}( Gamma_W * (Phi(z) * (nu - nu_hat)' - sigma_W * W_hat) )
% Horizon disturbance prediction:
%   d_hat(z)   = W_hat' * Phi(z) + K_r * (nu - nu_hat)

nu = x(1:6);
if isempty(rbfState.nu_hat)
    rbfState.nu_hat = nu;
end

e_nu = nu - rbfState.nu_hat;
rbfState.e_nu = e_nu;

phi_b = evalPhi(x, rbfState);
d_nn = rbfState.W' * phi_b;

% Nominal body acceleration (zero current/wave)
eta = x(7:12);
[~, CRB] = rbody(params.m, params.k44, params.k55, params.k66, nu(4:6), params.r_bG);
CA = m2c(params.MA, nu);
D_nl = params.D;
for idx = 4:6
    D_nl(idx, idx) = params.D(idx, idx) * (1 + params.kappa(idx-3) * abs(nu(idx)));
end
g_eta = gvect(params.W, params.buoyancy, eta(5), eta(4), params.r_bG, params.r_bB);
f_nom = params.Minv * (tau_prev - (CRB + CA + D_nl) * nu - g_eta);

% Update observer velocity state
rbfState.nu_hat = rbfState.nu_hat + params.h * (f_nom + d_nn + rbfState.L_v * e_nu);

% Adaptive weight update with sigma-modification and Frobenius norm projection
W_dot = rbfState.gamma_w * (phi_b * e_nu' - rbfState.sigma_w * rbfState.W);
rbfState.W = rbfState.W + params.h * W_dot;
wNorm = norm(rbfState.W, 'fro');
if wNorm > rbfState.w_max
    rbfState.W = rbfState.W * (rbfState.w_max / wNorm);
    wNorm = rbfState.w_max;
end

d_hat = min(5.0, max(-5.0, rbfState.W' * phi_b + rbfState.K_r * e_nu));
end

function phi_b = evalPhi(x, rbfState)
z = [x(1:6); x(10); x(11); sin(x(12)); cos(x(12))];
diff = rbfState.centers - z';
inv_s = [2.0, 3.0, 3.0, 2.0, 2.0, 1.5, 3.0, 3.0, 1.0, 1.0];
dist2 = sum((diff .* inv_s).^2, 2);
rbf = exp(-dist2 / (2.0 * rbfState.width^2));
phi_b = [1.0; rbf];
end
