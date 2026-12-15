function [d_hat, esoState] = eso_disturbance_observer(x, tau_prev, esoState, params)
% eso_disturbance_observer  2nd-order Linear Extended State Observer (ESO)
% estimating 6-DOF lumped acceleration disturbance for BlueROV2.

nu = x(1:6);
if isempty(esoState.nu_hat)
    esoState.nu_hat = nu;
end

e_nu = nu - esoState.nu_hat;
eta = x(7:12);
[~, CRB] = rbody(params.m, params.k44, params.k55, params.k66, nu(4:6), params.r_bG);
CA = m2c(params.MA, nu);
D_nl = params.D;
for idx = 4:6
    D_nl(idx, idx) = params.D(idx, idx) * (1 + params.kappa(idx-3) * abs(nu(idx)));
end
g_eta = gvect(params.W, params.buoyancy, eta(5), eta(4), params.r_bG, params.r_bB);
f_nom = params.Minv * (tau_prev - (CRB + CA + D_nl) * nu - g_eta);

esoState.nu_hat = esoState.nu_hat + params.h * (f_nom + esoState.d_hat + esoState.beta1 * e_nu);
esoState.d_hat  = min(4.0, max(-4.0, esoState.d_hat + params.h * (esoState.beta2 * e_nu)));
d_hat = esoState.d_hat;
end
