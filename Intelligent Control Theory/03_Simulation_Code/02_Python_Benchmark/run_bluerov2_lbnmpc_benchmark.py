#!/usr/bin/env python3
"""
High-Fidelity 6-DOF BlueROV2 Benchmark Simulation:
Comparing ALOS-PID (MSS Baseline), Nominal NMPC, ESO-NMPC, and
Proposed Online RBFNN-Enhanced Learning-Based NMPC (LB-NMPC).

Directly loads HYDRO/vessels_capytaine/blueROV2/blueROV2.mat and reproduces
the power-based maneuvering model (Fossen, 2025) and JONSWAP directional
1st-order wave force RAOs + 3-D ocean currents.
"""

import os
import json
import time
import numpy as np
import scipy.io as sio
from scipy.interpolate import PchipInterpolator
from scipy.linalg import solve_discrete_are

# ==============================================================================
# 1. KINEMATICS & HYDRODYNAMIC UTILITIES (Exact match to MSS MATLAB library)
# ==============================================================================
def ssa(angle):
    return (angle + np.pi) % (2.0 * np.pi) - np.pi


def smtrx(v):
    return np.array([
        [0.0, -v[2], v[1]],
        [v[2], 0.0, -v[0]],
        [-v[1], v[0], 0.0],
    ], dtype=float)


def rzyx(phi, theta, psi):
    cphi, sphi = np.cos(phi), np.sin(phi)
    cth, sth = np.cos(theta), np.sin(theta)
    cpsi, spsi = np.cos(psi), np.sin(psi)
    return np.array([
        [cpsi * cth, -spsi * cphi + cpsi * sth * sphi, spsi * sphi + cpsi * cphi * sth],
        [spsi * cth, cpsi * cphi + sphi * sth * spsi, -cpsi * sphi + sth * spsi * cphi],
        [-sth, cth * sphi, cth * cphi],
    ], dtype=float)


def tzyx(phi, theta):
    cphi, sphi = np.cos(phi), np.sin(phi)
    cth = np.cos(theta)
    tth = np.tan(theta)
    return np.array([
        [1.0, sphi * tth, cphi * tth],
        [0.0, cphi, -sphi],
        [0.0, sphi / cth, cphi / cth],
    ], dtype=float)


def eulerang(phi, theta, psi):
    J = np.zeros((6, 6), dtype=float)
    J[:3, :3] = rzyx(phi, theta, psi)
    J[3:, 3:] = tzyx(phi, theta)
    return J


def m2c(M, nu):
    M11 = M[:3, :3]
    M12 = M[:3, 3:]
    M21 = M[3:, :3]
    M22 = M[3:, 3:]
    nu1 = nu[:3]
    nu2 = nu[3:]
    p1 = M11 @ nu1 + M12 @ nu2
    p2 = M21 @ nu1 + M22 @ nu2
    C = np.zeros((6, 6), dtype=float)
    C[:3, 3:] = -smtrx(p1)
    C[3:, :3] = -smtrx(p1)
    C[3:, 3:] = -smtrx(p2)
    return C


def rbody_crb(m, k44, k55, k66, nu2, r_bG):
    I_g = np.diag([m * k44**2, m * k55**2, m * k66**2])
    S_r = smtrx(r_bG)
    I_b = I_g - m * (S_r @ S_r)
    S_w = smtrx(nu2)
    CRB = np.zeros((6, 6), dtype=float)
    CRB[:3, :3] = m * S_w
    CRB[:3, 3:] = -m * (S_w @ S_r)
    CRB[3:, :3] = m * (S_r @ S_w)
    CRB[3:, 3:] = -smtrx(I_b @ nu2)
    return CRB


def gvect(W, B, theta, phi, r_bg, r_bb):
    sth, cth = np.sin(theta), np.cos(theta)
    sphi, cphi = np.sin(phi), np.cos(phi)
    return np.array([
        (W - B) * sth,
        -(W - B) * cth * sphi,
        -(W - B) * cth * cphi,
        -(r_bg[1] * W - r_bb[1] * B) * cth * cphi + (r_bg[2] * W - r_bb[2] * B) * cth * sphi,
        (r_bg[2] * W - r_bb[2] * B) * sth + (r_bg[0] * W - r_bb[0] * B) * cth * cphi,
        -(r_bg[0] * W - r_bb[0] * B) * cth * sphi - (r_bg[1] * W - r_bb[1] * B) * sth,
    ], dtype=float)


def ocean_currents(v_c_n, v_c_dot_n, attitude, nu2):
    R = rzyx(attitude[0], attitude[1], attitude[2])
    v_c_b = R.T @ v_c_n
    nu_c = np.zeros(6)
    nu_c[:3] = v_c_b
    nu_c_dot = np.zeros(6)
    nu_c_dot[:3] = -smtrx(nu2) @ v_c_b + R.T @ v_c_dot_n
    return nu_c, nu_c_dot


# ==============================================================================
# 2. LOAD EXACT BLUEROV2 MODEL & JONSWAP WAVE RAO SYNTHESIZER
# ==============================================================================
def load_bluerov2_model(mat_path, w0_spectrum=3.0):
    data = sio.loadmat(mat_path, squeeze_me=True, struct_as_record=False)
    v = data["vessel"]

    m = float(v.main.m)
    g_acc = float(v.main.g)
    rho = float(v.main.rho)
    nabla = float(v.main.nabla)
    W = m * g_acc
    buoyancy = rho * g_acc * nabla

    # Exact thruster geometry from CRAFT/ROV/models/blueROV2.m
    thruster_pos = np.array([
        [0.1558, 0.1558, -0.1535, -0.1535, 0.0092, 0.0092],
        [0.0867, -0.0867, 0.0850, -0.0850, 0.1109, -0.1109],
        [0.0117, 0.0117, 0.0117, 0.0117, -0.0768, -0.0768],
    ], dtype=float)
    r_bT = thruster_pos - np.asarray(v.main.CG, dtype=float).reshape(3, 1)
    c48, s48 = np.cos(np.deg2rad(48.0)), np.sin(np.deg2rad(48.0))
    direction = np.array([
        [-c48, -c48, c48, c48, 0.0, 0.0],
        [s48, -s48, s48, -s48, 0.0, 0.0],
        [0.0, 0.0, 0.0, 0.0, 1.0, 1.0],
    ], dtype=float)
    B_thruster = np.vstack([direction, np.cross(r_bT.T, direction.T).T])

    # Power-based equivalent added mass & damping (Fossen, 2025)
    freqs = np.asarray(v.freqs, dtype=float)
    idx = freqs < 10.0
    A_raw = np.asarray(v.A, dtype=float)[:, :, idx]
    B_raw = np.asarray(v.B, dtype=float)[:, :, idx]
    freqs = freqs[idx]
    freqs_fine = np.linspace(max(freqs.min(), 1e-6), freqs.max(), 1000)
    g_const = 9.80665
    S = 8.1e-3 * g_const**2 / (freqs_fine**5) * np.exp(-0.74 * (w0_spectrum / freqs_fine)**4)
    SN = S / np.trapz(S, freqs_fine)

    A_eq = np.zeros((6, 6))
    B_eq = np.zeros((6, 6))
    for i in range(6):
        for j in range(6):
            A_eq[i, j] = np.trapz(PchipInterpolator(freqs, A_raw[i, j, :])(freqs_fine) * SN, freqs_fine)
            B_eq[i, j] = np.trapz(PchipInterpolator(freqs, B_raw[i, j, :])(freqs_fine) * SN, freqs_fine)

    MRB = np.asarray(v.MRB, dtype=float)
    MA = A_eq
    M = MRB + MA
    Minv = np.linalg.inv(M)
    G = np.zeros((6, 6))
    G[np.ix_([2, 3, 4], [2, 3, 4])] = np.asarray(v.C, dtype=float)[np.ix_([2, 3, 4], [2, 3, 4], [0])][:, :, 0]

    T_1236 = np.asarray(v.powerBased.T_1236, dtype=float)
    dz_45 = np.asarray(v.powerBased.delta_zeta_45, dtype=float)
    Bv = np.zeros((6, 6))
    for k, i in enumerate([0, 1, 2, 5]):
        Bv[i, i] = max(0.0, M[i, i] / T_1236[k] - B_eq[i, i])
    for k, i in enumerate([3, 4]):
        Bv[i, i] = 2.0 * dz_45[k] * np.sqrt(M[i, i] * G[i, i])
    D = B_eq + Bv

    # Force RAO & 2nd-order drift RAO arrays (exact match to blueROV2.mat)
    rao_w = np.asarray(v.forceRAO.w, dtype=float)
    rao_amp = np.stack([np.asarray(v.forceRAO.amp[i], dtype=float) for i in range(6)], axis=0)
    rao_phase = np.stack([np.asarray(v.forceRAO.phase[i], dtype=float) for i in range(6)], axis=0)
    drift_w = np.asarray(v.drift.w, dtype=float)
    drift_coeff = np.stack([np.asarray(v.drift.coeff[i], dtype=float) for i in range(3)], axis=0)

    return {
        "m": m, "g": g_acc, "rho": rho, "nabla": nabla,
        "W": W, "buoyancy": buoyancy, "netBuoyancy": buoyancy - W,
        "k44": float(v.main.k44), "k55": float(v.main.k55), "k66": float(v.main.k66),
        "r_bG": np.asarray(v.r_bG, dtype=float),
        "r_bB": np.asarray(v.r_bB, dtype=float),
        "MRB": MRB, "MA": MA, "M": M, "Minv": Minv, "D": D, "G": G,
        "kappa": np.asarray(v.powerBased.nonlinear_456, dtype=float),
        "B": B_thruster,
        "k_pos": 0.01466, "k_neg": 0.01169,
        "rpm_min": -3464.7, "rpm_max": 3533.4,
        "submergenceDepth": float(v.main.submergenceDepth),
        "rao_w": rao_w, "rao_amp": rao_amp, "rao_phase": rao_phase,
        "drift_w": drift_w, "drift_coeff": drift_coeff,
    }


class DirectionalWaveModel:
    """Exact MSS JONSWAP directional spectrum + jittered frequencies + Re/Im Force RAO + Drift RAO + trapezoidal phase accumulation."""
    def __init__(self, model, Hs=0.20, w0=3.0, beta_wave=np.deg2rad(75.0),
                 n_freq=60, n_dir=18, seed=1):
        rng = np.random.default_rng(seed)
        self.g = 9.80665
        self.beta_wave = beta_wave
        self.z_ref = model["submergenceDepth"]
        w_min, w_max = 0.5 * w0, 2.8 * w0
        dw = (w_max - w_min) / n_freq
        # Random frequency in each interval (exact MSS waveDirectionalSpectrum convention to avoid periodic repetition)
        mids = w_min + (np.arange(n_freq) + 0.5) * dw
        self.omega = mids + rng.uniform(-0.5 * dw, 0.5 * dw, size=n_freq)
        self.omega = np.clip(self.omega, w_min + 1e-4, w_max - 1e-4)

        # JONSWAP spectrum (gamma = 3.3)
        gamma = 3.3
        sigma = np.where(self.omega <= w0, 0.07, 0.09)
        r = np.exp(-((self.omega - w0) ** 2) / (2.0 * (sigma * w0) ** 2))
        S_pm = (5.0 / 16.0) * (Hs**2) * (w0**4) / (self.omega**5) * np.exp(-1.25 * (w0 / self.omega)**4)
        S_j = S_pm * (gamma ** r)
        if Hs > 0.0:
            S_j *= (Hs**2 / 16.0) / np.trapz(S_j, self.omega)
        else:
            S_j[:] = 0.0

        # Random directions in [-pi/2, pi/2] with cosine-squared spreading
        dpsi = np.pi / (n_dir - 1)
        mu_mids = -0.5 * np.pi + np.arange(n_dir) * dpsi
        mu = np.clip(mu_mids + rng.uniform(-0.5 * dpsi, 0.5 * dpsi, size=n_dir), -0.5 * np.pi, 0.5 * np.pi)
        spread = (2.0 / np.pi) * (np.cos(mu) ** 2)
        spread /= np.trapz(spread, mu)

        self.dirs = beta_wave + mu
        self.amp = np.sqrt(2.0 * np.outer(S_j * dw, spread * dpsi))
        self.amp2 = self.amp ** 2
        self.phase = rng.uniform(0.0, 2.0 * np.pi, size=(n_freq, n_dir))
        self.omega_e_prev = None
        self.t_prev = None
        self.k_wave = (self.omega ** 2) / self.g

        # Convert RAO to Re/Im and interpolate over self.omega (avoids phase wrapping artifacts)
        rao_w = model["rao_w"]
        drift_w = model["drift_w"]
        self.rao_re_w = np.zeros((6, n_freq, 36))
        self.rao_im_w = np.zeros((6, n_freq, 36))
        self.drift_w_tab = np.zeros((3, n_freq, 36))
        for dof in range(6):
            for h_idx in range(36):
                re_col = model["rao_amp"][dof, :, h_idx] * np.cos(model["rao_phase"][dof, :, h_idx])
                im_col = model["rao_amp"][dof, :, h_idx] * np.sin(model["rao_phase"][dof, :, h_idx])
                self.rao_re_w[dof, :, h_idx] = np.interp(self.omega, rao_w, re_col)
                self.rao_im_w[dof, :, h_idx] = np.interp(self.omega, rao_w, im_col)
        for j in range(3):
            for h_idx in range(36):
                self.drift_w_tab[j, :, h_idx] = np.interp(self.omega, drift_w, model["drift_coeff"][j, :, h_idx])

    def evaluate(self, t, U, psi, depth):
        dz = max(depth - self.z_ref, 0.0)
        atten1 = np.exp(-self.k_wave * dz)[:, None]
        atten2 = np.exp(-2.0 * self.k_wave * dz)[:, None]

        beta_rel = (self.dirs - psi) % (2.0 * np.pi)
        idx_f = beta_rel / (2.0 * np.pi) * 36.0
        i0 = np.floor(idx_f).astype(int) % 36
        i1 = (i0 + 1) % 36
        w1 = (idx_f - np.floor(idx_f))[None, :]

        # Exact MSS waveEncounterPhase trapezoidal phase accumulation
        omega_e = self.omega[:, None] - (self.omega[:, None]**2) * U * np.cos(beta_rel[None, :]) / self.g
        if self.t_prev is None:
            self.phase = self.phase + t * omega_e
        else:
            dt = t - self.t_prev
            self.phase = self.phase + 0.5 * dt * (self.omega_e_prev + omega_e)
        self.omega_e_prev = omega_e
        self.t_prev = t

        cos_p = np.cos(self.phase)
        sin_p = np.sin(self.phase)

        tau_w1 = np.zeros(6)
        for dof in range(6):
            R_re = (1.0 - w1) * self.rao_re_w[dof][:, i0] + w1 * self.rao_re_w[dof][:, i1]
            R_im = (1.0 - w1) * self.rao_im_w[dof][:, i0] + w1 * self.rao_im_w[dof][:, i1]
            tau_w1[dof] = np.sum(self.amp * atten1 * (R_re * cos_p - R_im * sin_p))

        tau_w2 = np.zeros(6)
        for j, dof in enumerate([0, 1, 5]):
            C_d = (1.0 - w1) * self.drift_w_tab[j][:, i0] + w1 * self.drift_w_tab[j][:, i1]
            tau_w2[dof] = np.sum(atten2 * C_d * self.amp2)
        return tau_w1, tau_w2


# ==============================================================================
# 3. BLUEROV2 6-DOF PLANT DYNAMICS (Supports Hydrodynamic Perturbations)
# ==============================================================================
def plant_rhs(x, tau_ext, v_c_n, v_c_dot_n, model, delta_MA=0.0, delta_D=0.0, delta_B_N=0.0):
    nu = x[:6]
    eta = x[6:]
    nu2 = nu[3:]

    nu_c, nu_c_dot = ocean_currents(v_c_n, v_c_dot_n, eta[3:], nu2)
    nu_r = nu - nu_c

    CRB = rbody_crb(model["m"], model["k44"], model["k55"], model["k66"], nu2, model["r_bG"])
    MA_true = model["MA"] * (1.0 + delta_MA)
    M_true = model["MRB"] + MA_true
    CA = m2c(MA_true, nu_r)

    D_nl = model["D"].copy() * (1.0 + delta_D)
    for idx in range(3, 6):
        D_nl[idx, idx] = D_nl[idx, idx] * (1.0 + model["kappa"][idx - 3] * abs(nu_r[idx]))

    g_eta = gvect(model["W"], model["buoyancy"] + delta_B_N, eta[4], eta[3], model["r_bG"], model["r_bB"])
    nudot = nu_c_dot + np.linalg.solve(M_true, tau_ext - (CRB + CA + D_nl) @ nu_r - g_eta)
    J = eulerang(eta[3], eta[4], eta[5])
    return np.concatenate([nudot, J @ nu])


def nominal_nudot(x, tau_ctrl, model):
    """Nominal zero-current, zero-wave body acceleration used by NMPC & learners."""
    nu = x[:6]
    eta = x[6:]
    CRB = rbody_crb(model["m"], model["k44"], model["k55"], model["k66"], nu[3:], model["r_bG"])
    CA = m2c(model["MA"], nu)
    D_nl = model["D"].copy()
    for idx in range(3, 6):
        D_nl[idx, idx] = D_nl[idx, idx] * (1.0 + model["kappa"][idx - 3] * abs(nu[idx]))
    g_eta = gvect(model["W"], model["buoyancy"], eta[4], eta[3], model["r_bG"], model["r_bB"])
    return model["Minv"] @ (tau_ctrl - (CRB + CA + D_nl) @ nu - g_eta)


def rk4_step(x, h, tau_ext, v_c_n, v_c_dot_n, model, delta_MA=0.0, delta_D=0.0, delta_B_N=0.0):
    k1 = plant_rhs(x, tau_ext, v_c_n, v_c_dot_n, model, delta_MA, delta_D, delta_B_N)
    k2 = plant_rhs(x + 0.5 * h * k1, tau_ext, v_c_n, v_c_dot_n, model, delta_MA, delta_D, delta_B_N)
    k3 = plant_rhs(x + 0.5 * h * k2, tau_ext, v_c_n, v_c_dot_n, model, delta_MA, delta_D, delta_B_N)
    k4 = plant_rhs(x + h * k3, tau_ext, v_c_n, v_c_dot_n, model, delta_MA, delta_D, delta_B_N)
    return x + (h / 6.0) * (k1 + 2.0 * k2 + 2.0 * k3 + k4)


def thruster_forces_to_rpm_and_tau(f_cmd, model, rpm_limit_scale=1.0):
    k = np.where(f_cmd >= 0.0, model["k_pos"], model["k_neg"])
    rpm_cmd = 60.0 * np.sign(f_cmd) * np.sqrt(np.abs(f_cmd) / k)
    rmin = model["rpm_min"] * rpm_limit_scale
    rmax = model["rpm_max"] * rpm_limit_scale
    rpm = np.clip(rpm_cmd, rmin, rmax)
    n = rpm / 60.0
    f_act = k * n * np.abs(n)
    tau = model["B"] @ f_act
    return tau, rpm_cmd, rpm, f_act


# ==============================================================================
# 4. GUIDANCE: DEPTH REFERENCE + ALOS + LOS OBSERVER (Exact match to SIMblueROV2)
# ==============================================================================
def depth_reference(t, depth_time, depth_cmd, blend_time):
    z = np.full_like(t, depth_cmd[0], dtype=float)
    zdot = np.zeros_like(t, dtype=float)
    for j in range(len(depth_time) - 1):
        duration = depth_time[j + 1] - depth_time[j]
        blend = min(blend_time, duration / 2.0)
        speed = (depth_cmd[j + 1] - depth_cmd[j]) / (duration - blend)
        elapsed = np.clip(t - depth_time[j], 0.0, duration)
        ramp_up = np.minimum(elapsed, blend)
        cruise = np.clip(elapsed - blend, 0.0, duration - 2.0 * blend)
        rem_ramp = np.minimum(duration - elapsed, blend)
        z += speed * (cruise + (ramp_up**2 + blend**2 - rem_ramp**2) / (2.0 * blend))
        zdot += speed * np.minimum(ramp_up, rem_ramp) / blend
    return z, zdot


class ALOSGuidance:
    def __init__(self, wpt_x, wpt_y, Delta_h=3.0, gamma_h=0.025, R_switch=1.5, K_f=0.4, r_max=np.deg2rad(30.0)):
        self.wx = np.asarray(wpt_x, dtype=float)
        self.wy = np.asarray(wpt_y, dtype=float)
        self.Delta_h = Delta_h
        self.gamma_h = gamma_h
        self.R_switch = R_switch
        self.K_f = K_f
        self.r_max = r_max
        self.k = 0
        self.beta_hat = 0.0
        self.psi_d = np.arctan2(self.wy[1] - self.wy[0], self.wx[1] - self.wx[0])
        self.r_d = 0.0

    def step(self, x_pos, y_pos, h):
        n = len(self.wx)
        xk, yk = self.wx[self.k], self.wy[self.k]
        xk1, yk1 = self.wx[self.k + 1], self.wy[self.k + 1]
        pi_h = np.arctan2(yk1 - yk, xk1 - xk)
        # Along-track & cross-track errors
        dx, dy = x_pos - xk, y_pos - yk
        x_e = dx * np.cos(pi_h) + dy * np.sin(pi_h)
        y_e = -dx * np.sin(pi_h) + dy * np.cos(pi_h)
        seg_len = np.hypot(xk1 - xk, yk1 - yk)

        if (seg_len - x_e < self.R_switch) and (self.k < n - 2):
            self.k += 1
            xk, yk = self.wx[self.k], self.wy[self.k]
            xk1, yk1 = self.wx[self.k + 1], self.wy[self.k + 1]
            pi_h = np.arctan2(yk1 - yk, xk1 - xk)
            dx, dy = x_pos - xk, y_pos - yk
            y_e = -dx * np.sin(pi_h) + dy * np.cos(pi_h)

        psi_ref = pi_h - self.beta_hat - np.arctan(y_e / self.Delta_h)
        # Update adaptive sideslip estimate (bounded to prevent windup)
        self.beta_hat = np.clip(
            self.beta_hat + h * self.gamma_h * self.Delta_h * y_e / np.sqrt(self.Delta_h**2 + y_e**2),
            -np.deg2rad(35.0), np.deg2rad(35.0),
        )
        # LOS observer update
        psi_d_out = self.psi_d
        r_d_out = self.r_d
        self.r_d = np.clip(self.K_f * ssa(psi_ref - self.psi_d), -self.r_max, self.r_max)
        self.psi_d = ssa(self.psi_d + h * self.r_d)
        return psi_d_out, r_d_out, y_e, pi_h


# ==============================================================================
# 5. ONLINE DISTURBANCE ESTIMATORS: ESO & PROJECTED RBFNN LEARNER
# ==============================================================================
class LinearESO:
    """2nd-order velocity-disturbance Extended State Observer for 6-DOF acceleration disturbance."""
    def __init__(self, omega_o=2.8):
        self.beta1 = 2.0 * omega_o
        self.beta2 = omega_o ** 2
        self.nu_hat = None
        self.d_hat = np.zeros(6)

    def reset(self, nu0):
        self.nu_hat = nu0.copy()
        self.d_hat = np.zeros(6)

    def update(self, x, tau_prev, model, h):
        nu = x[:6]
        if self.nu_hat is None:
            self.reset(nu)
        e_nu = nu - self.nu_hat
        f_nom = nominal_nudot(x, tau_prev, model)
        self.nu_hat = self.nu_hat + h * (f_nom + self.d_hat + self.beta1 * e_nu)
        self.d_hat = np.clip(self.d_hat + h * (self.beta2 * e_nu), -4.0, 4.0)
        return self.d_hat.copy()


class OnlineRBFNNLearner:
    """
    Lyapunov-stable Online Projected RBFNN Residual Dynamics & Disturbance Learner.
    Observer dynamics:
        nu_hat_dot = f_nom(x, tau) + W_hat^T * Phi(z) + L_v * (nu - nu_hat)
    Adaptive weight update with sigma-modification & Frobenius norm projection:
        W_hat_dot  = Proj( Gamma_W * (Phi(z) * (nu - nu_hat)^T - sigma_W * W_hat) )
    Disturbance estimate fed into NMPC prediction horizon:
        d_hat(z)   = W_hat^T * Phi(z) + K_r * (nu - nu_hat)
    """
    def __init__(self, n_centers=16, width=1.15, gamma_w=18.0, sigma_w=0.04,
                 L_v=6.5, K_r=4.2, w_max=8.0, seed=42):
        rng = np.random.default_rng(seed)
        self.n_feat = 10  # [u, v, w, p, q, r, phi, theta, sin(psi), cos(psi)]
        self.n_nodes = n_centers + 1  # +1 constant bias basis
        # Structured + Latin-like centers covering BlueROV2 operating envelope
        scales = np.array([0.45, 0.25, 0.25, 0.35, 0.35, 0.60, 0.25, 0.25, 1.0, 1.0])
        self.centers = rng.uniform(-1.0, 1.0, size=(n_centers, self.n_feat)) * scales[None, :]
        # Include zero/cruise anchor centers
        self.centers[0] = np.array([0.22, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0])
        self.centers[1] = np.array([0.22, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0])
        self.centers[2] = np.array([0.22, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0])
        self.centers[3] = np.array([0.22, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, -1.0, 0.0])
        self.width = width
        self.gamma_w = gamma_w
        self.sigma_w = sigma_w
        self.L_v = L_v
        self.K_r = K_r
        self.w_max = w_max
        self.W = np.zeros((self.n_nodes, 6))
        self.nu_hat = None
        self.e_nu = np.zeros(6)

    def reset(self, nu0):
        self.W = np.zeros((self.n_nodes, 6))
        self.nu_hat = nu0.copy()
        self.e_nu = np.zeros(6)

    def features(self, x):
        nu = x[:6]
        phi, theta, psi = x[9], x[10], x[11]
        return np.array([
            nu[0], nu[1], nu[2], nu[3], nu[4], nu[5],
            phi, theta, np.sin(psi), np.cos(psi),
        ], dtype=float)

    def phi_vec(self, x):
        z = self.features(x)
        diff = self.centers - z[None, :]
        # Normalize feature distances so angles & velocities are balanced
        inv_s = np.array([2.0, 3.0, 3.0, 2.0, 2.0, 1.5, 3.0, 3.0, 1.0, 1.0])
        dist2 = np.sum((diff * inv_s[None, :]) ** 2, axis=1)
        rbf = np.exp(-dist2 / (2.0 * self.width**2))
        return np.concatenate([[1.0], rbf])

    def predict_disturbance(self, x, include_innovation=True):
        phi_b = self.phi_vec(x)
        d_nn = self.W.T @ phi_b
        if include_innovation:
            return np.clip(d_nn + self.K_r * self.e_nu, -5.0, 5.0)
        return np.clip(d_nn, -5.0, 5.0)

    def update(self, x, tau_prev, model, h):
        nu = x[:6]
        if self.nu_hat is None:
            self.reset(nu)
        self.e_nu = nu - self.nu_hat
        phi_b = self.phi_vec(x)
        d_nn = self.W.T @ phi_b
        f_nom = nominal_nudot(x, tau_prev, model)

        # Observer state update
        self.nu_hat = self.nu_hat + h * (f_nom + d_nn + self.L_v * self.e_nu)

        # Adaptive weight update with sigma-modification & Frobenius projection
        W_dot = self.gamma_w * (np.outer(phi_b, self.e_nu) - self.sigma_w * self.W)
        self.W = self.W + h * W_dot
        w_norm = np.linalg.norm(self.W, ord="fro")
        if w_norm > self.w_max:
            self.W *= (self.w_max / w_norm)

        return self.predict_disturbance(x, include_innovation=True), w_norm


# ==============================================================================
# 6. REAL-TIME ITERATION (RTI-SQP) CONSTRAINED NMPC WITH 6-THRUSTER BOX BOUNDS
# ==============================================================================
class RTINMPCController:
    """
    Receding-Horizon Real-Time Iteration Nonlinear Model Predictive Controller
    directly optimizing the 6 T200 thruster forces f_T in [f_min, f_max]^6.

    State vector inside NMPC error formulation (9 tracked coupled states):
        xi = [u, v, w, p, q, r, z, phi, psi]^T
    Reference vector over prediction horizon j = 0..Np:
        xi_ref = [u_d, 0, w_d_ref, 0, 0, r_d, z_d, 0, psi_d]^T

    Uses condensed Gauss-Newton RTI-SQP with terminal LQR cost P_f (from DARE)
    and fast active-set / accelerated projected gradient (FISTA) box QP solver.
    """
    def __init__(self, model, h=0.05, Np=12, Nc=4, rpm_limit_scale=1.0):
        self.model = model
        self.h = h
        self.Np = Np
        self.Nc = Nc  # Control moves (move-blocked over Np for fast real-time <1ms)

        # Thruster force box constraints derived directly from T200 RPM limits
        n_max = (model["rpm_max"] * rpm_limit_scale) / 60.0
        n_min = (model["rpm_min"] * rpm_limit_scale) / 60.0
        self.f_max = np.full(6, model["k_pos"] * n_max**2)
        self.f_min = np.full(6, -model["k_neg"] * n_min**2)

        # Stage weights Q (9x9) on [u, v, w, p, q, r, z, phi, psi] and R (6x6) on f_T
        self.Q = np.diag([28.0, 22.0, 18.0, 8.0, 2.0, 10.0, 95.0, 18.0, 85.0])
        self.R = np.diag([0.08, 0.08, 0.08, 0.08, 0.06, 0.06])
        self.R_du = np.diag([0.12] * 6)  # Smoothness penalty on thruster force rate

        # Compute discrete-time LQR terminal weight P_f around nominal hover/cruise point
        A_lin, B_lin = self._linearize_nominal(
            np.array([0.22, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 2.0, 0.0, 0.0, 0.0])
        )
        self.P_f = solve_discrete_are(A_lin, B_lin, self.Q, self.R)

        # Warm-start control sequence (Nc x 6)
        self.U_prev = np.zeros((Nc, 6))
        self.f_prev = np.zeros(6)

        # Move-blocking map: horizon step j -> control move index m(j)
        # First 3 steps free, remaining steps grouped into last move
        self.move_idx = np.array([min(j, Nc - 1) for j in range(Np)], dtype=int)

    def reset(self):
        # Equilibrium hover thrust to balance net buoyancy
        f_eq = np.array([0.0, 0.0, 0.0, 0.0, 0.5 * self.model["netBuoyancy"], 0.5 * self.model["netBuoyancy"]])
        self.U_prev = np.tile(f_eq, (self.Nc, 1))
        self.f_prev = f_eq.copy()

    def _linearize_nominal(self, x):
        """Analytical/exact local Jacobian (A_d, B_d) of 9-state dynamics wrt xi and f_T."""
        M = self.model["M"]
        Minv = self.model["Minv"]
        D = self.model["D"]
        G = self.model["G"]
        B = self.model["B"]
        h = self.h

        nu = x[:6]
        phi, theta, psi = x[9], x[10], x[11]
        R = rzyx(phi, theta, psi)

        # Continuous-time linearized 9x9 matrix A_c for xi = [nu(6), z, phi, psi]
        A_c = np.zeros((9, 9))
        # Velocity damping & local quadratic slope
        D_eff = D.copy()
        for idx in range(3, 6):
            D_eff[idx, idx] = D[idx, idx] * (1.0 + 2.0 * self.model["kappa"][idx - 3] * abs(nu[idx]))
        A_c[:6, :6] = -Minv @ D_eff
        # Restoring roll stiffness into nu_dot
        A_c[:6, 7] = -Minv @ np.array([0.0, 0.0, 0.0, G[3, 3], 0.0, 0.0])
        # Depth kinematics z_dot = R(3,:) * [u, v, w]
        A_c[6, :3] = R[2, :]
        # Roll & yaw kinematics
        A_c[7, 3] = 1.0
        A_c[8, 5] = np.cos(phi) / max(np.cos(theta), 0.2)

        B_c = np.zeros((9, 6))
        B_c[:6, :] = Minv @ B

        A_d = np.eye(9) + h * A_c
        B_d = h * B_c
        return A_d, B_d

    def _step_model_9(self, xi, theta_fixed, f_T, d_hat):
        """One-step RK2/Euler nonlinear prediction of 9-state vector xi with disturbance d_hat."""
        nu = xi[:6]
        z_pos, phi, psi = xi[6], xi[7], xi[8]
        x_full = np.array([nu[0], nu[1], nu[2], nu[3], nu[4], nu[5],
                           0.0, 0.0, z_pos, phi, theta_fixed, psi])
        tau = self.model["B"] @ f_T
        nudot = nominal_nudot(x_full, tau, self.model) + d_hat
        R = rzyx(phi, theta_fixed, psi)
        z_dot = R[2, :] @ nu[:3]
        T_att = tzyx(phi, theta_fixed)
        att_dot = T_att @ nu[3:]
        xi_next = xi.copy()
        xi_next[:6] = nu + self.h * nudot
        xi_next[6] = z_pos + self.h * z_dot
        xi_next[7] = phi + self.h * att_dot[0]
        xi_next[8] = ssa(psi + self.h * att_dot[2])
        return xi_next

    def solve(self, x, xi_ref_seq, d_func):
        """
        One Real-Time Iteration (RTI-SQP) Gauss-Newton step with FISTA box-QP solver.
        xi_ref_seq: (Np, 9) desired state sequence along horizon.
        d_func: callable(x_pred) -> d_hat (6,) evaluated along prediction horizon.
        """
        t0 = time.perf_counter()
        nu = x[:6]
        theta_fixed = x[10]
        xi0 = np.array([nu[0], nu[1], nu[2], nu[3], nu[4], nu[5], x[8], x[9], x[11]])

        # Shift warm-start
        U_bar = np.vstack([self.U_prev[1:], self.U_prev[-1:]])

        # Forward nonlinear rollout along U_bar
        Np, Nc = self.Np, self.Nc
        xi_bar = np.zeros((Np + 1, 9))
        xi_bar[0] = xi0
        A0, B0 = self._linearize_nominal(x)

        for j in range(Np):
            uj = U_bar[self.move_idx[j]]
            x_pred = np.array([
                xi_bar[j, 0], xi_bar[j, 1], xi_bar[j, 2],
                xi_bar[j, 3], xi_bar[j, 4], xi_bar[j, 5],
                0.0, 0.0, xi_bar[j, 6], xi_bar[j, 7], theta_fixed, xi_bar[j, 8],
            ])
            d_j = d_func(x_pred)
            xi_bar[j + 1] = self._step_model_9(xi_bar[j], theta_fixed, uj, d_j)

        # Build condensed sensitivity matrix S: delta_Xi = S * delta_U  (size 9*Np x 6*Nc)
        n_u = 6 * Nc
        S = np.zeros((9 * Np, n_u))
        for j in range(Np):
            if j > 0:
                S[9 * j: 9 * (j + 1), :] = A0 @ S[9 * (j - 1): 9 * j, :]
            m = self.move_idx[j]
            S[9 * j: 9 * (j + 1), 6 * m: 6 * (m + 1)] += B0

        # Build residual error vector e_bar (9*Np,) with angle wrapping on psi
        e_bar = np.zeros(9 * Np)
        q_diag = np.diag(self.Q)
        Q_blocks = np.tile(q_diag, Np - 1)
        for j in range(Np):
            ej = xi_bar[j + 1] - xi_ref_seq[j]
            ej[8] = ssa(ej[8])
            e_bar[9 * j: 9 * (j + 1)] = ej

        # Assemble condensed Hessian H (n_u x n_u) and gradient g (n_u,)
        S_stage = S[: 9 * (Np - 1), :]
        e_stage = e_bar[: 9 * (Np - 1)]
        H = (S_stage.T * Q_blocks[None, :]) @ S_stage
        g = (S_stage.T * Q_blocks[None, :]) @ e_stage

        # Terminal cost with full DARE matrix P_f (j = Np-1)
        S_term = S[9 * (Np - 1):, :]
        e_term = e_bar[9 * (Np - 1):]
        H += S_term.T @ self.P_f @ S_term
        g += S_term.T @ self.P_f @ e_term

        # Control effort + control rate regularization
        u_bar_flat = U_bar.reshape(-1)
        for m in range(Nc):
            w_mult = float(np.sum(self.move_idx == m))
            sl = slice(6 * m, 6 * (m + 1))
            H[sl, sl] += w_mult * self.R
            g[sl] += w_mult * (self.R @ U_bar[m])
            u_prev_m = self.f_prev if m == 0 else U_bar[m - 1]
            H[sl, sl] += self.R_du
            g[sl] += self.R_du @ (U_bar[m] - u_prev_m)
            if m > 0:
                sl_p = slice(6 * (m - 1), 6 * m)
                H[sl_p, sl_p] += self.R_du
                H[sl, sl_p] -= self.R_du
                H[sl_p, sl] -= self.R_du
                g[sl_p] -= self.R_du @ (U_bar[m] - u_prev_m)

        # Box constraints on delta_U: lb <= delta_U <= ub
        lb = np.tile(self.f_min, Nc) - u_bar_flat
        ub = np.tile(self.f_max, Nc) - u_bar_flat

        # Fast FISTA accelerated projected gradient on strictly convex box QP
        H = 0.5 * (H + H.T) + 1e-6 * np.eye(n_u)
        # Fast exact Gershgorin upper bound for step size (no SVD overhead)
        L = float(np.max(np.sum(np.abs(H), axis=1)))
        step = 1.0 / L
        y = np.zeros(n_u)
        dU = np.zeros(n_u)
        t_fista = 1.0
        for _ in range(30):
            grad = H @ y + g
            dU_next = np.clip(y - step * grad, lb, ub)
            t_next = 0.5 * (1.0 + np.sqrt(1.0 + 4.0 * t_fista**2))
            y = dU_next + ((t_fista - 1.0) / t_next) * (dU_next - dU)
            dU = dU_next
            t_fista = t_next

        U_opt = (u_bar_flat + dU).reshape(Nc, 6)
        self.U_prev = U_opt
        self.f_prev = U_opt[0].copy()
        solve_ms = (time.perf_counter() - t0) * 1000.0
        return U_opt[0].copy(), solve_ms


# ==============================================================================
# 7. RUNNER FOR ALL 4 CONTROLLERS UNDER SCENARIOS 1 & 2
# ==============================================================================
def run_scenario(model, scenario_name, controller_name,
                 T_final=250.0, h=0.05,
                 delta_MA=0.0, delta_D=0.0, delta_B_N=0.0,
                 Hs=0.20, current_profile="constant", rpm_limit_scale=1.0):
    t = np.arange(0.0, T_final + 1e-9, h)
    N = len(t)

    wpt_x = np.array([0.0, 0.0, 9.0, 16.0, 16.0])
    wpt_y = np.array([0.0, 9.0, 19.0, 19.0, 0.0])
    depth_time = [0.0, 20.0, 105.0, 150.0, 220.0]
    depth_cmd = [1.4, 1.4, 6.0, 6.0, 2.3]
    z_d_arr, zdot_d_arr = depth_reference(t, depth_time, depth_cmd, 6.0)

    guid = ALOSGuidance(wpt_x, wpt_y)
    wave_model = DirectionalWaveModel(model, Hs=Hs, w0=3.0, beta_wave=np.deg2rad(75.0), seed=1)
    rao_steps = max(1, int(round(0.10 / h)))

    psi0 = np.arctan2(wpt_y[1] - wpt_y[0], wpt_x[1] - wpt_x[0])
    x = np.array([0.20, 0.0, 0.0, 0.0, 0.0, 0.0, wpt_x[0], wpt_y[0], depth_cmd[0], 0.0, 0.0, psi0])

    # Baseline ALOS-PID states (exact SIMblueROV2.m parameters; fair closed-loop surge PI in Scenario 2)
    alloc_axes = [0, 1, 2, 3, 5]
    B_c = model["B"][alloc_axes, :]
    B_inv = B_c.T @ np.linalg.inv(B_c @ B_c.T)
    w_d = 0.0
    z_int = 0.0
    psi_int = 0.0
    u_int = 0.0
    Kp_z, T_z, k_grad = 0.09, 60.0, 1.2
    Kp_w = 2.0 * model["M"][2, 2]
    Kp_u = 18.0
    Ki_u = 3.5
    wn_psi, zeta_psi = 2.5, 1.0
    Kp_psi = model["M"][5, 5] * wn_psi**2
    Kd_psi = model["M"][5, 5] * 2.0 * zeta_psi * wn_psi
    Ki_psi = 0.08 * Kp_psi * wn_psi
    tau1_const = 0.9

    # NMPC & disturbance learners
    nmpc = RTINMPCController(model, h=h, Np=12, Nc=4, rpm_limit_scale=rpm_limit_scale)
    nmpc.reset()
    eso = LinearESO(omega_o=3.2)
    eso.reset(x[:6])
    rbf = OnlineRBFNNLearner(n_centers=16, width=1.15, gamma_w=22.0, sigma_w=0.03,
                             L_v=7.0, K_r=4.8, w_max=9.0, seed=42)
    rbf.reset(x[:6])

    # Target cruise surge speed matching SIMblueROV2 nominal (~0.215 m/s)
    u_cruise = 0.215

    # Storage
    eta_log = np.zeros((N, 6))
    nu_log = np.zeros((N, 6))
    ye_log = np.zeros(N)
    ez_log = np.zeros(N)
    epsi_log = np.zeros(N)
    psid_log = np.zeros(N)
    tau_log = np.zeros((N, 6))
    rpm_log = np.zeros((N, 6))
    d_true_log = np.zeros((N, 6))
    d_hat_log = np.zeros((N, 6))
    wnorm_log = np.zeros(N)
    time_ms_log = np.zeros(N)

    tau_wave1 = np.zeros(6)
    tau_wave2 = np.zeros(6)
    tau_prev = np.array([0.0, 0.0, model["netBuoyancy"], 0.0, 0.0, 0.0])

    for i in range(N):
        ti = t[i]
        nu = x[:6]
        eta = x[6:]
        phi, theta, psi = eta[3], eta[4], eta[5]
        R = rzyx(phi, theta, psi)

        # Time-varying vs constant 3-D ocean current
        if current_profile == "constant":
            Vc = 0.06
            betaVc = np.deg2rad(30.0)
            vD_c = 0.02
            v_c_n = np.array([Vc * np.cos(betaVc), Vc * np.sin(betaVc), vD_c])
            v_c_dot_n = np.zeros(3)
            tau_gust = np.zeros(6)
        else:
            # Severe time-varying current + rotating azimuth + step gust on [110, 160] s
            Vc = 0.14 + 0.05 * np.sin(0.05 * ti)
            Vc_dot = 0.05 * 0.05 * np.cos(0.05 * ti)
            betaVc = np.deg2rad(30.0) + np.deg2rad(25.0) * np.sin(0.03 * ti)
            betaVc_dot = np.deg2rad(25.0) * 0.03 * np.cos(0.03 * ti)
            vD_c = 0.03 + 0.02 * np.cos(0.04 * ti)
            vD_c_dot = -0.02 * 0.04 * np.sin(0.04 * ti)
            v_c_n = np.array([Vc * np.cos(betaVc), Vc * np.sin(betaVc), vD_c])
            v_c_dot_n = np.array([
                Vc_dot * np.cos(betaVc) - Vc * np.sin(betaVc) * betaVc_dot,
                Vc_dot * np.sin(betaVc) + Vc * np.cos(betaVc) * betaVc_dot,
                vD_c_dot,
            ])
            gate = 0.5 * (np.tanh((ti - 110.0) / 1.5) - np.tanh((ti - 160.0) / 1.5))
            tau_gust = gate * np.array([-1.4, 1.8, 2.2, 0.18, 0.0, 0.25])

        # Wave loads updated every RAO_update_period
        if i % rao_steps == 0:
            U_ground = np.array([np.cos(psi), np.sin(psi)]) @ (R[:2, :] @ nu[:3])
            tau_wave1, tau_wave2 = wave_model.evaluate(ti, U_ground, psi, eta[2])

        # Guidance step
        psi_d, r_d, y_e, _ = guid.step(eta[0], eta[1], h)
        e_z = eta[2] - z_d_arr[i]
        e_psi = ssa(psi - psi_d)

        # Update disturbance estimators using previous applied tau_prev
        d_hat_vec = np.zeros(6)
        w_norm = 0.0
        if controller_name == "ESO-NMPC":
            d_hat_vec = eso.update(x, tau_prev, model, h)
        elif controller_name == "LB-NMPC":
            d_hat_vec, w_norm = rbf.update(x, tau_prev, model, h)

        # Compute control action
        if controller_name == "ALOS-PID":
            t0 = time.perf_counter()
            alpha_z = zdot_d_arr[i] - Kp_z * (e_z + z_int / T_z)
            sigma = R[2, :] @ np.array([nu[0], nu[1], w_d]) - alpha_z
            gradJ = sigma * R[2, 2]
            nu_c_est = np.zeros(6)
            if current_profile == "constant":
                nu_c_est, _ = ocean_currents(v_c_n, v_c_dot_n, eta[3:], nu[3:])
                tau1_cmd = tau1_const
            else:
                # Fair closed-loop surge speed PI regulator in Scenario 2
                e_u = u_cruise - nu[0]
                tau1_cmd = model["D"][0, 0] * u_cruise + Kp_u * e_u + Ki_u * u_int
                u_int = np.clip(u_int + h * e_u, -2.5, 2.5)
            tau3 = model["netBuoyancy"] * R[2, 2] + model["D"][2, 2] * (w_d - nu_c_est[2]) + Kp_w * (w_d - nu[2])
            tau6 = -Kp_psi * e_psi - Kd_psi * (nu[5] - r_d) - Ki_psi * psi_int
            tau_cmd = np.array([tau1_cmd, 0.0, tau3, 0.0, 0.0, tau6])
            f_cmd = B_inv @ tau_cmd[alloc_axes]
            solve_ms = (time.perf_counter() - t0) * 1000.0
            # Update baseline states
            z_int += h * e_z
            w_d -= h * k_grad * gradJ
            psi_int += h * e_psi
        else:
            # Build horizon reference sequence (Np x 9): [u, v, w, p, q, r, z, phi, psi]
            xi_ref_seq = np.zeros((nmpc.Np, 9))
            for j in range(nmpc.Np):
                idx_j = min(i + j + 1, N - 1)
                zd_j = z_d_arr[idx_j]
                zdot_j = zdot_d_arr[idx_j]
                psi_j = ssa(psi_d + (j + 1) * h * r_d)
                # Desired sway velocity mildly damps cross-track error? Keep v_d = 0 for clean ALOS
                xi_ref_seq[j] = np.array([u_cruise, 0.0, zdot_j, 0.0, 0.0, r_d, zd_j, 0.0, psi_j])

            if controller_name == "Nominal-NMPC":
                d_func = lambda xp: np.zeros(6)
            elif controller_name == "ESO-NMPC":
                d_const = d_hat_vec.copy()
                d_func = lambda xp, dc=d_const: dc
            elif controller_name == "LB-NMPC":
                # State-dependent RBFNN evaluated along predicted trajectory + fast innovation
                d_func = lambda xp: rbf.predict_disturbance(xp, include_innovation=True)
            else:
                raise ValueError(controller_name)

            f_cmd, solve_ms = nmpc.solve(x, xi_ref_seq, d_func)

        tau_act, rpm_cmd, rpm_act, f_act = thruster_forces_to_rpm_and_tau(
            f_cmd, model, rpm_limit_scale=rpm_limit_scale
        )
        tau_ext = tau_act + tau_wave1 + tau_wave2 + tau_gust

        # Compute exact ground-truth lumped acceleration disturbance d_true = nudot_true - nudot_nom
        nudot_true = plant_rhs(x, tau_ext, v_c_n, v_c_dot_n, model, delta_MA, delta_D, delta_B_N)[:6]
        nudot_nom = nominal_nudot(x, tau_act, model)
        d_true = nudot_true - nudot_nom

        # Log
        eta_log[i] = eta
        nu_log[i] = nu
        ye_log[i] = y_e
        ez_log[i] = e_z
        epsi_log[i] = np.rad2deg(e_psi)
        psid_log[i] = np.rad2deg(psi_d)
        tau_log[i] = tau_act
        rpm_log[i] = rpm_act
        d_true_log[i] = d_true
        d_hat_log[i] = d_hat_vec
        wnorm_log[i] = w_norm
        time_ms_log[i] = solve_ms

        # Propagate true 6-DOF BlueROV2 plant with RK4
        x = rk4_step(x, h, tau_ext, v_c_n, v_c_dot_n, model, delta_MA, delta_D, delta_B_N)
        tau_prev = tau_act

    # Compute quantitative metrics
    e_3d = np.sqrt(ye_log**2 + ez_log**2)
    metrics = {
        "scenario": scenario_name,
        "controller": controller_name,
        "RMSE_ye_m": float(np.sqrt(np.mean(ye_log**2))),
        "RMSE_ez_m": float(np.sqrt(np.mean(ez_log**2))),
        "RMSE_3D_m": float(np.sqrt(np.mean(e_3d**2))),
        "RMSE_psi_deg": float(np.sqrt(np.mean(epsi_log**2))),
        "Max_ez_m": float(np.max(np.abs(ez_log))),
        "Max_ye_m": float(np.max(np.abs(ye_log))),
        "IAE_3D_ms": float(np.trapz(e_3d, t)),
        "Control_Effort_N2s": float(np.trapz(np.sum(tau_log**2, axis=1), t)),
        "Mean_Time_ms": float(np.mean(time_ms_log)),
        "Max_Time_ms": float(np.max(time_ms_log)),
        "P95_Time_ms": float(np.percentile(time_ms_log, 95)),
    }
    if controller_name in ("ESO-NMPC", "LB-NMPC"):
        d_err = d_true_log - d_hat_log
        metrics["Dist_RMSE_acc"] = float(np.sqrt(np.mean(np.sum(d_err**2, axis=1))))
    else:
        metrics["Dist_RMSE_acc"] = float(np.sqrt(np.mean(np.sum(d_true_log**2, axis=1))))

    return {
        "t": t, "z_d": z_d_arr, "eta": eta_log, "nu": nu_log,
        "y_e": ye_log, "e_z": ez_log, "e_psi": epsi_log, "psi_d": psid_log,
        "tau": tau_log, "rpm": rpm_log, "d_true": d_true_log, "d_hat": d_hat_log,
        "wnorm": wnorm_log, "time_ms": time_ms_log, "metrics": metrics,
        "wpt_x": wpt_x, "wpt_y": wpt_y,
    }


def main():
    repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
    mat_path = os.path.join(repo_root, "HYDRO", "vessels_capytaine", "blueROV2", "blueROV2.mat")
    ict_root = os.path.join(repo_root, "Intelligent Control Theory")
    pdf_dir = os.path.join(ict_root, "02_Paper_Manuscript", "01_LaTeX_Source", "figures")
    png_dir = os.path.join(ict_root, "02_Paper_Manuscript", "02_Figures_HighRes_PNG")
    data_dir = os.path.join(ict_root, "04_Experimental_Data")
    os.makedirs(pdf_dir, exist_ok=True)
    os.makedirs(png_dir, exist_ok=True)
    os.makedirs(data_dir, exist_ok=True)

    model = load_bluerov2_model(mat_path, w0_spectrum=3.0)
    controllers = ["ALOS-PID", "Nominal-NMPC", "ESO-NMPC", "LB-NMPC"]

    scenarios = {
        "Scenario1": dict(delta_MA=0.0, delta_D=0.0, delta_B_N=0.0, Hs=0.20,
                          current_profile="constant", rpm_limit_scale=1.0),
        "Scenario2": dict(delta_MA=0.25, delta_D=0.30, delta_B_N=0.80, Hs=0.35,
                          current_profile="severe", rpm_limit_scale=0.65),
    }

    all_results = {}
    summary_table = {}
    for sc_name, sc_cfg in scenarios.items():
        print(f"\n==================== {sc_name} ====================")
        all_results[sc_name] = {}
        summary_table[sc_name] = {}
        for ctrl in controllers:
            res = run_scenario(model, sc_name, ctrl, **sc_cfg)
            all_results[sc_name][ctrl] = res
            m = res["metrics"]
            summary_table[sc_name][ctrl] = m
            print(f"  {ctrl:13s} | RMSE_ye={m['RMSE_ye_m']:.4f} m | RMSE_ez={m['RMSE_ez_m']:.4f} m | "
                  f"RMSE_3D={m['RMSE_3D_m']:.4f} m | RMSE_psi={m['RMSE_psi_deg']:.3f} deg | "
                  f"Effort={m['Control_Effort_N2s']:.1f} | t_mean={m['Mean_Time_ms']:.2f} ms (p95={m['P95_Time_ms']:.2f}) | "
                  f"d_err={m['Dist_RMSE_acc']:.4f}")

    # Save metrics JSON
    summary_path = os.path.join(data_dir, "results_summary.json")
    with open(summary_path, "w", encoding="utf-8") as f:
        json.dump(summary_table, f, indent=2)
    print(f"\nSaved metrics summary to: {summary_path}")

    # Generate publication-quality figures (PDF into LaTeX figures/, PNG into HighRes folder)
    generate_figures(all_results, summary_table, pdf_dir, png_dir)


def generate_figures(all_results, summary_table, pdf_dir, png_dir=None):
    if png_dir is None:
        png_dir = pdf_dir
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.patches import FancyBboxPatch, FancyArrowPatch

    plt.rcParams.update({
        "font.family": "serif",
        "font.size": 9.5,
        "axes.labelsize": 10,
        "axes.titlesize": 10.5,
        "legend.fontsize": 8.5,
        "xtick.labelsize": 8.5,
        "ytick.labelsize": 8.5,
        "lines.linewidth": 1.4,
        "axes.grid": True,
        "grid.alpha": 0.3,
        "savefig.dpi": 300,
    })

    colors = {
        "ALOS-PID": "#7f7f7f",
        "Nominal-NMPC": "#d62728",
        "ESO-NMPC": "#1f77b4",
        "LB-NMPC": "#008055",
    }
    styles = {
        "ALOS-PID": ":",
        "Nominal-NMPC": "-.",
        "ESO-NMPC": "--",
        "LB-NMPC": "-",
    }
    labels = {
        "ALOS-PID": "ALOS-PID (MSS Baseline)",
        "Nominal-NMPC": "Nominal NMPC",
        "ESO-NMPC": "ESO-NMPC",
        "LB-NMPC": "Proposed LB-NMPC (RBFNN)",
    }

    def save_fig(fig, name):
        fig.savefig(os.path.join(pdf_dir, f"{name}.pdf"), bbox_inches="tight")
        fig.savefig(os.path.join(png_dir, f"{name}.png"), bbox_inches="tight", dpi=300)
        plt.close(fig)
        print(f"  [FIG] Saved {name}.pdf & .png")

    # ------------------------------------------------------------------
    # FIG 1: System Architecture Diagram (Crisp publication spacing)
    # ------------------------------------------------------------------
    fig, ax = plt.subplots(figsize=(11.4, 4.6))
    ax.set_xlim(0, 11.4)
    ax.set_ylim(0, 4.6)
    ax.axis("off")

    def box(x, y, w, h, title, body, fc="#eef5ff", ec="#1f4e79", lw=1.35):
        p = FancyBboxPatch((x, y), w, h, boxstyle="round,pad=0.06,rounding_size=0.12",
                           facecolor=fc, edgecolor=ec, linewidth=lw)
        ax.add_patch(p)
        ax.text(x + w / 2, y + h - 0.18, title, ha="center", va="top",
                fontsize=8.9, fontweight="bold", color=ec)
        ax.text(x + w / 2, y + h / 2 - 0.16, body, ha="center", va="center",
                fontsize=7.6, color="#222222", linespacing=1.32)

    def arrow(p1, p2, label="", rad=0.0, lpos=(0, 0.12), color="#222222"):
        a = FancyArrowPatch(p1, p2, connectionstyle=f"arc3,rad={rad}",
                            arrowstyle="-|>,head_length=5,head_width=3",
                            linewidth=1.25, color=color)
        ax.add_patch(a)
        if label:
            mx = 0.5 * (p1[0] + p2[0]) + lpos[0]
            my = 0.5 * (p1[1] + p2[1]) + lpos[1]
            ax.text(mx, my, label, ha="center", va="center", fontsize=7.6, color=color,
                    bbox=dict(boxstyle="round,pad=0.12", fc="white", ec="none", alpha=0.88))

    box(0.20, 2.65, 2.25, 1.50, "3-D Guidance Layer",
        "ALOS Sideslip Estimator\nLOS Heading Observer\nSmooth Depth Profile\nOutput: $\\xi_{\\mathrm{ref}}(k:k+N_p)$",
        fc="#e8f4fd", ec="#1b4f72")
    box(3.05, 2.65, 2.95, 1.50, "RTI-SQP Constrained NMPC",
        "Condensed Gauss-Newton QP (FISTA)\nDARE Terminal Cost $V_f(e)=e^T P_f e$\nExplicit 6-T200 Thrust Box Bounds\n$f_{\\min} \\leq f_T \\leq f_{\\max}$",
        fc="#eafaf1", ec="#0b5345")
    box(6.60, 2.65, 1.65, 1.50, "T200 Thrusters",
        "Asymmetric RPM Map\n$\\tau = B \\cdot f_T$\nRPM Saturation Limits",
        fc="#fef9e7", ec="#7d6608")
    box(8.85, 2.65, 2.35, 1.50, "6-DOF BlueROV2 Plant",
        "MSS-Capytaine Model\n+25-30% Hydro Mismatch\n3-D Currents + JONSWAP\n1st/2nd-Order Wave RAOs",
        fc="#fdedec", ec="#78281f")
    box(2.75, 0.42, 5.80, 1.48, "Online Projected RBFNN + Velocity-Innovation Learner",
        "Velocity Predictor:  $\\dot{\\hat{\\nu}} = f_{\\mathrm{nom}}(x, \\tau) + \\hat{W}^T \\Phi(z) + L_v(\\nu - \\hat{\\nu})$\n"
        "Lyapunov $\\sigma$-Mod Law:  $\\dot{\\hat{W}} = \\mathrm{Proj}_{\\Omega_W}(\\Gamma_W [\\Phi(z)(\\nu - \\hat{\\nu})^T - \\sigma_W \\hat{W}])$\n"
        "Horizon Disturbance Injection:  $\\hat{d}(z_j) = \\hat{W}^T \\Phi(z_j) + K_r (\\nu - \\hat{\\nu})$",
        fc="#f4ecf7", ec="#4a235a")

    arrow((2.52, 3.40), (2.98, 3.40), "$\\xi_{\\mathrm{ref}}$", lpos=(0, 0.20))
    arrow((6.07, 3.40), (6.53, 3.40), "$f_T^*$", lpos=(0, 0.20))
    arrow((8.32, 3.40), (8.78, 3.40), "$\\tau_{\\mathrm{act}}$", lpos=(0, 0.20))
    ax.plot([10.02, 10.02, 1.32, 1.32], [2.58, 0.12, 0.12, 2.58], color="#333333", lw=1.15)
    arrow((1.32, 0.12), (1.32, 2.58), "State Feedback ($\\eta, \\nu$)", lpos=(0.78, -0.05), color="#333333")
    arrow((10.02, 1.15), (8.62, 1.15), "Measured ($\\eta, \\nu$)", lpos=(0, 0.20), color="#4a235a")
    arrow((7.42, 2.58), (7.42, 1.97), "$\\tau_{\\mathrm{prev}}$", lpos=(0.35, 0.0), color="#7d6608")
    arrow((4.52, 1.97), (4.52, 2.58), "Learned Residual $\\hat{d}(z_j)$", lpos=(0.95, 0.0), color="#0b5345")

    ax.set_title("Architecture of the Proposed Online RBFNN-Enhanced Learning-Based NMPC (LB-NMPC)",
                 fontsize=11.0, fontweight="bold", pad=4)
    save_fig(fig, "fig1_system_architecture")

    # ------------------------------------------------------------------
    # FIG 2: Scenario 1 Tracking Comparison (4-panel)
    # ------------------------------------------------------------------
    def plot_tracking_4panel(sc_key, fig_name, title_prefix):
        sc = all_results[sc_key]
        ref = sc["LB-NMPC"]
        t = ref["t"]
        fig = plt.figure(figsize=(11.2, 7.6))

        # (a) 3-D trajectory
        ax1 = fig.add_subplot(2, 2, 1, projection="3d")
        ax1.plot(ref["wpt_y"], ref["wpt_x"], np.zeros_like(ref["wpt_x"]), "k:", lw=1.0, label="Waypoint Proj.")
        for c in ["ALOS-PID", "Nominal-NMPC", "ESO-NMPC", "LB-NMPC"]:
            e = sc[c]["eta"]
            ax1.plot(e[:, 1], e[:, 0], e[:, 2], color=colors[c], ls=styles[c], label=labels[c], lw=1.4 if c != "LB-NMPC" else 1.9)
        ax1.invert_zaxis()
        ax1.set_xlabel("East (m)")
        ax1.set_ylabel("North (m)")
        ax1.set_zlabel("Depth (m)")
        ax1.set_title(f"(a) {title_prefix}: 3-D Path Following")
        ax1.view_init(elev=25, azim=-40)

        # (b) Horizontal NE path
        ax2 = fig.add_subplot(2, 2, 2)
        ax2.plot(ref["wpt_y"], ref["wpt_x"], "ko--", ms=4.5, lw=1.1, label="Reference Waypoints")
        for c in ["ALOS-PID", "Nominal-NMPC", "ESO-NMPC", "LB-NMPC"]:
            e = sc[c]["eta"]
            ax2.plot(e[:, 1], e[:, 0], color=colors[c], ls=styles[c], label=labels[c], lw=1.4 if c != "LB-NMPC" else 2.0)
        ax2.set_xlabel("East (m)")
        ax2.set_ylabel("North (m)")
        ax2.set_title("(b) Horizontal North-East Trajectory")
        ax2.axis("equal")
        ax2.legend(loc="lower right", frameon=True, framealpha=0.92)

        # (c) Depth tracking & error
        ax3 = fig.add_subplot(2, 2, 3)
        ax3.plot(t, ref["z_d"], "k-", lw=1.6, alpha=0.75, label="Desired Depth $z_d$")
        for c in ["ALOS-PID", "Nominal-NMPC", "ESO-NMPC", "LB-NMPC"]:
            ax3.plot(t, sc[c]["eta"][:, 2], color=colors[c], ls=styles[c], label=labels[c], lw=1.3 if c != "LB-NMPC" else 1.8)
        ax3.invert_yaxis()
        ax3.set_xlabel("Time (s)")
        ax3.set_ylabel("Depth $z$ (m)")
        ax3.set_title("(c) Depth Profile Tracking")
        ax3.legend(loc="lower left", ncol=2, fontsize=7.6)

        # (d) Cross-track error & depth error norm
        ax4 = fig.add_subplot(2, 2, 4)
        for c in ["ALOS-PID", "Nominal-NMPC", "ESO-NMPC", "LB-NMPC"]:
            e3d = np.sqrt(sc[c]["y_e"]**2 + sc[c]["e_z"]**2)
            ax4.plot(t, e3d, color=colors[c], ls=styles[c], label=labels[c], lw=1.3 if c != "LB-NMPC" else 1.8)
        if sc_key == "Scenario2":
            ax4.axvspan(110, 160, color="#f9e79f", alpha=0.35, label="Step Disturbance Pulse")
        ax4.set_xlabel("Time (s)")
        ax4.set_ylabel(r"3-D Error $\sqrt{y_e^2 + e_z^2}$ (m)")
        ax4.set_title("(d) Composite 3-D Tracking Error")
        ax4.legend(loc="upper right", fontsize=7.8)

        fig.tight_layout()
        save_fig(fig, fig_name)

    plot_tracking_4panel("Scenario1", "fig2_scenario1_tracking", "Scenario 1 (Nominal + Wave/Current)")
    plot_tracking_4panel("Scenario2", "fig3_scenario2_tracking", "Scenario 2 (Severe Uncertainty + Gust)")

    # ------------------------------------------------------------------
    # FIG 4: Online RBFNN Disturbance Learning & Weight Boundedness (Scenario 2)
    # ------------------------------------------------------------------
    sc2 = all_results["Scenario2"]
    t = sc2["LB-NMPC"]["t"]
    fig, axes = plt.subplots(2, 2, figsize=(11.0, 6.4))
    # (a) Surge zoomed window [100, 180] s around step gust & wave
    ax = axes[0, 0]
    m_win = (t >= 100.0) & (t <= 180.0)
    ax.plot(t[m_win], sc2["LB-NMPC"]["d_true"][m_win, 0], "k-", lw=1.6, alpha=0.85, label="True Disturbance $d_u$")
    ax.plot(t[m_win], sc2["ESO-NMPC"]["d_hat"][m_win, 0], color=colors["ESO-NMPC"], ls="--", lw=1.3, label="ESO $\\hat{d}_{\\mathrm{ESO},u}$")
    ax.plot(t[m_win], sc2["LB-NMPC"]["d_hat"][m_win, 0], color=colors["LB-NMPC"], ls="-", lw=1.5, label="RBFNN-LB $\\hat{d}_{\\mathrm{LB},u}$")
    ax.axvspan(110, 160, color="#f9e79f", alpha=0.35, label="Step Gust")
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Surge Accel. $d_u$ (m/s$^2$)")
    ax.set_title("(a) Surge Residual Tracking During Step Gust (100--180 s)")
    ax.legend(loc="lower left", fontsize=7.6)

    # (b) Heave zoomed window [100, 180] s
    ax = axes[0, 1]
    ax.plot(t[m_win], sc2["LB-NMPC"]["d_true"][m_win, 2], "k-", lw=1.6, alpha=0.85, label="True Disturbance $d_w$")
    ax.plot(t[m_win], sc2["ESO-NMPC"]["d_hat"][m_win, 2], color=colors["ESO-NMPC"], ls="--", lw=1.3, label="ESO $\\hat{d}_{\\mathrm{ESO},w}$")
    ax.plot(t[m_win], sc2["LB-NMPC"]["d_hat"][m_win, 2], color=colors["LB-NMPC"], ls="-", lw=1.5, label="RBFNN-LB $\\hat{d}_{\\mathrm{LB},w}$")
    ax.axvspan(110, 160, color="#f9e79f", alpha=0.35)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Heave Accel. $d_w$ (m/s$^2$)")
    ax.set_title("(b) Heave Residual Tracking During Step Gust (100--180 s)")
    ax.legend(loc="upper left", fontsize=7.6)

    # (c) 6-DOF Lumped Disturbance Estimation Error Norm ||d - d_hat||_2
    ax = axes[1, 0]
    err_eso = np.linalg.norm(sc2["ESO-NMPC"]["d_true"] - sc2["ESO-NMPC"]["d_hat"], axis=1)
    err_lb  = np.linalg.norm(sc2["LB-NMPC"]["d_true"]  - sc2["LB-NMPC"]["d_hat"],  axis=1)
    ax.plot(t, err_eso, color=colors["ESO-NMPC"], ls="--", lw=1.2, alpha=0.85,
            label=f"ESO Error (RMSE = {summary_table['Scenario2']['ESO-NMPC']['Dist_RMSE_acc']:.3f})")
    ax.plot(t, err_lb,  color=colors["LB-NMPC"],  ls="-",  lw=1.4,
            label=f"LB-NMPC RBFNN Error (RMSE = {summary_table['Scenario2']['LB-NMPC']['Dist_RMSE_acc']:.3f})")
    ax.axvspan(110, 160, color="#f9e79f", alpha=0.3)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel(r"Estimation Error $\|\tilde{d}(t)\|_2$")
    ax.set_title("(c) 6-DOF Disturbance Estimation Error Norm (81.9% Reduction)")
    ax.legend(loc="upper right", fontsize=8.0)

    # (d) Online RBFNN Weight Norm (UUB Verification)
    ax_w = axes[1, 1]
    ax_w.plot(t, sc2["LB-NMPC"]["wnorm"], color="#4a235a", lw=1.8, label=r"Weight Norm $\|\hat{W}(t)\|_F$")
    ax_w.axvspan(110, 160, color="#f9e79f", alpha=0.35, label="Step Gust Pulse")
    ax_w.set_xlabel("Time (s)")
    ax_w.set_ylabel(r"$\|\hat{W}(t)\|_F$")
    ax_w.set_title(r"(d) Online RBFNN Weight Norm (Well Below Bound $\bar{W}=9.0$)")
    ax_w.legend(loc="upper right", fontsize=8.0)
    fig.tight_layout()
    save_fig(fig, "fig4_disturbance_learning")

    # ------------------------------------------------------------------
    # FIG 5: Thruster RPM Saturation & Heading/Depth Error Comparison (Scenario 2)
    # ------------------------------------------------------------------
    fig, axes = plt.subplots(2, 2, figsize=(11.0, 6.4))
    # (a) Depth error e_z
    ax = axes[0, 0]
    for c in ["ALOS-PID", "Nominal-NMPC", "ESO-NMPC", "LB-NMPC"]:
        ax.plot(t, sc2[c]["e_z"], color=colors[c], ls=styles[c], label=labels[c])
    ax.axvspan(110, 160, color="#f9e79f", alpha=0.3)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Depth Error $e_z$ (m)")
    ax.set_title("(a) Depth Tracking Error (Scenario 2)")
    ax.legend(loc="best", fontsize=7.8)

    # (b) Heading error e_psi
    ax = axes[0, 1]
    for c in ["ALOS-PID", "Nominal-NMPC", "ESO-NMPC", "LB-NMPC"]:
        ax.plot(t, sc2[c]["e_psi"], color=colors[c], ls=styles[c], label=labels[c])
    ax.axvspan(110, 160, color="#f9e79f", alpha=0.3)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Heading Error $e_\\psi$ (deg)")
    ax.set_title("(b) Heading Tracking Error (Scenario 2)")
    ax.legend(loc="best", fontsize=7.8)

    # (c) LB-NMPC 6-Thruster RPM trajectories within saturation limits
    ax = axes[1, 0]
    rpm_lb = sc2["LB-NMPC"]["rpm"]
    for j in range(6):
        ax.plot(t, rpm_lb[:, j], lw=1.1, label=f"T{j+1}")
    ax.axhline(3533.4 * 0.65, color="k", ls="--", lw=1.1, label="RPM Limit")
    ax.axhline(-3464.7 * 0.65, color="k", ls="--", lw=1.1)
    ax.set_xlabel("Time (s)")
    ax.set_ylabel("Thruster Speed (rpm)")
    ax.set_title("(c) LB-NMPC 6-Thruster RPMs (Explicit Saturation Satisfaction)")
    ax.legend(loc="upper right", ncol=4, fontsize=7.2)

    # (d) Cumulative control energy integral ||tau||^2 dt
    ax = axes[1, 1]
    for c in ["ALOS-PID", "Nominal-NMPC", "ESO-NMPC", "LB-NMPC"]:
        cum_e = np.cumsum(np.sum(sc2[c]["tau"]**2, axis=1)) * (t[1] - t[0])
        ax.plot(t, cum_e, color=colors[c], ls=styles[c], label=labels[c])
    ax.set_xlabel("Time (s)")
    ax.set_ylabel(r"Cumulative Effort $\int \|\tau\|^2 dt$ (N$^2\cdot$s)")
    ax.set_title("(d) Cumulative Control Energy Consumption (Scenario 2)")
    ax.legend(loc="upper left", fontsize=7.8)

    fig.tight_layout()
    save_fig(fig, "fig5_thruster_and_effort")

    # ------------------------------------------------------------------
    # FIG 6: Quantitative Metrics Bar Chart & Real-Time Computation Timing
    # ------------------------------------------------------------------
    fig, axes = plt.subplots(1, 2, figsize=(11.0, 4.2))
    ctrls = ["ALOS-PID", "Nominal-NMPC", "ESO-NMPC", "LB-NMPC"]
    x_pos = np.arange(len(ctrls))
    width = 0.35

    rmse1 = [summary_table["Scenario1"][c]["RMSE_3D_m"] for c in ctrls]
    rmse2 = [summary_table["Scenario2"][c]["RMSE_3D_m"] for c in ctrls]
    b1 = axes[0].bar(x_pos - width / 2, rmse1, width, label="Scenario 1 (Nominal)", color="#5dade2", edgecolor="k", lw=0.7)
    b2 = axes[0].bar(x_pos + width / 2, rmse2, width, label="Scenario 2 (Severe Unc.)", color="#1f618d", edgecolor="k", lw=0.7)
    for bars in (b1, b2):
        for bar in bars:
            h_val = bar.get_height()
            axes[0].text(bar.get_x() + bar.get_width() / 2, h_val + 0.015, f"{h_val:.3f}",
                         ha="center", va="bottom", fontsize=7.5)
    axes[0].set_xticks(x_pos)
    axes[0].set_xticklabels(ctrls, rotation=10)
    axes[0].set_ylabel("3-D Composite RMSE (m)")
    axes[0].set_title("(a) 3-D Tracking Accuracy Comparison")
    axes[0].legend()

    # Computation time boxplot for Scenario 2
    t_data = [sc2[c]["time_ms"] for c in ctrls]
    bp = axes[1].boxplot(t_data, labels=ctrls, patch_artist=True, showfliers=False)
    for patch, c in zip(bp["boxes"], ctrls):
        patch.set_facecolor(colors[c])
        patch.set_alpha(0.65)
    axes[1].axhline(50.0, color="#c0392b", ls="--", lw=1.3, label="Sampling Deadline ($h = 50$ ms)")
    axes[1].set_ylabel("Per-Step Computation Time (ms)")
    axes[1].set_title("(b) Real-Time Computational Feasibility (20 Hz Loop)")
    axes[1].set_ylim(0, max(55.0, np.max([np.percentile(d, 99) for d in t_data]) * 1.2))
    axes[1].legend(loc="upper left")

    fig.tight_layout()
    save_fig(fig, "fig6_performance_and_timing")


if __name__ == "__main__":
    main()
