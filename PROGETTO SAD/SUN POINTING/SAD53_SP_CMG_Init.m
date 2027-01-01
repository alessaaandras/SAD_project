%% SAD-53 | SUN POINTING + CMG INTEGRATED INITIALIZATION (CMG.6)
% Coordinates official environment/orbit initialization (SAD53_MAIN_SCRIPT.m),
% original Sun Pointing initialization (SAD53_SP_Init.m), and validated CMG
% cluster initialization (SAD53_CMG_Init.m) without modifying any original file.
%
% Preserved Sun Pointing & CMG nominal configuration:
%   - wn = 0.1 rad/s, zeta = 1 (original SP tuning, NOT Slew wn = 0.075)
%   - Ts_SP = 0.1 s, cmg.Ts_ctrl = 0.1 s, nominal dt = 0.1 s
%   - Full orbital period: tEnd = ceil(T/dt)*dt >= T (~5922 s)
%   - Original reference attitude A_DN(t), sunN(t), and desired rate omega_ref_D
%   - Ideal angular velocity measurement explicitly declared:
%       omega_meas_B = omega_true_B (kept on separate CMG ports)
%   - Validated 4x Airbus CMG 15-45 S pyramid (h0 = 15 N*m*s, beta = acos(1/sqrt(3)),
%     theta0 = zeros(4,1), theta_dot_max = 3.0 rad/s derived, lambda0 = 0.01, alpha = 10)
%   - Frame: Body frame B, DCM convention N -> B; SI units throughout.

spDir      = fileparts(mfilename('fullpath'));
projectDir = fileparts(spDir);
cmgDir     = fullfile(projectDir, 'CMG');
funcDir    = fullfile(projectDir, 'functions');

% Explicit operational paths only (no genpath, no savepath)
addpath(funcDir);
addpath(cmgDir);

%% 1. Official orbit & environmental disturbance inputs (J2 + IGRF-14)
% Generates rN_ts, vN_ts, BN_ts, m_res_B, mu, RE, omegaSun, epsilon, etc.
figsBefore = findall(0, 'Type', 'figure');
run(fullfile(projectDir, 'SAD53_MAIN_SCRIPT.m'));
figsAfter = findall(0, 'Type', 'figure');
newFigs = setdiff(figsAfter, figsBefore);
if ~isempty(newFigs)
    close(newFigs);
end

%% 2. Original Sun Pointing initialization (preserves wn=0.1, zeta=1, Ts_SP=0.1, A_DN_ts)
run(fullfile(spDir, 'SAD53_SP_Init.m'));

%% 3. Validated CMG cluster initialization (defines cmg struct; zero collisions)
run(fullfile(cmgDir, 'SAD53_CMG_Init.m'));

%% 4. Configuration integrity assertions
assert(norm(I - J_B, 'fro') < 1e-12, 'Inertia mismatch between SP and CMG init.');
assert(abs(wn - 0.1) < 1e-15 && abs(zeta - 1.0) < 1e-15, ...
    'Original Sun Pointing gains (wn=0.1, zeta=1) must remain unchanged.');
assert(abs(Ts_SP - 0.1) < 1e-15 && abs(cmg.Ts_ctrl - 0.1) < 1e-15, ...
    'Controller/steering sample times must remain 0.1 s.');
assert(abs(dt - 0.1) < 1e-15 && tEnd >= T, ...
    'Nominal step dt=0.1 s and full-orbit duration tEnd >= T required.');

%% 5. Nominal defaults (zero external disturbances; caller overrides for SP-CMG.2/4/5)
A0                 = A_DN(:, :, 1);
omega0_B           = zeros(3, 1);
w0                 = omega0_B;
control_enable     = 1;
disturbance_enable = 0;

fprintf('SAD53_SP_CMG_Init ready | T=%.2f s, tEnd=%.1f s | wn=%.2f, zeta=%.1f | Ts_SP=%.2f s, Ts_CMG=%.2f s, dt=%.2f s | ctrl=%d, dist=%d\n', ...
    T, tEnd, wn, zeta, Ts_SP, cmg.Ts_ctrl, dt, control_enable, disturbance_enable);
