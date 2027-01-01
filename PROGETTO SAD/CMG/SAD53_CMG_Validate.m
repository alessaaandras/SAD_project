%% SAD-53 | CMG ISOLATED VERIFICATION SUITE (STEP CMG.2-3)
% Verifies SAD53_CMG.slx via SAD53_CMG_Testbench.slx in isolation.
% Does NOT modify any maneuver model or global model.
%
% Pre-defined acceptance criteria (defined before running tests):
%   V1 (Geometry & Jacobian):
%      - max |norm(s_i) - 1| < 1e-12, max |s_i . g_i| < 1e-12
%      - norm(h_CMG(0)) < 1e-12 Nms
%      - max ||C_analytic - C_FD||_inf < 1e-9 (central FD, dth = 1e-6 rad)
%      - Simulink plant h_CMG and M_CMG match analytical formulas < 1e-12
%      - Report exact anisotropic directional momentum envelope (no 47/60 Nms isotropic assumption)
%   V2 (Zero Command):
%      - M_cmd = 0, omega = 0 for 10 s -> no NaN/Inf, max|M_CMG|,|theta_dot|,|theta|,|h_CMG| < 1e-12
%   V3 (3-Axis Torque Tracking, open-loop, away from singularities/saturation):
%      - Impulse <= 8 Nms per axis (well below internal 17.32 Nms X/Y elliptic singularity)
%      - At controller update instants t_k = k*Ts_ctrl:
%        max ||M_CMG(t_k) - M_cmd(t_k)|| / ||M_cmd|| < 1e-3 (0.1%)
%      - Momentum-impulse balance ||h_CMG(T) + int(M_CMG dt)|| < 1e-3 Nms
%   V4 (Gimbal Rate Saturation, assumed derived limit 3 rad/s = 45 Nm / 15 Nms):
%      - High torque command triggers saturation: max|theta_dot| >= 2.999 rad/s
%      - Limit never exceeded: max|theta_dot| <= 3.0 + 1e-12 rad/s
%      - Physical torque matches -h0*C(theta)*theta_dot_sat < 1e-12 Nm, no NaN/Inf
%   V5 (Singularity Proximity & Torque Error Monitoring — Diagnostic):
%      - Prolonged -x command (-4 Nm for 7 s, requested 28 Nms > 17.32 Nms internal elliptic singularity)
%      - Singularity approached: min manipulability < 0.05
%      - Damped pseudoinverse keeps |theta_dot| <= 3.0 + 1e-12 rad/s, no NaN/Inf
%      - Quantifies torque tracking error and checks honestly whether SR traps on elliptic singularity
%   V6 (Inertial Angular Momentum Vector Conservation + True/Meas Rate Separation):
%      - Closed-loop rigid body, M_ext = 0, J_B nominal, omega0 != 0, 3-axis 20 s torque profile
%      - Nominal (omega_meas == omega_true):
%        max ||H_N(t) - H_N(0)||_inf < 1e-3 Nms (all 3 components) & rel < 1e-4
%        max ||A_BN*A_BN' - I||_F < 1e-5
%      - Biased omega_meas (omega_meas != omega_true):
%        Inertial momentum vector H_N STILL conserved (< 1e-3 Nms), confirming plant/controller separation
%   V7 (Numerical Convergence with Fixed Controller Sample Time Ts_ctrl = 0.1 s):
%      - Compare dt_sim = 0.1 s vs dt_sim = 0.01 s (and 0.005 s) with cmg.Ts_ctrl = 0.1 s unchanged
%      - ||H_N(t) - H_N(0)||_inf improves by > 100x from dt=0.1 s to dt=0.01 s (and < 1e-7 Nms at dt=0.01 s)
%      - DCM orthogonality error improves to < 1e-9 at dt=0.01 s

clear; clc;

scriptDir = fileparts(mfilename('fullpath'));
repoDir   = fileparts(fileparts(scriptDir));
cacheDir  = fullfile(repoDir, '.runtime', 'cmg23_run', 'cache');
if ~exist(cacheDir, 'dir'); mkdir(cacheDir); end

oldFileGen = Simulink.fileGenControl('getConfig');
Simulink.fileGenControl('set', 'CacheFolder', cacheDir, 'CodeGenFolder', cacheDir, 'createDir', true);
cleanupCache = onCleanup(@() Simulink.fileGenControl('setConfig', 'config', oldFileGen)); %#ok<NASGU>

addpath(scriptDir);
cleanupPath = onCleanup(@() rmpath(scriptDir)); %#ok<NASGU>

% Load nominal parameters into base workspace for Simulink
run(fullfile(scriptDir, 'SAD53_CMG_Init.m'));
assignin('base', 'J_B', J_B);
assignin('base', 'Jinv_B', Jinv_B);
assignin('base', 'cmg', cmg);
assignin('base', 'cmg_tb', cmg_tb);
tbName = 'SAD53_CMG_Testbench';
load_system(fullfile(scriptDir, [tbName '.slx']));
cleanupMdl = onCleanup(@() close_system(tbName, 0)); %#ok<NASGU>

results = struct();

%% ========================================================================
%  V1. GEOMETRY, ANALYTICAL JACOBIAN VS FINITE DIFFERENCES & ENVELOPE
%% ========================================================================
fprintf('\n=== V1: GEOMETRY, JACOBIAN & ANISOTROPIC ENVELOPE ===\n');
beta = cmg.beta;
h0   = cmg.h0;
cb   = cos(beta);
sb   = sin(beta);

g_axes = [ sb,   0, -sb,   0;
            0,  sb,   0, -sb;
           cb,  cb,  cb,  cb];

rng(53, 'twister');
nSamples = 200;
thetas = -pi + 2*pi*rand(4, nSamples);
thetas(:, 1) = zeros(4, 1);

maxNormErr = 0;
maxOrthErr = 0;
maxJacErr  = 0;
dth = 1e-6;

for k = 1:nSamples
    th = thetas(:, k);
    [S, C] = cmg_pyramid_eval(th, beta);
    for i = 1:4
        maxNormErr = max(maxNormErr, abs(norm(S(:, i)) - 1));
        maxOrthErr = max(maxOrthErr, abs(dot(S(:, i), g_axes(:, i))));
    end
    C_fd = zeros(3, 4);
    for i = 1:4
        e_i = zeros(4, 1); e_i(i) = dth;
        [Sp, ~] = cmg_pyramid_eval(th + e_i, beta);
        [Sm, ~] = cmg_pyramid_eval(th - e_i, beta);
        C_fd(:, i) = (Sp(:, i) - Sm(:, i)) / (2 * dth);
    end
    maxJacErr = max(maxJacErr, max(abs(C(:) - C_fd(:))));
end
[S0, C0] = cmg_pyramid_eval(zeros(4, 1), beta);
h0_zero = norm(h0 * S0 * ones(4, 1));

% Exact directional momentum capacity: h_max(u) = sum_i h0 * sqrt(1 - (u.g_i)^2)
h_max_dir = @(u) sum(h0 * sqrt(max(0, 1 - ((u(:)/norm(u))' * g_axes).^2)));
h_env_x    = h_max_dir([1; 0; 0]);
h_env_y    = h_max_dir([0; 1; 0]);
h_env_z    = h_max_dir([0; 0; 1]);
h_env_xy   = h_max_dir([1; 1; 0]);
h_env_xyz  = h_max_dir([1; 1; 1]);
h_env_g1   = h_max_dir(g_axes(:, 1));

fprintf('  beta = %.6f deg | m0 = sqrt(det(C0*C0'')) = %.6f\n', rad2deg(beta), sqrt(det(C0*C0')));
fprintf('  max |norm(s_i)-1| = %.3e | max |s_i.g_i| = %.3e | ||h(0)|| = %.3e Nms\n', maxNormErr, maxOrthErr, h0_zero);
fprintf('  max ||C_an - C_FD||_inf (200 configs, dth=1e-6) = %.3e\n', maxJacErr);
fprintf('  Directional envelope [Nms]: +x=%.3f, +y=%.3f, +z=%.3f, [1,1,0]=%.3f, [1,1,1]=%.3f, g1=%.3f\n', ...
    h_env_x, h_env_y, h_env_z, h_env_xy, h_env_xyz, h_env_g1);

% Also verify Simulink plant consistency on a dynamic 3-axis run
cmg_tb.dt_sim           = 0.1;
cmg_tb.tEnd             = 4.0;
cmg_tb.plant_enable     = 0;
cmg_tb.omega_true_const = [0.03; -0.02; 0.015];
cmg_tb.omega_meas_const = [0.03; -0.02; 0.015];
t_vec = (0:cmg.Ts_ctrl:cmg_tb.tEnd)';
cmg_tb.M_cmd_ts = timeseries(repmat([1.5, -1.0, 1.2], numel(t_vec), 1), t_vec);
assignin('base', 'cmg', cmg); assignin('base', 'cmg_tb', cmg_tb);
outV1 = sim(tbName);

maxHSimErr = 0;
maxMSimErr = 0;
th_sim   = squeeze_ts(outV1.theta_ts, 4);
td_sim   = squeeze_ts(outV1.theta_dot_ts, 4);
h_sim    = squeeze_ts(outV1.h_CMG_ts, 3);
M_sim    = squeeze_ts(outV1.M_CMG_ts, 3);
wt_sim   = squeeze_ts(outV1.omega_true_ts, 3);
for k = 1:size(th_sim, 2)
    [Sk, Ck] = cmg_pyramid_eval(th_sim(:, k), beta);
    hk_ref = h0 * Sk * ones(4, 1);
    Mk_ref = -h0 * Ck * td_sim(:, k) - cross(wt_sim(:, k), hk_ref);
    maxHSimErr = max(maxHSimErr, norm(h_sim(:, k) - hk_ref));
    maxMSimErr = max(maxMSimErr, norm(M_sim(:, k) - Mk_ref));
end
fprintf('  Simulink vs analytical: max||h_err|| = %.3e Nms, max||M_err|| = %.3e Nm\n', maxHSimErr, maxMSimErr);
results.V1_pass = (maxNormErr < 1e-12) && (maxOrthErr < 1e-12) && (h0_zero < 1e-12) && ...
                  (maxJacErr < 1e-9) && (maxHSimErr < 1e-12) && (maxMSimErr < 1e-12);
fprintf('  -> V1 STATUS: %s\n', pass_str(results.V1_pass));

%% ========================================================================
%  V2. ZERO COMMAND TEST
%% ========================================================================
fprintf('\n=== V2: ZERO COMMAND ===\n');
cmg_tb.dt_sim           = 0.1;
cmg_tb.tEnd             = 10.0;
cmg_tb.plant_enable     = 0;
cmg_tb.omega_true_const = zeros(3, 1);
cmg_tb.omega_meas_const = zeros(3, 1);
t_vec = (0:cmg.Ts_ctrl:cmg_tb.tEnd)';
cmg_tb.M_cmd_ts = timeseries(zeros(numel(t_vec), 3), t_vec);
assignin('base', 'cmg_tb', cmg_tb);
outV2 = sim(tbName);

M2  = squeeze_ts(outV2.M_CMG_ts, 3);
h2  = squeeze_ts(outV2.h_CMG_ts, 3);
th2 = squeeze_ts(outV2.theta_ts, 4);
td2 = squeeze_ts(outV2.theta_dot_ts, 4);
noNan2 = all(isfinite([M2(:); h2(:); th2(:); td2(:)]));
v2_maxM  = max(vecnorm(M2));
v2_maxH  = max(vecnorm(h2));
v2_maxTh = max(abs(th2(:)));
v2_maxTd = max(abs(td2(:)));
results.V2_pass = noNan2 && (v2_maxM < 1e-12) && (v2_maxH < 1e-12) && (v2_maxTh < 1e-12) && (v2_maxTd < 1e-12);
fprintf('  max||M||=%.3e Nm, max||h||=%.3e Nms, max|theta|=%.3e rad, max|tdot|=%.3e rad/s\n', ...
    v2_maxM, v2_maxH, v2_maxTh, v2_maxTd);
fprintf('  -> V2 STATUS: %s\n', pass_str(results.V2_pass));

%% ========================================================================
%  V3. 3-AXIS TORQUE TRACKING (OPEN-LOOP, WITHIN SINGULARITY-FREE REGION)
%% ========================================================================
fprintf('\n=== V3: 3-AXIS TORQUE TRACKING ===\n');
axesCmd = {
    '+X (2.0 Nm, 4s -> 8 Nms)',   [2.0,  0.0,  0.0], 4.0;
    '+Y (2.0 Nm, 4s -> 8 Nms)',   [0.0,  2.0,  0.0], 4.0;
    '+Z (2.0 Nm, 4s -> 8 Nms)',   [0.0,  0.0,  2.0], 4.0;
    '3-Axis [1.5,-1.0,1.2] 3s',   [1.5, -1.0,  1.2], 3.0;
};
v3_allPass = true;
for c = 1:size(axesCmd, 1)
    lbl  = axesCmd{c, 1};
    mvec = axesCmd{c, 2};
    dur  = axesCmd{c, 3};
    % Integrate plant at dt_sim = 0.01 s (Ts_ctrl = 0.1 s unchanged) to avoid
    % sawtooth aliasing in momentum-impulse quadrature and measure inter-sample droop
    cmg_tb.dt_sim           = 0.01;
    cmg_tb.tEnd             = dur;
    cmg_tb.plant_enable     = 0;
    cmg_tb.omega_true_const = zeros(3, 1);
    cmg_tb.omega_meas_const = zeros(3, 1);
    t_vec = (0:cmg.Ts_ctrl:dur)';
    cmg_tb.M_cmd_ts = timeseries(repmat(mvec, numel(t_vec), 1), t_vec);
    assignin('base', 'cmg_tb', cmg_tb);
    outV3 = sim(tbName);

    t3   = outV3.M_CMG_ts.Time;
    M3   = squeeze_ts(outV3.M_CMG_ts, 3);
    Mc3  = squeeze_ts(outV3.M_cmd_ts, 3);
    h3   = squeeze_ts(outV3.h_CMG_ts, 3);
    td3  = squeeze_ts(outV3.theta_dot_ts, 4);
    m3   = outV3.manip_ts.Data(:);

    % Tracking error at controller update instants t_k = k * Ts_ctrl
    idxCtrl    = 1:10:numel(t3);
    relErrCtrl = max(vecnorm(M3(:, idxCtrl) - Mc3(:, idxCtrl))) / norm(mvec);
    % Worst-case inter-sample tracking error (due to 10 Hz ZOH hold on theta_dot)
    relErrAll  = max(vecnorm(M3 - Mc3)) / norm(mvec);
    % Piecewise quadrature on each smooth ZOH interval [t_k, t_{k+1}) to avoid
    % straddling the jump discontinuity of M_CMG(t) at controller updates t_k
    th3 = squeeze_ts(outV3.theta_ts, 4);
    nSub = round(cmg.Ts_ctrl / cmg_tb.dt_sim);
    nSeg = (numel(t3) - 1) / nSub;
    h_int_pw = zeros(3, 1);
    for seg = 1:nSeg
        i0 = (seg - 1) * nSub + 1;
        i1 = seg * nSub + 1;
        % Use pre-jump left limit M(t_{k+1}^-) = -h0 * C(theta(t_{k+1})) * theta_dot(t_k)
        % Note: td3 is logged at discrete controller rate Ts_ctrl (index seg = k+1)
        [~, C_end] = cmg_pyramid_eval(th3(:, i1), beta);
        M_seg = [M3(:, i0:(i1-1)), -h0 * C_end * td3(:, seg)];
        h_int_pw = h_int_pw - trapz(t3(i0:i1), M_seg, 2);
    end
    balErr = norm(h3(:, end) - h_int_pw);
    ok = all(isfinite(M3(:))) && (relErrCtrl < 1e-3) && (balErr < 1e-3);
    v3_allPass = v3_allPass && ok;
    fprintf('  %-26s: ctrl_rel_err=%.3e, intersample_err=%.3e, final||h||=%.3f Nms, int_bal=%.3e Nms, max|tdot|=%.3f rad/s, min_m=%.3f -> %s\n', ...
        lbl, relErrCtrl, relErrAll, norm(h3(:, end)), balErr, max(abs(td3(:))), min(m3), pass_str(ok));
end
results.V3_pass = v3_allPass;
fprintf('  -> V3 STATUS: %s\n', pass_str(results.V3_pass));

%% ========================================================================
%  V4. GIMBAL RATE SATURATION (ASSUMED DERIVED LIMIT 3 RAD/S)
%% ========================================================================
fprintf('\n=== V4: GIMBAL RATE SATURATION ===\n');
cmg_tb.dt_sim           = 0.1;
cmg_tb.tEnd             = 1.0;
cmg_tb.plant_enable     = 0;
cmg_tb.omega_true_const = zeros(3, 1);
cmg_tb.omega_meas_const = zeros(3, 1);
t_vec = (0:cmg.Ts_ctrl:cmg_tb.tEnd)';
cmg_tb.M_cmd_ts = timeseries(repmat([80.0, 0.0, 0.0], numel(t_vec), 1), t_vec);
assignin('base', 'cmg_tb', cmg_tb);
outV4 = sim(tbName);

M4  = squeeze_ts(outV4.M_CMG_ts, 3);
th4 = squeeze_ts(outV4.theta_ts, 4);
td4 = squeeze_ts(outV4.theta_dot_ts, 4);
maxTd4 = max(abs(td4(:)));
maxPhysErr4 = 0;
for k = 1:size(th4, 2)
    [~, Ck] = cmg_pyramid_eval(th4(:, k), beta);
    maxPhysErr4 = max(maxPhysErr4, norm(M4(:, k) - (-h0 * Ck * td4(:, k))));
end
results.V4_pass = all(isfinite([M4(:); td4(:)])) && (maxTd4 >= 2.999) && ...
                  (maxTd4 <= cmg.theta_dot_max + 1e-12) && (maxPhysErr4 < 1e-12);
fprintf('  M_cmd=[80,0,0] Nm -> max|theta_dot|=%.6f rad/s (limit=%.2f), max||M_CMG||=%.3f Nm, phys_err=%.3e Nm\n', ...
    maxTd4, cmg.theta_dot_max, max(vecnorm(M4)), maxPhysErr4);
fprintf('  -> V4 STATUS: %s\n', pass_str(results.V4_pass));

%% ========================================================================
%  V5. SINGULARITY PROXIMITY & TORQUE ERROR MONITORING (INTERNAL ELLIPTIC)
%% ========================================================================
fprintf('\n=== V5: SINGULARITY PROXIMITY (INTERNAL ELLIPTIC ALONG +X) ===\n');
% M_cmd = [-4, 0, 0] Nm drives h_CMG along +x toward internal elliptic 1H singularity at h_x = 17.3205 Nms
cmg_tb.dt_sim           = 0.1;
cmg_tb.tEnd             = 7.0;
cmg_tb.plant_enable     = 0;
cmg_tb.omega_true_const = zeros(3, 1);
cmg_tb.omega_meas_const = zeros(3, 1);
t_vec = (0:cmg.Ts_ctrl:cmg_tb.tEnd)';
cmg_tb.M_cmd_ts = timeseries(repmat([-4.0, 0.0, 0.0], numel(t_vec), 1), t_vec);
assignin('base', 'cmg_tb', cmg_tb);
outV5 = sim(tbName);

t5   = outV5.M_CMG_ts.Time;
M5   = squeeze_ts(outV5.M_CMG_ts, 3);
Mc5  = squeeze_ts(outV5.M_cmd_ts, 3);
h5   = squeeze_ts(outV5.h_CMG_ts, 3);
th5  = squeeze_ts(outV5.theta_ts, 4);
td5  = squeeze_ts(outV5.theta_dot_ts, 4);
m5   = outV5.manip_ts.Data(:);

err5 = vecnorm(M5 - Mc5);
[minManip5, idxMinM] = min(m5);
maxTd5 = max(abs(td5(:)));
results.V5_pass = all(isfinite([M5(:); td5(:); m5(:)])) && (minManip5 < 0.05) && ...
                  (maxTd5 <= cmg.theta_dot_max + 1e-12);
fprintf('  min manipulability = %.4e at t = %.1f s | h_x(end) = %.4f Nms (theory 1H sing = %.4f Nms)\n', ...
    minManip5, t5(idxMinM), h5(1, end), 2*cb*h0);
fprintf('  theta(end) [deg] = [%.2f, %.2f, %.2f, %.2f]\n', rad2deg(th5(:, end)));
fprintf('  max|theta_dot| = %.4f rad/s (bounded) | max||M_err|| = %.4f Nm | final||M_err|| = %.4f Nm\n', ...
    maxTd5, max(err5), err5(end));
fprintf('  NOTE: Simple damped pseudoinverse avoids numerical blow-up, but TRAPS at internal elliptic singularity (open limitation).\n');
fprintf('  -> V5 STATUS (boundedness & monitoring): %s\n', pass_str(results.V5_pass));

%% ========================================================================
%  V6. FULL INERTIAL ANGULAR MOMENTUM VECTOR CONSERVATION + RATE SEPARATION
%% ========================================================================
fprintf('\n=== V6: INERTIAL MOMENTUM VECTOR CONSERVATION & RATE SEPARATION ===\n');
cmg_tb.dt_sim          = 0.1;
cmg_tb.tEnd            = 20.0;
cmg_tb.plant_enable    = 1;
cmg_tb.omega0_B        = [0.02; -0.015; 0.01];
cmg_tb.A0              = [0 0 -1; 0 1 0; 1 0 0];
cmg_tb.omega_meas_bias = zeros(3, 1);

% Multi-axis profile (reversal keeps cluster away from singularity while exercising 3D coupling)
t6_in = (0:cmg.Ts_ctrl:cmg_tb.tEnd)';
M6_in = zeros(numel(t6_in), 3);
for k = 1:numel(t6_in)
    tk = t6_in(k);
    if tk < 5.0
        M6_in(k, :) = [ 1.5, -1.0,  1.2];
    elseif tk < 10.0
        M6_in(k, :) = [-1.0,  1.5, -0.8];
    elseif tk < 15.0
        M6_in(k, :) = [-1.2, -0.6,  1.0];
    else
        M6_in(k, :) = [ 0.7,  0.1, -1.4];
    end
end
cmg_tb.M_cmd_ts = timeseries(M6_in, t6_in);
assignin('base', 'cmg_tb', cmg_tb);
outV6_nom = sim(tbName);

[hVecErr_nom, hRelErr_nom, hNormErr_nom, dcmErr_nom, H0_N] = eval_conservation(outV6_nom);
fprintf('  Nominal (omega_meas == omega_true), dt_sim = 0.1 s:\n');
fprintf('    H_N(0) = [%.4f, %.4f, %.4f] Nms (||H_N(0)|| = %.4f Nms)\n', H0_N(1), H0_N(2), H0_N(3), norm(H0_N));
fprintf('    max |H_N(t)-H_N(0)| per component = [%.3e, %.3e, %.3e] Nms\n', hVecErr_nom(1), hVecErr_nom(2), hVecErr_nom(3));
fprintf('    max ||H_N(t)-H_N(0)||_inf = %.3e Nms (rel = %.3e) | ||H|| drift = %.3e Nms | DCM ortho = %.3e\n', ...
    max(hVecErr_nom), hRelErr_nom, hNormErr_nom, dcmErr_nom);

% Rate separation check: inject bias ONLY in omega_meas_B
cmg_tb.omega_meas_bias = [0.005; -0.005; 0.005];
assignin('base', 'cmg_tb', cmg_tb);
outV6_bias = sim(tbName);
[hVecErr_bias, hRelErr_bias, ~, dcmErr_bias, ~] = eval_conservation(outV6_bias);
M6_nom  = squeeze_ts(outV6_nom.M_CMG_ts, 3);
M6_bias = squeeze_ts(outV6_bias.M_CMG_ts, 3);
w_sep_diff = max(vecnorm(squeeze_ts(outV6_bias.omega_meas_ts, 3) - squeeze_ts(outV6_bias.omega_true_ts, 3)));
M_bias_diff = max(vecnorm(M6_bias - M6_nom));
fprintf('  Rate separation test (omega_meas_bias = [5,-5,5] mrad/s):\n');
fprintf('    max||omega_meas - omega_true|| = %.4e rad/s | max||M_CMG_bias - M_CMG_nom|| = %.4e Nm\n', w_sep_diff, M_bias_diff);
fprintf('    max ||H_N(t)-H_N(0)||_inf (biased) = %.3e Nms (rel = %.3e) | DCM ortho = %.3e\n', ...
    max(hVecErr_bias), hRelErr_bias, dcmErr_bias);

results.V6_pass = (max(hVecErr_nom) < 1e-3) && (hRelErr_nom < 1e-4) && (dcmErr_nom < 1e-5) && ...
                  (max(hVecErr_bias) < 1e-3) && (w_sep_diff > 1e-3) && (M_bias_diff > 1e-4);
fprintf('  -> V6 STATUS: %s\n', pass_str(results.V6_pass));

%% ========================================================================
%  V7. NUMERICAL CONVERGENCE (FIXED Ts_ctrl = 0.1 s, SMALLER dt_sim)
%% ========================================================================
fprintf('\n=== V7: NUMERICAL CONVERGENCE (Ts_ctrl = 0.1 s FIXED) ===\n');
cmg_tb.omega_meas_bias = zeros(3, 1);

% dt_sim = 0.01 s (10x finer than controller Ts_ctrl = 0.1 s)
cmg_tb.dt_sim = 0.01;
assignin('base', 'cmg_tb', cmg_tb);
outV7_001 = sim(tbName);
[hVecErr_001, hRelErr_001, ~, dcmErr_001, ~] = eval_conservation(outV7_001);

% dt_sim = 0.005 s (20x finer, reference for trajectory convergence)
cmg_tb.dt_sim = 0.005;
assignin('base', 'cmg_tb', cmg_tb);
outV7_0005 = sim(tbName);
[hVecErr_0005, hRelErr_0005, ~, dcmErr_0005, ~] = eval_conservation(outV7_0005);

% Compare trajectories on common 0.1 s controller grid
idx_001  = 1:10:numel(outV7_001.omega_true_ts.Time);
idx_0005 = 1:20:numel(outV7_0005.omega_true_ts.Time);

w_01   = squeeze_ts(outV6_nom.omega_true_ts, 3);
w_001  = squeeze_ts(outV7_001.omega_true_ts, 3);  w_001  = w_001(:, idx_001);
w_0005 = squeeze_ts(outV7_0005.omega_true_ts, 3); w_0005 = w_0005(:, idx_0005);

th_01   = squeeze_ts(outV6_nom.theta_ts, 4);
th_001  = squeeze_ts(outV7_001.theta_ts, 4);  th_001  = th_001(:, idx_001);
th_0005 = squeeze_ts(outV7_0005.theta_ts, 4); th_0005 = th_0005(:, idx_0005);

improvRatio = max(hVecErr_nom) / max(hVecErr_001);
wDiff_01_0005  = max(vecnorm(w_01 - w_0005));
wDiff_001_0005 = max(vecnorm(w_001 - w_0005));
thDiff_01_0005  = max(vecnorm(th_01 - th_0005));
thDiff_001_0005 = max(vecnorm(th_001 - th_0005));

fprintf('  dt_sim = 0.100 s: max||dH_N||_inf = %.3e Nms | DCM ortho = %.3e | max||dw|| vs 0.005s = %.3e rad/s | max||dth|| = %.3e rad\n', ...
    max(hVecErr_nom), dcmErr_nom, wDiff_01_0005, thDiff_01_0005);
fprintf('  dt_sim = 0.010 s: max||dH_N||_inf = %.3e Nms | DCM ortho = %.3e | max||dw|| vs 0.005s = %.3e rad/s | max||dth|| = %.3e rad\n', ...
    max(hVecErr_001), dcmErr_001, wDiff_001_0005, thDiff_001_0005);
fprintf('  dt_sim = 0.005 s: max||dH_N||_inf = %.3e Nms | DCM ortho = %.3e\n', ...
    max(hVecErr_0005), dcmErr_0005);
fprintf('  Conservation improvement (0.1 s -> 0.01 s): %.1fx\n', improvRatio);

results.V7_pass = (improvRatio > 100) && (max(hVecErr_001) < 1e-7) && ...
                  (dcmErr_001 < 1e-9) && (wDiff_001_0005 < wDiff_01_0005);
fprintf('  -> V7 STATUS: %s\n', pass_str(results.V7_pass));

%% ========================================================================
%  OVERALL SUMMARY
%% ========================================================================
fprintf('\n================ ISOLATED VERIFICATION SUMMARY ================\n');
fields = fieldnames(results);
for k = 1:numel(fields)
    fprintf('  %-10s : %s\n', fields{k}, pass_str(results.(fields{k})));
end

%% ========================================================================
%  LOCAL HELPER FUNCTIONS
%% ========================================================================
function [S, C] = cmg_pyramid_eval(th, beta)
cb = cos(beta); sb = sin(beta);
s1 = sin(th(1)); c1 = cos(th(1));
s2 = sin(th(2)); c2 = cos(th(2));
s3 = sin(th(3)); c3 = cos(th(3));
s4 = sin(th(4)); c4 = cos(th(4));

S = [ -cb*s1,  -c2,     cb*s3,   c4;
       c1,     -cb*s2, -c3,      cb*s4;
       sb*s1,   sb*s2,  sb*s3,   sb*s4 ];

C = [ -cb*c1,   s2,     cb*c3,  -s4;
      -s1,     -cb*c2,  s3,      cb*c4;
       sb*c1,   sb*c2,  sb*c3,   sb*c4 ];
end

function M = squeeze_ts(ts, nDim)
d = ts.Data;
if ndims(d) == 3
    % [nDim x 1 x N] or [1 x nDim x N]
    d = squeeze(d);
end
if size(d, 1) == nDim
    M = d;
elseif size(d, 2) == nDim
    M = d';
else
    error('Unexpected timeseries data size for nDim=%d: [%s]', nDim, num2str(size(d)));
end
end

function [vecErr, relErr, normErr, dcmOrthoErr, H0] = eval_conservation(simOut)
HN = squeeze_ts(simOut.H_N_ts, 3);
H0 = HN(:, 1);
dH = HN - H0;
vecErr  = max(abs(dH), [], 2);
relErr  = max(vecnorm(dH)) / max(norm(H0), eps);
normErr = max(abs(vecnorm(HN) - norm(H0)));

A_data = simOut.A_BN_ts.Data; % [3 x 3 x N]
dcmOrthoErr = 0;
for k = 1:size(A_data, 3)
    Ak = A_data(:, :, k);
    dcmOrthoErr = max(dcmOrthoErr, norm(Ak * Ak' - eye(3), 'fro'));
end
end

function s = pass_str(flag)
if flag; s = 'PASS'; else; s = 'FAIL'; end
end
