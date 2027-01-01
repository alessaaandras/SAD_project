%% SAD-53 | SLEW-CMG ISOLATED VALIDATION SUITE (STEP CMG.4)
% Compares ideal Slew (SAD53_Slew_Testbench.slx) vs integrated Slew-CMG
% (SAD53_Slew_CMG_Testbench.slx) under identical nominal conditions (T1-T6).
% Does NOT modify any original model, gains, steering law, or initial state.

clear; clc; close all;

slewDir    = fileparts(mfilename('fullpath'));
projectDir = fileparts(slewDir);
repoDir    = fileparts(projectDir);
cmgDir     = fullfile(projectDir, 'CMG');
funcDir    = fullfile(projectDir, 'functions');
outDir     = fullfile(repoDir, '.runtime', 'cmg4_run');
cacheDir   = fullfile(outDir, 'cache');
if ~exist(cacheDir, 'dir'); mkdir(cacheDir); end

% Keep cache/codegen isolated outside tracked directories
oldFileGen = Simulink.fileGenControl('getConfig');
Simulink.fileGenControl('set', 'CacheFolder', cacheDir, 'CodeGenFolder', cacheDir, 'createDir', true);
cleanupCache = onCleanup(@() Simulink.fileGenControl('setConfig', 'config', oldFileGen)); %#ok<NASGU>

addpath(funcDir);
addpath(cmgDir);
addpath(slewDir);
cleanupPath = onCleanup(@() rmpath(slewDir, cmgDir, funcDir)); %#ok<NASGU>

% Suppress interactive figure popups in batch mode
if ~usejava('desktop')
    set(0, 'DefaultFigureVisible', 'off');
end

%% 0. Nominal Coordinated Initialization (Zero Disturbances, 90 deg Y Slew)
run(fullfile(slewDir, 'SAD53_Slew_CMG_Init.m'));

% Push required variables explicitly to base workspace for Simulink
baseVars = {'J_B','Jinv_B','I','A0','A_ref','omega0_B','w0','omega_ref_B', ...
            'dt','tEnd','M_ext_B','wn','zeta','Kp','Kd','Ts_slew', ...
            'control_enable','disturbance_enable','cmg', ...
            'mu','RE','omegaSun','epsilon','m_res_B','rN_ts','BN_ts'};
for k = 1:numel(baseVars)
    assignin('base', baseVars{k}, eval(baseVars{k}));
end

% Slew acceptance thresholds (unchanged from SAD53_Slew_Validate.m)
theta_tol = 0.5;     % [deg]
omega_tol = 1e-3;    % [rad/s]
H_abs_tol = 1e-3;    % [Nms] per-component absolute conservation tolerance

status = struct();

%% ========================================================================
%  T1 — IDEAL SLEW REFERENCE (SAD53_Slew_Testbench.slx, UNMODIFIED)
%% ========================================================================
fprintf('\n================ T1: IDEAL SLEW REFERENCE ================\n');
idealMdl = 'SAD53_Slew_Testbench';
load_system(fullfile(slewDir, [idealMdl '.slx']));
cleanupIdeal = onCleanup(@() close_system(idealMdl, 0)); %#ok<NASGU>

outIdeal = sim(idealMdl, 'ReturnWorkspaceOutputs', 'on');
resIdeal = analyze_slew_run(outIdeal, A_ref, J_B, theta_tol, omega_tol);
status.T1 = resIdeal.perf_pass;

fprintf('  Initial attitude error : %.6f deg\n', resIdeal.theta_err(1));
fprintf('  Final attitude error   : %.6f deg (limit <= %.2f deg)\n', resIdeal.theta_err(end), theta_tol);
fprintf('  Final angular rate     : %.6e rad/s (limit <= %.1e rad/s)\n', resIdeal.omega_norm(end), omega_tol);
fprintf('  Peak angular rate      : %.6f rad/s\n', resIdeal.peak_omega);
fprintf('  Peak torque (ideal)    : %.6f Nm\n', resIdeal.peak_M_cmd);
fprintf('  Peak ||J_B * omega_B|| : %.6f Nms (Y component peak = %.6f Nms)\n', ...
    resIdeal.peak_Hsc_norm, resIdeal.peak_Hsc_y);
fprintf('  Settling time          : %.2f s\n', resIdeal.t_settle);
fprintf('  -> T1 STATUS: %s\n', status_str(status.T1));

%% ========================================================================
%  T2 — SLEW-CMG INTEGRATION CHECK (dt = 0.1 s, Ts_slew = Ts_cmg = 0.1 s)
%% ========================================================================
fprintf('\n================ T2: INTEGRATION VERIFICATION ================\n');
cmgMdl = 'SAD53_Slew_CMG_Testbench';
load_system(fullfile(slewDir, [cmgMdl '.slx']));
cleanupCmg = onCleanup(@() close_system(cmgMdl, 0)); %#ok<NASGU>

assignin('base', 'dt', 0.1);
outCmg01 = sim(cmgMdl, 'ReturnWorkspaceOutputs', 'on');
resCmg01 = analyze_slew_cmg_run(outCmg01, A_ref, J_B, cmg, theta_tol, omega_tol);

% Verify plant equation consistency M_CMG = -h0*C(theta)*theta_dot - omega x h_CMG
maxPlantRes = check_cmg_plant_consistency(resCmg01, cmg);

% Verify closed-loop coupling: verify state and controller command respond to CMG torque
wDiffVsIdeal = max(vecnorm(resCmg01.w - resIdeal.w));
McmdDiffVsIdeal = max(vecnorm(resCmg01.M_cmd - resIdeal.M_cmd));

dimsOK = (size(resCmg01.A, 1) == 3 && size(resCmg01.A, 2) == 3) && ...
         (size(resCmg01.w, 1) == 3) && (size(resCmg01.M_cmd, 1) == 3) && ...
         (size(resCmg01.M_cmg, 1) == 3) && (size(resCmg01.h_cmg, 1) == 3) && ...
         (size(resCmg01.theta, 1) == 4) && (size(resCmg01.theta_dot, 1) == 4);
finiteOK = resCmg01.all_finite;
rateLimOK = resCmg01.max_abs_tdot <= (cmg.theta_dot_max + 1e-12);
plantOK = maxPlantRes < 1e-11;
closedLoopOK = (resCmg01.peak_M_cmg > 0.1) && (resCmg01.peak_omega > 1e-3);

status.T2 = dimsOK && finiteOK && rateLimOK && plantOK && closedLoopOK;

fprintf('  Finite (no NaN/Inf)       : %d\n', finiteOK);
fprintf('  Dimensions consistent     : %d\n', dimsOK);
fprintf('  max |theta_dot|           : %.6f rad/s (limit %.2f rad/s) -> ok=%d\n', ...
    resCmg01.max_abs_tdot, cmg.theta_dot_max, rateLimOK);
fprintf('  CMG plant equation resid. : %.3e Nm -> ok=%d\n', maxPlantRes, plantOK);
fprintf('  Closed-loop diff vs ideal : max||dw||=%.4e rad/s, max||dM_cmd||=%.4e Nm\n', ...
    wDiffVsIdeal, McmdDiffVsIdeal);
fprintf('  -> T2 STATUS: %s\n', status_str(status.T2));

%% ========================================================================
%  T3 — MANOEUVRE PERFORMANCE COMPARISON (IDEAL VS CMG)
%% ========================================================================
fprintf('\n================ T3: SLEW PERFORMANCE (IDEAL VS CMG) ================\n');
status.T3 = resCmg01.perf_pass;

fprintf('  Metric                      |     IDEAL      |      CMG (0.1s)\n');
fprintf('  ----------------------------+----------------+-----------------\n');
fprintf('  Initial error [deg]         | %14.6f | %15.6f\n', resIdeal.theta_err(1), resCmg01.theta_err(1));
fprintf('  Final error [deg]           | %14.6f | %15.6f\n', resIdeal.theta_err(end), resCmg01.theta_err(end));
fprintf('  Final |omega| [rad/s]       | %14.6e | %15.6e\n', resIdeal.omega_norm(end), resCmg01.omega_norm(end));
fprintf('  Peak |omega| [rad/s]        | %14.6f | %15.6f\n', resIdeal.peak_omega, resCmg01.peak_omega);
fprintf('  Peak |M_cmd| [Nm]           | %14.6f | %15.6f\n', resIdeal.peak_M_cmd, resCmg01.peak_M_cmd);
fprintf('  Peak |M_act| [Nm]           | %14.6f | %15.6f\n', resIdeal.peak_M_cmd, resCmg01.peak_M_cmg);
fprintf('  Max |M_act - M_cmd| [Nm]    | %14.6f | %15.6f\n', 0.0, resCmg01.max_M_track_err);
fprintf('  RMS |M_act - M_cmd| [Nm]    | %14.6f | %15.6f\n', 0.0, resCmg01.rms_M_track_err);
fprintf('  Settling time [s]           | %14.2f | %15.2f\n', resIdeal.t_settle, resCmg01.t_settle);
fprintf('  -> T3 STATUS (CMG manoeuvre performance): %s\n', status_str(status.T3));

%% ========================================================================
%  T4 — CMG CLUSTER PERFORMANCE & LIMITATIONS (SINGULARITY / SATURATION)
%% ========================================================================
fprintf('\n================ T4: CMG CLUSTER DIAGNOSTICS ================\n');
h_1H_theory = 2 * cos(cmg.beta) * cmg.h0; % ~17.3205 Nms along +-X, +-Y
fprintf('  Theoretical 1H internal elliptic singularity along +-X/+-Y: %.4f Nms\n', h_1H_theory);
fprintf('  Gimbal angles [deg] min   : [%7.2f, %7.2f, %7.2f, %7.2f]\n', rad2deg(min(resCmg01.theta, [], 2)));
fprintf('  Gimbal angles [deg] max   : [%7.2f, %7.2f, %7.2f, %7.2f]\n', rad2deg(max(resCmg01.theta, [], 2)));
fprintf('  Gimbal angles [deg] final : [%7.2f, %7.2f, %7.2f, %7.2f]\n', rad2deg(resCmg01.theta(:, end)));
fprintf('  Gimbal rates [rad/s] peak : [%7.4f, %7.4f, %7.4f, %7.4f] (limit %.2f)\n', ...
    max(abs(resCmg01.theta_dot), [], 2), cmg.theta_dot_max);
satSamples = sum(any(abs(resCmg01.theta_dot) >= cmg.theta_dot_max - 1e-6, 1));
fprintf('  Rate saturation events    : %d samples (%.2f s)\n', satSamples, satSamples * cmg.Ts_ctrl);
fprintf('  Peak ||h_CMG||            : %.4f Nms at t = %.2f s\n', resCmg01.peak_h_norm, resCmg01.t_peak_h);
fprintf('  Peak |h_CMG| components   : [hx=%.4f, hy=%.4f, hz=%.4f] Nms\n', ...
    max(abs(resCmg01.h_cmg), [], 2));
fprintf('  Manipulability m(t)       : init=%.4f, min=%.4e at t=%.2f s, final=%.4e\n', ...
    resCmg01.manip(1), resCmg01.min_manip, resCmg01.t_min_manip, resCmg01.manip(end));
durLow01  = sum(resCmg01.manip < 0.1)  * 0.1;
durLow001 = sum(resCmg01.manip < 0.01) * 0.1;
fprintf('  Time with m < 0.1 / < 0.01: %.2f s / %.2f s\n', durLow01, durLow001);
fprintf('  Peak torque error         : %.4f Nm at t = %.2f s (m at that t = %.4e, h_y = %.4f Nms)\n', ...
    resCmg01.max_M_track_err, resCmg01.t_max_Merr, resCmg01.manip(resCmg01.idx_max_Merr), ...
    resCmg01.h_cmg(2, resCmg01.idx_max_Merr));
% T4 is a diagnostic characterization (PASS if no unmodeled anomaly; report clearly if singularity hit)
singHit = (resCmg01.min_manip < 0.05);
fprintf('  Internal singularity hit? : %d (min m = %.4e)\n', singHit, resCmg01.min_manip);
status.T4 = ~singHit && (satSamples == 0);
fprintf('  -> T4 STATUS (singularity/saturation-free operation): %s\n', status_str(status.T4));

%% ========================================================================
%  T5 — PHYSICAL CONSISTENCY (H_N VECTOR CONSERVATION & DCM INVARIANTS)
%% ========================================================================
fprintf('\n================ T5: PHYSICAL CONSISTENCY (H_N & DCM) ================\n');
fprintf('  H_N(0) [Nms]              : [%.3e, %.3e, %.3e]\n', resCmg01.HN(:, 1));
fprintf('  max |H_N(t)-H_N(0)| [Nms] : [%.3e, %.3e, %.3e]\n', resCmg01.max_dHN_comp);
fprintf('  max ||H_N(t)-H_N(0)||_inf : %.3e Nms (criterion < %.1e Nms)\n', resCmg01.max_dHN_inf, H_abs_tol);
fprintf('  DCM max ||A*A'' - I||_F   : %.3e\n', resCmg01.max_dcm_ortho);
fprintf('  DCM max |det(A) - 1|      : %.3e\n', resCmg01.max_dcm_det);

status.T5 = (resCmg01.max_dHN_inf < H_abs_tol) && ...
            (resCmg01.max_dcm_ortho < 1e-6) && (resCmg01.max_dcm_det < 1e-6);
fprintf('  -> T5 STATUS: %s\n', status_str(status.T5));

%% ========================================================================
%  T6 — NUMERICAL CONVERGENCE (dt = 0.1 s vs 0.01 s vs 0.005 s, Ts FIXED)
%% ========================================================================
fprintf('\n================ T6: NUMERICAL CONVERGENCE (Ts_slew = Ts_cmg = 0.1 s FIXED) ================\n');
assignin('base', 'dt', 0.01);
outCmg001 = sim(cmgMdl, 'ReturnWorkspaceOutputs', 'on');
resCmg001 = analyze_slew_cmg_run(outCmg001, A_ref, J_B, cmg, theta_tol, omega_tol);

assignin('base', 'dt', 0.005);
outCmg0005 = sim(cmgMdl, 'ReturnWorkspaceOutputs', 'on');
resCmg0005 = analyze_slew_cmg_run(outCmg0005, A_ref, J_B, cmg, theta_tol, omega_tol);

% Restore nominal dt = 0.1 in base workspace
assignin('base', 'dt', 0.1);

% Compare on common 0.1 s grid
idx001  = 1:10:numel(resCmg001.t);
idx0005 = 1:20:numel(resCmg0005.t);

dTheta_01_0005  = max(abs(resCmg01.theta_err - resCmg0005.theta_err(idx0005)));
dTheta_001_0005 = max(abs(resCmg001.theta_err(idx001) - resCmg0005.theta_err(idx0005)));
dW_01_0005      = max(vecnorm(resCmg01.w - resCmg0005.w(:, idx0005)));
dW_001_0005     = max(vecnorm(resCmg001.w(:, idx001) - resCmg0005.w(:, idx0005)));
dHcmg_01_0005   = max(vecnorm(resCmg01.h_cmg - resCmg0005.h_cmg(:, idx0005)));
dHcmg_001_0005  = max(vecnorm(resCmg001.h_cmg(:, idx001) - resCmg0005.h_cmg(:, idx0005)));

fprintf('  dt [s]  | final_err [deg] | t_settle [s] | min_m       | max||h_CMG|| | max||dH_N||_inf | DCM_ortho  | max|d_err| vs 0.005s\n');
fprintf('  --------+-----------------+--------------+-------------+--------------+-----------------+------------+---------------------\n');
fprintf('  0.100   | %15.6f | %12.2f | %11.4e | %12.4f | %15.3e | %10.3e | %15.3e deg\n', ...
    resCmg01.theta_err(end), resCmg01.t_settle, resCmg01.min_manip, resCmg01.peak_h_norm, ...
    resCmg01.max_dHN_inf, resCmg01.max_dcm_ortho, dTheta_01_0005);
fprintf('  0.010   | %15.6f | %12.2f | %11.4e | %12.4f | %15.3e | %10.3e | %15.3e deg\n', ...
    resCmg001.theta_err(end), resCmg001.t_settle, resCmg001.min_manip, resCmg001.peak_h_norm, ...
    resCmg001.max_dHN_inf, resCmg001.max_dcm_ortho, dTheta_001_0005);
fprintf('  0.005   | %15.6f | %12.2f | %11.4e | %12.4f | %15.3e | %10.3e | %15s\n', ...
    resCmg0005.theta_err(end), resCmg0005.t_settle, resCmg0005.min_manip, resCmg0005.peak_h_norm, ...
    resCmg0005.max_dHN_inf, resCmg0005.max_dcm_ortho, '(ref)');
fprintf('  State diffs vs 0.005s: dt=0.1 -> dw=%.3e rad/s, dh=%.3e Nms | dt=0.01 -> dw=%.3e rad/s, dh=%.3e Nms\n', ...
    dW_01_0005, dHcmg_01_0005, dW_001_0005, dHcmg_001_0005);

convStateOK = (dTheta_001_0005 < 1e-2) && (dTheta_001_0005 <= dTheta_01_0005 + 1e-12);
convHOK     = (resCmg001.max_dHN_inf < resCmg01.max_dHN_inf) && (resCmg001.max_dHN_inf < 1e-6);
samePhenom  = (resCmg01.perf_pass == resCmg001.perf_pass) && (resCmg001.perf_pass == resCmg0005.perf_pass);
status.T6   = convStateOK && convHOK && samePhenom;
fprintf('  -> T6 STATUS (numerical convergence): %s\n', status_str(status.T6));

%% ========================================================================
%  SUMMARY TABLE
%% ========================================================================
fprintf('\n================ CMG.4 VALIDATION SUMMARY ================\n');
fprintf('  T1 (Ideal Slew Reference)         : %s\n', status_str(status.T1));
fprintf('  T2 (Technical Integration)        : %s\n', status_str(status.T2));
fprintf('  T3 (Slew-CMG Manoeuvre Perf.)     : %s\n', status_str(status.T3));
fprintf('  T4 (Singularity/Sat-Free Cluster) : %s\n', status_str(status.T4));
fprintf('  T5 (Physical Consistency H_N/DCM) : %s\n', status_str(status.T5));
fprintf('  T6 (Numerical Convergence)        : %s\n', status_str(status.T6));

%% ========================================================================
%  PLOTS (Saved to .runtime/cmg4_run/ for inspection; clean vector/PNG)
%% ========================================================================
% Figure 1: Ideal vs CMG Comparison (Attitude error, Angular rate, Torques)
f1 = make_light_figure('SAD53 Slew: Ideal vs CMG', [100 100 950 780]);
tiledlayout(3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile;
plot(resIdeal.t, resIdeal.theta_err, 'b-', 'LineWidth', 1.6); hold on;
plot(resCmg01.t, resCmg01.theta_err, 'r--', 'LineWidth', 1.6);
yline(theta_tol, ':k', '0.5 deg target', 'LabelHorizontalAlignment', 'left');
ylabel('Attitude Error [deg]'); grid on;
legend('Ideal Slew', 'Slew + CMG (dt=0.1 s)', 'Location', 'northeast');
title('SAD-53 Slew Manoeuvre (90 deg about Y): Ideal vs 4x CMG 15-45 S');

nexttile;
plot(resIdeal.t, resIdeal.omega_norm, 'b-', 'LineWidth', 1.6); hold on;
plot(resCmg01.t, resCmg01.omega_norm, 'r--', 'LineWidth', 1.6);
yline(omega_tol, ':k', '1e-3 rad/s target', 'LabelHorizontalAlignment', 'left');
ylabel('$\|\omega_B\|$ [rad/s]', 'Interpreter', 'latex'); grid on;
legend('Ideal Slew', 'Slew + CMG', 'Location', 'northeast');

nexttile;
plot(resIdeal.t, vecnorm(resIdeal.M_cmd), 'b-', 'LineWidth', 1.5); hold on;
plot(resCmg01.t, vecnorm(resCmg01.M_cmd), 'k-.', 'LineWidth', 1.3);
plot(resCmg01.t, vecnorm(resCmg01.M_cmg), 'r-', 'LineWidth', 1.4);
plot(resCmg01.t, resCmg01.M_track_err, 'm:', 'LineWidth', 1.4);
ylabel('Torque [Nm]'); xlabel('Time [s]'); grid on;
legend('$\|M_{\mathrm{ideal}}\|$ (ref)', '$\|M_{\mathrm{cmd}}\|$ (CMG loop)', '$\|M_{\mathrm{CMG}}\|$ (actual)', '$\|M_{\mathrm{CMG}} - M_{\mathrm{cmd}}\|$', 'Interpreter', 'latex', 'Location', 'northeast');

exportgraphics(f1, fullfile(outDir, 'fig1_slew_ideal_vs_cmg.png'), 'Resolution', 180);

% Figure 2: CMG Cluster Diagnostics (Gimbal angles, rates, momentum, manipulability)
f2 = make_light_figure('SAD53 CMG Cluster Diagnostics', [120 80 950 880]);
tiledlayout(4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile;
plot(resCmg01.t, rad2deg(resCmg01.theta'), 'LineWidth', 1.4);
ylabel('$\theta_i$ [deg]', 'Interpreter', 'latex'); grid on;
legend('$\theta_1$', '$\theta_2$', '$\theta_3$', '$\theta_4$', 'Interpreter', 'latex', 'Location', 'best', 'Orientation', 'horizontal');
title('CMG Cluster Diagnostics during 90 deg Y Slew (dt = 0.1 s)');

nexttile;
plot(resCmg01.t_tdot, resCmg01.theta_dot', 'LineWidth', 1.4); hold on;
yline( cmg.theta_dot_max, '--r', '+3 rad/s');
yline(-cmg.theta_dot_max, '--r', '-3 rad/s');
ylabel('$\dot{\theta}_i$ [rad/s]', 'Interpreter', 'latex'); grid on;
legend('$\dot{\theta}_1$', '$\dot{\theta}_2$', '$\dot{\theta}_3$', '$\dot{\theta}_4$', 'Interpreter', 'latex', 'Location', 'best', 'Orientation', 'horizontal');

nexttile;
plot(resCmg01.t, resCmg01.h_cmg(1,:), 'LineWidth', 1.3); hold on;
plot(resCmg01.t, resCmg01.h_cmg(2,:), 'LineWidth', 1.6);
plot(resCmg01.t, resCmg01.h_cmg(3,:), 'LineWidth', 1.3);
plot(resCmg01.t, resCmg01.h_norm, 'k--', 'LineWidth', 1.4);
yline( h_1H_theory, ':r', '1H sing. (+17.32 Nms)');
yline(-h_1H_theory, ':r', '1H sing. (-17.32 Nms)');
ylabel('$h_{\mathrm{CMG},B}$ [Nms]', 'Interpreter', 'latex'); grid on;
legend('$h_x$', '$h_y$', '$h_z$', '$\|h_{\mathrm{CMG}}\|$', 'Interpreter', 'latex', 'Location', 'best', 'Orientation', 'horizontal');

nexttile;
yyaxis left;
semilogy(resCmg01.t, max(resCmg01.manip, 1e-12), 'b-', 'LineWidth', 1.5);
ylabel('Manipulability $m(t)$', 'Interpreter', 'latex'); ylim([1e-10, 2]);
yyaxis right;
plot(resCmg01.t, resCmg01.M_track_err, 'r-', 'LineWidth', 1.3);
ylabel('$\|M_{\mathrm{CMG}} - M_{\mathrm{cmd}}\|$ [Nm]', 'Interpreter', 'latex');
xlabel('Time [s]'); grid on;
legend('Manipulability $\sqrt{\det(CC^T)}$', 'Torque tracking error [Nm]', 'Interpreter', 'latex', 'Location', 'best');

exportgraphics(f2, fullfile(outDir, 'fig2_cmg_diagnostics.png'), 'Resolution', 180);

% Figure 3: Conservation & Numerical Convergence (dt = 0.1 vs 0.01 vs 0.005 s)
f3 = make_light_figure('SAD53 Conservation & Convergence', [140 100 950 640]);
tiledlayout(2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile;
semilogy(resCmg01.t,   max(vecnorm(resCmg01.HN - resCmg01.HN(:,1)), 1e-16),   'r-', 'LineWidth', 1.5); hold on;
semilogy(resCmg001.t,  max(vecnorm(resCmg001.HN - resCmg001.HN(:,1)), 1e-16), 'b-', 'LineWidth', 1.4);
semilogy(resCmg0005.t, max(vecnorm(resCmg0005.HN - resCmg0005.HN(:,1)), 1e-16), 'g--', 'LineWidth', 1.2);
yline(H_abs_tol, ':k', '1e-3 Nms threshold');
ylabel('$\|H_N(t) - H_N(0)\|$ [Nms]', 'Interpreter', 'latex'); grid on;
legend('dt = 0.1 s', 'dt = 0.01 s', 'dt = 0.005 s', 'Location', 'best');
title('Physical Consistency & Numerical Convergence (Ts_{slew} = Ts_{cmg} = 0.1 s fixed)');

nexttile;
plot(resCmg01.t,   resCmg01.theta_err,   'r-',  'LineWidth', 1.8); hold on;
plot(resCmg001.t,  resCmg001.theta_err,  'b--', 'LineWidth', 1.4);
plot(resCmg0005.t, resCmg0005.theta_err, 'g:',  'LineWidth', 1.5);
ylabel('Attitude Error [deg]'); xlabel('Time [s]'); grid on;
legend('dt = 0.1 s', 'dt = 0.01 s', 'dt = 0.005 s', 'Location', 'northeast');

exportgraphics(f3, fullfile(outDir, 'fig3_physics_and_convergence.png'), 'Resolution', 180);
fprintf('\nSaved plots to %s\n', outDir);

%% ========================================================================
%  LOCAL HELPER FUNCTIONS
%% ========================================================================
function r = analyze_slew_run(simOut, A_ref, J_B, theta_tol, omega_tol)
t = simOut.slew_A_ts.Time(:);
N = numel(t);
A = simOut.slew_A_ts.Data;
w = extract_vec(simOut.slew_w_ts, 3);
M = extract_vec(simOut.slew_M_ts, 3);

theta_err  = zeros(N, 1);
omega_norm = vecnorm(w)';
Hsc        = J_B * w;
for k = 1:N
    E = A(:, :, k) * A_ref';
    c = max(-1, min(1, (trace(E) - 1) / 2));
    theta_err(k) = acosd(c);
end

valid = (theta_err <= theta_tol) & (omega_norm <= omega_tol);
k_last = find(~valid, 1, 'last');
if isempty(k_last)
    t_settle = t(1);
elseif k_last < N
    t_settle = t(k_last + 1);
else
    t_settle = NaN;
end

r = struct();
r.t = t; r.A = A; r.w = w; r.M_cmd = M;
r.theta_err = theta_err; r.omega_norm = omega_norm;
r.peak_omega = max(omega_norm);
r.peak_M_cmd = max(vecnorm(M));
r.peak_Hsc_norm = max(vecnorm(Hsc));
r.peak_Hsc_y    = max(abs(Hsc(2, :)));
r.t_settle = t_settle;
r.perf_pass = valid(end);
end

function r = analyze_slew_cmg_run(simOut, A_ref, J_B, cmg, theta_tol, omega_tol) %#ok<INUSD>
r = analyze_slew_run(simOut, A_ref, J_B, theta_tol, omega_tol);

r.M_cmg     = extract_vec(simOut.cmg_M_ts, 3);
r.h_cmg     = extract_vec(simOut.cmg_h_ts, 3);
r.theta     = extract_vec(simOut.cmg_theta_ts, 4);
r.theta_dot = extract_vec(simOut.cmg_theta_dot_ts, 4);
r.t_tdot    = simOut.cmg_theta_dot_ts.Time(:);
r.manip     = simOut.cmg_manip_ts.Data(:);

% Align M_cmd if logged at discrete rate Ts_slew vs continuous dt
if size(r.M_cmd, 2) ~= numel(r.t)
    M_cmd_aligned = interp1(simOut.slew_M_ts.Time(:), r.M_cmd', r.t, 'previous', 'extrap')';
    r.M_cmd = M_cmd_aligned;
end

r.all_finite = all(isfinite([r.A(:); r.w(:); r.M_cmd(:); r.M_cmg(:); ...
                             r.h_cmg(:); r.theta(:); r.theta_dot(:); r.manip(:)]));

r.peak_M_cmg = max(vecnorm(r.M_cmg));
r.M_track_err = vecnorm(r.M_cmg - r.M_cmd);
[r.max_M_track_err, r.idx_max_Merr] = max(r.M_track_err);
r.t_max_Merr = r.t(r.idx_max_Merr);
r.rms_M_track_err = sqrt(mean(r.M_track_err.^2));

r.max_abs_tdot = max(abs(r.theta_dot(:)));
r.h_norm = vecnorm(r.h_cmg);
[r.peak_h_norm, idxH] = max(r.h_norm);
r.t_peak_h = r.t(idxH);

[r.min_manip, idxM] = min(r.manip);
r.t_min_manip = r.t(idxM);

% Inertial angular momentum H_N = A_BN' * (J_B * w + h_CMG_B) & DCM invariants
N = numel(r.t);
HN = zeros(3, N);
dcm_ortho = 0;
dcm_det   = 0;
for k = 1:N
    Ak = r.A(:, :, k);
    HN(:, k) = Ak' * (J_B * r.w(:, k) + r.h_cmg(:, k));
    dcm_ortho = max(dcm_ortho, norm(Ak * Ak' - eye(3), 'fro'));
    dcm_det   = max(dcm_det, abs(det(Ak) - 1));
end
r.HN = HN;
dHN = HN - HN(:, 1);
r.max_dHN_comp  = max(abs(dHN), [], 2);
r.max_dHN_inf   = max(r.max_dHN_comp);
r.max_dcm_ortho = dcm_ortho;
r.max_dcm_det   = dcm_det;
end

function maxRes = check_cmg_plant_consistency(r, cmg)
cb = cos(cmg.beta); sb = sin(cmg.beta); h0 = cmg.h0;
% Align discrete theta_dot to r.t using previous (ZOH)
td = interp1(r.t_tdot, r.theta_dot', r.t, 'previous', 'extrap')';
maxRes = 0;
for k = 1:numel(r.t)
    th = r.theta(:, k);
    s1 = sin(th(1)); c1 = cos(th(1));
    s2 = sin(th(2)); c2 = cos(th(2));
    s3 = sin(th(3)); c3 = cos(th(3));
    s4 = sin(th(4)); c4 = cos(th(4));
    S = [-cb*s1, -c2, cb*s3, c4; c1, -cb*s2, -c3, cb*s4; sb*s1, sb*s2, sb*s3, sb*s4];
    C = [-cb*c1, s2, cb*c3, -s4; -s1, -cb*c2, s3, cb*c4; sb*c1, sb*c2, sb*c3, sb*c4];
    hk = h0 * S * ones(4, 1);
    Mk = -h0 * C * td(:, k) - cross(r.w(:, k), hk);
    maxRes = max(maxRes, norm(r.M_cmg(:, k) - Mk));
end
end

function M = extract_vec(ts, nDim)
d = ts.Data;
if ndims(d) == 3; d = squeeze(d); end
if size(d, 1) == nDim
    M = d;
elseif size(d, 2) == nDim
    M = d';
else
    error('Unexpected timeseries size for nDim=%d: [%s]', nDim, num2str(size(d)));
end
end

function s = status_str(flag)
if flag; s = 'PASS'; else; s = 'FAIL'; end
end

function f = make_light_figure(figName, pos)
try
    f = figure('Name', figName, 'Position', pos, 'Color', 'w', 'Theme', 'light');
catch
    f = figure('Name', figName, 'Position', pos, 'Color', 'w');
end
end
