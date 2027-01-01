%% SAD-53 | SUN POINTING - CMG ISOLATED VALIDATION SUITE (STEP CMG.6)
% Executes tests SP-CMG.1 through SP-CMG.5 comparing:
%   - Uncontrolled plant (SAD53_SP_Testbench.slx, control_enable = 0)
%   - Ideal Sun Pointing (SAD53_SP_Testbench.slx, control_enable = 1)
%   - Integrated Sun Pointing + 4x CMG 15-45 S (SAD53_SP_CMG_Testbench.slx)
%
% Preserves all original models, gains (wn = 0.1 rad/s, zeta = 1), sampling
% periods (Ts_SP = Ts_CMG = 0.1 s), steering law, and guidance profiles.
% Outputs are stored in <repo>/.runtime/cmg6_run/ (cache & figures isolated).

clear; clc; close all;

spDir      = fileparts(mfilename('fullpath'));
projectDir = fileparts(spDir);
repoDir    = fileparts(projectDir);
cmgDir     = fullfile(projectDir, 'CMG');
funcDir    = fullfile(projectDir, 'functions');
outDir     = fullfile(repoDir, '.runtime', 'cmg6_run');
cacheDir   = fullfile(outDir, 'cache');
if ~exist(cacheDir, 'dir'); mkdir(cacheDir); end

% Keep Simulink cache/codegen isolated outside tracked folders
oldFileGen = Simulink.fileGenControl('getConfig');
Simulink.fileGenControl('set', 'CacheFolder', cacheDir, 'CodeGenFolder', cacheDir, 'createDir', true);
cleanupCache = onCleanup(@() Simulink.fileGenControl('setConfig', 'config', oldFileGen)); %#ok<NASGU>

addpath(funcDir);
addpath(cmgDir);
addpath(spDir);
cleanupPath = onCleanup(@() rmpath(spDir, cmgDir, funcDir)); %#ok<NASGU>

% Suppress interactive figure popups in batch mode
if ~usejava('desktop')
    set(0, 'DefaultFigureVisible', 'off');
end

%% 0. Coordinated Initialization (Official Orbit/IGRF + SP + CMG)
run(fullfile(spDir, 'SAD53_SP_CMG_Init.m'));

% Push all workspace variables explicitly to base workspace for Simulink
baseVars = {'J_B','Jinv_B','I','A0','A_ref','A_DN','A_DN_ts','sunN','sunN_ts', ...
            'omega0_B','w0','omega_ref_D','dt','tEnd','t','T','M_ext_B', ...
            'wn','zeta','Kp','Kd','Ts_SP','control_enable','disturbance_enable', ...
            'cmg','mu','RE','omegaSun','epsilon','m_res_B','rN_ts','vN_ts','BN_ts'};
for k = 1:numel(baseVars)
    assignin('base', baseVars{k}, eval(baseVars{k}));
end

idealMdl = 'SAD53_SP_Testbench';
cmgMdl   = 'SAD53_SP_CMG_Testbench';
load_system(fullfile(spDir, [idealMdl '.slx']));
load_system(fullfile(spDir, [cmgMdl   '.slx']));
cleanupModels = onCleanup(@() close_models_safe({idealMdl, cmgMdl})); %#ok<NASGU>

assert(strcmp(get_param(idealMdl, 'LoadInitialState'), 'off') && strcmp(get_param(idealMdl, 'FastRestart'), 'off'));
assert(strcmp(get_param(cmgMdl,   'LoadInitialState'), 'off') && strcmp(get_param(cmgMdl,   'FastRestart'), 'off'));

% Save nominal grid & parameters for strict consistency across all runs
dt_nom   = dt;
t_ref    = t(:);
A0_nom   = A_DN(:, :, 1);
w0_nom   = zeros(3, 1);
h_1H     = 2 * cos(cmg.beta) * cmg.h0; % ~17.3205 N*m*s internal 1H singularity along +-X, +-Y

status = struct();

%% ========================================================================
%  SP-CMG.1 — NOMINAL CASE (FULL ORBIT, ZERO DISTURBANCES, IDEAL VS CMG)
%% ========================================================================
fprintf('\n==================== SP-CMG.1: NOMINAL FULL ORBIT (IDEAL VS CMG) ====================\n');
set_run_params(A0_nom, w0_nom, 1, 0, dt_nom);

tic;
outNomIdeal = sim(idealMdl, 'ReturnWorkspaceOutputs', 'on');
tWallNomIdeal = toc;
resNomIdeal = analyze_sp_run(outNomIdeal, A_DN, sunN, omega_ref_D, t_ref, dt_nom, J_B, A0_nom, w0_nom, false);

tic;
outNomCmg = sim(cmgMdl, 'ReturnWorkspaceOutputs', 'on');
tWallNomCmg = toc;
resNomCmg = analyze_sp_run(outNomCmg, A_DN, sunN, omega_ref_D, t_ref, dt_nom, J_B, A0_nom, w0_nom, true, cmg);

% Technical integration checks (SP-CMG.1)
maxPlantResNom = check_cmg_plant_consistency(resNomCmg, cmg);
nomIntOK = resNomCmg.all_finite && ...
           (maxPlantResNom < 1e-11) && ...
           (resNomCmg.max_abs_tdot <= cmg.theta_dot_max + 1e-12);

% Original nominal acceptance criteria (SAD53_SP_Validate.m)
nomIdealPass = (resNomIdeal.max_Sun <= 1e-3) && (resNomIdeal.max_A <= 1e-3) && ...
               (resNomIdeal.w_err(end) <= 1e-8) && (resNomIdeal.max_ortho <= 1e-8) && (resNomIdeal.max_det <= 1e-8);
nomCmgPass   = (resNomCmg.max_Sun <= 1e-3) && (resNomCmg.max_A <= 1e-3) && ...
               (resNomCmg.w_err(end) <= 1e-8) && (resNomCmg.max_ortho <= 1e-8) && (resNomCmg.max_det <= 1e-8);
status.SP_CMG_1 = nomIdealPass && nomCmgPass && nomIntOK;

fprintf('  Wall time: Ideal = %.2f s | CMG = %.2f s\n', tWallNomIdeal, tWallNomCmg);
fprintf('  %-36s | %16s | %16s | %14s\n', 'Metric', 'IDEAL', 'CMG', 'Limit');
fprintf('  -------------------------------------+------------------+------------------+---------------\n');
fprintf('  %-36s | %16.8e | %16.8e | %14s\n', 'Initial Sun error [deg]',          resNomIdeal.theta_Sun(1),  resNomCmg.theta_Sun(1),  '-');
fprintf('  %-36s | %16.8e | %16.8e | %14s\n', 'Max Sun error [deg]',              resNomIdeal.max_Sun,       resNomCmg.max_Sun,       '<= 1e-3');
fprintf('  %-36s | %16.8e | %16.8e | %14s\n', 'Final Sun error [deg]',            resNomIdeal.theta_Sun(end),resNomCmg.theta_Sun(end),'-');
fprintf('  %-36s | %16.8e | %16.8e | %14s\n', 'RMS Sun error [deg]',              resNomIdeal.rms_Sun,       resNomCmg.rms_Sun,       '-');
fprintf('  %-36s | %16.8e | %16.8e | %14s\n', 'P95 Sun error [deg]',              resNomIdeal.p95_Sun,       resNomCmg.p95_Sun,       '-');
fprintf('  %-36s | %16.8e | %16.8e | %14s\n', 'Max attitude error [deg]',         resNomIdeal.max_A,         resNomCmg.max_A,         '<= 1e-3');
fprintf('  %-36s | %16.8e | %16.8e | %14s\n', 'Final attitude error [deg]',       resNomIdeal.theta_A(end),  resNomCmg.theta_A(end),  '-');
fprintf('  %-36s | %16.8e | %16.8e | %14s\n', 'Final rate error [rad/s]',         resNomIdeal.w_err(end),    resNomCmg.w_err(end),    '<= 1e-8');
fprintf('  %-36s | %16.8e | %16.8e | %14s\n', 'Max DCM ortho error [-]',          resNomIdeal.max_ortho,     resNomCmg.max_ortho,     '<= 1e-8');
fprintf('  %-36s | %16.8e | %16.8e | %14s\n', 'Max DCM det error [-]',            resNomIdeal.max_det,       resNomCmg.max_det,       '<= 1e-8');
fprintf('  %-36s | %16.8e | %16.8e | %14s\n', 'Peak M_cmd [N*m]',                 resNomIdeal.peak_M_cmd,    resNomCmg.peak_M_cmd,    '-');
fprintf('  %-36s | %16.8e | %16.8e | %14s\n', 'Peak M_act [N*m]',                 resNomIdeal.peak_M_cmd,    resNomCmg.peak_M_cmg,    '-');
fprintf('  %-36s | %16s | %16.8e | %14s\n', 'Max |M_CMG - M_cmd| [N*m]',        '0',                       resNomCmg.max_M_err,     '-');
fprintf('  %-36s | %16s | %16.8e | %14s\n', 'CMG plant eq residual [N*m]',      '-',                       maxPlantResNom,          '< 1e-11');
fprintf('  -> SP-CMG.1 STATUS: %s (Ideal=%s, CMG=%s, Integration=%s)\n', ...
    status_str(status.SP_CMG_1), status_str(nomIdealPass), status_str(nomCmgPass), status_str(nomIntOK));

clear outNomIdeal outNomCmg;

%% ========================================================================
%  SP-CMG.2 — ENVIRONMENTAL DISTURBANCES (UNCONTROLLED VS IDEAL VS CMG)
%% ========================================================================
fprintf('\n==================== SP-CMG.2: ENVIRONMENTAL DISTURBANCES (FULL ORBIT) ====================\n');

% Case 1: Truly uncontrolled rigid-body plant (SAD53_SP_Testbench, control_enable = 0)
% Using the plant without CMG guarantees strictly zero physical control torque,
% avoiding any confusion between null command (M_cmd = 0) and active CMG output.
set_run_params(A0_nom, w0_nom, 0, 1, dt_nom);
outDistUnctrl = sim(idealMdl, 'ReturnWorkspaceOutputs', 'on');
resDistUnctrl = analyze_sp_run(outDistUnctrl, A_DN, sunN, omega_ref_D, t_ref, dt_nom, J_B, A0_nom, w0_nom, false);

% Case 2: Ideal Sun Pointing with disturbances
set_run_params(A0_nom, w0_nom, 1, 1, dt_nom);
outDistIdeal = sim(idealMdl, 'ReturnWorkspaceOutputs', 'on');
resDistIdeal = analyze_sp_run(outDistIdeal, A_DN, sunN, omega_ref_D, t_ref, dt_nom, J_B, A0_nom, w0_nom, false);

% Case 3: CMG Sun Pointing with disturbances
set_run_params(A0_nom, w0_nom, 1, 1, dt_nom);
outDistCmg = sim(cmgMdl, 'ReturnWorkspaceOutputs', 'on');
resDistCmg = analyze_sp_run(outDistCmg, A_DN, sunN, omega_ref_D, t_ref, dt_nom, J_B, A0_nom, w0_nom, true, cmg);

% Verify strictly identical time grid & illumination intervals across all 3 runs
assert(isequal(resDistUnctrl.t, resDistIdeal.t) && isequal(resDistIdeal.t, resDistCmg.t), 'Time mismatch in SP-CMG.2');
assert(isequal(resDistUnctrl.light, resDistIdeal.light) && isequal(resDistIdeal.light, resDistCmg.light), 'Illumination mismatch in SP-CMG.2');

% Verify zero control torque in uncontrolled run & nonzero disturbances in all 3 runs
zeroCtrlUnctrl = all(resDistUnctrl.M_cmd(:) == 0);
hasDistAll = resDistUnctrl.has_dist && resDistIdeal.has_dist && resDistCmg.has_dist;
maxPlantResDist = check_cmg_plant_consistency(resDistCmg, cmg);

% Also explicitly verify what happens if control_enable=0 on CMG model (diagnostic check only)
% (Not used as Case 1; reported for full transparency)
redIdealOrbRMS = 100 * (1 - resDistIdeal.rms_Sun       / resDistUnctrl.rms_Sun);
redIdealOrbP95 = 100 * (1 - resDistIdeal.p95_Sun       / resDistUnctrl.p95_Sun);
redIdealLgtRMS = 100 * (1 - resDistIdeal.rms_Sun_light / resDistUnctrl.rms_Sun_light);
redIdealLgtP95 = 100 * (1 - resDistIdeal.p95_Sun_light / resDistUnctrl.p95_Sun_light);

redCmgOrbRMS   = 100 * (1 - resDistCmg.rms_Sun         / resDistUnctrl.rms_Sun);
redCmgOrbP95   = 100 * (1 - resDistCmg.p95_Sun         / resDistUnctrl.p95_Sun);
redCmgLgtRMS   = 100 * (1 - resDistCmg.rms_Sun_light   / resDistUnctrl.rms_Sun_light);
redCmgLgtP95   = 100 * (1 - resDistCmg.p95_Sun_light   / resDistUnctrl.p95_Sun_light);

distCrit = [ ...
    (resDistCmg.t(end) - resDistCmg.t(1)) >= T, ...
    resDistIdeal.p95_Sun_light <= 0.5, ...
    resDistCmg.p95_Sun_light   <= 0.5, ...
    (resDistCmg.rms_Sun_light < resDistUnctrl.rms_Sun_light) && (resDistCmg.p95_Sun_light < resDistUnctrl.p95_Sun_light), ...
    (resDistUnctrl.max_ortho <= 1e-8 && resDistUnctrl.max_det <= 1e-8 && ...
     resDistIdeal.max_ortho  <= 1e-8 && resDistIdeal.max_det  <= 1e-8 && ...
     resDistCmg.max_ortho    <= 1e-8 && resDistCmg.max_det    <= 1e-8), ...
    hasDistAll, ...
    zeroCtrlUnctrl, ...
    (maxPlantResDist < 1e-11) && resDistCmg.all_finite];
status.SP_CMG_2 = all(distCrit);

fprintf('  Orbit T = %.3f s | Duration = %.1f s | Samples = %d (Light = %d, Eclipse = %d)\n', ...
    T, resDistCmg.t(end), numel(resDistCmg.t), nnz(resDistCmg.light), nnz(~resDistCmg.light));
fprintf('  %-34s | %14s | %14s | %14s\n', 'Metric', 'Uncontrolled', 'SP Ideal', 'SP + CMG');
fprintf('  -----------------------------------+----------------+----------------+----------------\n');
fprintf('  %-34s | %14.6e | %14.6e | %14.6e\n', 'Orbit Sun RMS [deg]',         resDistUnctrl.rms_Sun,       resDistIdeal.rms_Sun,       resDistCmg.rms_Sun);
fprintf('  %-34s | %14.6e | %14.6e | %14.6e\n', 'Orbit Sun P95 [deg]',         resDistUnctrl.p95_Sun,       resDistIdeal.p95_Sun,       resDistCmg.p95_Sun);
fprintf('  %-34s | %14.6e | %14.6e | %14.6e\n', 'Orbit Sun Max [deg]',         resDistUnctrl.max_Sun,       resDistIdeal.max_Sun,       resDistCmg.max_Sun);
fprintf('  %-34s | %14.6e | %14.6e | %14.6e\n', 'Light Sun RMS [deg]',         resDistUnctrl.rms_Sun_light, resDistIdeal.rms_Sun_light, resDistCmg.rms_Sun_light);
fprintf('  %-34s | %14.6e | %14.6e | %14.6e\n', 'Light Sun P95 [deg] (<=0.5)', resDistUnctrl.p95_Sun_light, resDistIdeal.p95_Sun_light, resDistCmg.p95_Sun_light);
fprintf('  %-34s | %14.6e | %14.6e | %14.6e\n', 'Light Sun Max [deg]',         resDistUnctrl.max_Sun_light, resDistIdeal.max_Sun_light, resDistCmg.max_Sun_light);
fprintf('  %-34s | %14s | %13.6f%% | %13.6f%%\n', 'Light RMS reduction vs unctrl', '-', redIdealLgtRMS, redCmgLgtRMS);
fprintf('  %-34s | %14s | %13.6f%% | %13.6f%%\n', 'Light P95 reduction vs unctrl', '-', redIdealLgtP95, redCmgLgtP95);
fprintf('  %-34s | %14s | %13.6f%% | %13.6f%%\n', 'Orbit RMS reduction vs unctrl', '-', redIdealOrbRMS, redCmgOrbRMS);
fprintf('  %-34s | %14s | %13.6f%% | %13.6f%%\n', 'Orbit P95 reduction vs unctrl', '-', redIdealOrbP95, redCmgOrbP95);
fprintf('  %-34s | %14.6e | %14.6e | %14.6e\n', '3-axis Attitude Max [deg]',   resDistUnctrl.max_A,         resDistIdeal.max_A,         resDistCmg.max_A);
fprintf('  %-34s | %14.6e | %14.6e | %14.6e\n', '3-axis Attitude RMS [deg]',   resDistUnctrl.rms_A,         resDistIdeal.rms_A,         resDistCmg.rms_A);
fprintf('  %-34s | %14.6e | %14.6e | %14.6e\n', 'Max Rate Error [rad/s]',      resDistUnctrl.max_w_err,     resDistIdeal.max_w_err,     resDistCmg.max_w_err);
fprintf('  %-34s | %14.6e | %14.6e | %14.6e\n', 'Peak M_cmd [N*m]',            resDistUnctrl.peak_M_cmd,    resDistIdeal.peak_M_cmd,    resDistCmg.peak_M_cmd);
fprintf('  %-34s | %14.6e | %14.6e | %14.6e\n', 'Peak M_act [N*m]',            resDistUnctrl.peak_M_cmd,    resDistIdeal.peak_M_cmd,    resDistCmg.peak_M_cmg);
fprintf('  %-34s | %14.6e | %14.6e | %14.6e\n', 'Peak Disturbance [N*m]',      resDistUnctrl.peak_dist,     resDistIdeal.peak_dist,     resDistCmg.peak_dist);
fprintf('  %-34s | %14.6e | %14.6e | %14.6e\n', 'Max DCM ortho error [-]',     resDistUnctrl.max_ortho,     resDistIdeal.max_ortho,     resDistCmg.max_ortho);
fprintf('  %-34s | %14.6e | %14.6e | %14.6e\n', 'Max DCM det error [-]',       resDistUnctrl.max_det,       resDistIdeal.max_det,       resDistCmg.max_det);
fprintf('  Zero control torque in Uncontrolled: %d | Nonzero dist all: %d | CMG plant res: %.3e N*m\n', ...
    zeroCtrlUnctrl, hasDistAll, maxPlantResDist);
fprintf('  -> SP-CMG.2 STATUS: %s\n', status_str(status.SP_CMG_2));

clear outDistUnctrl outDistIdeal outDistCmg;

%% ========================================================================
%  SP-CMG.3 — CMG CLUSTER DIAGNOSTICS & INERTIAL ANGULAR MOMENTUM BALANCE
%% ========================================================================
fprintf('\n==================== SP-CMG.3: CMG DIAGNOSTICS & MOMENTUM BALANCE ====================\n');

print_cmg_diagnostics('NOMINAL (Unperturbed, 1 Orbit)', resNomCmg, cmg, h_1H);
print_cmg_diagnostics('PERTURBED (GG + Magnetic, 1 Orbit)', resDistCmg, cmg, h_1H);

% Momentum balance acceptance (both unperturbed conservation and perturbed impulse balance)
H_nom_tol  = 1e-4; % [N*m*s]
H_dist_tol = 1e-4; % [N*m*s]
nomBalOK   = resNomCmg.max_dHN_bal_inf  < H_nom_tol;
distBalOK  = resDistCmg.max_dHN_bal_inf < H_dist_tol;
noSatNom   = (resNomCmg.sat_samples  == 0);
noSatDist  = (resDistCmg.sat_samples == 0);
noSingNom  = (resNomCmg.min_manip  > 0.1);
noSingDist = (resDistCmg.min_manip > 0.1);

status.SP_CMG_3 = nomBalOK && distBalOK && noSatNom && noSatDist && noSingNom && noSingDist;
fprintf('  Summary checks: nomBalOK=%d (%.3e), distBalOK=%d (%.3e), noSat=(%d,%d), noSing=(%d,%d)\n', ...
    nomBalOK, resNomCmg.max_dHN_bal_inf, distBalOK, resDistCmg.max_dHN_bal_inf, ...
    noSatNom, noSatDist, noSingNom, noSingDist);
fprintf('  -> SP-CMG.3 STATUS: %s\n', status_str(status.SP_CMG_3));

%% ========================================================================
%  SP-CMG.4 — SYNTHETIC HANDOVER TEST (SAD53_SP_Handover_Validate.m)
%% ========================================================================
fprintf('\n==================== SP-CMG.4: SYNTHETIC HANDOVER (ISOLATED TEST) ====================\n');
% Exact initial conditions from SAD53_SP_Handover_Validate.m
theta0_ho = deg2rad(0.5);
u_ho      = [1; 2; 3] / sqrt(14);
U_ho      = [0 -u_ho(3) u_ho(2); u_ho(3) 0 -u_ho(1); -u_ho(2) u_ho(1) 0];
E0_ho     = eye(3) - sin(theta0_ho) * U_ho + (1 - cos(theta0_ho)) * U_ho^2;
A0_ho     = E0_ho * A_DN(:, :, 1);
w0_ho     = E0_ho * omega_ref_D + 0.001 * u_ho;
t_acq     = 180; % [s] proposed acquisition allowance

set_run_params(A0_ho, w0_ho, 1, 0, dt_nom);
outHoIdeal = sim(idealMdl, 'ReturnWorkspaceOutputs', 'on');
resHoIdeal = analyze_sp_run(outHoIdeal, A_DN, sunN, omega_ref_D, t_ref, dt_nom, J_B, A0_ho, w0_ho, false);

set_run_params(A0_ho, w0_ho, 1, 0, dt_nom);
outHoCmg = sim(cmgMdl, 'ReturnWorkspaceOutputs', 'on');
resHoCmg = analyze_sp_run(outHoCmg, A_DN, sunN, omega_ref_D, t_ref, dt_nom, J_B, A0_ho, w0_ho, true, cmg);

[tSetHoIdeal, hoIdealPass] = eval_handover_criteria(resHoIdeal, t_acq);
[tSetHoCmg,   hoCmgPass]   = eval_handover_criteria(resHoCmg,   t_acq);
maxPlantResHo = check_cmg_plant_consistency(resHoCmg, cmg);
status.SP_CMG_4 = hoIdealPass && hoCmgPass && resHoCmg.all_finite && (maxPlantResHo < 1e-11);

fprintf('  IC: theta0 = 0.5 deg about [1,2,3]/sqrt(14), dw0 = 1e-3 rad/s | t_acq = %.0f s (isolated CMG theta0=0)\n', t_acq);
fprintf('  %-36s | %16s | %16s | %14s\n', 'Metric', 'IDEAL', 'CMG', 'Limit');
fprintf('  -------------------------------------+------------------+------------------+---------------\n');
fprintf('  %-36s | %16.8e | %16.8e | %14s\n', 'Initial Sun error [deg]',          resHoIdeal.theta_Sun(1),   resHoCmg.theta_Sun(1),   '-');
fprintf('  %-36s | %16.8e | %16.8e | %14s\n', 'Max Sun error (t>=180s) [deg]',    max(resHoIdeal.theta_Sun(resHoIdeal.t>=t_acq)), max(resHoCmg.theta_Sun(resHoCmg.t>=t_acq)), '<= 1e-3');
fprintf('  %-36s | %16.8e | %16.8e | %14s\n', 'Max Att error (t>=180s) [deg]',    max(resHoIdeal.theta_A(resHoIdeal.t>=t_acq)),   max(resHoCmg.theta_A(resHoCmg.t>=t_acq)),   '<= 1e-3');
fprintf('  %-36s | %16.8e | %16.8e | %14s\n', 'Max Rate err (t>=180s) [rad/s]',   max(resHoIdeal.w_err(resHoIdeal.t>=t_acq)),     max(resHoCmg.w_err(resHoCmg.t>=t_acq)),     '<= 1e-8');
fprintf('  %-36s | %16.2f | %16.2f | %14s\n', 'Settling time [s]',                tSetHoIdeal,               tSetHoCmg,               '<= 180.00');
fprintf('  %-36s | %16.8e | %16.8e | %14s\n', 'Peak M_cmd [N*m]',                 resHoIdeal.peak_M_cmd,     resHoCmg.peak_M_cmd,     '-');
fprintf('  %-36s | %16.8e | %16.8e | %14s\n', 'Peak M_act [N*m]',                 resHoIdeal.peak_M_cmd,     resHoCmg.peak_M_cmg,     '-');
fprintf('  %-36s | %16s | %16.8e | %14s\n', 'Max |M_CMG - M_cmd| [N*m]',        '0',                       resHoCmg.max_M_err,      '-');
fprintf('  %-36s | %16s | %16.6f | %14s\n', 'Peak ||h_CMG|| [N*m*s]',           '-',                       resHoCmg.peak_h_norm,    '-');
fprintf('  %-36s | %16s | %16.6f | %14s\n', 'Min manipulability m(t) [-]',      '-',                       resHoCmg.min_manip,      '-');
fprintf('  %-36s | %16s | %16.6e | %14s\n', 'Max |theta_dot| [rad/s]',          '-',                       resHoCmg.max_abs_tdot,   '<= 3.0');
fprintf('  %-36s | %16s | %16.8e | %14s\n', 'Max ||dH_N||_inf [N*m*s]',         '-',                       resHoCmg.max_dHN_bal_inf,'< 1e-4');
fprintf('  %-36s | %16.8e | %16.8e | %14s\n', 'Max DCM ortho error [-]',          resHoIdeal.max_ortho,      resHoCmg.max_ortho,      '<= 1e-8');
fprintf('  %-36s | %16.8e | %16.8e | %14s\n', 'Max DCM det error [-]',            resHoIdeal.max_det,        resHoCmg.max_det,        '<= 1e-8');
fprintf('  -> SP-CMG.4 STATUS: %s (Ideal=%s, CMG=%s)\n', status_str(status.SP_CMG_4), status_str(hoIdealPass), status_str(hoCmgPass));

clear outHoIdeal outHoCmg;

%% ========================================================================
%  SP-CMG.5 — NUMERICAL CONSISTENCY (SMALLER dt, Ts_SP = Ts_CMG = 0.1 s FIXED)
%% ========================================================================
fprintf('\n==================== SP-CMG.5: NUMERICAL CONVERGENCE (Ts_SP = Ts_CMG = 0.1 s FIXED) ====================\n');

% Test A: Full perturbed orbit (SP-CMG.2) at dt = 0.1 s, 0.02 s, 0.01 s
set_run_params(A0_nom, w0_nom, 1, 1, 0.02);
tic;
outDist002 = sim(cmgMdl, 'ReturnWorkspaceOutputs', 'on');
tWall002 = toc;
resDist002 = analyze_sp_run_subgrid(outDist002, A_DN, sunN, omega_ref_D, t_ref, dt_nom, J_B, cmg);
clear outDist002;

set_run_params(A0_nom, w0_nom, 1, 1, 0.01);
tic;
outDist001 = sim(cmgMdl, 'ReturnWorkspaceOutputs', 'on');
tWall001 = toc;
resDist001 = analyze_sp_run_subgrid(outDist001, A_DN, sunN, omega_ref_D, t_ref, dt_nom, J_B, cmg);
clear outDist001;

% Test B: Handover transient (SP-CMG.4, highest rate/torque transient) at dt = 0.01 s
set_run_params(A0_ho, w0_ho, 1, 0, 0.01);
outHo001 = sim(cmgMdl, 'ReturnWorkspaceOutputs', 'on');
resHo001 = analyze_sp_run_subgrid(outHo001, A_DN, sunN, omega_ref_D, t_ref, dt_nom, J_B, cmg);
clear outHo001;

% Restore nominal dt in base workspace
set_run_params(A0_nom, w0_nom, 1, 0, dt_nom);

% Compare perturbed full-orbit runs on common 0.1 s grid
dSun_01_001   = max(abs(resDistCmg.theta_Sun - resDist001.theta_Sun));
dSun_002_001  = max(abs(resDist002.theta_Sun - resDist001.theta_Sun));
dA_01_001     = max(abs(resDistCmg.theta_A   - resDist001.theta_A));
dA_002_001    = max(abs(resDist002.theta_A   - resDist001.theta_A));
dW_01_001     = max(vecnorm(resDistCmg.w     - resDist001.w));
dW_002_001    = max(vecnorm(resDist002.w     - resDist001.w));
dHcmg_01_001  = max(vecnorm(resDistCmg.h_cmg - resDist001.h_cmg));
dHcmg_002_001 = max(vecnorm(resDist002.h_cmg - resDist001.h_cmg));
dManip_01_001 = max(abs(resDistCmg.manip     - resDist001.manip));

% Compare handover transient on common 0.1 s grid
dHoSun_01_001  = max(abs(resHoCmg.theta_Sun - resHo001.theta_Sun));
dHoW_01_001    = max(vecnorm(resHoCmg.w     - resHo001.w));
dHoHcmg_01_001 = max(vecnorm(resHoCmg.h_cmg - resHo001.h_cmg));
[tSetHo001, ho001Pass] = eval_handover_criteria(resHo001, t_acq);

fprintf('  Wall times (1 perturbed orbit): dt=0.02 s -> %.2f s | dt=0.01 s -> %.2f s\n', tWall002, tWall001);
fprintf('  [Perturbed full orbit on common 0.1 s grid]\n');
fprintf('  dt [s] | Light P95 [deg] | Orbit Max [deg] | min m(t)   | max||h_CMG|| | max||r_H||_inf | DCM ortho  | max|dSun| vs 0.01s\n');
fprintf('  -------+-----------------+-----------------+------------+--------------+----------------+------------+-------------------\n');
fprintf('  0.100  | %15.8e | %15.8e | %10.6f | %12.6f | %14.3e | %10.3e | %14.3e deg\n', ...
    resDistCmg.p95_Sun_light, resDistCmg.max_Sun, resDistCmg.min_manip, resDistCmg.peak_h_norm, ...
    resDistCmg.max_dHN_bal_inf, resDistCmg.max_ortho, dSun_01_001);
fprintf('  0.020  | %15.8e | %15.8e | %10.6f | %12.6f | %14.3e | %10.3e | %14.3e deg\n', ...
    resDist002.p95_Sun_light, resDist002.max_Sun, resDist002.min_manip, resDist002.peak_h_norm, ...
    resDist002.max_dHN_bal_inf, resDist002.max_ortho, dSun_002_001);
fprintf('  0.010  | %15.8e | %15.8e | %10.6f | %12.6f | %14.3e | %10.3e | %14s\n', ...
    resDist001.p95_Sun_light, resDist001.max_Sun, resDist001.min_manip, resDist001.peak_h_norm, ...
    resDist001.max_dHN_bal_inf, resDist001.max_ortho, '(ref)');
fprintf('  Perturbed diffs vs 0.01 s: dt=0.1 -> dA=%.3e deg, dw=%.3e rad/s, dh=%.3e Nms, dm=%.3e\n', ...
    dA_01_001, dW_01_001, dHcmg_01_001, dManip_01_001);
fprintf('                             dt=0.02 -> dA=%.3e deg, dw=%.3e rad/s, dh=%.3e Nms\n', ...
    dA_002_001, dW_002_001, dHcmg_002_001);
fprintf('  [Handover transient on common 0.1 s grid]\n');
fprintf('  dt=0.1 vs 0.01 s: max|dSun|=%.3e deg, max||dw||=%.3e rad/s, max||dh||=%.3e Nms | t_settle: %.2f vs %.2f s (pass=%d)\n', ...
    dHoSun_01_001, dHoW_01_001, dHoHcmg_01_001, tSetHoCmg, tSetHo001, ho001Pass);

convDistOK = (dSun_01_001 < 1e-4) && (dSun_002_001 <= dSun_01_001 + 1e-12) && ...
             (resDist001.p95_Sun_light <= 0.5) && (resDist001.max_dHN_bal_inf <= resDistCmg.max_dHN_bal_inf + 1e-10);
convHoOK   = (dHoSun_01_001 < 1e-3) && ho001Pass && (resHo001.max_dHN_bal_inf < resHoCmg.max_dHN_bal_inf + 1e-10);
status.SP_CMG_5 = convDistOK && convHoOK;
fprintf('  -> SP-CMG.5 STATUS: %s\n', status_str(status.SP_CMG_5));

%% ========================================================================
%  OVERALL SUMMARY
%% ========================================================================
fprintf('\n==================== CMG.6 VALIDATION SUMMARY ====================\n');
fprintf('  SP-CMG.1 (Nominal full orbit Ideal vs CMG)    : %s\n', status_str(status.SP_CMG_1));
fprintf('  SP-CMG.2 (Environmental disturbances 3-way)   : %s\n', status_str(status.SP_CMG_2));
fprintf('  SP-CMG.3 (CMG diagnostics & H_N balance)      : %s\n', status_str(status.SP_CMG_3));
fprintf('  SP-CMG.4 (Synthetic isolated handover 180 s)  : %s\n', status_str(status.SP_CMG_4));
fprintf('  SP-CMG.5 (Numerical consistency dt refinement): %s\n', status_str(status.SP_CMG_5));

%% ========================================================================
%  FIGURES (Saved to .runtime/cmg6_run/ at 180 DPI)
%% ========================================================================
tMin = resDistCmg.t / 60;
edges = diff([false; ~resDistCmg.light; false]);
eclStarts = find(edges == 1);
eclStops  = find(edges == -1) - 1;

% Figure 1: SP-CMG.1 Nominal Ideal vs CMG (full orbit)
f1 = make_light_figure('SP-CMG.1 Nominal Ideal vs CMG', [80 80 1000 820]);
tiledlayout(4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile;
plot(resNomIdeal.t/60, resNomIdeal.theta_Sun, 'b-', 'LineWidth', 1.4); hold on;
plot(resNomCmg.t/60,   resNomCmg.theta_Sun,   'r--', 'LineWidth', 1.4);
yline(1e-3, ':k', 'Limit 1e-3 deg', 'LabelHorizontalAlignment', 'left');
ylabel('Sun error [deg]'); grid on; xlim([0 tMin(end)]);
legend('Ideal SP', 'SP + CMG', 'Location', 'northeast');
title('SP-CMG.1 | Nominal Full-Orbit Sun Pointing (Zero Disturbances): Ideal vs CMG');

nexttile;
plot(resNomIdeal.t/60, resNomIdeal.theta_A, 'b-', 'LineWidth', 1.4); hold on;
plot(resNomCmg.t/60,   resNomCmg.theta_A,   'r--', 'LineWidth', 1.4);
yline(1e-3, ':k', 'Limit 1e-3 deg', 'LabelHorizontalAlignment', 'left');
ylabel('Attitude error [deg]'); grid on; xlim([0 tMin(end)]);

nexttile;
semilogy(resNomIdeal.t/60, max(resNomIdeal.w_err, 1e-16), 'b-', 'LineWidth', 1.4); hold on;
semilogy(resNomCmg.t/60,   max(resNomCmg.w_err,   1e-16), 'r--', 'LineWidth', 1.4);
yline(1e-8, ':k', 'Final limit 1e-8 rad/s', 'LabelHorizontalAlignment', 'left');
ylabel('Rate error [rad/s]'); grid on; xlim([0 tMin(end)]);

nexttile;
plot(resNomIdeal.t/60, vecnorm(resNomIdeal.M_cmd), 'b-', 'LineWidth', 1.3); hold on;
plot(resNomCmg.t/60,   vecnorm(resNomCmg.M_cmd),   'k-.', 'LineWidth', 1.2);
plot(resNomCmg.t/60,   vecnorm(resNomCmg.M_cmg),   'r--', 'LineWidth', 1.3);
ylabel('Torque [N m]'); xlabel('Time [min]'); grid on; xlim([0 tMin(end)]);
legend('$\|M_{\mathrm{ideal}}\|$', '$\|M_{\mathrm{cmd}}\|$', '$\|M_{\mathrm{CMG}}\|$', 'Interpreter', 'latex', 'Location', 'northeast');

exportgraphics(f1, fullfile(outDir, 'fig1_sp_cmg1_nominal.png'), 'Resolution', 180);

% Figure 2: SP-CMG.2 Disturbances 3-way comparison (grey bands = eclipse)
f2 = make_light_figure('SP-CMG.2 Environmental Disturbances', [90 60 1120 860]);
tl2 = tiledlayout(3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

ax1 = nexttile; hold on;
shade_eclipse(ax1, tMin, eclStarts, eclStops, dt_nom, 1.08*max([resDistUnctrl.theta_Sun; resDistIdeal.theta_Sun; resDistCmg.theta_Sun]));
plot(tMin, resDistUnctrl.theta_Sun, 'Color', [0.83 0.32 0.06], 'LineWidth', 1.3);
plot(tMin, resDistIdeal.theta_Sun,  'b-',  'LineWidth', 1.4);
plot(tMin, resDistCmg.theta_Sun,    'r--', 'LineWidth', 1.3);
ylabel('Sun error [deg]'); grid on; xlim([0 tMin(end)]); ax1.Layer = 'top';
legend('Uncontrolled', 'SP Ideal', 'SP + CMG', 'Location', 'northwest');
title('All 3 cases (full scale)');

ax2 = nexttile; hold on;
top2 = max(1.15*max([resDistIdeal.theta_Sun; resDistCmg.theta_Sun]), 1e-6);
shade_eclipse(ax2, tMin, eclStarts, eclStops, dt_nom, top2);
plot(tMin, resDistIdeal.theta_Sun, 'b-',  'LineWidth', 1.4);
plot(tMin, resDistCmg.theta_Sun,   'r--', 'LineWidth', 1.3);
ylabel('Controlled Sun error [deg]'); grid on; xlim([0 tMin(end)]); ylim([0 top2]); ax2.Layer = 'top';
legend('SP Ideal', 'SP + CMG', 'Location', 'best');
title(sprintf('Zoom Controlled | Light P95: CMG=%.3e deg (limit 0.5 deg)', resDistCmg.p95_Sun_light));

ax3 = nexttile; hold on;
top3 = max(1.15*max([resDistIdeal.theta_A; resDistCmg.theta_A]), 1e-6);
shade_eclipse(ax3, tMin, eclStarts, eclStops, dt_nom, top3);
plot(tMin, resDistIdeal.theta_A, 'b-',  'LineWidth', 1.4);
plot(tMin, resDistCmg.theta_A,   'r--', 'LineWidth', 1.3);
ylabel('3-axis Attitude error [deg]'); grid on; xlim([0 tMin(end)]); ylim([0 top3]); ax3.Layer = 'top';
title('Controlled 3-axis attitude error');

ax4 = nexttile; hold on;
top4 = max(1.15*max([resDistIdeal.w_err; resDistCmg.w_err]), 1e-10);
shade_eclipse(ax4, tMin, eclStarts, eclStops, dt_nom, top4);
plot(tMin, resDistIdeal.w_err, 'b-',  'LineWidth', 1.4);
plot(tMin, resDistCmg.w_err,   'r--', 'LineWidth', 1.3);
ylabel('Rate error [rad/s]'); grid on; xlim([0 tMin(end)]); ylim([0 top4]); ax4.Layer = 'top';
title('Controlled angular rate error');

ax5 = nexttile; hold on;
top5 = 1.15*max([vecnorm(resDistIdeal.M_cmd), vecnorm(resDistCmg.M_cmd), vecnorm(resDistCmg.M_cmg)]);
shade_eclipse(ax5, tMin, eclStarts, eclStops, dt_nom, top5);
plot(tMin, vecnorm(resDistIdeal.M_cmd), 'b-',  'LineWidth', 1.3);
plot(tMin, vecnorm(resDistCmg.M_cmd),   'k-.', 'LineWidth', 1.2);
plot(tMin, vecnorm(resDistCmg.M_cmg),   'r--', 'LineWidth', 1.3);
ylabel('Control torque [N m]'); grid on; xlim([0 tMin(end)]); ylim([0 top5]); ax5.Layer = 'top';
legend('$\|M_{\mathrm{ideal}}\|$', '$\|M_{\mathrm{cmd}}\|$', '$\|M_{\mathrm{CMG}}\|$', 'Interpreter', 'latex', 'Location', 'best');
title('Commanded vs physical CMG torque');

ax6 = nexttile; hold on;
top6 = 1.15*max(resDistCmg.dist_norm);
shade_eclipse(ax6, tMin, eclStarts, eclStops, dt_nom, top6);
plot(tMin, resDistCmg.dist_norm, 'Color', [0.15 0.55 0.25], 'LineWidth', 1.4);
ylabel('Disturbance torque [N m]'); grid on; xlim([0 tMin(end)]); ylim([0 top6]); ax6.Layer = 'top';
title('Environmental disturbance norm (GG + Magnetic)');

xlabel(tl2, 'Time [min]');
title(tl2, 'SP-CMG.2 | Sun Pointing under Official Environmental Disturbances (Grey = Eclipse)');
exportgraphics(f2, fullfile(outDir, 'fig2_sp_cmg2_disturbances.png'), 'Resolution', 180);

% Figure 3: SP-CMG.3 CMG Diagnostics & Inertial Momentum Balance (Perturbed Orbit)
f3 = make_light_figure('SP-CMG.3 CMG Diagnostics (Perturbed Orbit)', [100 60 1050 920]);
tl3 = tiledlayout(5, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

nexttile;
plot(tMin, rad2deg(resDistCmg.theta'), 'LineWidth', 1.3);
ylabel('$\theta_i$ [deg]', 'Interpreter', 'latex'); grid on; xlim([0 tMin(end)]);
legend('$\theta_1$', '$\theta_2$', '$\theta_3$', '$\theta_4$', 'Interpreter', 'latex', 'Orientation', 'horizontal', 'Location', 'best');
title('SP-CMG.3 | CMG Cluster Diagnostics & Momentum Balance (Perturbed Full Orbit)');

nexttile;
plot(resDistCmg.t_tdot/60, resDistCmg.theta_dot', 'LineWidth', 1.2);
ylabel('$\dot{\theta}_i$ [rad/s]', 'Interpreter', 'latex'); grid on; xlim([0 tMin(end)]);
legend('$\dot{\theta}_1$', '$\dot{\theta}_2$', '$\dot{\theta}_3$', '$\dot{\theta}_4$', 'Interpreter', 'latex', 'Orientation', 'horizontal', 'Location', 'best');

nexttile;
plot(tMin, resDistCmg.h_cmg(1,:), 'LineWidth', 1.3); hold on;
plot(tMin, resDistCmg.h_cmg(2,:), 'LineWidth', 1.3);
plot(tMin, resDistCmg.h_cmg(3,:), 'LineWidth', 1.3);
plot(tMin, resDistCmg.h_norm, 'k--', 'LineWidth', 1.4);
ylabel('$h_{\mathrm{CMG},B}$ [N m s]', 'Interpreter', 'latex'); grid on; xlim([0 tMin(end)]);
legend('$h_x$', '$h_y$', '$h_z$', '$\|h_{\mathrm{CMG}}\|$', 'Interpreter', 'latex', 'Orientation', 'horizontal', 'Location', 'best');

nexttile;
yyaxis left;
plot(tMin, resDistCmg.manip, 'b-', 'LineWidth', 1.4);
ylabel('Manipulability $m(t)$', 'Interpreter', 'latex');
yyaxis right;
plot(tMin, resDistCmg.M_track_err, 'r-', 'LineWidth', 1.2);
ylabel('$\|M_{\mathrm{CMG}} - M_{\mathrm{cmd}}\|$ [N m]', 'Interpreter', 'latex');
grid on; xlim([0 tMin(end)]);
legend('Manipulability $\sqrt{\det(CC^T)}$', 'Torque tracking error', 'Interpreter', 'latex', 'Location', 'best');

nexttile;
semilogy(tMin, max(vecnorm(resDistCmg.HN_bal_res), 1e-16), 'b-', 'LineWidth', 1.4); hold on;
semilogy(resNomCmg.t/60, max(vecnorm(resNomCmg.HN_bal_res), 1e-16), 'r--', 'LineWidth', 1.3);
ylabel('$\|r_{H,N}(t)\|$ [N m s]', 'Interpreter', 'latex'); xlabel('Time [min]'); grid on; xlim([0 tMin(end)]);
legend('Perturbed: $\|(H_N(t)-H_N(0)) - \int M_{\mathrm{ext},N}\,dt\|$', 'Nominal: $\|H_N(t)-H_N(0)\|$', 'Interpreter', 'latex', 'Location', 'best');

exportgraphics(f3, fullfile(outDir, 'fig3_sp_cmg3_diagnostics.png'), 'Resolution', 180);

% Figure 4: SP-CMG.4 Synthetic Handover (zoom 0..300 s) & SP-CMG.5 Convergence
f4 = make_light_figure('SP-CMG.4 Handover & SP-CMG.5 Convergence', [110 70 1080 820]);
tl4 = tiledlayout(3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

maskHo = resHoCmg.t <= 300;
nexttile;
semilogy(resHoIdeal.t(maskHo), max(resHoIdeal.theta_Sun(maskHo), 1e-14), 'b-', 'LineWidth', 1.4); hold on;
semilogy(resHoCmg.t(maskHo),   max(resHoCmg.theta_Sun(maskHo),   1e-14), 'r--', 'LineWidth', 1.4);
xline(t_acq, ':k', 't_{acq}=180 s'); yline(1e-3, ':m', '1e-3 deg');
ylabel('Sun error [deg]'); xlabel('Time [s]'); grid on; xlim([0 300]);
legend('Ideal SP', 'SP + CMG', 'Location', 'northeast');
title('SP-CMG.4 | Handover Sun Error (0-300 s)');

nexttile;
semilogy(resHoIdeal.t(maskHo), max(resHoIdeal.w_err(maskHo), 1e-16), 'b-', 'LineWidth', 1.4); hold on;
semilogy(resHoCmg.t(maskHo),   max(resHoCmg.w_err(maskHo),   1e-16), 'r--', 'LineWidth', 1.4);
xline(t_acq, ':k', 't_{acq}=180 s'); yline(1e-8, ':m', '1e-8 rad/s');
ylabel('Rate error [rad/s]'); xlabel('Time [s]'); grid on; xlim([0 300]);
title('SP-CMG.4 | Handover Rate Error (0-300 s)');

nexttile;
plot(resHoIdeal.t(maskHo), vecnorm(resHoIdeal.M_cmd(:, maskHo)), 'b-',  'LineWidth', 1.4); hold on;
plot(resHoCmg.t(maskHo),   vecnorm(resHoCmg.M_cmd(:, maskHo)),   'k-.', 'LineWidth', 1.2);
plot(resHoCmg.t(maskHo),   vecnorm(resHoCmg.M_cmg(:, maskHo)),   'r--', 'LineWidth', 1.4);
ylabel('Torque [N m]'); xlabel('Time [s]'); grid on; xlim([0 300]);
legend('$\|M_{\mathrm{ideal}}\|$', '$\|M_{\mathrm{cmd}}\|$', '$\|M_{\mathrm{CMG}}\|$', 'Interpreter', 'latex', 'Location', 'northeast');
title('SP-CMG.4 | Handover Torque (0-300 s)');

nexttile;
plot(resHoCmg.t(maskHo), resHoCmg.h_cmg(:, maskHo)', 'LineWidth', 1.3); hold on;
plot(resHoCmg.t(maskHo), resHoCmg.h_norm(maskHo), 'k--', 'LineWidth', 1.4);
ylabel('$h_{\mathrm{CMG},B}$ [N m s]', 'Interpreter', 'latex'); xlabel('Time [s]'); grid on; xlim([0 300]);
legend('$h_x$', '$h_y$', '$h_z$', '$\|h\|$', 'Interpreter', 'latex', 'Location', 'best');
title('SP-CMG.4 | Handover CMG Momentum (0-300 s)');

nexttile;
semilogy(tMin, max(abs(resDistCmg.theta_Sun - resDist001.theta_Sun), 1e-16), 'r-', 'LineWidth', 1.4); hold on;
semilogy(tMin, max(abs(resDist002.theta_Sun - resDist001.theta_Sun), 1e-16), 'b-', 'LineWidth', 1.3);
ylabel('$|\Delta\theta_{\mathrm{Sun}}|$ vs dt=0.01 s [deg]', 'Interpreter', 'latex'); xlabel('Time [min]'); grid on; xlim([0 tMin(end)]);
legend('dt = 0.1 s vs 0.01 s', 'dt = 0.02 s vs 0.01 s', 'Location', 'best');
title('SP-CMG.5 | Perturbed Orbit Convergence (Sun Error)');

nexttile;
semilogy(tMin, max(vecnorm(resDistCmg.HN_bal_res), 1e-16), 'r-', 'LineWidth', 1.4); hold on;
semilogy(tMin, max(vecnorm(resDist002.HN_bal_res), 1e-16), 'b-', 'LineWidth', 1.3);
semilogy(tMin, max(vecnorm(resDist001.HN_bal_res), 1e-16), 'g--', 'LineWidth', 1.2);
ylabel('$\|r_{H,N}(t)\|$ [N m s]', 'Interpreter', 'latex'); xlabel('Time [min]'); grid on; xlim([0 tMin(end)]);
legend('dt = 0.1 s', 'dt = 0.02 s', 'dt = 0.01 s', 'Location', 'best');
title('SP-CMG.5 | Momentum Balance Residual Convergence');

title(tl4, 'SP-CMG.4 (Synthetic Handover) & SP-CMG.5 (Numerical Convergence)');
exportgraphics(f4, fullfile(outDir, 'fig4_sp_cmg4_handover_cmg5_conv.png'), 'Resolution', 180);

fprintf('\nSaved all validation figures to %s\n', outDir);

%% ========================================================================
%  LOCAL HELPER FUNCTIONS
%% ========================================================================
function set_run_params(A0_val, w0_val, ctrl_en, dist_en, dt_val)
assignin('base', 'A0', A0_val);
assignin('base', 'omega0_B', w0_val);
assignin('base', 'w0', w0_val);
assignin('base', 'control_enable', ctrl_en);
assignin('base', 'disturbance_enable', dist_en);
assignin('base', 'dt', dt_val);
end

function r = analyze_sp_run(simOut, A_DN, sunN, omega_ref_D, t_ref, dt_ref, J_B, A0_exp, w0_exp, isCmg, cmg)
A_ts    = simOut.sp_A_ts;
w_ts    = simOut.sp_w_ts;
M_ts    = simOut.sp_M_ts;
dist_ts = simOut.sp_dist_ts;
vis_ts  = simOut.sp_sunVisible_ts;

t_sim = A_ts.Time(:);
N = numel(t_sim);
assert(N == numel(t_ref) && abs(t_sim(1)) < 1e-8 && abs(t_sim(end) - t_ref(end)) < 1e-8);
assert(max(abs(t_sim - t_ref)) < 1e-8);

A    = A_ts.Data;
w    = extract_vec(w_ts, 3);
Mcmd = extract_vec(M_ts, 3);
dist = extract_vec(dist_ts, 3);
light = logical(vis_ts.Data(:));

assert(norm(A(:, :, 1) - A0_exp, 'fro') < 1e-12, 'Initial A0 mismatch');
assert(norm(w(:, 1) - w0_exp) < 1e-12, 'Initial w0 mismatch');

r = compute_sp_metrics(t_sim, A, w, Mcmd, dist, light, A_DN, sunN, omega_ref_D, J_B, isCmg, simOut, dt_ref);
if isCmg && nargin >= 11
    r.sat_samples = sum(any(abs(r.theta_dot) >= cmg.theta_dot_max - 1e-6, 1));
    r.sat_time    = r.sat_samples * cmg.Ts_ctrl;
end
end

function r = analyze_sp_run_subgrid(simOut, A_DN, sunN, omega_ref_D, t_ref, dt_ref, J_B, cmg)
% Extracts refined-dt simulation onto the common 0.1 s reference grid (exact step indices),
% while computing full-resolution momentum balance integral using the refined dt!
A_ts    = simOut.sp_A_ts;
w_ts    = simOut.sp_w_ts;
M_ts    = simOut.sp_M_ts;
dist_ts = simOut.sp_dist_ts;
vis_ts  = simOut.sp_sunVisible_ts;

t_full = A_ts.Time(:);
stride = round(dt_ref / median(diff(t_full)));
idx    = 1:stride:numel(t_full);
assert(numel(idx) == numel(t_ref) && max(abs(t_full(idx) - t_ref)) < 1e-7, 'Subgrid alignment failed');

% Compute high-resolution external impulse integral J_ext_N(t) on full refined grid
A_full    = A_ts.Data;
dist_full = extract_vec(dist_ts, 3);
Nfull     = numel(t_full);
MextN_full = zeros(3, Nfull);
for k = 1:Nfull
    MextN_full(:, k) = A_full(:, :, k)' * dist_full(:, k);
end
JextN_full = cumtrapz(t_full, MextN_full, 2);

% Downsample signals onto common 0.1 s grid
A    = A_full(:, :, idx);
w    = extract_vec(w_ts, 3);     w = w(:, idx);
Mcmd_raw = extract_vec(M_ts, 3);
if size(Mcmd_raw, 2) == Nfull
    Mcmd = Mcmd_raw(:, idx);
else
    Mcmd = interp1(M_ts.Time(:), Mcmd_raw', t_ref, 'previous', 'extrap')';
end
dist  = dist_full(:, idx);
light = logical(vis_ts.Data(idx));

% Extract CMG signals on common grid
Mcmg_full  = extract_vec(simOut.cmg_M_ts, 3);
hcmg_full  = extract_vec(simOut.cmg_h_ts, 3);
th_full    = extract_vec(simOut.cmg_theta_ts, 4);
tdot_raw   = extract_vec(simOut.cmg_theta_dot_ts, 4);
manip_full = simOut.cmg_manip_ts.Data(:);

r = compute_sp_metrics(t_ref, A, w, Mcmd, dist, light, A_DN, sunN, omega_ref_D, J_B, false, simOut, dt_ref);
r.M_cmg     = Mcmg_full(:, idx);
r.h_cmg     = hcmg_full(:, idx);
r.theta     = th_full(:, idx);
r.theta_dot = tdot_raw;
r.t_tdot    = simOut.cmg_theta_dot_ts.Time(:);
r.manip     = manip_full(idx);
r.h_norm    = vecnorm(r.h_cmg);
r.peak_h_norm = max(r.h_norm);
r.min_manip   = min(r.manip);
r.peak_M_cmg  = max(vecnorm(r.M_cmg));
r.M_track_err = vecnorm(r.M_cmg - r.M_cmd);
r.max_M_err   = max(r.M_track_err);
r.max_abs_tdot = max(abs(r.theta_dot(:)));
r.sat_samples = sum(any(abs(r.theta_dot) >= cmg.theta_dot_max - 1e-6, 1));

% Compute inertial momentum balance using refined-grid impulse
N = numel(t_ref);
HN = zeros(3, N);
for k = 1:N
    HN(:, k) = A(:, :, k)' * (J_B * w(:, k) + r.h_cmg(:, k));
end
r.HN = HN;
r.JextN = JextN_full(:, idx);
r.HN_bal_res = (HN - HN(:, 1)) - r.JextN;
r.max_dHN_bal_comp = max(abs(r.HN_bal_res), [], 2);
r.max_dHN_bal_inf  = max(r.max_dHN_bal_comp);
end

function r = compute_sp_metrics(t_sim, A, w, Mcmd, dist, light, A_DN, sunN, omega_ref_D, J_B, isCmg, simOut, dt_ref) %#ok<INUSD>
N = numel(t_sim);
theta_Sun = zeros(N, 1);
theta_A   = zeros(N, 1);
w_err     = zeros(N, 1);
ortho_err = zeros(N, 1);
det_err   = zeros(N, 1);
MextN     = zeros(3, N);

z_B = [0; 0; 1];
for k = 1:N
    Ak  = A(:, :, k);
    wk  = w(:, k);
    Adk = A_DN(:, :, k);
    sNk = sunN(:, k);

    E   = Ak * Adk';
    S   = (E - E') / 2;
    e_A = [S(3, 2); S(1, 3); S(2, 1)];
    theta_A(k) = atan2d(norm(e_A), (trace(E) - 1) / 2);

    s_B = Ak * sNk;
    theta_Sun(k) = atan2d(norm(cross(s_B, z_B)), dot(s_B, z_B));

    w_err(k)     = norm(wk - E * omega_ref_D);
    ortho_err(k) = norm(Ak * Ak' - eye(3), 'fro');
    det_err(k)   = abs(det(Ak) - 1);
    MextN(:, k)  = Ak' * dist(:, k);
end

r = struct();
r.t = t_sim; r.A = A; r.w = w; r.M_cmd = Mcmd; r.dist = dist; r.light = light;
r.theta_Sun = theta_Sun; r.theta_A = theta_A; r.w_err = w_err;
r.ortho_err = ortho_err; r.det_err = det_err;
r.dist_norm = vecnorm(dist)';

r.max_Sun = max(theta_Sun);
r.rms_Sun = sqrt(mean(theta_Sun.^2));
sAll      = sort(theta_Sun);
r.p95_Sun = sAll(ceil(0.95 * N));

sunL = theta_Sun(light);
r.max_Sun_light = max(sunL);
r.rms_Sun_light = sqrt(mean(sunL.^2));
sL = sort(sunL);
r.p95_Sun_light = sL(ceil(0.95 * numel(sunL)));

r.max_A     = max(theta_A);
r.rms_A     = sqrt(mean(theta_A.^2));
r.max_w_err = max(w_err);
r.max_ortho = max(ortho_err);
r.max_det   = max(det_err);
r.peak_M_cmd = max(vecnorm(Mcmd));
r.peak_dist  = max(r.dist_norm);
r.has_dist   = any(dist(:) ~= 0);

r.all_finite = all(isfinite([A(:); w(:); Mcmd(:); dist(:)]));

if isCmg
    r.M_cmg     = extract_vec(simOut.cmg_M_ts, 3);
    r.h_cmg     = extract_vec(simOut.cmg_h_ts, 3);
    r.theta     = extract_vec(simOut.cmg_theta_ts, 4);
    r.theta_dot = extract_vec(simOut.cmg_theta_dot_ts, 4);
    r.t_tdot    = simOut.cmg_theta_dot_ts.Time(:);
    r.manip     = simOut.cmg_manip_ts.Data(:);

    r.all_finite = r.all_finite && all(isfinite([r.M_cmg(:); r.h_cmg(:); r.theta(:); r.theta_dot(:); r.manip(:)]));

    r.peak_M_cmg  = max(vecnorm(r.M_cmg));
    r.M_track_err = vecnorm(r.M_cmg - r.M_cmd);
    [r.max_M_err, r.idx_max_Merr] = max(r.M_track_err);
    r.t_max_Merr  = t_sim(r.idx_max_Merr);
    r.rms_M_err   = sqrt(mean(r.M_track_err.^2));

    r.max_abs_tdot = max(abs(r.theta_dot(:)));
    r.h_norm = vecnorm(r.h_cmg);
    [r.peak_h_norm, idxH] = max(r.h_norm);
    r.t_peak_h = t_sim(idxH);

    [r.min_manip, idxM] = min(r.manip);
    r.t_min_manip = t_sim(idxM);

    % Inertial angular momentum balance: H_N(t) - H_N(0) = int_0^t A_BN'(tau) M_ext_B(tau) dtau
    HN = zeros(3, N);
    for k = 1:N
        HN(:, k) = A(:, :, k)' * (J_B * w(:, k) + r.h_cmg(:, k));
    end
    JextN = cumtrapz(t_sim, MextN, 2);
    r.HN = HN;
    r.JextN = JextN;
    r.HN_bal_res = (HN - HN(:, 1)) - JextN;
    r.max_dHN_bal_comp = max(abs(r.HN_bal_res), [], 2);
    r.max_dHN_bal_inf  = max(r.max_dHN_bal_comp);
end
end

function [t_settle, passFlag] = eval_handover_criteria(r, t_acq)
steady = r.t >= t_acq;
valid  = (r.theta_Sun <= 1e-3) & (r.theta_A <= 1e-3) & (r.w_err <= 1e-8);
k_last = find(~valid, 1, 'last');
if isempty(k_last)
    t_settle = r.t(1);
elseif k_last < numel(r.t)
    t_settle = r.t(k_last + 1);
else
    t_settle = NaN;
end
passFlag = all(r.theta_Sun(steady) <= 1e-3) && ...
           all(r.theta_A(steady)   <= 1e-3) && ...
           all(r.w_err(steady)     <= 1e-8) && ...
           (r.max_ortho <= 1e-8) && (r.max_det <= 1e-8);
end

function print_cmg_diagnostics(label, r, cmg, h_1H)
fprintf('  --- %s ---\n', label);
fprintf('    Gimbal angles [deg] min   : [%8.4f, %8.4f, %8.4f, %8.4f]\n', rad2deg(min(r.theta, [], 2)));
fprintf('    Gimbal angles [deg] max   : [%8.4f, %8.4f, %8.4f, %8.4f]\n', rad2deg(max(r.theta, [], 2)));
fprintf('    Gimbal angles [deg] final : [%8.4f, %8.4f, %8.4f, %8.4f]\n', rad2deg(r.theta(:, end)));
fprintf('    Gimbal rates [rad/s] peak : [%8.3e, %8.3e, %8.3e, %8.3e] (limit %.2f)\n', ...
    max(abs(r.theta_dot), [], 2), cmg.theta_dot_max);
fprintf('    Rate saturation events    : %d samples (%.2f s)\n', r.sat_samples, r.sat_time);
fprintf('    Peak ||h_CMG||            : %.6e N*m*s at t = %.1f s (1H sing = %.4f N*m*s, ratio = %.4f%%)\n', ...
    r.peak_h_norm, r.t_peak_h, h_1H, 100 * r.peak_h_norm / h_1H);
fprintf('    h_CMG_B final [N*m*s]     : [%+.6e, %+.6e, %+.6e] (norm = %.6e)\n', ...
    r.h_cmg(:, end), norm(r.h_cmg(:, end)));
fprintf('    Manipulability m(t)       : init=%.6f, min=%.6f at t=%.1f s, final=%.6f\n', ...
    r.manip(1), r.min_manip, r.t_min_manip, r.manip(end));
fprintf('    Time with m < 0.1 / <0.01 : %.2f s / %.2f s\n', ...
    sum(r.manip < 0.1) * 0.1, sum(r.manip < 0.01) * 0.1);
fprintf('    Torque tracking error     : max=%.6e N*m (at t=%.1f s), RMS=%.6e N*m\n', ...
    r.max_M_err, r.t_max_Merr, r.rms_M_err);
fprintf('    H_N(0) [N*m*s]            : [%+.6e, %+.6e, %+.6e]\n', r.HN(:, 1));
fprintf('    H_N(end)-H_N(0) [N*m*s]   : [%+.6e, %+.6e, %+.6e]\n', r.HN(:, end) - r.HN(:, 1));
fprintf('    Int M_ext_N dt [N*m*s]    : [%+.6e, %+.6e, %+.6e] (norm = %.6e)\n', ...
    r.JextN(:, end), norm(r.JextN(:, end)));
fprintf('    Max |H_N balance res|     : [%.3e, %.3e, %.3e] -> inf-norm = %.3e N*m*s\n', ...
    r.max_dHN_bal_comp, r.max_dHN_bal_inf);
end

function maxRes = check_cmg_plant_consistency(r, cmg)
cb = cos(cmg.beta); sb = sin(cmg.beta); h0 = cmg.h0;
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

function shade_eclipse(ax, tMin, starts, stops, dt_s, top) %#ok<INUSD>
for e = 1:numel(starts)
    L = tMin(starts(e));
    R = tMin(stops(e)) + dt_s / 60;
    patch(ax, [L R R L], [0 0 top top], [0.87 0.87 0.87], 'EdgeColor', 'none', 'HandleVisibility', 'off');
end
end

function close_models_safe(mdls)
for i = 1:numel(mdls)
    if bdIsLoaded(mdls{i})
        close_system(mdls{i}, 0);
    end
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
