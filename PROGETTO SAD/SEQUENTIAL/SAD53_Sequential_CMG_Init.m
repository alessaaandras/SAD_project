function cfg = SAD53_Sequential_CMG_Init(options)
% SAD-53 | SEQUENTIAL MISSION INITIALIZATION (DETUMBLING -> SLEW -> SUN POINTING + CMG)
% Standalone, non-colliding initialization script that coordinates official
% project parameters without modifying any original script or model.
%
% Frozen nominal configuration:
%   - Orbit: SSO h = 694 km, J2 propagation, IGRF-14 (epoch 2027-03-20 20:25 UTC)
%   - Initial state:
%       A0 = eye(3)                        (Sun along +X_N -> +X_B, 90 deg from +Z_B)
%       omega0_B = deg2rad([0.10; -0.08; 0.06])  [rad/s]
%       cmg.theta0 = zeros(4, 1)           [rad]
%   - Controllers (ALL at Ts = 0.1 s, separate non-colliding gains):
%       Detumbling:   K_det = 10 N*m*s/rad, omega_threshold = deg2rad(0.02) rad/s
%       Slew:         wn_slew = 0.075 rad/s, zeta_slew = 1 (Kp_slew, Kd_slew)
%       Sun Pointing: wn_sp   = 0.100 rad/s, zeta_sp   = 1 (Kp_sp,   Kd_sp)
%   - Mission Supervisor (unidirectional latched, zero forced timeouts, Ts = 0.1 s):
%       1 -> 2 (Detumbling -> Slew):   ||omega_meas|| <= 0.02 deg/s for >= 5.0 s
%       2 -> 3 (Slew -> Sun Pointing): theta_A <= 0.5 deg AND ||omega_err|| <= 1e-3 rad/s for >= 5.0 s
%   - CMG: 4x Airbus CMG 15-45 S (h0 = 15 Nms, beta = acos(1/sqrt(3)),
%          theta_dot_max = 3.0 rad/s derived, lambda0 = 0.01, alpha = 10, Ts_ctrl = 0.1 s)
%   - Frame: Body frame B, DCM N -> B; SI units throughout.

arguments
    options.Disturbances (1,1) double {mustBeMember(options.Disturbances, [0, 1])} = 0
    options.TimeStep (1,1) double {mustBePositive, mustBeFinite} = 0.1
    options.Duration double = []
    options.PushToBase (1,1) logical = true
end

seqDir     = fileparts(mfilename('fullpath'));
projectDir = fileparts(seqDir);
cmgDir     = fullfile(projectDir, 'CMG');
spDir      = fullfile(projectDir, 'SUN POINTING');
funcDir    = fullfile(projectDir, 'functions');

% Explicit operational paths only (no genpath, no savepath)
oldPath = path;
restorePath = onCleanup(@() path(oldPath)); %#ok<NASGU>
addpath(funcDir);
addpath(cmgDir);

oldVis = get(groot, 'DefaultFigureVisible');
set(groot, 'DefaultFigureVisible', 'off');
restoreVis = onCleanup(@() set(groot, 'DefaultFigureVisible', oldVis)); %#ok<NASGU>

%% 1. Official orbit, environment & sensors (J2 + IGRF-14, equinox epoch)
figsBefore = findall(0, 'Type', 'figure');
mainData = runIsolatedMain(fullfile(projectDir, 'SAD53_MAIN_SCRIPT.m'));
figsAfter = findall(0, 'Type', 'figure');
newFigs = setdiff(figsAfter, figsBefore);
if ~isempty(newFigs); close(newFigs); end

%% 2. Sun Pointing guidance & controller (wn_sp = 0.100 rad/s, zeta_sp = 1)
spData = runIsolatedSP(fullfile(spDir, 'SAD53_SP_Init.m'));

%% 3. CMG cluster (4x Airbus CMG 15-45 S, theta0 = zeros(4,1), Ts = 0.1 s)
cmgData = runIsolatedCMG(fullfile(cmgDir, 'SAD53_CMG_Init.m'));

%% 4. Strict physical consistency checks
J_B    = mainData.J_B;
Jinv_B = inv(J_B); %#ok<MINV>
I      = J_B;
assert(norm(J_B - spData.J_B, 'fro') < 1e-12,  'Inertia mismatch: MAIN vs SP');
assert(norm(J_B - cmgData.J_B, 'fro') < 1e-12, 'Inertia mismatch: MAIN vs CMG');
assert(abs(spData.T - mainData.T) < 1e-6,      'Orbital period mismatch: MAIN vs SP');
assert(abs(spData.wn - 0.100) < 1e-15 && abs(spData.zeta - 1.0) < 1e-15);
assert(abs(spData.Ts_SP - 0.1) < 1e-15 && abs(cmgData.cmg.Ts_ctrl - 0.1) < 1e-15);
assert(~isfield(mainData.Sensors.Gyro, 'g'), 'Unexpected alias field in Sensors.Gyro');

%% 5. Mission initial conditions (frozen)
A0       = eye(3);                                % [-] DCM N -> B at t = 0
omega0_B = deg2rad([0.10; -0.08; 0.06]);          % [rad/s] nominal tumbling rate
w0       = omega0_B;

% Verify initial solar misalignment (equinox sunN(0) = [1;0;0], target z_B = [0;0;1])
sN0 = spData.sunN(:, 1);
sB0 = A0 * sN0;
sunErr0_deg = atan2d(norm(cross(sB0, [0;0;1])), dot(sB0, [0;0;1]));
assert(abs(sunErr0_deg - 90.0) < 1e-10, 'Expected 90 deg initial solar misalignment at A0=I');

%% 6. Non-colliding controller parameters (no ambiguous global Kp/Kd!)
% Detumbling (original colleague law: M_det_B = -K_det * A_SB' * omega_S_meas)
K_det           = 10;                  % [N*m*s/rad]
omega_threshold = deg2rad(0.02);       % [rad/s] original diagnostic threshold

% Slew (CMG.5 approved tuning: wn = 0.075 rad/s, zeta = 1)
wn_slew     = 0.075;                   % [rad/s]
zeta_slew   = 1.0;                     % [-]
Kp_slew     = wn_slew^2 * J_B;         % [N*m]
Kd_slew     = 2 * zeta_slew * wn_slew * J_B; % [N*m*s/rad]
Ts_slew     = 0.1;                     % [s]
A_ref       = [0 0 -1; 0 1 0; 1 0 0];  % [-] 90 deg rotation about +Y_B
omega_ref_B = zeros(3, 1);             % [rad/s]

% Sun Pointing (original SP tuning: wn = 0.100 rad/s, zeta = 1)
wn_sp       = spData.wn;               % [rad/s] = 0.100
zeta_sp     = spData.zeta;             % [-]     = 1.0
Kp_sp       = spData.Kp;               % [N*m]
Kd_sp       = spData.Kd;               % [N*m*s/rad]
Ts_SP       = spData.Ts_SP;            % [s]     = 0.1
A_DN        = spData.A_DN;
A_DN_ts     = spData.A_DN_ts;
sunN        = spData.sunN;
sunN_ts     = spData.sunN_ts;
omega_ref_D = spData.omega_ref_D;
t_guid      = spData.t(:);

% Sanity check terminal Slew target vs Sun Pointing initial reference
assert(norm(A_ref - A_DN(:, :, 1), 'fro') < 1e-14, 'A_ref must match A_DN(0)');

%% 7. Mission Supervisor parameters (Ts = 0.1 s, strict >= 5.0 s dwell)
sup = struct();
sup.Ts                 = 0.1;              % [s] supervisor discrete update period
sup.t_dwell            = 5.0;              % [s] required consecutive persistence
sup.N_dwell            = round(sup.t_dwell / sup.Ts); % 50 samples -> exact 5.0 s elapsed before UD_mode switches
sup.omega_det_thr      = deg2rad(0.02);    % [rad/s] Transition 1 -> 2 threshold
sup.theta_slew_thr_deg = 0.5;              % [deg]   Transition 2 -> 3 attitude threshold
sup.omega_slew_thr     = 1e-3;             % [rad/s] Transition 2 -> 3 rate threshold

%% 8. Simulation horizon & environment switches (official inputs cover >= 1 full orbit)
dt   = options.TimeStep;
T    = mainData.T;
if isempty(options.Duration)
    tEnd = mainData.tEnd;                  % ceil(T/0.1)*0.1 = 5918.9 s (>= T)
else
    tEnd = options.Duration;
end
assert(mainData.rN_ts.Time(end) >= tEnd && mainData.BN_ts.Time(end) >= tEnd && ...
       A_DN_ts.Time(end) >= tEnd, 'Official time series do not cover full tEnd.');

disturbance_enable = options.Disturbances;
control_enable     = 1;

%% 9. Pack configuration struct (NO ambiguous Kp / Kd fields!)
cfg = struct();
cfg.J_B = J_B; cfg.Jinv_B = Jinv_B; cfg.I = I;
cfg.A0 = A0; cfg.omega0_B = omega0_B; cfg.w0 = w0;
cfg.sunErr0_deg = sunErr0_deg;
cfg.T = T; cfg.dt = dt; cfg.tEnd = tEnd; cfg.t_guid = t_guid;
cfg.mu = mainData.mu; cfg.RE = mainData.RE;
cfg.omegaSun = mainData.omegaSun; cfg.epsilon = mainData.epsilon;
cfg.m_res_B = mainData.m_res_B;
cfg.rN_ts = mainData.rN_ts; cfg.vN_ts = mainData.vN_ts; cfg.BN_ts = mainData.BN_ts;
cfg.Sensors = mainData.Sensors;
cfg.cmg = cmgData.cmg;
cfg.K_det = K_det; cfg.omega_threshold = omega_threshold;
cfg.wn_slew = wn_slew; cfg.zeta_slew = zeta_slew;
cfg.Kp_slew = Kp_slew; cfg.Kd_slew = Kd_slew; cfg.Ts_slew = Ts_slew;
cfg.A_ref = A_ref; cfg.omega_ref_B = omega_ref_B;
cfg.wn_sp = wn_sp; cfg.zeta_sp = zeta_sp;
cfg.Kp_sp = Kp_sp; cfg.Kd_sp = Kd_sp; cfg.Ts_SP = Ts_SP;
cfg.A_DN = A_DN; cfg.A_DN_ts = A_DN_ts; cfg.sunN = sunN; cfg.sunN_ts = sunN_ts;
cfg.omega_ref_D = omega_ref_D;
cfg.sup = sup;
cfg.disturbance_enable = disturbance_enable;
cfg.control_enable = control_enable;

if options.PushToBase
    fns = fieldnames(cfg);
    for k = 1:numel(fns)
        assignin('base', fns{k}, cfg.(fns{k}));
    end
    % Explicitly clear any stale ambiguous Kp/Kd/Sensor/sensors in base workspace
    evalin('base', 'clear Kp Kd Sensor sensors');
end

fprintf('SAD53_Sequential_CMG_Init ready | A0=I (SunErr0=%.2f deg) | w0=[0.10 -0.08 0.06] deg/s | K_det=%.0f | wn_slew=%.3f | wn_sp=%.3f | Ts=0.1 s | N_dwell=%d (%.1f s) | dist=%d | tEnd=%.1f s\n', ...
    sunErr0_deg, K_det, wn_slew, wn_sp, sup.N_dwell, sup.t_dwell, disturbance_enable, tEnd);
end

function s = runIsolatedMain(p)
run(p);
s = struct('J_B', J_B, 'T', T, 'tEnd', tEnd, 'mu', mu, 'RE', RE, ...
    'omegaSun', omegaSun, 'epsilon', epsilon, 'm_res_B', m_res_B, ...
    'rN_ts', rN_ts, 'vN_ts', vN_ts, 'BN_ts', BN_ts, 'Sensors', Sensors);
end

function s = runIsolatedSP(p)
run(p);
s = struct('J_B', J_B, 'T', T, 't', t, 'wn', wn, 'zeta', zeta, 'Kp', Kp, 'Kd', Kd, ...
    'Ts_SP', Ts_SP, 'A_DN', A_DN, 'A_DN_ts', A_DN_ts, ...
    'sunN', sunN, 'sunN_ts', sunN_ts, 'omega_ref_D', omega_ref_D);
end

function s = runIsolatedCMG(p)
run(p);
s = struct('J_B', J_B, 'cmg', cmg);
end
