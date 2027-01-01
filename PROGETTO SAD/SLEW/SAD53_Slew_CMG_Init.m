%% SAD-53 | SLEW + CMG INTEGRATED INITIALIZATION (CMG.4)
% Coordinates existing SAD53_Slew_Init.m and SAD53_CMG_Init.m without
% modifying any original script or introducing inconsistent parameters.
%
% Nominal configuration preserved:
%   - A0 = eye(3), A_ref = [0 0 -1; 0 1 0; 1 0 0] (90 deg about Y)
%   - omega0_B = [0;0;0], omega_ref_B = [0;0;0]
%   - wn = 0.075 rad/s (CMG.5 tuning to avoid 1H internal singularity), zeta = 1
%     (original SAD53_Slew_Init.m preserved at wn = 0.100 rad/s as ideal ref)
%   - Ts_slew = 0.1 s, cmg.Ts_ctrl = 0.1 s, dt = 0.1 s, tEnd = 120 s
%   - control_enable = 1, disturbance_enable = 0 (zero external torques)
%   - CMG 15-45 S nominal parameters (h0 = 15 Nms, beta = acos(1/sqrt(3)),
%     theta0 = zeros(4,1), theta_dot_max = 3 rad/s derived)

slewDir    = fileparts(mfilename('fullpath'));
projectDir = fileparts(slewDir);
cmgDir     = fullfile(projectDir, 'CMG');
funcDir    = fullfile(projectDir, 'functions');

% Explicit operational paths only (no genpath, no savepath)
addpath(funcDir);
addpath(cmgDir);

%% 1. Run original Slew initialization (preserves IC, A_ref, zeta, Ts_slew)
run(fullfile(slewDir, 'SAD53_Slew_Init.m'));

% CMG.5 approved Slew-CMG tuning (avoids 17.32 Nms 1H singularity along Y;
% original SAD53_Slew_Init.m remains untouched at wn = 0.100 rad/s)
wn = 0.075;               % [rad/s] Natural frequency for Slew-CMG
Kp = wn^2 * J_B;          % [N*m] Proportional gain matrix (zeta = 1 preserved)
Kd = 2 * zeta * wn * J_B; % [N*m*s/rad] Derivative gain matrix

%% 2. Run original CMG initialization (defines cmg struct; zero collisions)
run(fullfile(cmgDir, 'SAD53_CMG_Init.m'));

% Re-verify inertia consistency between Slew and CMG
assert(norm(I - J_B, 'fro') < 1e-12, 'Inertia mismatch between Slew and CMG init.');

%% 3. Enforce nominal zero external disturbance torques (Section 6 & T5)
% Original SAD53_Slew_Init.m sets disturbance_enable = 1; here we disable
% disturbances cleanly via the existing switch without modifying originals.
control_enable     = 1;
disturbance_enable = 0;

%% 4. Nominal environment parameters required by preserved Enviroment subsystem
% Enviroment outputs are multiplied by disturbance_enable = 0, but Simulink
% still evaluates its workspace variables at compile time.
if ~exist('mu', 'var');       mu = 398600.4418; end                  % [km^3/s^2]
if ~exist('RE', 'var');       RE = 6378.137; end                     % [km]
if ~exist('omegaSun', 'var'); omegaSun = 2*pi/(365.2422*86400); end  % [rad/s]
if ~exist('epsilon', 'var');  epsilon = deg2rad(23.4393); end        % [rad]
if ~exist('m_res_B', 'var');  m_res_B = (3.5e-3*980)*[1;1;1]/sqrt(3); end % [A*m^2]
if ~exist('rN_ts', 'var')
    t_env = [0; tEnd];
    rN_ts = timeseries(repmat([RE + 694, 0, 0], 2, 1), t_env);       % [km] non-zero radius
end
if ~exist('BN_ts', 'var')
    t_env = [0; tEnd];
    BN_ts = timeseries(zeros(2, 3), t_env);                          % [T]
end

%% 5. Summary
fprintf('SAD53_Slew_CMG_Init ready | A0=I -> 90 deg Y | wn=%.3f, zeta=%.1f | Ts_slew=%.2f s, Ts_cmg=%.2f s | dt=%.3f s, tEnd=%.0f s | ctrl=%d, dist=%d\n', ...
    wn, zeta, Ts_slew, cmg.Ts_ctrl, dt, tEnd, control_enable, disturbance_enable);
