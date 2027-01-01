%% SAD-53 | CMG INITIALIZATION (Isolated Model & Testbench)
% Hardware reference: Airbus Defence and Space CMG 15-45 S (4-SGCMG pyramid)
% Frame: Body frame B (DCM convention N -> B, consistent with SAD-53 baseline)
% Units: SI [rad, rad/s, N*m, N*m*s, kg*m^2, s]

%% 1. Spacecraft Inertia (SAD-53 nominal, m = 980 kg)
scriptFolder  = fileparts(mfilename('fullpath'));
projectFolder = fileparts(scriptFolder);
inertiaFcn    = fullfile(projectFolder, 'functions', 'inertiaMomentsMatrix.m');

if exist(inertiaFcn, 'file') == 2
    addpath(fullfile(projectFolder, 'functions'));
    J_B = inertiaMomentsMatrix();
else
    % Fallback identical to SAD-53 Technical Baseline (Rev. 6.10)
    J_B = diag([482.250192297, 482.250192297, 442.732484935]); % [kg*m^2]
end
Jinv_B = inv(J_B); %#ok<MINV>

%% 2. CMG Cluster Parameters (Airbus CMG 15-45 S, 4-SGCMG Pyramid)
cmg = struct();

% Explicit Airbus CMG 15-45 S datasheet specifications
cmg.n_units    = 4;                % [-] Number of SGCMGs in pyramid
cmg.h0         = 15.0;             % [N*m*s] Constant rotor angular momentum per unit (datasheet)
cmg.T_max_unit = 45.0;             % [N*m] Max output torque per unit (datasheet)

% Pyramid geometry (colleague's S(theta) convention, standard Wie pyramid)
cmg.beta   = acos(1 / sqrt(3));    % [rad] ~54.7356 deg skew angle
cmg.theta0 = zeros(4, 1);          % [rad] Initial gimbal angles (zero initial momentum)

% Derived gimbal rate limit (NOT an explicit datasheet spec: 45 Nm / 15 Nms)
cmg.theta_dot_max = cmg.T_max_unit / cmg.h0; % [rad/s] = 3.0 rad/s (derived assumption)

% Discrete steering controller parameters (damped / Singularity-Robust pseudoinverse)
% lambda = lambda0 * exp(-alpha * det(C * C'))
cmg.Ts_ctrl = 0.1;                 % [s] Steering law sampling period (10 Hz)
cmg.lambda0 = 0.01;                % [-] Peak damping factor near singularities
cmg.alpha   = 10.0;                % [-] Exponential decay rate wrt det(C*C')

%% 3. Isolated Testbench Nominal Configuration (SAD53_CMG_Testbench.slx)
cmg_tb = struct();
cmg_tb.dt_sim       = 0.1;         % [s] Continuous plant fixed-step (ode4)
cmg_tb.tEnd         = 10.0;        % [s] Default simulation duration
cmg_tb.plant_enable = 1;           % [-] 1 = closed-loop rigid body, 0 = open-loop fixed rate

% Initial spacecraft state (used when plant_enable == 1)
cmg_tb.A0       = [0  0 -1;
                   0  1  0;
                   1  0  0];       % [-] Initial DCM N -> B (SAD-53 baseline)
cmg_tb.omega0_B = zeros(3, 1);     % [rad/s] Initial spacecraft angular rate in B

% Separation between true and measured angular rate (coincide nominally)
cmg_tb.omega_meas_bias  = zeros(3, 1); % [rad/s] Added to omega_true_B in closed-loop
cmg_tb.omega_true_const = zeros(3, 1); % [rad/s] Used when plant_enable == 0
cmg_tb.omega_meas_const = zeros(3, 1); % [rad/s] Used when plant_enable == 0

% Default commanded torque profile (zero torque nominal)
t_default = (0:cmg.Ts_ctrl:cmg_tb.tEnd)';
cmg_tb.M_cmd_ts = timeseries(zeros(numel(t_default), 3), t_default);
cmg_tb.M_cmd_ts.Name = 'M_cmd_B';

%% 4. Summary
fprintf('SAD53_CMG_Init loaded: 4x CMG 15-45 S | h0 = %.1f Nms | beta = %.4f deg | theta_dot_max = %.2f rad/s (derived) | Ts_ctrl = %.2f s\n', ...
    cmg.h0, rad2deg(cmg.beta), cmg.theta_dot_max, cmg.Ts_ctrl);
