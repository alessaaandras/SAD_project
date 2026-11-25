%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%           Project Team 11 Spacecraft Attitude Dynamics
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%
% CONTRIBUTORS:
%   Group 2515
%   (Emanuele Carbone, Roberta Chiffi, Davide Cascone, Daniele Esposito)
%
% VERSION:
%   02/01/26: Final version
%
% -------------------------------------------------------------------------
clear all; close all; clc;

%% ========================================================================
%  Mass and Inertia
% ========================================================================
% From literature: mass ≈ 4.5 kg for a 6U CubeSat (JATM 2017, introduction⟩.
m = 4.5;                               % [kg]

% ASSUMPTION (necessary):
% The reference paper does not provide principal moments of inertia.
% We assume a standard 6U parallelepiped (0.10 × 0.20 × 0.30 m) with uniform density.
% Body axes aligned with sides: x=0.10, y=0.20, z=0.30 m.
% Formula: I = (1/12) * m * diag( y^2+z^2 , x^2+z^2 , x^2+y^2 )
I_x = (1/12)*m*(0.10^2 + 0.20^2);      % [kg·m^2] ≈ 0.01875
I_y = (1/12)*m*(0.10^2 + 0.30^2);      % [kg·m^2] ≈ 0.03750
I_z = (1/12)*m*(0.20^2 + 0.30^2);      % [kg·m^2] ≈ 0.04875

% Principal inertia matrix
I   = [I_x, 0, 0;
       0, I_y, 0;
       0, 0, I_z];

% Dimensionless coefficients (often used in rigid-body dynamics)
Ky = (I_z-I_y)/I_x;                    % Kx
Kr = (I_z-I_x)/I_y;                    % Ky
Kp = (I_y-I_x)/I_z;                    % Kz

%% ========================================================================
%  Constants and Auxiliary Data
% ========================================================================
% G  = 6.67e-11;                        % [m^3/(kg·s^2)] gravitational constant
% Mt = 5.97e24;                         % [kg] Earth mass
% H  = 600e3;                           % [m] nominal altitude (LEO SSO, ~600 km)

R_E = astroConstants(23);              % [m] Earth radius (from toolbox)
% R   = R_E + H;                       % [m] distance from Earth's center

% Solar and physical constants for SRP
T_earth = astroConstants(82)*24*60*60; % [s] Earth's orbital period (toolbox value)
n_sun   = 2*pi/T_earth;                % [rad/s] mean angular rate (Earth around Sun)
epsilon = astroConstants(8);           % [rad] ecliptic inclination
r_sun   = astroConstants(2);           % [km]  1 AU
c       = astroConstants(5)*1000;      % [m/s] speed of light (converted from km/s)
Fe      = 1358;                        % [W/m^2] solar constant (typical value)
P       = Fe / c;                      % [N/m^2] solar radiation pressure

%% ========================================================================
%  Orbital Parameters (SSO)
% ========================================================================
% From literature: sun-synchronous orbit, ~600–630 km, inclination ≈ 97°, quasi-circular.
mu     = astroConstants(13);           % [km^3/s^2] Earth's gravitational parameter
a      = 6978;                         % [km] semi-major axis (≈ R_E + 600 km)
e      = 0.001;                        % [-] small eccentricity (near-circular)
i      = deg2rad(55);                  % [rad] inclination
theta0 = deg2rad(0);                   % [rad] initial true anomaly (example)

n   = sqrt(mu / a^3);                  % [rad/s] mean motion
T   = 2*pi*sqrt(a^3 / mu);             % [s] orbital period ~5800 s (~96.7 min)
w_E = deg2rad(15.04) / 3600;           % [rad/s] Earth's rotation rate

%% ========================================================================
%  Initial Attitude Conditions
% ========================================================================
% From paper: z-axis aligned with orbital angular momentum,
% x-axis toward zenith, y-axis along velocity.
% Requirements: stability < 0.06°/s; initial rate ~0.01 rad/s for wheel control activation.

% Random initial conditions
w0 = deg2rad(5) * rand(3,1);           % initial angular velocity vector (~ 5°/s)
q0 = rand(4,1);                        % initial quaternion
q0 = q0/norm(q0);

% A0 = eye(3);                         % initial direction cosine matrix
% q0 = [0; 0; 0; 1];                   % initial quaternion (identity)

% % Pointed initial conditions
% w_x0  = 1e-6;                        % [rad/s] small initial rate about x
% w_y0  = 1e-6;                        % [rad/s] small initial rate about y
% w_z0  = n;                           % [rad/s] orbital angular rate about z
% w0    = [w_x0; w_y0; w_z0];          % initial angular velocity vector
% A_LN0 = [1 0 0; 0 cos(i) sin(i); 0 -sin(i) cos(i)];
% A0    = A_LN0;
% q0    = dcm2quat(A0);

%% ========================================================================
%  Solar Radiation Pressure (SRP) Data
% ========================================================================

N_B_mat = [ ...
     1, 0, 0;
     0, 1, 0;
    -1, 0, 0;
     0,-1, 0;
     0, 0, 1;
     0, 0,-1;
     1, 0, 0;
    -1, 0, 0;
     1, 0, 0;
    -1, 0, 0];                         % Body 1–6 + Panels 1–4

rho_S_mat = [0.5; 0.5; 0.5; 0.5; 0.5; 0.5; ...
             0.1; 0.1; 0.1; 0.1];      % Specular reflection coefficients

rho_d_mat = 0.1 * ones(10,1);          % Diffuse reflection coefficients

A_mat = [6e-2; 6e-2; 6e-2; 6e-2; 4e-2; 4e-2; ...
         12e-2; 12e-2; 12e-2; 12e-2];  % [m^2] Surface areas

r_F_mat = 1E-2 * [ ...
     10,   0,   0;
      0,  10,   0;
    -10,   0,   0;
      0, -10,   0;
      0,   0,  15;
      0,   0, -15;
      0,  45,   0;
      0,  45,   0;
      0, -45,   0;
      0, -45,   0];                    % [m] Lever arms

r_F_mat = r_F_mat - ones(10,3)*1e-2;   % Adjusted for CoM offset

%% ========================================================================
%  Magnetic Torque Data
% ========================================================================
j_b        = [0.01; 0.05; 0.01];       % [A·m^2] Magnetic dipole moments
IGRF_order = 13;                       % Order of the magnetic field model
alpha_G_0  = 0;                        % [rad] Greenwich Initial longitude

%% ========================================================================
%  GYROSCOPE MODEL – STIM210
%  Datasheet: STIM210 rev.22 (Safran)
%  Simulink reference: GYRO_ALLAN.slx
% ========================================================================

% === Sampling and latency ===
gyro_Ts            = 0.1;                         % [s] Sample time (1000 Hz)
gyro_latency       = 2.2e-3;                      % [s] Latency from datasheet (group delay)
gyro_delay_lenght  = round(gyro_latency / gyro_Ts); % Delay length
noise_seed         = randi(1000000, 3, 1);

% === Misalignment and Non-Orthogonality ===
rng('shuffle');
gyro_mis = (1/3)*1e-3;                            % [rad] Std deviation (≈1 mrad/3)
angleR1  = gyro_mis * randn;
angleR2  = gyro_mis * randn;
angleR3  = gyro_mis * randn;

% === Scale Factor Errors ===
gyro_SF    = (500e-6)/3*randn(1,1);              % Linear scale factor (±500 ppm)
gyro_SF_N  = 15e-6;                               % Non-linear scale factor

% === Bias ===
b0_sigma = deg2rad(250/3)/3600;                  % [rad/s] Bias std deviation
b0       = b0_sigma * randn(3,1);                % [rad/s] Initial bias

% === White Noise (Angular Random Walk) ===
ARW       = (0.15*pi/180)/sqrt(3600);            % [rad/sqrt(s)] 0.15 °/√h → datasheet
sigma_ARW = ARW / sqrt(gyro_Ts);                 % [rad/s²]
NP_ARW    = sigma_ARW^2 * gyro_Ts;               % [rad²/s³] Noise power per BLWN

% === Saturation ===
gyro_FS        = deg2rad(400);                   % [rad/s] Full scale ±400 °/s
gyro_sat_upper = +gyro_FS;
gyro_sat_lower = -gyro_FS;

% === Quantization ===
gyro_FSR  = deg2rad(2*400);                      % [rad/s] Full scale range
gyro_Nbit = 24;                                  % Resolution (datasheet: 24-bit)
gyro_LSB  = gyro_FSR / (2^gyro_Nbit);            % Least Significant Bit

% === Bias Instability ===
BI_deg_h = 0.3;                                  % [°/h] Bias instability (datasheet)
BI_rad_s = BI_deg_h * pi/180 / 3600;             % [rad/s]
sigma_b  = BI_rad_s;                             % Std deviation of bias (steady state)
tau_c    = 1000;                                 % [s] Correlation time

%% ========================================================================
%  MAGNETOMETER ERROR MODEL — NSS 3-Axis Magnetometer
%
%  The simulated magnetometer measurement is:
%      B_meas = (I3 + SF) * A_eps * B_true  +  n_n
%
%  where:
%      B_true  = true magnetic field vector [T]
%      B_meas  = measured magnetic field    [T]
%      A_eps   = misalignment / non-orthogonality matrix  [-]
%      SF      = scale factor error (from datasheet)      [-]
%      n_n     = white noise (from noise density)         [T]
%
%  Reference: NSS Magnetometer datasheet, v4a — NewSpace Systems
% ========================================================================

% BODY-TO-MAGNETOMETER DIRECTION COSINE MATRIX
% DCM_MAG_BODY = eye(3); % sostituita con matrice constante direttamente in
% simulink

% SAMPLING PARAMETERS
Ts_mag = 0.1;                                      % Sampling time [s]

% MISALIGNMENT / ORTHOGONALITY
% Datasheet: "Orthogonality better than ±1 degree"
ax = (2*rand-1) * (1 * pi/180);
ay = (2*rand-1) * (1 * pi/180);
az = (2*rand-1) * (1 * pi/180);

% WHITE NOISE
% Datasheet: Noise density < 500 pT RMS/√Hz @ 1 Hz
D_mag            = 500e-12;                        % [T/√Hz]
sigma_white_mag  = D_mag / sqrt(2*Ts_mag);         % [T]
n_n              = sigma_white_mag * randn(3,1);   % 3 axis vector

% Saturation range
% Datasheet: range −60 000 nT … +60 000 nT
B_max = 60e-6;
B_min = -B_max;

%% ========================================================================
%  EARTH SENSOR ERROR MODEL — Sodern STD 16
%
%  The simulated Earth sensor perturbs the IDEAL nadir direction
%  (computed from r_N and A_BN in Simulink) with a small angular
%  error whose statistics come DIRECTLY from the STD 16 datasheet:
%
%    • Altitude range            : 300 – 6000 km
%    • Operating depointing range:
%          Pitch  : ±17 deg (Roll = 0)
%          Roll   : ±33 deg (Pitch = 0)
%    • Output data rate          : 1 Hz
%    • Accuracy budget (3σ)      :
%          Bias  : 0.06 deg  (3σ)
%          Noise : 0.042 deg (3σ, "typical noise")
% ========================================================================

% MISALIGNMENT
% We assume the STD 16 boresight is perfectly aligned with the
% body −X_B axis. No misalignment / non-orthogonality is modelled,
% because the datasheet does not give explicit values.

% SAMPLING PARAMETERS
% Datasheet: output data rate = 1 Hz  → Ts = 1 s
Ts_EH = 1.0;                                       % [s] sampling time
fs_EH = 1 / Ts_EH;                                 % [Hz] sampling frequency

% EARTH SENSOR NOISE (from datasheet noise)
% Accuracy budget (3σ) from datasheet:
%   typical noise = 0.042 deg (3σ).
% We interpret 0.042 deg as a 3σ bound → 1σ = 0.042 / 3 deg.
sigma_noise_deg = 0.042 / 3;                       % [deg] 1σ random noise
sigma_noise_rad = deg2rad(sigma_noise_deg);        % [rad]

% BIAS ANGULAR ERROR (from datasheet bias)
% Accuracy budget (3σ) from datasheet:
%   bias = 0.06 deg (3σ).
% We interpret this as a 3σ bound → 1σ = 0.06 / 3 deg.
sigma_bias_deg = 0.06 / 3;                         % [deg] 1σ bias
sigma_bias_rad = deg2rad(sigma_bias_deg);          % [rad]
biasES_rad     = sigma_bias_rad * randn;           % equal for roll and pitch

% FIELD OF VIEW (operating depointing range)
% Operating depointing range from datasheet:
%   Pitch range : ±17 deg (Roll = 0)
%   Roll range  : ±33 deg (Pitch = 0)
%
% We use these as "maximum useful depointing angles" on pitch/roll.
% Outside this range you may:
%   • saturate the angles, OR
%   • flag the measurement as invalid and ignore it in the filter.
phi_max_deg   = 17;                                % [deg] pitch range
theta_max_deg = 33;                                % [deg] roll  range

phi_max_rad   = deg2rad(phi_max_deg);              % [rad]
theta_max_rad = deg2rad(theta_max_deg);            % [rad]

%% ========================================================================
%  Attitude determination
% ========================================================================
alphaE = 1/6;                                      % Earth sensor weight
alphaB = 1/30;                                     % Magnetometer weight coefficient

%% ========================================================================
%  PD Controller Gains
% ========================================================================

% Slew / pointing controller
A_full = [ ...
    0,          (1-Ky)*n,   0,          -Ky*n^2,    0,          0;         % α̈x
    (Kr-1)*n,   0,          0,          0,         -4*Kr*n^2,   0;         % α̈y
    0,          0,          0,          0,          0,         -3*Kp*n^2;  % α̈z
    1,          0,          0,          0,          0,          0;         % α̇x
    0,          1,          0,          0,          0,          0;         % α̇y
    0,          0,          1,          0,          0,          0 ];       % α̇z

B_full = [ ...
    1/I_x,   0,      0;                             % α̈x input from Mx
    0,      1/I_y,   0;                             % α̈y input from My
    0,      0,      1/I_z;                          % α̈z input from Mz
    0,      0,      0;
    0,      0,      0;
    0,      0,      0 ];

% Slew manoeuvre
zeta   = 0.7;
wn     = 0.02;
p_pair = [-zeta*wn + 1i*wn*sqrt(1-zeta^2), ...
          -zeta*wn - 1i*wn*sqrt(1-zeta^2)];

poles     = [p_pair, p_pair, p_pair]';
K_control = place(A_full,B_full,poles);

% Poles map
target_zeta = 0.6;                                 % minimum damping ratio
target_wn   = 10*n;                                % minimum frequency (10 times the mean motion)
% plot_poles_simple(poles, target_zeta, target_wn)

% Nyquist plot
% plot_nyquist_3axis(A_full, B_full, K_control)

% Nonlinear control gains
k1 = mean( diag(K_control(1:3,1:3)));
k2 = mean( diag(K_control(1:3,4:6)));

%% ========================================================================
%  MAGNETORQUER NanoTorque GST-600
% ========================================================================
Ts = 0.1;                                           % B_dot parameter

% --- 1. Saturation Limits (Physical Max Dipole in Am^2) ---
% These are the hard limits of the rods/coils.
sat_limit_xy = 0.31;                                % [Am^2] Rod
sat_limit_z  = 0.34;                                % [Am^2] Air Coil
sat_limit_vec = [sat_limit_xy; sat_limit_xy; sat_limit_z];

% --- 2. PWM Resolution (Bit Depth) ---
% Datasheet does not specify, but 12-bit is industry standard for
% this class of CubeSat driver (4096 steps).
% Options: 8-bit (256 steps), 12-bit (4096 steps), 16-bit (65536 steps)
pwm_bits  = 12;
num_steps = 2^pwm_bits;

% --- 3. Calculate Quantization Interval (The "Step Size") ---
% This is the smallest change in dipole moment the hardware can produce.
% Formula: Step = Max_Range / Number_of_Steps
q_step_xy = sat_limit_xy / num_steps;               % [Am^2]
q_step_z  = sat_limit_xy  / num_steps;              % [Am^2]

% --- 4. Create Vector for Simulink ---
% Order: [X; Y; Z]
quantization_vec = [q_step_xy; q_step_xy; q_step_z];

% --- 5. Scale Factor / Gain (Unitless) ---
% Since input and output are both Am^2, the ideal gain is 1.0.
% We add +/- 5% error to simulate manufacturing tolerances.
k_min = 0.95;
k_max = 1.05;

% Generate random scale factor for each axis
k_gain_x = k_min + (k_max - k_min) * rand();
k_gain_y = k_min + (k_max - k_min) * rand();
k_gain_z = k_min + (k_max - k_min) * rand();
k_gain_vec = [k_gain_x; k_gain_y; k_gain_z];

% --- 6. Residual Dipole Bias (Am^2) ---
% This simulates the magnetic hysteresis (remanence).
% Rods (X/Y) have hysteresis. Air Coil (Z) does NOT.
res_dipole_mag = 1e-3;                              % 1 mA m^2 magnitude

% Generate random direction
rand_dir    = randn(3,1);
rand_dir(3) = 0;                                    % FORCE Z-axis to zero (Air coil has no residual)
rand_dir    = rand_dir / norm(rand_dir);            % Normalize

residual_dipole_vec = res_dipole_mag * rand_dir;

% --- 7. Noise Parameters ---
% Modeling noise as approx 1.5% of maximum dipole moment.
% This represents driver/DAC noise.
noise_percentage = 0.01;
noise_variance_x = (noise_percentage * sat_limit_xy)^2;
noise_variance_y = (noise_percentage * sat_limit_xy)^2;
noise_variance_z = (noise_percentage * sat_limit_z)^2;
noise_variance   = [noise_variance_x; noise_variance_y; noise_variance_z];

%% ========================================================================
%  Reaction Wheel (RW400) — Actuator Parameters and Error Model
%
%  Notes:
%  - The RW400 datasheet provides maximum torque ±8 mN*m.
%  - Latency, misalignment, and torque white noise are modeling assumptions.
% ========================================================================

% --- Simulation sampling for the reaction wheel model ---
Ts_RW = 0.1;                                        % [s] Reaction wheel sample time

% --- Command/actuation latency (assumption) ---
rw_latency      = 0.1;                              % [s] Assumed actuation delay
rw_delay_length = round(rw_latency / Ts_RW);        % [-] Delay length in samples

% --- Nominal reaction wheel spin axis in the body frame ---
a_RW     = [0; 0; 1];                               % [-] Nominal wheel axis (must be unit vector)
a_RW_nom = a_RW / norm(a_RW);                       % [-] Enforce unit length
% NOTE:
% - A_rw MUST BE A UNITARY VECTOR
% - we mount it on the z axis due to the b_B observed evolution

% Reaction wheel saturation and noises
RW_saturation_moment = 0.008;                       % [N m]
sigma_noise_RW       = 0.00001 * RW_saturation_moment/3;

% --- Wheel axis misalignment (assumption) ---
% Model as small tilts about body X and Y axes
mis_3sigma_deg = 0.5;                               % [deg] Misalignment magnitude (3σ), assumed
mis_1sigma_rad = deg2rad(mis_3sigma_deg / 3);       % [rad] 1σ equivalent

% Fixed random misalignment per simulation run (Gaussian)
dtheta_x = mis_1sigma_rad * randn;                  % [rad] Tilt about body X
dtheta_y = mis_1sigma_rad * randn;                  % [rad] Tilt about body Y

% --- RW400 torque saturation (datasheet) ---
RW_tau_max = 8e-3;                                  % [N*m] Maximum torque (±8 mN*m)

% --- White noise on applied torque (assumption) ---
% Define a 1σ torque noise level as a fraction of the maximum torque.
rw_noise_pct_1sigma = 0.0005;                       % [-] 0.05% of tau_max (1σ), assumed
rw_sigma_tau        = rw_noise_pct_1sigma * RW_tau_max; % [N*m] Torque noise 1σ

%% ========================================================================
%  Simulation Execution
% ========================================================================
simout = sim("Final_sim.slx");
