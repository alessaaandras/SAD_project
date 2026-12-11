%% SAD-53 - Magnetometer Parameters
% This script initializes the data from the PEGASUS-30K magnetometer datasheet and
% models the noise and the magnetometer misalignment derived from mounting. It also
% takes into consideration non-orthogonality, scale factor and constant
% bias.
%
% Output:
% Sensors.Mag - Struct containing all magnetometer parameters and matrices.

%% data

Sensors.Mag.model = 'NSS PEGASUS-30K';

% Digital sensor characteristics
Sensors.Mag.fs_Hz = 10;                       % [Hz] update rate (< 20 Hz from datasheet)
Sensors.Mag.Ts = 1/Sensors.Mag.fs_Hz;         % [s] sample time

% Manufacturer performance specifications
Sensors.Mag.range_nT = 60000;                 % [nT] full-scale range (+/- 60,000 nT option)
Sensors.Mag.resolution_nT = 8;                % [nT] digital resolution (< 8 nT spec)

%% noise measurement

% Datasheet noise density: < 16 nT/sqrt(Hz)
% Discrete std per sample at Ts: sigma_n = Nd / sqrt(2*Ts)
% Band-Limited White Noise block (power = 1) outputs std = 1/sqrt(Ts),
% so the gain is Nd / sqrt(2)
Sensors.Mag.noise_density_nT_rHz = 16;                                         % [nT/sqrt(Hz)]
Sensors.Mag.noise_gain = Sensors.Mag.noise_density_nT_rHz/sqrt(2);             % [nT*sqrt(s)]
Sensors.Mag.noise_sigma_nT = Sensors.Mag.noise_gain/sqrt(Sensors.Mag.Ts);      % [nT] std per sample (for checking)
Sensors.Mag.noise_var_nT2 = Sensors.Mag.noise_sigma_nT^2;                      % [nT^2]

% Noise seeds (3 independent axes)
Sensors.Mag.seed_n = [201 202 203];

%% Sensor mounting and misalignment

% Nominal DCM from Body frame to Sensor frame
Sensors.Mag.A_MB = eye(3);

% Mechanical mounting misalignment (3-2-1 sequence)
rng(10);   %random but equal every time you run the script                                                   % repeatable realization
mis_3sigma_deg = 0.2;                                         % [deg] mounting tolerance (3-sigma)
mis_angles_rad = deg2rad(mis_3sigma_deg/3)*randn(3,1);        % [rad] small misalignment angles

Rx = [1, 0, 0;
    0, cos(mis_angles_rad(1)), sin(mis_angles_rad(1));
    0, -sin(mis_angles_rad(1)), cos(mis_angles_rad(1))];

Ry = [cos(mis_angles_rad(2)), 0, -sin(mis_angles_rad(2));
    0, 1, 0;
    sin(mis_angles_rad(2)), 0, cos(mis_angles_rad(2))];

Rz = [cos(mis_angles_rad(3)), sin(mis_angles_rad(3)), 0;
    -sin(mis_angles_rad(3)), cos(mis_angles_rad(3)), 0;
    0, 0, 1];

Sensors.Mag.A_mis = Rx*Ry*Rz;

% Verify the rotation matrices
assert(norm(Sensors.Mag.A_MB*Sensors.Mag.A_MB'-eye(3),'fro') < 1e-12);
assert(abs(det(Sensors.Mag.A_MB)-1) < 1e-12);
assert(norm(Sensors.Mag.A_mis*Sensors.Mag.A_mis'-eye(3),'fro') < 1e-12);
assert(abs(det(Sensors.Mag.A_mis)-1) < 1e-12);

%% non-orthogonality, scale factor and constant bias

% Non-orthogonality (< 1 deg from datasheet, taken as 3-sigma)
ortho_3sigma_rad = deg2rad(1.0);
ortho_sigma_rad = ortho_3sigma_rad/3;
eps_ortho = ortho_sigma_rad*randn(6,1);

% Residual scale factor error (0.1% 3-sigma)
sf_sigma = 0.001/3;
ds = sf_sigma*randn(3,1);

Sensors.Mag.M_ortho = [1 + ds(1),    eps_ortho(1), eps_ortho(2);
    eps_ortho(3), 1 + ds(2),    eps_ortho(4);
    eps_ortho(5), eps_ortho(6), 1 + ds(3)];

% Constant bias (residual sensor offset + spacecraft magnetic field)
bias_3sigma_nT = 150;                                         % [nT] post-calibration residual bias (3-sigma)
Sensors.Mag.b0 = (bias_3sigma_nT/3)*randn(3,1);               % [nT] constant bias per axis in sensor frame

disp('Magnetometer parameters initialized');