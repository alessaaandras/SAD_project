%% SAD-53 - Sun Sensor Sampling Test

validationFolder = fileparts(mfilename('fullpath'));
projectFolder = fileparts(validationFolder);

addpath(fullfile(projectFolder,'SUN_SENSORS'));

SAD53_Sensors_Init;

%% Test configuration

i_test = 1;              % Sensor under test
dt_test = 0.01;          % Test input time resolution [s]
tf_test = 4;             % Simulation duration [s]

t_test = (0:dt_test:tf_test)';

%% Prescribed incidence angles [deg]

alpha_x_test = 10 + 5*t_test;
alpha_y_test = 5 + 2*t_test;

%% Sun direction in the local sensor frame

s_S_test = [tand(alpha_x_test), ...
    tand(alpha_y_test), ...
    ones(size(t_test))];

% Normalize each direction
s_S_test = s_S_test ./ vecnorm(s_S_test,2,2);

%% Transform from Sensor frame to Body frame

A_SB_test = Sensors.Sun.A_SB(:,:,i_test);

s_B_test = (A_SB_test' * s_S_test')';

%% Test attitude: A_BN = identity

A_BN_test = eye(3);

s_N_test = s_B_test;


%% Input consistency checks

% Check that all Sun directions are unit vectors
assert(all(abs(vecnorm(s_N_test,2,2)-1) < 1e-12));

% Check rectangular FOV conditions
assert(all(abs(alpha_x_test) <= ...
    Sensors.Sun.FOV_half_x_deg));

assert(all(abs(alpha_y_test) <= ...
    Sensors.Sun.FOV_half_y_deg));

% Check front hemisphere condition
assert(all(s_S_test(:,3) > 0));


%% Simulink input

Sun_N_test_ts = timeseries(s_N_test,t_test);
