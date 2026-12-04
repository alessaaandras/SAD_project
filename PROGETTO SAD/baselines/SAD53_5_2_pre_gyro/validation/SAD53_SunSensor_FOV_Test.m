%% SAD-53 - Leonardo S3 FOV Validation

validationFolder = fileparts(mfilename('fullpath'));
projectFolder = fileparts(validationFolder);

addpath(fullfile(projectFolder,'SUN_SENSORS'));

SAD53_Sensors_Init;

i_test = 1;
dt_test = 0.01;
tf_test = 5;

%% Prescribed Sun angles [deg]

alpha_x_test = [0; 63; 68;   0; -30; -30];
alpha_y_test = [0; 63;  0; -68;  20;  20];

t_test = (0:5)';

%% Sun direction in the local Sensor Frame

s_S_test = [tand(alpha_x_test), ...
    tand(alpha_y_test), ...
    ones(size(t_test))];

% Normalize the vectors
s_S_test = s_S_test ./ vecnorm(s_S_test,2,2);

%% Transformation from Sensor to Body Frame

A_SB_test = Sensors.Sun.A_SB(:,:,i_test);

s_B_test = (A_SB_test' * s_S_test')';

%% Test attitude: A_BN = identity

A_BN_test = eye(3);
s_N_test = s_B_test;

%% Simulink input

Sun_N_test_ts = timeseries(s_N_test,t_test);
