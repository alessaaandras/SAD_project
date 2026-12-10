%% SAD-53 - Sun Sensor Noise Validation

validationFolder = fileparts(mfilename('fullpath'));
projectFolder = fileparts(validationFolder);

addpath(fullfile(projectFolder,'SUN_SENSORS'));

SAD53_Sensors_Init;

i_test = 1;
dt_test = 0.01;
tf_test = 102;

%% Fixed Sun direction

alpha_x_ref = 10;   % [deg]
alpha_y_ref = 5;    % [deg]

s_S_test = [tand(alpha_x_ref);
    tand(alpha_y_ref);
    1];

s_S_test = s_S_test/norm(s_S_test);

%% Sensor to Body Frame

A_SB_test = Sensors.Sun.A_SB(:,:,i_test);

s_B_test = A_SB_test' * s_S_test;

%% Inertial Frame

A_BN_test = eye(3);
s_N_test = s_B_test;

%% Simulink input

t_test = [0; tf_test];

Sun_N_test_ts = timeseries( ...
    repmat(s_N_test',2,1),t_test);



%% Run Simulink simulation

out = sim('SAD53_SunSensor_Testbench', ...
    'ReturnWorkspaceOutputs','on');

%% Extract sensor measurements

ax = out.SS1_x_log.Data(:);
ay = out.SS1_y_log.Data(:);

t = out.SS1_x_log.Time(:);

%% Select measurements before eclipse

idx = t < 100.45;

ex = ax(idx) - alpha_x_ref;
ey = ay(idx) - alpha_y_ref;

%% Noise statistical analysis

fprintf('\nSUN SENSOR NOISE VALIDATION\n');

fprintf('Mean error X: %.6f deg\n',mean(ex));
fprintf('Mean error Y: %.6f deg\n',mean(ey));

fprintf('Standard deviation X: %.6f deg\n',std(ex));
fprintf('Standard deviation Y: %.6f deg\n',std(ey));

fprintf('Variance X: %.8f deg^2\n',var(ex));
fprintf('Variance Y: %.8f deg^2\n',var(ey));

%% Noise correlation

C_noise = corrcoef(ex,ey);

fprintf('X-Y correlation: %.6f\n',C_noise(1,2));

%% Eclipse validation

idx_eclipse = t >= 100.5;

assert(any(idx_eclipse), ...
    'No samples available during eclipse');

max_x_eclipse = max(abs(ax(idx_eclipse)));
max_y_eclipse = max(abs(ay(idx_eclipse)));

fprintf('\nECLIPSE VALIDATION\n');

fprintf('Maximum X output: %.6f deg\n',max_x_eclipse);
fprintf('Maximum Y output: %.6f deg\n',max_y_eclipse);

assert(max_x_eclipse == 0);
assert(max_y_eclipse == 0);

disp('Eclipse validation passed');
