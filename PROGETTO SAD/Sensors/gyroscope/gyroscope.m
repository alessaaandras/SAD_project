% Astrix NS gyro model (standard performance)
% Measurement model in sensor frame:
%   wS_meas = wS + n + b,   n = sigma_n*zeta_n,   b_dot = sigma_b*zeta_b
% Discrete at Ts: noise std per sample = ARW/sqrt(Ts); bias step std = sigma_b*sqrt(Ts).
% The Band-Limited White Noise blocks use noise power 1, so they output std 1/sqrt(Ts)
% and the gains below are the continuous-time densities ARW and sigma_b.

gyro.Ts          = 0.1;                            % [s] gyro sample time

% Angular random walk (n)
gyro.ARW_deg_rth = 0.005;                          % [deg/sqrt(h)]
gyro.ARW         = gyro.ARW_deg_rth*pi/180/60;     % [rad/sqrt(s)]
gyro.sigma_n     = gyro.ARW/sqrt(gyro.Ts);         % [rad/s] resulting std per sample (for checking)

% Bias (b)
gyro.bias0_sigma = (0.2/3)*pi/180/3600;            % [rad/s] initial bias, 0.2 deg/h as 3-sigma
gyro.bias_stab   = 0.005*pi/180/3600;              % [rad/s] 1-h bias stability
gyro.sigma_b     = gyro.bias_stab/sqrt(3600);      % [rad/s/sqrt(s)] rate random walk, from 1-h bias stability
rng(1);                                            % repeatable initial bias
gyro.b0          = gyro.bias0_sigma*randn(3,1);    % [rad/s] random initial bias, one per axis

% Noise seeds (3 independent axes, noise and bias uncorrelated)
gyro.seed_n      = [123 124 125];
gyro.seed_b      = [456 457 458];

