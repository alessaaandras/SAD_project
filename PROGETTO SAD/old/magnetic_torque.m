%% MAGNETIC TORQUE
% Queste righe sono da aggiungere allo script principale

% Geomagnetic field - DGRF 2020 (n = 1)
g10 = -29404.8;           % [nT]
g11 = -1450.9;            % [nT]
h11 = 4652.5;             % [nT]

H0 = sqrt(g10^2 + g11^2 + h11^2)*1e-9;  % [T]

% Earth's angular velocity
wE = 7.2921159e-5;        % [rad/s]

% Residual magnetic dipole in body frame
m_res_B = (1/sqrt(3))*[1; 1; 1];  % [A*m^2]