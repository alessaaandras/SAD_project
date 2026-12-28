%% SAD-53 | SUN POINTING
% Isolated ideal testbench

%% 1. Orbital and simulation parameters

mu = 398600.4418;   % [km^3/s^2]
RE = 6378.137;     % [km]
h = 694;           % [km]

a = RE + h;
T = 2*pi*sqrt(a^3/mu);

dt = 0.1;
tEnd = ceil(T/dt)*dt;
t = 0:dt:tEnd;

%% 2. Sun geometry

secondsPerDay = 86400;
tropicalYearDays = 365.2422;

omegaSun = 2*pi/(tropicalYearDays*secondsPerDay);
epsilon = deg2rad(23.4393);

%% 3. Initial reference attitude

A_ref = [0  0 -1;
    0  1  0;
    1  0  0];

k_N = [0;
    -sin(epsilon);
    cos(epsilon)];

%% 4. Desired attitude generation

K = [0       -k_N(3)  k_N(2);
    k_N(3)   0      -k_N(1);
    -k_N(2)   k_N(1)  0];

A_DN = zeros(3,3,length(t));
sunN = zeros(3,length(t));

for i = 1:length(t)

    lambda = omegaSun*t(i);

    % Sun direction in inertial frame
    sunN(:,i) = [cos(lambda);
        cos(epsilon)*sin(lambda);
        sin(epsilon)*sin(lambda)];

    % Rodrigues rotation formula
    R_N = eye(3) + sin(lambda)*K + ...
        (1-cos(lambda))*K^2;

    % Desired DCM
    A_DN(:,:,i) = A_ref*R_N';

end

%% 5. Desired angular velocity

omega_ref_D = omegaSun*A_ref*k_N;

%% 6. Guidance validation

orthoError = zeros(1,length(t));
detError = zeros(1,length(t));
sunError = zeros(1,length(t));

for i = 1:length(t)

    A = A_DN(:,:,i);

    orthoError(i) = norm(A*A' - eye(3),'fro');
    detError(i) = abs(det(A) - 1);

    sunError(i) = norm(A*sunN(:,i) - [0;0;1]);

end

% Compatibility with DCM kinematics
rateError = 0;

W_D = [0              -omega_ref_D(3)  omega_ref_D(2);
    omega_ref_D(3)   0              -omega_ref_D(1);
    -omega_ref_D(2)  omega_ref_D(1)   0];

for i = 2:length(t)-1

    A_dot = (A_DN(:,:,i+1) - A_DN(:,:,i-1))/(2*dt);

    residual = A_dot + W_D*A_DN(:,:,i);

    rateError = max(rateError,norm(residual,'fro'));

end

%% 7. Results

fprintf('Orbital period: %.2f s\n',T);
fprintf('Initial reference error: %.3e\n', ...
    norm(A_DN(:,:,1)-A_ref,'fro'));
fprintf('Max orthogonality error: %.3e\n',max(orthoError));
fprintf('Max determinant error: %.3e\n',max(detError));
fprintf('Max Sun alignment residual: %.3e\n',max(sunError));
fprintf('Max kinematic residual: %.3e\n',rateError);

disp('Desired angular velocity [rad/s]:');
disp(omega_ref_D);

%% 8. Spacecraft inertia

scriptFolder = fileparts(mfilename('fullpath'));
projectFolder = fileparts(scriptFolder);

addpath(fullfile(projectFolder,'functions'));

J_B = inertiaMomentsMatrix();
Jinv_B = inv(J_B);

%% 9. Sun-pointing controller

wn = 0.1;       % Natural frequency [rad/s]
zeta = 1;       % Damping ratio

Kp = wn^2*J_B;
Kd = 2*zeta*wn*J_B;

Ts_SP = 0.1;    % Controller sampling time [s]

disp('Spacecraft inertia [kg m^2]:');
disp(J_B);

disp('Proportional gain:');
disp(Kp);

disp('Derivative gain:');
disp(Kd);

%% 10. Linearized closed-loop stability

A_cl = [zeros(3), eye(3);
    -(J_B\Kp), -(J_B\Kd)];

poles_SP = eig(A_cl);

disp('Linearized closed-loop poles:');
disp(poles_SP);

if all(real(poles_SP) < 0)
    disp('Linearized stability: PASS');
else
    disp('Linearized stability: FAIL');
end

%% 11. Sampled closed-loop stability

Ad = [eye(3), Ts_SP*eye(3);
    zeros(3), eye(3)];

Bd = [0.5*Ts_SP^2*Jinv_B;
    Ts_SP*Jinv_B];

Acl_discrete = Ad - Bd*[Kp Kd];

poles_discrete = eig(Acl_discrete);

disp('Discrete closed-loop poles:');
disp(poles_discrete);

fprintf('Maximum pole magnitude: %.8f\n', ...
    max(abs(poles_discrete)));

%% 12. Initial spacecraft conditions

A0 = A_DN(:,:,1);

omega0_B = zeros(3,1);
w0 = omega0_B;

I = J_B;

%% 13. Simulation switches

M_ext_B = zeros(3,1);

control_enable = 1;
disturbance_enable = 0;

%% 14. Guidance signals for Simulink

A_DN_ts = timeseries(A_DN,t(:));

sunN_ts = timeseries(sunN',t(:));