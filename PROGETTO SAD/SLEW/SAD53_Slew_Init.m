%% SAD-53 | SLEW MANOEUVRE
% Isolated ideal testbench
% Base configuration: cleanup/sad53-project, a45933b

%% 1. Paths
scriptFolder = fileparts(mfilename('fullpath'));
projectFolder = fileparts(scriptFolder);

addpath(fullfile(projectFolder,'functions'));

%% 2. Spacecraft inertia
J_B = inertiaMomentsMatrix();
Jinv_B = inv(J_B);
I = J_B;

%% 3. Initial attitude and angular velocity
A0 = eye(3);

omega0_B = zeros(3,1);
w0 = omega0_B;

%% 4. Reference attitude
A_ref = [0  0 -1;
    0  1  0;
    1  0  0];

omega_ref_B = zeros(3,1);

%% 5. Simulation parameters
dt = 0.1;
tEnd = 120;

%% 6. External disturbance torque
M_ext_B = zeros(3,1);

%% 7. Display
disp('Spacecraft inertia [kg m^2]:');
disp(J_B);

%% 8. Slew controller
wn = 0.1;                % Natural frequency [rad/s]
zeta = 1;                % Damping ratio

Kp = wn^2 * J_B;
Kd = 2 * zeta * wn * J_B;

Ts_slew = 0.1;           % Controller sampling time [s]

%% 9. Simulation switches
control_enable = 1;
disturbance_enable = 1;
