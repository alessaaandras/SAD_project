%%%%%%%%%%% LAB 05 %%%%%%%%%%%%%%%%%%%
%
% Attitude Kinematics Models
%
%%% Task 1
% Simulate kinematics using the Euler Angles - sequence 312: A3 * A1 * A2

clear;
close all;
clc;

% Data
% Inertia Matrix
Ix = 0.070;      % [kg m^2]
Iy = 0.055;      % [kg m^2]
Iz = 0.025;      % [kg m^2]

I = diag([Ix Iy Iz]);

% Initial Conditions
w0 = [0.45; 0.52; 0.55];

ang0 = [0; 0; 0];      % [phi; theta; gamma]

% Simulation Options
c  = 0.05;      % Comparison term for cos(theta) to identify singularities
tf = 1000;
dt = 0.1;

sim_options.SolverType = 'Fixed-step';   % Set the solver type to Fixed-step
sim_options.Solver     = 'ode4';         % Select ode4 as solver
sim_options.FixedStep  = 'dt';           % Select a time step of 0.1 s
sim_options.StartTime  = '0';            % Start from 0 seconds [default]
sim_options.StopTime   = 'tf';           % End the simulation at t=100s


% Model Simulation 
% Governing equations simulated in "Lab03_task1_ALE.slx"

res = sim('Lab05_task1_ALE.slx', sim_options);

w   = res.w.Data;
t   = res.t.Time;
ang = res.ang.Data;

% Plot results
figure('Name','Euler angles kinematics simulation');
plot(t, ang, 'LineWidth', 1.5);
grid on; 
legend(["$\Phi_{x}$", "$\Theta{y}$", "$\Gamma{z}$"], 'Interpreter', 'latex');
xlabel('t [s]', 'Interpreter','latex');
ylabel('$\omega$ [rad/s]', 'Interpreter', 'latex');
