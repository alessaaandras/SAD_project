%%%%%%%%%%% LAB 04 %%%%%%%%%%%%%%%%%%%
%
% Attitude Kinematics Models
%
%%% Task 1
% Simulate kinematics using the DCM (Direction Cosines Matrix - A) with standard integration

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

A0 = eye(3);

% Simulation Options
tf = 1000;
dt = 0.1;

sim_options.SolverType = 'Fixed-step';   % Set the solver type to Fixed-step
sim_options.Solver     = 'ode4';         % Select ode4 as solver
sim_options.FixedStep  = 'dt';           % Select a time step of 0.1 s
sim_options.StartTime  = '0';            % Start from 0 seconds [default]
sim_options.StopTime   = 'tf';           % End the simulation at t=100s


% Model Simulation 
% Governing equations simulated in "Lab03_task1_ALE.slx"

res = sim('Lab04_task1_ALE.slx', sim_options);

w = res.w.Data;
t = res.t.Time;
A = res.A.Data;

% Plot Results

figure('Name','DCM kinematics simulation results (Omega)');
plot(t, w, 'LineWidth', 1.5);
grid on; 
legend(["$\omega_{x}$", "$\omega_{y}$", "$\omega_{z}$"], 'Interpreter', 'latex');
xlabel('t [s]', 'Interpreter','latex');
ylabel('$\omega$ [rad/s]', 'Interpreter', 'latex');

%
% Playing with different values of the inertia tensor & plot results

inertiaCases = [Ix Iy Iz; 0.080 0.055 0.025; 0.070 0.065 0.025];

figure('Name','Inertia variation results');
xlabel('t [s]', 'Interpreter','latex');
ylabel('$\omega$ [rad/s]', 'Interpreter', 'latex');
labels = strings(0);

for idx = 1:size(inertiaCases, 1)
    I = diag(inertiaCases(idx, :));
    res = sim('Lab04_task1_ALE.slx', sim_options); 
    plot(res.t.Time, res.w.Data, 'LineWidth', 1.5); 
    hold on;
    grid on;

    labels(end+1) = sprintf('$\\omega_{x}$, $I_{xx}$ = %g', inertiaCases(idx,1));
    labels(end+1) = sprintf('$\\omega_{y}$, $I_{yy}$ = %g', inertiaCases(idx,2));
    labels(end+1) = sprintf('$\\omega_{z}$, $I_{zz}$ = %g', inertiaCases(idx,3));
end

legend(labels, 'Interpreter', 'latex', 'Location', 'best');


% Different initial conditions
I = diag([Ix Iy Iz]);

% Initial Conditions
w0 = [0.57; 0.86; 0.22];

res = sim('Lab04_task1_ALE.slx', sim_options);

w = res.w.Data;
t = res.t.Time;
A = res.t.Data;

% Plot Results

figure('Name',['DCM kinematics simulation results (Omega), different initial conditions']);
plot(t, w, 'LineWidth', 1.5);
grid on; 
legend(["$\omega_{x}$", "$\omega_{y}$", "$\omega_{z}$"], 'Interpreter', 'latex');
xlabel('t [s]', 'Interpreter','latex');
ylabel('$\omega$ [rad/s]', 'Interpreter', 'latex');

%
% Testing  orthonormality of the propagated solution ( with original w0 and
% Inertia)
%   Test to see if AA^t - I = 0 and if det(A) = 1

I = diag([Ix Iy Iz]);
w0 = [0.45; 0.52; 0.55];

res = sim('Lab04_task1_ALE.slx', sim_options);

w = res.w.Data;
t = res.t.Time;
A = res.A.Data;

e_orth = zeros(numel(t),1);
e_det  = zeros(numel(t),1);

for k = 1:numel(t)
    Ak = A(:,:,k);
    e_orth(k) = norm(Ak*Ak' - eye(3), 'fro');
    e_det(k)  = det(Ak) - 1;
end

N = size(A, 3);
figure('Name','DCM orthonormality errors');
plot(t, e_orth, 'LineWidth', 1.5);
hold on;
plot(t, e_det, 'LineWidth', 1.5);
grid on;
legend('$\|AA^T-I\|_F$', '$|\det(A)-1|$', 'Interpreter', 'latex', 'Location', 'best');  % Divergence as simulation continues can be spotted

%%
%%% Task 2
% Orthonormalize the matrix at each timestep:
% Traditional numerical integration procedures introduce numerical errors that affect the orthonormality
% of the solution. A possible solution is to use structure-preserving integrators. 
% Or to orthonormalize the solution at each timestep

clear all;
%close all;
clc;

% Data
Ix = 0.070;      % [kg m^2]
Iy = 0.055;      % [kg m^2]
Iz = 0.025;      % [kg m^2]

I = diag([Ix Iy Iz]);
w0 = [0.45; 0.52; 0.55];

A0 = eye(3);

% Simulation Options
tf = 1000;
dt = 0.1;

sim_options.SolverType = 'Fixed-step';   % Set the solver type to Fixed-step
sim_options.Solver     = 'ode4';         % Select ode4 as solver
sim_options.FixedStep  = 'dt';           % Select a time step of 0.1 s
sim_options.StartTime  = '0';            % Start from 0 seconds [default]
sim_options.StopTime   = 'tf';           % End the simulation at t=100s

% Simulation
res = sim('Lab04_task2_ALE.slx', sim_options);

w = res.w.Data;
t = res.t.Time;
A = res.A.Data;

e_orth = zeros(numel(t),1);
e_det  = zeros(numel(t),1);

for k = 1:numel(t)
    Ak = A(:,:,k);
    e_orth(k) = norm(Ak*Ak' - eye(3), 'fro');
    e_det(k)  = det(Ak) - 1;
end

N = size(A, 3);
figure('Name','DCM orthonormality errors');
plot(t, e_orth, 'LineWidth', 1.5);
hold on;
plot(t, e_det, 'LineWidth', 1.5);
grid on;
legend('$\|AA^T-I\|_F$', '$|\det(A)-1|$', 'Interpreter', 'latex', 'Location', 'best');  


%% 
%%% Task 3
% Kinematics simulation using quaternions:
% Traditional numerical integration procedures introduce numerical errors that affect the orthonormality
% of the solution. A possible solution is to use structure-preserving integrators. 
% Or to orthonormalize the solution at each timestep

clear;
% close all;
clc;

% Data
% Inertia Matrix
Ix = 0.070;      % [kg m^2]
Iy = 0.055;      % [kg m^2]
Iz = 0.025;      % [kg m^2]

I = diag([Ix Iy Iz]);

% Initial Conditions
w0 = [0.45; 0.52; 0.55];

q0 = [0; 0; 0; 1];

% Simulation Options
tf = 1000;
dt = 0.1;

sim_options.SolverType = 'Fixed-step';   % Set the solver type to Fixed-step
sim_options.Solver     = 'ode4';         % Select ode4 as solver
sim_options.FixedStep  = 'dt';           % Select a time step of 0.1 s
sim_options.StartTime  = '0';            % Start from 0 seconds [default]
sim_options.StopTime   = 'tf';           % End the simulation at t=100s


% Model Simulation 
% Governing equations simulated in "Lab03_task1_ALE.slx"

res = sim('Lab04_task3_ALE.slx', sim_options);

w = res.w.Data;
t = res.t.Time;
q = res.q.Data;

% Plot Results

figure('Name','Quaternions kinematics simulation results (Omega)');
plot(t, w, 'LineWidth', 1.5);
grid on; 
legend(["$\omega_{x}$", "$\omega_{y}$", "$\omega_{z}$"], 'Interpreter', 'latex');
xlabel('t [s]', 'Interpreter','latex');
ylabel('$\omega$ [rad/s]', 'Interpreter', 'latex');

%
% Playing with different values of the inertia tensor & plot results

inertiaCases = [Ix Iy Iz; 0.080 0.055 0.025; 0.070 0.065 0.025];

figure('Name','Inertia variation results, quaternions');
xlabel('t [s]', 'Interpreter','latex');
ylabel('$\omega$ [rad/s]', 'Interpreter', 'latex');
labels = strings(0);

for idx = 1:size(inertiaCases, 1)
    I = diag(inertiaCases(idx, :));
    res = sim('Lab04_task3_ALE.slx', sim_options); 
    plot(res.t.Time, res.w.Data, 'LineWidth', 1.5); 
    hold on;
    grid on;

    labels(end+1) = sprintf('$\\omega_{x}$, $I_{xx}$ = %g', inertiaCases(idx,1));
    labels(end+1) = sprintf('$\\omega_{y}$, $I_{yy}$ = %g', inertiaCases(idx,2));
    labels(end+1) = sprintf('$\\omega_{z}$, $I_{zz}$ = %g', inertiaCases(idx,3));
end

legend(labels, 'Interpreter', 'latex', 'Location', 'best');

% Different initial conditions
I = diag([Ix Iy Iz]);

% Initial Conditions
w0 = [0.57; 0.86; 0.22];

res = sim('Lab04_task3_ALE.slx', sim_options);

w = res.w.Data;
t = res.t.Time;
q = res.q.Data;

% Plot Results

figure('Name',['Quaternions kinematics simulation results (Omega), different initial conditions']);
plot(t, w, 'LineWidth', 1.5);
grid on; 
legend(["$\omega_{x}$", "$\omega_{y}$", "$\omega_{z}$"], 'Interpreter', 'latex');
xlabel('t [s]', 'Interpreter','latex');
ylabel('$\omega$ [rad/s]', 'Interpreter', 'latex');

%
% Testing normality of the propagated solution ( with original w0 and
% Inertia)
%   Test to see if q lenght remains constant

I = diag([Ix Iy Iz]);
w0 = [0.45; 0.52; 0.55];

res = sim('Lab04_task3_ALE.slx', sim_options);

w = res.w.Data;
t = res.t.Time;
q = res.q.Data;

q_norm_sq = sum(q.^2, 2);
q_norm    = sqrt(q_norm_sq);

e_norm    = abs(q_norm - 1);
e_norm_sq = abs(q_norm_sq - 1);

figure('Name','Quaternion onormality errors');
plot(t, e_norm, 'LineWidth', 1.5);
hold on;
legend('$\|qq^T-I\|_F$','Interpreter', 'latex', 'Location', 'best');
