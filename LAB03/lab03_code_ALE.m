%%%%%%%%%%% LAB 03 %%%%%%%%%%%%%%%%%%%
%
% Euler Equations: Matrix form and Simulink model for S/C w/ rotational
% motion
%
%%% Task 1
% Simulate the rotational motion
% of a 3U Cubesat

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

% Simulation Options
tf = 1000;
dt = 0.1;

sim_options.SolverType = 'Fixed-step';   % Set the solver type to Fixed-step
sim_options.Solver     = 'ode4';         % Select ode4 as solver
sim_options.FixedStep  = 'dt';          % Select a time step of 0.1 s
sim_options.StartTime  = '0';            % Start from 0 seconds [default]
sim_options.StopTime   = 'tf';          % End the simulation at t=100s


% Model Simulation 

result = sim('Lab03_task1_ALE.slx', sim_options);

% Plot results

t = result.t.Time;
w = result.w.Data;

figure('Name','Numerical Omega against Time');
plot(t, w, 'LineWidth', 1.5);
grid on; 
legend(["$\omega_{x}$", "$\omega_{y}$", "$\omega_{z}$"], 'Interpreter', 'latex');
xlabel('t [s]', 'Interpreter','latex');
ylabel('$\omega$ [rad/s]', 'Interpreter', 'latex');

%%
%%% Task 2

clear all;

% Variables set-up
Ix = 0.0504;      % [kg m^2]
Iy = 0.0504;      % [kg m^2]
Iz = 0.0109;      % [kg m^2]

I = diag([Ix Iy Iz]);

w0 = randn(3,1);

% Solver settings
tf = 1000;
dt = 0.1;

sim_options.SolverType = 'Fixed-step';   % Set the solver type to Fixed-step
sim_options.Solver     = 'ode4';         % Select ode4 as solver
sim_options.FixedStep  = 'dt';          
sim_options.StartTime  = '0';            
sim_options.StopTime   = 'tf';          


% Launch simulation

ris = sim('Lab03_task1_ALE.slx', sim_options);  % Same model as task 1: same equations

t = ris.t.Time;
w = ris.w.Data;

% Analitical solution
lambda   = ((Iy - Iz) / Ix) * w0(3);
analytic = [w0(1) .* cos(lambda * t) - w0(2) * sin(lambda * t)...
            w0(1) .* sin(lambda * t) + w0(2) * cos(lambda * t)...
            w0(3) .* ones(size(t))];

% Plot for comparison
figure('Name','Omega analytic & numerical');
subplot(2,1,1)
plot(t, w, 'LineWidth', 1.5);
grid on; 
legend(["$\omega_{x}$", "$\omega_{y}$", "$\omega_{z}$"], 'Interpreter', 'latex');
xlabel('t [s]', 'Interpreter','latex');
ylabel('$\omega_{simulink}$ [rad/s]', 'Interpreter', 'latex');

subplot(2,1,2)
plot(t, analytic, 'LineWidth', 1.5);
grid on; 
legend(["$\omega_{x}$", "$\omega_{y}$", "$\omega_{z}$"], 'Interpreter', 'latex');
xlabel('t [s]', 'Interpreter','latex');
ylabel('$\omega_{analytic}$ [rad/s]', 'Interpreter', 'latex');


%%% Asymmetric case (task 2)

% Variables set-up
Ix = 0.0700;      % [kg m^2]
Iy = 0.0550;      % [kg m^2]
Iz = 0.0250;      % [kg m^2]

I = diag([Ix Iy Iz]);

% Launch simulation

ris_as = sim('Lab03_task1_ALE.slx', sim_options);  % Same model as task 1: same equations

t = ris_as.t.Time;
w = ris_as.w.Data;

% Analitical solution
lambda   = ((Iy - Iz) / Ix) * w0(3);
analytic = [w0(1) .* cos(lambda * t) - w0(2) * sin(lambda * t)...
            w0(1) .* sin(lambda * t) + w0(2) * cos(lambda * t)...
            w0(3) .* ones(size(t))];

% Plot for comparison
figure('Name','Omega analytic & numerical with Asymmetric I');
subplot(2,1,1)
plot(t, w, 'LineWidth', 1.5);
grid on; 
legend(["$\omega_{x}$", "$\omega_{y}$", "$\omega_{z}$"], 'Interpreter', 'latex');
xlabel('t [s]', 'Interpreter','latex');
ylabel('$\omega_{simulink}$ [rad/s]', 'Interpreter', 'latex');

subplot(2,1,2)
plot(t, analytic, 'LineWidth', 1.5);
grid on; 
legend(["$\omega_{x}$", "$\omega_{y}$", "$\omega_{z}$"], 'Interpreter', 'latex');
xlabel('t [s]', 'Interpreter','latex');
ylabel('$\omega_{analytic}$ [rad/s]', 'Interpreter', 'latex');


%% Task 3
%
% Assess stability
% Same governing equations as Task 1 -> Same simulink model

clear all;

% Variables set-up
Ix = 0.0250;      % [kg m^2]
Iy = 0.0550;      % [kg m^2]
Iz = 0.0700;      % [kg m^2]

I = diag([Ix Iy Iz]);

% Initial conditions
w0 = 2 * pi; % [rad/s]

% Solver settings
tf = 1000;
dt = 0.1;

sim_options.SolverType = 'Fixed-step';   % Set the solver type to Fixed-step
sim_options.Solver     = 'ode4';         % Select ode4 as solver
sim_options.FixedStep  = 'dt';          
sim_options.StartTime  = '0';            
sim_options.StopTime   = 'tf';          

% Simulation 

% for spinning axis direction

res_cell = cell(3,1);

for j=1:3
    w0 = 1e-1.* ones(3,1);
    w0(j) = 2*pi;
    res_cell{j} = sim('Lab03_task1_ALE.slx', sim_options);
end

% Plot
figure('Name','Omega switching spinning axis direction');

for j=1:3
    subplot(3,1,j);
    plot(res_cell{j}.t.Time, res_cell{j}.w.Data, LineWidth=1); 
    hold on;
    grid on;
    ylabel('$\omega$ [rad/s]', 'Interpreter', 'latex');
    legend({"$\omega_x$", "$\omega_y$", "$\omega_z$"}, 'Interpreter', 'latex');
end

% for different values of off-axis initial angular velocities

eps_vec   = [1e-3; 1e-2; 1e-1; 5e-1];  % Variable off-axis initial angular velocities coefficients
res_cell2 = cell(3, numel(eps_vec));   % Results initialization

for j = 1:3
    for k = 1:numel(eps_vec)
        w0 = eps_vec(k) .* ones(3,1);   % componenti off-axis
        w0(j) = 2*pi;                   % asse di spin
        res_cell2{j,k} = sim('Lab03_task1_ALE.slx', sim_options);
    end
end

%
% Plot
figure('Name','Omega changing w0 & switching spinning axis direction');
for j=1:3
    for k = 1:numel(eps_vec)
        subplot(3, numel(eps_vec), (j-1)*numel(eps_vec) + k);
        plot(res_cell2{j,k}.t.Time, res_cell2{j,k}.w.Data, LineWidth=1); 
        hold on;
        grid on;
        ylabel('$\omega$ [rad/s]', 'Interpreter', 'latex');
        legend({"$\omega_x$", "$\omega_y$", "$\omega_z$"}, 'Interpreter', 'latex');
    end
end


%% Task 4
% stability of a dual -spin spacecraft

clear all;
clc;

% Variables set-up
Ix = 0.0700;      % [kg m^2]
Iz = 0.0250;      % [kg m^2]
Iy = 0.0550;      % [kg m^2]
% Iz = 0.0504;      % [kg m^2]
% Iy = 0.0109;      % [kg m^2]
Ir = 0.0005;
I = diag([Ix Iy Iz]);

% Initial conditions
w0  = [1e-6;
       1e-6;
       0.02];
w0r = 2 * pi;
Tw  = 0;

% Solver settings
tf = 500;
dt = 0.1;

sim_options.SolverType = 'Fixed-step';   % Set the solver type to Fixed-step
sim_options.Solver     = 'ode4';         % Select ode4 as solver
sim_options.FixedStep  = 'dt';          
sim_options.StartTime  = '0';            
sim_options.StopTime   = 'tf';          


% Simulation

res = sim('Lab03_task4_ALE.slx',sim_options);

t = res.t.Time;
w = res.w.Data;

%
% Plots
figure('Name', 'Omega for dual spin S/C');
plot(t, w(:,1:3), LineWidth=1); hold on;
ylim('padded');
grid on;
ylabel('$\omega$ [rad/s]', 'Interpreter', 'latex');
legend({"$\omega_x$", "$\omega_y$", "$\omega_z$"}, 'Interpreter', 'latex');


% New Variables set-up
Ix = 0.0700;      % [kg m^2]
Iz = 0.0504;      % [kg m^2]
Iy = 0.0109;      % [kg m^2]
Ir = 0.0005;
I = diag([Ix Iy Iz]);
      
% Simulation

res = sim('Lab03_task4_ALE.slx',sim_options);

t = res.t.Time;
w = res.w.Data;

%
% Plots
figure('Name', 'Omega for Iy = 0.0109 and Iz = 0.0504, dual spin S/C' );
plot(t, w(:,1:3), LineWidth=1); hold on;
ylim('padded');
grid on;
ylabel('$\omega$ [rad/s]', 'Interpreter', 'latex');
legend({"$\omega_x$", "$\omega_y$", "$\omega_z$"}, 'Interpreter', 'latex');
