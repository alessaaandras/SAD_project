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
epsi  = 0.05;      % Comparison term for cos(theta) to identify singularities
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
A   = res.A.Data;

% Plot results
figure('Name','Euler angles kinematics simulation');
plot(t, ang, 'LineWidth', 1.5);
grid on; 
legend(["$\Phi_{x}$", "$\Theta{y}$", "$\Gamma{z}$"], 'Interpreter', 'latex');
xlabel('t [s]', 'Interpreter','latex');
ylabel('$\omega$ [rad/s]', 'Interpreter', 'latex');

%%
%%% Task 2
% Simulate the pointing error of a spin-stabilized S/C

clear;
close all;
clc;

% Data
% Inertia Matrix
Ix = 0.070;      % [kg m^2]
Iy = 0.055;      % [kg m^2]
Iz = 0.025;      % [kg m^2]

I = diag([Ix Iy Iz]);

% Simulation Options
epsi  = 0.05;      % Comparison term for cos(theta) to identify singularities
tf = 1000;
dt = 0.1;

sim_options.SolverType = 'Fixed-step';   % Set the solver type to Fixed-step
sim_options.Solver     = 'ode4';         % Select ode4 as solver
sim_options.FixedStep  = 'dt';           % Select a time step of 0.1 s
sim_options.StartTime  = '0';            % Start from 0 seconds [default]
sim_options.StopTime   = 'tf';           % End the simulation at t=100s

% Initial Conditions
c = linspace(0.2,2 * pi, 10);

% % Initial Parameters computation for h0
figure('Name', 'Euler angles for different C')
labels = strings(0);
%err = NaN(3,length(c));
n = numel(c);

for i = 1: length(c)
    w0 = [c(i); 0.1 ; 0.1];
    H0 = I * w0;
    h0 = norm(H0);
    ang0 = I * w0;

    res = sim('Lab05_task2_ALE.slx', sim_options);
    
    t{:, :, i} = res.t;
    w = res.w;
    ang = res.ang;
    err{:, :, i} = res.err;
    
    subplot(ceil(n/2),2,i)
    plot(t{:, :, i}, ang, 'LineWidth', 1.5);
    grid on; 
    hold on;

    % labels(end+1) = sprintf('$\\Phi$, $I_{xx}$ = %g', c(i));
    % labels(end+1) = sprintf('$\\Theta$, $I_{yy}$ = %g', c(i));
    % labels(end+1) = sprintf('$\\Gamma$, $I_{zz}$ = %g', c(i));
end

% legend(labels, 'Interpreter', 'latex', 'Location', 'best');

figure('Name', 'Pointing error wrt nominal direction')
% labels = strings(0);


%linkaxes(ax, 'x');
for i = 1:length(c)
    subplot(ceil(n/2), 2, i);
    plot(t{:,:,i},err{:,:,i}, 'LineWidth', 1.5);
    grid on;
    hold on;
    xlabel('t [s]', 'Interpreter', 'latex');
    ylabel('Pointing error', 'Interpreter', 'latex');

    % labels(end+1) = sprintf('$err for \\omega_{x} = %g', c(i));
end

% legend(labels, 'Interpreter', 'latex', 'Location', 'best');
