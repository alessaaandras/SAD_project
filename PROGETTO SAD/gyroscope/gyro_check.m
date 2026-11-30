%% Verification of the Astrix NS gyro Simulink model (gyroscope.slx)
% Runs the model in isolated configurations and compares the output
% statistics with the values expected from the datasheet / notes model:
%   wS_meas = wS + n + b,   n = sigma_n*zeta_n,   b_dot = sigma_b*zeta_b
clear; clc;
% Load parameters (struct gyro). gyroscope.slx shadows gyroscope.m, so the script
% cannot be called by name; rename it (e.g. gyro_params.m) to avoid this workaround.
if isfile('gyro_params.m'), gyro_params; else, eval(fileread('gyroscope.m')); end
mdl = 'gyroscope';
load_system(mdl);
Ts  = gyro.Ts;                  % in case a block uses plain Ts
lbl  = {'FAIL', 'ok'};
pass = @(ok) lbl{double(ok) + 1};

%% Test 1 - pass-through: no noise, no bias -> output must equal input
g = gyro; g.ARW = 0; g.sigma_b = 0; g.b0 = zeros(3,1);
w0 = [0.01; -0.02; 0.03];                       % [rad/s]
[t, y] = run_gyro(mdl, g, 60, w0);
err = max(abs(y - w0.'), [], 'all');
fprintf('\nTest 1  pass-through        max|y - wS| = %.2e rad/s          [%s]\n', err, pass(err < 1e-12));

%% Test 2 - ARW only: std per sample, axis independence, Allan deviation
g = gyro; g.sigma_b = 0; g.b0 = zeros(3,1);
T = 3*3600;                                     % 3 h of data
[t, y] = run_gyro(mdl, g, T, zeros(3,1));
s  = std(y);
fprintf('Test 2a ARW std per sample  expected %.3e, got [%.3e %.3e %.3e] rad/s  [%s]\n', ...
        gyro.sigma_n, s, pass(all(abs(s/gyro.sigma_n - 1) < 0.02)));
m  = mean(y);
fprintf('Test 2b ARW zero mean       mean = [%.1e %.1e %.1e] (3sigma of mean = %.1e)  [%s]\n', ...
        m, 3*gyro.sigma_n/sqrt(numel(t)), pass(all(abs(m) < 3*gyro.sigma_n/sqrt(numel(t)))));
C  = corrcoef(y); c = max(abs(C(~eye(3))));
fprintf('Test 2c axes independent    max |corr| between axes = %.3f      [%s]\n', c, pass(c < 0.02));
% Allan deviation: for pure ARW, sigma(tau) = ARW/sqrt(tau)
tau = Ts*round(logspace(0, 3, 15));             % 0.1 s ... 100 s
ad  = allan_dev(y(:,1), Ts, tau);
ARW_est = mean(ad .* sqrt(tau));                % [rad/sqrt(s)]
ARW_est_deg = ARW_est*180/pi*60;                % [deg/sqrt(h)]
fprintf('Test 2d Allan dev -> ARW    expected %.4f, got %.4f deg/sqrt(h)       [%s]\n', ...
        gyro.ARW_deg_rth, ARW_est_deg, pass(abs(ARW_est/gyro.ARW - 1) < 0.05));
figure('Name','Allan deviation (ARW only)');
loglog(tau, ad*180/pi*3600, 'o-', tau, gyro.ARW./sqrt(tau)*180/pi*3600, '--');
grid on; xlabel('\tau [s]'); ylabel('\sigma(\tau) [deg/h]');
legend('simulated, x axis', 'ARW/\surd\tau (datasheet)');

%% Test 3 - bias only: starts at b0, drifts slowly as a random walk
g = gyro; g.ARW = 0;
T = 3600;
[t, y] = run_gyro(mdl, g, T, zeros(3,1));
e0 = max(abs(y(1,:).' - gyro.b0));
fprintf('Test 3a initial bias        max|y(0) - b0| = %.2e rad/s             [%s]\n', e0, pass(e0 < 1e-15));
db = y(end,:).' - gyro.b0;                      % drift after 1 h
fprintf('Test 3b bias drift in 1 h   [%.2e %.2e %.2e] rad/s, expected ~ %.2e (1sigma)\n', ...
        db, gyro.sigma_b*sqrt(T));
% Monte-Carlo-free check of the drift: increments must have std sigma_b*sqrt(Ts)
sd = std(diff(y));
fprintf('Test 3c bias increment std  expected %.3e, got [%.3e %.3e %.3e]  [%s]\n', ...
        gyro.sigma_b*sqrt(Ts), sd, pass(all(abs(sd/(gyro.sigma_b*sqrt(Ts)) - 1) < 0.05)));

%% Test 4 - full model: attitude drift from integrating the measured rate (wS = 0)
T = 3600;
[t, y] = run_gyro(mdl, gyro, T, zeros(3,1));
ang = cumsum(y)*Ts;                             % [rad] integrated rate error
ang_exp = gyro.b0.'*T;                          % bias term dominates
fprintf('Test 4  angle error at 1 h  got [%.4f %.4f %.4f] deg\n', ang(end,:)*180/pi);
fprintf('        bias part b0*T      =   [%.4f %.4f %.4f] deg,  ARW part ~ %.4f deg (1sigma)\n', ...
        ang_exp*180/pi, gyro.ARW*sqrt(T)*180/pi);
figure('Name','Integrated angle error (full model, wS = 0)');
plot(t/60, ang*180/pi); hold on; plot(t/60, (t*gyro.b0.')*180/pi, 'k--');
grid on; xlabel('t [min]'); ylabel('angle error [deg]');
legend('x','y','z','b0 \cdot t','Location','best');

%% ---------------- helpers ----------------
function [t, y] = run_gyro(mdl, g, T, w0)
    t_in = (0:g.Ts:T).';
    u    = repmat(w0.', numel(t_in), 1);
    in   = Simulink.SimulationInput(mdl);
    in   = in.setVariable('gyro', g);
    in   = in.setVariable('Ts', g.Ts);
    in   = in.setExternalInput([t_in u]);
    % wS must be a 3-vector; set it here in case the Inport dimensions are left at -1
    in   = in.setBlockParameter([mdl '/wS'], 'PortDimensions', '3', ...
                                [mdl '/wS'], 'SampleTime', 'gyro.Ts');
    in   = in.setModelParameter('StopTime', num2str(T), ...
                                'SolverType', 'Fixed-step', 'FixedStep', num2str(g.Ts), ...
                                'SaveOutput', 'on', 'SaveFormat', 'Dataset', ...
                                'ReturnWorkspaceOutputs', 'on');
    out  = sim(in);
    ts   = out.yout{1}.Values;
    t    = ts.Time;
    y    = squeeze(ts.Data);
    if size(y,1) == 3 && size(y,2) ~= 3, y = y.'; end
end

function ad = allan_dev(y, Ts, tau)
    ad = zeros(size(tau));
    for k = 1:numel(tau)
        m  = round(tau(k)/Ts);
        nb = floor(numel(y)/m);
        a  = mean(reshape(y(1:nb*m), m, nb), 1);
        ad(k) = sqrt(0.5*mean(diff(a).^2));
    end
end
