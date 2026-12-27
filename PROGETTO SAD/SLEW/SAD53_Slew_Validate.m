
%% SAD-53 | SLEW VALIDATION

%% 1. Simulation
out = sim('SAD53_Slew_Testbench', ...
    'ReturnWorkspaceOutputs','on');

A_ts = out.slew_A_ts;
w_ts = out.slew_w_ts;
M_ts = out.slew_M_ts;

t = A_ts.Time;
N = numel(t);

assert(numel(w_ts.Time) == N);
assert(max(abs(t-w_ts.Time)) < 1e-9);

%% 2. Performance parameters
theta_err = zeros(N,1);
omega_norm = zeros(N,1);
M_norm = zeros(numel(M_ts.Time),1);

for k = 1:N

    A = squeeze(getdatasamples(A_ts,k));
    w = squeeze(getdatasamples(w_ts,k));

    E = A * A_ref';

    c = (trace(E)-1)/2;
    c = max(-1,min(1,c));

    theta_err(k) = acosd(c);
    omega_norm(k) = norm(w);

end

for k = 1:numel(M_ts.Time)

    M = squeeze(getdatasamples(M_ts,k));
    M_norm(k) = norm(M);

end

%% 3. Settling time
theta_tol = 0.5;    % [deg]
omega_tol = 1e-3;   % [rad/s]

valid = theta_err <= theta_tol & ...
    omega_norm <= omega_tol;

k_last = find(~valid,1,'last');

if isempty(k_last)
    t_settle = t(1);
elseif k_last < N
    t_settle = t(k_last+1);
else
    t_settle = NaN;
end

%% 4. Results
fprintf('\n--- SLEW PERFORMANCE ---\n');
fprintf('Initial error: %.6f deg\n',theta_err(1));
fprintf('Final error: %.6f deg\n',theta_err(end));
fprintf('Final angular rate: %.6e rad/s\n',omega_norm(end));
fprintf('Peak angular rate: %.6f rad/s\n',max(omega_norm));
fprintf('Peak torque: %.6f Nm\n',max(M_norm));
fprintf('Settling time: %.2f s\n',t_settle);

if valid(end)
    disp('Final performance: PASS');
else
    disp('Final performance: FAIL');
end

%% 5. Plots
figure('Name','SAD53 Slew Performance');
tiledlayout(3,1);

nexttile;
plot(t,theta_err,'LineWidth',1.5);
yline(theta_tol,'--r');
ylabel('Error [deg]');
grid on;

nexttile;
plot(t,omega_norm,'LineWidth',1.5);
yline(omega_tol,'--r');
ylabel('Angular rate [rad/s]');
grid on;

nexttile;
plot(M_ts.Time,M_norm,'LineWidth',1.5);
ylabel('Torque [Nm]');
xlabel('Time [s]');
grid on;
