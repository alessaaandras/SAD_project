%% SAD-53 | SUN POINTING VALIDATION

%% 1. Initialization and simulation

run(fullfile('..','SAD53_MAIN_SCRIPT.m'));
run('SAD53_SP_Init.m');

%% Handover test conditions

theta0 = deg2rad(0.5);

u = [1;2;3]/sqrt(14);

U = [0    -u(3)  u(2);
    u(3)  0    -u(1);
    -u(2)  u(1)  0];

E0 = eye(3) - sin(theta0)*U + ...
    (1-cos(theta0))*U^2;

A0 = E0*A_DN(:,:,1);

omega0_B = E0*omega_ref_D + 0.001*u;

w0 = omega0_B;

out = sim('SAD53_SP_Testbench', ...
    'ReturnWorkspaceOutputs','on');

A_ts = out.sp_A_ts;
w_ts = out.sp_w_ts;
M_ts = out.sp_M_ts;

t_sim = A_ts.Time;
N = numel(t_sim);
assert(N > 0 && abs(t_sim(1)) < 1e-8);

assert(numel(w_ts.Time) == N);
assert(max(abs(t_sim(:)-w_ts.Time(:))) < 1e-8);

% Verify alignment with the guidance timeline
idx_ref = round(t_sim(:)/dt) + 1;

assert(all(idx_ref >= 1 & idx_ref <= numel(t)));
assert(max(abs(t_sim(:)-reshape(t(idx_ref),[],1))) < 1e-8);

assert(abs(t_sim(end)-tEnd) < 1e-8);

% Verify the initial state returned by the current simulation
assert(norm(squeeze(getdatasamples(A_ts,1)) - A0,'fro') < 1e-12);
assert(norm(reshape(getdatasamples(w_ts,1),3,1) - w0) < 1e-12);

%% 2. Performance parameters

theta_Sun = zeros(N,1);
theta_A = zeros(N,1);

omega_norm = zeros(N,1);
omega_err = zeros(N,1);

ortho_err = zeros(N,1);
det_err = zeros(N,1);

for k = 1:N

    % Actual spacecraft state
    A = squeeze(getdatasamples(A_ts,k));
    w = reshape(getdatasamples(w_ts,k),3,1);

    % Desired attitude and Sun direction
    A_d = A_DN(:,:,idx_ref(k));
    s_N = sunN(:,idx_ref(k));

    % Total attitude error
    E = A*A_d';

    S = (E-E')/2;

    e_A = [S(3,2);
        S(1,3);
        S(2,1)];

    theta_A(k) = atan2d(norm(e_A), ...
        (trace(E)-1)/2);

    % Sun pointing error
    s_B = A*s_N;
    z_B = [0;0;1];

    theta_Sun(k) = atan2d(norm(cross(s_B,z_B)), ...
        dot(s_B,z_B));

    % Angular velocity error
    omega_norm(k) = norm(w);

    e_omega = w-E*omega_ref_D;
    omega_err(k) = norm(e_omega);

    % DCM numerical consistency
    ortho_err(k) = norm(A*A'-eye(3),'fro');
    det_err(k) = abs(det(A)-1);

end

%% 3. Control torque

M_norm = zeros(numel(M_ts.Time),1);

for k = 1:numel(M_ts.Time)

    M = squeeze(getdatasamples(M_ts,k));

    M_norm(k) = norm(M);

end

%% 4. Performance results

fprintf('\n--- SUN POINTING PERFORMANCE ---\n');

fprintf('Initial Sun error: %.8e deg\n',theta_Sun(1));
fprintf('Maximum Sun error: %.8e deg\n',max(theta_Sun));
fprintf('Final Sun error: %.8e deg\n',theta_Sun(end));

fprintf('RMS Sun error: %.8e deg\n', ...
    sqrt(mean(theta_Sun.^2)));

sorted_Sun_error = sort(theta_Sun);
P95_Sun = sorted_Sun_error(ceil(0.95*N));

fprintf('P95 Sun error: %.8e deg\n',P95_Sun);

fprintf('Maximum attitude error: %.8e deg\n',max(theta_A));
fprintf('Final attitude error: %.8e deg\n',theta_A(end));

fprintf('Final angular velocity: %.8e rad/s\n', ...
    omega_norm(end));

fprintf('Final angular velocity error: %.8e rad/s\n', ...
    omega_err(end));

fprintf('Peak control torque: %.8e Nm\n',max(M_norm));

fprintf('Maximum orthogonality error: %.8e\n',max(ortho_err));
fprintf('Maximum determinant error: %.8e\n',max(det_err));

%% 5. Handover acceptance criteria

t_acq = 180; % Proposed acquisition allowance [s]

steady = t_sim >= t_acq;

valid = theta_Sun <= 1e-3 & ...
    theta_A <= 1e-3 & ...
    omega_err <= 1e-8;

k_last = find(~valid,1,'last');

if isempty(k_last)
    t_settle = t_sim(1);
elseif k_last < N
    t_settle = t_sim(k_last+1);
else
    t_settle = NaN;
end

fprintf('Settling time: %.2f s\n',t_settle);

pass_Sun = all(theta_Sun(steady) <= 1e-3);
pass_A = all(theta_A(steady) <= 1e-3);
pass_omega = all(omega_err(steady) <= 1e-8);
pass_ortho = max(ortho_err) <= 1e-8;
pass_det = max(det_err) <= 1e-8;

if all([pass_Sun,pass_A,pass_omega,pass_ortho,pass_det])
    disp('Handover performance: PASS');
else
    disp('Handover performance: FAIL');
end

%% 6. Performance plots

figure('Name','SAD53 Sun Pointing Performance');

tiledlayout(4,1);

nexttile;
plot(t_sim,theta_Sun,'LineWidth',1.5);
ylabel('Sun error [deg]');
grid on;

nexttile;
plot(t_sim,theta_A,'LineWidth',1.5);
ylabel('Attitude error [deg]');
grid on;

nexttile;
plot(t_sim,omega_err,'LineWidth',1.5);
ylabel('Rate error [rad/s]');
grid on;

nexttile;
plot(M_ts.Time,M_norm,'LineWidth',1.5);
ylabel('Torque [Nm]');
xlabel('Time [s]');
grid on;