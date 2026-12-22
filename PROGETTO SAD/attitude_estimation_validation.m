% Extract simulation data
A_est  = out.A_est_ts.Data;
A_true = out.A;

time = out.A_est_ts.Time(:);

AE_valid = out.AE_valid_ts.Data(:) == 1;
AD_valid = out.AD_absolute_valid(:) == 1;

N = length(time);

%% Check time alignment

assert(numel(out.tout) == N && all(abs(time - out.tout(:)) < 1e-8))
assert(numel(out.AE_valid_ts.Time) == N && all(abs(time - out.AE_valid_ts.Time(:)) < 1e-8))
assert(isequal(size(A_true), [3 3 N]))
assert(numel(AD_valid) == N)

%% Initialize variables

error_deg = nan(N,1);
orth_error = nan(N,1);
det_error = nan(N,1);

%% Calculate attitude error

for k = 1:N

    if AE_valid(k)

        A_hat = A_est(:,:,k);
        A_ref = A_true(:,:,k);

        if all(isfinite(A_hat(:))) && ...
           all(isfinite(A_ref(:)))

            % Relative attitude matrix
            A_error = A_hat * A_ref';

            % Angular error
            c = (trace(A_error)-1)/2;

            % Numerical protection
            c = max(-1,min(1,c));

            error_deg(k) = acosd(c);

            % Orthogonality check
            orth_error(k) = norm( ...
                A_hat*A_hat' - eye(3),'fro');

            % Determinant check
            det_error(k) = abs(det(A_hat)-1);

        end
    end
end

%% Separate operating modes

valid = AE_valid & isfinite(error_deg);

% Absolute attitude determination
direct = valid & AD_valid;

% Gyroscope propagation
propagation = valid & ~AD_valid;

%% Plot attitude error

figure

plot(time,error_deg,'k','LineWidth',1.2)
hold on

err_prop = error_deg;
err_prop(~propagation) = NaN;

plot(time,err_prop,'r','LineWidth',1.4)

xlabel('Time [s]')
ylabel('Attitude error [deg]')
title('Attitude Estimation Error')
legend('Total estimation error','Gyro propagation')
grid on

%% Statistics

fprintf('\nATTITUDE ESTIMATION VALIDATION\n');

fprintf('AD availability = %.4f %%\n', ...
    100*mean(AD_valid));

fprintf('AE availability = %.4f %%\n', ...
    100*mean(valid));

fprintf('Invalid data with AE valid flag = %d\n', ...
    sum(AE_valid & ~isfinite(error_deg)));

if any(valid)

    fprintf('\nTOTAL ERROR\n');
    fprintf('P50 = %.5f deg\n',median(error_deg(valid)));
    fprintf('P95 = %.5f deg\n',prctile(error_deg(valid),95));
    fprintf('Max = %.5f deg\n',max(error_deg(valid)));

    fprintf('\nDCM VALIDATION\n');
    fprintf('Max orthogonality error = %.5e\n', ...
        max(orth_error(valid)));

    fprintf('Max determinant error = %.5e\n', ...
        max(det_error(valid)));

end

if any(direct)

    fprintf('\nABSOLUTE DETERMINATION\n');
    fprintf('P95 = %.5f deg\n', ...
        prctile(error_deg(direct),95));

end

if any(propagation)

    fprintf('\nGYROSCOPE PROPAGATION\n');
    fprintf('P50 = %.5f deg\n', ...
        median(error_deg(propagation)));

    fprintf('P95 = %.5f deg\n', ...
        prctile(error_deg(propagation),95));

    fprintf('Max = %.5f deg\n', ...
        max(error_deg(propagation)));

end