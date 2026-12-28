%% SAD-53 | Sun-pointing with disturbances (SP6.2–SP6.3)
clearvars
clc

%% 1. Common initialization
spFolder = fileparts(mfilename('fullpath'));
run(fullfile(spFolder,'..','SAD53_MAIN_SCRIPT.m'));
run(fullfile(spFolder,'SAD53_SP_Init.m'));

model = 'SAD53_SP_Testbench';
load_system(fullfile(spFolder,[model '.slx']));
assert(strcmp(get_param(model,'LoadInitialState'),'off'));
assert(strcmp(get_param(model,'FastRestart'),'off'));

names = {'Controlled','Uncontrolled'};
control = [1 0];
logNames = {'sp_A_ts','sp_w_ts','sp_M_ts','sp_dist_ts','sp_sunVisible_ts'};

%% 2. Independent runs from the same nominal state
for j = 1:2
    A0 = A_DN(:,:,1);
    omega0_B = zeros(3,1);
    w0 = omega0_B;
    control_enable = control(j);
    disturbance_enable = 1;

    out = sim(model,'ReturnWorkspaceOutputs','on');
    A_ts = out.sp_A_ts;
    w_ts = out.sp_w_ts;
    M_ts = out.sp_M_ts;
    dist_ts = out.sp_dist_ts;
    visible_ts = out.sp_sunVisible_ts;

    t_sim = A_ts.Time(:);
    N = numel(t_sim);
    assert(N == numel(t) && all(diff(t_sim) > 0));
    assert(abs(t_sim(1)) < 1e-8 && abs(t_sim(end)-tEnd) < 1e-8);
    idx_ref = round(t_sim/dt) + 1;
    assert(all(idx_ref >= 1 & idx_ref <= numel(t)));
    assert(max(abs(t_sim-reshape(t(idx_ref),[],1))) < 1e-8);

    for nLog = 1:numel(logNames)
        signal = out.get(logNames{nLog});
        assert(isa(signal,'timeseries') && isequal(signal.Time(:),t_sim));
        assert(all(isfinite(signal.Data(:))), 'Nonfinite data in %s',logNames{nLog});
    end
    assert(isequal(size(A_ts.Data),[3 3 N]));
    assert(isequal(size(w_ts.Data),[3 1 N]));
    assert(isequal(size(M_ts.Data),[3 1 N]));
    assert(isequal(size(dist_ts.Data),[N 3]));
    assert(isequal(size(visible_ts.Data),[N 1]));
    assert(all(ismember(visible_ts.Data,[0 1])));
    assert(norm(squeeze(getdatasamples(A_ts,1))-A0,'fro') < 1e-12);
    assert(norm(reshape(getdatasamples(w_ts,1),3,1)-w0) < 1e-12);

    if j == 1
        time = t_sim;
        light = logical(visible_ts.Data);
        assert(any(light),'No illuminated samples');
        theta_Sun = zeros(N,2);
        theta_A = zeros(N,2);
        omega_err = zeros(N,2);
        ortho_err = zeros(N,2);
        det_err = zeros(N,2);
        M_norm = zeros(N,2);
        dist_norm = zeros(N,2);
    else
        assert(isequal(time,t_sim) && isequal(light,logical(visible_ts.Data)), ...
            'Time or illumination mismatch between runs');
    end

    %% 3. Attitude and torque errors in the body frame
    for k = 1:N
        A = A_ts.Data(:,:,k);
        w = w_ts.Data(:,1,k);
        A_d = A_DN(:,:,idx_ref(k));
        s_N = sunN(:,idx_ref(k));

        E = A*A_d';
        S = (E-E')/2;
        e_A = [S(3,2); S(1,3); S(2,1)];
        theta_A(k,j) = atan2d(norm(e_A),(trace(E)-1)/2);

        s_B = A*s_N;
        z_B = [0;0;1];
        theta_Sun(k,j) = atan2d(norm(cross(s_B,z_B)),dot(s_B,z_B));
        omega_err(k,j) = norm(w-E*omega_ref_D);
        ortho_err(k,j) = norm(A*A'-eye(3),'fro');
        det_err(k,j) = abs(det(A)-1);
    end

    M_norm(:,j) = reshape(vecnorm(M_ts.Data,2,1),[],1);
    dist_norm(:,j) = vecnorm(dist_ts.Data,2,2);
    hasDisturbance(j) = any(dist_ts.Data(:) ~= 0);
    zeroControl(j) = all(M_ts.Data(:) == 0);
end

%% 4. Sun error statistics [deg] and improvement [%]
% Both runs use the same samples, including the initial transient.
samples = {true(N,1),light};
for region = 1:2
    errors = theta_Sun(samples{region},:);
    sortedErrors = sort(errors,1);
    RMS(region,:) = sqrt(mean(errors.^2,1));
    P95(region,:) = sortedErrors(ceil(0.95*size(errors,1)),:);
    peak(region,:) = max(errors,[],1);
end

assert(all(RMS(:,2) > 0) && all(P95(:,2) > 0), ...
    'Zero uncontrolled denominator in improvement calculation');
gainRMS = 100*(1-RMS(:,1)./RMS(:,2));
gainP95 = 100*(1-P95(:,1)./P95(:,2));

fprintf('\nOrbit %.4f s | duration %.1f s | samples %d | light %d | shadow %d\n', ...
    T,time(end)-time(1),N,nnz(light),nnz(~light));
fprintf('%-32s %15s %15s %15s\n','Metric',names{:},'Reduction [%]');
labels = {'Orbit','Light'};
for region = 1:2
    fprintf('%-32s %15.8g %15.8g %15.6f\n',[labels{region} ' Sun RMS [deg]'], ...
        RMS(region,:),gainRMS(region));
    fprintf('%-32s %15.8g %15.8g %15.6f\n',[labels{region} ' Sun P95 [deg]'], ...
        P95(region,:),gainP95(region));
    fprintf('%-32s %15.8g %15.8g\n',[labels{region} ' Sun max [deg]'],peak(region,:));
end
fprintf('%-32s %15.8g %15.8g\n','Max attitude error [deg]',max(theta_A));
fprintf('%-32s %15.8g %15.8g\n','Max rate error [rad/s]',max(omega_err));
fprintf('%-32s %15.8g %15.8g\n','Max orthogonality error',max(ortho_err));
fprintf('%-32s %15.8g %15.8g\n','Max determinant error',max(det_err));
fprintf('%-32s %15.8g %15.8g\n','Peak control torque [N m]',max(M_norm));
fprintf('%-32s %15.8g %15.8g\n','Peak disturbance torque [N m]',max(dist_norm));

%% 5. Acceptance criteria
criteria = {'At least one full orbit', ...
    'Controlled light P95 <= 0.5 deg', ...
    'Lower controlled RMS and P95 in light', ...
    'DCM orthogonality and determinant errors <= 1e-8 in both runs', ...
    'Nonzero disturbance in both runs', ...
    'Exactly zero uncontrolled torque'};
passed = [time(end)-time(1) >= T, P95(2,1) <= 0.5, ...
    RMS(2,1) < RMS(2,2) && P95(2,1) < P95(2,2), ...
    all(max(ortho_err) <= 1e-8 & max(det_err) <= 1e-8), ...
    all(hasDisturbance), zeroControl(2)];
status = {'FAIL','PASS'};
for c = 1:numel(criteria)
    fprintf('%d. %s %s\n',c,status{1+passed(c)},criteria{c});
end
fprintf('SP6.2-SP6.3: %s\n',status{1+all(passed)});

%% 6. Comparison plots (grey bands indicate eclipse)
edges = diff([false; ~light; false]);
starts = find(edges == 1);
stops = find(edges == -1)-1;
minutes = time/60;
series = {theta_Sun,theta_Sun(:,1),theta_A,omega_err,M_norm,dist_norm};
units = {'Sun error [deg]','Controlled Sun [deg]','Attitude [deg]', ...
    'Rate error [rad/s]','Control [N m]','Disturbance [N m]'};
colors = [0.02 0.35 0.68; 0.83 0.32 0.06];
figure('Name','SAD-53 | SP6.2–SP6.3','Color','w','Position',[80 60 1100 850]);
layout = tiledlayout(3,2,'TileSpacing','compact','Padding','compact');
for panel = 1:6
    ax = nexttile;
    hold on
    values = series{panel};
    top = 1.08*max(values(:));
    if top == 0
        top = 1;
    end
    for ecl = 1:numel(starts)
        left = minutes(starts(ecl));
        right = minutes(stops(ecl))+dt/60;
        patch([left right right left],[0 0 top top],[0.87 0.87 0.87], ...
            'EdgeColor','none','HandleVisibility','off');
    end
    for j = 1:size(values,2)
        plot(minutes,values(:,j),'Color',colors(j,:),'LineWidth',1.2);
    end
    if panel == 1
        legend(names,'Location','northwest');
    elseif panel == 2
        title(sprintf('Light P95 %.6f deg | Limit 0.5 deg',P95(2,1)));
    end
    ylabel(units{panel});
    xlim([minutes(1) minutes(end)]);
    ylim([0 top]);
    grid on
    ax.Layer = 'top';
end
xlabel(layout,'Time [min]');
title(layout,'Sun-pointing with disturbances   |   Grey bands indicate eclipse');
