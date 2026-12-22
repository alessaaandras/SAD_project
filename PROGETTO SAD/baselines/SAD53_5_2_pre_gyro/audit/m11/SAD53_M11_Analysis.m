function [pass,summary,data] = SAD53_M11_Analysis(sun,raw,output)
% T07/T12/T13. The only random streams used here are explicitly local.
n = 4000;
pass = false(1,3);
summary = strings(1,3);
master = RandStream('mt19937ar','Seed',6101);
seeds = reshape(randperm(master,1000000,5*n),5,n);
sigma = sun.misalignment.sigma_rad;
samples = zeros(3,5,n);
for k = 1:n
    options = struct('enable',true,'seed',seeds(:,k)');
    fitted = SAD53_Sun_Misalignment(sun,options);
    samples(:,:,k) = fitted.misalignment.epsilon_rad;
end
components = reshape(samples,15,n)';
z = components/sigma;
C = corrcoef(z);
meanSE = max(abs(mean(z)))*sqrt(n);
stdDeviation = max(abs(std(z)-1));
maxCorr = max(abs(C-eye(15)),[],'all');
pass(1) = meanSE<=4 && stdDeviation<=.05 && maxCorr<=.08;
percentiles = [1 5 50 95 99];
empirical = prctile(z,percentiles,1);
theory = sqrt(2)*erfinv(2*percentiles/100-1);
summary(1) = sprintf('n=%d, max |media|/SE %.4f, max scarto sigma %.4f%%, max |rho| %.5f, oltre 3 sigma %d/60000', ...
    n,meanSE,100*stdDeviation,maxCorr,nnz(abs(z)>3));
writetable(array2table([(1:15)' mean(components)' std(components)' empirical'], ...
    'VariableNames',{'componente','media_rad','sigma_rad','P01_sigma','P05_sigma','P50_sigma','P95_sigma','P99_sigma'}), ...
    fullfile(output,'mounting.csv'));

levels = [0 .05 .1 .2 .5];
directions = [0 0; 31 -21; -54 42; 63.8 48];
q = [tand(directions),ones(size(directions,1),1)]';
q = q./vecnorm(q);
noiseStream = RandStream('mt19937ar','Seed',6102);
noise = sun.noise_sigma_deg*randn(noiseStream,2,n,5);
errors = zeros(n,4,5,5,2);
eligible = true(n,4,5);
fixedNoise = realNoise(raw);
timeErrors = nan(size(fixedNoise,2),4,5,5,2);
for j = 1:numel(levels)
    scale = deg2rad(levels(j)/3)/sigma;
    for i = 1:5
        for k = 1:n
            A = rotation(samples(:,i,k)*scale);
            angles = projection(A*q);
            eligible(k,:,i) = eligible(k,:,i) & all(abs(angles)<=64,1) & A(3,:)*q>0;
            errors(k,:,i,j,1) = separation(q,A*q);
            errors(k,:,i,j,2) = separation(q,ray(angles+noise(:,k,i)));
        end
        A = rotation(sun.misalignment.epsilon_rad(:,i)*scale);
        angles = projection(A*q);
        for d = 1:4
            if all(abs(angles(:,d))<=64) && A(3,:)*q(:,d)>0
                timeErrors(:,d,i,j,1) = separation(q(:,d),A*q(:,d));
                timeErrors(:,d,i,j,2) = separation(q(:,d),ray(angles(:,d)+fixedNoise(:,:,i)));
            end
        end
    end
end
sensitivity = zeros(4*5*5,16);
temporal = zeros(4*5*5,13);
deltas = [];
row = 0;
for j = 1:5
    for i = 1:5
        for d = 1:4
            row = row+1;
            mount = metrics(errors(:,d,i,j,1));
            keep = eligible(:,d,i);
            mcMountCommon = metrics(errors(keep,d,i,j,1));
            combined = metrics(errors(keep,d,i,j,2));
            expected = 2.448*levels(j)/3;
            if j>1
                deltas(end+1) = abs(mount(3)/expected-1); %#ok<AGROW>
            end
            sensitivity(row,:) = [levels(j),i,d,nnz(keep),mount,mcMountCommon,combined];
            temp = timeErrors(:,d,i,j,1);
            temporal(row,:) = [levels(j),i,d,nnz(isfinite(temp)), ...
                metrics(temp(isfinite(temp))),metrics(timeErrors(isfinite(temp),d,i,j,2)),expected];
        end
    end
end
zero = errors(:,:,:,1,1);
pass(2) = max(deltas)<=.10 && max(zero,[],'all')<=1e-12 && all(sensitivity(:,4)>0);
summary(2) = sprintf('max scarto P95 %.4f%%; zero %.3g deg; N comune %d-%d; P95 0.2 deg solo %.5f-%.5f / combinato %.5f-%.5f deg', ...
    100*max(deltas),max(zero,[],'all'),min(sensitivity(:,4)),max(sensitivity(:,4)), ...
    min(sensitivity(61:80,7)),max(sensitivity(61:80,7)),min(sensitivity(61:80,15)),max(sensitivity(61:80,15)));
csv = {'livello_3sigma_deg','sensore','direzione','campioni','media','RMS','P95','max'};
writetable(array2table(sensitivity,'VariableNames',[csv,{'media_comune','RMS_comune','P95_comune','max_comune','media_comb','RMS_comb','P95_comb','max_comb'}]),fullfile(output,'sensitivity.csv'));
writetable(array2table(temporal,'VariableNames',[csv,{'media_comb','RMS_comb','P95_comb','max_comb','P95_teorico'}]),fullfile(output,'temporal.csv'));

g = (0:99999)+.5;
zGrid = 1-2*g/numel(g);
az = pi*(3-sqrt(5))*g;
sphere = [sqrt(1-zGrid.^2).*cos(az);sqrt(1-zGrid.^2).*sin(az);zGrid];
coverage = zeros(23,27);
uncovered = cell(23,1);
occlusion = panelAndBus(sun,sphere);
obscured = zeros(23,8);
for k = 1:23
    A = sun.A_SB;
    if k==2
        A = sun.A_SB_real;
    elseif k>=3
        e = samples(:,:,min(k-2,20));
        if k==23
            % A 5 deg stress: tilt all lateral boresights towards +z_B.
            e = deg2rad([-5 -5 -5 0 0;0 0 0 0 0;0 0 0 0 0]);
        end
        for i = 1:5
            A(:,:,i) = rotation(e(:,i))*A(:,:,i);
        end
    end
    margins = zeros(5,numel(g));
    for i = 1:5
        S = A(:,:,i)*sphere;
        c = cosd(64); s = sind(64);
        margins(i,:) = asind(min([s*S(3,:)-c*abs(S(1,:));s*S(3,:)-c*abs(S(2,:));S(3,:)],[],1));
    end
    visible = margins>=0 & squeeze(pagemtimes(A(3,:,:),sphere))'>0;
    count = sum(visible,1);
    clearCount = sum(visible & ~occlusion,1);
    obscured(k,:) = [k,sum(visible & occlusion,2)',100*mean(clearCount>0),100*mean(clearCount>=2)];
    if k==1
        nominal = visible;
        nomCount = count;
    end
    uncovered{k} = sphere(:,count==0)';
    coverage(k,:) = [k,100*mean(count>0),100*mean(count>=2),min(max(margins,[],1)), ...
        nnz(count==0),nnz(count~=nomCount),nnz(sum(xor(visible,nominal),1)), ...
        sum(visible & ~nominal,2)',sum(nominal & ~visible,2)', ...
        nnz(count>0 & nomCount==0),nnz(count==0 & nomCount>0), ...
        nnz(count>=2 & nomCount<2),nnz(count<2 & nomCount>=2),histcounts(count,-.5:5.5)];
end
pass(3) = coverage(1,2)==100 && abs(coverage(1,3)-47.76)<=.2 && abs(coverage(1,4)-3.4814)<=.3;
summary(3) = sprintf('nominale %.4f/%.4f%%, margine %.5f deg; attivo %.4f/%.4f%%, %.5f deg; stress %.4f/%.4f%%, %.5f deg, scoperti %d', ...
    coverage(1,2:4),coverage(2,2:4),coverage(23,2:5));
labels = {'scenario','copertura_pct','ridondanza_pct','margine_deg','scoperte','molteplicita_diversa','regioni_diverse'};
labels = [labels, cellstr(compose('entra_SS%d',1:5)),cellstr(compose('esce_SS%d',1:5)), ...
    {'entra_suite','esce_suite','entra_ridondanza','esce_ridondanza'},cellstr(compose('molteplicita_%d',0:5))];
writetable(array2table(coverage,'VariableNames',labels),fullfile(output,'coverage.csv'));
writetable(array2table(obscured,'VariableNames',[{'scenario'},cellstr(compose('occultati_SS%d',1:5)), ...
    {'copertura_pct','ridondanza_pct'}]),fullfile(output,'coverage_occlusion.csv'));
stress = uncovered{23};
writematrix([atan2d(stress(:,2),stress(:,1)), asind(stress(:,3)), stress],fullfile(output,'uncovered_stress.csv'));
data = struct('samples',samples,'seeds',seeds,'corr',C,'percentiles',percentiles,'empirical',empirical, ...
    'theory',theory,'levels',levels,'directions_deg',directions,'sensitivity',sensitivity,'temporal',temporal, ...
    'coverage',coverage,'coverage_occlusion',obscured,'uncovered',{uncovered},'eligible',eligible,'errors',errors,'timeErrors',timeErrors);

fig = figure('Visible','off','Color','white','Position',[0 0 1050 460]);
tiledlayout(1,2,'TileSpacing','compact');
nexttile; histogram(z(:),-4.5:.15:4.5,'Normalization','pdf','FaceColor',[.22 .49 .66]); hold on;
x = -4.5:.01:4.5; plot(x,exp(-x.^2/2)/sqrt(2*pi),'k','LineWidth',1.3);
xlabel('Errore di montaggio / sigma'); ylabel('Densità'); legend('60.000 componenti','N(0,1)');
nexttile; imagesc(C-eye(15),[-.08 .08]); axis image; colorbar;
xlabel('Componente'); ylabel('Componente'); title('Correlazione fuori diagonale');
exportgraphics(fig,fullfile(output,'mounting.png'),'Resolution',160); close(fig);
fig = figure('Visible','off','Color','white','Position',[0 0 1050 460]);
tiledlayout(1,2,'TileSpacing','compact');
for panel = 1:2
    nexttile; hold on;
    col = [7 15];
    for i = 1:5
        idx = sensitivity(:,2)==i & sensitivity(:,3)==1;
        plot(levels,sensitivity(idx,col(panel)),'-o','DisplayName',sprintf('SS%d',i));
    end
    if panel==1
        plot(levels,2.448*levels/3,'k--','DisplayName','Rayleigh');
        title('Solo montaggio');
    else
        title('Montaggio ed elettronica');
    end
    xlabel('Ampiezza a 3sigma [°]'); ylabel('P95 errore del versore [°]'); grid on; legend('Location','northwest');
end
exportgraphics(fig,fullfile(output,'sensitivity.png'),'Resolution',160); close(fig);
fig = figure('Visible','off','Color','white','Position',[0 0 1050 460]);
tiledlayout(1,2,'TileSpacing','compact');
nexttile; plot(coverage(:,1),coverage(:,2:3),'.-'); xlabel('Scenario'); ylabel('Frazione [%]');
legend('Copertura','Ridondanza','Location','best'); grid on;
nexttile; plot(coverage(:,1),coverage(:,4),'.-'); yline(0,'--');
xlabel('Scenario'); ylabel('Margine peggiore [°]'); grid on;
exportgraphics(fig,fullfile(output,'coverage.png'),'Resolution',160); close(fig);
end

function blocked = panelAndBus(sun,sphere)
% M4 point apertures, convex bus and three opaque zero-thickness rectangles.
panelHeight = -.20;
apothem = .854*cosd(30);
blocked = sun.axes_B'*sphere<0;
for az = [0 120 240]
    radial = [cosd(az);sind(az);0];
    tangent = [-sind(az);cosd(az);0];
    for i = 1:5
        position = sun.pos_B(:,i);
        tau = (panelHeight-position(3))./sphere(3,:);
        hit = position + tau.*sphere;
        radius = radial'*hit;
        across = tangent'*hit;
        blocked(i,:) = blocked(i,:) | (tau>0 & radius>=apothem & ...
            radius<=apothem+1.35 & abs(across)<=.5);
    end
end
end

function A = rotation(epsilon)
% Independent reference, also used to decouple sensitivity from the DUT.
x = epsilon(1); y = epsilon(2); z = epsilon(3);
A = expm([0 z -y;-z 0 x;y -x 0]);
end

function angles = projection(s)
angles = atan2d(s(1:2,:),s(3,:));
end

function q = ray(angles)
q = [tand(angles);ones(1,size(angles,2))];
q = q./vecnorm(q);
end

function distance = separation(a,b)
if size(a,2)==1
    a = repmat(a,1,size(b,2));
end
distance = atan2d(vecnorm(cross(a,b,1)),sum(a.*b,1));
end

function stat = metrics(err)
if isempty(err)
    stat = nan(1,4);
else
    stat = [mean(err),sqrt(mean(err.^2)),prctile(err,95),max(err)];
end
end

function noise = realNoise(fixture)
noise = zeros(2,numel(fixture.series{1,4}.t),5);
for i=1:5
    for j=1:2
        noise(j,:,i) = fixture.series{i,j+3}.v(:)';
    end
end
end
