function results = SAD53_Mag_Verify(destination)
% Execute M10.2 in a fresh MATLAB session from a neutral directory.
arguments
    destination (1,:) char
end
assert(isfolder(destination) && ~isfile(fullfile(destination,'verification.log')), ...
    'Use a fresh diagnostics directory.');
destination = char(java.io.File(destination).getCanonicalPath());
folder = fileparts(mfilename('fullpath'));
base = fileparts(folder);
lib = 'SAD53_Magnetometer';
bench = 'SAD53_Magnetometer_Testbench';
assert(~bdIsLoaded(lib) && ~bdIsLoaded(bench));
initialPath = path;
cleanup = onCleanup(@() finish(initialPath,bench,lib)); %#ok<NASGU>
addpath(folder);
Simulink.fileGenControl('set','CacheFolder',fullfile(destination,'cache'), ...
    'CodeGenFolder',fullfile(destination,'codegen'),'createDir',true);
diary(fullfile(destination,'verification.log'));
fprintf('MATLAB %s | Simulink %s | %s\n',version,ver('Simulink').Version,computer);
fprintf('Configuration root: %s\nDiagnostics: %s\n',base,destination);
initialRng = rng;
S = SAD53_Mag_Init();
rngAfterInit = rng;
Ts = S.Mag.Ts;
quiet = S;
quiet.Mag.A_mis = eye(3);
quiet.Mag.O_nonorth = eye(3);
quiet.Mag.M_scale = eye(3);
quiet.Mag.b0 = zeros(3,1);
quiet.Mag.noise_gain = 0;
quiet.Mag.quantize = false;
tol_nT = 1e-7;
noiseCase = quiet;
noiseCase.Mag.noise_gain = S.Mag.noise_gain;
noiseTime = (0:12499)'*Ts;
noiseRun = [];
ids = compose("T%02d",(1:10)');
tests = {@integrity,@ideal,@frames,@axisErrors,@scaleBias,@whiteNoise, ...
    @sampling,@codesAndClipping,@fullMeasurement,@repeatability};
results = table(ids,repmat("NOT RUN",10,1),strings(10,1), ...
    'VariableNames',{'ID','Status','Details'});
for caseIndex = 1:numel(tests)
    try
        if caseIndex>1 && results.Status(1) ~= "PASS"
            results.Status(caseIndex) = "BLOCKED";
            results.Details(caseIndex) = "T01 did not pass.";
        else
            results.Details(caseIndex) = string(tests{caseIndex}());
            results.Status(caseIndex) = "PASS";
        end
    catch exception
        results.Status(caseIndex) = "FAIL";
        results.Details(caseIndex) = string(exception.message);
        fprintf('%s\n',getReport(exception,'extended','hyperlinks','off'));
    end
    fprintf('%s %s | %s\n',results.ID(caseIndex),results.Status(caseIndex),results.Details(caseIndex));
end
writetable(results,fullfile(destination,'results.tsv'),'FileType','text','Delimiter','\t');

    function details = integrity()
        assert(license('test','Simulink') && license('checkout','Simulink')==1);
        assertNoIncomingPath(base);
        for name = {'SAD53_Mag_Init','SAD53_Mag_Fixture','SAD53_Mag_Verify'}
            assertUnique(name{1},folder,'.m');
        end
        assertUnique(bench,folder,'.slx');
        assertUnique(lib,folder,'.slx');
        verifyIncoming(base);
        sourceManifest(base,destination);
        load_system(fullfile(folder,[lib '.slx']));
        load_system(fullfile(folder,[bench '.slx']));
        assert(strcmp(get_param([bench '/Magnetometer'],'ReferenceBlock'),[lib '/Magnetometer']));
        assert(strcmp(get_param([bench '/Magnetometer'],'LinkStatus'),'resolved'));
        for model = {bench,lib}
            for callback = {'PreLoadFcn','PostLoadFcn','InitFcn','StartFcn','StopFcn','CloseFcn'}
                assert(isempty(get_param(model{1},callback{1})), ...
                    'Unexpected callback %s on %s.',callback{1},model{1});
            end
        end
        set_param(bench,'SimulationCommand','update');
        feval(bench,[],[],[],'compile');
        term = onCleanup(@() feval(bench,[],[],[],'term')); %#ok<NASGU>
        instance = [bench '/Magnetometer'];
        p = get_param(instance,'PortHandles');
        handles = [p.Inport p.Outport];
        dims = {[2 3 1],[2 3 3],[2 3 1],[2 3 1],[1 1],[1 1]};
        types = {'double','double','double','double','boolean','boolean'};
        rates = [Ts/2 Ts/2 Ts Ts Ts Ts];
        for k = 1:numel(handles)
            h = handles(k);
            d = get_param(h,'CompiledPortDimensions');
            assert(isequal(d(:)',dims{k}) || (k>=5 && isequal(d(:)',[2 1 1])), ...
                'Port %d has dimensions %s.',k,mat2str(d));
            assert(strcmp(get_param(h,'CompiledPortDataType'),types{k}));
            timing = get_param(h,'CompiledSampleTime');
            assert(isequal(timing,[rates(k) 0]),'Port %d has timing %s.',k,mat2str(timing));
        end
        for k = [1 3 4]
            assert(strcmp(get_param(handles(k),'CompiledPortUnit'),'T'));
        end
        details = '4 incoming SHA-256 conformi, link risolto, I/O compilati, 0,05 s in / 0,1 s out, offset 0.';
    end

    function details = ideal()
        B = [0 0 0;10000 20000 30000;-5000 12000 -27000];
        r = simulate(quiet,(0:2)'*Ts,B/1e9,eye(3));
        error = near([r.ideal_T r.measured_T]*1e9,[B B],tol_nT);
        near([r.ideal_nT r.analog_nT],[B B],tol_nT);
        assert(all(r.rangeTruth) && all(r.available));
        details = sprintf('Errore massimo %.6g nT, quantizzatore e errori disattivati.',error);
    end

    function details = frames()
        B = repmat([10000 20000 30000],2,1)/1e9;
        A_BN = [0 1 0;-1 0 0;0 0 1];
        r = simulate(quiet,[0;Ts],B,A_BN);
        near(r.measured_T*1e9,repmat([20000 -10000 30000],2,1),tol_nT);
        p = quiet;
        p.Mag.A_MB = [1 0 0;0 0 1;0 -1 0];
        r = simulate(p,[0;Ts],B,A_BN);
        expected = repmat([20000 30000 10000],2,1);
        near(r.measured_T*1e9,expected,tol_nT);
        near(r.ideal_T*1e9,expected,tol_nT);
        details = 'DCM non commutanti. [20000 −10000 30000] e [20000 30000 10000] nT.';
    end

    function details = axisErrors()
        B = 10000*eye(3);
        B_T = B/1e9;
        time = (0:2)'*Ts;
        m = S.Mag;
        dcmResidual = norm(m.A_mis*m.A_mis'-eye(3),'fro');
        determinantError = abs(det(m.A_mis)-1);
        assert(dcmResidual <= 1e-12 && determinantError <= 1e-12);
        p = quiet;
        p.Mag.A_mis = m.A_mis;
        r = simulate(p,time,B_T,eye(3));
        x = m.mis_angles_rad(1); y = m.mis_angles_rad(2); z = m.mis_angles_rad(3);
        b = [cos(z)*B(:,1)+sin(z)*B(:,2),-sin(z)*B(:,1)+cos(z)*B(:,2),B(:,3)];
        b = [cos(y)*b(:,1)-sin(y)*b(:,3),b(:,2),sin(y)*b(:,1)+cos(y)*b(:,3)];
        fixed = [b(:,1),cos(x)*b(:,2)+sin(x)*b(:,3),-sin(x)*b(:,2)+cos(x)*b(:,3)];
        near(r.measured_T*1e9,fixed,tol_nT);
        p = quiet;
        a = deg2rad(0.7);
        p.Mag.O_nonorth = [cos(a/2) -sin(a/2) 0;-sin(a/2) cos(a/2) 0;0 0 1];
        r = simulate(p,time,B_T,eye(3));
        measuredGeometry = r.measured_T'*1e5;
        near(axisAngles(measuredGeometry),[a 0 0],1e-10);
        near(axisAngles(m.O_nonorth),m.nonorth_angles_rad',1e-10);
        near(vecnorm(m.O_nonorth,2,2),ones(3,1),1e-12);
        n = 4000;
        aDraws = zeros(n,3);
        maxAngleError = 0;
        for j = 1:n
            mc = SAD53_Mag_Init(FixedSeeds=[211 10000+j 213 214]);
            aDraws(j,:) = axisAngles(mc.Mag.O_nonorth);
            maxAngleError = max(maxAngleError, ...
                near(aDraws(j,:),mc.Mag.nonorth_angles_rad',1e-10));
        end
        stat = statistics(aDraws,deg2rad(1/3),0.06);
        save(fullfile(destination,'axis-errors.mat'),'aDraws','stat','maxAngleError', ...
            'dcmResidual','determinantError');
        details = sprintf(['Residual DCM %.3g, determinante %.3g; max errore angoli %.3g rad; ' ...
            '3σ [%.4f %.4f %.4f] gradi, media max %.3f SE, |r|max %.4f.'], ...
            dcmResidual,determinantError,maxAngleError,rad2deg(3*stat.sigma),stat.meanSE,stat.cross);
    end

    function details = scaleBias()
        B = [1000 -2000 3000;-4000 3000 -1000;1000 -2000 3000];
        time = (0:2)'*Ts;
        p = quiet;
        s = [0.002 -0.003 0.001];
        p.Mag.M_scale = diag(1+s);
        r = simulate(p,time,B/1e9,eye(3));
        errorScale = near(r.measured_T*1e9,B.*(1+s),tol_nT);
        p = quiet;
        bias = [-40 130 -170];
        p.Mag.b0 = bias';
        r = simulate(p,time,B/1e9,eye(3));
        errorBias = near(r.measured_T*1e9,B+bias,tol_nT);
        details = sprintf('Scarti massimi scala %.3g nT e bias %.3g nT.',errorScale,errorBias);
    end

    function details = whiteNoise()
        noiseRun = simulate(noiseCase,noiseTime,zeros(numel(noiseTime),3),eye(3));
        n = noiseRun.noise_nT;
        expectedSigma = 16/sqrt(2*0.1);
        stat = statistics(n,expectedSigma,0.05);
        lag = corrcoef([n(1:end-1,:) n(2:end,:)]);
        lagOne = diag(lag(1:3,4:6));
        assert(all(abs(lagOne)<=0.05));
        near(noiseRun.measured_T*1e9,n,tol_nT);
        save(fullfile(destination,'white-noise.mat'),'n','noiseTime','stat','lagOne');
        details = sprintf(['N=%d, σ [%.5f %.5f %.5f] nT, media max %.3f SE, ' ...
            '|r|max %.4f, |r₁|max %.4f.'], ...
            size(n,1),stat.sigma,stat.meanSE,stat.cross,max(abs(lagOne)));
    end

    function details = sampling()
        time = (0:10)'*(Ts/2);
        B = (1:11)'.*[1200 -2300 2800];
        A = repmat(eye(3),1,1,11);
        z = [0 1 0;-1 0 0;0 0 1];
        A(:,:,1:2:end) = repmat(z,1,1,6);
        r = simulate(quiet,time,B/1e9,A);
        expected = [B(1:2:end,2),-B(1:2:end,1),B(1:2:end,3)];
        near(r.measured_T*1e9,expected,tol_nT);
        near(r.halfTime,time,64*eps(time(end)));
        assert(isequal(r.half_T(1:2:end,:),r.measured_T) && ...
            isequal(r.half_T(2:2:end,:),r.measured_T(1:end-1,:)));
        details = '6 tick a offset zero; 5 mezzi tick mantenuti bit per bit con B_N e DCM variabili.';
    end

    function details = codesAndClipping()
        b = [3.99 4 4.01;-3.99 -4 -4.01;12 -12 16;
            59999 60000 60001;-59999 -60000 -60001;70000 -70000 0;
            0 60001 0;0 0 -60001;60000 0 0;0 0 60000];
        time = (0:size(b,1)-1)'*Ts;
        p = quiet; p.Mag.quantize = true;
        r = simulate(p,time,b/1e9,eye(3));
        ties = sub2ind(size(b),[1 2 3 3],[2 2 1 2]);
        assert(isequal(r.analog_nT(ties),b(ties)),'Exact analog half-level is required.');
        expected = [0 8 8;0 -8 -8;16 -16 16;
            60000 60000 60000;-60000 -60000 -60000;60000 -60000 0;
            0 60000 0;0 0 -60000;60000 0 0;0 0 60000];
        near(r.measured_T*1e9,expected,tol_nT);
        assert(isequal(r.rangeTruth,all(abs(b)<=60000,2)) && all(r.available));
        details = '30 valori, mezzi livelli con entrambi i segni, clipping e flag analogico per tutti gli assi.';
    end

    function details = fullMeasurement()
        orbit = SAD53_Mag_Fixture(base);
        t = (0:floor(2*orbit.period_s/Ts))'*Ts;
        B = interp1(orbit.t_s,orbit.B_N_T,t,'linear');
        angle = deg2rad(28)*sin(2*pi*t/orbit.period_s);
        A = repmat(eye(3),1,1,numel(t));
        A(1,1,:) = cos(angle); A(2,2,:) = cos(angle);
        A(1,2,:) = sin(angle); A(2,1,:) = -sin(angle);
        r = simulate(S,t,B,A);
        m = S.Mag;
        % Independent ordered reference, with innovations captured from the bench.
        B_body = [cos(angle).*B(:,1)+sin(angle).*B(:,2), ...
            -sin(angle).*B(:,1)+cos(angle).*B(:,2),B(:,3)]*1e9;
        ideal_nT = B_body*m.A_MB';
        projected = ((ideal_nT*m.A_mis')*m.O_nonorth')*m.M_scale';
        analog = projected+m.b0'+r.noise_nT;
        quantized = 8*round(analog/8);
        expected = max(-60000,min(60000,quantized));
        idealError = near(r.ideal_T*1e9,ideal_nT,tol_nT);
        analogError = near(r.analog_nT,analog,tol_nT);
        measurementError = near(r.measured_T*1e9,expected,tol_nT);
        assert(isequal(r.rangeTruth,all(abs(analog)<=60000,2)) && all(r.available));
        save(fullfile(destination,'mission-fixture.mat'),'orbit','t','B','A','S');
        save(fullfile(destination,'mission-measurement.mat'),'r','expected','analog', ...
            'idealError','analogError','measurementError');
        renderMeasurement(destination,t,r);
        compareHistorical(base,destination,orbit);
        delta = (r.measured_T-r.ideal_T)*1e9;
        rmsError = sqrt(mean(delta.^2,1));
        details = sprintf(['%d tick, t_final %.1f s. Scarti ideale/analogico/misura %.3g / %.3g / %.3g nT. ' ...
            'RMS errore fisico [%.2f %.2f %.2f] nT; %d campioni fuori range.'], ...
            numel(t),t(end),idealError,analogError,measurementError,rmsError,nnz(~r.rangeTruth));
    end

    function details = repeatability()
        assert(isequal(initialRng,rngAfterInit),'Initialization changed global RNG.');
        prior = rng;
        S2 = SAD53_Mag_Init();
        assert(isequal(S,S2) && isequal(prior,rng));
        again = simulate(noiseCase,noiseTime,zeros(numel(noiseTime),3),eye(3));
        assert(~isempty(noiseRun),'T06 did not capture a baseline run.');
        assert(isequal(again,noiseRun),'Repeated run differs from T06.');
        alternative = noiseCase;
        alternative.Mag.seed_n = 221:223;
        changed = simulate(alternative,noiseTime,zeros(numel(noiseTime),3),eye(3));
        assert(all(any(changed.noise_nT~=again.noise_nT,1)) && isequal(prior,rng));
        details = 'Init e 12.500 campioni identici per stessa configurazione; altri seed cambiano ogni asse; RNG invariato.';
    end

    function r = simulate(parameters,t,b,a)
        if size(a,3) == 1
            a = repmat(a,1,1,numel(t));
        end
        signal = Simulink.SimulationInput(bench);
        signal = signal.setVariable('Sensors',parameters,'Workspace',bench);
        signal = signal.setVariable('MagFieldFixture',fixture(t,reshape(b',3,1,[]),[3 1]),'Workspace',bench);
        signal = signal.setVariable('MagDcmFixture',fixture(t,a,[3 3]),'Workspace',bench);
        signal = signal.setModelParameter('StopTime',sprintf('%.17g',t(end)));
        before = rng;
        out = sim(signal);
        assert(isequal(before,rng),'Simulation changed global RNG.');
        meas = out.yout{1}.Values;
        r.t = meas.Time;
        ticks = (0:round(t(end)/Ts))'*Ts;
        near(r.t,ticks,64*eps(t(end)));
        r.measured_T = values(meas,3);
        names = {'ideal_T','rangeTruth','available'};
        widths = [3 1 1];
        for q = 1:3
            series = out.yout{q+1}.Values;
            near(series.Time,ticks,64*eps(t(end)));
            r.(names{q}) = values(series,widths(q));
        end
        for label = {'ideal_nT','noise_nT','analog_nT'}
            series = out.logsout.getElement(label{1}).Values;
            near(series.Time,ticks,64*eps(t(end)));
            r.(label{1}) = values(series,3);
        end
        r.halfTime = out.halfTick.Time;
        r.half_T = values(out.halfTick,3);
    end
end

function data = fixture(t,v,dimensions)
data = struct('time',t,'signals',struct('values',v,'dimensions',dimensions));
end

function x = values(series,width)
if series.IsTimeFirst
    x = reshape(series.Data,[],width);
else
    x = reshape(series.Data,width,[])';
end
end

function error = near(actual,expected,tolerance)
assert(isequal(size(actual),size(expected)),'Unexpected shape: [%s] vs [%s].', ...
    num2str(size(actual)),num2str(size(expected)));
error = max(abs(actual-expected),[],'all','includenan');
assert(isfinite(error) && error<=tolerance,'Error %.16g exceeds %.16g.',error,tolerance);
end

function angle = axisAngles(axes)
d = axes*axes'./(vecnorm(axes,2,2)*vecnorm(axes,2,2)');
angle = acos([d(1,2) d(1,3) d(2,3)])-pi/2;
end

function stat = statistics(x,sigma,crossLimit)
n = size(x,1);
stat = struct('mean',mean(x,1),'sigma',std(x,0,1), ...
    'meanSE',max(abs(mean(x,1)))*sqrt(n)/sigma, ...
    'sigmaRelativeError',max(abs(std(x,0,1)/sigma-1)), ...
    'cross',max(abs(corrcoef(x)-eye(3)),[],'all'));
assert(stat.meanSE<=4 && stat.sigmaRelativeError<=0.05 && stat.cross<=crossLimit);
end

function assertNoIncomingPath(base)
entries = split(string(path),pathsep);
excluded = [string(fullfile(base,'incoming')),string(fullfile(base,'references')), ...
    string(fullfile(base,'archive'))];
for entry = excluded
    assert(~any(entries==entry | startsWith(entries,entry+filesep)));
    assert(~strcmp(pwd,entry) && ~startsWith(string(pwd),entry+filesep));
end
end

function assertUnique(name,folder,extension)
assert(isequal(which(name,'-all'),{fullfile(folder,[name extension])}), ...
    'Wrong or nonunique source: %s.',name);
end

function verifyIncoming(base)
rows = splitlines(string(fileread(fullfile(base,'incoming','provenance.tsv'))));
found = 0;
for row = rows'
    cols = split(row,char(9));
    if numel(cols)==7 && startsWith(cols(6),"incoming/magnetometer/")
        assert(strcmpi(sha256(fullfile(base,cols(6))),cols(5)),'SHA-256 mismatch: %s',cols(6));
        fprintf('%s  %s\n',cols(5),cols(6));
        found = found+1;
    end
end
assert(found==4);
end

function sourceManifest(base,destination)
sources = {
    'MAGNETOMETER/M10_2_Acceptance.md'
    'MAGNETOMETER/SAD53_Mag_Init.m'
    'MAGNETOMETER/SAD53_Mag_Build.m'
    'MAGNETOMETER/SAD53_Mag_Fixture.m'
    'MAGNETOMETER/SAD53_Mag_Verify.m'
    'MAGNETOMETER/SAD53_Magnetometer.slx'
    'MAGNETOMETER/SAD53_Magnetometer_Testbench.slx'
    'incoming/provenance.tsv'
    'incoming/magnetometer/B_N_test_ts.mat'
    'incoming/magnetometer/SAD53_Mag_Init.m'
    'incoming/magnetometer/SAD53_Mag_Testbench.slx'
    'incoming/magnetometer/Datasheet_Pegasus-30K_Magnetometro.pdf'
    'functions/circularStateECI.m'
    'functions/nodalRateJ2.m'
    'functions/twoBodyJ2.m'
    'functions/m_mag_functions/MagneticField_perturbation.m'
    'functions/m_mag_functions/SAD53_GMST.m'
    'functions/m_mag_functions/SAD53_readIGRF14.m'
    'igrf14coeffs.txt'
    };
fid = fopen(fullfile(destination,'sources.sha256'),'w');
assert(fid>=0);
closeFile = onCleanup(@() fclose(fid)); %#ok<NASGU>
for k = 1:numel(sources)
    fprintf(fid,'%s  %s\n',sha256(fullfile(base,sources{k})),sources{k});
end
end

function hash = sha256(file)
fid = fopen(file,'rb');
assert(fid>=0,'Cannot hash %s.',file);
closeFile = onCleanup(@() fclose(fid)); %#ok<NASGU>
digest = java.security.MessageDigest.getInstance('SHA-256');
digest.update(typecast(fread(fid,Inf,'*uint8'),'int8'));
hash = lower(reshape(dec2hex(typecast(digest.digest(),'uint8'),2)',1,[]));
end

function compareHistorical(base,destination,orbit)
data = load(fullfile(base,'incoming','magnetometer','B_N_test_ts.mat'),'B_N_test_ts','tf_mag');
ts = data.B_N_test_ts;
t = ts.Time;
b = ts.Data;
assert(isa(ts,'timeseries') && isequal(size(b),[2401 3]) && numel(t)==2401 && all(isfinite(b),'all'));
assert(t(1)==0 && all(diff(t)>0));
gridError = max(abs(t-orbit.t_s));
tfError = abs(data.tf_mag-t(end));
periodError = abs(2*orbit.period_s-t(end));
assert(gridError<=1e-8 && tfError<=1e-8 && periodError<=1e-8);
if isequal(t,orbit.t_s)
    candidate = orbit;
else
    candidate = SAD53_Mag_Fixture(base,t);
end
delta_nT = b-candidate.B_N_T*1e9;
rmsVector_nT = sqrt(mean(sum(delta_nT.^2,2)));
maxComponent_nT = max(abs(delta_nT),[],1);
rmsComponent_nT = sqrt(mean(delta_nT.^2,1));
metadata = struct('name',ts.Name,'dataUnits',ts.DataInfo.Units, ...
    'timeUnits',ts.TimeInfo.Units,'startDate',ts.TimeInfo.StartDate);
fprintf(['CFG-02: N=%d, start=%.16g s, duration=%.16g s, tf_mag=%.16g s, ' ...
    'dt=[%.16g, %.16g] s, NORM=[%.6f, %.6f] nT (assumption), ' ...
    'max dt grid=%.3g s; dataUnits="%s", timeUnits="%s", startDate="%s".\n'], ...
    numel(t),t(1),t(end),data.tf_mag,min(diff(t)),max(diff(t)), ...
    min(vecnorm(b,2,2)),max(vecnorm(b,2,2)),gridError, ...
    metadata.dataUnits,metadata.timeUnits,metadata.startDate);
fprintf(['CFG-02: epoch=%s, decimalYear=%.12f, GMST=%.12f rad, i=%.12f deg, ' ...
    'r0=[%.8f %.8f %.8f] km, 2T=%.16g s.\n'], ...
    char(candidate.epoch_UTC),candidate.decimalYear,candidate.GMST_rad, ...
    candidate.inclination_deg,candidate.r0_N_km,2*orbit.period_s);
fprintf(['CFG-02: delta max/component [%.6g %.6g %.6g] nT; ' ...
    'RMS/component [%.6g %.6g %.6g] nT; vector RMSE %.6g nT; identical within 1e-6 nT: %d.\n'], ...
    maxComponent_nT,rmsComponent_nT,rmsVector_nT,all(maxComponent_nT<=1e-6));
save(fullfile(destination,'fixture-comparison.mat'),'t','b','candidate','delta_nT', ...
    'metadata','maxComponent_nT','rmsComponent_nT','rmsVector_nT','gridError','periodError','tfError');
end

function renderMeasurement(destination,t,r)
delta = (r.measured_T-r.ideal_T)*1e9;
f = figure('Visible','off','Color','white','Position',[0 0 1200 860]);
closeFigure = onCleanup(@() close(f)); %#ok<NASGU>
theme(f,'light');
tiles = tiledlayout(f,4,1,'TileSpacing','compact','Padding','compact');
names = {'x_M','y_M','z_M'};
for k = 1:3
    ax = nexttile(tiles);
    plot(ax,t/60,r.measured_T(:,k)*1e6,'Color',[0.07 0.37 0.58],'LineWidth',1.2);
    hold(ax,'on');
    plot(ax,t/60,r.ideal_T(:,k)*1e6,'--','Color',[0.76 0.24 0.12],'LineWidth',1);
    grid(ax,'on'); ylabel(ax,[names{k} ' [\muT]']);
    xlim(ax,[0 t(end)/60]);
    if k==1
        legend(ax,{'Misura reale','Misura ideale'},'Location','best');
    end
end
ax = nexttile(tiles);
colororder(ax,[0.07 0.37 0.58; 0.76 0.24 0.12; 0.10 0.50 0.30]);
plot(ax,t/60,delta); grid(ax,'on');
xlim(ax,[0 t(end)/60]);
xlabel(ax,'Tempo dall''epoca [min]'); ylabel(ax,'Reale − ideale [nT]');
legend(ax,names,'Location','northoutside','NumColumns',3);
title(tiles,'SAD-53 M10.2 · Risposta alla fixture J_2 / IGRF14');
exportgraphics(f,fullfile(destination,'mission-measurement.png'),'Resolution',150);
end

function finish(initialPath,bench,lib)
diary off;
for model = {bench,lib}
    if bdIsLoaded(model{1})
        close_system(model{1},0);
    end
end
path(initialPath);
end
