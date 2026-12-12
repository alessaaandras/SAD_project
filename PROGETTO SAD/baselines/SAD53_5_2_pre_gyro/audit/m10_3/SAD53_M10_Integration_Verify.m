function results = SAD53_M10_Integration_Verify(app,destination,m9)
% Verify the integrated magnetometer using the hash-pinned M9 comparators.
arguments
    app (1,:) char
    destination (1,:) char
    m9 (1,:) char
end
assert(isfolder(destination) && ~isfile(fullfile(destination,'verification.log')));
mdl = 'ProjectSimulink_V1';
bench = 'SAD53_Magnetometer_Testbench';
assert(~bdIsLoaded(mdl) && ~bdIsLoaded(bench));
initialPath = path;
previousFigureVisibility = get(groot,'DefaultFigureVisible');
cleanup = onCleanup(@() finish(initialPath,previousFigureVisibility,mdl,bench)); %#ok<NASGU>
set(groot,'DefaultFigureVisible','off');
diary(fullfile(destination,'verification.log'));
fprintf('MATLAB %s | Simulink %s | %s\n',version,ver('Simulink').Version,computer);
results = table(compose("I%02d",(1:7)'),repmat("NOT RUN",7,1),strings(7,1), ...
    'VariableNames',{'ID','Status','Details'});
writeResults();
initialRng = rng;
S = [];
tf = [];
dt = [];
B = [];
P = [];
omega = [];
out = [];
M = [];
baseline = [];
baselineGyro = [];
timingTolerance = [];
tests = {@prepare,@checkContract,@checkInput,@checkReference,@checkReplay,@checkRegression,@checkRepeat};
for testIndex = 1:numel(tests)
    try
        if testIndex>1 && results.Status(1) ~= "PASS"
            results.Status(testIndex) = "BLOCKED";
            results.Details(testIndex) = "I01 did not pass.";
        else
            results.Details(testIndex) = string(tests{testIndex}());
            results.Status(testIndex) = "PASS";
        end
    catch exception
        results.Status(testIndex) = "FAIL";
        results.Details(testIndex) = string(exception.message);
        fprintf('%s\n',getReport(exception,'extended','hyperlinks','off'));
    end
    fprintf('%s %s | %s\n',results.ID(testIndex),results.Status(testIndex),results.Details(testIndex));
    writeResults();
end
if ~isempty(M)
    plotEvidence(destination,M);
end

    function writeResults()
        writetable(results,fullfile(destination,'results.tsv'),'FileType','text','Delimiter','\t');
    end

    function details = prepare()
        assert(license('test','MATLAB') && license('checkout','Simulink')==1);
        assertHash(fullfile(m9,'nonregression.mat'), ...
            '9913fd581b3bbe6d98c52a9e2c79716437d47e6c97531814c6863be9acbbc507');
        assertHash(fullfile(m9,'gyro-comparison.mat'), ...
            'da6095a508da6c5a9df4c8855ae0534949636b3157644c7ff22c0530a8f00bbf');
        baseline = load(fullfile(m9,'nonregression.mat'));
        baselineGyro = load(fullfile(m9,'gyro-comparison.mat'));
        assert(numel(fieldnames(baseline.P))==26 && all(baseline.comparisons));
        assert(numel(fieldnames(baselineGyro.gyro))==7);
        verifyManifest(app,fullfile(app,'audit','m10_2','SAD53_M10_2_sources.sha256'));
        verifyManifest(app,fullfile(app,'audit','SAD53_sources.sha256'));
        Simulink.fileGenControl('set','CacheFolder',fullfile(destination,'cache'), ...
            'CodeGenFolder',fullfile(destination,'codegen'),'createDir',true);
        addpath(app,fullfile(app,'audit','migration_m8_1','tools'));
        assertUnique(app,'SAD53_MAIN_SCRIPT','SAD53_MAIN_SCRIPT.m');
        assertUnique(app,mdl,[mdl '.slx']);
        assert(isempty(evalin('base','who')),'Start MATLAB in a neutral session.');
        % feval in the base workspace preserves the ordinary script entry point.
        % Quote apostrophes in absolute paths before forming the run expression.
        script = strrep(fullfile(app,'SAD53_MAIN_SCRIPT.m'),'''','''''');
        evalin('base',['run(''' script ''')']);
        tf = evalin('base','tf');
        dt = evalin('base','dt');
        S = evalin('base','Sensors');
        B = evalin('base','BN_ts');
        timingTolerance = 64*eps(tf);
        assert(abs(tf-5918.9)<1e-8 && dt==0.1);
        assert(isequal(evalin('base','w0'),[0;0;0]) && ...
            isequal(evalin('base','A0'),[0 0 -1;0 1 0;1 0 0]));
        for signal = {'rN_ts','vN_ts','BN_ts'}
            ts = evalin('base',signal{1});
            assert(ts.Time(1)==0 && ts.Time(end)>=tf && all(diff(ts.Time)>0));
            fprintf('%s: %d nodi, t=[%.12g, %.12g]\n',signal{1},numel(ts.Time),ts.Time(1),ts.Time(end));
        end
        names = {
            'circularStateECI','functions/circularStateECI.m'
            'inertiaMomentsMatrix','functions/inertiaMomentsMatrix.m'
            'nodalRateJ2','functions/nodalRateJ2.m'
            'twoBodyJ2','functions/twoBodyJ2.m'
            'SAD53_GMST','functions/m_mag_functions/SAD53_GMST.m'
            'SAD53_readIGRF14','functions/m_mag_functions/SAD53_readIGRF14.m'
            'MagneticField_perturbation','functions/m_mag_functions/MagneticField_perturbation.m'
            'SAD53_Sensors_Init','SUN_SENSORS/SAD53_Sensors_Init.m'
            'SAD53_Gyro_Init','GYROSCOPE/SAD53_Gyro_Init.m'
            'SAD53_Gyro','GYROSCOPE/SAD53_Gyro.slx'
            'SAD53_Mag_Init','MAGNETOMETER/SAD53_Mag_Init.m'
            'SAD53_Magnetometer','MAGNETOMETER/SAD53_Magnetometer.slx'
            bench,['MAGNETOMETER/' bench '.slx']
            };
        for index = 1:size(names,1)
            assertUnique(app,names{index,1},names{index,2});
        end
        entries = split(string(path),pathsep);
        for folder = {'incoming','references','archive'}
            prefix = string(fullfile(app,folder{1}));
            assert(~any(entries==prefix | startsWith(entries,prefix+filesep)));
        end
        load_system(fullfile(app,[mdl '.slx']));
        for callback = {'PreLoadFcn','PostLoadFcn','InitFcn','StartFcn','StopFcn','CloseFcn'}
            assert(isempty(get_param(mdl,callback{1})));
        end
        assert(strcmp(get_param(mdl,'Solver'),'ode4') && strcmp(get_param(mdl,'FixedStep'),'0.1') && ...
            strcmp(get_param(mdl,'StopTime'),'tf'));
        assert(strcmp(get_param([mdl '/Enviroment/SRP'],'Commented'),'on'));
        assert(strcmp(get_param([mdl '/Magnetometer'],'ReferenceBlock'),'SAD53_Magnetometer/Magnetometer'));
        assert(strcmp(get_param([mdl '/Magnetometer'],'LinkStatus'),'resolved'));
        assert(strcmp(get_param('SAD53_Magnetometer','FileName'), ...
            fullfile(app,'MAGNETOMETER','SAD53_Magnetometer.slx')));
        set_param(mdl,'SimulationCommand','update');
        inputsAndOutputs(mdl,dt);
        print(['-s' mdl],'-dpng','-r120',fullfile(destination,'model-root.png'));
        details = 'Manifest conformi, link canonico, 15 sorgenti univoci, update, compilazione e 11 porte.';
    end

    function details = checkContract()
        % The saved model must branch directly from the normalized DCM output.
        ports = get_param([mdl '/Magnetometer'],'PortHandles');
        dcmLine = get_param(ports.Inport(2),'Line');
        kinematics = get_param([mdl '/Kinematics'],'PortHandles');
        assert(get_param(dcmLine,'SrcPortHandle')==kinematics.Outport(1));
        assert(S.Mag.Ts==dt && S.Mag.quantize && isequal(S.Mag.A_MB,eye(3)));
        attachLogs(mdl);
        out = simulateGlobal(mdl);
        P = extractHistorical(out,mdl);
        M = captureMag(out,P.t,timingTolerance);
        n = numel(P.t);
        assert(n==59190 && abs(P.t(end)-tf)<=timingTolerance);
        assert(isequal(M.A_BN,P.C));
        assert(isequal(P.C,baseline.P.C));
        assert(isequal(P.C(:,:,1),[0 0 -1;0 1 0;1 0 0]));
        assert(all(isfinite(M.B_N),'all'));
        details = '10 Hz, offset 0; ingressi double 3×1 [T] e 3×3 N→B, verità e misura in M, due flag booleani.';
    end

    function details = checkInput()
        assert(isequal(M.B_N,P.B),'Magnetometer and torque field differ.');
        expected = interp1(B.Time,B.Data,P.t,'linear');
        error = difference(M.B_N,expected);
        assert(error<=1e-16);
        details = sprintf('B_N identico alla coppia magnetica su %d tick; scarto da interp1(BN_ts) %.4g T.',numel(P.t),error);
    end

    function details = checkReference()
        G = S.Mag;
        body = reshape(pagemtimes(M.A_BN,reshape(M.B_N',3,1,[])),3,[])'*1e9;
        ideal = body*G.A_MB';
        projected = ((ideal*G.A_mis')*G.O_nonorth')*G.M_scale';
        analog = projected + G.b0' + M.noise_nT;
        quantized = G.resolution_nT*round(analog/G.resolution_nT);
        limit = G.range_nT;
        measured = min(limit,max(-limit,quantized));
        errors = [difference(M.ideal_T*1e9,ideal),difference(M.analog_nT,analog), ...
            difference(M.measured_T*1e9,measured)];
        assert(all(errors<=1e-7));
        analogOver = abs(M.analog_nT)>limit;
        quantizedLogged = G.resolution_nT*round(M.analog_nT/G.resolution_nT);
        clipped = abs(quantizedLogged)>limit;
        rail = abs(quantizedLogged)>=limit;
        assert(isequal(M.rangeTruth,~any(analogOver,2)) && all(M.available));
        angular = angleMetrics(M.ideal_T,M.measured_T);
        vectorError_nT = (M.measured_T-M.ideal_T)*1e9;
        saturation = table(["Analogico fuori range";"Codice al rail";"Clipping post-quantizzazione"], ...
            [nnz(any(analogOver,2));nnz(any(rail,2));nnz(any(clipped,2))], ...
            [nnz(analogOver);nnz(rail);nnz(clipped)],'VariableNames',{'Condition','Ticks','AxisSamples'});
        disp(saturation);
        disp(angular.stats);
        fprintf('Errore componenti RMS %s nT\n',mat2str(sqrt(mean(vectorError_nT.^2,1)),8));
        save(fullfile(destination,'magnetometer.mat'),'M','S','ideal','analog','quantized', ...
            'measured','errors','saturation','angular','vectorError_nT','-v7.3');
        writetable(saturation,fullfile(destination,'saturation.tsv'),'FileType','text','Delimiter','\t');
        writetable(angular.stats,fullfile(destination,'angle.tsv'),'FileType','text','Delimiter','\t');
        details = sprintf(['%d tick; scarti massimo ideale/analogico/misura %.4g / %.4g / %.4g nT; ' ...
            '%d tick fuori range, %d al rail, %d in clipping.'], ...
            numel(P.t),errors,nnz(any(analogOver,2)),nnz(any(rail,2)),nnz(any(clipped,2)));
    end

    function details = checkReplay()
        load_system(fullfile(app,'MAGNETOMETER',[bench '.slx']));
        replay = Simulink.SimulationInput(bench);
        replay = replay.setVariable('Sensors',S,'Workspace',bench);
        replay = replay.setVariable('MagFieldFixture',fixture(P.t,reshape(M.B_N',3,1,[]),[3 1]),'Workspace',bench);
        replay = replay.setVariable('MagDcmFixture',fixture(P.t,M.A_BN,[3 3]),'Workspace',bench);
        replay = replay.setModelParameter('StopTime',sprintf('%.17g',tf));
        b = sim(replay);
        replayMag = captureOutputs(b,P.t,timingTolerance,[1 2 3 4]);
        reference = rmfield(M,{'B_N','A_BN'});
        exact = compareMag(reference,replayMag,timingTolerance);
        save(fullfile(destination,'replay.mat'),'replayMag','exact','-v7.3');
        close_system(bench,0);
        details = sprintf('%d serie magnetometriche del banco identiche in dati, forme e tipi; max Δt %.4g s.',height(exact),max(exact.MaxTime_s));
    end

    function details = checkRegression()
        old = baseline.P;
        keys = fieldnames(P);
        assert(isequal(sort(keys),sort(fieldnames(old))) && numel(keys)==26);
        for index = 1:numel(keys)
            key = keys{index};
            assert(same(P.(key),old.(key)),'M8.1 mismatch: %s.',key);
            fprintf('M8.1 EXACT %s (%s %s)\n',key,class(P.(key)),mat2str(size(P.(key))));
        end
        oldGyro = baselineGyro.gyro;
        names = {'omega_B sampled','n_ARW','b_dot','b','measurement','inRange','available'};
        for index = 1:numel(names)
            label = names{index};
            key = matlab.lang.makeValidName(label);
            ts = out.logsout.getElement(label).Values;
            checkTime(ts.Time,old.t,timingTolerance);
            omega.(key) = rows(ts);
            assert(same(omega.(key),oldGyro.(key)),'M9 gyro mismatch: %s.',key);
            fprintf('M9 EXACT %s\n',key);
        end
        gyroRoots = {'measurement','inRange','available'};
        for index = 1:3
            root = out.yout.getElement(5+index).Values;
            assert(same(rows(root),omega.(gyroRoots{index})));
            checkTime(root.Time,old.t,timingTolerance);
        end
        save(fullfile(destination,'nonregression.mat'),'P','omega','keys','-v7.3');
        details = '26/26 serie M8.1 e 7/7 serie M9 identiche; porte solari e gyro verificate.';
    end

    function details = checkRepeat()
        assert(isequal(rng,initialRng),'Caller, launch or replay changed global RNG.');
        assert(isequaln(S.Sun,baselineGyro.Sensors.Sun) && isequaln(S.Gyro,baselineGyro.Sensors.Gyro));
        seeds = [S.Sun.noise_seed(:); S.Gyro.Seeds(:); S.Mag.seed_fixed(:); S.Mag.seed_n(:)];
        assert(numel(seeds)==26 && numel(unique(seeds))==26);
        assert(isequaln(S,SAD53_Mag_Init(S)) && isequal(rng,initialRng));
        again = simulateGlobal(mdl);
        other = captureMag(again,P.t,timingTolerance);
        assert(isequaln(M,other) && isequal(rng,initialRng));
        details = '26 seed univoci, configurazioni Sun e gyro identiche, replica globale bit per bit, RNG globale invariato.';
    end
end

function inputsAndOutputs(mdl,dt)
feval(mdl,[],[],[],'compile');
cleanup = onCleanup(@() feval(mdl,[],[],[],'term')); %#ok<NASGU>
p = get_param([mdl '/Magnetometer'],'PortHandles');
ports = [p.Inport p.Outport];
dimensions = {[2 3 1],[2 3 3],[2 3 1],[2 3 1],[1 1],[1 1]};
types = {'double','double','double','double','boolean','boolean'};
for k = 1:numel(ports)
    d = get_param(ports(k),'CompiledPortDimensions');
    assert(isequal(d(:)',dimensions{k}) || (k>=5 && isequal(d(:)',[2 1 1])));
    assert(strcmp(get_param(ports(k),'CompiledPortDataType'),types{k}));
    rate = get_param(ports(k),'CompiledSampleTime');
    if k>=3
        assert(isequal(rate,[dt 0]));
    end
    fprintf('Mag port %d %s %s rate %s\n',k,types{k},mat2str(d),mat2str(rate));
end
for k = [1 3 4]
    assert(strcmp(get_param(ports(k),'CompiledPortUnit'),'T'));
end
names = {'sunN','sunVisible','SS_valid','SS_alpha_x','SS_alpha_y', ...
    'omega_S_meas','Gyro_inRange','Gyro_available','B_M_meas','Mag_inRangeTruth','Mag_available'};
assert(numel(find_system(mdl,'SearchDepth',1,'BlockType','Outport'))==numel(names));
for k = 1:numel(names)
    assert(strcmp(get_param([mdl '/' names{k}],'Port'),num2str(k)));
end
end

function attachLogs(mdl)
env = [mdl '/Enviroment'];
mag = [env '/Magnetic_torque'];
r = find_system(env,'SearchDepth',1,'BlockType','FromWorkspace');
b = find_system(mag,'SearchDepth',1,'BlockType','FromWorkspace');
assert(isscalar(r) && isscalar(b));
copySource = [mdl '/IGRF14 field for Magnetometer'];
params = fieldnames(get_param(b{1},'DialogParameters'));
for k = 1:numel(params)
    assert(isequal(get_param(b{1},params{k}),get_param(copySource,params{k})), ...
        'Field block parameter differs: %s.',params{k});
end
rv_log(mdl,[get_param(r{1},'Name') '/1'],'rel_r','-1',env);
rv_log(mdl,[get_param(b{1},'Name') '/1'],'rel_B','-1',mag);
source = {'Enviroment/1','Enviroment/2','Governing Equations/1','Kinematics/1', ...
    ['Enviroment/' get_param([env '/sunN'],'Port')], ...
    ['Enviroment/' get_param([env '/sunVisible'],'Port')]};
for k = 1:numel(source)
    rv_log(mdl,source{k},sprintf('il_%d',k));
end
rv_log(mdl,'Integrator/1','il_raw','-1',[mdl '/Kinematics']);
rv_log(mdl,'B_N column/1','mag_input_field');
end

function out = simulateGlobal(mdl)
out = sim(mdl,'ReturnWorkspaceOutputs','on','SaveOutput','on','SaveFormat','Dataset');
end

function P = extractHistorical(out,mdl)
t = out.il_3.Time(:);
P = struct('t',t,'gg',rv_rows(out.il_1),'mag',rv_rows(out.il_2), ...
    'w',rv_rows(out.il_3),'C',pages(out.il_4),'raw',pages(out.il_raw), ...
    'sun',rv_rows(out.il_5),'light',out.il_6.Data(:), ...
    'r',rv_rows(out.rel_r),'B',rv_rows(out.rel_B));
for label = {'il_1','il_2','il_3','il_4','il_5','il_6','il_raw','rel_r','rel_B'}
    signal = out.get(label{1});
    P.([label{1} '_time']) = signal.Time(:);
end
for j = 1:2
    port = out.yout.getElement(j);
    P.(sprintf('root%d',j)) = port.Values.Data;
    P.(sprintf('root%d_time',j)) = port.Values.Time(:);
end
assert(same(rv_rows(out.yout.getElement(1).Values),P.sun));
assert(same(out.yout.getElement(2).Values.Data(:),P.light));
assert(out.yout.numElements==11);
for j = 1:3
    labels = {'SS_valid','SS_alpha_x','SS_alpha_y'};
    keys = {'valid','x','y'};
    port = out.yout.getElement(j+2);
    assert(strcmp(port.Name,labels{j}) && same(port.Values.Time(:),t));
    assert(isequal(size(port.Values.Data),[5 1 numel(t)]));
    P.(keys{j}) = reshape(port.Values.Data,5,[])';
    assert(strcmp(get_param([mdl '/' labels{j}],'Port'),num2str(j+2)));
end
end

function M = captureMag(out,t,tolerance)
M = captureOutputs(out,t,tolerance,[9 0 10 11]);
M.B_N = rows(out.mag_input_field);
M.A_BN = pages(out.il_4);
checkTime(out.mag_input_field.Time,t,tolerance);
checkTime(out.il_4.Time,t,tolerance);
end

function S = captureOutputs(out,t,tolerance,ports)
series = cell(7,1);
for k = 1:4
    if ports(k)==0
        series{k} = out.logsout.getElement('B_M_ideal').Values;
    else
        series{k} = out.yout.getElement(ports(k)).Values;
    end
end
names = {'ideal_nT','analog_nT','noise_nT'};
for k = 1:3
    series{k+4} = out.logsout.getElement(names{k}).Values;
end
keys = [{'measured_T','ideal_T','rangeTruth','available'} names];
S = struct('t',t,'time',struct());
for k = 1:numel(series)
    checkTime(series{k}.Time,t,tolerance);
    S.(keys{k}) = rows(series{k});
    assert(all(isfinite(S.(keys{k})),'all'));
    S.time.(keys{k}) = series{k}.Time(:);
end
assert(islogical(S.rangeTruth) && islogical(S.available));
end

function T = compareMag(a,b,tolerance)
keys = fieldnames(a.time);
time = zeros(numel(keys),1);
for k = 1:numel(keys)
    key = keys{k};
    assert(same(a.(key),b.(key)),'Replay mismatch in %s, max delta %.17g.', ...
        key,difference(double(a.(key)),double(b.(key))));
    checkTime(a.time.(key),b.time.(key),tolerance);
    time(k) = difference(a.time.(key),b.time.(key));
end
T = table(string(keys),time,'VariableNames',{'Series','MaxTime_s'});
end

function R = angleMetrics(ideal,measured)
valid = any(ideal~=0,2) & any(measured~=0,2);
angle_deg = nan(size(valid));
a = ideal(valid,:);
b = measured(valid,:);
angle_deg(valid) = atan2d(vecnorm(cross(a,b,2),2,2),dot(a,b,2));
x = sort(angle_deg(valid));
assert(~isempty(x));
p95 = interp1((1:numel(x))',x,1+(numel(x)-1)*0.95,'linear');
R.angle_deg = angle_deg;
R.stats = table(nnz(valid),nnz(~valid),mean(x),sqrt(mean(x.^2)),max(x),p95, ...
    'VariableNames',{'Valid','ExcludedZero','Mean_deg','RMS_deg','Max_deg','P95_deg'});
end

function plotEvidence(folder,M)
f = figure('Visible','off','Color','white','Position',[0 0 1100 800]);
cleanup = onCleanup(@() close(f)); %#ok<NASGU>
theme(f,'light');
tiles = tiledlayout(f,3,1,'TileSpacing','compact','Padding','compact');
for k = 1:3
    ax = nexttile(tiles);
    plot(ax,M.t/60,M.measured_T(:,k)*1e6,'Color',[0.07 0.37 0.58],'LineWidth',1.2);
    hold(ax,'on');
    plot(ax,M.t/60,M.ideal_T(:,k)*1e6,'--','Color',[0.76 0.24 0.12],'LineWidth',1);
    grid(ax,'on'); ylabel(ax,sprintf('%c_M [\\muT]','w'+k));
    xlim(ax,[0 M.t(end)/60]);
    if k==1
        legend(ax,{'Misura reale','Misura ideale'},'Location','best');
    end
end
xlabel(ax,'Tempo dall''epoca [min]');
title(tiles,'SAD-53 M10.3 · Misura magnetica sull’orbita nominale');
exportgraphics(f,fullfile(folder,'magnetic-field.png'),'Resolution',150);

f2 = figure('Visible','off','Color','white','Position',[0 0 1100 860]);
cleanup2 = onCleanup(@() close(f2)); %#ok<NASGU>
theme(f2,'light');
tiles = tiledlayout(f2,4,1,'TileSpacing','compact','Padding','compact');
error = (M.measured_T-M.ideal_T)*1e9;
for k = 1:3
    ax = nexttile(tiles);
    plot(ax,M.t/60,error(:,k),'Color',[0.07 0.37 0.58]);
    grid(ax,'on'); ylabel(ax,sprintf('Errore %c_M [nT]','w'+k));
    xlim(ax,[0 M.t(end)/60]);
end
ax = nexttile(tiles);
angular = angleMetrics(M.ideal_T,M.measured_T);
plot(ax,M.t/60,angular.angle_deg,'Color',[0.43 0.25 0.53]);
grid(ax,'on'); ylabel(ax,'Angolo [°]'); xlabel(ax,'Tempo dall''epoca [min]');
xlim(ax,[0 M.t(end)/60]);
title(tiles,'SAD-53 M10.3 · Errore sul vettore magnetico');
exportgraphics(f2,fullfile(folder,'magnetic-error.png'),'Resolution',150);
end

function s = fixture(t,v,dimensions)
s = struct('time',t,'signals',struct('values',v,'dimensions',dimensions));
end

function data = rows(ts)
n = numel(ts.Time);
if ts.IsTimeFirst
    data = reshape(ts.Data,n,[]);
else
    data = reshape(ts.Data,[],n).';
end
end

function data = pages(ts)
data = ts.Data;
if ts.IsTimeFirst
    data = permute(data,[2 3 1]);
end
end

function exact = same(a,b)
exact = strcmp(class(a),class(b)) && isequal(size(a),size(b)) && isequaln(a,b);
end

function err = difference(a,b)
assert(isequal(size(a),size(b)),'Incompatible sizes.');
err = max(abs(a-b),[],'all','includenan');
end

function checkTime(a,b,tol)
assert(difference(a(:),b(:))<=tol && all(diff(a(:))>0));
end

function assertUnique(app,name,rel)
assert(isequal(which(name,'-all'),{fullfile(app,rel)}),'Nonunique dependency: %s.',name);
end

function verifyManifest(app,file)
lines = splitlines(string(fileread(file)));
for k = 1:numel(lines)
    line = char(lines(k));
    if ~isempty(line)
        assert(numel(line)>66 && strcmp(line(65:66),'  '));
        assertHash(fullfile(app,line(67:end)),line(1:64));
    end
end
end

function assertHash(file,expected)
fid = fopen(file,'rb');
assert(fid>=0,'Cannot hash %s.',file);
cleanup = onCleanup(@() fclose(fid)); %#ok<NASGU>
digest = java.security.MessageDigest.getInstance('SHA-256');
digest.update(typecast(fread(fid,Inf,'*uint8'),'int8'));
hash = lower(reshape(dec2hex(typecast(digest.digest(),'uint8'),2)',1,[]));
assert(strcmp(hash,expected),'SHA-256 mismatch: %s.',file);
end

function finish(initialPath,visibility,mdl,bench)
diary off;
for model = {mdl,bench}
    if bdIsLoaded(model{1})
        close_system(model{1},0);
    end
end
path(initialPath);
set(groot,'DefaultFigureVisible',visibility);
end
