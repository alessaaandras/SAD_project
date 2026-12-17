function SAD53_M11_GlobalAcquire(app,output,mode)
% Run one mission from the specified canonical caller and model.
arguments
    app (1,:) char
    output (1,:) char
    mode (1,:) char {mustBeMember(mode,{'A','B','C','Cr'})}
end
assert(isfolder(output) && ~isfile(fullfile(output,[mode '.mat'])));
assert(isempty(evalin('base','who')),'Start MATLAB from a neutral, empty workspace.');
assert(license('test','MATLAB') && license('checkout','Simulink')==1);
rngStart=rng;
start=datetime('now','TimeZone','Europe/Rome');
elapsed=tic;
oldMode=getenv('SAD53_SUN_MISALIGNMENT');
restoreMode=onCleanup(@() setenv('SAD53_SUN_MISALIGNMENT',oldMode)); %#ok<NASGU>
% Blank exercises the default mission path. B is explicit OFF.
if strcmp(mode,'B')
    setenv('SAD53_SUN_MISALIGNMENT','off');
else
    setenv('SAD53_SUN_MISALIGNMENT','');
end
mdl = 'ProjectSimulink_V1';
Simulink.fileGenControl('set','CacheFolder',fullfile(output,'cache'), ...
    'CodeGenFolder',fullfile(output,'codegen'),'createDir',true);
fprintf('%s | %s | Simulink %s | %s | %s\n',mode,version,ver('Simulink').Version,computer,string(start));
addpath(app);
checkPath(app,'SAD53_MAIN_SCRIPT','SAD53_MAIN_SCRIPT.m');
checkPath(app,mdl,[mdl '.slx']);
script = strrep(fullfile(app,'SAD53_MAIN_SCRIPT.m'),'''','''''');
evalin('base',['run(''' script ''')']);
rngInit=isequal(rngStart,rng);
S=evalin('base','Sensors');
tf=evalin('base','tf');
dt=evalin('base','dt');
assert(dt==.1 && abs(tf-5918.9)<=64*eps(tf));
assert(isequal(evalin('base','w0'),[0;0;0]) && ...
    isequal(evalin('base','A0'),[0 0 -1;0 1 0;1 0 0]));
mission=struct();
for name={'rN_ts','vN_ts','BN_ts'}
    ts=evalin('base',name{1});
    assert(ts.Time(1)==0 && ts.Time(end)>=tf && all(diff(ts.Time)>0));
    mission.(name{1})=struct('time',ts.Time,'data',ts.Data);
end
names={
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
    'SAD53_SunSensor_Testbench','SUN_SENSORS/SAD53_SunSensor_Testbench.slx'
    };
if ~strcmp(mode,'A')
    names(end+1,:)={'SAD53_Sun_Misalignment','SUN_SENSORS/SAD53_Sun_Misalignment.m'};
end
for j=1:size(names,1)
    checkPath(app,names{j,1},names{j,2});
end
entries=split(string(path),pathsep);
for folder=["incoming","references","archive"]
    prefix=string(fullfile(app,folder));
    assert(~any(entries==prefix | startsWith(entries,prefix+filesep)));
end
load_system(fullfile(app,[mdl '.slx']));
closeModel=onCleanup(@() close_system(mdl,0)); %#ok<NASGU>
assert(strcmp(get_param(mdl,'FileName'),fullfile(app,[mdl '.slx'])));
for cb=["PreLoadFcn","PostLoadFcn","InitFcn","StartFcn","StopFcn","CloseFcn"]
    assert(isempty(get_param(mdl,cb)), 'Callback: %s.',cb);
end
assert(strcmp(get_param(mdl,'Solver'),'ode4') && strcmp(get_param(mdl,'FixedStep'),'0.1') && strcmp(get_param(mdl,'StopTime'),'tf'));
assert(strcmp(get_param([mdl '/Enviroment/SRP'],'Commented'),'on'));
assert(strcmp(get_param([mdl '/Enviroment/Gravity_Gradient'],'Commented'),'off'));
assert(strcmp(get_param([mdl '/Enviroment/Magnetic_torque'],'Commented'),'off'));
for link = ["Gyroscope","Magnetometer"]
    block=[mdl '/' char(link)];
    assert(strcmp(get_param(block,'LinkStatus'),'resolved'));
    ref=split(string(get_param(block,'ReferenceBlock')),'/');
    library=which(char(ref(1)));
    assert(strcmp(get_param(char(ref(1)),'FileName'),library));
end
set_param(mdl,'SimulationCommand','update');
ports = contract(mdl);
fprintf('Update e compilazione completati. %d porte.\n',numel(ports));
attachLogs(mdl);
sunFolder=[mdl '/Sun Sensors'];
rv_log(sunFolder,'N to B/1','m11body');
SAD53_M11_GlobalSolar(sunFolder);
out=sim(mdl,'ReturnWorkspaceOutputs','on','SaveOutput','on','SaveFormat','Dataset');
P=extractHistorical(out,mdl);
t=P.t;
assert(numel(t)==59190 && t(1)==0 && abs(t(end)-tf)<=64*eps(tf));
assert(max(abs(t-(0:numel(t)-1)'*dt))<=64*eps(tf));
M=captureMag(out,t,64*eps(tf));
gyro=struct(); gyroTime=struct();
for label=["omega_B sampled","n_ARW","b_dot","b","measurement","inRange","available"]
    key=matlab.lang.makeValidName(char(label));
    signal=out.logsout.getElement(char(label)).Values;
    checkTime(signal.Time,t,64*eps(tf));
    gyro.(key)=rows(signal);
    gyroTime.(key)=signal.Time(:);
end
solar=SAD53_M11_GlobalSolar(sunFolder,t,out);
solar.body=rv_rows(out.m11body);
solar.bodyTime=out.m11body.Time(:);
assert(isequal(solar.bodyTime,t));
assert(isequal(solar.valid,P.valid) && isequal(solar.x,P.x) && isequal(solar.y,P.y));
root=cell(11,1);
for j=1:11
    el=out.yout.getElement(j);
    fprintf('Porta %02d %s, label dataset [%s]\n',j,ports(j).name,el.Name);
    root{j}=struct('name',el.Name,'time',el.Values.Time(:),'data',el.Values.Data);
    checkTime(root{j}.time,t,64*eps(tf));
end
rngEnd=isequal(rngStart,rng);
finish=datetime('now','TimeZone','Europe/Rome');
save(fullfile(output,[mode '.mat']),'P','M','S','gyro','gyroTime','solar', ...
    'ports','root','mission','dt','tf','rngInit','rngEnd','start','finish','-v7.3');
fprintf('%s completato in %.2f s | %s | %d tick | validi %s | RNG %d/%d\n', ...
    mode,toc(elapsed),string(finish),numel(t),mat2str(sum(P.valid)),rngInit,rngEnd);
end

function checkPath(app,name,rel)
expected=fullfile(app,rel);
assert(isequal(which(name,'-all'),{expected}),'Risoluzione non univoca: %s.',name);
fprintf('Path %s %s\n',name,expected);
end

function ports = contract(mdl)
names = {'sunN','sunVisible','SS_valid','SS_alpha_x','SS_alpha_y', ...
    'omega_S_meas','Gyro_inRange','Gyro_available','B_M_meas','Mag_inRangeTruth','Mag_available'};
assert(numel(find_system(mdl,'SearchDepth',1,'BlockType','Outport'))==11);
feval(mdl,[],[],[],'compile');
cleanup=onCleanup(@() feval(mdl,[],[],[],'term')); %#ok<NASGU>
for k=1:11
    block=[mdl '/' names{k}];
    assert(strcmp(get_param(block,'Port'),num2str(k)));
    ph=get_param(block,'PortHandles');
    p=ph.Inport;
    ports(k)=struct('name',names{k},'index',k,'dimensions',get_param(p,'CompiledPortDimensions'), ...
        'type',get_param(p,'CompiledPortDataType'),'unit',get_param(p,'CompiledPortUnit'), ...
        'rate',get_param(p,'CompiledSampleTime'),'declaredUnit',get_param(block,'Unit')); %#ok<AGROW>
end
end

% Historical acquisition and time policy from M10.3.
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

