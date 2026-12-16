function SAD53_M11_GlobalReplay(app,mission,output)
% Replay captured body-frame truth and light in the exact M11.6 testbench.
assert(~bdIsLoaded('SAD53_SunSensor_Testbench') && ~isfile(output));
assert(license('checkout','Simulink')==1);
rngStart=rng;
source=load(mission,'P','S','solar','dt','tf');
data=source.solar.body;
t=source.P.t;
model='SAD53_SunSensor_Testbench';
file=fullfile(app,'SUN_SENSORS',[model '.slx']);
addpath(fullfile(app,'SUN_SENSORS'));
assert(isequal(which(model,'-all'),{file}));
load_system(file);
closeModel=onCleanup(@() close_system(model,0)); %#ok<NASGU>
assert(strcmp(get_param(model,'FileName'),file));
assert(strcmp(get_param(model,'Solver'),'FixedStepDiscrete'));
for cb=["PreLoadFcn","PostLoadFcn","InitFcn","StartFcn","StopFcn","CloseFcn"]
    assert(isempty(get_param(model,cb)));
end
Simulink.fileGenControl('set','CacheFolder',fullfile(fileparts(output),'replay-cache'), ...
    'CodeGenFolder',fullfile(fileparts(output),'replay-codegen'),'createDir',true);
SAD53_M11_GlobalSolar(model);
rv_log(model,'Product/1','m11replay_body');
stimulus=find_system(model,'SearchDepth',1,'BlockType','FromWorkspace','VariableName','Sun_N_test_ts');
assert(isscalar(stimulus));
set_param(stimulus{1},'Interpolate','off','SampleTime','dt_test');
step=find_system(model,'SearchDepth',1,'BlockType','Step');
assert(isscalar(step));
ports=get_param(step{1},'PortHandles');
delete_line(get_param(ports.Outport,'Line'));
add_block('simulink/Sources/From Workspace',[model '/M11_mission_light'], ...
    'VariableName','missionLight','Interpolate','off','SampleTime','dt_test', ...
    'OutputAfterFinalValue','Holding final value');
for i=1:5
    add_line(model,'M11_mission_light/1',sprintf('SunSensor_%d/2',i),'autorouting','on');
end
rv_log(model,'M11_mission_light/1','m11replay_light');
% The ZOH stimulus changes an exact quarter step before each target tick
% to avoid choosing the wrong sample at roundoff-close timestamps.
inputTimes=t-source.dt/4;
inputTimes(1)=0;
S=Simulink.SimulationInput(model);
S=S.setVariable('Sensors',source.S).setVariable('dt_test',source.dt).setVariable('tf_test',source.tf);
S=S.setVariable('Sun_N_test_ts',timeseries(data,inputTimes));
S=S.setVariable('missionLight',timeseries(double(source.P.light),inputTimes));
S=S.setModelParameter('ReturnWorkspaceOutputs','on');
out=sim(S);
solar=SAD53_M11_GlobalSolar(model,t,out);
solar.body=rv_rows(out.m11replay_body);
solar.bodyTime=out.m11replay_body.Time(:);
light=logical(out.m11replay_light.Data(:));
lightTime=out.m11replay_light.Time(:);
rngOk=isequal(rngStart,rng);
save(output,'solar','light','lightTime','inputTimes','rngOk','-v7.3');
fprintf('Replay Simulink %s, %d tick, RNG %d.\n',ver('Simulink').Version,numel(t),rngOk);
end
