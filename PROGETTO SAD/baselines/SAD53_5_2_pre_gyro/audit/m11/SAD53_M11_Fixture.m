function result = SAD53_M11_Fixture(source, runtime, sun, body, light, stopTime)
% Run an instrumented, unsaved copy in memory with discrete 0.01 s base.
% With no body table, preserve the unmodified historical 102 s stimulus.
[~, model] = fileparts(source);
assert(~bdIsLoaded(model), 'M11 requires a fresh copy of the testbench.');
load_system(source);
closeModel = onCleanup(@() close_system(model,0));
assert(strcmp(get_param(model,'FileName'),source));
assert(strcmp(get_param(model,'Solver'),'FixedStepDiscrete'));
for callback = ["PreLoadFcn","PostLoadFcn","InitFcn","StartFcn","StopFcn","CloseFcn"]
    assert(isempty(get_param(model,callback)));
end
assert(isempty(find_system(model,'LookUnderMasks','all','BlockType','ModelReference')));
rngBefore = rng;
names = strings(5,6);
for i = 1:5
    electronics = sprintf('%s/Electronics_%d', model,i);
    optical = sprintf('%s/SunSensor_%d', model,i);
    ph = get_param(electronics,'PortHandles');
    for j = 1:3
        names(i,j) = tap(model,ph.Outport(j),sprintf('M11_E%d_%d',i,j),'dt_test');
    end
    for j = 1:2
        axisName = char('X'+(j-1));
        ph = get_param([electronics '/Measurement_Noise_' axisName],'PortHandles');
        names(i,3+j) = tap(electronics,ph.Outport,sprintf('M11_R%d_%d',i,j),'Sensors.Sun.Ts');
    end
    ph = get_param(sprintf('%s/A_S%dB',optical,i),'PortHandles');
    names(i,6) = tap(optical,ph.Outport,sprintf('M11_D%d',i),'dt_test');
end

historical = isempty(body);
if historical
    v = [tand(10);tand(5);1];
    body = repmat((sun.A_SB(:,:,1)'*(v/norm(v)))',2,1);
    time = [0;stopTime];
else
    time = (0:size(body,1)-1)'/100;
    assert(numel(light)==numel(time) && abs(time(end)-stopTime)<1e-12);
    step = find_system(model,'SearchDepth',1,'BlockType','Step');
    ph = get_param(step{1},'PortHandles');
    branch = get_param(ph.Outport,'Line');
    delete_line(branch);
    add_block('simulink/Sources/From Workspace',[model '/M11_eclipse'], ...
        'VariableName','M11_light_ts','Interpolate','off','SampleTime','dt_test', ...
        'OutputAfterFinalValue','Holding final value');
    ph = get_param([model '/M11_eclipse'],'PortHandles');
    for i = 1:5
        target = get_param(sprintf('%s/SunSensor_%d',model,i),'PortHandles');
        add_line(model,ph.Outport,target.Inport(2),'autorouting','on');
    end
    block = find_system(model,'SearchDepth',1,'BlockType','FromWorkspace','VariableName','Sun_N_test_ts');
    set_param(block{1},'Interpolate','off','SampleTime','dt_test');
end
input = Simulink.SimulationInput(model);
input = setVariable(input,'Sensors',struct('Sun',sun));
input = setVariable(input,'dt_test',.01);
input = setVariable(input,'tf_test',stopTime);
input = setVariable(input,'Sun_N_test_ts',timeseries(body,time));
if ~historical
    input = setVariable(input,'M11_light_ts',timeseries(double(light(:)),time));
end
input = setModelParameter(input,'ReturnWorkspaceOutputs','on');
out = sim(input);
for i = 1:5
    for j = 1:6
        signal = out.get(char(names(i,j)));
        result.series{i,j} = struct('t',signal.Time,'v',signal.Data);
    end
end
result.original = {out.SS1_x_log, out.SS1_y_log};
result.rngUnchanged = isequal(rngBefore,rng);
save(fullfile(runtime,'lastFixture.mat'),'result','sun','body','light','stopTime','-v7');
end

function name = tap(system,port,name,sampleTime)
path = [system '/' name];
add_block('simulink/Sinks/To Workspace',path,'VariableName',name, ...
    'SaveFormat','Timeseries','SampleTime',sampleTime);
p = get_param(path,'PortHandles');
if strcmp(sampleTime,'dt_test')
    monitor = [path '_base'];
    add_block('simulink/Discrete/Zero-Order Hold',monitor,'SampleTime','dt_test');
    rate = get_param(monitor,'PortHandles');
    add_line(system,port,rate.Inport,'autorouting','on');
    port = rate.Outport;
end
add_line(system,port,p.Inport,'autorouting','on');
end
