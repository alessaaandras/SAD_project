function SAD53_Gyro_Build(destination)
% Copy the reviewed library and generate its linked bench in a new directory.
arguments
    destination (1,:) char
end
lib = 'SAD53_Gyro';
bench = 'SAD53_Gyro_Testbench';
assert(isfolder(destination));
assert(~any(isfile(fullfile(destination,{[lib '.slx'],[bench '.slx']}))));
assert(~bdIsLoaded(lib) && ~bdIsLoaded(bench));
% The saved library owns the reviewed layout, annotations and signal names.
source = fullfile(fileparts(mfilename('fullpath')),[lib '.slx']);
load_system('simulink');
load_system(source);
new_system(bench,'Model');
set_param(bench,'Creator','SAD-53','ModifiedByFormat','SAD-53');
cleanup = onCleanup(@() close_system({bench,lib},0)); %#ok<NASGU>
s = [lib '/Gyroscope'];
T = 'Sensors.Gyro.Ts';
outputs = {'omega_S_meas','Gyro_inRange','Gyro_available'};
types = {'double','boolean','boolean'};
dims = {'[3 1]','1','1'};
units = {'rad/s','inherit','inherit'};
set_param(bench,'SolverType','Fixed-step','Solver','FixedStepDiscrete', ...
    'FixedStep',[T '/2'],'StopTime',T,'SignalLogging','on', ...
    'SignalLoggingName','logsout','ReturnWorkspaceOutputs','on');
ws = get_param(bench,'ModelWorkspace');
Sensors = SAD53_Gyro_Init();
assignin(ws,'Sensors',Sensors);
assignin(ws,'GyroStimulus',struct('time',[0;Sensors.Gyro.Ts], ...
    'signals',struct('values',zeros(3,1,2),'dimensions',[3 1])));
block(bench,'From Workspace','Body fixture',0,0,'VariableName','GyroStimulus', ...
    'SampleTime',[T '/2'],'Interpolate','off','OutputAfterFinalValue','Holding final value');
block(bench,'Zero-Order Hold','Fixture sampler',0.8,0,'SampleTime',T);
add_block(s,[bench '/Gyroscope'],'Position',[325 85 425 170]);
wire(bench,'Body fixture/1','Fixture sampler/1');
wire(bench,'Fixture sampler/1','Gyroscope/1');
for k=1:3
    block(bench,'Outport',outputs{k},3,k-1,'Port',num2str(k), ...
        'PortDimensions',dims{k},'OutDataTypeStr',types{k},'Unit',units{k});
    wire(bench,sprintf('Gyroscope/%d',k),[outputs{k} '/1']);
end
block(bench,'To Workspace','Half tick measurement',3,3,'VariableName','halfTick', ...
    'SampleTime',[T '/2'],'SaveFormat','Timeseries');
wire(bench,'Gyroscope/1','Half tick measurement/1');
save_system(bench,fullfile(destination,[bench '.slx']));
[ok,message] = copyfile(source,fullfile(destination,[lib '.slx']));
assert(ok,'%s',message);
end

function block(s,type,name,x,y,varargin)
switch type
    case 'Zero-Order Hold'
        path = 'simulink/Discrete/Zero-Order Hold';
    case 'From Workspace'
        path = 'simulink/Sources/From Workspace';
    case 'To Workspace'
        path = 'simulink/Sinks/To Workspace';
    case 'Outport'
        path = 'built-in/Outport';
end
add_block(path,[s '/' name],'Position',position(x,y),varargin{:});
end

function p = position(x,y)
left=55+150*x; top=30+110*y;
p=round([left top left+104 top+34]);
end

function wire(s,source,destination)
add_line(s,source,destination,'autorouting','on');
end
