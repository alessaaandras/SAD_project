function SAD53_Mag_Build(destination)
% Derive the linked library and bench without editing the incoming diagram.
arguments
    destination (1,:) char
end
base = fileparts(fileparts(mfilename('fullpath')));
source = fullfile(base,'incoming','magnetometer','SAD53_Mag_Testbench.slx');
original = 'SAD53_Mag_Testbench';
lib = 'SAD53_Magnetometer';
bench = 'SAD53_Magnetometer_Testbench';
models = {bench,lib,original};
assert(isfolder(destination) && ~any(isfile(fullfile(destination,{[lib '.slx'],[bench '.slx']}))));
assert(~any(cellfun(@bdIsLoaded,models)),'Close existing magnetometer models before building.');
load_system('simulink');
cleanup = onCleanup(@() closeLoaded(models)); %#ok<NASGU>
load_system(source);
new_system(lib,'Library');
set_param(lib,'Lock','off','Creator','SAD-53','ModifiedByFormat','SAD-53');
s = add_block('built-in/Subsystem',[lib '/Magnetometer'],'Position',[110 105 310 255]);
s = getfullname(s);
set_param(s,'TreatAsAtomicUnit','on');
Ts = 'Sensors.Mag.Ts';

port(s,'Inport','B_N',1,[30 170 60 190],'[3 1]','double','T');
port(s,'Inport','A_BN',2,[30 125 60 145],'[3 3]','double','1');
standard(s,'Math Operations/Gain','T to nT',[100 162 150 198],'Gain','1e9');
copy(s,original,'ECI to Body transformation',[210 120 255 195]);
copy(s,original,'Nominal mounting DCM',[310 66 395 94]);
copy(s,original,'Ideal magnetic field',[475 60 530 125]);
copy(s,original,'Non-orthogonality, misalignment',[305 219 410 257], ...
    'Value',['Sensors.Mag.M_scale * Sensors.Mag.O_nonorth * ' ...
             'Sensors.Mag.A_mis * Sensors.Mag.A_MB']);
copy(s,original,'Body to sensor error matrix',[475 180 530 250]);
copy(s,original,'Constant bias',[460 282 538 310]);
copy(s,original,sprintf('Band-Limited\nWhite Noise'),[120 368 195 400], ...
    'Name','Band-Limited White Noise');
copy(s,original,'Noise density gain',[245 368 315 400]);
standard(s,'Math Operations/Reshape','Noise column',[367 365 427 403], ...
    'OutputDimensionality','Customize','OutputDimensions','[3 1]');
copy(s,original,'Add',[612 191 640 342]);
copy(s,original,sprintf('Zero-Order\nHold'),[696 230 761 275],'Name','Sampling');
standard(s,'Discrete/Zero-Order Hold','Ideal sampling',[696 73 761 108],'SampleTime',Ts);
copy(s,original,'Quantizer (8 nT)',[834 178 903 213]);
standard(s,'Sources/Constant','Quantization enabled',[810 285 900 313], ...
    'Value','Sensors.Mag.quantize');
standard(s,'Signal Routing/Switch','Select quantization',[975 186 1020 276], ...
    'Criteria','u2 ~= 0');
copy(s,original,'Saturation (±60 KnT)',[1090 207 1152 252], ...
    'Name','Saturation');
standard(s,'Math Operations/Gain','Measured nT to T',[1220 210 1280 246],'Gain','1e-9');
standard(s,'Math Operations/Gain','Ideal nT to T',[1220 73 1280 109],'Gain','1e-9');

standard(s,'Math Operations/Abs','Analog magnitude per axis',[827 382 883 410]);
standard(s,'Sources/Constant','Full scale in nT',[790 452 894 480], ...
    'Value','Sensors.Mag.range_nT');
standard(s,'Logic and Bit Operations/Relational Operator','Within range per axis', ...
    [969 383 1013 447],'Operator','<=');
standard(s,'Logic and Bit Operations/Logical Operator','All axes in range', ...
    [1101 395 1155 430],'Operator','AND','Inputs','1');
standard(s,'Sources/Constant','Available each tick',[1150 499 1280 527], ...
    'Value','true','SampleTime',Ts);

outputs = {'B_M_meas','B_M_ideal','Mag_inRangeTruth','Mag_available'};
types = {'double','double','boolean','boolean'};
dims = {'[3 1]','[3 1]','1','1'};
units = {'T','T','1','1'};
origins = {'Measured nT to T','Ideal nT to T','All axes in range','Available each tick'};
yPorts = [218 82 403 505];
for k = 1:numel(outputs)
    y = yPorts(k);
    port(s,'Outport',outputs{k},k,[1370 y 1400 y+20],dims{k},types{k},units{k});
    wire(s,[origins{k} '/1'],[outputs{k} '/1']);
end

wire(s,'B_N/1','T to nT/1');
wire(s,'A_BN/1','ECI to Body transformation/1');
wire(s,'T to nT/1','ECI to Body transformation/2');
wire(s,'ECI to Body transformation/1','Body to sensor error matrix/2');
wire(s,'ECI to Body transformation/1','Ideal magnetic field/2');
wire(s,'Nominal mounting DCM/1','Ideal magnetic field/1');
wire(s,'Ideal magnetic field/1','Ideal sampling/1');
wire(s,'Ideal sampling/1','Ideal nT to T/1');
wire(s,'Non-orthogonality, misalignment/1','Body to sensor error matrix/1');
wire(s,'Body to sensor error matrix/1','Add/1');
wire(s,'Constant bias/1','Add/2');
wire(s,'Band-Limited White Noise/1','Noise density gain/1');
wire(s,'Noise density gain/1','Noise column/1');
wire(s,'Noise column/1','Add/3');
wire(s,'Add/1','Sampling/1');
wire(s,'Sampling/1','Quantizer (8 nT)/1');
wire(s,'Quantizer (8 nT)/1','Select quantization/1');
wire(s,'Quantization enabled/1','Select quantization/2');
wire(s,'Sampling/1','Select quantization/3');
wire(s,'Select quantization/1','Saturation/1');
wire(s,'Saturation/1','Measured nT to T/1');
wire(s,'Sampling/1','Analog magnitude per axis/1');
wire(s,'Analog magnitude per axis/1','Within range per axis/1');
wire(s,'Full scale in nT/1','Within range per axis/2');
wire(s,'Within range per axis/1','All axes in range/1');

annotate(s,[27 37],'Ingressi SI e DCM passiva N → B');
annotate(s,[500 18],'Misura ideale nel frame nominale: A_MB A_BN B_N');
annotate(s,[275 150],'Catena reale: scala, non ortogonalità e rotazione di montaggio');
annotate(s,[135 426],'Innovazioni per asse: densità / sqrt(2 Ts)');
annotate(s,[676 127],'Campioni da t = 0, Ts = 0,1 s');
annotate(s,[994 137],'Quantizzazione, clipping e ritorno in SI');
annotate(s,[835 343],'Diagnostica analogica da verità simulata');
annotate(s,[1140 548],'Disponibilità nominale da t = 0');

logSignal(s,'Noise column','noise_nT');
logSignal(s,'Sampling','analog_nT');
logSignal(s,'Ideal sampling','ideal_nT');
set_param(lib,'Lock','on');
save_system(lib,fullfile(destination,[lib '.slx']));
new_system(bench,'Model');
set_param(bench,'Creator','SAD-53','ModifiedByFormat','SAD-53', ...
    'SolverType','Fixed-step','Solver','FixedStepDiscrete','FixedStep',[Ts '/2'], ...
    'StartTime','0','StopTime',Ts,'SaveFormat','Dataset','SaveOutput','on', ...
    'SignalLogging','on','SignalLoggingName','logsout','ReturnWorkspaceOutputs','on');
ws = get_param(bench,'ModelWorkspace');
Sensors = SAD53_Mag_Init();
assignin(ws,'Sensors',Sensors);
t = [0;Sensors.Mag.Ts];
assignin(ws,'MagFieldFixture',fixture(t,repmat([10000;20000;30000]*1e-9,1,1,2),[3 1]));
assignin(ws,'MagDcmFixture',fixture(t,repmat(eye(3),1,1,2),[3 3]));
for k = 1:2
    vars = {'MagFieldFixture','MagDcmFixture'};
    names = {'Inertial field fixture','Attitude fixture'};
    y = 110 + 70*(k-1);
    standard(bench,'Sources/From Workspace',names{k},[55 y 170 y+32], ...
        'VariableName',vars{k},'Interpolate','off','SampleTime',[Ts '/2'], ...
        'OutputAfterFinalValue','Holding final value');
end
add_block(s,[bench '/Magnetometer'],'Position',[297 101 445 297]);
wire(bench,'Inertial field fixture/1','Magnetometer/1');
wire(bench,'Attitude fixture/1','Magnetometer/2');
for k = 1:numel(outputs)
    y = 106 + 48*(k-1);
    port(bench,'Outport',outputs{k},k,[680 y 710 y+20],dims{k},types{k},units{k});
    wire(bench,sprintf('Magnetometer/%d',k),[outputs{k} '/1']);
end
standard(bench,'Sinks/To Workspace','Half tick measurement',[570 34 700 66], ...
    'SampleTime',[Ts '/2'],'VariableName','halfTick','SaveFormat','Timeseries');
wire(bench,'Magnetometer/1','Half tick measurement/1');
annotate(bench,[55 56],'Fixture indipendenti fornite dal Model Workspace');
annotate(bench,[289 333],'Banco isolato PEGASUS-30K · passo base Ts/2');
save_system(bench,fullfile(destination,[bench '.slx']));
end

function copy(s,model,name,position,varargin)
add_block([model '/' name],[s '/' name],'Position',position,varargin{:});
end

function standard(s,path,name,position,varargin)
add_block(['simulink/' path],[s '/' name],'Position',position,varargin{:});
end

function port(s,type,name,index,position,dims,dataType,unit)
add_block(['built-in/' type],[s '/' name],'Position',position,'Port',num2str(index), ...
    'PortDimensions',dims,'OutDataTypeStr',dataType,'Unit',unit);
end

function wire(s,source,destination)
add_line(s,source,destination,'autorouting','on');
end

function annotate(s,position,label)
annotation = Simulink.Annotation(s,label);
annotation.Position = position;
annotation.ForegroundColor = 'blue';
end

function logSignal(s,name,label)
ports = get_param([s '/' name],'PortHandles');
set_param(ports.Outport,'DataLogging','on','DataLoggingNameMode','Custom', ...
    'DataLoggingName',label);
end

function data = fixture(t,values,dimensions)
data = struct('time',t,'signals',struct('values',values,'dimensions',dimensions));
end

function closeLoaded(models)
for model = models
    if bdIsLoaded(model{1})
        close_system(model{1},0);
    end
end
end
