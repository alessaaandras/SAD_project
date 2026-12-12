function SAD53_M10_Integration_Build(app,pre,destination)
% Add the magnetometer branch to a verified M9 snapshot, saved separately.
arguments
    app (1,:) char
    pre (1,:) char
    destination (1,:) char
end
name = 'ProjectSimulink_V1';
maglib = 'SAD53_Magnetometer';
modelFile = fullfile(destination,[name '.slx']);
assert(~isfile(modelFile) && ~bdIsLoaded(name) && ~bdIsLoaded(maglib));
previousPath = path;
cleanup = onCleanup(@() release(name,maglib,previousPath)); %#ok<NASGU>
addpath(fullfile(app,'MAGNETOMETER'),fullfile(app,'GYROSCOPE'));
load_system('simulink');
load_system(fullfile(app,'MAGNETOMETER',[maglib '.slx']));
load_system(fullfile(pre,[name '.slx']));
assert(numel(find_system(name,'SearchDepth',1,'BlockType','Outport'))==8);
set_param(name,'ModifiedByFormat','SAD-53');
% Duplicate the read of BN_ts, preserving exactly the torque source settings.
torque = [name '/Enviroment/Magnetic_torque'];
sources = find_system(torque,'SearchDepth',1,'BlockType','FromWorkspace');
assert(isscalar(sources) && strcmp(get_param(sources{1},'VariableName'),'BN_ts'));
add_block(sources{1},[name '/IGRF14 field for Magnetometer'], ...
    'Position',[1080 703 1205 739]);
add_block('built-in/Reshape',[name '/B_N column'], ...
    'Position',[1250 704 1335 738],'OutputDimensionality','Customize', ...
    'OutputDimensions','[3 1]');
wire(name,'IGRF14 field for Magnetometer/1','B_N column/1','');
add_block([maglib '/Magnetometer'],[name '/Magnetometer'], ...
    'Position',[1450 700 1690 870],'BackgroundColor','[0.843137, 0.921569, 0.866667]');
wire(name,'B_N column/1','Magnetometer/1','B_N [T]');
wire(name,'Kinematics/1','Magnetometer/2','');
add_block('built-in/Terminator',[name '/Ideal field logging'], ...
    'Position',[1750 774 1770 796],'ShowName','off');
wire(name,'Magnetometer/2','Ideal field logging/1','B_M_ideal');
ports = get_param([name '/Magnetometer'],'PortHandles');
set_param(ports.Outport(2),'DataLogging','on','DataLoggingNameMode','Custom', ...
    'DataLoggingName','B_M_ideal');
names = {'B_M_meas','Mag_inRangeTruth','Mag_available'};
types = {'double','boolean','boolean'};
dims = {'[3 1]','1','1'};
units = {'T','inherit','inherit'};
indices = [1 3 4];
centers = [733 803 835];
for k = 1:numel(names)
    y = centers(k);
    add_block('built-in/Outport',[name '/' names{k}], ...
        'Position',[1835 y-10 1865 y+10],'Port',num2str(8+k), ...
        'OutDataTypeStr',types{k},'PortDimensions',dims{k},'Unit',units{k});
    wire(name,sprintf('Magnetometer/%d',indices(k)),[names{k} '/1'],names{k});
end
save_system(name,modelFile);
end

function wire(model,source,target,label)
line = add_line(model,source,target,'autorouting','on');
if ~isempty(label)
    set_param(line,'Name',label);
end
end

function release(name,maglib,previousPath)
for model = {name,maglib}
    if bdIsLoaded(model{1})
        close_system(model{1},0);
    end
end
path(previousPath);
end
