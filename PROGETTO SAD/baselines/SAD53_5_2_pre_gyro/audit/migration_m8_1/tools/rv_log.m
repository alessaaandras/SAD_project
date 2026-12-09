function rv_log(system,source,name,ts,folder)
% Connect a diagnostic Timeseries sink in memory only.
if nargin<4, ts='-1'; end
if nargin<5, folder=system; end
add_block('simulink/Sinks/To Workspace',[folder '/' name], ...
    'VariableName',name,'SaveFormat','Timeseries','SampleTime',ts);
add_line(folder,source,[name '/1'],'autorouting','on');
end
