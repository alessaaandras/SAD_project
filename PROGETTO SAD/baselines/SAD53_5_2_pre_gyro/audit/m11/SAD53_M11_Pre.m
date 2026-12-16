function SAD53_M11_Pre(project, runtime)
% Acquire the verified M10.3 reference from the backed-up originals.
pre = fullfile(runtime,'pre');
assert(isfolder(pre));
assert(strcmp(which('SAD53_M11_Pre'),fullfile(project,'audit','m11','SAD53_M11_Pre.m')));
restoredefaultpath;
addpath(fullfile(project,'audit','m11'),pre);
assert(strcmp(which('SAD53_Sensors_Init'),fullfile(pre,'SAD53_Sensors_Init.m')));
disp(which('SAD53_Sensors_Init','-all'));
disp(version); disp(computer); disp(ver('Simulink')); disp(prefdir);
assert(license('checkout','Simulink')==1);
Simulink.fileGenControl('set','CacheFolder',fullfile(pre,'cache'), ...
    'CodeGenFolder',fullfile(pre,'codegen'),'createDir',true);
startRng = rng;
SAD53_Sensors_Init;
assert(isequal(startRng,rng));
f = SAD53_M11_Stimulus(Sensors.Sun.A_SB);
source = fullfile(pre,'SAD53_SunSensor_Testbench.slx');
reference = SAD53_M11_Fixture(source,pre,Sensors.Sun,f.body,f.light,f.stop);
historic = SAD53_M11_Fixture(source,pre,Sensors.Sun,[],[],102);
assert(reference.rngUnchanged && historic.rngUnchanged && isequal(startRng,rng));
save(fullfile(pre,'reference.mat'),'reference','historic','f','Sensors','-v7');
fprintf('M10.3 baseline: %d base samples, %d raw ticks, %d historical samples\n', ...
    numel(reference.series{1,1}.t),numel(reference.series{1,4}.t), ...
    numel(historic.original{1}.Time));
end
