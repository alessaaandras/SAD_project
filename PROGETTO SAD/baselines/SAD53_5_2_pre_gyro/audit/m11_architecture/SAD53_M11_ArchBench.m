function SAD53_M11_ArchBench(app,before,runtime,baseline)
% Exercise exact historical stimuli and both signs of each local axis.
assert(license('checkout','Simulink')==1);
rngStart=rng;
Simulink.fileGenControl('set','CacheFolder',fullfile(runtime,'bench-cache'), ...
    'CodeGenFolder',fullfile(runtime,'bench-codegen'),'createDir',true);
m11=load(baseline,'sun','off','postOff','active');
assert(isequal(which('SAD53_Sun_Misalignment','-all'), ...
    {fullfile(app,'SUN_SENSORS','SAD53_Sun_Misalignment.m')}));
fixture=SAD53_M11_Stimulus(m11.sun.A_SB);
source=fullfile(app,'SUN_SENSORS','SAD53_SunSensor_Testbench.slx');
old=fullfile(before,'SUN_SENSORS','SAD53_SunSensor_Testbench.slx');
assert(isfile(old) && isfile(source));
options={m11.off,m11.sun};
names=["OFF","ON","X+","X-","Y+","Y-","Z+","Z-"];
for axis=1:3
    for polarity=[1 -1]
        e=zeros(3,5);
        e(axis,:)=polarity*deg2rad(.8);
        options{end+1}=SAD53_Sun_Misalignment(m11.off, ...
            struct('enable',true,'override_rad',e)); %#ok<AGROW>
    end
end
configs=cell(1,numel(names));
history=cell(1,2);
operationalPath=path;
resetPath=onCleanup(@() path(operationalPath)); %#ok<NASGU>
rmpath(fullfile(app,'SUN_SENSORS'));
assert(isempty(which('SAD53_SunSensor_Testbench')));
for j=1:2
    history{j}=SAD53_M11_ArchFixture(old,runtime,options{j},fixture.body,fixture.light,fixture.stop);
end
path(operationalPath);
for j=1:numel(names)
    configs{j}=SAD53_M11_ArchFixture(source,runtime,options{j},fixture.body,fixture.light,fixture.stop);
    fprintf('Banco %s: %d campioni base, %d tick raw.\n',names(j), ...
        numel(configs{j}.series{1,1}.t),numel(configs{j}.series{1,4}.t));
end
rngOk=isequal(rngStart,rng) && all(cellfun(@(x) x.rngUnchanged,[configs history]));
save(fullfile(runtime,'bench.mat'),'m11','options','names','fixture','configs','history','rngOk','-v7.3');
[~,model]=fileparts(source);
load_system(source);
closeModel=onCleanup(@() close_system(model,0)); %#ok<NASGU>
print(['-s' model '/SunSensor_1'],'-dpng','-r180',fullfile(runtime,'SunSensor_1.png'));
end
