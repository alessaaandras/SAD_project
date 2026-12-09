function m8_verify
% Adattato da audit/github_release_plan/release_compare.m della Rev. 5.2.
app = getenv('SAD53_M8_APP');
runtime = getenv('SAD53_M8_RUNTIME');
reference = getenv('SAD53_M8_REFERENCE');
toolDir = fileparts(mfilename('fullpath'));
restoredefaultpath;
cd(runtime);
set(groot,'DefaultFigureVisible','off');
fprintf('Applicazione %s\nComparatore %s\n',app,reference);
disp(ver);
assert(license('test','MATLAB') == 1, 'Licenza MATLAB indisponibile');
assert(license('test','Simulink') == 1, 'Licenza Simulink indisponibile');
[licensed, message] = license('checkout','Simulink');
assert(licensed == 1, '%s', message);
fprintf('Licenze MATLAB e Simulink disponibili. Checkout Simulink riuscito.\n');

Simulink.fileGenControl('set','CacheFolder',fullfile(runtime,'cache'), ...
    'CodeGenFolder',fullfile(runtime,'codegen'),'createDir',true);

addpath(app);
evalin('base','clearvars');
evalin('base',sprintf("run('%s')",fullfile(app,'SAD53_MAIN_SCRIPT.m')));
assert(strcmp(pwd,runtime), 'Directory neutra non ripristinata dal caller');
addpath(fullfile(app,'validation'));
canonical = {
    'SAD53_MAIN_SCRIPT', 'SAD53_MAIN_SCRIPT.m';
    'ProjectSimulink_V1', 'ProjectSimulink_V1.slx';
    'igrf14coeffs.txt', 'igrf14coeffs.txt';
    'torque_disturbance', 'torque_disturbance.m';
    'circularStateECI', 'functions/circularStateECI.m';
    'inertiaMomentsMatrix', 'functions/inertiaMomentsMatrix.m';
    'nodalRateJ2', 'functions/nodalRateJ2.m';
    'twoBodyJ2', 'functions/twoBodyJ2.m';
    'MagneticField_perturbation', 'functions/m_mag_functions/MagneticField_perturbation.m';
    'SAD53_GMST', 'functions/m_mag_functions/SAD53_GMST.m';
    'SAD53_readIGRF14', 'functions/m_mag_functions/SAD53_readIGRF14.m';
    'SAD53_Sensors_Init', 'SUN_SENSORS/SAD53_Sensors_Init.m';
    'SAD53_SunSensor_Testbench', 'SUN_SENSORS/SAD53_SunSensor_Testbench.slx';
    'SAD53_SunSensor_Coverage_leonardo', 'validation/SAD53_SunSensor_Coverage_leonardo.m';
    'SAD53_SunSensor_FOV_Test', 'validation/SAD53_SunSensor_FOV_Test.m';
    'SAD53_SunSensor_Sampling_Test', 'validation/SAD53_SunSensor_Sampling_Test.m';
    'SAD53_SunSensor_Noise_Test', 'validation/SAD53_SunSensor_Noise_Test.m'
};
for k = 1:size(canonical,1)
    name = canonical{k,1};
    expected = fullfile(app,canonical{k,2});
    actual = which(name,'-all');
    fprintf('WHICH -ALL %s : %s\n',name,strjoin(actual,' | '));
    assert(isequal(actual,{expected}), 'Risoluzione non univoca: %s',name);
end
rmpath(fullfile(app,'validation'));
addpath(toolDir);

tf = evalin('base','tf');
dt = evalin('base','dt');
tOrbit = evalin('base','tOrbit');
assert(abs(tf-5918.9)<1e-8 && abs(dt-0.1)<eps && tOrbit(end)>=tf-1e-8);
assert(isequal(evalin('base','w0'),[0;0;0]));
assert(isequal(evalin('base','A0'),[0 0 -1;0 1 0;1 0 0]));
for signal = {'rN_ts','vN_ts','BN_ts'}
    ts = evalin('base',signal{1});
    fprintf('INPUT %s n=%d start=%.12g end=%.12g\n', ...
        signal{1},numel(ts.Time),ts.Time(1),ts.Time(end));
    assert(ts.Time(1)<=0 && ts.Time(end)>=tf-1e-8 && all(diff(ts.Time)>0));
end

mdl = 'ProjectSimulink_V1';
load_system(fullfile(app,[mdl '.slx']));
assert(strcmp(get_param(mdl,'Solver'),'ode4'));
assert(strcmp(get_param(mdl,'FixedStep'),'0.1'));
assert(strcmp(get_param(mdl,'StopTime'),'tf'));
assert(strcmp(get_param([mdl '/Enviroment/SRP'],'Commented'),'on'));
source={'Enviroment/1','Enviroment/2','Governing Equations/1', ...
    'Kinematics/1','Enviroment/3','Enviroment/4'};
env=[mdl '/Enviroment'];
for i=5:6
    label={'sunN','sunVisible'};
    source{i}=['Enviroment/' get_param([env '/' label{i-4}],'Port')];
end
r=find_system(env,'SearchDepth',1,'BlockType','FromWorkspace');
mag=[env '/Magnetic_torque'];
b=find_system(mag,'SearchDepth',1,'BlockType','FromWorkspace');
rv_log(mdl,[get_param(r{1},'Name') '/1'],'rel_r','-1',env);
rv_log(mdl,[get_param(b{1},'Name') '/1'],'rel_B','-1',mag);
for i=1:numel(source), rv_log(mdl,source{i},sprintf('il_%d',i)); end
rv_log(mdl,'Integrator/1','il_raw','-1',[mdl '/Kinematics']);
fprintf('%s MATLAB %s Simulink %s arch %s license %d\n','M8.1',version, ...
    ver('Simulink').Version,computer('arch'),license('test','Simulink'));
fprintf('%s tf %.12g dt %.12g tOrbitEnd %.12g\n','M8.1',tf,dt,tOrbit(end));
out=sim(mdl,'ReturnWorkspaceOutputs','on','SaveOutput','on','SaveFormat','Dataset');
t=out.il_3.Time(:);
P=struct('t',t,'gg',rv_rows(out.il_1),'mag',rv_rows(out.il_2), ...
    'w',rv_rows(out.il_3),'C',il_dcm(out.il_4),'raw',il_dcm(out.il_raw), ...
    'sun',rv_rows(out.il_5),'light',out.il_6.Data(:));
assert(numel(t)==59190 && abs(t(end)-tf)<1e-8);
assert(islogical(P.light));
P.r=rv_rows(out.rel_r); P.B=rv_rows(out.rel_B);
for label={'il_1','il_2','il_3','il_4','il_5','il_6','il_raw','rel_r','rel_B'}
    signal=out.get(label{1});
    P.([label{1} '_time'])=signal.Time(:);
end
for j=1:2
    port=out.yout.getElement(j);
    P.(sprintf('root%d',j))=port.Values.Data;
    P.(sprintf('root%d_time',j))=port.Values.Time(:);
end
assert(isequaln(rv_rows(out.yout.getElement(1).Values),P.sun));
assert(isequaln(out.yout.getElement(2).Values.Data(:),P.light));
    assert(out.yout.numElements==5);
    labels={'SS_valid','SS_alpha_x','SS_alpha_y'};
    for j=1:3
        port=out.yout.getElement(j+2);
        fprintf('Port %d: name %s data class %s size %s sample count %d\n', ...
            j+2,port.Name,class(port.Values.Data),mat2str(size(port.Values.Data)),numel(port.Values.Time));
        assert(strcmp(port.Name,labels{j}));
        assert(isequal(port.Values.Time(:),t));
        assert(isequal(size(port.Values.Data),[5 1 numel(t)]));
        q=reshape(port.Values.Data,5,[])';
        if j==1, assert(islogical(q)); P.valid=q;
        elseif j==2, assert(isa(q,'double')); P.x=q;
        else, assert(isa(q,'double')); P.y=q; end
    end
Q = load(reference,'P');
Q = Q.P;
keys = fieldnames(P);
assert(numel(keys)==26 && isequal(sort(keys),sort(fieldnames(Q))));
for k = 1:numel(keys)
    name = keys{k};
    a = P.(name);
    b = Q.(name);
    sameShape = isequal(size(a),size(b));
    sameType = strcmp(class(a),class(b));
    assert(sameShape && sameType,'Classe o dimensione differente per %s',name);
    delta = max(abs(double(a)-double(b)),[],'all');
    exact = isequaln(a,b);
    fprintf('COMPARE %s class=%s size=%s maxAbs %.17g exact %d\n', ...
        name,class(a),mat2str(size(a)),delta,exact);
    assert(exact,'Valori differenti per %s',name);
end
fprintf('Valid counts %s\n',mat2str(sum(P.valid)));
save(fullfile(runtime,'nominal.mat'),'P','-v7.3');
close_system(mdl,0);
fprintf('PASS M8.1: identita esatta delle 26 serie.\n');
end

function C=il_dcm(x)
C=x.Data; if x.IsTimeFirst, C=permute(C,[2 3 1]); end
end
