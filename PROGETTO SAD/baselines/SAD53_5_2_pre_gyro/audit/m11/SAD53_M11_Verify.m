function SAD53_M11_Verify(project,runtime,output)
% Formal M11 suite. Run SAD53_M11_Pre on the original M10.3 fixture first.
audit = fullfile(project,'audit','m11');
source = fullfile(project,'SUN_SENSORS');
restoredefaultpath;
addpath(audit,source);
disp(version); disp(computer); disp(ver('Simulink')); disp(prefdir);
assert(license('checkout','Simulink')==1);
assert(isfolder(output) && ~isfile(fullfile(output,'results.csv')));
Simulink.fileGenControl('set','CacheFolder',fullfile(output,'cache'), ...
    'CodeGenFolder',fullfile(output,'codegen'),'createDir',true);
assert(strcmp(which('SAD53_Sensors_Init'),fullfile(source,'SAD53_Sensors_Init.m')));
disp(which('SAD53_Sensors_Init','-all'));
disp(which('SAD53_SunSensor_Testbench','-all'));
pre = load(fullfile(runtime,'pre','reference.mat'));
start = datetime('now','TimeZone','Europe/Rome');
clockStart = tic;
startRng = rng;
SAD53_Sensors_Init;
off = Sensors.Sun;
defaultRng = isequal(startRng,rng);
SAD53_SunMisalignmentOptions = struct('enable',true);
SAD53_Sensors_Init;
sun = Sensors.Sun;
assert(isequal(off.A_SB,pre.Sensors.Sun.A_SB));
mount = @(options) SAD53_Sun_Misalignment(off,options);
e = deg2rad(repmat([.12;.6;.8],1,5));
testMount = mount(struct('enable',true,'override_rad',e));
zOnly = mount(struct('enable',true,'override_rad',e.*[0;0;1]));
zero = mount(struct('enable',true,'sigma_rad',0));
p = false(13,1);
summary = strings(13,1);

matrices = cat(3,sun.A_SB,sun.A_mis,sun.A_SB_real);
orth = zeros(1,15); determinant = orth; lengths = orth;
q = eye(3)+[0 .1 .2;.2 0 -.3;-.2 .1 0];
q = q./vecnorm(q);
for i=1:15
    A = matrices(:,:,i);
    orth(i) = norm(A*A'-eye(3),'fro');
    determinant(i) = abs(det(A)-1);
    lengths(i) = max(abs(vecnorm(A*q)-1));
end
p(1) = max(orth)<=1e-12;
summary(1) = sprintf('max Frobenius %.3g',max(orth));
exactZero = bitEqual(zero.A_mis,repmat(eye(3),1,1,5));
p(2) = max(determinant)<=1e-12 && max(lengths)<=1e-12 && exactZero;
summary(2) = sprintf('max det %.3g, norma %.3g, zero esatto %d',max(determinant),max(lengths),exactZero);

center = [0;0;1];
oblique = [0.2;-0.4;1]; oblique = oblique/norm(oblique);
signError = 0; correctSigns = true;
for axis=1:3
    for theta=[-.01 .01 -1e-14 1e-14 0]
        v = zeros(3,5);
        v(axis,:) = theta;
        mounted = mount(struct('enable',true,'override_rad',v));
        c = cos(theta); s = sin(theta);
        elementary = cat(3,[1 0 0;0 c s;0 -s c],[c 0 -s;0 1 0;s 0 c], ...
            [c s 0;-s c 0;0 0 1]);
        for i=1:5
            projected = mounted.A_mis(:,:,i)*[center oblique];
            expected = elementary(:,:,axis)*[center oblique];
            signError = max([signError,vecnorm(projected-expected)]);
            if theta~=0
                expectedSigns = [0 -sign(theta) 0;sign(theta) 0 0];
                correctSigns = correctSigns && isequal(sign(projected(1:2,1)),expectedSigns(:,axis));
            end
        end
    end
end
p(3) = correctSigns && signError<=1e-12;
summary(3) = sprintf('max errore versore %.3g, segni %d',signError,correctSigns);
compose = zeros(1,5); opposite = compose; B = zeros(3,3,5);
for i=1:5
    R = passive(e(:,i));
    A = sun.A_SB(:,:,i);
    B(:,:,i) = R*A;
    compose(i) = norm(testMount.A_SB_real(:,:,i)-B(:,:,i),'fro');
    opposite(i) = norm(testMount.A_SB_real(:,:,i)-A*R,'fro');
end
p(4) = max(compose)<=1e-12 && min(opposite)>1e-3;
summary(4) = sprintf('max Frobenius %.3g, min ordine inverso %.5g',max(compose),min(opposite));

f = SAD53_M11_Stimulus(sun.A_SB);
assert(isequal(f,pre.f),'Stimulus differs from the pre-modification run.');
model = fullfile(source,'SAD53_SunSensor_Testbench.slx');
simCase = @(s) SAD53_M11_Fixture(model,output,s,f.body,f.light,f.stop);
postOff = simCase(off);
active = simCase(sun);
replay = simCase(sun);
quiet = testMount; quiet.noise_var_deg2 = 0;
diagnostic = simCase(quiet);
quietZ = zOnly; quietZ.noise_var_deg2 = 0;
roll = simCase(quietZ);
quietNominal = sun; quietNominal.noise_var_deg2 = 0;
nominalActive = simCase(quietNominal);
historic = SAD53_M11_Fixture(model,output,off,[],[],102);

D = expectedAndObserved(diagnostic,f,B);
Z = expectedAndObserved(roll,f,referenceMatrices(zOnly));
N = expectedAndObserved(nominalActive,f,referenceMatrices(sun));
O = expectedAndObserved(postOff,f,off.A_SB);
noiseRng = cellfun(@(x) x.rngUnchanged,{postOff,active,replay,diagnostic,roll,nominalActive,historic});
p(5) = max(D.angleError,N.angleError)<=1e-10;
summary(5) = sprintf('max %.3g deg override, %.3g deg nominale attivo (n=%d/%d)',D.angleError,N.angleError,D.validN,N.validN);
margins = min(D.margin,O.margin);
comparison = D.focus & D.away & O.away & D.light & margins>.01;
transitionOut = sum(comparison & O.ref & ~D.ref);
transitionIn = sum(comparison & ~O.ref & D.ref);
rollChange = sum(Z.focus & Z.away & O.away & Z.light & min(Z.margin,O.margin)>.01 & xor(O.ref,Z.ref));
back = sum(D.focus & D.local==24 & ~D.flag);
eclipse = sum(D.focus & D.local==25 & ~D.flag);
reacq = sum(D.focus & D.local==26 & D.flag);
invalid = max([D.invalid,Z.invalid,N.invalid]);
discord = D.discord+Z.discord+N.discord;
p(6) = discord==0 && invalid==0 && all([transitionOut transitionIn rollChange back eclipse reacq]>0);
summary(6) = sprintf('discordanze %d, invalidi max %.3g deg; uscita %s, entrata %s, roll %s, retro %s, eclissi %s, riacq %s', ...
    discord,invalid,mat2str(transitionOut),mat2str(transitionIn),mat2str(rollChange), ...
    mat2str(back),mat2str(eclipse),mat2str(reacq));
[holdError,tickError,dcError,dcConstant] = timing(active,sun,f);
p(8) = holdError==0 && tickError<=1e-10 && dcError<=1e-12 && dcConstant;
summary(8) = sprintf('mantenimento %.3g, tempo %.3g s, DCM %.3g, costanza esatta %d',holdError,tickError,dcError,dcConstant);
same = mount(struct('enable',true));
other = mount(struct('enable',true,'seed',306:310));
doubled = mount(struct('enable',true,'sigma_rad',2*sun.misalignment.sigma_rad));
disabled = mount(struct('enable',false,'sigma_rad',0,'override_rad',e));
priority = mount(struct('enable',true,'sigma_rad',0,'override_rad',e));
fullReplay = compare(active,replay,1:6) && bitEqual(same.misalignment.epsilon_rad,sun.misalignment.epsilon_rad);
seedChange = nnz(vecnorm(other.misalignment.epsilon_rad-sun.misalignment.epsilon_rad)>0);
bad = {struct('enable',2),struct('sigma_rad',Inf),struct('seed',1:4), ...
    struct('seed',[1 1 3 4 5]),struct('seed',[1 2 3 4 NaN]), ...
    struct('override_rad',e'),struct('override_rad',nan(3,5)),struct('foo',0)};
rejected = 0;
for k=1:numel(bad)
    try
        mount(bad{k});
    catch err
        if startsWith(err.identifier,'SAD53:SunMisalignment:')
            rejected = rejected+1;
        else
            rethrow(err);
        end
    end
end
p(9) = fullReplay && seedChange==5 && rejected==numel(bad) && ...
    bitEqual(doubled.misalignment.epsilon_rad,2*sun.misalignment.epsilon_rad) && ...
    bitEqual(zero.A_SB_real,sun.A_SB) && bitEqual(disabled.A_SB_real,sun.A_SB) && ...
    all(zero.misalignment.epsilon_rad==0,'all') && all(disabled.misalignment.epsilon_rad==0,'all') && ...
    bitEqual(priority.misalignment.epsilon_rad,e);
summary(9) = sprintf('replay %d, vettori cambiati %d/5, rifiuti %d/%d',fullReplay,seedChange,rejected,numel(bad));
rawEqual = compare(pre.reference,active,4:5) && compare(pre.reference,postOff,4:5);
p(10) = rawEqual && defaultRng && all(noiseRng) && isequal(startRng,rng);
summary(10) = sprintf('raw 10 canali x %d tick, bit identici %d, RNG invariato %d',numel(active.series{1,4}.t),rawEqual,p(10));

exact = compare(pre.reference,postOff,1:6) && compare(pre.historic,historic,1:6);
for j=1:2
    exact = exact && bitEqual(pre.historic.original{j}.Time,historic.original{j}.Time) ...
        && bitEqual(pre.historic.original{j}.Data,historic.original{j}.Data);
end
t = historic.original{1}.Time;
keep = t<100.45;
ex = historic.original{1}.Data(keep)-10;
ey = historic.original{2}.Data(keep)-5;
noiseCorr = corrcoef(ex,ey);
historicalStats = [mean(ex),mean(ey),std(ex),std(ey),noiseCorr(1,2)];
noiseError = max(abs(historicalStats-[-.000082,.000035,.010076,.009946,.062310]));
edges = O.focus & abs(O.local-19.5)<=3.5;
edgeReject = sum(edges & ~O.flag);
p(11) = exact && O.discord==0 && noiseError<=1e-6 && ...
    all(historic.original{1}.Data(~keep)==0) && all(historic.original{2}.Data(~keep)==0);
summary(11) = sprintf('identità bit %d, flag fuori bordo %d, scarto statistiche %.3g, rifiuti bordi nominali %s', ...
    exact,O.discord,noiseError,mat2str(edgeReject));

fprintf('Esiti prima delle analisi Monte Carlo e geometriche:\n');
disp(table(composeIds(),p,summary));
save(fullfile(output,'bench-intermediate.mat'),'p','summary','historicalStats','-v7');
[p([7 12 13]),summary([7 12 13]),analysis] = SAD53_M11_Analysis(sun,historic,output);
p(10) = p(10) && isequal(startRng,rng);
assert(isequal(startRng,rng),'M11 changed the global RNG state.');
status = repmat("FAIL",13,1); status(p) = "PASS";
result = table(composeIds(),status,summary,'VariableNames',{'test','esito','risultato'});
writetable(result,fullfile(output,'results.csv'));
disp(result);
finished = datetime('now','TimeZone','Europe/Rome');
elapsed = toc(clockStart);
save(fullfile(output,'M11_Evidence.mat'),'f','sun','off','start','finished','elapsed','result', ...
    'postOff','active','replay','diagnostic','roll','nominalActive','historic', ...
    'D','Z','N','O','analysis','historicalStats','-v7.3');
fprintf('M11 %d/13 PASS in %.2f s; %s - %s\n',nnz(p),elapsed,string(start),string(finished));
end

function ids = composeIds()
ids = "T"+compose('%02d',(1:13)');
end

function R = passive(e)
x=e(1); y=e(2); z=e(3);
R = expm([0 z -y;-z 0 x;y -x 0]);
end

function A = referenceMatrices(sun)
A = sun.A_SB;
for i=1:5
    A(:,:,i) = passive(sun.misalignment.epsilon_rad(:,i))*A(:,:,i);
end
end

function out = expectedAndObserved(fixture,f,A)
t = fixture.series{1,4}.t(:);
rows = round(t*100)+1;
B = f.body(rows,:)';
out.local = f.local(rows);
out.focus = f.target(rows)==1:5;
out.light = f.light(rows);
out.angleError = 0; out.validN = 0; out.invalid = 0; out.discord = 0;
for i=1:5
    s = A(:,:,i)*B;
    alpha = atan2d(s(1:2,:),s(3,:))';
    out.margin(:,i) = min(abs(abs(alpha)-64),[],2);
    out.away(:,i) = s(3,:)'<=0 | out.margin(:,i)>1e-8;
    out.ref(:,i) = s(3,:)'>0 & all(abs(alpha)<=64,2) & out.light;
    tBase = fixture.series{i,1}.t;
    ids = round(t/.01)+1;
    assert(max(abs(tBase(ids)-t))<1e-10);
    out.flag(:,i) = fixture.series{i,1}.v(ids);
    x = fixture.series{i,2}.v(ids);
    y = fixture.series{i,3}.v(ids);
    valid = out.ref(:,i) & out.away(:,i);
    out.validN = out.validN+nnz(valid);
    out.angleError = max([out.angleError;abs(x(valid)-alpha(valid,1));abs(y(valid)-alpha(valid,2))]);
    out.invalid = max([out.invalid;abs(x(~out.flag(:,i)));abs(y(~out.flag(:,i)))]);
    out.discord = out.discord+nnz(out.away(:,i) & xor(out.flag(:,i),out.ref(:,i)));
end
end

function [holdError,timeError,dcError,constant] = timing(fixture,sun,f)
n = size(f.body,1); base = (0:n-1)'/100;
tick = (0:floor((n-1)/10))'/10;
anchor = floor((0:n-1)'/10)*10+1;
holdError = 0; timeError = 0; dcError = 0; constant = true;
for i=1:5
    for j=1:3
        signal = fixture.series{i,j};
        timeError = max([timeError;abs(signal.t-base)]);
        holdError = max([holdError;abs(double(signal.v)-double(signal.v(anchor)))]);
    end
    for j=4:5
        timeError = max([timeError;abs(fixture.series{i,j}.t-tick)]);
    end
    dcm = fixture.series{i,6};
    timeError = max([timeError;abs(dcm.t-base)]);
    assert(isequal(size(dcm.v),[3 3 n]));
    dcError = max(dcError,max(abs(dcm.v-sun.A_SB_real(:,:,i)),[],'all'));
    constant = constant && bitEqual(dcm.v,repmat(dcm.v(:,:,1),1,1,n));
end
end

function same = compare(a,b,columns)
same = true;
for i=1:5
    for j=columns
        x=a.series{i,j}; y=b.series{i,j};
        same = same && bitEqual(x.t,y.t) && bitEqual(x.v,y.v);
    end
end
end

function same = bitEqual(a,b)
same = isequal(size(a),size(b)) && strcmp(class(a),class(b));
if same && islogical(a)
    same = isequal(a,b);
elseif same
    same = isequal(typecast(a(:),'uint8'),typecast(b(:),'uint8'));
end
end
