function SAD53_M11_GlobalVerify(runtime,output)
% Compare the four persisted mission runs and the full-arc testbench replay.
assert(isfolder(output) && ~isfile(fullfile(output,'results.tsv')));
A=load(fullfile(runtime,'A','A.mat'));
B=load(fullfile(runtime,'B','B.mat'));
C=load(fullfile(runtime,'C','C.mat'));
Cr=load(fullfile(runtime,'Cr','Cr.mat'));
replay=load(fullfile(runtime,'replay.mat'));
t=C.P.t;
tol=64*eps(C.tf);
list=readlines(fullfile(runtime,'pre','comparators.sha256'));
paths=extractAfter(list(strlength(list)>0),66);
assert(numel(paths)==6);
m8=load(findPath(paths,'M8.1_evidence','nominal.mat'),'P');
m9=load(findPath(paths,'m9-gyro-integration','nonregression.mat'),'P','comparisons');
g9=load(findPath(paths,'m9-gyro-integration','gyro-comparison.mat'),'gyro','Sensors');
m103=load(findPath(paths,'m10.3','nonregression.mat'),'P','omega');
mag=load(findPath(paths,'m10.3','magnetometer.mat'),'M','S');
isolated=load(findPath(paths,'m11','M11_Evidence.mat'),'sun');
tests={@configuration,@interface,@off,@isolation,@measurement,@bench,@rngAndRepeat,@visibility,@performance,@structure};
status=repmat("NOT RUN",10,1);
summary=strings(10,1);
ids=compose("G%02d",(1:10)');
R=struct(); Q=struct(); visibilityResult=struct();
rngEntry=rng;
for k=1:numel(tests)
    try
        summary(k)=tests{k}();
        status(k)="PASS";
    catch err
        status(k)="FAIL";
        summary(k)=string(err.message);
        fprintf('%s\n',getReport(err,'extended','hyperlinks','off'));
    end
    fprintf('%s %s | %s\n',ids(k),status(k),summary(k));
    writetable(table(ids,status,summary,'VariableNames',{'ID','Esito','Risultato'}), ...
        fullfile(output,'results.tsv'),'FileType','text','Delimiter','\t');
end
assert(isequal(rngEntry,rng));
if all(isfield(R,{'valid','idealX','idealY','mountRay'})) && isfield(visibilityResult,'validCount')
    plotMission(output,t,B,C,R,visibilityResult);
end
solarA=A.solar;
solarB=B.solar;
solarC=C.solar;
rootContract=A.ports;
light=C.P.light;
trueBN=C.P.C;
trueSunN=C.P.sun;
sun=C.S.Sun;
save(fullfile(output,'solar-comparison.mat'),'solarA','solarB','solarC','replay', ...
    'R','Q','light','trueBN','trueSunN','sun','rootContract','visibilityResult','status','summary','-v7.3');
assert(all(status=="PASS"),'Consultare results.tsv per gli esiti formali.');

    function details=configuration()
        assert(isfile(fullfile(runtime,'pre','acquisition-sources.sha256')));
        assert(all([A.dt B.dt C.dt Cr.dt]==.1) && numel(t)==59190);
        for key={'A_SB','A_mis','A_SB_real','misalignment'}
            field=key{1};
            exact(C.S.Sun.(field),isolated.sun.(field),['M11.6 ' field]);
        end
        exact(C.S.Sun,isolated.sun,'Sun completo M11.6');
        exact(B.S.Sun.A_SB_real,B.S.Sun.A_SB,'OFF nominale');
        assert(~B.S.Sun.misalignment.enable && C.S.Sun.misalignment.enable);
        assert(~any(B.S.Sun.misalignment.epsilon_rad,'all'));
        assert(isequal(C.S.Sun.misalignment.seed,301:305) && ...
            C.S.Sun.misalignment.sigma_rad==deg2rad(.2/3) && isempty(C.S.Sun.misalignment.override_rad));
        assert(all(vecnorm(C.S.Sun.misalignment.epsilon_rad)>0));
        details=sprintf('Quattro compilazioni, 59.190 tick; config M11.6 e 15 componenti identiche. Max |epsilon| %.8g rad.', ...
            max(abs(C.S.Sun.misalignment.epsilon_rad),[],'all'));
        fprintf('Epsilon rad = %s\n',mat2str(C.S.Sun.misalignment.epsilon_rad,12));
    end

    function details=interface()
        exact(A.ports,B.ports,'Contratti A/B');
        exact(B.ports,C.ports,'Contratti B/C');
        assert(numel(A.ports)==11);
        for j=1:11
            port=A.ports(j);
            fprintf('Porta %02d %s %s %s unità compilata [%s] dichiarata [%s] rate %s\n',j,port.name, ...
                mat2str(port.dimensions),port.type,port.unit,port.declaredUnit,mat2str(port.rate));
            for another={B,C,Cr}
                exact(A.root{j}.name,another{1}.root{j}.name,sprintf('Label dataset porta %d',j));
                exact(A.root{j}.time,another{1}.root{j}.time,sprintf('Timestamp porta %d',j));
                assert(strcmp(class(A.root{j}.data),class(another{1}.root{j}.data)));
                assert(isequal(size(A.root{j}.data),size(another{1}.root{j}.data)));
            end
        end
        expected={'boolean','double','double'};
        for j=3:5
            assert(isequal(A.ports(j).dimensions(:)',[2 5 1]) && ...
                strcmp(A.ports(j).type,expected{j-2}) && isequal(A.ports(j).rate,[.1 0]));
        end
        portTable=struct2table(A.ports,'AsArray',true);
        portTable.dimensions=string(arrayfun(@(p) mat2str(p.dimensions),A.ports,'UniformOutput',false))';
        portTable.rate=string(arrayfun(@(p) mat2str(p.rate),A.ports,'UniformOutput',false))';
        writetable(portTable,fullfile(output,'ports.tsv'),'FileType','text','Delimiter','\t');
        details='11/11 contratti, classi, dimensioni e timestamp identici; 3–5 [5 1], boolean/double/double a 10 Hz.';
    end

    function details=off()
        assert(numel(fieldnames(A.P))==26 && all(m9.comparisons));
        for historic={m8.P,m9.P,m103.P,B.P}
            compareKeys(A.P,historic{1},'26 serie M8.1');
        end
        compareKeys(A.gyro,g9.gyro,'7 serie M9');
        compareKeys(A.gyro,m103.omega,'7 serie gyro M10.3');
        assert(numel(fieldnames(A.gyro))==7);
        compareKeys(A.gyro,B.gyro,'Replay A/B gyro');
        timeFields=fieldnames(A.gyroTime);
        for j=1:numel(timeFields)
            key=timeFields{j};
            assertGrid(A.gyroTime.(key),m9.P.t,tol,key);
            exact(A.gyroTime.(key),B.gyroTime.(key),['A/B tempo gyro ' key]);
        end
        compareMag(A.M,mag.M,tol);
        compareMag(A.M,B.M,0);
        exact(A.solar,B.solar,'Nuova diagnostica solare A/B');
        exact(A.mission,B.mission,'Input orbitale da caller A/B');
        exact(A.S.Sun,rmfield(B.S.Sun,{'A_mis','A_SB_real','misalignment'}),'Parametri nominali A/B');
        for j=1:11
            exact(A.root{j},B.root{j},sprintf('Porta A/B %d',j));
        end
        details='26 M8.1, 7 gyro, 7 magnetometro, 11 porte e tutte le nuove serie solari identiche.';
    end

    function details=isolation()
        changed={'valid','x','y'};
        compareKeys(rmfield(B.P,changed),rmfield(C.P,changed),'23 serie storiche B/C escluse misure solari');
        exact(B.mission,C.mission,'Posizione, velocità e campo caller');
        exact(B.solar.body,C.solar.body,'Sole vero B');
        exact(B.solar.bodyTime,C.solar.bodyTime,'Tempo Sole vero B');
        exact(B.gyro,C.gyro,'Gyro B/C');
        exact(B.gyroTime,C.gyroTime,'Tempo gyro B/C');
        compareMag(B.M,C.M,0);
        exact(B.S.Gyro,C.S.Gyro,'Config gyro B/C');
        exact(B.S.Mag,C.S.Mag,'Config mag B/C');
        for j=[1 2 6:11]
            exact(B.root{j},C.root{j},sprintf('Porta B/C %d',j));
        end
        details='Pianta, ambiente, Sole vero in B, luce, ingressi orbitali, gyro e magnetometro identici bit per bit.';
    end

    function details=measurement()
        R=reference(C);
        Q=reference(B);
        assert(R.errBody<=1e-12 && R.errRay<=1e-12 && R.errAngles<=1e-10);
        assert(Q.errBody<=1e-12 && Q.errRay<=1e-12 && Q.errAngles<=1e-10);
        assert(~any([R.flagDiscord Q.flagDiscord]) && R.invalidZero && Q.invalidZero);
        details=sprintf('ON: max versore B %.4g, versore reale %.4g, angoli %s deg; discord. fuori bordo %d, bordo %d.', ...
            R.errBody,R.errRay,mat2str(R.angleParts,5),R.flagDiscord,nnz(R.borderDiscord));
    end

    function details=bench()
        X=replay.solar;
        Y=C.solar;
        exact(X.ideal,Y.ideal,'Flag ottici banco');
        exact(X.valid,Y.valid,'Flag elettronici banco');
        exact(X.nx,Y.nx,'Rumore X banco');
        exact(X.ny,Y.ny,'Rumore Y banco');
        exact(replay.light,C.P.light,'Luce banco');
        dt=max([max(abs(X.time-Y.time),[],'all'),max(abs(X.bodyTime-Y.bodyTime)), ...
            max(abs(replay.lightTime-t))]);
        ray=max([abs(X.ray-Y.ray),repmat(abs(X.body-Y.body),1,1,5)],[],'all');
        angular=max(abs([X.ix-Y.ix,X.iy-Y.iy,X.x-Y.x,X.y-Y.y]),[],'all');
        assert(dt<=tol && ray<=1e-12 && angular<=1e-10 && replay.rngOk);
        details=sprintf('59.190 tick, flag e 10 raw esatti; Δt %.4g s, versori %.4g, angoli %.4g deg.',dt,ray,angular);
    end

    function details=rngAndRepeat()
        assert(all([A.rngInit A.rngEnd B.rngInit B.rngEnd C.rngInit C.rngEnd Cr.rngInit Cr.rngEnd replay.rngOk]));
        exact(C.S,Cr.S,'Parametri C/C′');
        exact(C.solar,Cr.solar,'Serie solari C/C′');
        exact(C.gyro,Cr.gyro,'Gyro C/C′');
        compareMag(C.M,Cr.M,0);
        exact(B.solar.nx,C.solar.nx,'Raw X B/C');
        exact(B.solar.ny,C.solar.ny,'Raw Y B/C');
        exact(B.solar.time(:,8:9,:),C.solar.time(:,8:9,:),'Tempi raw B/C');
        exact(B.gyro,C.gyro,'Innovazioni gyro B/C');
        exact(B.M.noise_nT,C.M.noise_nT,'Innovazioni mag B/C');
        seed=[C.S.Sun.noise_seed(:);C.S.Gyro.Seeds(:);C.S.Mag.seed_fixed(:); ...
            C.S.Mag.seed_n(:);C.S.Sun.misalignment.seed(:)];
        assert(numel(seed)==31 && numel(unique(seed))==31);
        writematrix(seed,fullfile(output,'seeds.csv'));
        details=sprintf('31 seed distinti, RNG intatto, replica esatta; 10 x %d campioni raw solari identici OFF/ON.',numel(t));
    end

    function details=visibility()
        assert(isfield(R,'valid') && isfield(Q,'valid'),'G05 deve fornire il riferimento.');
        light=C.P.light;
        visibilityResult.validCount=[sum(B.P.valid,2),sum(C.P.valid,2)];
        assert(all(~B.P.valid(~light,:),'all') && all(~C.P.valid(~light,:),'all'));
        assert(all([B.P.x(~light,:),B.P.y(~light,:),C.P.x(~light,:),C.P.y(~light,:)]==0,'all'));
        for sample={B,C}
            test=sample{1};
            if test.S.Sun.misalignment.enable
                ref=R;
            else
                ref=Q;
            end
            assert(~any(xor(test.P.valid,ref.valid) & ~ref.edge,'all'));
        end
        visibilityResult.multiplicity=[histcounts(visibilityResult.validCount(light,1),-.5:5.5); ...
            histcounts(visibilityResult.validCount(light,2),-.5:5.5)];
        acquired=sum(C.P.valid & ~B.P.valid,1);
        lost=sum(B.P.valid & ~C.P.valid,1);
        reacquired=find(diff(light)==1)+1;
        lightLost=find(diff(light)==-1)+1;
        coverage=100*sum(visibilityResult.validCount(light,:)>0,1)/nnz(light);
        visibilityResult.interval=intervals(t,light,visibilityResult.validCount);
        visibilityResult.changes=table((1:5)',lost',acquired',sum(B.P.valid)',sum(C.P.valid)', ...
            'VariableNames',{'Sensore','Persi','Acquisiti','Validi_OFF','Validi_ON'});
        visibilityResult.light=table(["Ingresso in eclissi";"Uscita dall'eclissi"], ...
            [t(lightLost);t(reacquired)],[visibilityResult.validCount(lightLost,1);visibilityResult.validCount(reacquired,1)], ...
            [visibilityResult.validCount(lightLost,2);visibilityResult.validCount(reacquired,2)], ...
            'VariableNames',{'Evento','Tempo_s','Validi_OFF','Validi_ON'});
        writetable(visibilityResult.changes,fullfile(output,'visibility.tsv'),'FileType','text','Delimiter','\t');
        writetable(visibilityResult.light,fullfile(output,'light-transitions.tsv'),'FileType','text','Delimiter','\t');
        writetable(visibilityResult.interval,fullfile(output,'intervals.tsv'),'FileType','text','Delimiter','\t');
        writematrix(visibilityResult.multiplicity,fullfile(output,'multiplicity.csv'));
        details=sprintf('Luce %d, ombra %d tick; copertura OFF/ON %.6f/%.6f%%; persi %s, acquisiti %s; riacquisizione luce %s s.', ...
            nnz(light),nnz(~light),coverage,mat2str(lost),mat2str(acquired),mat2str(t(reacquired)'));
    end

    function details=performance()
        assert(isfield(R,'mountRay') && isfield(Q,'mountRay'),'G05 deve fornire il riferimento.');
        [metrics,errors]=angleTable(B,C,Q,R);
        assert(all(isfinite(metrics{metrics.N>0,5:end}),'all'));
        writetable(metrics,fullfile(output,'angles.tsv'),'FileType','text','Delimiter','\t');
        save(fullfile(output,'angular-errors.mat'),'errors','metrics','t','-v7.3');
        use=metrics.Caso=="ON" & metrics.Insieme=="validi" & metrics.Componente=="combinato" & metrics.N>0;
        details=sprintf('SS con dati %s, P95 ON/validi combinato %s deg. Metriche per unità, validi e comuni.', ...
            mat2str(metrics.Sensore(use)'),mat2str(metrics.P95_deg(use)',7));
    end

    function details=structure()
        assert(contains(fileread(fullfile(runtime,'pre','structure.log')),'G10 PASS'));
        details='Cinque sole sostituzioni Value nel pacchetto SLX. Diff caller confinato all’init solare e inventario protetto verificato.';
    end
end

function path = findPath(paths,component,name)
p=paths(contains(paths,[filesep component filesep]) & endsWith(paths,[filesep name]));
assert(isscalar(p),'Comparatore mancante o ambiguo: %s.',name);
path=p;
end

function R=reference(X)
t=X.P.t;
solar=X.solar;
S=X.S.Sun;
n=numel(t);
B=reshape(pagemtimes(X.P.C,reshape(X.P.sun',3,1,n)),3,[])';
R.errBody=max(abs(solar.body-B),[],'all');
R.errRay=0;
R.angleParts=zeros(1,2);
R.flagDiscord=0;
R.invalidZero=true;
for i=1:5
    e=S.misalignment.epsilon_rad(:,i);
    skew=[0 -e(3) e(2);e(3) 0 -e(1);-e(2) e(1) 0];
    dcm=expm(-skew)*S.A_SB(:,:,i);
    ray=B*dcm';
    ideal=atan2d(ray(:,1:2),ray(:,3));
    fov=[S.FOV_half_x_deg S.FOV_half_y_deg];
    edge=any(abs(abs(ideal)-fov)<=1e-8,2) & ray(:,3)>0;
    valid=ray(:,3)>0 & all(abs(ideal)<=fov,2) & X.P.light;
    R.mountRay(:,:,i)=ray;
    R.valid(:,i)=valid;
    R.edge(:,i)=edge;
    R.borderDiscord(:,i)=edge & (xor(valid,solar.ideal(:,i)) | xor(valid,solar.valid(:,i)));
    R.idealX(:,i)=ideal(:,1);
    R.idealY(:,i)=ideal(:,2);
    R.errRay=max(R.errRay,max(abs(ray-solar.ray(:,:,i)),[],'all'));
    flagBad=xor(valid,solar.ideal(:,i)) | xor(valid,solar.valid(:,i));
    R.flagDiscord=R.flagDiscord+nnz(flagBad & ~edge);
    use=valid & ~edge;
    referenceIdeal=ideal(use,:);
    referenceMeasured=referenceIdeal+[solar.nx(use,i),solar.ny(use,i)];
    idealError=max([0;reshape(abs(referenceIdeal-[solar.ix(use,i),solar.iy(use,i)]),[],1)]);
    measError=max([0;reshape(abs(referenceMeasured-[solar.x(use,i),solar.y(use,i)]),[],1)]);
    R.angleParts=max(R.angleParts,[idealError measError]);
    invalid=~solar.valid(:,i);
    R.invalidZero=R.invalidZero && all(solar.x(invalid,i)==0 & solar.y(invalid,i)==0);
end
R.errAngles=max(R.angleParts);
end

function compareMag(a,b,tol)
for key=reshape(fieldnames(a.time),1,[])
    field=key{1};
    assertGrid(a.time.(field),b.time.(field),tol,field);
end
compareKeys(rmfield(a,'time'),rmfield(b,'time'),'Magnetometer');
end

function compareKeys(a,b,label)
keys=fieldnames(a);
assert(isequal(sort(keys),sort(fieldnames(b))),'Campi %s.',label);
for i=1:numel(keys)
    k=keys{i};
    exact(a.(k),b.(k),[label ' ' k]);
end
end

function assertGrid(a,b,tol,label)
assert(isequal(size(a),size(b)) && all(diff(a)>0) && all(diff(b)>0),'Griglia %s.',label);
if tol==0
    exact(a,b,label);
else
    assert(max(abs(a-b))<=tol,'Tempi %s.',label);
end
end

function exact(a,b,label)
assert(strcmp(class(a),class(b)) && isequal(size(a),size(b)),'Tipo o forma: %s.',label);
if isnumeric(a)
    assert(isequal(typecast(a(:),'uint8'),typecast(b(:),'uint8')),'Dati bit per bit: %s.',label);
elseif isstruct(a)
    for k=1:numel(a)
        compareKeys(a(k),b(k),label);
    end
else
    assert(isequal(a,b),'Dati: %s.',label);
end
end

function T=intervals(t,light,count)
T=table('Size',[0 5],'VariableTypes',{'string','string','double','double','double'}, ...
    'VariableNames',{'Caso','Causa','Inizio_s','Fine_s','Durata_s'});
for k=1:2
    mode=["OFF","ON"];
    masks=[~light,light & count(:,k)==0];
    causes=["eclissi","perdita geometrica"];
    for j=1:2
        changes=diff([false;masks(:,j);false]);
        first=find(changes==1);
        last=min(find(changes==-1),numel(t));
        for q=1:numel(first)
            T(end+1,:)={mode(k),causes(j),t(first(q)),t(last(q)),t(last(q))-t(first(q))}; %#ok<AGROW>
        end
    end
end
end

function [T,errors]=angleTable(B,C,Q,R)
T=table('Size',[0 9],'VariableTypes',{'string','string','double','string','double','double','double','double','double'}, ...
    'VariableNames',{'Caso','Insieme','Sensore','Componente','N','Media_deg','RMS_deg','P95_deg','Max_deg'});
errors=nan(numel(C.P.t),5,2,2);
common=B.P.valid & C.P.valid;
cases={B,C}; reference={Q,R};
for k=1:2
    sample=cases{k}; r=reference{k};
    mode=["OFF","ON"];
    for i=1:5
        use=sample.P.valid(:,i);
        trueB=sample.solar.body(use,:);
        A=sample.S.Sun.A_SB(:,:,i);
        idealRay=r.mountRay(use,:,i);
        angles=[sample.P.x(use,i),sample.P.y(use,i)];
        projected=[tand(angles),ones(nnz(use),1)];
        rays={idealRay,projected./vecnorm(projected,2,2)};
        names=["solo montaggio","combinato"];
        for j=1:2
            rebuilt=rays{j}*A;
            errors(use,i,k,j)=atan2d(vecnorm(cross(trueB,rebuilt,2),2,2),dot(trueB,rebuilt,2));
            ensembles={use,common(:,i)};
            filters=["validi","comuni"];
            for f=1:2
                x=sort(errors(ensembles{f},i,k,j));
                N=numel(x);
                m=nan(1,4);
                if N==1
                    m=repmat(x,1,4);
                elseif N>1
                    m=[mean(x),sqrt(mean(x.^2)),interp1((1:N)',x,1+(N-1)*.95),max(x)];
                end
                T(end+1,:)={mode(k),filters(f),i,names(j),N,m(1),m(2),m(3),m(4)}; %#ok<AGROW>
            end
        end
    end
end
end

function plotMission(output,t,B,C,R,visible)
colors=lines(5);
x=t/60;
f=figure('Visible','off','Color','white','Position',[0 0 1100 830]);
clean=onCleanup(@() close(f)); %#ok<NASGU>
L=tiledlayout(f,4,1,'TileSpacing','compact','Padding','compact');
for axis=1:2
    ax=nexttile(L);
    m=C.P.x;
    if axis==2
        m=C.P.y;
    end
    m(~C.P.valid)=nan;
    for k=1:5
        hold(ax,'on');
        plot(ax,x,m(:,k),'Color',colors(k,:),'DisplayName',sprintf('SS%d',k));
    end
    angleName=["X","Y"];
    ylabel(ax,"Angolo "+angleName(axis)+" [°]");
    if axis==1
        used=any(C.P.valid,1);
        children=flipud(ax.Children);
        legend(ax,children(used),'Location','northoutside','Orientation','horizontal');
    end
    grid(ax,'on'); xlim(ax,[0 x(end)]);
end
ax=nexttile(L);
hold(ax,'on');
loadErrors=load(fullfile(output,'angular-errors.mat'),'errors');
for k=1:5
    plot(ax,x,loadErrors.errors(:,k,2,2),'Color',colors(k,:));
    plot(ax,x,loadErrors.errors(:,k,2,1),'--','Color',colors(k,:));
end
ylabel(ax,'Errore versore [°]'); title(ax,'Continuo: montaggio e rumore · tratteggiato: solo montaggio');
grid(ax,'on'); xlim(ax,[0 x(end)]);
ax=nexttile(L);
hold(ax,'on');
stairs(ax,x,visible.validCount(:,1),'Color',[.18 .36 .67],'LineWidth',1.3,'DisplayName','Validi OFF');
stairs(ax,x,visible.validCount(:,2),'--','Color',[.67 .29 .14],'LineWidth',1.3,'DisplayName','Validi ON');
stairs(ax,x,double(C.P.light),'Color',[.40 .40 .40],'DisplayName','Luce');
legend(ax,'Location','northoutside','Orientation','horizontal');
xlim(ax,[0 x(end)]); ylim(ax,[-.1 max(2.1,max(visible.validCount,[],'all')+.1)]);
grid(ax,'on'); ylabel(ax,'Conteggio / flag'); xlabel(ax,'Tempo dall’epoca [min]');
title(L,'SAD-53 M11 · Misure solari e validità lungo l’orbita nominale');
exportgraphics(f,fullfile(output,'mission.png'),'Resolution',155);
assert(isequal(size(R.valid),size(B.P.valid)));
end
