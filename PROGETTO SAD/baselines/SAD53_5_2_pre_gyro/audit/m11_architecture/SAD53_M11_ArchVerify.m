function SAD53_M11_ArchVerify(runtime,previous,output)
% H01–H06 from the recorded benchmark and the new acquisitions.
assert(isfolder(output) && ~isfile(fullfile(output,'H01-H06.tsv')));
data=load(fullfile(runtime,'bench.mat'));
oldA=load(fullfile(previous,'A','A.mat'));
oldB=load(fullfile(previous,'B','B.mat'));
oldC=load(fullfile(previous,'C','C.mat'));
B=load(fullfile(runtime,'B','B.mat'));
C=load(fullfile(runtime,'C','C.mat'));
Cr=load(fullfile(runtime,'Cr','Cr.mat'));
replay=load(fullfile(runtime,'replay.mat'));
t=C.P.t;
tol=64*eps(t(end));
tests={@structure,@bench,@benchRegression,@globalRegression,@repeat,@engineering};
ids=compose("H%02d",(1:numel(tests))');
status=repmat("NOT RUN",numel(tests),1);
notes=strings(numel(tests),1);
for testIndex=1:numel(tests)
    try
        notes(testIndex)=tests{testIndex}();
        status(testIndex)="PASS";
    catch err
        status(testIndex)="FAIL";
        notes(testIndex)=string(err.message);
        fprintf('%s\n',getReport(err,'extended','hyperlinks','off'));
    end
    fprintf('%s %s | %s\n',ids(testIndex),status(testIndex),notes(testIndex));
    writetable(table(ids,status,notes,'VariableNames',{'ID','Esito','Risultato'}), ...
        fullfile(output,'H01-H06.tsv'),'FileType','text','Delimiter','\t');
end
assert(all(status=="PASS"),'Consultare H01-H06.tsv.');

    function msg=structure()
        assert(contains(fileread(fullfile(runtime,'pre','delta.log')),'H01 statico'));
        exact(oldA.ports,B.ports,'Contratti radice A/B');
        exact(oldC.ports,C.ports,'Contratti radice M11.8/nuovo');
        exact(C.ports,Cr.ports,'Contratti replica');
        assert(numel(C.ports)==11 && numel(t)==59190 && C.dt==.1);
        for j=1:11
            exact(oldC.root{j}.time,C.root{j}.time,sprintf('Timestamp porta %d',j));
            fprintf('Porta %02d %s %s %s unità [%s] rate %s\n',j,C.ports(j).name, ...
                mat2str(C.ports(j).dimensions),C.ports(j).type,C.ports(j).unit,mat2str(C.ports(j).rate));
        end
        msg='5 rami per SLX, 10 blocchi per SLX, 11/11 contratti identici e compilati; ode4/0,1 s.';
    end

    function msg=bench()
        f=data.fixture;
        base=(0:size(f.body,1)-1)'/100;
        anchor=floor((0:numel(base)-1)'/10)*10+1;
        idx=1:10:numel(base);
        compare=zeros(numel(data.names),8);
        edgeTable=table('Size',[0 8], ...
            'VariableTypes',{'string','double','double','double','logical','logical','double','double'}, ...
            'VariableNames',{'Caso','SS','t_s','IndiceStimolo','FlagSimulink','FlagExpm','X_deg','Y_deg'});
        counts=zeros(6,5);
        for j=1:numel(data.names)
            run=data.configs{j}.series;
            sun=data.options{j};
            for i=1:5
                q=project(f.body,sun.A_SB(:,:,i),sun.misalignment.epsilon_rad(:,i),sun.A_mis(:,:,i));
                vs=sample(run{i,8});
                vn=sample(run{i,7});
                timeTolerance=64*eps(base(end));
                for tap=[1:3 7:11]
                    assert(max(abs(run{i,tap}.t(:)-base))<=timeTolerance);
                end
                for tap=4:5
                    assert(max(abs(run{i,tap}.t(:)-base(idx)))<=timeTolerance);
                end
                assert(gap(vn,q.nominal)<=1e-12 && gap(vs,q.composed)<=1e-12);
                observed=[sample(run{i,1}),sample(run{i,2}),sample(run{i,3})];
                ideal=[sample(run{i,10}),sample(run{i,11})];
                flag=logical(sample(run{i,9}));
                angles=atan2d(q.real(:,1:2),q.real(:,3));
                expected=q.real(:,3)>0 & all(abs(angles)<=64,2) & f.light;
                edge=onEdge(q.real,angles,vs);
                bad=xor(expected,flag);
                assert(~any(bad & ~edge));
                if any(bad)
                    edgeTable=[edgeTable;table(repmat(data.names(j),nnz(bad),1), ...
                        repmat(i,nnz(bad),1),base(bad),f.local(bad),flag(bad),expected(bad), ...
                        angles(bad,1),angles(bad,2),'VariableNames',edgeTable.Properties.VariableNames)]; %#ok<AGROW>
                end
                active=flag & expected;
                fineError=gap(ideal(active,:),angles(active,:));
                truth=[angles(idx,:),double(expected(idx))];
                valid=logical(observed(idx,1)) & logical(truth(:,3));
                innovations=[sample(run{i,4}),sample(run{i,5})];
                sampleError=gap(observed(idx(valid),2:3),truth(valid,1:2)+innovations(valid,:));
                assert(all(observed(~logical(observed(:,1)),2:3)==0,'all'));
                assert(all(ideal(~flag,:)==0,'all'));
                assert(isequal(logical(observed(:,1)),flag(anchor)));
                assert(isequal(observed,observed(anchor,:)));
                assert(fineError<=1e-10 && sampleError<=1e-10);
                compare(j,:)=max(compare(j,:),[gap(vn,q.nominal),gap(vs,q.real),gap(vs,q.composed), ...
                    gap(q.sequential,q.composed),fineError,sampleError,nnz(bad),gap(observed,observed(anchor,:))]);
                if j>=3
                    off=logical(sample(data.configs{1}.series{i,9}));
                    focus=f.target==i;
                    use=focus & ~edge & f.light & ~(f.local>=16 & f.local<=23);
                    counts(1,i)=counts(1,i)+nnz(use & off & ~flag);
                    counts(2,i)=counts(2,i)+nnz(use & ~off & flag);
                    if j>=7
                        counts(3,i)=counts(3,i)+nnz(use & xor(off,flag));
                    end
                    counts(4,i)=counts(4,i)+nnz(focus & f.local==24 & ~flag);
                    counts(5,i)=counts(5,i)+nnz(focus & f.local==25 & ~flag);
                    counts(6,i)=counts(6,i)+nnz(focus & f.local==26 & flag);
                end
            end
        end
        assert(all(counts>0,'all'),'Manca una delle transizioni mirate per una unità.');
        assert(max(compare(:,2))<=1e-12 && max(compare(:,4))<=1e-12);
        writetable(array2table(compare,'RowNames',cellstr(data.names),'VariableNames', ...
            {'Nominale','RealeExpm','RealeComposto','Associazione','AngoliOttici','AngoliCampionati','MaxBordiPerSS','Hold'}), ...
            fullfile(output,'bench-errors.tsv'),'WriteRowNames',true,'FileType','text','Delimiter','\t');
        writetable(edgeTable,fullfile(output,'bench-edge.tsv'),'FileType','text','Delimiter','\t');
        writematrix(counts,fullfile(output,'bench-transitions.csv'));
        msg=sprintf('8 configurazioni, max versore %.4g, angoli %.4g°, %d righe al bordo, hold esatto; transizioni su tutti i sensori.', ...
            max(compare(:,1:4),[],'all'),max(compare(:,5:6),[],'all'),height(edgeTable));
    end

    function msg=benchRegression()
        old={data.m11.postOff,data.m11.active};
        combined=zeros(1,3);
        edgeRows=zeros(0,8);
        for j=1:2
            s=data.history{j}.series;
            n=data.configs{j}.series;
            for i=1:5
                for k=1:6
                    exact(s{i,k},old{j}.series{i,k},sprintf('Banco M11.6 Run03 caso %d SS%d serie %d',j,i,k));
                end
                for k=1:11
                    exact(s{i,k}.t,n{i,k}.t,sprintf('Griglia banco caso %d SS%d serie %d',j,i,k));
                end
                for k=[4 5]
                    exact(s{i,k}.v,n{i,k}.v,sprintf('Raw banco caso %d SS%d serie %d',j,i,k));
                end
                if j==1
                    for k=[1:3 8:11]
                        exact(s{i,k}.v,n{i,k}.v,sprintf('OFF banco SS%d serie %d',i,k));
                    end
                else
                    oldRay=sample(s{i,8}); newRay=sample(n{i,8});
                    qa=atan2d(oldRay(:,1:2),oldRay(:,3));
                    qe=onEdge(oldRay,qa,newRay);
                    qOld=logical(sample(s{i,9})); qNew=logical(sample(n{i,9}));
                    bad=xor(qOld,qNew);
                    assert(~any(bad & ~qe),'Nuova differenza FOV fuori bordo al banco.');
                    if any(bad)
                        edgeRows=[edgeRows; i*ones(nnz(bad),1),s{i,9}.t(bad), ...
                            double(qOld(bad)),double(qNew(bad)),qa(bad,:),oldRay(bad,3),newRay(bad,3)]; %#ok<AGROW>
                    end
                    anchor=floor((0:numel(bad)-1)'/10)*10+1;
                    maskOpt=qOld & qNew;
                    maskEle=logical(sample(s{i,1})) & logical(sample(n{i,1}));
                    assert(~any(xor(logical(sample(s{i,1})),logical(sample(n{i,1}))) & ~qe(anchor)));
                    combined(1)=max(combined(1),gap(oldRay,newRay));
                    for k=[2 3 10 11]
                        v=sample(n{i,k}); u=sample(s{i,k});
                        keep=maskEle;
                        if k>3, keep=maskOpt; end
                        combined(2)=max(combined(2),gap(u(keep,:),v(keep,:)));
                    end
                    combined(3)=combined(3)+nnz(bad);
                end
            end
        end
        assert(combined(1)<=1e-12 && combined(2)<=1e-10);
        writetable(array2table(edgeRows,'VariableNames',{'SS','t_s','Old','New','OldX_deg','OldY_deg','OldZ','NewZ'}), ...
            fullfile(output,'bench-old-new-edge.tsv'),'FileType','text','Delimiter','\t');
        msg=sprintf('OFF e raw esatti, anche contro Run 03; ON max versore %.4g, angoli %.4g°, cambi a bordo %d.',combined);
    end

    function msg=globalRegression()
        for reference={oldA,oldB}
            x=reference{1};
            exact(x.P,B.P,'26 serie storiche OFF');
            exact(x.gyro,B.gyro,'7 serie gyro OFF');
            exact(x.M,B.M,'7 serie mag OFF + campo/DCM');
            exact(x.root,B.root,'11 porte OFF');
            exact(x.solar,rmfield(B.solar,'nominal'),'Solare OFF');
            exact(x.mission,B.mission,'Input orbitali OFF');
        end
        assert(numel(fieldnames(B.P))==26);
        changes={'valid','x','y'};
        for reference={oldC,B}
            x=reference{1};
            exact(rmfield(x.P,changes),rmfield(C.P,changes),'23 invarianti storiche ON');
            exact(x.gyro,C.gyro,'Gyro ON');
            exact(x.gyroTime,C.gyroTime,'Tempi gyro ON');
            exact(x.M,C.M,'Magnetometro ON');
            exact(x.mission,C.mission,'Input orbitali ON');
            for k=[1 2 6:11]
                exact(x.root{k},C.root{k},sprintf('Porta invariata %d',k));
            end
            for key=["nx","ny","time","body","bodyTime"]
                exact(x.solar.(key),C.solar.(key),char(key));
            end
        end
        v=optics(oldC.solar,C.solar);
        assert(v(1)<=1e-12 && v(2)<=1e-10 && v(3)==0);
        maxExpm=0; maxNominal=0; independentBad=0;
        for i=1:5
            w=project(C.solar.body,C.S.Sun.A_SB(:,:,i),C.S.Sun.misalignment.epsilon_rad(:,i),C.S.Sun.A_mis(:,:,i));
            maxNominal=max(maxNominal,gap(w.nominal,C.solar.nominal(:,:,i)));
            maxExpm=max(maxExpm,gap(w.real,C.solar.ray(:,:,i)));
            ideal=atan2d(w.real(:,1:2),w.real(:,3));
            flag=w.real(:,3)>0 & all(abs(ideal)<=64,2) & C.P.light;
            edge=onEdge(w.real,ideal,C.solar.ray(:,:,i));
            independentBad=independentBad+nnz(xor(flag,C.P.valid(:,i)) & ~edge);
            select=flag & C.P.valid(:,i);
            expected=ideal(select,:)+[C.solar.nx(select,i),C.solar.ny(select,i)];
            assert(gap(expected,[C.P.x(select,i),C.P.y(select,i)])<=1e-10);
            assert(all(C.P.x(~C.P.valid(:,i),i)==0 & C.P.y(~C.P.valid(:,i),i)==0));
        end
        assert(max([maxNominal maxExpm])<=1e-12 && independentBad==0);
        msg=sprintf('59.190 tick, OFF esatto, invarianti e 10 raw esatti. ON vs M11.8: versori %.4g, angoli %.4g°, bordo %d; expm %.4g.', ...
            v(1),v(2),v(4),maxExpm);
    end

    function msg=repeat()
        assert(data.rngOk && replay.rngOk && all([B.rngInit B.rngEnd C.rngInit C.rngEnd Cr.rngInit Cr.rngEnd]));
        exact(C.S,Cr.S,'Parametri replica');
        exact(C.solar,Cr.solar,'Sole replica intera');
        exact(C.root,Cr.root,'Uscite replica intera');
        exact(C.gyro,Cr.gyro,'Gyro replica');
        exact(C.M,Cr.M,'Magnetometro replica');
        exact(C.P.light,replay.light,'Flag luce replay');
        exact(C.solar.nx,replay.solar.nx,'Raw replay X');
        exact(C.solar.ny,replay.solar.ny,'Raw replay Y');
        exact(C.solar.ideal,replay.solar.ideal,'Flag ottici replay');
        exact(C.solar.valid,replay.solar.valid,'Flag campionati replay');
        v=optics(C.solar,replay.solar);
        nom=gap(C.solar.nominal,replay.solar.nominal);
        time=max([gap(C.solar.time,replay.solar.time),gap(C.solar.bodyTime,replay.solar.bodyTime),gap(t,replay.lightTime)]);
        assert(max([v(1) nom])<=1e-12 && v(2)<=1e-10 && time<=tol);
        msg=sprintf('Replay Δt %.4g s, nominale %.4g, reale %.4g, angoli %.4g°; flag, raw, replica esatti, RNG invariato.', ...
            time,nom,v(1),v(2));
    end

    function msg=engineering()
        exact(oldC.P.light,C.P.light,'Luce missione');
        light=C.P.light;
        assert(nnz(light)==38736 && all(any(C.P.valid(light,:),2)));
        assert(~any(C.P.valid(~light,:),'all') && all(C.P.x(~light,:)==0,'all') && all(C.P.y(~light,:)==0,'all'));
        counts=[sum(B.P.valid);sum(C.P.valid);sum(B.P.valid & ~C.P.valid);sum(C.P.valid & ~B.P.valid)];
        oldCounts=[sum(oldB.P.valid);sum(oldC.P.valid);sum(oldB.P.valid & ~oldC.P.valid);sum(oldC.P.valid & ~oldB.P.valid)];
        exact(counts,oldCounts,'Conteggi SSR OFF/ON');
        assert(counts(3,2)==51 && all(C.P.valid(B.P.valid(:,2) & ~C.P.valid(:,2),4)));
        p95=[statistics(oldC);statistics(C)];
        delta=gap(p95(1,[2 4]),p95(2,[2 4]));
        assert(delta<=1e-10);
        result=array2table([counts;p95],'RowNames',{'validi OFF','validi ON','persi','acquisiti','P95 M11.8','P95 nuovo'}, ...
            'VariableNames',cellstr(compose("SS%d",1:5)));
        writetable(result,fullfile(output,'engineering.tsv'),'WriteRowNames',true,'FileType','text','Delimiter','\t');
        msg=sprintf('38.736 tick in luce coperti, 20.454 in ombra; SS2 perde 51 tick coperti da SS4; P95 %.9f° / %.9f°, Δ %.4g°.', ...
            p95(2,2),p95(2,4),delta);
    end
end

function q=project(body,A,e,M)
skew=[0 -e(3) e(2);e(3) 0 -e(1);-e(2) e(1) 0];
q.nominal=body*A';
q.real=body*(expm(-skew)*A)';
q.composed=body*(M*A)';
q.sequential=q.nominal*M';
end

function edge=onEdge(ray,angles,another)
edge=any(abs(abs(angles)-64)<=1e-8,2) | abs(ray(:,3))<=1e-12;
other=atan2d(another(:,1:2),another(:,3));
edge=edge | any(abs(abs(other)-64)<=1e-8,2) | abs(another(:,3))<=1e-12;
end

function v=optics(a,b)
v=[gap(a.ray,b.ray),0,0,0];
for i=1:5
    angles=atan2d(a.ray(:,1:2,i),a.ray(:,3,i));
    edge=onEdge(a.ray(:,:,i),angles,b.ray(:,:,i));
    bad=xor(a.ideal(:,i),b.ideal(:,i)) | xor(a.valid(:,i),b.valid(:,i));
    opt=a.ideal(:,i) & b.ideal(:,i);
    elec=a.valid(:,i) & b.valid(:,i);
    v(2)=max([v(2),gap(a.ix(opt,i),b.ix(opt,i)),gap(a.iy(opt,i),b.iy(opt,i)), ...
        gap(a.x(elec,i),b.x(elec,i)),gap(a.y(elec,i),b.y(elec,i))]);
    v(3)=v(3)+nnz(bad & ~edge);
    v(4)=v(4)+nnz(bad & edge);
end
end

function p95=statistics(x)
p95=nan(1,5);
for i=1:5
    v=x.P.valid(:,i);
    if nnz(v)>1
        q=[tand(x.P.x(v,i)),tand(x.P.y(v,i)),ones(nnz(v),1)];
        guess=(q./vecnorm(q,2,2))*x.S.Sun.A_SB(:,:,i);
        truth=x.solar.body(v,:);
        angle=sort(atan2d(vecnorm(cross(truth,guess,2),2,2),dot(truth,guess,2)));
        p95(i)=interp1(1:numel(angle),angle,1+(numel(angle)-1)*.95);
    end
end
end

function x=sample(s)
n=numel(s.t);
if isvector(s.v)
    x=s.v(:);
elseif size(s.v,1)==n
    x=reshape(s.v,n,[]);
else
    x=reshape(s.v,[],n).';
end
end

function d=gap(a,b)
assert(isequal(size(a),size(b)));
d=max([0;abs(double(a(:))-double(b(:)))]);
end

function exact(a,b,label)
assert(strcmp(class(a),class(b)) && isequal(size(a),size(b)),'Tipo o forma: %s.',label);
if isnumeric(a)
    assert(isequal(typecast(a(:),'uint8'),typecast(b(:),'uint8')),'Dati bit per bit: %s.',label);
elseif isstruct(a)
    fields=fieldnames(a);
    assert(isequal(sort(fields),sort(fieldnames(b))),'Campi: %s.',label);
    for j=1:numel(a)
        for k=1:numel(fields)
            key=fields{k};
            exact(a(j).(key),b(j).(key),[label ' ' key]);
        end
    end
elseif iscell(a)
    for k=1:numel(a)
        exact(a{k},b{k},sprintf('%s %d',label,k));
    end
else
    assert(isequal(a,b),'Dati: %s.',label);
end
end
