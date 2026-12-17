function results = SAD53_Gyro_Verify(outputDirectory)
% Run the prespecified M9 suite from an isolated session on the saved bench.
arguments
    outputDirectory (1,:) char
end
assert(isfolder(outputDirectory),'Create the diagnostic output directory first.');
root = fileparts(mfilename('fullpath'));
model = 'SAD53_Gyro_Testbench';
assert(~bdIsLoaded(model) && ~bdIsLoaded('SAD53_Gyro'), ...
    'Run the suite in a fresh MATLAB session.');
load_system(fullfile(root,[model '.slx']));
cleanup = onCleanup(@() close_system({model,'SAD53_Gyro'},0)); %#ok<NASGU>
S0 = ideal();
g0 = S0.Gyro;
N = 12500;
results = table(compose("T%02d",(1:14)'),repmat("NOT RUN",14,1),strings(14,1), ...
    'VariableNames',{'ID','Status','Result'});
fprintf('MATLAB %s | Simulink %s | %s\n',version,ver('simulink').Version,computer('arch'));
record(1,@ports);
if results.Status(1) ~= "PASS"
    results.Status(2:end) = "BLOCKED";
    results.Result(2:end) = "T01 did not establish the compiled bench contract";
    writetable(results,fullfile(outputDirectory,'results.tsv'),'FileType','text','Delimiter','\t');
    return
end
record(2,@idealRates);
record(3,@frames);
try
    mc = monteCarlo();
    record(4,@crossAxes);
    record(5,@scale);
    record(6,@initialBias);
catch err
    for id=4:6, fail(id,err); end
end
record(7,@arw);
record(8,@rrw);
record(9,@otherRate);
record(10,@latency);
record(11,@range);
record(12,@quantizer);
record(13,@repeatability);
record(14,@complete);
writetable(results,fullfile(outputDirectory,'results.tsv'),'FileType','text','Delimiter','\t');

    function record(id,test)
        try
            results.Result(id) = test();
            results.Status(id) = "PASS";
            fprintf('%s PASS %s\n',results.ID(id),results.Result(id));
        catch err
            fail(id,err);
        end
    end

    function fail(id,err)
        results.Status(id) = "FAIL";
        results.Result(id) = string(err.message);
        fprintf('%s FAIL %s\n',results.ID(id),getReport(err,'extended','hyperlinks','off'));
    end

    function result = ports()
        set_param(model,'SimulationCommand','update');
        feval(model,[],[],[],'compile');
        term = onCleanup(@() feval(model,[],[],[],'term')); %#ok<NASGU>
        p = get_param([model '/Gyroscope'],'PortHandles');
        h = [p.Inport p.Outport];
        dims = {[2 3 1],[2 3 1],[1 1],[1 1]};
        types = {'double','double','boolean','boolean'};
        for k = 1:numel(h)
            d = get_param(h(k),'CompiledPortDimensions');
            assert(isequal(d(:)',dims{k}) || (k>2 && isequal(d(:)',[2 1 1])), ...
                'Port %d dimensions were %s',k,mat2str(d));
            assert(strcmp(get_param(h(k),'CompiledPortDataType'),types{k}));
            timing = get_param(h(k),'CompiledSampleTime');
            assert(isequal(timing,[g0.Ts 0]),'Port %d has timing %s',k,mat2str(timing));
        end
        for k=1:2
            assert(strcmp(get_param(h(k),'CompiledPortUnit'),'rad/s'));
        end
        result = "4 ports at [0.1 0]; double [3 1] rad/s in/out, 2 scalar boolean outputs";
    end

    function s = runCase(S,u,halfInput)
        if nargin<3, halfInput=false; end
        T = S.Gyro.Ts;
        dt = T;
        if halfInput, dt = T/2; end
        times = (0:size(u,1)-1)'*dt;
        fixture = struct('time',times,'signals',struct( ...
            'values',reshape(u',3,1,[]),'dimensions',[3 1]));
        in = Simulink.SimulationInput(model);
        in = in.setVariable('Sensors',S,'Workspace',model);
        in = in.setVariable('GyroStimulus',fixture,'Workspace',model);
        in = in.setModelParameter('StopTime',num2str(times(end),17));
        out = sim(in);
        fields = {'sample','sensitive','scaled','arw','rrw','bias','raw','measurement','inRange','available'};
        signalNames = {'omega_B sampled','sensitive','scaled','n_ARW','b_dot','b', ...
            'raw','measurement','inRange','available'};
        for k=1:numel(fields)
            ts = out.logsout.getElement(signalNames{k}).Values;
            s.(fields{k})=rows(ts);
            assert(all(isfinite(s.(fields{k})),'all'));
            if k==1, s.time=ts.Time; end
            assert(isequal(s.time,ts.Time),'Logging times differ for %s.',fields{k});
        end
        s.held=rows(out.halfTick);
        s.halfTime=out.halfTick.Time;
    end

    function result = idealRates()
        u = [zeros(1,3); eye(3); -eye(3); .12 -.23 .34];
        s = runCase(S0,u);
        result = sprintf('max error %.3g rad/s',near(s.measurement,u));
    end

    function result = frames()
        u = [eye(3); -eye(3); .2 -.3 .5];
        R = [0 -1 0;1 0 0;0 0 1];
        err = 0; ratio = 0;
        for axis=1:3
            q=zeros(3,1); q(axis)=1;
            K=cross(repmat(q,1,3),eye(3));
            for angle=[.1 1 5]*1e-3
                S=ideal(A_SB=R,Theta=q*angle);
                s=runCase(S,u);
                base=(R*u')';
                ref=base+angle*cross(base,repmat(q',size(u,1),1),2);
                err=max(err,near(s.measurement,ref));
                exact=(expm(-angle*K)*base')';
                e=max(vecnorm(s.measurement-exact,2,2));
                ratio=max(ratio,e/(angle^2*max(vecnorm(base,2,2))));
                assert(ratio<=.51);
            end
        end
        result=sprintf('9 frame scenarios; max linear error %.3g; max exact-error ratio %.6g',err,ratio);
    end

    function result = crossAxes()
        e=[20;-40;70]*1e-6; sfx=[.002;-.003;.004];
        u=[eye(3);-eye(3)]; R=[0 -1 0;1 0 0;0 0 1];
        S=ideal(A_SB=R,Nonorthogonality=e,Scale=sfx, ...
            EnableNonorthogonality=true,EnableScale=true);
        s=runCase(S,u);
        w=(R*u')';
        ref=[w(:,1),w(:,2)+e(1)*w(:,1),w(:,3)+e(2)*w(:,1)+e(3)*w(:,2)];
        err=near(s.measurement,ref.*(1+sfx'));
        assert(max(abs(mc.orth),[],'all')<=g0.NonorthogonalityBound);
        stats=fixedStats(mc.orth,g0.NonorthogonalityBound/sqrt(3),.06);
        p=.2; expected=size(mc.orth,1)*p;
        for ax=1:3
            h=histcounts(mc.orth(:,ax),linspace(-g0.NonorthogonalityBound,g0.NonorthogonalityBound,6));
            assert(all(abs(h-expected)<=4*sqrt(expected*(1-p))));
        end
        r=corrcoef([mc.orth mc.scale mc.bias]);
        mask=kron(~eye(3),ones(3))~=0;
        c=max(abs(r(mask)));
        assert(c<=.06);
        result=sprintf('max error %.3g; bound max %.5g rad; %s; cross-family corr %.4f', ...
            err,max(abs(mc.orth),[],'all'),stats,c);
    end

    function result = scale()
        f=[.002;-.003;.004];
        u=[eye(3);-eye(3);eye(3)];
        S=ideal(EnableScale=true,Scale=f);
        s=runCase(S,u);
        err=near(s.measurement,u.*(1+f'));
        assert(isequal(s.measurement(1:3,:),s.measurement(7:9,:)));
        result=sprintf('max error %.3g, constant gain; %s',err,fixedStats(mc.scale,g0.ScaleSigma,.06));
    end

    function result = initialBias()
        b=[1;-2;3]*1e-6;
        s=runCase(ideal(EnableBias=true,Bias0=b),zeros(8,3));
        err=near(s.measurement,repmat(b',8,1));
        assert(all(s.rrw==0,'all') && isequal(s.measurement,s.bias));
        z=runCase(S0,zeros(8,3));
        assert(all(z.measurement==0,'all'));
        result=sprintf('max error %.3g; %s',err,fixedStats(mc.bias,g0.BiasSigma,.06));
    end

    function result = arw()
        [result,~]=noiseAt(g0.Ts,true);
    end

    function result = rrw()
        [result,~]=noiseAt(g0.Ts,false);
        s=runCase(S0,zeros(10,3));
        assert(all(s.rrw==0,'all') && all(s.bias==0,'all'));
    end

    function result = otherRate()
        T=.25;
        [a,s]=noiseAt(T,true); r=noiseAt(T,false);
        holdCheck(s,T);
        halfStimulus=[repmat([0 0 0;1 2 3],8,1); zeros(1,3)];
        for T=[g0.Ts T]
            pulse=runCase(ideal(Ts=T),halfStimulus,true);
            assert(all(pulse.measurement==0,'all'));
            holdCheck(pulse,T);
        end
        result=sprintf('0.25 s ARW %s | RRW %s | exact half-tick hold at both rates',a,r);
    end

    function [result,s] = noiseAt(T,white)
        b0=[1;-2;3]*1e-6;
        S=ideal(Ts=T,ARW=white,RRW=~white,EnableBias=~white,Bias0=b0);
        s=runCase(S,zeros(N+1,3));
        holdCheck(s,T);
        if white
            data=s.measurement(1:N,:);
            sigma=g0.ARWReference/sqrt(T);
            arwStats=fixedStats(data,sigma,.05);
            innovation=data*T;
            q=g0.ARWReference^2*T;
        else
            assert(isequal(s.bias(1,:),b0'));
            data=diff(s.bias)/sqrt(T);
            sigma=g0.RRWReference;
            arwStats=sprintf('std rel %.5f',max(abs(std(data)/sigma-1)));
            assert(max(abs(std(data)/sigma-1))<=.05,arwStats);
            near(data,s.rrw(1:N,:)*sqrt(T));
            innovation=diff(s.bias);
            q=g0.RRWReference^2*T;
        end
        ratio=varianceGrowth(innovation,q);
        seed=S.Gyro.Seeds;
        save(fullfile(outputDirectory,sprintf('noise-%g-%s.mat',T,char(string(white)))), ...
            'data','innovation','q','ratio','seed','T','sigma','white');
        result=sprintf('%s; variance/theory %.4f–%.4f',arwStats,min(ratio,[],'all'),max(ratio,[],'all'));
    end

    function result = latency()
        u=zeros(17,3); u(2,1)=2; u(8:end,2)=.2;
        offset=[.01;-.02;.03];
        for d=[0 1 2 5]
            s=runCase(ideal(Delay=d,EnableBias=true,Bias0=offset),u);
            [y,r,v]=delayReference(u+offset',all(abs(u)<=g0.Range,2),d);
            assert(isequal(s.measurement,y) && isequal(s.inRange,r) && isequal(s.available,v));
        end
        result="0, 1, 2, 5 ticks; impulse, step and bias delayed together; exact flags and zero tick error";
    end

    function result = range()
        u=zeros(1,3);
        for ax=1:3
            for sign=[-1 1]
                for frac=[.99 1 1.01 0]
                    row=zeros(1,3); row(ax)=sign*frac*g0.Range;
                    u(end+1,:)=row; %#ok<AGROW>
                end
            end
        end
        u=[u;zeros(2,3)];
        S=ideal(Delay=2,EnableScale=true,Scale=.01*ones(3,1));
        s=runCase(S,u);
        [y,r,v]=delayReference(u*1.01,all(abs(u)<=g0.Range,2),2);
        err=near(s.measurement,y);
        assert(isequal(s.inRange,r) && isequal(s.available,v));
        assert(max(abs(s.measurement),[],'all')>g0.Range);
        result=sprintf('24 edge/return cases, 2 tick delay; max error %.3g; extrapolation preserved',err);
    end

    function result = quantizer()
        u=[-.625 -.375 -.124;-.125 0 .125;.126 .375 .625];
        z=runCase(S0,u);
        assert(isequal(z.measurement,u));
        s=runCase(ideal(Quantize=true,QuantizationStep=.25),u);
        err=near(s.measurement,.25*round(u/.25));
        for value={[],0,-1,Inf,NaN,[1 2]}
            rejected=false;
            try
                SAD53_Gyro_Init(Quantize=true,QuantizationStep=value{1});
            catch ex
                rejected=startsWith(ex.identifier,'MATLAB:');
            end
            assert(rejected,'An invalid quantization step was accepted.');
        end
        result=sprintf('bypass exact; half levels and neighbors max error %.3g; 6 invalid steps rejected',err);
    end

    function result = repeatability()
        state=rng;
        S=SAD53_Gyro_Init();
        assert(isequal(state,rng));
        u=zeros(256,3);
        x=runCase(S,u); y=runCase(S,u);
        assert(isequal(x,y),'Same seeds produced different sequences.');
        different=SAD53_Gyro_Init(Seeds=S.Gyro.Seeds+1000);
        z=runCase(different,u);
        for k=1:3
            assert(~isequal(x.arw(:,k),z.arw(:,k)) && ~isequal(x.rrw(:,k),z.rrw(:,k)));
        end
        assert(isequal(state,rng),'Initialization and/or simulation changed the global RNG.');
        result="all logged sequences bit-identical with same seeds; distinct streams with new seeds; global RNG unchanged";
    end

    function result = complete()
        S=SAD53_Gyro_Init(); g=S.Gyro;
        t=(0:59189)'*g.Ts;
        u=[.01*sin(t/70) .008*cos(t/90) .006*sin(t/110+.5)];
        s=runCase(S,u);
        assert(all(g.Theta==0));
        frame=(g.A_SB*u')';
        e=g.e; dd=g.s;
        v=[frame(:,1),frame(:,2)+e(1)*frame(:,1), ...
            frame(:,3)+e(2)*frame(:,1)+e(3)*frame(:,2)];
        scaled=v+v.*dd';
        bias=[g.b0';g.b0'+g.Ts*cumsum(s.rrw(1:end-1,:),1)];
        y=scaled+bias+s.arw;
        err=max([near(s.sample,u),near(s.sensitive,v),near(s.scaled,scaled),near(s.bias,bias), ...
            near(s.raw,y),near(s.measurement,y)]);
        assert(isequal(size(s.measurement),[59190 3]));
        assert(all(s.available) && isequal(s.inRange,all(abs(v)<=g.Range,2)));
        holdCheck(s,g.Ts);
        c=corrcoef([s.arw s.rrw]);
        assert(max(abs(c(1:3,4:6)),[],'all')<=.05);
        save(fullfile(outputDirectory,'nominal.mat'),'s','S','u','v','scaled','bias','y');
        save(fullfile(outputDirectory,'initialization-ensemble.mat'),'mc');
        plotNominal(outputDirectory,s,u,v,g.b0);
        labels=["sensitive_minus_ideal";"scale";"ARW";"initial_bias";"RRW";"total"];
        contributions={v-u, s.scaled-v, s.arw, g.b0', s.bias-g.b0', s.measurement-u};
        rms=zeros(numel(labels),3);
        for k=1:numel(labels), rms(k,:)=sqrt(mean(contributions{k}.^2,1)); end
        writetable(table(labels,rms(:,1),rms(:,2),rms(:,3), ...
            'VariableNames',{'Contribution','X_rad_s','Y_rad_s','Z_rad_s'}), ...
            fullfile(outputDirectory,'nominal-rms.tsv'),'FileType','text','Delimiter','\t');
        result=sprintf('%d ticks, t=%.1f s; max equation error %.3g rad/s; RMS err axes %s rad/s', ...
            numel(t),t(end),err,mat2str(sqrt(mean((s.measurement-u).^2)),5));
    end
end

function S = ideal(options)
arguments
    options.Ts = .1
    options.Delay = 0
    options.A_SB = eye(3)
    options.Theta = zeros(3,1)
    options.Bias0 = []
    options.Scale = []
    options.Nonorthogonality = []
    options.ARW = false
    options.RRW = false
    options.EnableBias = false
    options.EnableScale = false
    options.EnableNonorthogonality = false
    options.Quantize = false
    options.QuantizationStep = []
end
args=namedargs2cell(options);
S=SAD53_Gyro_Init(args{:});
end

function x = rows(ts)
if ts.IsTimeFirst
    x=reshape(ts.Data,numel(ts.Time),[]);
else
    x=reshape(ts.Data,[],numel(ts.Time))';
end
end

function err = near(actual,ref)
assert(isequal(size(actual),size(ref)), ...
    'Size %s differs from reference %s.',mat2str(size(actual)),mat2str(size(ref)));
err=max(abs(actual-ref),[],'all');
assert(err<=1e-12*max(1,max(abs(ref),[],'all')),'Maximum error %.17g',err);
end

function holdCheck(s,T)
n=numel(s.time);
limit=64*eps(max(1,(n-1)*T));
assert(max(abs(s.time(:)-(0:n-1)'*T))<=limit);
assert(numel(s.halfTime)==2*n-1);
assert(max(abs(s.halfTime(:)-(0:2*n-2)'*T/2))<=limit);
assert(isequal(s.held,s.measurement(ceil((1:2*n-1)'/2),:)), ...
    'Output is not held exactly between sensor ticks.');
end

function mc = monteCarlo()
N=4000;
mc.orth=zeros(N,3); mc.scale=zeros(N,3); mc.bias=zeros(N,3);
mc.seeds=(1:N)'+[10000 20000 30000 40000 50000 60000 70000 80000 90000];
for k=1:N
    S=SAD53_Gyro_Init(Seeds=mc.seeds(k,:));
    mc.orth(k,:)=S.Gyro.e';
    mc.scale(k,:)=S.Gyro.s';
    mc.bias(k,:)=S.Gyro.b0';
end
end

function result = fixedStats(a,sigma,maxCorr)
q=max(abs(mean(a)))/(sigma/sqrt(size(a,1)));
dev=max(abs(std(a)/sigma-1));
c=corrcoef(a); c=max(abs(c(~eye(size(c)))));
result=sprintf('max mean %.3f SE, std rel %.5f, corr %.4f',q,dev,c);
assert(q<=4 && dev<=.05 && c<=maxCorr,result);
end

function ratios = varianceGrowth(innovation,q)
L=125; R=100;
assert(isequal(size(innovation),[R*L 3]));
blocks=cumsum(reshape(innovation,L,R,3),1);
h=[25 75 125]';
ratios=reshape(var(blocks(h,:,:),0,2),3,3)./(q*h);
limits=2*gammaincinv([.0005 .9995],(R-1)/2)/(R-1);
assert(all(ratios>=limits(1) & ratios<=limits(2),'all'), ...
    'Variance/theory outside intervals, ratios %s.',mat2str(ratios,6));
end

function [y,r,v] = delayReference(raw,ranges,d)
n=size(raw,1);
y=[zeros(d,3);raw(1:n-d,:)];
r=[false(d,1);ranges(1:n-d,:)];
v=[false(d,1);true(n-d,1)];
end

function plotNominal(outputDirectory,s,u,v,b0)
fig=figure('Visible','off','Position',[100 100 1050 920]);
clean=onCleanup(@() close(fig)); %#ok<NASGU>
tiledlayout(fig,4,2,'TileSpacing','compact','Padding','compact');
values={s.measurement, v-u, s.scaled-v, s.arw, ...
    repmat(b0',numel(s.time),1), s.bias-b0', s.measurement-u};
labels={'Misura completa','Non ortogonalità nominale','Errore di scala', ...
    'ARW sul rate','Bias iniziale','Deriva RRW','Scarto complessivo dal rate ideale'};
for k=1:numel(values)
    nexttile;
    plot(s.time,values{k});
    title(labels{k}); xlabel('Tempo [s]'); ylabel('Rate [rad/s]');
    grid on;
    if k==1, legend('x','y','z','Location','best'); end
end
exportgraphics(fig,fullfile(outputDirectory,'m9-contributi.png'),'Resolution',150);
end
