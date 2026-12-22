function solar = SAD53_M11_GlobalSolar(folder,t,out)
% Instrument or collect common optical/electronic signals in memory.
if nargin==1
    for i=1:5
        opt = sprintf('SunSensor_%d',i);
        elec = sprintf('Electronics_%d',i);
        rv_log(folder,'Product1/1',tag(i,1),'-1',[folder '/' opt]);
        for j=1:3
            rv_log(folder,sprintf('%s/%d',opt,j),tag(i,j+1));
            rv_log(folder,sprintf('%s/%d',elec,j),tag(i,j+4));
        end
        for j=1:2
            rv_log(folder,['Measurement_Noise_' char('X'+j-1) '/1'],tag(i,j+7),'-1',[folder '/' elec]);
        end
    end
    return
end
solar = struct('t',t,'ray',zeros(numel(t),3,5),'ideal',false(numel(t),5), ...
    'ix',zeros(numel(t),5),'iy',zeros(numel(t),5), ...
    'valid',false(numel(t),5),'x',zeros(numel(t),5),'y',zeros(numel(t),5), ...
    'nx',zeros(numel(t),5),'ny',zeros(numel(t),5),'time',zeros(numel(t),9,5));
fields = {'ray','ideal','ix','iy','valid','x','y','nx','ny'};
for i=1:5
    for j=1:9
        signal=out.get(tag(i,j));
        time=signal.Time(:);
        assert(numel(time)==numel(t) && all(diff(time)>0) && max(abs(time-t))<=64*eps(t(end)), ...
            'Timestamp %s.',tag(i,j));
        if j==1 && signal.IsTimeFirst
            value=reshape(signal.Data,numel(t),3);
        elseif j==1
            value=reshape(signal.Data,3,numel(t)).';
        else
            value=signal.Data(:);
        end
        assert(size(value,1)==numel(t),'Forma %s.',tag(i,j));
        if ismember(j,[2 5])
            assert(islogical(value),'Flag tipo %s.',tag(i,j));
        else
            assert(isa(value,'double'),'Classe %s.',tag(i,j));
        end
        if j==1
            solar.ray(:,:,i)=value;
        else
            solar.(fields{j})(:,i)=value;
        end
        solar.time(:,j,i)=time;
    end
end
end

function name = tag(i,j)
name = sprintf('m11sun_%d_%d',i,j);
end
