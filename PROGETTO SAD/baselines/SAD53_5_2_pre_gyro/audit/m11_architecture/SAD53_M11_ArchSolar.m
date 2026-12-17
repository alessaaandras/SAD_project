function solar=SAD53_M11_ArchSolar(folder,t,out)
% Reuse the M11.8 electrical probes; Product1 is now nominal.
if nargin==1
    SAD53_M11_GlobalSolar(folder);
    for i=1:5
        opt=sprintf('%s/SunSensor_%d',folder,i);
        assert(getSimulinkBlockHandle([opt '/Misalignment'])~=-1);
        rv_log(opt,'Misalignment/1',sprintf('H_real_%d',i));
    end
    return
end
solar=SAD53_M11_GlobalSolar(folder,t,out);
solar.nominal=solar.ray;
for i=1:5
    log=out.get(sprintf('H_real_%d',i));
    assert(isequal(log.Time(:),solar.time(:,1,i)));
    if log.IsTimeFirst
        solar.ray(:,:,i)=reshape(log.Data,numel(t),3);
    else
        solar.ray(:,:,i)=reshape(log.Data,3,numel(t)).';
    end
end
end
