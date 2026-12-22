function SAD53_M11_GlobalReviewData(runtime,output)
% Portable series audit and compact input for independent solar review.
[~,~,endianness]=computer;
T=table('Size',[0 5], 'VariableTypes',{'string','string','string','string','string'}, ...
    'VariableNames',{'Caso','Serie','Classe','Forma','SHA256_LE'});
for mode=["A","B","C","Cr"]
    S=load(fullfile(runtime,mode,mode+".mat"),'P','gyro','gyroTime','M','solar','mission','root','S');
    for group=["P","gyro","gyroTime","M","solar","mission","S"]
        add(mode,group,S.(group));
    end
    for j=1:numel(S.root)
        add(mode,"root."+j,S.root{j});
    end
    if mode=="B"
        off=opticalObservations(S.solar);
    elseif mode=="C"
        on=opticalObservations(S.solar);
        body=S.solar.body;
        sunN=S.P.sun;
        dcmBN=S.P.C;
        light=S.P.light;
        t=S.P.t;
        noiseX=S.solar.nx;
        noiseY=S.solar.ny;
        solarConfig=S.S.Sun;
    end
end
data=load(fullfile(runtime,'replay.mat'),'solar','light','lightTime');
add("Banco","solar",data.solar);
add("Banco","light",data.light);
add("Banco","lightTime",data.lightTime);
replay=opticalObservations(data.solar);
lines=readlines(fullfile(runtime,'pre','comparators.sha256'));
paths=extractAfter(lines(strlength(lines)>0),66);
for k=1:numel(paths)
    file=paths(k);
    if endsWith(file,"nominal.mat")
        S=load(file,'P');
        add("M8.1","P",S.P);
    elseif contains(file,'m9-gyro-integration') && endsWith(file,"gyro-comparison.mat")
        S=load(file,'gyro');
        add("M9","gyro",S.gyro);
    elseif contains(file,'m9-gyro-integration') && endsWith(file,"nonregression.mat")
        S=load(file,'P');
        add("M9","P",S.P);
    elseif endsWith(file,"magnetometer.mat")
        S=load(file,'M');
        add("M10.3","M",S.M);
    elseif contains(file,'m10.3') && endsWith(file,"nonregression.mat")
        S=load(file,'omega','P');
        add("M10.3","P",S.P);
        add("M10.3","gyro",S.omega);
    end
end
writetable(T,fullfile(output,'series-sha256.tsv'),'FileType','text','Delimiter','\t');
save(fullfile(output,'solar-review.mat'),'off','on','replay','body','sunN','dcmBN','light','t', ...
    'noiseX','noiseY','solarConfig','-v7.3');

    function add(label,key,value)
        if isstruct(value)
            for name=reshape(fieldnames(value),1,[])
                add(label,key+"."+name{1},value.(name{1}));
            end
        elseif isnumeric(value) || islogical(value)
            % Native byte sequence is little endian on the certified Mac.
            if islogical(value)
                bytes=uint8(value(:));
            else
                if endianness=='B'
                    value=swapbytes(value);
                end
                bytes=typecast(value(:),'uint8');
            end
            md=java.security.MessageDigest.getInstance('SHA-256');
            if ~isempty(bytes)
                md.update(typecast(bytes,'int8'));
            end
            digest=lower(reshape(dec2hex(typecast(md.digest(),'uint8'),2).',1,[]));
            T(end+1,:)={label,key,string(class(value)),string(mat2str(size(value))),string(digest)}; %#ok<AGROW>
        end
    end
end

function data=opticalObservations(solar)
data=rmfield(solar,{'body','bodyTime','time','t','nx','ny'});
end
