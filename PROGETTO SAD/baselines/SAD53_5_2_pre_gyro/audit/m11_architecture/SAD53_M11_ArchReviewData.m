function SAD53_M11_ArchReviewData(final,output)
% Review subset from the full diagnostic MATs stored in the workspace.
B=load(fullfile(final,'B','B.mat'),'P','solar','S');
C=load(fullfile(final,'C','C.mat'),'P','solar','S');
early=load(fullfile(final,'replay.mat'),'solar');
tick=C.P.t;
light=C.P.light;
body=C.solar.body;
sunN=C.P.sun;
A_BN=C.P.C;
sun=C.S.Sun;
off=rmfield(B.solar,{'body','bodyTime','time','ray','nominal','t','nx','ny'});
on=rmfield(C.solar,{'body','bodyTime','time','t'});
rr=early.solar;
replayMax=[max(abs(rr.nominal-on.nominal),[],'all'),max(abs(rr.ray-on.ray),[],'all'), ...
    max(abs([rr.ix-on.ix,rr.iy-on.iy,rr.x-on.x,rr.y-on.y]),[],'all'), ...
    nnz(xor(rr.valid,on.valid))];
save(output,'tick','light','body','sunN','A_BN','sun','off','on','replayMax','-v7.3');
end
