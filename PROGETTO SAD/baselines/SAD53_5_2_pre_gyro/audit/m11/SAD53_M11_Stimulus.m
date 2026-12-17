function f = SAD53_M11_Stimulus(nominal)
% Each ray dwells 0.2 s, changing 0.03 s after the preceding 10 Hz tick.
% Exact edge cases are labelled separately from off-edge acceptance.
pairs = [0 0; 10 5; -15 -20; 63.8 0; 64.2 0; -63.8 0; -64.2 0; ...
    0 63.8; 0 64.2; 0 -63.8; 0 -64.2; 63.85 52; -63.85 52; ...
    63.85 -52; -63.85 -52; 64 0; -64 0; 0 64; 0 -64; 64 64; ...
    64 -64; -64 64; -64 -64; 0 0; 0 0; 0 0];
n = size(pairs,1);
rays = zeros(3,n*5);
for sensor = 1:5
    q = [tand(pairs) ones(n,1)]';
    q(:,24) = [0;0;-1];
    ids = (sensor-1)*n+(1:n);
    rays(:,ids) = nominal(:,:,sensor)'*(q./vecnorm(q));
end
index = max(1,floor(((0:20*size(rays,2))'-3)/20)+1);
f.body = rays(:,index)';
f.local = mod(index-1,n)+1;
f.target = floor((index-1)/n)+1;
f.light = f.local~=25;
f.stop = (numel(index)-1)/100;
end
