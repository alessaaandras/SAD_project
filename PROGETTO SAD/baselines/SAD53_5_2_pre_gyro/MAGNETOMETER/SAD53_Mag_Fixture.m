function orbit = SAD53_Mag_Fixture(base, sampleTimes)
% Offline candidate J2/IGRF14 case using the current mission convention.
% A supplied grid allows direct comparison to historical times.
arguments
    base (1,:) char
    sampleTimes (:,1) double = zeros(0,1)
end
initialPath = path;
cleanup = onCleanup(@() path(initialPath)); %#ok<NASGU>
functions = fullfile(base,'functions');
magFunctions = fullfile(functions,'m_mag_functions');
addpath(functions,magFunctions);
for name = {'nodalRateJ2','twoBodyJ2','circularStateECI'}
    assert(isequal(which(name{1},'-all'),{fullfile(functions,[name{1} '.m'])}));
end
for name = {'SAD53_GMST','SAD53_readIGRF14','MagneticField_perturbation'}
    assert(isequal(which(name{1},'-all'),{fullfile(magFunctions,[name{1} '.m'])}));
end

mu = 398600.4418; RE = 6378.137; J2 = 1.08263e-3;
a = RE + 694;
period = 2*pi*sqrt(a^3/mu);
raan = deg2rad(157.5);
u0 = pi;
vc = sqrt(mu/a);
options = odeset('RelTol',1e-12,'AbsTol',1e-12);
rate = @(i) nodalRateJ2(i,raan,u0,a,vc,mu,RE,J2,options) - 360/365.2422;
iDeg = fzero(rate,[98 98.2]);
[r0,v0] = circularStateECI(a,vc,deg2rad(iDeg),raan,u0);
if isempty(sampleTimes)
    sampleTimes = linspace(0,2*period,2401)';
end
assert(numel(sampleTimes)>=2 && sampleTimes(1)==0 && all(diff(sampleTimes)>0));
[t,y] = ode113(@(t,y) twoBodyJ2(t,y,mu,RE,J2),sampleTimes,[r0;v0],options);

epoch = datetime(2027,3,20,20,25,0,'TimeZone','UTC');
yearDecimal = 2027 + seconds(epoch-datetime(2027,1,1,'TimeZone','UTC'))/(365*86400);
[g,h] = SAD53_readIGRF14(fullfile(base,'igrf14coeffs.txt'),yearDecimal);
theta = SAD53_GMST(epoch);
B_nT = zeros(numel(t),3);
for k = 1:numel(t)
    B_nT(k,:) = MagneticField_perturbation(y(k,1:3)'*1000,t(k),g,h,theta)';
end
orbit = struct('t_s',t,'B_N_T',B_nT*1e-9,'r_N_km',y(:,1:3),'v_N_km_s',y(:,4:6), ...
    'period_s',period,'epoch_UTC',epoch,'decimalYear',yearDecimal,'GMST_rad',theta, ...
    'inclination_deg',iDeg,'RAAN_rad',raan,'u0_rad',u0,'r0_N_km',r0,'v0_N_km_s',v0);
end
