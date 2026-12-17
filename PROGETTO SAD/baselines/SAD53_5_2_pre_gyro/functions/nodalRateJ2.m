% This function finds RAAN's mean precession velocity because of
% pertrbation J2. Its aim is to verufy the condition of SSO and, together
% with fzero determine the inclination of the orbit allowing to have the
% desired recession
function rate = nodalRateJ2(iDeg,RAAN,u0,a,vc,mu,RE,J2,options)

% Find the initial state 
[r0,v0] = circularStateECI( ...
    a,vc,deg2rad(iDeg),RAAN,u0);

y0 = [r0;v0];
tspan = linspace(0,10*86400,1500);

% propagate the orbit, so find r, v at every instant  for 10 days 
[t,Y] = ode113( ...
    @(t,y) twoBodyJ2(t,y,mu,RE,J2), ...
    tspan,y0,options);

% evaluate angular momentum h
h = cross(Y(:,1:3),Y(:,4:6),2);

% find the RAAN and the fucntion unwarp allows to delete artificial jumpsd
% of 360, allowing to observe a continous evolution of the RAAN
RAAN = rad2deg(unwrap(atan2( ...
    h(:,1),-h(:,2))));
 
% Calculate the mean precession speed
%polyfit approximate the RAAN to a straight line:
%omega(t)=omega0+omega_dot*t, so the angular coefficient p(1) is the
%precession mean speed 
p = polyfit(t/86400,RAAN,1);

rate = p(1);

end

% In the main script we have
% Numerical inclination: J2 propagation
%Matlab looks for the RAAN such that omega_dot=omega_dot_SSO
% rateFunction = @(iDeg) nodalRateJ2(iDeg, RAAN, u0, a, vc, mu, RE, J2, options);

% iDeg = fzero(@(iDeg) rateFunction(iDeg)-rateSSO, [98.0 98.2]);

% i = deg2rad(iDeg);
