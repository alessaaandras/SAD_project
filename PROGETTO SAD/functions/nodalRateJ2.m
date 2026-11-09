function rate = nodalRateJ2(iDeg,RAAN,u0,a,vc,mu,RE,J2,options)

[r0,v0] = circularStateECI( ...
    a,vc,deg2rad(iDeg),RAAN,u0);

y0 = [r0;v0];
tspan = linspace(0,10*86400,1500);

[t,Y] = ode113( ...
    @(t,y) twoBodyJ2(t,y,mu,RE,J2), ...
    tspan,y0,options);

h = cross(Y(:,1:3),Y(:,4:6),2);

RAAN = rad2deg(unwrap(atan2( ...
    h(:,1),-h(:,2))));

p = polyfit(t/86400,RAAN,1);

rate = p(1);

end
