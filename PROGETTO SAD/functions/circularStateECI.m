function [r0,v0] = circularStateECI(a,vc,i,RAAN,u0)

rOrb = a*[cos(u0);sin(u0);0];
vOrb = vc*[-sin(u0);cos(u0);0];

R3 = [cos(RAAN) -sin(RAAN) 0;
    sin(RAAN)  cos(RAAN) 0;
    0          0         1];

R1 = [1 0       0;
    0 cos(i) -sin(i);
    0 sin(i)  cos(i)];

Q = R3*R1;

r0 = Q*rOrb;
v0 = Q*vOrb;

end
