% This function was built to obtain the cartesian state vector at initial
% time in ECI coordinates, starting from keplerian parameters
function [r0,v0] = circularStateECI(a,vc,i,RAAN,u0)

%position and velocity in the orbital plane
rOrb = a*[cos(u0);sin(u0);0];
vOrb = vc*[-sin(u0);cos(u0);0];

% With u measured from the ascending node, u0=0 is the ascending node.
% For the inclined orbit used here, u0=pi is the descending node.
R3 = [cos(RAAN) -sin(RAAN) 0;
    sin(RAAN)  cos(RAAN) 0;
    0          0         1];
% The matrix R2(which would produce a rotation of small_omega, perigee
% anomaly) is not present because we chose a circular orbit, so e=0 and
% there isn't a perigee, so we assume w=0
R1 = [1 0       0;
    0 cos(i) -sin(i);
    0 sin(i)  cos(i)];

Q = R3*R1;

r0 = Q*rOrb;
v0 = Q*vOrb;

end
