%% LAB 7 - TASK 1

mu = 3.986004418e14;  % m^3/s^2
Re = 6378.137e3;      % m
H = 400e3;            % m (example)

R = Re + H;

Ix=0.06;
Iy=0.08;
Iz=0.04;
I=diag([Ix;Iy;Iz]);
Iinv=inv(I);
n = sqrt(mu/R^3);
T = 2*pi/n;
A0=eye(3);


wx0=1e-6;
wy0=1e-6;
wz0=n;
w0=[wx0,wy0,wz0];

kGG=3*n^2;

%orbital parameters
a=7000e3;
e=0.1;
inc=deg2rad(30);
n_orb=sqrt(mu/a^3);
theta0=0;
Torb=2*pi/n_orb

T_sun = 365.25*24*3600;
n_sun = 2*pi/T_sun;
eps_sun = deg2rad(23.45);
r_sun = 1.496e11; % m

%% Task 2
Fe = 1358;
c = 299792458;
P = Fe/c;
wE=7.2921159e-5;

%% TASK 4
g10 = -29404.8;
g11 = -1450.9;
h11 = 4652.5;

H0 = sqrt(g10^2 + g11^2 + h11^2)*1e-9; %we have to convert in nT

