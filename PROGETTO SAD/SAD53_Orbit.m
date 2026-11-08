
%% SAD-53 | ORBIT
clear; clc; close all;

%% 1. Constants and orbital parameters

mu = 398600.4418;       % Earth gravitational parameter [km^3/s^2]
RE = 6378.137;          % Earth equatorial radius [km]
J2 = 1.08263e-3;

t0 = datetime(2027,3,20,20,25,0,'TimeZone','UTC');

h = 694;                % Nominal altitude [km]
a = RE + h;             % Semimajor axis [km]
e = 0;                  % Initial eccentricity

LTDN = 10.5;            % Local time of descending node [h]
alphaSun0 = 0;          % Sun RA at equinox (approx.) [deg]
u0 = pi;                % Initial argument of latitude [rad]

J_B = diag([482.2501923, 482.2501923, 442.7324849]);


%% Attitude dynamics parameters

Jinv_B = inv(J_B);

omega0_B = [0;0;0];   % Initial angular velocity [rad/s]
A0 = eye(3);           % Initial attitude DCM


% Initial RAAN from apparent solar-time geometry
RAAN_deg = mod(alphaSun0 + 15*(LTDN-12) - 180,360);
RAAN = deg2rad(RAAN_deg);

n = sqrt(mu/a^3);       % Mean motion [rad/s]
T = 2*pi/n;             % Keplerian period [s]
vc = sqrt(mu/a);        % Circular velocity [km/s]

% Parameters for Simulink Sun Geometry
omegaSun = 2*pi/(365.2422*86400);
epsilon = deg2rad(23.4393);

options = odeset('RelTol',1e-12,'AbsTol',1e-12);


%% 2. Sun-synchronous orbit design

rateSSO = 360/365.2422;                 % Required RAAN rate [deg/day]
rateSSO_rad = deg2rad(rateSSO)/86400;  % [rad/s]

% Analytical inclination: first-order secular J2 model
iTheory = acosd(-rateSSO_rad / ...
    (1.5*J2*n*(RE/a)^2));

% Numerical inclination: J2 propagation
rateFunction = @(iDeg) nodalRateJ2( ...
    iDeg,RAAN,u0,a,vc,mu,RE,J2,options);

iDeg = fzero(@(iDeg) rateFunction(iDeg)-rateSSO, ...
    [98.0 98.2]);

i = deg2rad(iDeg);


%% 3. Initial orbital state

[r0,v0] = circularStateECI(a,vc,i,RAAN,u0);

y0 = [r0;v0];


%% 4. Orbit propagation - one period

nOrbits = 1;
tEnd = nOrbits*T;

tspan = linspace(0,tEnd,1200*nOrbits+1);

[tOrbit,YOrbit] = ode113( ...
    @(t,y) twoBodyJ2(t,y,mu,RE,J2), ...
    tspan,y0,options);

rN = YOrbit(:,1:3);
vN = YOrbit(:,4:6);

% Signals for Simulink
rN_ts = timeseries(rN,tOrbit);
vN_ts = timeseries(vN,tOrbit);


%% 5. SSO validation - 30 days

tspanCheck = linspace(0,30*86400,5000);

[tCheck,YCheck] = ode113( ...
    @(t,y) twoBodyJ2(t,y,mu,RE,J2), ...
    tspanCheck,y0,options);

hCheck = cross(YCheck(:,1:3),YCheck(:,4:6),2);

RAAN_Check = rad2deg(unwrap(atan2( ...
    hCheck(:,1),-hCheck(:,2))));

timeDays = tCheck/86400;
p = polyfit(timeDays,RAAN_Check,1);

rateNum = p(1);

fprintf('\n--- SAD-53 ORBIT ---\n');
fprintf('Altitude: %.1f km\n',h);
fprintf('RAAN: %.3f deg\n',RAAN_deg);
fprintf('Analytical inclination: %.6f deg\n',iTheory);
fprintf('Numerical inclination: %.6f deg\n',iDeg);
fprintf('Orbital period: %.3f s\n',T);

fprintf('\n--- SSO VALIDATION ---\n');
fprintf('Required rate: %.6f deg/day\n',rateSSO);
fprintf('Numerical rate: %.6f deg/day\n',rateNum);
fprintf('Difference: %.3e deg/day\n',rateNum-rateSSO);


%% 6. Visualization

% Orbit in ECI
figure('Color','w');
hold on;

[Xe,Ye,Ze] = sphere(180);

if isfile('earth_texture.png')
    earth_img = imread('earth_texture.png');

    surf(RE*Xe,RE*Ye,RE*Ze,earth_img, ...
        'FaceColor','texturemap','EdgeColor','none');
else
    surf(RE*Xe,RE*Ye,RE*Ze, ...
        'FaceColor',[0.2 0.5 0.9],'EdgeColor','none');
end

plot3(rN(:,1),rN(:,2),rN(:,3), ...
    'r','LineWidth',1.8);

plot3(r0(1),r0(2),r0(3), ...
    'ro','MarkerFaceColor','r','MarkerSize',7);

axis equal;
grid on;
view(3);

xlabel('X ECI [km]');
ylabel('Y ECI [km]');
zlabel('Z ECI [km]');
title('SAD-53 | Orbit with J2');

lighting gouraud;
camlight('headlight');
rotate3d on;


% RAAN evolution
figure('Color','w');
hold on;

plot(timeDays,RAAN_Check,'LineWidth',1.2);
plot(timeDays,polyval(p,timeDays), ...
    '--','LineWidth',1.5);

grid on;
xlabel('Time [days]');
ylabel('RAAN [deg]');
title('SAD-53 | SSO Validation');

legend('Numerical RAAN','Secular trend', ...
    'Location','best');


%% Local functions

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


function dy = twoBodyJ2(~,y,mu,RE,J2)

    r = y(1:3);
    v = y(4:6);

    rnorm = norm(r);

    a2B = -mu/rnorm^3*r;

    factor = 1.5*J2*mu*RE^2/rnorm^5;
    z2_r2 = (r(3)/rnorm)^2;

    aJ2 = factor*[
        r(1)*(5*z2_r2-1);
        r(2)*(5*z2_r2-1);
        r(3)*(5*z2_r2-3)
    ];

    dy = [v;a2B+aJ2];

end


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
