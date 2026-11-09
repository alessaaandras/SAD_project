%% SAD-53 - ORBIT INITIALIZATION
clear; clc; close all;

%% 1. Earth constants [km, s]

mu = 398600.4418;      % Earth gravitational parameter [km^3/s^2]
RE = 6378.137;         % Earth equatorial radius [km]

%% 2. Initial epoch

t0 = datetime(2027,3,20,20,25,0,'TimeZone','UTC');

%% 3. Orbital parameters

h = 694;               % Altitude [km]
a = RE + h;            % Semimajor axis [km]
e = 0;                 % Eccentricity
i = deg2rad(98.2);     % Inclination [rad]

%% Sun geometry parameters

omegaSun = 2*pi/(365.2422*86400);  % [rad/s]
epsilon = deg2rad(23.4393);        % Obliquity [rad]

%% 4. Initial RAAN from solar geometry

alphaSun = 0;          % Sun RA at equinox, approximation [deg]
LTDN = 10.5;           % 10:30 apparent solar time [h]

alphaDN = mod(alphaSun + 15*(LTDN-12),360);

RAAN_deg = mod(alphaDN-180,360);
RAAN = deg2rad(RAAN_deg);

%% 5. Initial satellite position on the orbit

u0 = deg2rad(180);     % Descending node [rad]

%% 6. Derived orbital quantities

n = sqrt(mu/a^3);      % Mean motion [rad/s]
T = 2*pi/n;            % Orbital period [s]
vc = sqrt(mu/a);       % Circular speed [km/s]


%% SSO inclination design

J2 = 1.08263e-3;

% Required nodal precession [deg/day]
rateSSO = 360/365.2422;

% Convert to [rad/s]
rateSSO_rad = deg2rad(rateSSO)/86400;

% Analytical inclination (first-order secular J2)
cos_i = -rateSSO_rad / ...
    (1.5*J2*n*(RE/a)^2);

iSSO_theory = acosd(cos_i);

% Numerical calibration using our J2 propagator
optionsSSO = odeset('RelTol',1e-12,'AbsTol',1e-12);

rateFunction = @(iDeg) nodalRateJ2( ...
    iDeg,RAAN,u0,a,mu,RE,J2,optionsSSO);

% Find inclination producing required precession
iSSO_num = fzero( ...
    @(iDeg) rateFunction(iDeg)-rateSSO, ...
    [98.0,98.2]);

% Verify the result
rateNum = rateFunction(iSSO_num);

fprintf('\n--- SSO DESIGN ---\n');
fprintf('Required rate: %.6f deg/day\n',rateSSO);
fprintf('Analytical inclination: %.6f deg\n',iSSO_theory);
fprintf('Numerical inclination: %.6f deg\n',iSSO_num);
fprintf('Verified numerical rate: %.6f deg/day\n',rateNum);

% Update inclination before computing initial state
i = deg2rad(iSSO_num);


%% 7. Position and velocity in orbital coordinates

r_orb = a*[cos(u0); sin(u0); 0];
v_orb = vc*[-sin(u0); cos(u0); 0];

%% 8. Rotation from orbital coordinates to ECI

R3 = [cos(RAAN) -sin(RAAN) 0;
    sin(RAAN)  cos(RAAN) 0;
    0          0         1];

R1 = [1 0       0;
    0 cos(i) -sin(i);
    0 sin(i)  cos(i)];

Q = R3*R1;

r0 = Q*r_orb;
v0 = Q*v_orb;

y0 = [r0;v0];

%% 9. Results

fprintf('RAAN = %.3f deg\n',RAAN_deg);
fprintf('Period = %.3f s\n',T);
fprintf('Circular velocity = %.6f km/s\n',vc);

disp('Initial position ECI [km]:');
disp(r0);

disp('Initial velocity ECI [km/s]:');
disp(v0);


%% 10. Two-body propagation

tspan = linspace(0,T,500);

options = odeset('RelTol',1e-12,'AbsTol',1e-12);

[t,Y] = ode113( ...
    @(t,y) twoBody(t,y,mu), ...
    tspan,y0,options);

%% 11. Extract position and velocity

r = Y(:,1:3);          % Position history [km]
v = Y(:,4:6);          % Velocity history [km/s]


%% 12. Realistic Earth and orbit visualization

figure('Color','w');
hold on;

% Earth texture (NASA Blue Marble)
earth_img = imread('earth_texture.png');

% Sphere representing Earth
[Xe,Ye,Ze] = sphere(180);

surf(RE*Xe,RE*Ye,RE*Ze,earth_img, ...
    'FaceColor','texturemap', ...
    'EdgeColor','none');

% Satellite orbit
plot3(r(:,1),r(:,2),r(:,3), ...
    'r','LineWidth',2);

% Initial satellite position
plot3(r0(1),r0(2),r0(3), ...
    'ro','MarkerFaceColor','r','MarkerSize',7);

% Visualization settings
axis equal;
grid on;
xlabel('X ECI [km]');
ylabel('Y ECI [km]');
zlabel('Z ECI [km]');
title('SAD-53 - Sun-Synchronous Orbit');

view(3);

% Lighting
lighting gouraud;
camlight('headlight');

rotate3d on;


%% 13. Orbital closure check

error_r = norm(r(end,:).' - r0);
error_v = norm(v(end,:).' - v0);

fprintf('Position closure error: %.3e km\n',error_r);
fprintf('Velocity closure error: %.3e km/s\n',error_v);


%% 15. J2 orbit propagation

J2 = 1.08263e-3;

% Propagation time: 10 days
days = 10;
tspanJ2 = linspace(0,days*86400,3000);

% Integrate perturbed equations
[tJ2,YJ2] = ode113( ...
    @(t,y) twoBodyJ2(t,y,mu,RE,J2), ...
    tspanJ2,y0,options);

% Position and velocity histories
rJ2 = YJ2(:,1:3);
vJ2 = YJ2(:,4:6);



%% 16. RAAN evolution

% Specific orbital angular momentum
hJ2 = cross(rJ2,vJ2,2);

% Ascending node direction: N = k x h
Nx = -hJ2(:,2);
Ny =  hJ2(:,1);

% RAAN history [deg]
RAAN_J2 = rad2deg(unwrap(atan2(Ny,Nx)));

% Time in days
timeDays = tJ2/86400;

% Estimate secular precession with a linear fit
p = polyfit(timeDays,RAAN_J2,1);
RAAN_rate_num = p(1);

% Theoretical J2 secular precession
RAAN_rate_theory = ...
    -1.5*J2*n*(RE/a)^2*cos(i)*180/pi*86400;

fprintf('\n--- J2 PRECESSION ---\n');
fprintf('Numerical RAAN rate: %.6f deg/day\n',RAAN_rate_num);
fprintf('Theoretical RAAN rate: %.6f deg/day\n',RAAN_rate_theory);


%% 17. RAAN comparison

figure('Color','w');
hold on;

% Two-body: constant RAAN
plot(timeDays,RAAN_deg*ones(size(timeDays)), ...
    '--','LineWidth',1.5);

% J2: varying RAAN
plot(timeDays,RAAN_J2, ...
    'LineWidth',1.5);

% Linear estimate of secular J2 evolution
plot(timeDays,polyval(p,timeDays), ...
    ':','LineWidth',2);

grid on;
xlabel('Time [days]');
ylabel('RAAN [deg]');
title('SAD-53 - RAAN precession');

legend('Two-body','With J2','Secular trend', ...
    'Location','best');





%% SSO validation over 30 days

% Propagate without changing the calibrated inclination
tCheck = linspace(0,30*86400,5000);

[tCheck,YCheck] = ode113( ...
    @(t,y) twoBodyJ2(t,y,mu,RE,J2), ...
    tCheck,y0,options);

% Orbital angular momentum
hCheck = cross(YCheck(:,1:3),YCheck(:,4:6),2);

% RAAN from the ascending-node vector
RAAN_Check = rad2deg(unwrap(atan2( ...
    hCheck(:,1),-hCheck(:,2))));

% Estimate average precession
pCheck = polyfit(tCheck/86400,RAAN_Check,1);

rate30 = pCheck(1);
rateTarget = 360/365.2422;

fprintf('\n--- SSO 30-DAY VALIDATION ---\n');
fprintf('Numerical rate: %.6f deg/day\n',rate30);
fprintf('Target rate: %.6f deg/day\n',rateTarget);
fprintf('Difference: %.3e deg/day\n',rate30-rateTarget);

% Plot
figure('Color','w');
plot(tCheck/86400,RAAN_Check,'LineWidth',1.2);
hold on;
plot(tCheck/86400,polyval(pCheck,tCheck/86400), ...
    '--','LineWidth',1.5);
grid on;
xlabel('Time [days]');
ylabel('RAAN [deg]');
title('SAD-53 - SSO validation over 30 days');
legend('Numerical RAAN','Average trend','Location','best');


%% Orbit data for Simulink - one orbital period

tOrbitSpan = linspace(0,T,1201);

[tOrbit,YOrbit] = ode113( ...
    @(t,y) twoBodyJ2(t,y,mu,RE,J2), ...
    tOrbitSpan,y0,options);

% Position vector in ECI [km]
rN_ts = timeseries(YOrbit(:,1:3),tOrbit);




function dy = twoBody(~,y,mu)

r = y(1:3);
v = y(4:6);

dr = v;
dv = -(mu/norm(r)^3)*r;

dy = [dr;dv];

end


function dy = twoBodyJ2(~,y,mu,RE,J2)

% Position and velocity
r = y(1:3);
v = y(4:6);

% Distance from Earth center
rnorm = norm(r);

% Two-body acceleration
a2B = -mu/rnorm^3*r;

% J2 perturbing acceleration
factor = 1.5*J2*mu*RE^2/rnorm^5;
z2_r2 = (r(3)/rnorm)^2;

aJ2 = factor * [
    r(1)*(5*z2_r2 - 1);
    r(2)*(5*z2_r2 - 1);
    r(3)*(5*z2_r2 - 3)
    ];

% Total acceleration
a = a2B + aJ2;

% State derivatives
dy = [v; a];

end




function rate = nodalRateJ2(iDeg,RAAN,u0,a,mu,RE,J2,options)

% Inclination in radians
i = deg2rad(iDeg);

% Circular velocity
vc = sqrt(mu/a);

% Initial state in orbital plane
rOrb = a*[cos(u0);sin(u0);0];
vOrb = vc*[-sin(u0);cos(u0);0];

% Rotation from orbital frame to ECI
R3 = [cos(RAAN) -sin(RAAN) 0;
    sin(RAAN)  cos(RAAN) 0;
    0          0         1];

R1 = [1 0       0;
    0 cos(i) -sin(i);
    0 sin(i)  cos(i)];

Q = R3*R1;

y0 = [Q*rOrb; Q*vOrb];

% Propagation over 10 days
tspan = linspace(0,10*86400,1500);

[t,Y] = ode113( ...
    @(t,y) twoBodyJ2(t,y,mu,RE,J2), ...
    tspan,y0,options);

% Angular momentum and ascending-node direction
h = cross(Y(:,1:3),Y(:,4:6),2);

Nx = -h(:,2);
Ny =  h(:,1);

% RAAN history in degrees
RAAN = rad2deg(unwrap(atan2(Ny,Nx)));

% Mean numerical precession [deg/day]
p = polyfit(t/86400,RAAN,1);

rate = p(1);

end