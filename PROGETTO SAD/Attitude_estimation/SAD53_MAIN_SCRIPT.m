%% SAD-53 | INITIALIZATION

scriptFolder = fileparts(mfilename('fullpath'));


options = odeset('RelTol',1e-12,'AbsTol',1e-12);

%% 1. Constants and orbital parameters
mu = 398600.4418;       % Earth gravitational parameter [km^3/s^2]
RE = 6378.137;          % Earth equatorial radius [km]
J2 = 1.08263e-3;

t0 = datetime(2027,3,20,20,25,0,'TimeZone','UTC'); % March Equinox -> for alphaSun0 = 0

h = 694;                % Nominal altitude [km]
a = RE + h;             % Semimajor axis [km]
e = 0;                  % Initial eccentricity

n = sqrt(mu/a^3);       % Mean motion [rad/s]
T = 2*pi/n;             % Keplerian period [s]
vc = sqrt(mu/a);        % Circular velocity [km/s]

LTDN      = 10.5;       % Local time of descending node [h] --> this choice is related to the mission target: Earth observation
alphaSun0 = 0;          % Sun RA at equinox (approx.) [deg]
u0        = pi;         % Initial argument of latitude [rad] - descending node

% Inertia Matrix
J_B    = inertiaMomentsMatrix;
Jinv_B = inv(J_B);
I = J_B;

%% Attitude dynamics parameters
% Target Sun-pointing
% In sun pointing the satellite follows the Sun which moves really slowly
% wrt the inertial rf so we can assume w0=0, (also because as a first
% approach we can associate all the varitions to the torques)
% Initial Conditions
omega0_B = [0;0;0];    % Initial angular velocity [rad/s]
w0 = omega0_B;
%w0 = omega0_B;
A0 = [0 0 -1;
    0 1  0;
    1 0  0];    % since we chose sun-pointing, we want the Sun direction to be aligned with Zb
% and since we chose as initial time the vernal equinox we have the sun
% direction aligned with Xn, so we want A0 such that A0*[1,0,0]'=[0,0,1]'

% Initial alignment verification
sN0 = [1;0;0];
sB0 = A0*sN0;

disp('Initial Sun direction in body frame:');
disp(sB0);
% Initial RAAN from apparent solar-time geometry (imposing LTDN = 10.5)
% This was chosen to orientate the orbital plane wrt Sun such that the
% passage on the descending node is at 10:30 LT
RAAN_deg = mod(alphaSun0 + 15 * (LTDN - 12) - 180, 360); % [deg]
RAAN     = deg2rad(RAAN_deg);                            % [rad]

% Parameters for Simulink Sun Geometry
secondsPerDay     = 86400;     % Seconds in one day [s/day]
tropicalYearDays = 365.2422;   % Mean tropical year (equinox to equinox) [days]

omegaSun = 2 * pi / (tropicalYearDays * secondsPerDay);  % [rad/s] - Angular velocity of Earth wrt Sun
epsilon  = deg2rad(23.4393);                             % Earth's axis inclination

%% 2. Sun-synchronous orbit design
rateSSO     = 360 / 365.2422;           % Required RAAN rate to have a SSO: 360 deg per tropical year [deg/day]
rateSSO_rad = deg2rad(rateSSO) / secondsPerDay; % [rad/s]

% Analytical inclination: first-order secular J2 model
iTheory = acosd(- rateSSO_rad / (1.5 * J2 * n * (RE / a) ^ 2));

% Numerical inclination: J2 propagation
%anonymous function that, given iDeg, gives back the corresponding capital_omega
rateFunction = @(iDeg) nodalRateJ2(iDeg, RAAN, u0, a, vc, mu, RE, J2, options);

% This finds the iDeg such that the difference is 0, trying different
% inclinations in the interval [98 98.2]
iDeg = fzero(@(iDeg) rateFunction(iDeg)-rateSSO, [98.0 98.2]);

i = deg2rad(iDeg);

%% 3. Initial orbital state
[r0,v0] = circularStateECI(a, vc, i, RAAN, u0);

y0 = [r0;v0];

%% 4. Orbit propagation - one period
nOrbits = 1;

dt = 0.1;                          % Integration time step [s]
tEnd = ceil(nOrbits*T/dt)*dt;       % Simulation horizon [s]

tspan = linspace(0, tEnd, 1200 * nOrbits + 1);

[tOrbit, YOrbit] = ode113(@(t,y) twoBodyJ2(t, y, mu, RE, J2), ...
    tspan, y0, options);

rN = YOrbit(:,1:3);
vN = YOrbit(:,4:6);

% Signals for Simulink
rN_ts = timeseries(rN, tOrbit);
vN_ts = timeseries(vN, tOrbit);
%% 4.1 Earth magnetic field - IGRF14

% Mission epoch in decimal years
yearStart = datetime(year(t0),1,1,'TimeZone','UTC');
yearEnd = datetime(year(t0)+1,1,1,'TimeZone','UTC');

yearDecimal = year(t0) + ...
    seconds(t0-yearStart)/seconds(yearEnd-yearStart);

% IGRF14 coefficients
[g_matrix,h_matrix] = ...
    SAD53_readIGRF14(yearDecimal);

% Initial Greenwich sidereal angle [rad]
theta_G0 = SAD53_GMST(t0);

% Magnetic field preallocation
Nmag = length(tOrbit);
BN = zeros(Nmag,3);

% Magnetic field along the orbit
for k = 1:Nmag

    % Inertial position [m]
    r_inertial = rN(k,:)'*1000;

    % Magnetic field in ECI [nT]
    B_nT = MagneticField_perturbation( ...
        r_inertial,tOrbit(k), ...
        g_matrix,h_matrix,theta_G0);

    % Magnetic field in ECI [T]
    BN(k,:) = B_nT'*1e-9;

end

% Magnetic field magnitude [T]
B_mag = vecnorm(BN,2,2);

% Magnetic field signal for Simulink
BN_ts = timeseries(BN,tOrbit);

%% 5. SSO validation - 30 days
% In section 2 we evaluated inclination to obtain a SSO. Now we wnat to
% verify that by propagating the orbit with J2, the OMEGA_DOT corresponds
% to the one required
tspanCheck = linspace(0, 30 * secondsPerDay, 5000);

[tCheck, YCheck] = ode113(@(t,y) twoBodyJ2(t,y,mu,RE,J2), ...
    tspanCheck, y0, options);

hCheck = cross(YCheck(:, 1:3), YCheck(:, 4:6), 2);

RAAN_Check = rad2deg(unwrap(atan2(hCheck(:,1), - hCheck(:,2))));

timeDays = tCheck / secondsPerDay;
p = polyfit(timeDays, RAAN_Check, 1);

rateNum = p(1);

% Printing results
fprintf('\n--- ORBIT ---\n');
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
figure('Name', 'Orbit');
hold on;

[Xe,Ye,Ze] = sphere(180);

if isfile('earth_texture.png')
    earth_img = imread('earth_texture.png');

    surf(RE*Xe, RE*Ye, RE*Ze, earth_img, ...
        'FaceColor','texturemap','EdgeColor','none');
else
    surf(RE*Xe,RE*Ye,RE*Ze, ...
        'FaceColor',[0.2 0.5 0.9],'EdgeColor','none');
end

plot3(rN(:,1), rN(:,2), rN(:,3), 'r', 'LineWidth', 1.8);
plot3(r0(1), r0(2), r0(3), 'ro', 'MarkerFaceColor', 'r', 'MarkerSize', 7);
axis equal;
grid on;
view(3);
xlabel('$X_{ECI}$ [km]', 'Interpreter','latex');
ylabel('$Y_{ECI}$ [km]', 'Interpreter','latex');
zlabel('$Z_{ECI}$ [km]', 'Interpreter','latex');
title('Orbit with J2', 'Interpreter','latex');
lighting gouraud;
% camlight('headlight');
rotate3d on;


% RAAN evolution
showRAANPlot = false;

if showRAANPlot %questo è per disattivare un attimo la validazione SSO perche sec me è un po' inutile
figure('Name', 'SSO VALIDATION');
hold on;
plot(timeDays,RAAN_Check,'LineWidth',1.2);
plot(timeDays,polyval(p,timeDays), '--','LineWidth',1.5);
grid on;
xlabel('Time [days]', 'Interpreter', 'latex');
ylabel('RAAN [deg]', 'Interpreter', 'latex');
title('SSO Validation', 'Interpreter', 'latex');
legend('Numerical RAAN','Secular trend', 'Location','best', 'Interpreter', 'latex');
end
%% SIMULINK MODEL (GOVERNING EQUATION + DYNAMICS + DISTURBANCE)
% SRP
% Exagonal Bus dimensions
R = 0.854;       % [m] - Radius
h_bus = 1.85;        % [m] - Height 

alpha_hex = deg2rad(60);
N_body1 = [1;0;0];
N_body2 = [cos(alpha_hex);sin(alpha_hex);0];
N_body3 = [-cos(alpha_hex);sin(alpha_hex);0];
N_body4 = [-1;0;0];
N_body5 = [-cos(alpha_hex);-sin(alpha_hex);0];
N_body6 = [cos(alpha_hex);-sin(alpha_hex);0];

N_body7 = [0;0;1];
N_body8 = [0;0;-1];
A_body1 = R*h_bus;
A_body2 = R*h_bus;
A_body3 = R*h_bus;
A_body4 = R*h_bus;
A_body5 = R*h_bus;
A_body6 = R*h_bus;
A_body7 =  3*sqrt(3)/2 * R^2;
A_body8 =  3*sqrt(3)/2 * R^2;


rho_s_body   = 0.5;  % Specular reflection
rho_d_body   = 0.1;  % Diffuse reflection

rho_s_panel  = 0.1;
rho_d_panel  = 0.1;


% Distance from geometric centre
rF_body1 = R*cos(alpha_hex/2)*N_body1;
rF_body2 = R*cos(alpha_hex/2)*N_body2;
rF_body3 = R*cos(alpha_hex/2)*N_body3;
rF_body4 = R*cos(alpha_hex/2)*N_body4;
rF_body5 = R*cos(alpha_hex/2)*N_body5;
rF_body6 = R*cos(alpha_hex/2)*N_body6;
rF_body7 = h_bus/2 * N_body7;
rF_body8 = h_bus/2 * N_body8;

Fe = 1358;     % [W / m ^ 2]
c = 299792458; % [m/s]
P_srp = Fe / c;    % [N/m^2]

% Solar panels (3 panels x 2 faces = 6 faces)
a_pan = 1.35;     % [m] panel size along the radial direction
b_pan = 1.00;     % [m] panel size along the tangential direction
z_pan = -0.20;    % [m] height of the panel plane from the geometric centre of the bus

% Radial distance of the panel centre from the bus axis:
% hexagon apothem (panel root on a lateral face) + half of the panel length
apothem = R*cosd(30);              % 0.7396 m
r_pan   = apothem + a_pan/2;       % 1.4146 m

% CM
mb = 905;
mp = 25;

M_sat = mb + 3*mp;


zCM = 3*mp*z_pan/M_sat;

rCM_B = [0;0;zCM];
%% Residual magnetic dipole

% Residual dipole magnitude [A*m^2]
m_res = 3.5e-3*M_sat;

% Assumed dipole direction in body frame
m_hat_B = [1;1;1]/sqrt(3);

% Residual magnetic dipole vector [A*m^2]
m_res_B = m_res*m_hat_B;
% Panels are attached to lateral faces 1, 3 and 5
phi_pan = deg2rad([0 120 240]);    % [rad]
%%
% Normals: panels lie in the x_B-y_B plane, so each face points along +z_B or -z_B
N_panel1 = [0;0; 1];   % every panel is on the plane xb-yb with a face  pointing toward Zb
N_panel2 = [0;0;-1];   % panel 1 (phi = 0 deg): upper / lower face
N_panel3 = [0;0; 1];  
N_panel4 = [0;0;-1];   % panel 2 (phi = 120 deg)
N_panel5 = [0;0; 1];  
N_panel6 = [0;0;-1];   % panel 3 (phi = 240 deg)

% Area of each face
A_panel1 = a_pan*b_pan;                      
A_panel2 = A_panel1;  
A_panel3 = A_panel1;
A_panel4 = A_panel1;  
A_panel5 = A_panel1;  
A_panel6 = A_panel1;

% Face centres from the geometric centre (both faces of a panel share the
% same centre because the panel thickness is neglected)
rF_panel1 = [r_pan*cos(phi_pan(1)); r_pan*sin(phi_pan(1)); z_pan];  % [ 1.4146;  0.0000; -0.20]
rF_panel2 = rF_panel1; % we are neglecting the third dimension
rF_panel3 = [r_pan*cos(phi_pan(2)); r_pan*sin(phi_pan(2)); z_pan];  % [-0.7073;  1.2251; -0.20]
rF_panel4 = rF_panel3;
rF_panel5 = [r_pan*cos(phi_pan(3)); r_pan*sin(phi_pan(3)); z_pan];  % [-0.7073; -1.2251; -0.20]
rF_panel6 = rF_panel5;
%% Lever arms with respect to the centre of mass

% Bus faces
rF_body1 = rF_body1 - rCM_B;
rF_body2 = rF_body2 - rCM_B;
rF_body3 = rF_body3 - rCM_B;
rF_body4 = rF_body4 - rCM_B;
rF_body5 = rF_body5 - rCM_B;
rF_body6 = rF_body6 - rCM_B;
rF_body7 = rF_body7 - rCM_B;
rF_body8 = rF_body8 - rCM_B;

% Solar panel faces
rF_panel1 = rF_panel1 - rCM_B;
rF_panel2 = rF_panel2 - rCM_B;
rF_panel3 = rF_panel3 - rCM_B;
rF_panel4 = rF_panel4 - rCM_B;
rF_panel5 = rF_panel5 - rCM_B;
rF_panel6 = rF_panel6 - rCM_B;

% Simulink simulation duration
tf = tEnd;

%% Sun Sensor parameters
Sensors.Sun = initSunSensors(getenv('SAD53_SUN_MISALIGNMENT'));

%% ASTRIX NS gyro parameters
% Reserve distinct mission seeds across the Sun and gyro configurations.
gyroSensors = SAD53_Gyro_Init(Seeds=[111 112 113 123 124 125 456 457 458]);
Sensors.Gyro = gyroSensors.Gyro;
clear gyroSensors

%% PEGASUS-30K magnetometer parameters
Sensors = SAD53_Mag_Init(Sensors);

function sun = initSunSensors(mode)
% Use mission defaults unless the process explicitly requests the OFF case.
switch mode
    case {'','on'}
        enabled = true;
    case 'off'
        enabled = false;
    otherwise
        error('SAD53:SunMisalignment:MissionMode', ...
            'SAD53_SUN_MISALIGNMENT must be empty, on, or off.');
end
% Keep the options and intermediate variables local to the legacy init.
SAD53_SunMisalignmentOptions = struct('enable',enabled, ...
    'sigma_rad',deg2rad(0.2/3),'seed',301:305,'override_rad',[]);
%% SAD-53 - Sensor Parameters


%% Sun Sensor configuration

Sensors.Sun.model = 'Leonardo S3';
Sensors.Sun.N = 5;

% Field of view - rectangular approximation
Sensors.Sun.FOV_half_x_deg = 64;
Sensors.Sun.FOV_half_y_deg = 64;

% Inscribed cone - conservative geometric reference
Sensors.Sun.FOV_half_deg = 64;

% Digital sensor characteristics
Sensors.Sun.fs_Hz = 10;                  % [Hz]
Sensors.Sun.Ts = 1/Sensors.Sun.fs_Hz;    % [s]

% Manufacturer performance specifications
Sensors.Sun.accuracy_2sigma_deg = 0.02;  % Upper reference value
Sensors.Sun.resolution_deg = 0.005;      % Upper reference value



%% Sun Sensor - Measurement noise

% Zero-mean Gaussian measurement noise
Sensors.Sun.noise_mean_deg = 0;

% Standard deviation from the 2-sigma accuracy
Sensors.Sun.noise_sigma_deg = ...
    Sensors.Sun.accuracy_2sigma_deg/2;

% Noise variance [deg^2]
Sensors.Sun.noise_var_deg2 = ...
    Sensors.Sun.noise_sigma_deg^2;

% Different random seeds for X and Y channels
Sensors.Sun.noise_seed = reshape(101:110,2,5);



%% Sensor orientations in Body frame

az = [60 180 300];

n_side = [cosd(az); % direzione verso cui guarda ognuno dei pannelli
    sind(az);
    zeros(1,3)];

Sensors.Sun.axes_B = [n_side, ...  % direzione dei pannelli sopra e sotto
    [0;0;1], ...
    [0;0;-1]];


%% Sensor mounting positions [m]

R_bus = 0.854;
H_bus = 1.85;

apothem = R_bus*cos(pi/6);

Sensors.Sun.pos_B = ...
    [apothem*n_side, ...
    [0;0;H_bus/2], ...
    [0;0;-H_bus/2]];



%% Reference frames of all 5 Sun Sensors

% A 3x3 rotation matrix for each sensor
Sensors.Sun.A_SB = zeros(3,3,Sensors.Sun.N);

for i = 1:Sensors.Sun.N

    % Optical axis of sensor i, expressed in Body frame
    z_i = Sensors.Sun.axes_B(:,i);

    % Auxiliary direction used to construct local axes
    if abs(z_i(3)) < 0.9
        ref = [0;0;1];
    else
        ref = [1;0;0];
    end

    % Local x-axis
    x_i = cross(ref,z_i);
    x_i = x_i/norm(x_i);

    % Local y-axis (right-handed frame)
    y_i = cross(z_i,x_i);

    % DCM from Body frame to Sensor frame
    A_i = [x_i';
        y_i';
        z_i'];

    Sensors.Sun.A_SB(:,:,i) = A_i;

    % Verify the rotation matrix
    assert(norm(A_i*A_i'-eye(3),'fro') < 1e-12);
    assert(abs(det(A_i)-1) < 1e-12);

end

disp('All 5 Sun Sensor reference frames initialized');




%% M11 - Fixed Sun Sensor mounting errors
% Optional caller variable. The shared init defaults to the nominal mounting.
if exist('SAD53_SunMisalignmentOptions','var')
    Sensors.Sun = SAD53_Sun_Misalignment(Sensors.Sun,SAD53_SunMisalignmentOptions);
else
    Sensors.Sun = SAD53_Sun_Misalignment(Sensors.Sun,struct());
end

sun = Sensors.Sun;
end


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


% This function calculates the inertia matrix of the satellite, accounting
% for the bus and the panels

function J = inertiaMomentsMatrix()
%% 1. Dati del satellite

% Masse
mb = 905;          % [kg] - Mass Bus + telescope + CMG
mp = 25;           % [kg] - Mass for a single Pannel
M  = mb + 3 * mp;

% Exagonal Bus dimensions
R = 0.854;       % [m] - Radius
h = 1.85;        % [m] - Height 

% Solar Panels Dimensions
a  = 1.35;       % [m] - Length
b  = 1.00;       % [m] - Width
zp = -0.20;      % [m] - Distance from bus centre

rp = R * cos(pi / 6) + a / 2; % [m] - Radial Distance from panel centre

%% 2. Mass centre of the satellite
zG = (3 * mp * zp) / M; 

%% 3. Bus Inertia Moments

Jzz_bus = (5 / 12) * mb * R ^ 2; % inertia moment of a hexagonal prisma around its longitudinal axis
Jxx_bus = mb * h ^ 2 / 12 + Jzz_bus / 2 + mb * zG ^ 2; %  tranversal inertia moment throughHuygens-Steiner

%% 4.Panel Inertia Moments

Jxx_pan = (3/2) * mp * (a ^ 2 + b ^ 2) / 12 ... % inertia of every panel wrt its centre + contribution of the distance wrt CM
    + (3 / 2) * mp * rp ^ 2 ...
    + 3 * mp * (zp - zG) ^ 2;

Jzz_pan = 3 * mp * ((a ^ 2 + b ^ 2) / 12 + rp ^ 2);

%% 5. Total Inertia Matrix

Jxx = Jxx_bus + Jxx_pan;
Jyy = Jxx;
Jzz = Jzz_bus + Jzz_pan;

J = diag([Jxx, Jyy, Jzz]);

end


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


% This function solves the 2 body problem by introducing the factor J2,
% which takes into account for the flattening Earth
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



function B_inertial = MagneticField_perturbation( ...
    r_inertial,t,g_matrix,h_matrix,theta_G0)

% Calcola il campo magnetico terrestre con IGRF-14.
%
% INPUT:
% r_inertial : posizione ECI [m]
% t          : tempo dalla data iniziale [s]
% g_matrix   : coefficienti g_n^m [nT]
% h_matrix   : coefficienti h_n^m [nT]
% theta_G0   : angolo siderale iniziale [rad]
%
% OUTPUT:
% B_inertial : campo magnetico ECI [nT]

%% 1. COSTANTI

R_E = 6371.2e3;         % Raggio di riferimento IGRF [m]
w_E = 7.292115e-5;      % Velocità angolare terrestre [rad/s]
ord_n = 13;             % Grado massimo dell'espansione


%% 2. TRASFORMAZIONE ECI -> ECEF

% La posizione orbitale è in ECI.
% IGRF richiede le coordinate rispetto alla Terra.

gm_theta = theta_G0+w_E*t;

rotationEciToEcef = ...
    [cos(gm_theta), sin(gm_theta), 0;
    -sin(gm_theta), cos(gm_theta), 0;
     0,             0,             1];

r_ecef = rotationEciToEcef*r_inertial;


%% 3. COORDINATE SFERICHE GEOCENTRICHE

% Distanza dal centro della Terra
r = norm(r_ecef);

% Longitudine
phi = atan2(r_ecef(2),r_ecef(1));

% Colatitudine: misurata dal polo Nord
colat = acos(r_ecef(3)/r);

% Controllo della singolarità ai poli
if abs(sin(colat)) < 1e-8
    error('Posizione troppo vicina al polo geografico.');
end


%% 4. CALCOLO DEL CAMPO CON I POLINOMI DI LEGENDRE

% Inizializziamo le componenti sferiche
Br = 0;
Btheta = 0;
Bphi = 0;

% Passo per la derivata numerica dei polinomi
dtheta = 1e-5;

% Espansione in armoniche sferiche fino al grado 13
for n = 1:ord_n

    % Polinomi associati di Legendre
    % Schmidt semi-normalizzati

    Pnm = legendre(n,cos(colat),'sch');

    % Derivata dei polinomi rispetto alla colatitudine
    Pplus = legendre(n,cos(colat+dtheta),'sch');
    Pminus = legendre(n,cos(colat-dtheta),'sch');

    dPnmDtheta = (Pplus-Pminus)/(2*dtheta);

    % Dipendenza dalla distanza
    ratio = (R_E/r)^(n+2);

    % Somma sui diversi ordini m
    for m = 0:n

        % Polinomio e derivata per l'ordine corrente
        P = Pnm(m+1);
        dP = dPnmDtheta(m+1);

        % Coefficienti geomagnetici IGRF
        g_nm = g_matrix(n+1,m+1);
        h_nm = h_matrix(n+1,m+1);

        % Dipendenza dalla longitudine
        C = g_nm*cos(m*phi)+h_nm*sin(m*phi);
        D = g_nm*sin(m*phi)-h_nm*cos(m*phi);

        % Componenti sferiche del campo magnetico
        Br = Br+(n+1)*ratio*C*P;

        Btheta = Btheta-ratio*C*dP;

        Bphi = Bphi+ratio*m*D*P/sin(colat);

    end
end


%% 5. TRASFORMAZIONE SFERICHE -> ECEF

% Passiamo dalle componenti sferiche
% alle componenti cartesiane nel riferimento terrestre.

B_ecef = [ ...
    sin(colat)*cos(phi)*Br + ...
    cos(colat)*cos(phi)*Btheta - sin(phi)*Bphi;

    sin(colat)*sin(phi)*Br + ...
    cos(colat)*sin(phi)*Btheta + cos(phi)*Bphi;

    cos(colat)*Br - sin(colat)*Btheta];


%% 6. TRASFORMAZIONE ECEF -> ECI

% Riportiamo il campo nel riferimento inerziale.
% La DCM inversa coincide con la trasposta.

B_inertial = rotationEciToEcef'*B_ecef;

% Il campo restituito è espresso in nanoTesla.

end



function theta_G0 = SAD53_GMST(epochUTC)

% Calcola l'angolo siderale medio di Greenwich
% all'epoca iniziale della missione.
%
% Assumiamo UT1 circa uguale a UTC.

% Epoca di riferimento J2000.0
J2000 = datetime(2000,1,1,12,0,0,'TimeZone','UTC');

% Giorni trascorsi da J2000
d = days(epochUTC-J2000);

% Secoli giuliani
T = d/36525;

% Angolo siderale medio in gradi
GMST_deg = 280.46061837 + ...
    360.98564736629*d + ...
    0.000387933*T^2 - T^3/38710000;

% Conversione in radianti
theta_G0 = deg2rad(mod(GMST_deg,360));

end



function [g_matrix,h_matrix] = SAD53_readIGRF14(yearDecimal)

% Legge i coefficienti IGRF-14 al 2025 e li aggiorna
% all'epoca della missione tramite variazione secolare.
%
% Output: matrici 14x14 con coefficienti in nT.

if yearDecimal < 2025 || yearDecimal > 2030
    error('Epoca fuori dall''intervallo IGRF 2025-2030.');
end

% Leggiamo il file e lo dividiamo in righe
lines = SAD53_IGRF14_lines();

% Individuiamo l'intestazione con gli anni
headerIndex = [];

for k = 1:numel(lines)
    if startsWith(strtrim(lines{k}),'g/h ')
        headerIndex = k;
        break;
    end
end

if isempty(headerIndex)
    error('Intestazione IGRF non trovata.');
end

% Identifichiamo le colonne 2025 e 2025-2030
headers = strsplit(strtrim(lines{headerIndex}));

col2025 = find(strcmp(headers,'2025.0'),1);
colSV   = find(strcmp(headers,'2025-30'),1);

if isempty(col2025) || isempty(colSV)
    error('Colonne IGRF 2025 e SV non trovate.');
end

% Inizializziamo le matrici dei coefficienti
g_matrix = zeros(14,14);
h_matrix = zeros(14,14);

deltaYear = yearDecimal-2025;
count = 0;

for k = headerIndex+1:numel(lines)

    tokens = strsplit(strtrim(lines{k}));

    if numel(tokens) < colSV
        continue;
    end

    % Le righe dei coefficienti iniziano con g oppure h
    type = tokens{1};

    if ~strcmp(type,'g') && ~strcmp(type,'h')
        continue;
    end

    % Grado n e ordine m
    n = str2double(tokens{2});
    m = str2double(tokens{3});

    if ~isfinite(n) || ~isfinite(m) || ...
            n < 1 || n > 13 || m < 0 || m > n
        error('Grado o ordine IGRF non valido.');
    end

    % Coefficiente 2025 e sua variazione annua
    coeff2025 = str2double(tokens{col2025});
    SV = str2double(tokens{colSV});

    if ~isfinite(coeff2025) || ~isfinite(SV)
        error('Coefficiente IGRF non valido.');
    end

    % Aggiornamento del coefficiente all'epoca 2027
    coeff = coeff2025+deltaYear*SV;

    % Inserimento nella matrice corrispondente
    if strcmp(type,'g')
        g_matrix(n+1,m+1) = coeff;
    else
        h_matrix(n+1,m+1) = coeff;
    end

    count = count+1;

end

% Controlliamo di avere letto tutti i coefficienti
if count ~= 195
    error('Numero di coefficienti IGRF inatteso: %d.',count);
end

end


function sun = SAD53_Sun_Misalignment(sun,options)
% Body -> real Sun Sensor DCMs for fixed installation rotations.
% Columns of epsilon_rad are expressed in the five nominal sensor frames.
defaults = struct('enable',false,'sigma_rad',deg2rad(0.2/3), ...
    'seed',301:305,'override_rad',[]);
if ~isstruct(options) || ~isscalar(options)
    error('SAD53:SunMisalignment:Options','Options must be a scalar struct.');
end
fields = fieldnames(options);
for field = reshape(fields,1,[])
    if ~isfield(defaults,field{1})
        error('SAD53:SunMisalignment:UnknownOption','Unknown option: %s.',field{1});
    end
    defaults.(field{1}) = options.(field{1});
end
options = defaults;
if ~isscalar(options.enable) || ~(islogical(options.enable) || ...
        (isnumeric(options.enable) && isreal(options.enable) && ismember(options.enable,[0 1])))
    error('SAD53:SunMisalignment:Enable','Enable must be a scalar logical or 0/1.');
end
options.enable = logical(options.enable);
sigma = options.sigma_rad;
if ~isnumeric(sigma) || ~isreal(sigma) || ~isscalar(sigma) || ~isfinite(sigma) || sigma<0
    error('SAD53:SunMisalignment:Sigma','Sigma must be a finite nonnegative scalar in radians.');
end
options.sigma_rad = full(double(sigma));
seed = options.seed;
if ~isnumeric(seed) || ~isreal(seed) || ~isvector(seed) || numel(seed)~=5 || ...
        any(~isfinite(seed) | seed<0 | seed>2^32-1 | seed~=fix(seed)) || numel(unique(seed))~=5
    error('SAD53:SunMisalignment:Seed','Supply five distinct integer seeds in [0, 2^32-1].');
end
options.seed = full(reshape(double(seed),1,5));
override = options.override_rad;
if ~isnumeric(override) || ~isreal(override) || ...
        ~(isequal(size(override),[0 0]) || isequal(size(override),[3 5])) || ...
        any(~isfinite(override),'all')
    error('SAD53:SunMisalignment:Override','Override must be [] or a finite real 3-by-5 matrix in radians.');
end
options.override_rad = full(double(override));

epsilon = zeros(3,5);
if options.enable
    if ~isempty(options.override_rad)
        epsilon = options.override_rad;
    elseif options.sigma_rad>0
        for i = 1:5
            stream = RandStream('mt19937ar','Seed',options.seed(i));
            epsilon(:,i) = options.sigma_rad*randn(stream,3,1);
        end
    end
end

sun.A_mis = repmat(eye(3),1,1,5);
sun.A_SB_real = sun.A_SB;
for i = find(any(epsilon~=0,1))
    phi = norm(epsilon(:,i));
    if ~isfinite(phi)
        error('SAD53:SunMisalignment:Angle','Rotation magnitude is outside the finite numeric range.');
    end
    if phi==0
        continue;
    end
    axis = epsilon(:,i)/phi;
    skew = [0 -axis(3) axis(2);axis(3) 0 -axis(1);-axis(2) axis(1) 0];
    % 2*sin(phi/2)^2 evaluates 1-cos(phi) without cancellation near zero.
    A_mis = cos(phi)*eye(3) + 2*sin(phi/2)^2*(axis*axis') - sin(phi)*skew;
    sun.A_mis(:,:,i) = A_mis;
    sun.A_SB_real(:,:,i) = A_mis*sun.A_SB(:,:,i);
end
options.generator = 'mt19937ar';
options.epsilon_rad = epsilon;
sun.misalignment = options;
end


function Sensors = SAD53_Gyro_Init(options)
% Build the isolated ASTRIX NS Standard Performance configuration in SI.
% Empty deterministic overrides select an independent draw at run setup.
arguments
    options.Ts (1,1) double {mustBeFinite,mustBePositive} = 0.1
    options.Delay (1,1) double {mustBeInteger,mustBeNonnegative,mustBeFinite} = 0
    options.A_SB (3,3) double {mustBeReal,mustBeFinite} = eye(3)
    options.Theta (3,1) double {mustBeReal,mustBeFinite} = zeros(3,1)
    options.Bias0 double = []
    options.Scale double = []
    options.Nonorthogonality double = []
    options.ARW (1,1) logical = true
    options.RRW (1,1) logical = true
    options.EnableBias (1,1) logical = true
    options.EnableScale (1,1) logical = true
    options.EnableNonorthogonality (1,1) logical = true
    options.Quantize (1,1) logical = false
    options.QuantizationStep double = []
    options.Seeds (1,9) double {mustBeInteger,mustBeNonnegative,mustBeFinite} = ...
        [101 102 103 123 124 125 456 457 458]
end
assert(norm(options.A_SB*options.A_SB'-eye(3),'fro') <= 1e-12 && ...
    abs(det(options.A_SB)-1) <= 1e-12, 'SAD53:Gyro:Mounting', ...
    'A_SB must be a proper rotation from B to S.');
assert(numel(unique(options.Seeds))==9 && all(options.Seeds<=2^31-1), ...
    'SAD53:Gyro:Seeds','All nine seeds must be distinct and within 0..2^31-1.');
if options.Quantize
    validateattributes(options.QuantizationStep,{'double'}, ...
        {'scalar','real','finite','positive'},mfilename,'QuantizationStep');
elseif ~isempty(options.QuantizationStep)
    validateattributes(options.QuantizationStep,{'double'}, ...
        {'scalar','real','finite','positive'},mfilename,'QuantizationStep');
end
g.Hardware = 'ASTRIX NS Standard Performance';
g.Ts = options.Ts;
g.Delay = options.Delay;
g.A_SB = options.A_SB;
g.Theta = options.Theta;
x = g.Theta(1); y = g.Theta(2); z = g.Theta(3);
g.A_eps = eye(3) - [0 -z y; z 0 -x; -y x 0];
g.Seeds = options.Seeds;
g.ARWReference = 0.005*pi/180/60;
g.RRWReference = (0.005*pi/180/3600)/sqrt(3600);
g.BiasSigma = (0.2/3)*pi/180/3600;
g.ScaleSigma = 200e-6/3;
g.NonorthogonalityBound = 175e-6;
g.Range = 60*pi/180;
g.ARW = double(options.ARW)*g.ARWReference;
g.Sigma_b = double(options.RRW)*g.RRWReference;
g.b0 = fixedDraw(options.EnableBias, options.Bias0, g.Seeds(1), g.BiasSigma, false);
g.s = fixedDraw(options.EnableScale, options.Scale, g.Seeds(2), g.ScaleSigma, false);
e = fixedDraw(options.EnableNonorthogonality, options.Nonorthogonality, ...
    g.Seeds(3), g.NonorthogonalityBound, true);
g.e = e;
g.G = diag(1+g.s);
g.O = [1 0 0; e(1) 1 0; e(2) e(3) 1];
g.Quantize = options.Quantize;
g.QuantizationStep = options.QuantizationStep;
% The eager Switch requires a legal interval on the bypassed branch.
g.QuantizerInterval = 1;
if g.Quantize
    g.QuantizerInterval = g.QuantizationStep;
end
Sensors.Gyro = g;
end

function value = fixedDraw(enabled, override, seed, scale, uniform)
if ~isempty(override)
    validateattributes(override,{'double'},{'size',[3 1],'real','finite'});
end
if ~enabled
    value = zeros(3,1);
elseif ~isempty(override)
    value = override;
else
    stream = RandStream('mt19937ar','Seed',seed);
    if uniform
        value = scale*(2*rand(stream,3,1)-1);
    else
        value = scale*randn(stream,3,1);
    end
end
end


function Sensors = SAD53_Mag_Init(Sensors, options)
% PEGASUS-30K bench parameters. All random streams are local.
arguments
    Sensors (1,1) struct = struct()
    options.FixedSeeds (1,4) double {mustBeInteger,mustBeNonnegative,mustBeFinite} = 211:214
    options.NoiseSeeds (1,3) double {mustBeInteger,mustBeNonnegative,mustBeFinite} = 201:203
end
seeds = [options.FixedSeeds options.NoiseSeeds];
assert(numel(unique(seeds)) == numel(seeds) && all(seeds <= 2^31-1), ...
    'SAD53:Mag:Seeds','Magnetometer seeds must be distinct and within 0..2^31-1.');

m.model = 'NSS PEGASUS-30K';
m.fs_Hz = 10;
m.Ts = 1/m.fs_Hz;
m.range_nT = 60000;                        % Selected range option
m.resolution_nT = 8;                      % Bench value for datasheet <8 nT
m.noise_density_nT_rHz = 16;              % Bench value for datasheet <16 nT/sqrt(Hz)
m.noise_gain = m.noise_density_nT_rHz/sqrt(2);
m.noise_sigma_nT = m.noise_gain/sqrt(m.Ts);
m.noise_var_nT2 = m.noise_sigma_nT^2;
m.seed_n = options.NoiseSeeds;
m.seed_fixed = options.FixedSeeds;
m.quantize = true;

m.A_MB = eye(3);
m.mis_angles_rad = deg2rad(0.2/3)*draw(m.seed_fixed(1));
x = m.mis_angles_rad(1); y = m.mis_angles_rad(2); z = m.mis_angles_rad(3);
Rx = [1 0 0; 0 cos(x) sin(x); 0 -sin(x) cos(x)];
Ry = [cos(y) 0 -sin(y); 0 1 0; sin(y) 0 cos(y)];
Rz = [cos(z) sin(z) 0; -sin(z) cos(z) 0; 0 0 1];
m.A_mis = Rx*Ry*Rz;
assert(norm(m.A_mis*m.A_mis'-eye(3),'fro') < 1e-12 && ...
    abs(det(m.A_mis)-1) < 1e-12,'Invalid misalignment DCM.');

% Order xy, xz, yz. A positive angle increases separation beyond pi/2.
% Interpreting the datasheet limit as 3 sigma is a project assumption.
m.nonorth_angles_rad = deg2rad(1/3)*draw(m.seed_fixed(2));
g = -sin(m.nonorth_angles_rad);
gram = [1 g(1) g(2); g(1) 1 g(3); g(2) g(3) 1];
[~,notPositiveDefinite] = chol(gram);
assert(notPositiveDefinite == 0,'Incompatible sensitive-axis angles.');
% Symmetric positive root: unit rows with the prescribed Gram matrix and
% identity rotation in the polar decomposition.
m.O_nonorth = sqrtm(gram);

m.scale = (0.001/3)*draw(m.seed_fixed(3));
m.M_scale = diag(1 + m.scale);
m.b0 = (150/3)*draw(m.seed_fixed(4));      % Residual after calibration [nT]
Sensors.Mag = m;
end

function sample = draw(seed)
stream = RandStream('mt19937ar','Seed',seed);
sample = randn(stream,3,1);
end


function lines = SAD53_IGRF14_lines()
% IGRF-14 original 2025 coefficients and 2025-30 secular variation, nT.
% Source: igrf14coeffs.txt preserved in project archive.
lines = {
    'g/h n m 2025.0 2025-30';
    'g 1 0 -29350.0 12.6';
    'g 1 1 -1410.3 10.0';
    'h 1 1 4545.5 -21.5';
    'g 2 0 -2556.2 -11.2';
    'g 2 1 2950.9 -5.3';
    'h 2 1 -3133.6 -27.3';
    'g 2 2 1648.7 -8.3';
    'h 2 2 -814.2 -11.1';
    'g 3 0 1360.9 -1.5';
    'g 3 1 -2404.2 -4.4';
    'h 3 1 -56.9 3.8';
    'g 3 2 1243.8 0.4';
    'h 3 2 237.6 -0.2';
    'g 3 3 453.4 -15.6';
    'h 3 3 -549.6 -3.9';
    'g 4 0 894.7 -1.7';
    'g 4 1 799.6 -2.3';
    'h 4 1 278.6 -1.3';
    'g 4 2 55.8 -5.8';
    'h 4 2 -134.0 4.1';
    'g 4 3 -281.1 5.4';
    'h 4 3 212.0 1.6';
    'g 4 4 12.0 -6.8';
    'h 4 4 -375.4 -4.1';
    'g 5 0 -232.9 0.6';
    'g 5 1 369.0 1.3';
    'h 5 1 45.3 -0.5';
    'g 5 2 187.2 0.0';
    'h 5 2 220.0 2.1';
    'g 5 3 -138.7 0.7';
    'h 5 3 -122.9 0.5';
    'g 5 4 -141.9 2.3';
    'h 5 4 42.9 1.7';
    'g 5 5 20.9 1.0';
    'h 5 5 106.2 1.9';
    'g 6 0 64.3 -0.2';
    'g 6 1 63.8 -0.3';
    'h 6 1 -18.4 0.3';
    'g 6 2 76.7 0.8';
    'h 6 2 16.8 -1.6';
    'g 6 3 -115.7 1.2';
    'h 6 3 48.9 -0.4';
    'g 6 4 -40.9 -0.8';
    'h 6 4 -59.8 0.8';
    'g 6 5 14.9 0.4';
    'h 6 5 10.9 0.7';
    'g 6 6 -60.8 0.9';
    'h 6 6 72.8 0.9';
    'g 7 0 79.6 -0.1';
    'g 7 1 -76.9 -0.1';
    'h 7 1 -48.9 0.6';
    'g 7 2 -8.8 -0.1';
    'h 7 2 -14.4 0.5';
    'g 7 3 59.3 0.5';
    'h 7 3 -1.0 -0.7';
    'g 7 4 15.8 -0.1';
    'h 7 4 23.5 0.0';
    'g 7 5 2.5 -0.8';
    'h 7 5 -7.4 -0.9';
    'g 7 6 -11.2 -0.8';
    'h 7 6 -25.1 0.5';
    'g 7 7 14.3 0.9';
    'h 7 7 -2.2 -0.3';
    'g 8 0 23.1 -0.1';
    'g 8 1 10.9 0.2';
    'h 8 1 7.2 -0.3';
    'g 8 2 -17.5 0.0';
    'h 8 2 -12.6 0.4';
    'g 8 3 2.0 0.4';
    'h 8 3 11.5 -0.3';
    'g 8 4 -21.8 -0.1';
    'h 8 4 -9.7 0.4';
    'g 8 5 16.9 0.3';
    'h 8 5 12.7 -0.5';
    'g 8 6 14.9 0.1';
    'h 8 6 0.7 -0.6';
    'g 8 7 -16.8 0.0';
    'h 8 7 -5.2 0.3';
    'g 8 8 1.0 0.3';
    'h 8 8 3.9 0.2';
    'g 9 0 4.7 0.0';
    'g 9 1 8.0 0.0';
    'h 9 1 -24.8 0.0';
    'g 9 2 3.0 0.0';
    'h 9 2 12.1 0.0';
    'g 9 3 -0.2 0.0';
    'h 9 3 8.3 0.0';
    'g 9 4 -2.5 0.0';
    'h 9 4 -3.4 0.0';
    'g 9 5 -13.1 0.0';
    'h 9 5 -5.3 0.0';
    'g 9 6 2.4 0.0';
    'h 9 6 7.2 0.0';
    'g 9 7 8.6 0.0';
    'h 9 7 -0.6 0.0';
    'g 9 8 -8.7 0.0';
    'h 9 8 0.8 0.0';
    'g 9 9 -12.8 0.0';
    'h 9 9 9.8 0.0';
    'g 10 0 -1.3 0.0';
    'g 10 1 -6.4 0.0';
    'h 10 1 3.3 0.0';
    'g 10 2 0.2 0.0';
    'h 10 2 0.1 0.0';
    'g 10 3 2.0 0.0';
    'h 10 3 2.5 0.0';
    'g 10 4 -1.0 0.0';
    'h 10 4 5.4 0.0';
    'g 10 5 -0.5 0.0';
    'h 10 5 -9.0 0.0';
    'g 10 6 -0.9 0.0';
    'h 10 6 0.4 0.0';
    'g 10 7 1.5 0.0';
    'h 10 7 -4.2 0.0';
    'g 10 8 0.9 0.0';
    'h 10 8 -3.8 0.0';
    'g 10 9 -2.6 0.0';
    'h 10 9 0.9 0.0';
    'g 10 10 -3.9 0.0';
    'h 10 10 -9.0 0.0';
    'g 11 0 3.0 0.0';
    'g 11 1 -1.4 0.0';
    'h 11 1 0.0 0.0';
    'g 11 2 -2.5 0.0';
    'h 11 2 2.8 0.0';
    'g 11 3 2.4 0.0';
    'h 11 3 -0.6 0.0';
    'g 11 4 -0.6 0.0';
    'h 11 4 0.1 0.0';
    'g 11 5 0.0 0.0';
    'h 11 5 0.5 0.0';
    'g 11 6 -0.6 0.0';
    'h 11 6 -0.3 0.0';
    'g 11 7 -0.1 0.0';
    'h 11 7 -1.2 0.0';
    'g 11 8 1.1 0.0';
    'h 11 8 -1.7 0.0';
    'g 11 9 -1.0 0.0';
    'h 11 9 -2.9 0.0';
    'g 11 10 -0.1 0.0';
    'h 11 10 -1.8 0.0';
    'g 11 11 2.6 0.0';
    'h 11 11 -2.3 0.0';
    'g 12 0 -2.0 0.0';
    'g 12 1 -0.1 0.0';
    'h 12 1 -1.2 0.0';
    'g 12 2 0.4 0.0';
    'h 12 2 0.6 0.0';
    'g 12 3 1.2 0.0';
    'h 12 3 1.0 0.0';
    'g 12 4 -1.2 0.0';
    'h 12 4 -1.5 0.0';
    'g 12 5 0.6 0.0';
    'h 12 5 0.0 0.0';
    'g 12 6 0.5 0.0';
    'h 12 6 0.6 0.0';
    'g 12 7 0.5 0.0';
    'h 12 7 -0.2 0.0';
    'g 12 8 -0.1 0.0';
    'h 12 8 0.8 0.0';
    'g 12 9 -0.5 0.0';
    'h 12 9 0.1 0.0';
    'g 12 10 -0.2 0.0';
    'h 12 10 -0.9 0.0';
    'g 12 11 -1.2 0.0';
    'h 12 11 0.1 0.0';
    'g 12 12 -0.7 0.0';
    'h 12 12 0.2 0.0';
    'g 13 0 0.2 0.0';
    'g 13 1 -0.9 0.0';
    'h 13 1 -0.9 0.0';
    'g 13 2 0.6 0.0';
    'h 13 2 0.7 0.0';
    'g 13 3 0.7 0.0';
    'h 13 3 1.2 0.0';
    'g 13 4 -0.2 0.0';
    'h 13 4 -0.3 0.0';
    'g 13 5 0.5 0.0';
    'h 13 5 -1.3 0.0';
    'g 13 6 0.1 0.0';
    'h 13 6 -0.1 0.0';
    'g 13 7 0.7 0.0';
    'h 13 7 0.2 0.0';
    'g 13 8 0.0 0.0';
    'h 13 8 -0.2 0.0';
    'g 13 9 0.3 0.0';
    'h 13 9 0.5 0.0';
    'g 13 10 0.2 0.0';
    'h 13 10 0.6 0.0';
    'g 13 11 0.4 0.0';
    'h 13 11 -0.6 0.0';
    'g 13 12 -0.5 0.0';
    'h 13 12 -0.3 0.0';
    'g 13 13 -0.4 0.0';
    'h 13 13 -0.5 0.0';
};
end
