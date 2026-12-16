%% SAD-53 | INITIALIZATION

scriptFolder = fileparts(mfilename('fullpath'));

addpath(fullfile(scriptFolder,'functions'));
addpath(fullfile(scriptFolder,'functions','m_mag_functions'));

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
igrfFile = fullfile(scriptFolder,'igrf14coeffs.txt');

[g_matrix,h_matrix] = ...
    SAD53_readIGRF14(igrfFile,yearDecimal);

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
addpath(fullfile(scriptFolder,'SUN_SENSORS'));
Sensors.Sun = initSunSensors(getenv('SAD53_SUN_MISALIGNMENT'));

%% ASTRIX NS gyro parameters
addpath(fullfile(scriptFolder,'GYROSCOPE'));
% Reserve distinct mission seeds across the Sun and gyro configurations.
gyroSensors = SAD53_Gyro_Init(Seeds=[111 112 113 123 124 125 456 457 458]);
Sensors.Gyro = gyroSensors.Gyro;
clear gyroSensors

%% PEGASUS-30K magnetometer parameters
addpath(fullfile(scriptFolder,'MAGNETOMETER'));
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
SAD53_Sensors_Init;
sun = Sensors.Sun;
end
