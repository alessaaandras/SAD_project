
clear; clc;

%% 1. Dati del satellite

% Masse
mb = 905;          % [kg] - Mass Bus + telescope + CMG
mp = 25;           % [kg] - Mass for a single Pannel
M  = mb + 3 * mp;

% Exagonal Bus dimensions
R = 0.854;         % [m] - Radius
h = 1.85;          % [m] - Height 

% Solar Pannels Dimensions
a  = 1.35;              % [m] - Length
b  = 1.00;              % [m] - Width
zp = -0.20;             % [m] - Distance from bus centre
rp = R * cos(pi / 6) + a/2; % [m] - Radial Distance from pannel centre

%% 2. Mass centre of the satellite

zG = (3*mp*zp)/M;

%% 3. Momenti d'inerzia del bus

Jzz_bus = (5/12)*mb*R^2;

Jxx_bus = mb*h^2/12 + Jzz_bus/2 ...
    + mb*zG^2;

%% 4. Momenti d'inerzia dei tre pannelli

Jxx_pan = (3/2)*mp*(a^2+b^2)/12 ...
    + (3/2)*mp*rp^2 ...
    + 3*mp*(zp-zG)^2;

Jzz_pan = 3*mp*((a^2+b^2)/12 + rp^2);

%% 5. Matrice d'inerzia totale

Jxx = Jxx_bus + Jxx_pan;
Jyy = Jxx;
Jzz = Jzz_bus + Jzz_pan;

J = diag([Jxx, Jyy, Jzz]);

disp('Centro di massa zG [m]:');
disp(zG);

disp('Matrice di inerzia [kg*m^2]:');
disp(J);
