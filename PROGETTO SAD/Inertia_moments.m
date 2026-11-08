
clear; clc;

%% 1. Dati del satellite

% Masse [kg]
mb = 905;          % Bus + telescopio + CMG
mp = 25;           % Singolo pannello
M = mb + 3*mp;

% Bus esagonale [m]
R = 0.854;         % Raggio circoscritto
h = 1.85;          % Altezza

% Pannelli solari [m]
a = 1.35;          % Lunghezza radiale
b = 1.00;          % Larghezza
zp = -0.20;        % Quota rispetto al centro del bus

% Distanza radiale del centro dei pannelli
rp = R*cos(pi/6) + a/2;

%% 2. Centro di massa del satellite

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
