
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
