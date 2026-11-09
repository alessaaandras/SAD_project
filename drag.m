%% AERODYNAMIC DRAG ESTIMATION

% Stimiamo la drag con la formula
% M_drag=(1/2)*rho*CD*Amax*vmax^2*dmax
clear;
clc;

%PARAMETRI ORBITALI

mu = 398600.4418;   
RE = 6378.137;      
h = 694;            

a = RE + h;         % raggio orbita circolare

wE = 7.2921159e-5;  % velocita' angolare terrestre [rad/s]

vOrb = sqrt(mu/a)*1000; % moltiplichiamo per 1000 per avere in m/s
%per calcolare la drag dobbiamo consoderare la velocità relativa
% vrel=vsat-vatm
% consideriamo il limite superiore per eccesso e sappiamo sicuramente che
% ||vrel||<=||vsat||+||vorb||

% velocità dell'atmosfera in orbita
vAtmMax = wE*a*1000;

vMax = ceil((vOrb + vAtmMax)/100)*100;


%GEOMETRIA 

R = 0.854;          % Raggio circoscritto del bus [m]
H = 1.85;           % Altezza del bus [m]

Lp = 1.35;          % Lunghezza radiale pannello [m]
Wp = 1.00;          % Larghezza pannello [m]

zp = -0.20;         % Altezza del piano pannelli [m]
zG = -0.0153061;    % Altezza del centro di massa [m]


% AREA PROIETTATA CONSERVATIVA

% Area di una base esagonale regolare.

Abase = (3*sqrt(3)/2)*R^2;

% Limite superiore della sagoma laterale del bus.
% Larghezza massima = 2R; altezza = H.

Alaterale = 2*R*H;

% Area complessiva dei tre pannelli solari.

Apannelli = 3*Lp*Wp;

% Sommiamo i contributi massimi.
% In realta' non sono tutti massimi simultaneamente:
% questa scelta sovrastima l'area proiettata.

Amax = Abase + Alaterale + Apannelli;


% BRACCIO MASSIMO DELLA FORZA

% apotema dell'esagono:
% distanza dal centro alla faccia laterale.

apotema = R*cos(pi/6);

% posizione radiale del centro di ciascun pannello.

rp = apotema + Lp/2;

% Distanza fra il centro di massa e il vertice
% esterno piu' lontano di un pannello.
%
% Componenti della distanza:
% - radiale: rp + Lp/2
% - tangenziale: Wp/2
% - verticale: zp - zG

dPannello = sqrt((rp + Lp/2)^2+(Wp/2)^2+(zp-zG)^2 );

% Distanza del vertice piu' lontano del bus rispetto al centro di massa.
dBus = sqrt(R^2 + (H/2 + abs(zG))^2);

% Scegliamo la distanza geometrica maggiore.

dMax = max(dBus,dPannello);


%PARAMETRI AERODINAMICI

% Coefficiente di resistenza aerodinamica

CD = 2.2;

% Densita' atmosferica a 694 km.
% NON e' ancora il massimo verificato della missione.

rho = 1e-13;        % [kg/m^3]


% FORZA AERODINAMICA 

FdragMax = 0.5*rho*CD*Amax*vMax^2;


%MOMENTO AERODINAMICO 

MdragMax = FdragMax*dMax;


% VISUALIZZAZIONE RISULTATI

fprintf('\n--- SAD-53 | DRAG ---\n');

fprintf('Velocita orbitale = %.2f m/s\n',vOrb);
fprintf('Velocita atmosferica massima = %.2f m/s\n',vAtmMax);
fprintf('Velocita limite = %.0f m/s\n',vMax);

fprintf('Area base = %.3f m^2\n',Abase);
fprintf('Area laterale limite = %.3f m^2\n',Alaterale);
fprintf('Area pannelli = %.3f m^2\n',Apannelli);
fprintf('Area totale limite = %.3f m^2\n',Amax);

fprintf('Braccio massimo = %.3f m\n',dMax);

fprintf('Forza Drag limite = %.3e N\n',FdragMax);
fprintf('Momento Drag limite = %.3e N*m\n',MdragMax);
