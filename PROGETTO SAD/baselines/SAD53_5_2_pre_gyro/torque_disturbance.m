%% SAD-53 | DISTURBANCE TORQUE ANALYSIS
clear; clc; close all;

scriptFolder = fileparts(mfilename('fullpath'));

addpath(fullfile(scriptFolder,'functions'));
addpath(fullfile(scriptFolder,'functions','m_mag_functions'));

%% 1. ORBITAL PARAMETERS

% Earth constants
mu = 398600.4418;        % [km^3/s^2]
RE = 6378.137;           % [km]
J2 = 1.08263e-3;

% Orbit
h = 694;                 % [km]
a = RE + h;              % [km]
e = 0;

n = sqrt(mu/a^3);        % [rad/s]
T = 2*pi/n;              % [s]
vc = sqrt(mu/a);         % [km/s]

% SSO parameters
LTDN = 10.5;
alphaSun0 = 0;           % [deg]
u0 = pi;

RAAN_deg = mod(alphaSun0 + 15*(LTDN-12)-180,360);
RAAN = deg2rad(RAAN_deg);

secondsPerDay = 86400;

% Inclination
rateSSO = 360/365.2422;

options = odeset('RelTol',1e-12,'AbsTol',1e-12);

rateFunction = @(iDeg) nodalRateJ2( ...
    iDeg,RAAN,u0,a,vc,mu,RE,J2,options);

iDeg = fzero(@(iDeg) rateFunction(iDeg)-rateSSO, ...
    [98.0 98.2]);

i = deg2rad(iDeg);

%% 2. ORBIT PROPAGATION

[r0,v0] = circularStateECI(a,vc,i,RAAN,u0);

y0 = [r0;v0];

nOrbits = 2;
tEnd = nOrbits*T;

tspan = linspace(0,tEnd,1200*nOrbits+1);

[tOrbit,YOrbit] = ode113( ...
    @(t,y) twoBodyJ2(t,y,mu,RE,J2), ...
    tspan,y0,options);

rN = YOrbit(:,1:3);
vN = YOrbit(:,4:6);

%% 3. SATELLITE PARAMETERS

J_B = inertiaMomentsMatrix();

% Sun geometry
tropicalYearDays = 365.2422;
omegaSun = 2*pi/(tropicalYearDays*secondsPerDay);
epsilon = deg2rad(23.4393);

% Nominal attitude: +Z_B towards the Sun

%% 4. GRAVITY GRADIENT

N = length(tOrbit);  % number of propagation instants

M_GG_B = zeros(N,3);

for k = 1:N % for any isntat we have  to update the orbital position, 
    % the direction of the sun, the DCM and the moment

    t = tOrbit(k);

    % Sun direction in ECI
    lambdaSun = omegaSun*t;
 %unit vector pointing towards the sun
    sN = [cos(lambdaSun);
        cos(epsilon)*sin(lambdaSun);
        sin(epsilon)*sin(lambdaSun)];
    % at initial time we have [1,0,0]
    sN = sN/norm(sN);

    % Ideal Sun-pointing attitude
    zB_N = sN; % Zb points toward the sun

    yB_N = cross([0;0;1],zB_N); % Z_N, poiting toward CNP, cross ZB_n
    % Z_N is perpendicular to the direction of the SUn
    yB_N = yB_N/norm(yB_N);

    xB_N = cross(yB_N,zB_N);
    %these were the axis expressed in the inertial reference 
    A_BN = [xB_N';
        yB_N';
        zB_N']; 
    % [0 0 -1
    %  0 1 0
    %  1 0 0] at initial t

    % Position in body frame
    r_vec_N = rN(k,:)';
    r = norm(r_vec_N);

    r_hat_B = A_BN*(r_vec_N/r); %direzione radiale nel Body frame

    % Gravity Gradient torque
    M_GG_B(k,:) = ...
        (3*mu/r^3 * cross(r_hat_B,J_B*r_hat_B))';

end

%% GRAVITY GRADIENT RESULTS

M_GG_mag = vecnorm(M_GG_B,2,2);

% peak of GG over the two orbit (abs value)
M_GG_peak = max(M_GG_mag);

% importance of GG over the entire orbit
M_GG_RMS = sqrt( ...
    trapz(tOrbit,M_GG_mag.^2)/ ...
    (tOrbit(end)-tOrbit(1)));

% Theoretical worst case
I_principal = eig(J_B);

Imax = max(I_principal);
Imin = min(I_principal);

r_mag = vecnorm(rN,2,2);

% worst M_GG by taking the most unfavoured orientation
M_GG_wc = max( ...
    3*mu./(2*r_mag.^3)*(Imax-Imin));

fprintf('\n--- GRAVITY GRADIENT ---\n');
fprintf('Nominal peak: %.6e Nm\n',M_GG_peak);
fprintf('Nominal RMS:  %.6e Nm\n',M_GG_RMS);
fprintf('Worst case:   %.6e Nm\n',M_GG_wc);

figure;

plot(tOrbit/60,M_GG_mag,'LineWidth',1.5);
hold on;
yline(M_GG_wc,'r--','Worst case');

grid on;
xlabel('Time [min]');
ylabel('Torque [Nm]');
title('Gravity Gradient - Sun-pointing');

legend('Nominal','Worst case');




%% 5. SOLAR RADIATION PRESSURE (SRP)


%% 5. PRELIMINARY SRP - WORST-CASE ORIENTATION
%
% OBIETTIVO:
% Determinare il massimo momento SRP considerando
% tutte le possibili direzioni del Sole nel body frame.
%
% Manteniamo fisse:
% - geometria del satellite
% - posizione del centro di massa
% - proprietà ottiche delle superfici
%
% Cerchiamo l'orientamento che massimizza:
% norm(M_SRP_B)
%
% Assumiamo il satellite completamente illuminato.
% Non consideriamo auto-ombreggiamento e penombra.


%% 5.1 GEOMETRIA DEL BUS

R_bus = 0.854;           % Raggio circoscritto [m]
h_bus = 1.85;            % Altezza del bus [m]

apothem = R_bus*cosd(30);

% Normali delle sei facce laterali
phi_hex = deg2rad(0:60:300);

N_side = [cos(phi_hex);
          sin(phi_hex);
          zeros(1,6)];

% Aggiungiamo le due basi
N_body = [N_side, [0;0;1], [0;0;-1]];

% Aree
A_side = R_bus*h_bus;
A_cap = 3*sqrt(3)/2*R_bus^2;

A_body = [A_side*ones(1,6), A_cap, A_cap];

% Centri delle superfici del bus
rF_body = [apothem*N_side, ...
           [0;0;h_bus/2], ...
           [0;0;-h_bus/2]];


%% 5.2 GEOMETRIA DEI PANNELLI

a_pan = 1.35;            % Lunghezza radiale [m]
b_pan = 1.00;            % Larghezza [m]
z_pan = -0.20;           % Quota pannelli [m]

% Distanza radiale del centro dei pannelli
r_pan = apothem+a_pan/2;

% Tre pannelli separati da 120 gradi
phi_pan = deg2rad([0 120 240]);

% Centri dei pannelli
rPanelCenters = [r_pan*cos(phi_pan);
                 r_pan*sin(phi_pan);
                 z_pan*ones(1,3)];

% Normali superiore e inferiore
N_panel = repmat([0 0;0 0;1 -1],1,3);

% Aree delle sei facce
A_panel = a_pan*b_pan*ones(1,6);

% Centri delle sei facce
rF_panel = repelem(rPanelCenters,1,2);


%% 5.3 MODELLO COMPLETO

% Ogni colonna rappresenta una superficie.

N_faces = [N_body,N_panel];      % 3x14
A_faces = [A_body,A_panel];      % 1x14
rF_faces = [rF_body,rF_panel];   % 3x14

% Coefficienti ottici fissati.
% Sono le ipotesi preliminari già adottate,
% NON valori verificati da datasheet.

rho_s = [0.5*ones(1,8),0.1*ones(1,6)];
rho_d = 0.1*ones(1,14);


%% 5.4 CENTRO DI MASSA
% Calcoliamo il braccio delle forze
mb = 905;
mp = 25;

zCM = 3*mp*z_pan/(mb+3*mp);

rCM_B = [0;0;zCM];

% Bracci delle 14 superfici rispetto al CM: centro delle facce - centro
% massa body
lever_faces = rF_faces-rCM_B;


%% 5.5 PRESSIONE SOLARE

Fe = 1358;              % [W/m^2]
c_light = 299792458;    % [m/s]

P_srp = Fe/c_light;     % [N/m^2]


%% 5.6 DIREZIONI SOLARI DA ANALIZZARE

% Facciamo variare la direzione solare
% rispetto al sistema body.
%
% theta: inclinazione rispetto a +Z_B
% phi: azimut nel piano X_B-Y_B
%
% Passo angolare di 1 grado.

theta_deg = 0:1:180;
phi_deg = 0:1:359;

[TH,PH] = ndgrid(deg2rad(theta_deg), ...
                 deg2rad(phi_deg));

% Costruiamo tutti i versori solari.
% Ogni colonna rappresenta una direzione.

sB_cases = [sin(TH(:)').*cos(PH(:)');
            sin(TH(:)').*sin(PH(:)');
            cos(TH(:)')];

nCases = size(sB_cases,2);


%% 5.7 CALCOLO DEI MOMENTI SRP

% Ogni colonna conterrà il momento totale
% relativo a una direzione solare.

M_SRP_cases = zeros(3,nCases);

% Analizziamo le 14 superfici.
%
% Per ciascuna superficie calcoliamo
% la forza per tutte le direzioni solari.

for j = 1:14

    % Normale della superficie
    nB = N_faces(:,j);

    % Coseno dell'angolo di incidenza
    cosInc = nB'*sB_cases;

    % Consideriamo solo i valori positivi:
    % una faccia non illuminata non produce forza.
    cosInc = max(cosInc,0);

    % Forza SRP secondo la formula di Bernelli.
    % Il risultato è una matrice 3xnCases.

    F_B = -P_srp*A_faces(j) .* ...
        cosInc .* ...
        ((1-rho_s(j))*sB_cases + ...
        nB*(2*rho_s(j)*cosInc + 2/3*rho_d(j)));

    % Braccio rispetto al centro di massa
    lever_B = lever_faces(:,j);

    % Momento prodotto dalla forza sulla superficie
    % per ciascuna direzione solare.
    M_j = cross(repmat(lever_B,1,nCases),F_B,1);

    % Sommiamo il contributo alla risultante
    M_SRP_cases = M_SRP_cases+M_j;

end


%% 5.8 RICERCA DEL WORST CASE

% Modulo del momento in ogni orientamento
M_SRP_mag = vecnorm(M_SRP_cases,2,1);

% Cerchiamo il valore più grande
[M_SRP_wc,indexWC] = max(M_SRP_mag);

% Recuperiamo la direzione corrispondente
thetaWC = rad2deg(TH(indexWC));
phiWC = rad2deg(PH(indexWC));

% Momento vettoriale nel worst case
M_SRP_wc_B = M_SRP_cases(:,indexWC);


%% 5.9 RISULTATI

fprintf('\n--- SRP WORST CASE ---\n');

fprintf('Worst-case torque: %.6e Nm\n',M_SRP_wc);

fprintf('Theta worst case: %.2f deg\n',thetaWC);
fprintf('Phi worst case: %.2f deg\n',phiWC);

disp('Torque vector in Body frame [Nm]:');
disp(M_SRP_wc_B);


%% 5.10 GRAFICO

% Mappa del modulo del momento SRP in funzione
% degli angoli che definiscono la direzione solare.

M_map = reshape(M_SRP_mag,size(TH));

figure('Name','SRP Worst-Case Orientation');

imagesc(phi_deg,theta_deg,M_map);

axis xy;
colorbar;
hold on;

% Evidenziamo l'orientamento più sfavorevole
plot(phiWC,thetaWC,'wx', ...
    'MarkerSize',12,'LineWidth',2);

xlabel('Azimuth phi [deg]');
ylabel('Inclination theta [deg]');

title('SRP Torque - Worst-Case Orientation');


%% 6. PRELIMINARY AERODYNAMIC DRAG - WORST CASE
%
% OBIETTIVO:
% Calcolare il massimo momento aerodinamico sul SAD-53.
%
% Consideriamo:
% - orbita a 694 km
% - atmosfera in rotazione con la Terra
% - coefficiente Cd conservativo
% - tutte le 14 superfici del satellite
% - orientamento più sfavorevole rispetto al flusso
%
% Valutiamo anche una densità 10 volte superiore
% come analisi di sensibilità.


%% 6.1 DENSITA' ATMOSFERICA

% Valori della tabella di Bernelli, slide 3.
% La tabella usa g/cm^3.
% Moltiplichiamo per 1000 per ottenere kg/m^3.

rho690 = 3.10e-17 * 1000;    % [kg/m^3] a 690 km
rho700 = 2.82e-17 * 1000;    % [kg/m^3] a 700 km

% Ricaviamo un'altezza di scala locale dai due valori.
% Questo consente un'interpolazione esponenziale
% vicino alla quota della nostra missione.

H = -10/log(rho700/rho690);  % [km]

% Quota effettiva del satellite durante le due orbite

hOrbit = vecnorm(rN,2,2)-RE;  % [km]

% Densità atmosferica lungo l'orbita
% Modello: rho = rho0*exp(-(h-h0)/H)

rhoOrbit = rho700*exp(-(hOrbit-700)/H);


%% 6.2 VELOCITA' RELATIVA ALL'ATMOSFERA

% La velocità orbitale non coincide con la velocità
% del satellite rispetto all'atmosfera.
%
% Assumiamo che l'atmosfera ruoti con la Terra.

omegaEarth = 7.292115e-5;   % [rad/s]

% Convertiamo posizione e velocità in unità SI

rN_m = rN*1000;             % [m]
vN_mps = vN*1000;           % [m/s]

% Velocità dell'atmosfera in ECI:
% v_atm = omega_Earth x r

omegaEarth_all = repmat( ...
    [0,0,omegaEarth],size(rN,1),1);

vAtm_N = cross(omegaEarth_all,rN_m,2);

% Velocità relativa satellite-atmosfera

vRel_N = vN_mps-vAtm_N;

% Modulo della velocità relativa a ogni istante

vRel_mag = vecnorm(vRel_N,2,2);


%% 6.3 PRESSIONE DINAMICA MASSIMA

% La pressione dinamica vale:
%
% q = (1/2)*rho*v_rel^2
%
% Calcoliamo q lungo le due orbite e ne
% ricaviamo il valore massimo.

qDrag = 0.5*rhoOrbit.*vRel_mag.^2;

qDrag_max = max(qDrag);

% Coefficiente aerodinamico conservativo
% secondo l'intervallo indicato da Bernelli.

Cd_wc = 2.6;


%% 6.4 ORIENTAMENTI DA ANALIZZARE

% Manteniamo fissa la geometria del satellite.
%
% Facciamo variare la direzione della velocità
% relativa nel sistema BODY.
%
% theta = angolo rispetto a +Z_B
% phi = azimut nel piano X_B-Y_B
%
% Come nella SRP, utilizziamo un passo di 1 grado.

thetaDrag_deg = 0:1:180;
phiDrag_deg = 0:1:359;

[TH_D,PH_D] = ndgrid( ...
    deg2rad(thetaDrag_deg), ...
    deg2rad(phiDrag_deg));

% Versori delle possibili velocità relative.
% Ogni colonna corrisponde a un orientamento.

vhatB_cases = [sin(TH_D(:)').*cos(PH_D(:)');
               sin(TH_D(:)').*sin(PH_D(:)');
               cos(TH_D(:)')];

% Numero di orientamenti analizzati

nCasesDrag = size(vhatB_cases,2);


%% 6.5 CALCOLO DELLA SUPERFICIE ESPOSTA

% Riutilizziamo:
%
% N_faces  : normali delle 14 superfici (3x14)
% A_faces  : aree delle 14 superfici (1x14)
% rF_faces : centri delle 14 superfici (3x14)
% rCM_B    : centro di massa del satellite
%
% La superficie frontale riceve il flusso
% aerodinamico.
%
% Calcoliamo per ogni superficie:
%
% cosInc = normale . direzione velocità relativa
%
% I valori negativi vengono posti a zero:
% le facce posteriori non ricevono drag diretto.

cosInc_Drag = max(0,N_faces'*vhatB_cases);

% Bracci rispetto al centro di massa

lever_faces = rF_faces-rCM_B;

% Moltiplichiamo ogni braccio per la propria area.
% Poi per i coseni d'incidenza.
%
% Il risultato è la somma pesata dei bracci
% delle superfici esposte per ogni orientamento.

weightedLever = (lever_faces.*A_faces)*cosInc_Drag;


%% 6.6 MOMENTO AERODINAMICO PER OGNI ORIENTAMENTO

% La forza aerodinamica è opposta alla velocità.
%
% Per ogni superficie:
%
% F_j = -q*Cd*A_j*cosInc_j*vhat_B
%
% Il momento totale è:
%
% M = somma(lever_j x F_j)
%
% Possiamo quindi prima sommare i bracci pesati
% e poi eseguire il prodotto vettoriale.
%
% Il risultato seguente contiene il momento
% geometrico, ancora senza q e Cd.

M_Drag_geometry = -cross( ...
    weightedLever,vhatB_cases,1);

% Modulo del momento geometrico per ciascun caso

M_Drag_geometry_mag = vecnorm(M_Drag_geometry,2,1);


%% 6.7 RICERCA DEL WORST CASE

% Cerchiamo l'orientamento che massimizza il
% modulo del momento aerodinamico.

[M_Drag_geom_max,indexDragWC] = ...
    max(M_Drag_geometry_mag);

% Recuperiamo gli angoli dell'orientamento peggiore.

thetaDragWC = rad2deg(TH_D(indexDragWC));
phiDragWC = rad2deg(PH_D(indexDragWC));

% Momento worst case con la densità del modello
% e Cd conservativo.

M_Drag_wc = qDrag_max*Cd_wc*M_Drag_geom_max;

% Vettore del momento nel body frame
% corrispondente all'orientamento peggiore.

M_Drag_wc_B = qDrag_max*Cd_wc * ...
    M_Drag_geometry(:,indexDragWC);


%% 6.8 SCENARIO DI SENSIBILITA' - DENSITA' x10

% La densità atmosferica è incerta.
%
% Per verificare la sensibilità del risultato
% consideriamo una densità dieci volte maggiore.
%
% ATTENZIONE:
% questo non è un limite atmosferico assoluto.

rhoFactor = 10;

M_Drag_stress = rhoFactor*M_Drag_wc;


%% 6.9 RISULTATI

fprintf('\n--- AERODYNAMIC DRAG - WORST CASE ---\n');

fprintf('Reference density at 694 km: %.6e kg/m^3\n', ...
    rho700*exp(-(694-700)/H));

fprintf('Maximum relative velocity: %.3f m/s\n', ...
    max(vRel_mag));

fprintf('Maximum dynamic pressure: %.6e N/m^2\n', ...
    qDrag_max);

fprintf('\nWorst-case torque: %.6e Nm\n',M_Drag_wc);

fprintf('Density x10 scenario: %.6e Nm\n', ...
    M_Drag_stress);

fprintf('\nWorst-case orientation:\n');
fprintf('Theta = %.2f deg\n',thetaDragWC);
fprintf('Phi   = %.2f deg\n',phiDragWC);

disp('Torque vector in body frame [Nm]:');
disp(M_Drag_wc_B);


%% 6.10 GRAFICO

% Rappresentiamo il momento worst case per
% tutte le direzioni della velocità relativa.

M_Drag_map = reshape( ...
    qDrag_max*Cd_wc*M_Drag_geometry_mag,size(TH_D));

figure('Name','Aerodynamic Drag - Worst Case');

imagesc(phiDrag_deg,thetaDrag_deg,M_Drag_map);

axis xy;
colorbar;
hold on;

% Segniamo l'orientamento più sfavorevole.

plot(phiDragWC,thetaDragWC,'wx', ...
    'MarkerSize',12,'LineWidth',2);

xlabel('Azimuth phi [deg]');
ylabel('Inclination theta [deg]');

title('Aerodynamic Drag - Worst-Case Orientation');



%% 7. PRELIMINARY MAGNETIC TORQUE - WORST CASE

% Epoca iniziale della missione
epochUTC = datetime(2027,3,20,20,25,0,'TimeZone','UTC');

% Convertiamo la data in anno decimale per IGRF-14
yearStart = datetime(2027,1,1,'TimeZone','UTC');
yearEnd   = datetime(2028,1,1,'TimeZone','UTC');

yearDecimal = 2027 + ...
    seconds(epochUTC-yearStart)/seconds(yearEnd-yearStart);

% File dei coefficienti ufficiali IGRF-14
scriptFolder = fileparts(mfilename('fullpath'));
if isempty(scriptFolder), scriptFolder = pwd; end

igrfFile = fullfile(scriptFolder,'igrf14coeffs.txt');

% Scarichiamo il file soltanto se non è già presente
if ~isfile(igrfFile)
    websave(igrfFile, ...
        'https://www.ngdc.noaa.gov/IAGA/vmod/coeffs/igrf14coeffs.txt');
end

% Leggiamo i coefficienti geomagnetici aggiornati al 2027
[g_matrix,h_matrix] = SAD53_readIGRF14(igrfFile,yearDecimal);

% Calcoliamo l'angolo siderale iniziale della Terra
theta_G0 = SAD53_GMST(epochUTC);

%% 7.1 CAMPO MAGNETICO LUNGO LE DUE ORBITE

% Il campo viene calcolato in ogni posizione orbitale
% mediante IGRF-14 e i polinomi di Legendre.

Nmag = length(tOrbit);
B_mag = zeros(Nmag,1);

for k = 1:Nmag

    % Posizione del satellite in ECI [m]
    r_inertial = rN(k,:)'*1000;

    % Tempo trascorso dall'epoca iniziale [s]
    t = tOrbit(k)-tOrbit(1);

    % Campo magnetico terrestre in ECI [nT]
    B_nT = MagneticField_perturbation( ...
        r_inertial,t,g_matrix,h_matrix,theta_G0);

    % Modulo del campo, convertito in Tesla
    B_mag(k) = norm(B_nT)*1e-9;

end

%% 7.2 WORST-CASE MAGNETIC TORQUE

% Massimo campo incontrato nelle due orbite
[B_max,index_Bmax] = max(B_mag);

% Dipolo magnetico residuo stimato secondo
% NASA SP-8018, Class II, non-spinning
m_sat = 980;                  % [kg]
m_res = 3.5e-3*m_sat;         % [A*m^2]

% Caso più sfavorevole: dipolo perpendicolare al campo
% |M| = |m|*|B|*sin(90°) = |m|*|B|
M_mag_wc = m_res*B_max;

%% 7.3 RISULTATI

fprintf('\n--- MAGNETIC TORQUE ---\n');
fprintf('Maximum B: %.6e T\n',B_max);
fprintf('Residual dipole: %.4f A*m^2\n',m_res);
fprintf('Worst-case torque: %.6e Nm\n',M_mag_wc);
fprintf('Time of max B: %.2f min\n', ...
    tOrbit(index_Bmax)/60);

%% 7.4 GRAFICO

figure('Name','Magnetic Torque - Worst Case');

plot(tOrbit/60,m_res*B_mag,'LineWidth',1.5);
hold on;
yline(M_mag_wc,'r--','Worst case');

grid on;
xlabel('Time [min]');
ylabel('Magnetic torque upper bound [Nm]');
title('Preliminary Magnetic Disturbance');


