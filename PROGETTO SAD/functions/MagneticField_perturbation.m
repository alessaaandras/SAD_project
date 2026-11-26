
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
