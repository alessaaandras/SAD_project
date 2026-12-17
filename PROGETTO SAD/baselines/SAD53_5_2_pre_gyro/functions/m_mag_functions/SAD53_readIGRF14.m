
function [g_matrix,h_matrix] = SAD53_readIGRF14(filename,yearDecimal)

% Legge i coefficienti IGRF-14 al 2025 e li aggiorna
% all'epoca della missione tramite variazione secolare.
%
% Output: matrici 14x14 con coefficienti in nT.

if yearDecimal < 2025 || yearDecimal > 2030
    error('Epoca fuori dall''intervallo IGRF 2025-2030.');
end

% Leggiamo il file e lo dividiamo in righe
lines = regexp(fileread(filename),'\r\n|\n|\r','split');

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
