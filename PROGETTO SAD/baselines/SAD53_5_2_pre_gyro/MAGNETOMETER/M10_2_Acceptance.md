# SAD-53 — Criteri del banco M10.2

**Rev. prova 1.0 · 12 dicembre 2026.** Criteri fissati prima di costruire ed eseguire il banco candidato. La lettura MATLAB preliminare del MAT storico è un preflight.

## Contratto

Ingressi finiti `B_N` double 3×1 [T], campo in inerziale N, e `A_BN` double 3×3, DCM propria passiva N→B. La misura `B_M_meas` e la verità di confronto `B_M_ideal` sono double 3×1 [T], espresse rispetto agli assi nominali M. La verità usa il montaggio nominale B→M. La misura include montaggio reale, proiezioni sugli assi sensibili, scale per asse, bias, rumore, arrotondamento e clipping. Una rotazione passiva N→B di +90° su z porta +x_N su −y_B. I calcoli interni sono in nT. La diagnostica comprende due boolean scalari. `Mag_inRangeTruth` confronta il valore analogico simulato campionato prima del quantizzatore con il range per asse, bordi inclusi. `Mag_available` rappresenta campioni disponibili dal primo tick nell’ipotesi di funzionamento continuo. Lo stato hardware, la latenza, lo stato di salute e la disponibilità da telemetria richiedono un contratto di interfaccia del dispositivo.

Campioni a t=0 e ogni 0,1 s, offset zero. Valore iniziale acquisito al primo tick, errori fissi per tutta la simulazione e innovazioni bianche per asse. Lo ZOH ideale usa la stessa griglia della misura. Gli stati interni sono il mantenimento discreto e lo stato del generatore del rumore. Il banco usa FixedStepDiscrete a 0,05 s e due fixture discreti indipendenti. L’inclinazione, la posizione orbitale e le funzioni geomagnetiche sono usate solo dal generatore offline e non costituiscono stati del banco.

| ID | Accettazione quantitativa |
|---|---|
| T01 | SHA-256 dei quattro incoming magnetometro conformi alla provenienza. Corrispondenza univoca di init, libreria e banco, percorso incoming assente dal path. Compilazione riuscita. Porte con forme, tipi, unità e rate dichiarati. |
| T02 | Zero e vettori triassiali noti con scala e bias neutri, rumore e quantizzazione disattivati. Confronto ingresso, valore interno in nT, misura e riferimento ideale in T. |
| T03 | Caso z +90° con [10000;20000;30000] nT → [20000;−10000;30000] nT. Secondo caso con B→M +90° su x e le stesse condizioni → [20000;30000;10000] nT. |
| T04 | Separare rotazione di montaggio e non ortogonalità in Simulink. Residuo DCM Frobenius e scarto del determinante ≤1e−12. Angoli da prodotti scalari entro 1e−10 rad dai tre errori estratti. 4.000 seed locali distinti, deviazione standard entro ±5% da 1°/3, media entro 4 errori standard, correlazioni assolute ≤0,06. |
| T05 | Casi separati di scala con segni misti e bias costante su ingressi noti, entro la tolleranza deterministica. |
| T06 | 12.500 tick, 3 assi. σ teorica 35,77708764 nT. Media per asse entro 4σ/√N, deviazione standard entro ±5%, correlazioni incrociate e autocorrelazioni al lag 1 entro ±0,05. Le soglie corrispondono circa a 4, 7,9 e 5,6 errori standard sotto il modello gaussiano indipendente. Una replica a seed identici è verificata in T10. |
| T07 | Ingressi variabili ogni 0,05 s, inclusa la DCM. Periodo e offset della misura verificati sulla griglia, errore temporale ≤64 eps all’ampiezza della finestra. Valore mantenuto esattamente sul mezzo tick. Gli ingressi nei mezzi tick non anticipano la nuova misura. |
| T08 | Arrotondamento a multipli di 8 nT, soglie ±4 nT e segni, clipping ±60000 nT, segnale in range, esattamente al limite e oltre il limite prima della quantizzazione. Disponibilità vera anche durante clipping. |
| T09 | Due periodi kepleriani sulla griglia del sensore con fixture J₂/IGRF14 documentata, DCM variabile e tutti gli errori attivi. Confronto con riferimento MATLAB a partire da campo, DCM, parametri e innovazioni registrate. Verificare anche la verità ideale, i flag e la finitezza. |
| T10 | Due inizializzazioni identiche, due simulazioni T06 identiche bit per bit e sequenza diversa usando altri seed. Stato RNG globale invariato dopo init e simulazione. |

Tolleranza deterministica 1e−7 nT equivalenti per i confronti numerici, pari a 1e−16 T. Nei punti di mezzo livello T08 la conversione T→nT è controllata in modo che il valore analogico raggiunga il tie esatto.

## CFG-02

Ispezione MATLAB di forma, tempo, metadati, grandezze e confronto cartesiano con il candidato J₂/IGRF14 alla griglia storica. Riportare scarto per componente e RMSE vettoriale senza adattare frame o epoca. Un’identità numerica entro 1e−6 nT qualificherebbe il candidato sulle ipotesi dichiarate. Per ricostruire la provenienza storica occorrono generatore originale e configurazione tracciabile anche in caso di identità numerica.
