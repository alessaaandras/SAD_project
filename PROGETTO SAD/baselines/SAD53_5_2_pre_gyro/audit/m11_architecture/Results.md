# SAD-53 — Risultati H01–H06

**16 dicembre 2026 · H01–H06 PASS.** Due modelli con architettura D-M11-09, MATLAB R2026b Update 1 (26.2.0.3433840) e Simulink 26.2 su macOS Apple Silicon. Tre orbite da 59.190 tick e replay dell’intera orbita.

| ID | Criterio sintetico | Risultato misurato | Esito |
|---|---|---|---|
| H01 | Cinque rami per modello, struttura identica e contratti compilati | 5 rami per SLX, 10 blocchi per SLX, 11/11 contratti identici e compilati; ode4/0,1 s. | **PASS** |
| H02 | expm e prodotto composto entro 1e−12 e 1e−10°, flag, gating e hold | 8 configurazioni, max versore 3.331e-16, angoli 2.132e-14°, 0 righe al bordo, hold esatto; transizioni su tutti i sensori. | **PASS** |
| H03 | Banco OFF e raw esatti, ON entro H02, tempi identici | OFF e raw esatti, anche contro Run 03; ON max versore 3.331e-16, angoli 1.421e-14°, cambi a bordo 0. | **PASS** |
| H04 | Orbita OFF esatta, invarianti e raw identici, ON entro H02 | 59.190 tick, OFF esatto, invarianti e 10 raw esatti. ON vs M11.8: versori 3.331e-16, angoli 2.132e-14°, bordo 0; expm 3.331e-16. | **PASS** |
| H05 | Replay e replica, confronto dei versori e RNG | Replay Δt 0 s, nominale 0, reale 0, angoli 0°; flag, raw, replica esatti, RNG invariato. | **PASS** |
| H06 | Conteggi e P95 coerenti con M11.8 | 38.736 tick in luce coperti, 20.454 in ombra; SS2 perde 51 tick coperti da SS4; P95 0.086608096° / 0.127255259°, Δ 0°. | **PASS** |

La copertura in luce è 100% in entrambe le configurazioni, per i 38.736 tick illuminati. L’eclissi contiene 20.454 tick indisponibili, con angoli nulli. In ON SS2 passa da 16.191 a 16.140 osservazioni. SS4 copre tutti i 38.736 tick illuminati. Le altre unità non hanno osservazioni valide su questa orbita, mentre le prove al banco esercitano tutti e cinque i sensori. I P95 sono 0,0866080963037712° per SS2 e 0,127255258860003° per SS4, identici al riferimento M11.8 con l’interpolazione lineare dei ranghi.

I test fuori e sul bordo della fixture producono zero nuovi cambi di flag al bordo fra i modelli. RV-01 resta aperto per i rifiuti storici riprodotti in M11.6. I file bench-edge.tsv e bench-old-new-edge.tsv riportano soltanto le discrepanze rilevate e contengono le intestazioni senza righe di dati. I valori sono diagnostici per le direzioni e i montaggi provati.

Il primo layout è stato riorganizzato per separare i blocchi e rendere leggibili le etichette dell’immagine. Durante il primo confronto diagnostico è stato corretto l’indice del driver risultati. Le orbite, il replay e il banco sono stati ripetuti sugli SLX con il layout definitivo. Nei run finali la copia M11.6 è caricata per percorso assoluto con l’omonimo operativo fuori dal path. I tentativi precedenti restano nel runtime. [Rapporto e riproduzione](Report.md)
