# SAD-53 — Risultati M11.6

**15 dicembre 2026 · Run 03 · 13 PASS su 13.** MATLAB R2026b Update 1 (26.2.0.3433840), Simulink 26.2, macOS MACA64. Esecuzione formale 13:01:55–13:02:21 Europe/Rome, 25,72 s misurati dal driver. Il manifest dei sorgenti coincide con quello acquisito prima della prova.

| ID | Criterio sintetico | Risultato misurato | Esito |
|---|---|---|---|
| T01 | Difetto di ortogonalità ≤ 1e−12 sulle 15 DCM | max Frobenius 3.48e-16 | **PASS** |
| T02 | Determinante e norma entro 1e−12, identità esatta a zero | max det 3.33e-16, norma 2.22e-16, zero esatto 1 | **PASS** |
| T03 | Versori entro 1e−12, segni ± sui tre assi e angoli prossimi a zero | max errore versore 0, segni 1 | **PASS** |
| T04 | Ordine diretto entro 1e−12, inverso a oltre 1e−3 | max Frobenius 1.11e-16, min ordine inverso 0.0075818 | **PASS** |
| T05 | Angoli validi entro 1e−10° a rumore disattivato | max 2.13e-14 deg override, 1.42e-14 deg nominale attivo (n=427/443) | **PASS** |
| T06 | Flag esatti fuori bordo, angoli invalidi nulli, tutte le transizioni per unità | discordanze 0, invalidi max 0 deg; uscita [6 6 6 6 6], entrata [2 2 2 2 2], roll [4 4 4 4 4], retro [2 2 2 2 2], eclissi [2 2 2 2 2], riacq [2 2 2 2 2] | **PASS** |
| T07 | 4.000 montaggi, medie entro 4 SE, σ entro ±5%, correlazioni ≤ 0,08 | n=4000, max \|media\|/SE 2.4959, max scarto sigma 2.0049%, max \|rho\| 0.03829, oltre 3 sigma 174/60000 | **PASS** |
| T08 | Base e tick entro 1e−10 s, hold esatto, DCM costanti entro 1e−12 | mantenimento 0, tempo 3.55e-15 s, DCM 0, costanza esatta 1 | **PASS** |
| T09 | Replay esatto, semi variabili, override, zeri e validazione | replay 1, vettori cambiati 5/5, rifiuti 8/8 | **PASS** |
| T10 | RNG invariato, dieci sequenze elettroniche raw identiche | raw 10 canali x 261 tick, bit identici 1, RNG invariato 1 | **PASS** |
| T11 | Identità bit per bit con M10.3, verifica dello stimolo storico e bordo preservato | identità bit 1, flag fuori bordo 0, scarto statistiche 4.82e-07, rifiuti bordi nominali [2 0 2 0 0] | **PASS** |
| T12 | Confronto a cinque livelli, P95 entro ±10% da 2,448σ | max scarto P95 2.0361%; zero 0 deg; N comune 3399-4000; P95 0.2 deg solo 0.16034-0.16652 / combinato 0.15531-0.16758 deg | **PASS** |
| T13 | Confronto nominale M4 e 22 geometrie alternative sulla griglia documentata | nominale 100.0000/47.7730%, margine 3.54062 deg; attivo 100.0000/47.7620%, 3.50981 deg; stress 100.0000/47.4220%, 1.57766 deg, scoperti 0 | **PASS** |

## Ripetizione dei driver storici R

Eseguita in una copia diagnostica con il candidato M11 disattivato e con i file storici `rv_sensors.m` e `rv_log.m` copiati senza modifiche. I log e i MAT sono in `.runtime/m11/historic-r/evidence/`.

- FOV su 78 raggi per unità e 24 bordi teoricamente inclusi per unità. Zero discrepanze fuori bordo e residuo angolare massimo 1,42e−14°. Rifiuti sul bordo `[7 0 7 0 0]`, identici al rapporto R. RV-01 resta aperto. La fixture breve M11 usa un insieme distinto di bordi e registra due tick di rifiuto su SS1 e due su SS3.
- Copertura storica su 10.000 direzioni. Zero discrepanze su 50.000 flag. Molteplicità 0/1/2/3 `[0 5232 4574 194]`. Zero raggi utili occultati dal modello a pannelli sottili.
- Sampling a 0,1 s su base 0,01 s e mantenimento esatto. Per ognuna delle cinque finestre relative di due secondi, perdita a 0,50 s e riacquisizione a 0,80 s. Massimo errore angolare alla riacquisizione 0,0220814°.
- Rumore in quattro configurazioni diagnostiche, 12.000 valori validi aggregati per canale. σ da 0,0099078° a 0,0100892°, massimo modulo della media 1,4078e−4°, ACF massima ai lag 1–10 pari a 0,02193. Correlazione raw massima fra canali 0,007185 a lag 0 e 0,01275 ai lag 1–10.
- Il driver storico emette un avviso in uscita perché lascia aperta una copia diagnostica alterata in memoria. Gli hash della copia su disco sono stati ricontrollati.

## Sensibilità e copertura

Per ciascuna direzione e sensore, i CSV di sensibilità temporale e Monte Carlo nel run 03 riportano media, RMS, P95, massimo e numerosità. Il P95 teorico a 0,2° a 3σ è 0,16320°. I percentili gaussiani standard P01/P05/P50/P95/P99 usati nel confronto T07 sono circa −2,3263 / −1,6449 / 0 / 1,6449 / 2,3263. Il CSV riporta gli stessi percentili empirici per ciascuna componente. Le 174 osservazioni oltre 3σ corrispondono allo 0,290% sul totale.

| Scenario | Copertura campionata | Ridondanza | Margine del FOV | Direzioni con stato diverso per almeno una unità |
|---|---:|---:|---:|---:|
| M4 nominale | 100,000% | 47,76% | 3,4814° analitico | — |
| M11 nominale | 100,000% | 47,773% | 3,54062° campionato | 0 |
| M11 attivo, seed 301–305 | 100,000% | 47,762% | 3,50981° campionato | 202 |
| M11 stress −5° sui laterali | 100,000% | 47,422% | 1,57766° campionato | 7.257 |

Su tutti i 23 scenari campionati le direzioni scoperte sono zero. Il CSV delle direzioni scoperte nello stress è quindi vuoto. Il calcolo separato di bus e pannelli sottili non rileva occultazioni sui raggi validi dei 23 scenari. `coverage.csv` contiene entrate e uscite per sensore, ridondanza e molteplicità da zero a cinque. `coverage_occlusion.csv` riporta il confronto con occultazioni. Il margine nominale campionato è 0,05922° sopra il minimo analitico M4. La griglia discreta non individua necessariamente la direzione del minimo continuo.

## Tracciato di esecuzione

Il primo tentativo di avvio è stato bloccato nel sandbox da Qt. Il riferimento è quindi stato acquisito in batch autorizzato con preferenze isolate. Due tentativi iniziali della fixture hanno richiesto correzioni al cablaggio del segnale di luce e al mantenimento dopo l'ultimo campione. Il run 01 si è arrestato sul logging a passo base. Il run 02 si è arrestato nel salvataggio del riepilogo T07 a causa del tipo della variabile MATLAB. I log sono conservati. Le correzioni riguardano il solo driver diagnostico. I criteri di accettazione e i tre file funzionali del candidato coincidono nei manifest dei run formali. Il run 03 completa la suite e include il calcolo separato delle occultazioni M4.
