# SAD-53 — Criteri del banco M9

**Rev. prova 1.0 · 10 dicembre 2026.** Criteri software registrati prima dell'esecuzione di T01–T14. Il banco dichiara B→S, SI, campioni con origine a t=0 e uscite valide dopo il riempimento del buffer. La fixture usa un passo base pari a Ts/2. Il modello gyro usa il solo Ts di Sensors.Gyro.

| ID | Accettazione |
|---|---|
| T01 | Update riuscito. Ingresso e misura double 3×1 in rad/s, due flag boolean scalari, tutte le porte del gyro a Ts. |
| T02 | Zero e vettori triassiali noti con segni opposti. Errore massimo ≤ 1e-12 × max(1, max(abs(riferimento))). |
| T03 | Rotazione di montaggio non banale, tre assi e 0,1, 1, 5 mrad. Accordo col riferimento lineare alla tolleranza T02 e differenza dall'esponenziale esatto ≤ 0,51 × angolo² × massimo modulo vettoriale. |
| T04 | Accoppiamenti e ordine con input monoassiali, montaggio e scala non banali. Tolleranza T02. Monte Carlo conforme al paragrafo statistico. |
| T05 | Pendenza positiva e negativa e ripetizione del primo stimolo a fine run. Tolleranza T02 e Monte Carlo conforme. |
| T06 | IC deterministica, bias nullo e bias costante con RRW spento. Tolleranza T02 e Monte Carlo conforme. |
| T07 | ARW isolato. Errore standard relativo ≤5%, media assoluta ≤4 σ/√N, correlazioni assolute tra assi ≤0,05. Varianza angolare ai tre orizzonti entro l'intervallo specificato sotto. |
| T08 | RRW isolato. IC identica a b0, errore standard relativo ≤5% su diff(b)/√Ts, varianza ai tre orizzonti entro l'intervallo specificato sotto, ramo disattivato esattamente nullo. |
| T09 | Griglie Ts=0,1 s e Ts=0,25 s. Ripetere i criteri T07–T08 al secondo periodo. A entrambi i periodi mantenimento esatto del campione al mezzo tick. Scarto temporale ≤64 eps all'ampiezza della finestra. |
| T10 | Impulso e gradino per 0, 1, 2, 5 tick. Misura, disponibilità e range coincidono esattamente con il riferimento, incluso buffer iniziale. Zero tick di scarto. |
| T11 | Per asse e segno, 0,99, 1 e 1,01 del limite; verifica sequenza di rientro e flag sincronizzato con latenza. Nessun clipping. Tolleranza T02 per la misura. |
| T12 | Bypass identico, passo sintetico 0,25 rad/s con prove ai lati e sui mezzi livelli, confronto con arrotondamento MATLAB. Rifiuto di passo mancante, nullo, negativo, infinito, NaN o vettoriale. |
| T13 | Identità bit per bit delle sequenze osservate a seed identici, variazione dei due rami a seed diversi e stato RNG globale immutato. |
| T14 | 59.190 tick in [0, 5918,9] s a Ts=0,1 s. Finitezza, dimensioni, tempi, flag e decomposizione. Confronto al criterio T02 con riferimento MATLAB condizionato alle innovazioni registrate dai due blocchi; le leggi delle innovazioni si verificano separatamente in T07–T09. |

## Criteri statistici

- T04–T06 usano 4.000 inizializzazioni con seed consecutivi e gruppi disgiunti. Per ciascuna famiglia il valore assoluto della media per asse deve essere ≤4 deviazioni standard teoriche della media, l'errore relativo della deviazione standard ≤5%, la correlazione assoluta tra assi ≤0,06. Per la legge uniforme si richiedono anche rispetto dei limiti e frequenza per ciascuna delle cinque classi equiprobabili entro 4 deviazioni standard binomiali. Le tre famiglie sono soggette alla stessa soglia di correlazione incrociata.
- T07–T09 usano 12.500 campioni per asse per l'ARW e 12.500 incrementi per asse per il RRW. Si formano 100 repliche da finestre disgiunte di 125 innovazioni, con orizzonti 25, 75 e 125 tick. Per ogni asse e orizzonte la varianza empirica divisa per quella teorica deve cadere nell'intervallo centrale chi-quadro al 99,9%, con 99 gradi di libertà. Gli orizzonti nella stessa finestra sono correlati. Le soglie sono verifiche software finite e non intervalli di certificazione hardware.
