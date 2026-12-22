# SAD-53 — Matrice G01–G10

**16 dicembre 2026 · 10 PASS su 10.** MATLAB R2026b Update 1 (26.2.0.3433840), Simulink 26.2, macOS Apple Silicon. Quattro missioni complete a 0,1 s e replay del banco su 59.190 tick. Le acquisizioni A, B, C e C′ si sono concluse rispettivamente alle 16:42:58, 16:43:27, 16:43:55 e 16:44:24 Europe/Rome. Durate misurate dal driver 20,67, 20,82, 21,86 e 22,25 s. [Criteri pre-run](Acceptance.md) · [Manifest del candidato](SAD53_M11_Integration_sources.sha256)

| ID | Criterio sintetico | Misura o evidenza | Esito |
|---|---|---|---|
| G01 | Manifest, path, compilazione, identità al Run 03 | Quattro compilazioni, 59.190 tick; config M11.6 e 15 componenti identiche. Max \|epsilon\| 0.0022945786 rad. | **PASS** |
| G02 | Undici porte, forme, tipi, unità e griglie compilate | 11/11 contratti, classi, dimensioni e timestamp identici; 3–5 [5 1], boolean/double/double a 10 Hz. | **PASS** |
| G03 | Identità A/B e comparatori M8.1, M9 e M10.3 | 26 M8.1, 7 gyro, 7 magnetometro, 11 porte e tutte le nuove serie solari identiche. | **PASS** |
| G04 | Identità B/C delle grandezze fuori dal ramo solare | Pianta, ambiente, Sole vero in B, luce, ingressi orbitali, gyro e magnetometro identici bit per bit. | **PASS** |
| G05 | Versori entro 1e−12, angoli entro 1e−10°, flag fuori bordo esatti | ON: max versore B 0, versore reale 2.22e-16, angoli [2.1316e-14 2.1316e-14] deg; discord. fuori bordo 0, bordo 0. | **PASS** |
| G06 | Replay banco con criteri G05, raw e flag esatti | 59.190 tick, flag e 10 raw esatti; Δt 0 s, versori 0, angoli 0 deg. | **PASS** |
| G07 | Replica C′, RNG invariato, 31 seed disgiunti | 31 seed distinti, RNG intatto, replica esatta; 10 x 59190 campioni raw solari identici OFF/ON. | **PASS** |
| G08 | Coerenza con il riferimento, gating, copertura e transizioni | Luce 38736, ombra 20454 tick; copertura OFF/ON 100.000000/100.000000%; persi [0 51 0 0 0], acquisiti [0 0 0 0 0]; riacquisizione luce 3924.7 s. | **PASS** |
| G09 | Media, RMS, P95 e massimo su validi e comuni per unità | SS con dati [2 4], P95 ON/validi combinato [0.0866081 0.1272553] deg. Metriche per unità, validi e comuni. | **PASS** |
| G10 | Cinque Value SLX e perimetro del caller, integrità storica | Cinque sole sostituzioni Value nel pacchetto SLX. Diff caller confinato all’init solare e inventario protetto verificato. | **PASS** |

Il valore G01 di 0,0022945786 rad corrisponde a **0,13147° di massima componente assoluta**. Il massimo dei cinque moduli ‖εᵢ‖ vale **0,14785°**. Entrambi sono ricalcolati dall’estrazione nominale registrata nel log del run. [Review M11.9](../m11_checkpoint/Review.md)

## Visibilità ed eclissi

Entrata in eclissi a 1.879,3 s, riacquisizione a 3.924,7 s e durata campionata 2.045,4 s. Entrambe le configurazioni danno angoli nulli e zero unità valide in ombra. SS4 riceve una misura valida al primo tick illuminato dopo l'eclissi in entrambe le configurazioni.

| Configurazione | Tick illuminati | Un sensore | Due sensori | Nessun sensore in luce |
|---|---:|---:|---:|---:|
| OFF | 38.736 | 22.545 | 16.191 | 0 |
| ON | 38.736 | 22.596 | 16.140 | 0 |

Il montaggio riduce la ridondanza in luce su 51 tick di SS2. SS4 copre tutti i tick illuminati in entrambe le configurazioni. SS1, SS3 e SS5 non producono osservazioni valide in questa missione. Il riferimento indipendente copre comunque i cinque rami e verifica tutti i loro flag e versori. L'esercizio a segnali validi sulle cinque unità è nel banco M11.6.

## Errore angolare sul sottoinsieme comune OFF/ON

Le colonne delle metriche sono in gradi. Le statistiche su tutti i validi sono in angles.tsv insieme a quelle sul sottoinsieme comune. I tre sensori senza osservazioni hanno numerosità zero e metriche non applicabili. Le quantità a livello di rumore singolo e combinato sono condizionate al montaggio e all'orbita di questa prova.

| Config. | Unità | Contributo | N | Media | RMS | P95 | Massimo |
|---|---|---|---:|---:|---:|---:|---:|
| OFF | SS2 | solo montaggio | 16140 | 0,0000000 | 0,0000000 | 0,0000000 | 0,0000000 |
| OFF | SS2 | combinato | 16140 | 0,0117990 | 0,0136270 | 0,0247702 | 0,0578725 |
| OFF | SS4 | solo montaggio | 38736 | 0,0000000 | 0,0000000 | 0,0000000 | 0,0000000 |
| OFF | SS4 | combinato | 38736 | 0,0119664 | 0,0135780 | 0,0237376 | 0,0451271 |
| ON | SS2 | solo montaggio | 16140 | 0,0737148 | 0,0737406 | 0,0762787 | 0,0764225 |
| ON | SS2 | combinato | 16140 | 0,0746505 | 0,0749837 | 0,0866081 | 0,1008745 |
| ON | SS4 | solo montaggio | 38736 | 0,0998851 | 0,1010418 | 0,1178385 | 0,1179125 |
| ON | SS4 | combinato | 38736 | 0,1004050 | 0,1020028 | 0,1272553 | 0,1517880 |

## Tracciato diagnostico

Nei primi tentativi il driver ha richiesto la pulizia esplicita del workspace batch, una lettura distinta per i timeseries scalari e la distinzione tra etichette del dataset e nomi delle porte compilate. Le quattro acquisizioni complete e il replay sono stati salvati separatamente. La prima analisi numerica ha completato G01–G10 e si è fermata nell'esportazione del grafico per un conflitto fra nomi di funzioni. L'analisi finale ha riutilizzato gli stessi MAT dopo la correzione del nome dell'helper. Gli hash dei due entry point, dei tre sorgenti verificati M11.6 e dei criteri sono rimasti quelli del pre-run. I log dei tentativi sono conservati nel runtime.

I contratti compilati, i seed, i conteggi e le statistiche sono in .runtime/m11_integration/verify02. Il manifest delle evidenze locali riporta i singoli hash delle quattro acquisizioni, del replay e delle evidenze finali.
