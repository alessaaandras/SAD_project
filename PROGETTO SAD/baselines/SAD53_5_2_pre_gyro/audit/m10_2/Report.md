# SAD-53 — M10.2 · Verifica isolata del magnetometro

**Rev. rapporto 1.0 · 12 dicembre 2026.** Banco software PEGASUS-30K proposto per revisione in ChatGPT. Baseline funzionale della missione pre-gyro Rev. 5.2, con configurazione M9 integrata al commit di partenza. Integrazione M10 nel modello globale **NOT RUN**.

## Configurazione e fonti

Base Git `168e432cc7c21db0984091657af1dcf334f2c622`, branch `phase-ii/sensor-suite`, working tree iniziale pulito. Sessione isolata MATLAB R2026b Update 1, build 26.2.0.3433840, Simulink 26.2, macOS Apple Silicon. Il preflight ha verificato la licenza e ispezionato i metadati del modello originale e il MAT. Il modello storico è stato aperto per copiare i blocchi e non è stato simulato. Il percorso `incoming/` è rimasto fuori dal path MATLAB. I quattro file magnetometro sono stati copiati nell’area diagnostica e verificati contro il [manifest incoming](../../incoming/provenance.tsv) prima della derivazione.

Il datasheet locale NSS *PEGASUS Magnetometer*, v26.08 (2025), pp. 1–2, identifica il sensore AMR e le opzioni ±60.000/±100.000 nT, ortogonalità <1°, risoluzione <8 nT per l’opzione selezionata, update <20 Hz e densità di rumore <16 nT/√Hz. Il modello sceglie ±60.000 nT, 10 Hz, codice da 8 nT e densità 16 nT/√Hz. Conserva la formula originale σ = 16/√(2·0,1) = 35,77708764 nT. I valori a 3σ di 0,2° per il montaggio, 0,1% per la scala e 150 nT per il bias sono ipotesi post-calibrazione del progetto. Anche l’uso di 1° a 3σ per la non ortogonalità è un’ipotesi gaussiana e ammette realizzazioni oltre 1°.

Lab 8, pp. 3–5 e 7, motiva verità, errori, ZOH e confronto fra serie. Le Lecture Notes di Bernelli, Parte 2, pp. 17–21, descrivono frame e incertezze delle misure magnetiche. Colagrossi et al., *Modern Spacecraft Guidance, Navigation, and Control*, cap. 6, pp. 287–290, discute campo di riferimento, installazione e contaminazione. Il bias residuo costante simula un offset post-calibrazione, mentre una caratterizzazione della contaminazione richiede sorgenti e misure del veicolo. Il banco segue M9 per link di libreria, workspace proprio, osservazione al mezzo tick, criteri fissati in anticipo e confronto condizionato alle innovazioni registrate. [Rapporto M9](../SAD53_M9_Gyroscope_Verification.md)

## Contratto, modifiche e riproduzione

| Segnale | Direzione | Forma e unità |
|---|---|---|
| `B_N` | Ingresso | double 3×1 [T], campo vero in N |
| `A_BN` | Ingresso | double 3×3, DCM passiva N→B |
| `B_M_meas` | Uscita | double 3×1 [T], misura reale nel frame nominale M |
| `B_M_ideal` | Uscita di verità | double 3×1 [T], misura nominale campionata |
| `Mag_inRangeTruth` | Diagnostica simulata | boolean scalare, entro ±60.000 nT per tutti gli assi prima del quantizzatore |
| `Mag_available` | Diagnostica simulata | boolean scalare, ipotesi di funzionamento continuo dal primo tick |

```text
B_B [nT]       = A_BN (1e9 B_N [T])
B_ideal [nT]   = A_MB B_B
analog [nT]    = diag(1+s) O A_mis A_MB B_B + b0 + noise
sample[k]      = analog(k Ts), Ts = 0,1 s
B_M_meas [T]   = 1e-9 clip(8 round(sample[k]/8), ±60000)
B_M_ideal [T]  = 1e-9 B_ideal(k Ts)
```

- **D-M10.2-A.** L’[init](../../MAGNETOMETER/SAD53_Mag_Init.m) usa tre scarti reciproci indipendenti in ordine xy, xz, yz. Lo scarto positivo apre l’angolo oltre 90°. La Gram ha 1 sulla diagonale e `−sin(δ)` fuori diagonale. La radice simmetrica positiva `O` impone righe unitarie, riproduce gli angoli e lascia identità come fattore rotazionale polare. La scala diagonale è applicata alle proiezioni per asse. Resta la rotazione passiva rigida originale `Rx Ry Rz`. La fattorizzazione scala/non ortogonalità modifica anche i termini misti di secondo ordine rispetto alla matrice additiva originale.
- **D-M10.2-B.** Quattro stream MATLAB MT19937 locali usano 211–214 per misalignment, geometria interna, scala e bias. La sequenza fissa differisce dall’originale, che estraeva tutti i parametri dal seed globale 10 e consumava sei campioni per la non ortogonalità. Rimangono i tre seed BLWN 201–203. Entrambi gli intervalli sono disgiunti da 101–110 dei Sun Sensors e dagli attuali seed M9. Il driver usa 221–223 per la replica a seed diversi e 10001–14000 per la statistica degli angoli.
- **D-M10.2-C.** Il [generatore](../../MAGNETOMETER/SAD53_Mag_Build.m) copia dall’incoming due prodotti di frame, il prodotto di errore, costanti, somma, BLWN e guadagno, ZOH, quantizzatore e saturazione. Aggiunge porte SI, conversioni, ZOH ideale sincronizzato, selettore del quantizzatore per le prove e diagnostica. Il plant resta esterno al banco. Il flag di range analogico usa una variabile interna al simulatore. Dai campioni hardware si potrebbe al più inferire un valore al rail, che può apparire per arrotondamento o clipping. Il flag di disponibilità rappresenta il comportamento nominale e una futura implementazione hardware richiede specifiche di interfaccia e dei flag effettivi.
- **D-M10.2-D.** Il [generatore della fixture](../../MAGNETOMETER/SAD53_Mag_Fixture.m) usa le funzioni J₂ e IGRF14 della missione in sola lettura. Genera 2.401 nodi in N [T] su due periodi kepleriani e interpola linearmente a 10 Hz per il caso completo. La DCM di prova ruota passivamente attorno a z di `28° sin(2πt/T)`, una sollecitazione sintetica per il sensore. Il caso non dipende dal MAT storico né dall’entry point globale.

La [libreria](../../MAGNETOMETER/SAD53_Magnetometer.slx) è referenziata dal [testbench](../../MAGNETOMETER/SAD53_Magnetometer_Testbench.slx). Il banco ha fixture e configurazione nominale nel Model Workspace. Il solver è FixedStepDiscrete a 0,05 s, con acquisizione a 0,1 s da t=0 e mantenimento tra tick. Le opzioni di test passano al Model Workspace con `SimulationInput`. Per avviare le prove da una sessione MATLAB neutra usare percorsi assoluti. Impostare `MATLAB_PREFDIR` su una cartella dedicata prima dell’avvio del processo.

```matlab
clone = '/percorso/assoluto/SAD53_Phase_II';
base = fullfile(clone,'PROGETTO SAD','baselines','SAD53_5_2_pre_gyro');
dest = fullfile(clone,'.runtime','m10.2','replica');
mkdir(dest);
addpath(fullfile(base,'MAGNETOMETER'));
results = SAD53_Mag_Verify(dest);
assert(all(results.Status=="PASS"));
```

L’init può aggiungere `Sensors.Mag` a una struct `Sensors` preesistente. Per rigenerare gli SLX eseguire `SAD53_Mag_Build(destination)` in una cartella vuota con l’incoming disponibile presso la radice applicativa. Per l’accettazione usare gli SLX identificati dal manifest. Il generatore riproduce il diagramma, mentre metadati del salvataggio possono modificare l’hash di un archivio SLX rigenerato. La verifica operativa usa il [driver](../../MAGNETOMETER/SAD53_Mag_Verify.m) e i [criteri pre-run](../../MAGNETOMETER/M10_2_Acceptance.md).

## CFG-02 — Fixture magnetica

MATLAB ha letto `B_N_test_ts` come timeseries con matrice 2401×3, origine 0 s, unità temporale `seconds`, unità dei dati e data iniziale vuote. Ultimo tempo e `tf_mag` sono entrambi 11837,69030541593 s. Il passo nominale è 4,932370960590 s e l’escursione fra minimo e massimo del passo è 3,64×10⁻¹² s. Il modulo dei vettori, interpretati in nT, varia fra 19.454,46 e 45.970,28 nT.

Il candidato usa l’epoca 2027-03-20 20:25 UTC (2027,216029299848 anni decimali), GMST iniziale 2,171034762731 rad, posizione iniziale in N [6533,80262542; −2706,38966132; 0] km, quota 694 km, RAAN 157,5°, nodo discendente e inclinazione calibrata 98,127573480932°. Propaga con J₂ e `ode113` a RelTol e AbsTol 1e−12. IGRF14 usa la posizione in m, coefficienti all’epoca, asse terrestre rotante e ritorno in N in nT. La griglia coincide esattamente con quella del MAT. Senza adattare l’epoca o ruotare i segnali, gli scarti massimi x/y/z sono [8,855; 6,013; 6,735]×10⁻⁷ nT, gli RMS per componente [1,972; 1,022; 1,935]×10⁻⁷ nT e l’RMSE del vettore 2,946×10⁻⁷ nT. Il confronto soddisfa il criterio di riproduzione numerica di 1×10⁻⁶ nT e corrobora unità nT, ordine delle componenti e frame N.

Nei riferimenti Git locali il MAT compare in `df1f017` insieme a init e banco, e in `a55aa01` nella migrazione. La ricerca di `B_N_test_ts` e `tf_mag` nei sorgenti MATLAB della storia e nelle copie locali sotto `VECCHIO/` non ha trovato un salvataggio del MAT. Il [calcolo torque](../../torque_disturbance.m) al commit `df1f017`, §2 e §§7–7.1, è il candidato più vicino. Usa due periodi su `1200*nOrbits+1` nodi, la stessa epoca e il campo in N [nT] nel loop, per poi conservare il modulo in T. A quel commit coefficienti, funzioni geomagnetiche, dinamica orbitale e calibrazione RAAN hanno le stesse impronte di oggi, salvo un cambio di solo commento in `circularStateECI`. Manca la prova del passaggio che raccoglie i vettori e salva il MAT. La fixture storica è quindi riprodotta numericamente, con provenienza materiale ancora aperta. Per il banco la dipendenza è risolta dal generatore M10.2, che produce la fixture senza leggere il MAT. Il driver usa il MAT esclusivamente per la verifica storica.

## Esiti di accettazione

| ID | Esito | Evidenza |
|---|---|---|
| T01 | PASS | Quattro SHA-256 conformi, sorgenti univoci, link risolto, update e porte compilate. Ingressi di banco a 0,05 s e uscite a 0,1 s, offset 0. |
| T02 | PASS | Scarto massimo 3,64×10⁻¹² nT equivalenti, quantizzazione ed errori spenti. |
| T03 | PASS | Caso z +90° [20000; −10000; 30000] e secondo montaggio x +90° [20000; 30000; 10000] nT. |
| T04 | PASS | Residuo DCM 2,22×10⁻¹⁶, scarto del determinante 1,11×10⁻¹⁶, errore geometrico massimo 2,45×10⁻¹⁵ rad. 4.000 estrazioni, 3σ [1,0102°; 1,0161°; 1,0003°], media ≤1,341 errori standard, correlazione assoluta max 0,0091. |
| T05 | PASS | Scala e bias isolati, errore massimo 4,55×10⁻¹³ nT ciascuno. |
| T06 | PASS | 12.500 tick, σ [35,81174; 35,97882; 36,08306] nT, media ≤1,031 errori standard, correlazione incrociata max 0,0164, correlazione lag 1 max 0,0044. |
| T07 | PASS | 6 tick allineati e 5 mezzi tick mantenuti bit per bit con campo e DCM variabili. |
| T08 | PASS | 30 valori, mezzi livelli di entrambi i segni, clipping esatto e range per tutti gli assi. |
| T09 | PASS | 118.377 tick da 0 a 11837,6 s. Scarti massimo ideale/analogico/misura pari a 1,46×10⁻¹¹ / 2,91×10⁻¹¹ / 7,28×10⁻¹² nT. RMS della differenza fisica reale–ideale [119,75; 100,99; 75,74] nT, zero tick fuori range. |
| T10 | PASS | Init e 12.500 tick identici con gli stessi seed, variazioni su ogni asse con nuovi seed, stato RNG globale invariato. |
| Integrazione M10 | NOT RUN | Perimetro del banco isolato. |

Le cartelle diagnostiche tengono distinti il preflight e i primi avvii del driver, che hanno riscontrato errori nei controlli di harness, dai run verificati. La replica in un nuovo processo ha riprodotto numericamente fixture, rumore e tutte le serie del caso completo. Nessuna prova sulla missione globale è stata avviata.

## Registro dei rilievi

| ID · priorità · stato | File o blocco e fonte | Conseguenza | Proposta e test |
|---|---|---|---|
| CFG-02 · Alta · Risolto per il banco, aperto per la provenienza | MAT incoming, manifest, storia Git e confronto J₂/IGRF14 | Congruenza numerica entro 10⁻⁶ nT. Passo di esportazione storico mancante. | Usare la nuova fixture per l’accettazione. Acquisire il comando o il driver di esportazione originale per la chiusura storica. T01, T09 e confronto CFG-02. |
| MAG-A01 · Alta · Risolto al banco | Init incoming, matrice con sei coefficienti, datasheet v26.08 p. 2 | Errore reciproco originale a primo ordine con 3σ ≈√2°. | Tre scarti reciproci gaussiani, geometria e statistica verificate da T04. |
| MAG-B01 · Media · Risolto al banco | Init incoming, `rng(10)`, confronto con seed M9 e Sun Sensors | L’init originale alterava il generatore MATLAB globale e accoppiava l’ordine delle estrazioni. | Stream locali disgiunti, seed BLWN conservati. T06, T10. |
| MAG-C01 · Media · Aperto per qualifica hardware | Blocco `Mag_available` e `Mag_inRangeTruth`, specifiche di interfaccia v26.08 | Range analogico e disponibilità del banco sono proprietà del simulatore. | Acquisire protocollo, timing e indicatori effettivi della variante selezionata. T01, T07 e T08 verificano le definizioni software. |
| MAG-L01 · Media · Ipotesi di progetto | Bias residuo, datasheet e Colagrossi cap. 6 | Offset statistico semplificato, copertura limitata per la contaminazione del veicolo. | Riesaminare il budget magnetico con dati di layout e calibrazione. T05 e T09 provano il contributo implementato; prova hardware NOT RUN. |

## Evidenze e integrità

Percorso diagnostico `.runtime/m10.2/run-final/` alla radice del clone. Contiene `verification.log`, `batch.log`, `results.tsv`, `mission-fixture.mat`, `mission-measurement.mat`, `fixture-comparison.mat`, `axis-errors.mat`, `white-noise.mat` e `mission-measurement.png`. I MAT contengono le serie ideali, reali, analogiche, timestamp, innovazioni, riferimenti, parametri e metadati. L’errore fisico nel grafico è la misura reale meno quella ideale. Il [manifest SHA-256](SAD53_M10_2_sources.sha256) è relativo alla radice applicativa e comprende le fonti effettive del banco e della fixture, inclusi i riferimenti incoming usati. L’area diagnostica conserva inoltre hash del criterio pre-run, backup incoming verificato, log di ricerca storica e verifica dei file protetti. La revisione e l’approvazione del banco spettano al passaggio successivo in ChatGPT.
