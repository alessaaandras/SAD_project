# SAD-53 — Implementazione e verifica isolata del giroscopio M9

**Rev. rapporto 1.1 · 12 dicembre 2026.** Checkpoint verificato proposto per il solo banco ASTRIX NS Standard Performance. Baseline funzionale della missione Rev. 5.2 pre-gyro.

## Configurazione e fonti

- Repository `alessaaandras/SAD_project`, branch `phase-ii/sensor-suite`, base `6f399df48da2b864bca4a3e189b054f69bade5de`. Sessione MATLAB R2026b Update 1, build 26.2.0.3433840, Simulink 26.2, macOS `maca64`. Licenze MATLAB e Simulink. Path MATLAB ripristinato dalla sessione neutra. Preferenze, cache, codegen e risultati sotto `.runtime/m9-gyro-implementation/` alla radice del clone.
- L’audit indipendente ha riscontrato un update **BLOCKED** dell’incoming originale. L’init definisce `gyro`, mentre il modello richiede anche `Ts` e `sensors.gyro`. L’utente ha confermato ASTRIX NS Standard Performance e l’indisponibilità dell’harness originale. Il banco qui verificato ha un modello e un’inizializzazione propri. L’originale resta tracciato nel [manifest di provenienza](../incoming/provenance.tsv).
- I riferimenti di corso sono Bernelli, *Lecture Notes Part 2*, p. 30 (PDF p. 33), per rumore additivo e bias; SAD Lab 8 per il segno di `I − skew(θ)`; *Modern Spacecraft Guidance, Navigation, and Control*, pp. 312–322, Fig. 6.31, per la catena di misura, e p. 798 per la separazione fra bias, scala e accoppiamento fra assi. La parametrizzazione triangolare con tre errori segue D07, mentre la trattazione generale del libro ammette sei coefficienti di non ortogonalità.
- Per la scalatura del rumore e il passo Forward Euler sono stati mantenuti i blocchi standard. [Band-Limited White Noise](https://www.mathworks.com/help/simulink/slref/bandlimitedwhitenoise.html) · [Discrete-Time Integrator](https://www.mathworks.com/help/simulink/slref/discretetimeintegrator.html)

### Confronto delle schede hardware

| Fonte | Identificazione | Riscontro per M9 |
|---|---|---|
| Copia locale `incoming/gyroscope/AstrixNS_datasheet.pdf` | Exail **V004, gennaio 2023**, provenienza nel commit storico indicato in `provenance.tsv`. SHA-256 `70e8eac44be3ff5f8a0dad2b6e34732df096f3669a45454d6a8fc68dc0b99166`. | ARW Standard Performance 0,005 °/√h come riferimento di progetto, bias knowledge <0,2 °/h, stabilità del bias a 1 h a temperatura stabile <0,005 °/h, scala <200 ppm a 3σ nelle voci di knowledge e stabilità, orthogonality knowledge <175 µrad, range qualificato 60 °/s. |
| [Download diretto Exail](https://www.exail.com/media-file/8199/exail-datasheet-astrix-ns.pdf) | **V007, ottobre 2025**, verificata sul PDF servito dal produttore. SHA-256 `4d3466176380734e3507313e4f0d65a0e2d2b7c1557a998302ac848afde04cb0`. L’indicizzazione web esponeva V005 allo stesso URL. | Le voci prestazionali usate da D02–D11 concordano con il V004 locale. Temperatura operativa −35…+65 °C in V007, −20…+65 °C in V004. Il modello non include una dipendenza termica. |
| [Airbus/iXblue 2022, v2](https://www.airbus.com/sites/g/files/jlcbta136/files/2022-05/AVIONICS_Astrix_NS_datasheet_2022_v2.pdf#page=2) | Scheda storica pubblicata da Airbus. | Stabilità a 1 h <0,02 °/h, grandezza 0,2 °/h indicata come stabilità EOL e non come bias knowledge. Le voci a 200 ppm riguardano stabilità dopo lancio e linearità. La scheda riporta inoltre 7 W, mentre Exail V004/V007 riporta 8 W BOL. |

**M9-SRC-01 · Media · Da recepire nella revisione progettuale.** Le definizioni di bias e scala e il riferimento a un’ora differiscono nella scheda Airbus 2022 rispetto a Exail V007. L’uso di V007 è compatibile con i riferimenti numerici approvati in D01–D12, che sono rimasti quelli autorizzati. Confermare la revisione da citare come riferimento M9 e conservare la provenienza del V004. Una verifica hardware richiederà specifiche di interfaccia e dati di calibrazione del dispositivo. Il riferimento a 500 Hz nel grafico e l’avvio sotto 1 s non qualificano il periodo del banco, il ritardo o la risoluzione digitale. Per il modello, 3σ del bias iniziale, RRW a partire dalla stabilità a 1 h e legge uniforme della non ortogonalità rimangono ipotesi progettuali.

## Contratto, implementazione e riproduzione

Il blocco `Gyroscope` nella [libreria Simulink](../GYROSCOPE/SAD53_Gyro.slx) è istanziato con un link nel [banco indipendente](../GYROSCOPE/SAD53_Gyro_Testbench.slx). L’ingresso `omega_B` è la velocità angolare del Body rispetto a N, espressa in B. L’ingresso e `omega_S_meas` sono double 3×1 in rad/s. Le due uscite `Gyro_inRange` e `Gyro_available` sono boolean scalar. Il banco usa solver discreto a passo fisso Ts/2 per la fixture e l’osservazione al mezzo tick. Il gyro campiona a Ts con origine t=0 e mantiene la misura tra i tick. La DCM N→B della pianta è fuori dal banco.

`Sensors.Gyro` è costruito dall’[init](../GYROSCOPE/SAD53_Gyro_Init.m) e risolto nel Model Workspace del banco. Le opzioni di prova passano al workspace del banco con `SimulationInput`. Il sottosistema usa blocchi standard e parametri espliciti, senza callback applicative o dipendenze dal workspace della missione. Il [generatore dei modelli](../GYROSCOPE/SAD53_Gyro_Build.m) genera il banco collegato in una directory di destinazione e vi copia byte per byte la libreria annotata, che è la fonte per grafica e comportamento. Il banco salvato contiene una fixture di avvio nulla e la configurazione nominale. L’init elabora i tre contributi costanti all’inizio della configurazione del run, con stream locali distinti. I sei seed dei BLWN sono separati dagli stream di init.

~~~text
u[k]       = omega_B campionata a Ts
v[k]       = O (I - skew(theta)) A_SB u[k]
n[k]       = ARW / sqrt(Ts) × xi_n[k]
b[0]       = b0
b[k+1]     = b[k] + sigma_b × sqrt(Ts) × xi_b[k]
raw[k]     = G v[k] + b[k] + n[k]
q[k]       = raw[k] oppure delta × round(raw[k] / delta)
range[k]   = all(abs(v[k]) <= 60*pi/180)
output[k]  = q[k-d], range[k-d], true                  per k >= d
output[k]  = [0;0;0], false, false                     per k < d
~~~

`O` applica `e_xy` all’asse y da x, `e_xz` a z da x e `e_yz` a z da y. La mappa lineare conserva i termini di primo ordine per piccoli errori. Il prodotto esplicito conserva anche i termini incrociati di ordine superiore generati dalla composizione delle singole matrici linearizzate, senza qualificarli come modello geometrico di ordine superiore. Il range è un diagnostico da verità simulata sugli assi sensibili a monte di scala e rumore. Quando la disponibilità è falsa il valore zero è solo un riempitivo, e il flag range va interpretato soltanto a misura disponibile. Il campione valido ritardato da `d` tick si riferisce all’acquisizione `t−d·Ts`. Il quantizzatore è in bypass nel nominale. Il suo intervallo interno di 1 serve solo a mantenere compilabile il ramo inattivo con Switch. L’attivazione richiede un passo configurato positivo.

Dal clone, avviare MATLAB in una directory diagnostica con preferenze isolate e `MATLABPATH` rimosso. Impostare `gyroDir` al percorso assoluto di `GYROSCOPE`, `runDir` a una directory diagnostica esistente e `runtimeDir` alla sua radice. Il set di modelli deve essere chiuso all’inizio.

~~~matlab
restoredefaultpath
addpath(gyroDir)
Simulink.fileGenControl('set','CacheFolder',fullfile(runtimeDir,'cache'), ...
    'CodeGenFolder',fullfile(runtimeDir,'codegen'),'createDir',true)
results = SAD53_Gyro_Verify(runDir);
~~~

Il [driver](../GYROSCOPE/SAD53_Gyro_Verify.m) scrive la matrice delle prove, il grafico, le statistiche per asse, l’ensemble iniziale, le innovazioni dei test sulle due griglie e il log nominale completo. I log della sessione e i MAT restano sotto `.runtime/`. L’[accettazione](../GYROSCOPE/M9_Acceptance.md) è stata registrata prima del primo run della suite. I seed nominali di bias iniziale, scala e non ortogonalità sono 101–103, quelli ARW 123–125 e quelli RRW 456–458. T13 usa anche gli stessi seed incrementati di 1000. Monte Carlo su 4.000 configurazioni e test rumore da 12.500 innovazioni per asse. Le 100 finestre disgiunte di 125 tick costituiscono le repliche della crescita di varianza misurata agli orizzonti prespecificati. I test a 10 Hz e 4 Hz usano volutamente gli stessi seed per confrontare la scalatura a parità di sequenze standardizzate.

## Tracciabilità delle decisioni

| ID | Realizzazione | Evidenza |
|---|---|---|
| D01 | `Sensors.Gyro.Hardware` e confronto V004/V007/Airbus | Identità di configurazione e T14 |
| D02 | `BiasSigma`, `fixedDraw`, integratore `Bias` con IC `b0` | T06, T08, T13 |
| D03 | `Sigma_b`, ramo BLWN `RRW white noise → RRW density`, `Bias` Forward Euler | T08, T09, T14 |
| D04 | `ARW`, `ARW white noise → ARW density`, potenza unitaria per asse | T07, T09, T14 |
| D05 | `ScaleSigma`, `s`, `G`, blocco `Scale` | T04, T05, T13, T14 |
| D06 | `A_SB`, `Theta`, `A_eps`, blocchi `Mount B to S` e `Misalignment` | T02, T03 |
| D07 | `NonorthogonalityBound`, `e`, `O`, blocco `Nonorthogonality` | T04, T14 |
| D08 | `Ts`, `Sample rate`, integratore e periodi BLWN/Delay dichiarati | T01, T07–T10 |
| D09 | Delay della misura quantizzata e dei due flag con lo stesso `Delay` | T10, T11 |
| D10 | `Range`, `Absolute sensitive rate → Axis in range → All axes in range` | T11, T14 |
| D11 | `QuantizationStep`, `Quantizer`, `Quantization bypass` | T12 |
| D12 | Unità e forma sulle porte, `Sum in SI`, Model Workspace e stream locali | T01, T02, T13, T14 |

## Registro dei rilievi

Lo stato riguarda il nuovo banco. Per il contributo originale valgono ancora i riscontri dell’audit indipendente e il suo update **BLOCKED**.

| ID · Priorità · Stato | File o blocco e fonte | Conseguenza e verifica |
|---|---|---|
| CFG-01 · Alta · Chiuso al banco | Init, Model Workspace, T01 | Parametri risolti e porte compilate. Conservare il contratto esplicito per la futura integrazione. |
| GYR-A01 · Alta · Chiuso al banco | `Sum in SI`, T01–T02 e T14 | Vero, bias e ARW sono sommati in rad/s, con confronto numerico indipendente. |
| GYR-A02 · Media · Implementato come ipotesi D02 | `BiasSigma`, `Bias`, V007, T06 | IC singola e distribuzione testata. Bias Knowledge come 3σ resta un’ipotesi da riesaminare con dati hardware. |
| GYR-A03 · Media · Implementato come ipotesi D03 | `RRWReference`, `RRW density`, T08–T09 | Legge Browniana e scalatura verificate al banco. Il coefficiente RRW resta da caratterizzare su hardware. |
| GYR-A04 · Alta · Chiuso al banco | `omega_B`, `Mount B to S`, `Misalignment`, T03–T04 | Frame, segni e ordine verificati con matrici non commutanti. Verificare il montaggio effettivo all’integrazione. |
| GYR-A05 · Alta · Chiuso al banco | Tre Delay, T10–T11 | Da 0 a 5 tick nelle configurazioni provate. Misura e flag sincronizzati. Latenza reale da qualificare. |
| GYR-A06 · Media · Chiuso al banco | `Scale`, T05, T14 | Guadagni costanti per run. La deriva temporale resta fuori dal perimetro D05. |
| GYR-A07 · Media · Gestito secondo D10–D11 | Range, quantizzatore e bypass, T11–T12 | Diagnostico di range con estrapolazione esplicita, nessun clipping e quantizzazione sintetica verificata. LSB hardware e clipping reale restano da qualificare. |
| GYR-A08 · Media · Chiuso al banco | `RandStream`, seed separati dei BLWN, T13 | Identità delle sequenze a seed uguali e stato RNG globale invariato. |

## Matrice T01–T14

Run di consolidamento del 12 dicembre 2026. La tabella coincide con quella del run `run-verified` del 10 dicembre. I criteri completi e le numerosità sono nel [documento di accettazione](../GYROSCOPE/M9_Acceptance.md). Per le prove con compatibilità alla legge normale, SE indica l’errore standard teorico della media.

| Prova | Criterio sintetico | Risultato osservato | Stato |
|---|---|---|---|
| T01 | Update, forme, tipi, unità e periodo compilati | 4 porte a [0,1 s, offset 0], input e misura 3×1 double rad/s, due boolean scalari | PASS |
| T02 | Errore deterministico entro la tolleranza T02 | Errore 0 rad/s | PASS |
| T03 | Ordine e segni, bound 0,51 θ² volte il modulo massimo | 9 scenari, errore lineare 0, coefficiente massimo rispetto alla rotazione esatta 0,500 | PASS |
| T04 | Accoppiamenti e ordine, limiti e legge uniforme | Errore 0, limite di 175 µrad rispettato, scarto std relativo 1,449%, correlazione interna 0,0220 e fra famiglie 0,0348 | PASS |
| T05 | Pendenza e costanza del fattore, statistiche gaussiane | Errore 0, pendenza costante, media 1,618 SE, scarto std 1,523%, correlazione 0,0275 | PASS |
| T06 | IC singola e costante, ramo nullo, statistiche gaussiane | Errore 0, media 1,341 SE, scarto std 1,608%, correlazione 0,0091 | PASS |
| T07 | ARW entro 5%, media entro 4 SE, correlazione ≤0,05, varianza angolare in CI | 12.500 campioni per asse, std relativa 0,449%, media 2,453 SE, correlazione 0,0034, rapporto varianza/teoria 0,8115–1,1206 | PASS |
| T08 | IC esatta, RRW entro 5%, crescita in CI e off nullo | 12.500 incrementi per asse, scarto std 0,614%, rapporto varianza/teoria 0,9520–1,4165, disattivazione esatta | PASS |
| T09 | Stessi criteri stocastici a 0,25 s e hold esatto | Scarti std 0,449% e 0,614%. Stessi rapporti di varianza a parità di innovazioni standardizzate. Campioni mantenuti esattamente al mezzo tick a 10 e 4 Hz | PASS |
| T10 | Impulso e gradino a 0/1/2/5 tick, errore temporale zero | Bias deterministico, impulso e gradino ritardati insieme, flag esatti e buffer iniziale indisponibile | PASS |
| T11 | Assi, segni, bordi, rientro e assenza di clipping | 24 casi di bordo e rientro a 2 tick. Flag esatti e misura estrapolata con errore numerico 0 | PASS |
| T12 | Bypass, arrotondamento sintetico e parametri invalidi | Bypass e livelli esatti con 0,25 rad/s, respinte 6 configurazioni non valide | PASS |
| T13 | Identità a seed uguali, differenza a seed diversi e RNG globale invariato | Tutte le serie registrate identiche bit per bit a seed uguali. Entrambi i rami cambiano su ogni asse con nuovi seed. RNG globale invariato | PASS |
| T14 | 59.190 tick, finitezza, decomposizione, confronto indipendente | Finestra 0–5.918,9 s, errore massimo 3,47×10⁻¹⁸ rad/s. RMS dello scarto dal rate ideale per X/Y/Z pari a 4,6099/4,6056/4,8068 ×10⁻⁶ rad/s | PASS |

Il riferimento T14 è indipendente dai blocchi per la trasformazione, la scala, l’integrazione e la somma. Usa le innovazioni registrate come input stocastico, mentre T07–T09 verificano le statistiche delle innovazioni. La finestra è pari a un’orbita SAD-53 e la velocità di ingresso è una fixture triassiale sintetica.

Il primo run della suite ha evidenziato due problemi software. Il Delay con IC in forma di colonna richiedeva una dimensione aggiuntiva per ritardi superiori a un campione. Lo zero scalare espande correttamente l’IC. La fixture di hold terminava a mezzo tick, mentre il criterio confronta finestre chiuse su un tick sensore. È stata allineata al tick finale mantenendo il criterio. I log intermedi conservano gli esiti precedenti.

**Banco isolato PASS 14/14. Integrazione globale NOT RUN. Non regressione globale post-integrazione NOT RUN.** Il manifest operativo Rev. 5.2 verifica 17/17 prima e dopo e i 9 file incoming coincidono con le impronte di provenienza prima e dopo. Il grafico, le statistiche, i MAT e il log del consolidamento sono in `.runtime/m9-gyro-consolidation-2026-12-12/run/`, con manifest `run.sha256` nella directory superiore. Le evidenze del 10 dicembre restano nel percorso storico `.runtime/m9-gyro-implementation/run-verified/`.

## Consolidamento didattico del 12 dicembre 2026

Il confronto della libreria con il modello verificato il 10 dicembre ha riscontrato 16 annotazioni, cambiamenti grafici e di nomenclatura, con gli stessi identificatori dei blocchi, parametri funzionali e connessioni fra porte. Il blocco `Sample rate` è ora `Sampling`. Il driver associa i nomi registrati `omega_B sampled`, `n_ARW`, `b_dot` e `b` ai campi preesistenti `sample`, `arw`, `rrw` e `bias` usati per analisi ed esportazioni. Le etichette `omega_S ideal` e `omega_S mis` restano a scopo didattico. T01–T14 sono stati rieseguiti con gli stessi criteri e i risultati tabellari e gli RMS coincidono esattamente con quelli precedenti.

Il banco ricostruito ha completato update e simulazione con dieci segnali registrati. Confrontando i due MAT nominali si ottiene identità esatta di tutte le serie registrate, della configurazione e della fixture.

## SHA-256 dei file del banco

- `9b53ae5399c3299625a510da753e7da836071f8e42c9c0d3a543927aecf83d75  GYROSCOPE/M9_Acceptance.md`
- `5669a1a33a261f26d665796ed5246a5f0652c485ae3d8621980e26e5e6cb566e  GYROSCOPE/SAD53_Gyro.slx`
- `fee550052074ec59eb2ebdd08a3a355e9ac79740dfc08b1520e6472d6bcf8d59  GYROSCOPE/SAD53_Gyro_Build.m`
- `e168d26c310ecffcb189feec0c459763d574aaff3836c47f6f43c17d3463a2d9  GYROSCOPE/SAD53_Gyro_Init.m`
- `be2abcdc9fad9a883669dfdcd51b88e24ae06e8acbba56ffb0a346fe37dc9188  GYROSCOPE/SAD53_Gyro_Testbench.slx`
- `4010c552e4adc7b98bac179cc2183db1690ce92fe54a66f911c680b6f35e0661  GYROSCOPE/SAD53_Gyro_Verify.m`
