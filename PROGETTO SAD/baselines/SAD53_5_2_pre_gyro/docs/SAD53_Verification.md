# SAD-53 — Verification Register

**Rev. documentale 6.3 — 16 dicembre 2026 · Checkpoint M11 pubblicato e riallineato.** Registro per il checkpoint funzionale pre-gyro Rev. 5.2 e la sua migrazione. I risultati storici restano associati alle revisioni provate. Le prove della configurazione storica sono tracciate nel [report pre-gyro](../audit/SAD53_Current_Non_Regression_Report.md).

## 1. Versioni e natura delle evidenze

| Sigla | Fase e data | Revisione provata ed evidenze |
|---|---|---|
| A | System Verification Review, 2 dicembre | Snapshot iniziale con cinematica imposta, path incompleti e durata 1000 s. [Report A](../audit/SAD53_System_Verification_Review.md), manifest `audit/evidence/originals-before.sha256`, log `matlab-main.log`, `model.log`, `benchmark.log` |
| C | Correzioni, 3 dicembre | Dopo interventi manuali e correzioni approvate, pianta accoppiata, Sole autonomo, cinque sensori nel banco. [Report C](../audit/SAD53_Correction_Report.md), `audit/corrections/evidence/after.sha256` e `test.log` |
| R | System Reverification, 3 dicembre | Identica fase C per i sorgenti operativi considerati. [Report R](../audit/SAD53_System_Reverification_Report.md), `audit/reverification/evidence/originals-before.sha256`, `plant.log`, `sensors.log`, `entry-{root,foreign}.log` |
| S | Sun Sensor Integration, prove 3 dicembre e salvataggio 4 dicembre | Modello e caller della fase di integrazione. [Report S](../audit/SAD53_SunSensor_Integration_Report.md), `audit/sun_sensor_integration/evidence/after.sha256`, `test.log`, `structure.log` |

Il caller corrente conserva lo SHA-256 della fase S. Il globale di S è `c7789ea7…`, quello M1/M2 è `82183c53…` e quello operativo Rev. 5.2 è `8a69f4b4…`. Il testbench di R conserva lo stesso hash del banco operativo. I casi R su invarianti e convergenza restano attribuiti alla pianta R. I confronti S, M1/M2, Rev. 5.2 e M8.1 riguardano il rispettivo run nominale e le grandezze registrate.

Identità completa, hash e trasferimento in [Local Workspace](../SAD53_Local_Workspace.md). Le copie dei documenti precedenti e il confronto storico sono indicati nella [mappa delle evidenze](../audit/migration_m8_1/Evidence_Map.md).

PASS indica rispetto del criterio dichiarato; FAIL uno scostamento misurato; BLOCKED l'arresto prima della prova; NOT RUN una verifica non eseguita. La gravità dei rilievi è indipendente dalla certezza. Ispezione SLX e confronto hash sono evidenze statiche; i log MATLAB/Simulink attestano i run. Benchmark MATLAB/Python sono esplicitamente separati dalle esecuzioni originali.

Per il modello operativo successivo a S, il [report M1/M2](../audit/SAD53_Interface_Layout_Report.md) documenta il passaggio a tre vettori. Il [piano di rilascio](../audit/SAD53_Current_Non_Regression_Report.md) registra il PASS della prova nominale sul salvataggio corrente dopo il riordino delle porte. M8.1 ha eseguito una nuova prova nominale con lo stesso binario. [rapporto M8.1](../audit/migration_m8_1/SAD53_M8_1_Migration_Report.md).

## 2. Ambiente e configurazioni

Le prove A–S usano MATLAB R2026b Update 1, build 26.2.0.3433840, Simulink 26.2, Mac `maca64`. `license('test','Simulink')=1` e run Simulink effettivamente completati. Il primo preflight nella sandbox aveva riportato Qt/NEON e accessi negati alle cartelle MathWorks. I run autorizzati fuori sandbox hanno funzionato. L'inventario dei toolbox installati non certifica ogni singola licenza.

Tutti i test usano copie o modifiche in memoria, path temporanei, cache isolate, senza salvare i modelli operativi per il solo test. In S i sorgenti pubblicati sono identici alle copie provate prima dei log aggiunti. Il testbench resta separato. Dettagli delle configurazioni e driver sono conservati nelle directory delle singole fasi.

## 3. Prove significative sulla pianta

### 3.1 Casi analitici e convergenza (R)

Inerzia `diag(482.250192297,482.250192297,442.732484935)` kg·m². DCM grezza = uscita integratore, normalizzata = matrice distribuita all'ambiente. Difetto di ortogonalità in norma Frobenius, determinante come scarto da +1. I criteri sono soglie locali per rilevare errori di equazioni, segni, frame e discretizzazione.

| ID | Configurazione e atteso | Criteri | Esito e valori massimi a 0,1 s |
|---|---|---|---|
| R/D-01 | Coppia nulla, 120 s; w0=[0,018;−0,011;0,03] rad/s, A0 nominale, mu=0 e dipolo nullo nella sola fixture; Eulero assialsimmetrico e invarianti | Errore w<1e−10 rad/s, deriva E<1e−8 J, modulo H<1e−8 N·m·s, H_N vettoriale<1e−6 N·m·s, angolo<1e−7 rad, difetti DCM<1e−8 | **PASS**. w 5,65e−17 rad/s, E 1,67e−16 J, modulo H 3,55e−15 N·m·s. H_N con DCM normalizzata 7,18e−11, con grezza 1,04e−9 N·m·s; angolo 7,60e−12 rad |
| R/D-02 | Coppia prescritta [0;0;0,03] N·m applicata direttamente a TotalTorque, log a valle; 120 s, w0=[0;0;0,02] rad/s. Rampa wz e angolo quadratico analitici | Errore coppia<1e−14 N·m, w<1e−10 rad/s, orientamento<1e−7 rad, difetti<1e−8 | **PASS**. Coppia esatta; w 1,78e−15 rad/s; orientamento 9,37e−12 rad |
| R/N-01 | Stessi casi e orbita a passi 0,1/0,05/0,025 s, ode4, IC/input/orizzonti identici; confronto griglia comune | Δw<1e−9 rad/s, angolo normalizzato<1e−8 rad, ΔDCM grezza<1e−8 | **PASS**. Nell'orbita, 0,1 vs 0,025 s: 2,48e−15 rad/s, 2,11e−13 rad, 3,66e−13 Frobenius. Nel libero errori angolari 7,60e−12 / 4,76e−13 / 3,31e−14 rad |

Nel libero a 0,1 s, ortogonalità/determinante della grezza 4,16e−9/2,94e−9 e della normalizzata 6,86e−16/4,44e−16. Nell'orbita nominale, grezza 4,97e−13/3,51e−13 e normalizzata 8,55e−16/6,66e−16. Il primo dimezzamento nel caso libero dà rapporto 15,96, compatibile con quarto ordine; differenze quasi a precisione macchina nell'orbita impediscono un ordine osservato robusto.

Le condizioni provate arrivano a circa 0,037 rad/s nel caso libero e picco 4,004e−4 rad/s nell'orbita. Adeguatezza del passo 0,1 s limitata a queste condizioni. A aveva inoltre mostrato instabilità/errore elevato con passo di stress 4 s a velocità imposta 0,07 rad/s; quel test appartiene alla vecchia revisione.

Evidenze R: `plant.log`, `plant-metrics.mat`, `free-1..3.mat`, `known-1..3.mat`. Riferimenti Bernelli I 28–29 e 36–38, Lab 3 task 2, GNC 210–211, 224–226 e 232–234.

### 3.2 Orbita completa e bilanci (R, con non regressione S)

Run nominale, ode4, t∈[0,5918,9] s, T=5918,845152708 s, A0 nominale e w0=0. GG e magnetico attivi, SRP commentata. Input rN e BN a interpolazione lineare con copertura completa. La configurazione conserva extrapolation oltre la tabella, evitata nell'intervallo provato.

| Prova | Criterio | Risultato / stato |
|---|---|---|
| R/O-01, momenti e frame | Confronto vettoriale con GG e `m×A*B`, scarto<1e−12 N·m | **PASS**. Max sui tre passi GG 4,37e−19, magnetico 5,95e−20, somma 1,52e−20 N·m |
| Bilancio H_N | Δ(CᵀIw) contro integrale CᵀM, residuo<1e−7 N·m·s | **PASS**, tabella sotto |
| Bilancio energia | Δ(0,5 wᵀIw) contro integrale w·M, residuo<1e−9 J | **PASS**, tabella sotto |
| R/O-02, Sole/eclissi | Componenti e norma entro 1e−12; flag identico al cilindro MATLAB | **PASS**. Componenti scarto zero, norma max 1,11e−16, zero flag discordanti |
| S, non regressione | Copertura ≥T e differenze rispetto alla pianta precedente<1e−12 nelle rispettive unità | **PASS**. 59.190 tick a 0,1 s, zero differenze su tempo, DCM grezza/normalizzata, w, GG, magnetico, Sole, luce, posizione e campo letti dal modello |

| dt [s] | H residuo trapezio / Simpson [N·m·s] | E residuo trapezio / Simpson [J] |
|---|---|---|
| 0,1 | 3,69e−10 / 7,69e−12 | 5,90e−14 / 1,32e−15 |
| 0,05 | 9,23e−11 / 1,37e−12 | 1,48e−14 / 2,31e−16 |
| 0,025 | 2,31e−11 / 2,38e−13 | 3,71e−15 / 4,17e−17 |

Simpson cumulativo usa coppie di intervalli. Lo scarto trapezio/Simpson per H a 0,1 s è 3,69e−10 N·m·s, per E 5,90e−14 J. La riduzione circa ×4 e l'accordo con Simpson attribuiscono il residuo maggiore principalmente alla quadratura temporale dei log, entro il caso provato.

Durata eclissi R 2045,400/2045,450/2045,475 s ai tre passi. Frontiere a passo 0,025 s stimate a 1879,2125/3924,6875 s. A aveva stimato 2046,934 s sulla griglia più rada; C aveva accettato lo scarto di 1,534 s entro due intervalli della griglia di audit (9,865 s).

Evidenze R `orbit-1..3.mat`, `plant-input.mat`, `plant.log`; S `before.mat`, `after.mat`, `test.log`, `structure.log`.

## 4. Sun Sensors

### 4.1 Banco separato corrente (C/R)

| Prova e configurazione | Criterio | Risultato / stato |
|---|---|---|
| C, regressione SS1, 102 s, direzione 10°/5°, Step 100,45 s, Ts=0,1 s | Log e tempi uguali ai 1021 campioni A, entro 1e−12 | **PASS**, scarto zero. Medie −0,000082/+0,000035°, std 0,010076/0,009946°, corr 0,062310 |
| R/SS-01, 78 raggi per unità, inclusi bordi e diagonali, luce, A_BN=I3 | Flag geometrico, angoli entro 1e−10°, accettazione teorica inclusiva del bordo | **PASS** fuori soglia esatta, zero discrepanze. **FAIL** inclusione esatta su 14 casi, rifiuti [7,0,7,0,0] su 24 casi di bordo per unità, errore ≤1,42e−14° |
| R/SS-02, 10.000 direzioni Fibonacci, cinque sensori reali in Simulink | Zero discrepanze su 50.000 flag rispetto alle disuguaglianze di proiezione | **PASS**, molteplicità 0/1/2/3=[0,5232,4574,194], nessun raggio utile bloccato dai tre pannelli sottili nel calcolo geometrico separato |
| R/SS-03, 10 s, finestre per unità, base 0,01 s; buio locale 0,45–0,75 s | Tick entro 1e−10 s, mantenimento fra tick, zero in ombra, riacquisizione al tick utile con errore<0,05° | **PASS** tutte le unità. Mantenimento scarto zero. Invalidazione a 0,50 s e riacquisizione a 0,80 s locali; max errore riacquisizione 0,02208° |
| R/SS-04, 4 sequenze seed base e offset diagnostici 1000/2000/3000; 1500 s per sequenza, 3000 validi/canale/sequenza | Aggregato 12.000 validi/asse/unità, media entro 5 errori standard (0,000456°), σ [0,0095;0,0105]°, var nel quadrato di tale intervallo | **PASS**, max media aggregata 1,41e−4°, σ 0,009908–0,010089°, var 9,81650e−5–1,01792e−4 deg² |
| R, ACF e cross-correlation | ACF lag 1–10 e ρXY validi<0,05; canali raw sincroni lag 0 e 1–10<0,025 in modulo | **PASS**, ACF max aggregata 0,02193, ρXY max 0,01963, cross raw 0,00718 a lag 0 e 0,01275 ai lag 1–10 |

Criteri per singola sequenza R: media entro 5 errori standard (0,000913°), σ [0,009;0,011]°, ACF<0,10, cross raw<0,05. Max osservati 0,000479°, σ 0,009783–0,010295°, ACF 0,06360, cross 0,02015. I raw sincroni contano 60.004 campioni per generatore. Le sequenze diagnostiche non cambiano seed o parametri operativi.

Evidenze R `fov.mat`, `coverage.mat`, `sensor-hold.mat`, `noise.mat`, `sensors.log`; C `test.log`. Dati per unità e tutti i criteri nei report C/R. La copertura campionata completa non dimostra ridondanza completa a guasto singolo o montaggio reale.

### 4.2 Integrazione corrente (S)

Run nominale di §3.2. Trasformazione body calcolata una sola volta dalla DCM normalizzata. Criteri di integrazione: ingressi identici alle sorgenti; errore trasformazione<1e−12, ideale<1e−10°, misura contro ideale+rumore mascherato<1e−12°; passo 0,1 s entro 1e−10 s; nessun tick in luce scoperto e zero angoli invalidi.

**PASS.** Scarto body zero, angoli ideali ≤7,11e−15°, zero residuo della relazione misura/rumore, zero flag discordanti per tutte le unità. SS4 inizialmente valido con angoli ideali [0,0]°. Uscite radice verificate per ordine e contenuto. Dei 59.190 tick, 38.736 sono in luce e 20.454 in eclissi. Tick validi SS1–SS5=[0,16191,0,38736,0]. In luce, 22.545 tick con una sola unità e 16.191 con due, nessuno scoperto.

Prima invalidità globale a 1879,3 s; riacquisizione a 3924,7 s con maschera [0,0,0,1,0]. Nei tick in ombra tutte le misure sono nulle e i flag falsi. Cinque fixture di puntamento da 0,2 s con IC modificate solo in memoria attivano ciascuna la singola unità prevista, angoli iniziali ≤3,19e−15°.

Il confronto statico attesta proprietà/connessioni dei dieci sottosistemi identiche al banco. Il caller integrato mantiene tutti i parametri e le serie del precedente; il solo nome `Sensors` si aggiunge al workspace. S è la prova di integrazione corrente, mentre R resta la prova statistica del banco corrispondente. Evidenze `audit/sun_sensor_integration/evidence/{test.log,structure.log,before.mat,after.mat,sensors.mat,diagnostic-pointing.mat}`.

## 5. Verifiche di base e confronto momenti (A, conferme di riproducibilità R)

| Prova | Criterio locale e configurazione | Risultato e limite |
|---|---|---|
| TQ-02 inerzia | Quadratura indipendente di grado 2, confronto<1e−8 kg·m² | **PASS**, 4,99e−13 Frobenius; correttezza sotto masse equivalenti |
| Orbita | Gradiente indipendente potenziale J₂ + ode45, confronto su un periodo: r<0,01 km, v<1e−5 km/s; fit 30 giorni<1e−4°/giorno | **PASS**, r 1,58e−6 km, v 1,70e−9 km/s, fit −1,462e−6°/giorno. Parametri conservati fino a S |
| TQ-03 GG | Zero su asse, componente z nulla per Ixx=Iyy; confronto vettoriale<1e−12 N·m | **PASS**, scarto 3,93e−19 N·m; in R ulteriori bilanci |
| TQ-04 SRP script | Retro nullo, verso forza e braccio corretti; variazione griglia 1→0,25°<1% | **PASS** per script: 1,37049404e−6→1,37059619e−6 N·m; ramo Simulink resta inattivo/anomalo |
| TQ-05 drag | SI, corotazione, scalatura in ρ; convergenza griglia<1% | **PASS** assunto, 8,10773113e−7→8,10827671e−7 N·m; sensibilità densità ×10 |
| TQ-06 IGRF | 21 posizioni, gradiente potenziale cartesiano indipendente a 10 m; scarto<1 nT con medesimi coefficienti/frame | **PASS**, 1,81e−5 nT; riparsing coefficienti scarto zero. Precisione assoluta del frame non provata |
| TQ-01/R-01 entry point | Sessioni pulite da radice e directory neutra, file canonici espliciti | **PASS** caller/modello e script sensori; sei metriche torque, 1201 stati/campi e 1021 tick Noise identici. Shadowing per richiamo torque solo per nome **FAIL**, RV-02 |

Output dello script autentico su due periodi, ode113 1e−12, 2401 istanti: GG picco 6,699813e−5, RMS 5,237429e−5, massimo teorico 6,700186e−5 N·m. SRP massimo campionato 1,370494e−6, drag 8,107731e−7 e scenario ×10 8,107731e−6 N·m. Magnetico limite superiore 1,576781e−4 N·m con Bmax=45,97028 µT e dipolo 3,43 A·m². R riproduce questi valori con il file in radice aggiornato per i soli percorsi.

Nel benchmark A omogeneo sulle stesse due orbite nominalmente Sun-pointing, picchi/RMS/P95 in N·m: GG [6,699813e−5,5,237429e−5,6,677434e−5], magnetico [1,404275e−4,1,028510e−4,1,369421e−4], drag [8,070925e−7,6,088565e−7,7,984240e−7], SRP circa zero per simmetria. Queste storie hanno un assetto nominale imposto dal benchmark e sono distinte dalla pianta libera R/S. La scelta GG+magnetico è sostenuta per i parametri e scenari provati; sensitività di manovra e dipolo restano aperte.

A conserva anche copertura MATLAB/Python a 50.000 direzioni con molteplicità [26106,22938,956] e confronto storico Noise SS1. Il precedente modello misto SS1 rettangolare/SS2–SS5 conici appartiene ad A. Risultati dell'utente di novembre restano storici, distinti dai run A–S. Output e benchmark originali in `audit/evidence/{caller.mat,torque.mat,benchmark.mat,benchmark.log,coverage.mat,matlab-main.log}`.

## 6. Registro evolutivo anomalie e decisioni aperte

| ID / priorità | Evidenza e percorso | Evoluzione e conseguenza | Proposta/test ancora necessario |
|---|---|---|---|
| V-01 critical in A | Constant4→Demux, H_N variava 8,90 N·m·s; Bernelli I 28–38 | Collegamento operativo corretto dopo conferma fixture; R/D-01 risolve il difetto, S prova non regressione nominale | Riaprire se cambiano pianta o IC |
| V-02 major in A | Stop 1000 s; requisito corso p. 3 | C introduce tf=tEnd arrotondato; R/S completano 5918,9 s | Ricontrollare copertura se cambia durata |
| V-03 major latente | SRP/Sum2 su 14 facce e bracci caller; Lab 7 p. 4 | **OPEN/statico**, doppia sottrazione CM e gate ombra mancante nel ramo inattivo | Correzione approvata solo in futura fase SRP, poi casi faccia e somma vettoriale |
| V-04 major in A | Dipendenze inizialmente non risolte nel path | File acquisiti, percorsi caller/canonico/validation corretti. Avvio verificato; residuo RV-02 | Mantenere entry point espliciti |
| V-05 design choice | Graduatoria non disponibile in rev. 4 | Output riprodotti in A e R; confronto omogeneo A eseguito | Sensitività manovre e parametri ancora NOT RUN |
| V-06 major in A | Sole nel ramo SRP disattivato | C crea Sun & Eclipse, R verifica frame/ombra, S integra i sensori | Ephemeris e penombra di maggior fedeltà da decidere |
| V-07 major per suite iniziale | SS2–SS5 preliminari, FOV conico | C replica SS1, R verifica cinque unità, S integra. **Risolto per perimetro modellistico** | Qualificazione hardware/montaggio |
| V-08 design choice | A0 allinea +z_B, w0=0 | Confermato in C/R/S, identificato come IC nominale | Definire IC di manovra e guidance |
| ORB-01 minor | Commento nodo errato in circularStateECI | Commento corretto in C senza modifiche equazioni | LTDN apparente/media resta da qualificare |
| RV-01 minor | 14 rifiuti al bordo esatto, SS1/SS3, R/SS-01 | **OPEN/FAIL** inclusione teorica per arrotondamento; accettato non bloccante dal gruppo | Non cambiare FOV in questa fase; discutere politica numerica |
| RV-02 major riproducibilità | torque radice e functions, R entry-foreign.log | **FAIL storico R** alla seconda risoluzione per nome. La copia locale è ora in archivio, fuori dal path ordinario. Riesecuzione da CWD neutra non effettuata | Usare il percorso canonico e tenere separata la decisione sul duplicato remoto |
| RV-03 design choice | From Workspace Extrapolation | Nessuna estrapolazione nel run R/S | Guardia di copertura se si allunga il run |
| RV-04 design choice | 52,32% direzioni con una sola unità nel campione R | Copertura e ridondanza sono distinte | Montaggio completo e eventuale requisito guasto singolo |
| MAG-01/GEO-01/SS-01 design choices | Fonti di campo/massa/hardware, report A | Sintesi, inerzia e modello rumore verificati sotto ipotesi | Precisione assoluta frame, mass budget fisico, variante LEO |
| NUM-01 minor | Normalizzazione e sensibilità al passo | R convergenza superata nei casi provati | Step e rate delle future manovre da verificare |

## 7. Stato requisiti e attività pendenti

Classe large e DCM implementate; due momenti motivati nei casi provati; un'orbita completa e cinque Sun Sensors integrati verificati. **NOT RUN** prestazioni controllato/libero e P95≤0,5°, detumble/slew/puntamento stabilizzato, attuazione CMG, preparazione dei versori misurati e Attitude Determination.

Dopo la verifica nominale M10.3 restano la preparazione delle misure per la stima e l’algoritmo di determinazione. Chiusura prestazionale ADCS, stima in eclissi, reference roll, saturazioni/steering CMG e controllo restano sviluppi distinti.

## M8.1 — Migrazione e non regressione nominale

Il 9 dicembre 2026 il clone ha risolto singolarmente i 17 file del manifest con `which -all` da directory neutra. SHA-256 identici prima e dopo il batch. MATLAB R2026b Update 1 (build 26.2.0.3433840), Simulink 26.2, macOS `maca64`. Checkout Simulink riuscito. I 1.201 campioni di ciascuno tra `rN_ts`, `vN_ts` e `BN_ts` coprono [0, 5.918,9] s.

**PASS nominale** con `ode4`, passo 0,1 s, le IC pre-gyro, Gravity Gradient e magnetico attivi, SRP inattiva. Per le 26 serie del comparatore di Rev. 5.2, classi, dimensioni, tempi e valori coincidono esattamente su 59.190 tick. Massimo scarto assoluto 0. Le tre porte solari hanno forma `[5 1 59190]`, validità logica e angoli double. Conteggi SS1–SS5 `[0 16191 0 38736 0]`. Il test usa il globale nominale e risolve il banco solare sul path. Le prove isolate del banco e dei contributi incoming restano distinte. [Log MATLAB](../audit/migration_m8_1/nominal.log) · [Rapporto M8.1](../audit/migration_m8_1/SAD53_M8_1_Migration_Report.md)

| ID e priorità storica | Stato M8.1 | Riscontro e prossimo controllo |
|---|---|---|
| CFG-01 · major | Aperto, statico | `incoming/gyroscope/gyroscope.slx` usa `Ts` e `sensors.gyro` mentre `gyroscope.m` popola `gyro`. Acquisire harness e parametri usati dal collega prima della compilazione isolata. Rif. Lab 8 e libro, fig. 6.31. |
| CFG-02 · major | Aperto, provenienza non dimostrata | `incoming/magnetometer/B_N_test_ts.mat` contiene una timeseries e `tf_mag`. Acquisire generatore, frame e unità e provare una DCM nota diversa da identità. Il datasheet è ora disponibile fra gli incoming. Rif. Lab 8 e Technical Baseline, §3. |
| CFG-03 · minor | Risolto, documentale | Il §1 riconcilia gli hash S, M1/M2 e Rev. 5.2. Riscontro con i manifest e il log M8.1. |

Le classificazioni storiche di RV-01 e RV-02 sono conservate.

## M9 — Banco gyro indipendente

Il nuovo banco su ASTRIX NS Standard Performance ha soddisfatto **T01–T14** in MATLAB R2026b Update 1. CFG-01 è chiuso per il banco indipendente. L’incoming originale conserva l’update **BLOCKED** dell’audit. Il caso nominale su 59.190 tick ha raggiunto uno scarto massimo di 3,47×10⁻¹⁸ rad/s rispetto al riferimento MATLAB condizionato alle innovazioni registrate. La [matrice delle prove e il registro dei rilievi M9](../audit/SAD53_M9_Gyroscope_Verification.md) indicano criteri, risultati e limiti. Le prove di integrazione sono riportate nella sezione M9 globale.

Il 12 dicembre T01–T14 sono state ripetute sulla libreria annotata. Esiti e statistiche coincidono con il run precedente. Il rapporto M9 registra gli SHA-256 aggiornati e la corrispondenza dei nomi di logging.

## M9 — Integrazione e non regressione globale

Update e compilazione **PASS**. Orbita nominale di 59.190 tick e non regressione M8.1 **PASS 26/26**, scarto massimo zero. Gyro banco/globale **PASS**, misura e innovazioni identiche, riferimento MATLAB con scarto massimo 5,42×10⁻²⁰ rad/s. Banco isolato **PASS T01–T14**. [Criteri, risultati e riproduzione](../audit/m9_integration/Report.md)

## M10.2 — Banco magnetometro indipendente

**PASS T01–T10** in MATLAB R2026b Update 1, Simulink 26.2. Caso J₂/IGRF14 a 10 Hz su 118.377 tick. Scarto massimo misura Simulink–riferimento 7,28×10⁻¹² nT. CFG-02, alta priorità, è risolto per la dipendenza di banco. La fixture storica coincide numericamente con il candidato entro 10⁻⁶ nT, mentre il salvataggio originale resta da tracciare. La verifica isolata precede l’integrazione M10.3. [Matrice, rilievi e hash M10.2](../audit/m10_2/Report.md)

## M10.3 — Integrazione e non regressione nominale

**PASS I01–I09**, 59.190 tick. Campo identico a quello della coppia magnetica. Replay magnetometro identico e scarto massimo della misura dal riferimento 7,28×10⁻¹² nT. Zero tick in clipping. Tutte le 26 serie M8.1 e le sette serie gyro M9 coincidono esattamente. P95 angolare del vettore magnetico 0,4436°. CFG-02 resta aperto per il solo salvataggio storico. [Rapporto e risultati](../audit/m10_3/Report.md)


## M11.6 e M11.8 — Misalignment solare al banco e nel globale

T01–T13 PASS al banco e G01–G10 PASS sull'orbita nominale. OFF coincide bit per bit con M10.3 sulle 26 serie M8.1, le 7 serie gyro, le 7 magnetometriche e le misure solari incluse le sequenze raw. Il replay del banco sulla missione ON coincide con il globale. RV-01 è riprodotto nella prova storica ripetuta al banco e rimane aperto. [Banco M11.6](../audit/m11/Results.md) · [Matrice globale](../audit/m11_integration/Results.md)


## M11.9 — Review indipendente e preparazione del checkpoint Sensor Suite

Review ChatGPT favorevole, registrata su autorizzazione dell’utente. L’ispezione statica, la verifica SHA-256, il confronto delle impronte delle serie e i ricalcoli sui dati solari riguardano le evidenze conservate. T01–T13 e G01–G10 sono gli esiti delle esecuzioni MATLAB/Simulink M11.6 e M11.8. Una nuova esecuzione MATLAB/Simulink da parte di ChatGPT è **NOT RUN**. RV-01, RV-02 e le ipotesi hardware restano aperte. [Registro review e tracciabilità delle evidenze](../audit/m11_checkpoint/Review.md)


## M11 — Suite H dell’architettura D-M11-09

H01–H06 PASS sui modelli con due Product solari espliciti. Le orbite OFF e ON mantengono le equivalenze concordate. Il replay restituisce stessi versori, flag, angoli e raw della missione, e la replica è esatta. T07 e le analisi Monte Carlo e geometriche M11.6 restano applicabili alle matrici e alle ipotesi conservate. [Matrice H](../audit/m11_architecture/Results.md)

## M11 — Conferma dopo pubblicazione e riallineamento

Checkpoint funzionale M11 pubblicato il 16 dicembre 2026 a `ee07d1aedc57ef763105a706e14b773556891629`. Le evidenze restano associate a questo SHA funzionale anche dopo l’avanzamento documentale di HEAD. Nel clone canonico sono stati verificati il manifest operativo, le risoluzioni MATLAB e le due librerie linkate. Il default di missione è ON. H01–H06 restano associati agli stessi file verificati. Il riallineamento ha riutilizzato i risultati della suite senza eseguire simulazioni. [Commit pubblicato](https://github.com/alessaaandras/SAD_project/commit/ee07d1aedc57ef763105a706e14b773556891629)
