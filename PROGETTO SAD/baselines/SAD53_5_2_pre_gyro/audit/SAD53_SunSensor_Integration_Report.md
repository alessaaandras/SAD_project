# SAD-53 · Integrazione dei Sun Sensors

> Copia per il checkpoint. Le evidenze selezionate sono collegate. Gli artefatti citati come conservati nel workspace di audit sono consultabili presso il gruppo.

**Prove del 3 dicembre 2026 · Chiusura e salvataggio operativo del 4 dicembre 2026**

## Modifiche e interfaccia

| Sorgente | Intervento |
|---|---|
| `ProjectSimulink_V1.slx` | Nuovo sottosistema `Sun Sensors` al livello di `Enviroment`, `Governing Equations` e `Kinematics`. Replica dei dieci sottosistemi verificati `SunSensor_1…5` ed `Electronics_1…5` dal testbench Leonardo S3. Un solo Product matriciale `N to B` calcola `s_B=A_BN*sunN` e lo distribuisce alle cinque unità. |
| `SAD53_MAIN_SCRIPT.m` | Aggiunge `SUN_SENSORS` al path con `fullfile` a partire da `scriptFolder`. La funzione locale `initSunSensors` esegue l'init esistente in un workspace separato, restituendo solo `Sensors.Sun`. Le variabili intermedie dell'init non raggiungono il workspace del caller. |

| Porta | Tipo, dimensione e significato | Origine |
|---|---|---|
| 1 · `sunN` | double, 3×1, versore vero satellite→Sole in N, adimensionale | `Enviroment/Sun & Eclipse`, uscita 3 di `Enviroment` |
| 2 · `sunVisible` | booleano scalare, 1 in luce | Stesso ramo, uscita 4 di `Enviroment` |
| 3 · `A_BN` | double, 3×3, DCM vera normalizzata N→B, adimensionale | `Kinematics/A_B_norm` |
| Uscite · `SS1`…`SS5` | Quindici uscite scalari nominate, in gruppi di tre a 10 Hz. Ogni gruppo contiene `valid_sampled` (booleano), `alpha_x_deg` e `alpha_y_deg` (double scalari in gradi nel frame locale del rispettivo sensore) | `Electronics_i`, nell'ordine validità, X, Y. Esposti anche a livello radice sulle porte 3–17; le porte sole ed eclissi restano 1–2. |

Le DCM locali `Sensors.Sun.A_SB(:,:,i)`, FOV rettangolare ±64°, ZOH a 10 Hz, rumore con σ=0,01° per asse, seed 101–110 e mascheramento dopo il campionamento provengono dai blocchi verificati del testbench. Nel modello operativo l'illuminazione, l'assetto e la direzione solare provengono esclusivamente dalla pianta e dall'ambiente. La DCM vera è un ingresso del generatore di misure. Le porte espongono solo validità e angoli misurati.

Riferimenti di progetto: [audit iniziale](SAD53_System_Verification_Review.md) §§3, 5, [correzioni](SAD53_Correction_Report.md), [riverifica](SAD53_System_Reverification_Report.md) §§2–4, Technical Baseline §§2.3 e 12.2–12.6, e Lab 8 pp. PDF 3–7 per separazione fra verità fisica, misura ideale e sensoristica discreta.

## Configurazione di prova

MATLAB R2026b Update 1, `maca64`, Simulink 26.2, controllo licenza 1. Run in copie separate con cache isolate e log aggiunti in memoria. Sorgenti e testbench verificati prima dell'esecuzione, senza callback applicativi rilevati. Confronto prima/dopo senza controllo, con IC nominali `w0=[0;0;0] rad/s`, `A0=[0 0 −1;0 1 0;1 0 0]`, step fisso **0,1 s**, ode4 e StopTime `tf=5918,9 s`, maggiore di T=5918,845152708 s. `rN_ts` e `BN_ts` a interpolazione lineare coprono [0,5918,9] s; anche `vN_ts` copre l'intervallo. GG e magnetico sono le uniche coppie attive. I test isolati del banco della riverifica non sono stati ripetuti.

### Non regressione della pianta

**PASS.** Il confronto sui 59.190 tick restituisce scarto massimo **zero** per tempi, DCM grezza e normalizzata, velocità angolare in B, coppie GG e magnetica, direzione del Sole, flag luce, posizione e campo effettivamente letti da Simulink. Il criterio numerico locale è 1e−12 nelle rispettive unità, con dimensioni e griglie identiche. Nel caller le serie complete di posizione e velocità, le serie campo, le IC, i parametri e i tempi coincidono esattamente. Il confronto dei nomi nel workspace rileva solo `Sensors` in più. Il confronto statico conferma XML identici per i sottosistemi fisici e configurazione del solver invariata.

Il [confronto strutturale](sun_sensor_integration/evidence/structure.log) conferma inoltre proprietà e connessioni interne identiche nei dieci sottosistemi copiati e verifica la corrispondenza delle quindici porte. I primi tentativi in copia sono conservati nei log separati: le porte a bus con tipi misti non compilavano nella configurazione salvata e la prima ricerca per nome nel Dataset non identificava i log delle porte scalari. Il risultato finale usa porte scalari tipizzate e verifica il Dataset per indice di porta, con nomi e corrispondenza controllati nel file SLX.


## Risultati dell'integrazione

| Verifica | Criterio di accettazione | Esito |
|---|---|---|
| Ricezione delle interfacce | Segnali ricevuti identici alle uscite ambiente e DCM normalizzata; double 3×1 e 3×3, flag booleano | **PASS**, identità esatta sui 59.190 tick |
| Trasformazione N→B→sensore | Errore di trasformazione body <1e−12 e angoli ideali <1e−10° dal riferimento MATLAB locale | **PASS**, scarto body zero, angoli ≤7,11e−15° |
| Validità e campionamento | Confronto del flag di ogni unità con FOV rettangolare e luce al tick, passo 0,1 s entro 1e−10 s | **PASS**, zero flag discordanti per tutte le unità e griglie coincidenti |
| Misura ed errore | Misura uguale ad angolo ideale più rumore quando valido; zero esatto altrimenti, tolleranza 1e−12° | **PASS**, residuo numerico zero per tutte le unità |
| Condizione iniziale SS4 | SS4 valido e angoli ideali nulli entro 1e−12° | **PASS**, angoli [0,0]° |
| Eclissi e riacquisizione | Tutti invalidi e angoli nulli dal primo tick in ombra; flag all'uscita corrispondente al FOV | **PASS**, ingresso al tick 1879,3 s, uscita a 3924,7 s; maschera alla riacquisizione [0 0 0 1 0] |
| Copertura lungo l'orbita | Almeno una unità valida a ogni tick in luce | **PASS**, copertura 100% sui 38.736 tick in luce |
| Uscite operative | Quindici porte con ordine, tipi e contenuti corrispondenti alle uscite dei cinque sottosistemi elettronici | **PASS**, controllo statico e confronto dei log di uscita radice |
| Non regressione | Stesse condizioni fisiche e temporali, confronto degli stati e momenti entro 1e−12 nelle rispettive unità | **PASS**, differenza zero su tutte le serie confrontate |

Nell'orbita nominale senza controllo si registrano **[0, 16191, 0, 38736, 0]** tick validi rispettivamente per SS1–SS5. Dei 38.736 tick in luce, **22.545** hanno un solo sensore valido e **16.191** ne hanno due. Nessun tick in luce risulta scoperto. I restanti **20.454** tick sono in eclissi. I conteggi comprendono entrambi gli estremi temporali del run. Tre transizioni cambiano la maschera complessiva delle unità valide lungo questa specifica traiettoria di assetto.

La deviazione standard dei generatori di rumore registrati nel run è compresa fra **0,0099506° e 0,0100320°**. La verifica di integrazione controlla che il rumore di ciascun generatore arrivi alla misura con il gate corretto; le verifiche statistiche estese restano quelle della System Reverification. Le unità non illuminate nell'orbita nominale sono state controllate con cinque brevi simulazioni diagnostiche da 0,2 s, modificando solo l'IC della DCM in memoria. Per il puntamento iniziale sull'asse ottico di ciascuna unità, la maschera iniziale è risultata la corrispondente riga della matrice identità 5×5 e gli angoli ideali della selezionata sono entro **3,19e−15°** dallo zero. Gli altri parametri fisici rimangono quelli del caller.

## Stato della suite e limiti

La suite Sun Sensors è **integrata e verificata nelle condizioni sopra riportate**. Per la futura Attitude Determination sono disponibili quindici segnali a 10 Hz: validità campionata e due angoli locali misurati per ciascuna unità, con frame e ordine espliciti. Il timestamp è il tempo di simulazione del tick. La calibrazione delle DCM locali rimane in `Sensors.Sun.A_SB`. Le IC diagnostiche sono temporanee; il modello operativo conserva quelle nominali.

I rilievi noti RV-01 sulle frontiere FOV e RV-02 sullo script duplicato restano registrati nella riverifica. La copertura riportata vale per la geometria ottica e le ipotesi del modello. Auto-ombreggiamenti, ingombri reali e qualificazione hardware richiedono evidenze proprie. Le prove svolte riguardano il trasferimento delle misure dai sensori nella pianta senza controllo. La ricostruzione dei versori, fusione, TRIAD, suite gyro/magnetometro, CMG e controllo restano **NOT RUN / da implementare in incarichi successivi**. La prestazione globale ADCS resta da dimostrare.

## Artefatti e integrità

Backup dei sorgenti ricevuti in sun_sensor_integration/before (`sun_sensor_integration/before`, conservato nel workspace di audit), copie di lavoro in work (`sun_sensor_integration/work`, conservato nel workspace di audit), driver in tools (`sun_sensor_integration/tools`, conservato nel workspace di audit). Log e risultati MATLAB in [evidence](sun_sensor_integration/evidence), con `before.mat`, `after.mat`, `sensors.mat` e `diagnostic-pointing.mat`. Il [log finale](sun_sensor_integration/evidence/test.log) documenta confronto nominale, misure e puntamenti diagnostici. Gli hash dei driver sono nel manifest (`sun_sensor_integration/evidence/drivers.sha256`, conservato nel workspace di audit).

I manifest prima (`sun_sensor_integration/evidence/before.sha256`, conservato nel workspace di audit) e [dopo](sun_sensor_integration/evidence/after.sha256) registrano tutti i file fuori da `audit/`. Sono cambiati esattamente il modello globale e il caller. Il testbench separato, l'init dei sensori, i dati, i duplicati e la documentazione tecnica principale coincidono con lo stato in ingresso. I file operativi pubblicati coincidono byte per byte con le copie verificate. Gli hash dei due sorgenti modificati sono riportati qui.

| Sorgente | SHA-256 prima | SHA-256 dopo |
|---|---|---|
| `ProjectSimulink_V1.slx` | `ee96a17d06f9a797436409519db6d31051881e4b21c7803018fdeda1d096c379` | `c7789ea76d56a9ed25b83a0e05f84fa7e358663d04f759497717990755a94c98` |
| `SAD53_MAIN_SCRIPT.m` | `9c778617c4e250276f1938d3746661baa82585144d0eec18e661f5083447a26a` | `6bc07bc0d36a348f1d6ca8c990c6d4359a5725496cb61fc99047bfdc270f53fb` |
