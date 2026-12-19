# SAD-53 — Spacecraft Attitude Dynamics & Control

**Rev. documentale 6.10 — 19 dicembre 2026 · candidato funzionale AD autonoma su M11.** Checkpoint Sensor Suite M11 pubblicato e verificato con H01–H06, architettura D-M11-09. Il precedente checkpoint funzionale era la Rev. 5.4 M10.3. Baseline storica pre-gyro Rev. 5.2. Per convenzioni e passaggio di consegne consultare il [documento per il gruppo](docs/SAD53_Team_Handoff_IT.md).

Politecnico di Milano · Gruppo 53 · A.A. 2026–2027 · Consegna ufficiale 7 gennaio 2027.

## Checkpoint

La pianta accoppia dinamica e cinematica DCM N→B. Gravity Gradient e Magnetic Torque sono attivi, il modello autonomo Sole/eclissi alimenta cinque Leonardo S3 nel sottosistema `Sun Sensors`. Il confronto prima/dopo integrazione su 5918,9 s a passo 0,1 s ha dato differenza zero sulle serie di moto e perturbazioni. La suite espone tre vettori 5×1 a 10 Hz: `SS_valid`, `SS_alpha_x` e `SS_alpha_y`, nell’ordine SS1–SS5. Le verifiche coprono i casi dichiarati nel registro. La prestazione dell'ADCS completo resta da dimostrare.

| Componente | Stato corrente |
|---|---|
| Orbita e ambiente | Propagazione J₂ e IGRF14 nel caller, input su almeno un periodo. Sole semplificato ed eclissi cilindrica autonomi |
| Dynamics/Kinematics | Accoppiate, casi analitici e bilanci orbitali superati; convergenza provata per le dinamiche considerate |
| Perturbazioni | GG + magnetico motivati quantitativamente nello scenario provato; sensitività nelle manovre pendente |
| SRP / drag | SRP commentata con anomalia del braccio rinviata; drag nello script comparativo |
| Sun Sensors | Cinque Leonardo S3 con misalignment di montaggio attivo nella missione locale. Banco T01–T13 e integrazione G01–G10 verificati. |
| Gyro / magnetometro | Gyro ASTRIX NS Standard Performance integrato e verificato in M9. PEGASUS-30K verificato al banco in M10.2 e integrato con non regressione in M10.3. |
| Attitude Determination | Profilo H originale e SVD equivalente nel globale. Orbita nominale, autonomia e non regressione PASS. AD-FV-01/03 chiusi nel banco precedente; AD-FV-02 aperto vicino alla degenerazione. |
| CMG e controllo | Sviluppi futuri per detumble, slew e puntamento su tre assi |

## Requisiti e scelte

Il corso richiede classe large, DCM, Sun Sensor e CMG assegnati secondo il registro di gruppo, due perturbazioni motivate, detumble/slew/puntamento, confronto controllato/libero con almeno una metrica statistica e almeno un'orbita. Le prescrizioni generali sono in `references/course/project_instructions/00 - Instructions for projects.pdf`, pp. 2–6.

Sun-pointing `+z_B`, cinque Leonardo S3 e target proposto P95≤0,5° in luce dopo acquisizione sono scelte del gruppo. Il riferimento completo di rollio e il criterio di acquisizione restano da formalizzare. Il PDF imaging/nadir iniziale è storico.

## Architettura e avvio

La radice applicativa nel clone è `PROGETTO SAD/baselines/SAD53_5_2_pre_gyro/`. Il branch locale `phase-ii/sensor-suite` parte dal commit `cd026633109ae743d3c4e7725c5c79a04ece38df`. Aprire una sessione MATLAB su questa radice. Sul Mac l’alias Finder `SAD-53 — Avvio MATLAB` nella cartella `~/Desktop/MATLAB/` apre direttamente la radice applicativa. Le istruzioni del clone sono in [AGENTS.md](../../../AGENTS.md).

`SAD53_MAIN_SCRIPT.m` prepara orbita, dati ambientali e parametri sensori. Simulink si avvia separatamente. A livello radice di `ProjectSimulink_V1.slx` sono presenti `Enviroment` (nome effettivo), `Governing Equations`, `Kinematics`, `Sun Sensors`, `Gyroscope` e `Magnetometer`. La DCM vera serve alla generazione fisica delle misure. Le uscite includono validità e due angoli locali dei Sun Sensors, velocità e flag gyro, campo magnetico e flag simulati. Il ramo AD in `ProjectSimulink_V1` usa i riferimenti N, il primo Sun Sensor valido e la misura magnetometrica. Il diagramma separa `Sun sensor adapter`, `Magnetometer adapter`, `Attitude_profile_matrix_H` e `SVD`. Registra `A_BN_hat` e `AD_absolute_valid`.

Dalla radice del progetto, con i file dati già presenti:

```matlab
projectRoot = pwd;
run(fullfile(projectRoot,'SAD53_MAIN_SCRIPT.m'));
out = sim(fullfile(projectRoot,'ProjectSimulink_V1.slx'), ...
    'ReturnWorkspaceOutputs','on');
```

Per l'analisi dei momenti usare esplicitamente `run(fullfile(projectRoot,'torque_disturbance.m'))`. Lo script contiene `clear; clc; close all`. La copia Windows è conservata in archivio fuori dal path operativo. I coefficienti IGRF-14 operativi sono incorporati nel caller; il file originale resta disponibile per le analisi storiche. Il fallback di download dello script resta presente.

`validation/SAD53_SunSensor_Noise_Test.m` avvia il testbench separato. Coverage effettua un calcolo geometrico, FOV e Sampling preparano gli input e richiedono la configurazione diagnostica del banco descritta nei report. Ambiente effettivamente provato MATLAB R2026b Update 1, Simulink 26.2, Mac `maca64`; batch autorizzato fuori sandbox. Nessun `genpath` su archivio/cache o `savepath`.

## Mappa della cartella

- Sorgenti e dati di avvio in radice. Le funzioni, l’init dei sensori, il banco e le prove sono in `functions/`, `SUN_SENSORS/` e `validation/`.
- Manuali di progetto in `docs/`. La [relazione sulla geometria dei cinque sensori](docs/GEOMETRIA%20E%20SCELTA%20SUN%20SENSORS/SAD53_M4_Report.pdf) è inclusa in PDF. Sorgente LaTeX e figure separate restano nel workspace di lavoro.
- Materiali di consultazione in `references/`. Esempi e sorgenti storici in `archive/`, escluso dal path MATLAB.
- Rapporti e risultati delle verifiche in `audit/`. L’[inventario locale](SAD53_Local_Workspace.md) registra la pulizia e le dipendenze operative.

## Documenti e prossima attività

M8.1 ha verificato i 17 sorgenti e la risoluzione univoca da directory neutra. La non regressione nominale ha dato 26 serie identiche su 59.190 tick. [Rapporto M8.1](audit/migration_m8_1/SAD53_M8_1_Migration_Report.md) · [Mappa delle evidenze](audit/migration_m8_1/Evidence_Map.md)

- [Technical Baseline](docs/SAD53_Technical_Baseline.md) — modelli, parametri, frame e interfacce.
- [Verification](docs/SAD53_Verification.md) — revisioni provate, criteri, risultati e anomalie.
- [Decision Log](docs/SAD53_Decision_Log.md) — cronologia, decisioni approvate e rinvii.
- [Local Workspace](SAD53_Local_Workspace.md) — inventario, hash, entry point e trasferimento ChatGPT.

**Punto di ripartenza.** Candidato AD autonomo su M11, verificato nel perimetro nominale, in PREPARE per il branch operativo. L’originale è visibile in `PROGETTO SAD/Attitude determination/`. Il tracciamento del salvataggio originale della fixture magnetometrica resta aperto.

**Roadmap — SSFR (PLANNED):** dopo l'integrazione dei Sun Sensors, del giroscopio e del magnetometro e dopo una prima implementazione dell'Attitude Determination, prima della validazione finale della determinazione d'assetto. Riesaminare i datasheet; separare accuratezza complessiva, precisione, rumore casuale ed errori sistematici; valutare bias, misalignment, scale factor, quantizzazione, latenza e fenomeni hardware pertinenti; evitare doppi conteggi; propagare gli errori sensoriali sull'assetto e confrontarli con i requisiti di puntamento. Introdurre solo affinamenti fisicamente giustificati e rilevanti per le prestazioni.

Limiti da conservare: hardware Leonardo in LEO da qualificare, masse equivalenti, Sole/ombra semplificati, precisione assoluta dei frame geomagnetici, sensibilità delle coppie e adeguatezza del passo nelle future manovre. RV-01 resta aperto sul bordo numerico del FOV. Per RV-02, lo script omonimo è stato tolto dal path operativo locale. Il duplicato nel repository condiviso resta documentato nel piano di rilascio.

## M9 — Giroscopio integrato

Il modello globale esporta alle porte 6–8 `omega_S_meas`, `Gyro_inRange` e `Gyro_available`. L’integrazione M9 è verificata sull’orbita nominale, con le 26 serie M8.1 identiche. La Rev. 5.3 identifica la verifica storica M9. La Rev. 5.2 resta il riferimento storico. [Rapporto e guida M9](audit/m9_integration/Report.md)

## M10.2 — Banco magnetometro isolato

La libreria e il testbench PEGASUS-30K sono in `MAGNETOMETER/`. Banco **PASS T01–T10**, 118.377 tick sul caso J₂/IGRF14. Il sensore espone una misura SI a 10 Hz, una verità ideale campionata e diagnostica simulata. [Rapporto e riproduzione](audit/m10_2/Report.md)

## M10.3 — Magnetometro integrato

Il globale espone alle porte 9–11 `B_M_meas`, `Mag_inRangeTruth` e `Mag_available`. Orbita nominale **PASS I01–I09** con 59.190 tick. Le 26 serie M8.1 e le sette serie gyro M9 sono identiche; P95 angolare del vettore magnetico 0,4436°. [Rapporto e verifica](audit/m10_3/Report.md)


## M11.8 — Misalignment dei Sun Sensors integrato e verificato

G01–G10 PASS su 59.190 tick. Con misalignment OFF le misure e le serie di riferimento coincidono bit per bit con M10.3. Con misalignment ON la copertura campionata in luce è 100% e SS2 perde 51 tick di ridondanza. Per avviare la missione in OFF impostare SAD53_SUN_MISALIGNMENT=off nel processo MATLAB. In MATLAB, setenv con valore vuoto o on ripristina la modalità ON alla successiva esecuzione del caller. [Rapporto e riproduzione](audit/m11_integration/Report.md) · [Review M11.9](audit/m11_checkpoint/Review.md)


## M11 — Uniformazione architetturale D-M11-09

Banco e globale applicano il montaggio nominale e il misalignment in due Product espliciti. H01–H06 PASS. OFF e le sequenze raw sono identiche ai riferimenti. In ON la copertura campionata resta 100% in luce e il P95 della misura solare coincide con M11.8. [Rapporto e riproduzione](audit/m11_architecture/Report.md)

## Checkpoint pubblicato M11

Al riallineamento del 16 dicembre 2026 il clone operativo `SAD53_Phase_II` ha raggiunto il checkpoint funzionale M11 con D-M11-09 `ee07d1aedc57ef763105a706e14b773556891629` su `phase-ii/sensor-suite`. Lo SHA identifica la configurazione funzionale verificata. Con la pubblicazione della Rev. documentale 6.3, HEAD del branch avanzerà al commit dei documenti. L’alias MATLAB punta alla radice applicativa canonica. [Commit pubblicato](https://github.com/alessaaandras/SAD_project/commit/ee07d1aedc57ef763105a706e14b773556891629)

**Avvio autonomo:** `ProjectSimulink_V1.slx` e `SAD53_MAIN_SCRIPT.m` costituiscono i due soli file operativi. I sottosistemi Gyroscope e Magnetometer sono incorporati e ispezionabili prima dell’avvio del caller; le librerie e le funzioni originarie restano come archivio. Autonomia e orbita nominale verificate.
