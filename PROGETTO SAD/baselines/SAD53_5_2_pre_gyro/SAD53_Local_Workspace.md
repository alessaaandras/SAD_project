# SAD-53 — Local Workspace

**Rev. 5.2 — 4 dicembre 2026.** Inventario del checkpoint pre-gyro e tracciabilità delle revisioni. Consultare il [passaggio di consegne](docs/SAD53_Team_Handoff_IT.md) e il [manifest dei sorgenti](audit/SAD53_sources.sha256).

**Aggiornamento locale del 4 dicembre 2026.** Il [manifest del riordino](audit/workspace_cleanup/manifest.tsv) registra origini, destinazioni e SHA-256. Sono stati rimossi solo metadati Finder, cache rigenerabili e la copia IGRF14 identica al file in radice. Le versioni storiche, gli elaborati e le prove sono conservati. Il controllo è per hash e riferimenti statici.

## 1. Provenienza e revisioni

Il trasferimento del 2 dicembre proviene dallo ZIP `SAD_project-f373121facdedb3022e426a7c11a7425764053f7` attribuito a `alessaaandras/SAD_project`. Il commit è desunto dal nome della cartella estratta, senza checkout Git verificata. In quel checkpoint furono acquisite sette funzioni autentiche, la copia dello script torque e i coefficienti; i tre sorgenti principali coincidevano con la cartella estratta. Questa identità di trasferimento resta storica dopo le correzioni approvate.

| Fase | Modello globale SHA-256 | Caller SHA-256 |
|---|---|---|
| Trasferimento / audit A | `8dfbabd6be00047e2e7d245026f36cf8cf0ba87bae2d78eac7217c3f1778a19b` | `0660420971d4e4089bd8f329fde419d4a095963d45849dce6181f52bf4aba90a` |
| Dopo correzioni / riverifica C–R | `ee96a17d06f9a797436409519db6d31051881e4b21c7803018fdeda1d096c379` | `9c778617c4e250276f1938d3746661baa82585144d0eec18e661f5083447a26a` |
| Dopo integrazione S, storico | `c7789ea76d56a9ed25b83a0e05f84fa7e358663d04f759497717990755a94c98` | `6bc07bc0d36a348f1d6ca8c990c6d4359a5725496cb61fc99047bfdc270f53fb` |

| Dopo M1/M2, storico | `82183c538ad0ec2111cb035c7eb62a72b573c66e21ba75cae34133a9eeb1570f` | `6bc07bc0d36a348f1d6ca8c990c6d4359a5725496cb61fc99047bfdc270f53fb` |
| Rev. 5.2, operativo | `8a69f4b4fe0382e0653b5eaadb58ab54bc3b3dd8b09c8009a7ea5a9b26221d0c` | `6bc07bc0d36a348f1d6ca8c990c6d4359a5725496cb61fc99047bfdc270f53fb` |

Il binario corrente e la sua non regressione rispetto a M1/M2 sono registrati nel [piano di rilascio](audit/SAD53_Current_Non_Regression_Report.md). Il riordino non ne cambia i byte.

La verifica documentale del consolidamento Rev. 5.0 confermava corrispondenza di tutti i sorgenti operativi e coefficienti presenti nei manifest S. Le differenze rispetto ad A/C/R sono quelle delle fasi successive, non una divergenza non spiegata. Le prove R del banco restano riferite al testbench corrente; i test R della pianta appartengono alla revisione precedente all'integrazione. La prova S confronta il run nominale prima/dopo con differenza zero, senza ripetere ogni caso R.

## 2. Inventario operativo

| Percorso dalla radice | Ruolo e dipendenze |
|---|---|
| `SAD53_MAIN_SCRIPT.m` | Init canonico orbitale/ambientale/assetto, dati rN/vN/BN, parametri sensori; prepara ma non invoca sim |
| `ProjectSimulink_V1.slx` | Globale accoppiato con Sun & Eclipse e Sun Sensors; richiede caller completato |
| `torque_disturbance.m` | Entry point canonico di confronto dei quattro momenti; analisi su due periodi |
| `functions/circularStateECI.m` | IC orbitali, commento nodo corretto |
| `functions/inertiaMomentsMatrix.m` | Inerzia del modello equivalente |
| `functions/nodalRateJ2.m` | Fit nodale per calibrazione inclinazione |
| `functions/twoBodyJ2.m` | Propagatore J₂ |
| `functions/m_mag_functions/MagneticField_perturbation.m` | Campo IGRF14 in N in nT, input posizione in m |
| `functions/m_mag_functions/SAD53_GMST.m` | GMST iniziale |
| `functions/m_mag_functions/SAD53_readIGRF14.m` | Coefficienti interpolati con SV 2025–2030 |
| `igrf14coeffs.txt` | Unica copia operativa, letta dagli entry point in radice |
| `SUN_SENSORS/SAD53_Sensors_Init.m` | Unica fonte parametri dei cinque sensori |
| `SUN_SENSORS/SAD53_SunSensor_Testbench.slx` | Banco indipendente completo SS1–SS5 |
| `validation/SAD53_SunSensor_Coverage_leonardo.m` | Studio geometrico a 50.000 direzioni |
| `validation/SAD53_SunSensor_FOV_Test.m` | Preparazione input FOV |
| `validation/SAD53_SunSensor_Sampling_Test.m` | Preparazione input rampa/sampling |
| `validation/SAD53_SunSensor_Noise_Test.m` | Sim del banco e analisi Noise/eclissi |
| `earth_texture.png` | Visualizzazione facoltativa, ricerca relativa al CWD |
| `references/` | Requisiti, Bernelli I–III, Dozio, laboratori inclusi 10/11, libro GNC, datasheet S3 e missione storica |
| `docs/SAD_Laboratory_Knowledge.md` | Metodologia conservata; il registro Verification definisce lo stato corrente |
| `archive/` | Versioni storiche, script torque legacy ed esempi dei colleghi, esclusi dal path |

I modelli di gyro/magnetometro, TRIAD, CMG e controllo non sono presenti fra i sorgenti operativi acquisiti. Le cache generate nelle copie diagnostiche restano in audit. Le cache operative vengono rigenerate da Simulink quando servono. Usare i file salvati e gli hash.

## 3. Entry point e portabilità

Dalla radice si esegue il caller con percorso esplicito e poi `sim` sul modello globale. Il caller usa fullfile per `functions/`, `functions/m_mag_functions/` e `SUN_SENSORS/`. L'init sensori è isolato in una funzione locale per preservare il workspace missione. Il modello richiede `Sensors` oltre alle variabili della pianta. Gli script validation aggiungono SUN_SENSORS a partire dalla loro cartella.

Da una directory neutra è necessario rendere raggiungibile la radice oppure usare il percorso completo. I test da due CWD di R riguardano il caller pre-integrazione; S verifica il caller integrato nella radice della copia. Nessun nuovo test da directory neutra sul caller S è stato eseguito in questo consolidamento.

| Duplicato / limite | Stato osservato e uso canonico |
|---|---|
| `archive/legacy/functions/torque_disturbance.m` | SHA-256 `156a99207d5e4b80100cb2009a5af6ab73cf3333590d859c58320fad1902a3e8`, versione storica con path Windows |
| `torque_disturbance.m` in radice | SHA-256 `7248e5ed484922eea12322055b18e12e60b3d1a544fead135bd6c037ce2aaf00`, percorsi corretti; diverso dal duplicato |
| IGRF14 in radice | La copia identica in functions è stata rimossa. SHA-256 `8f8d88403028fc4ee92c4f38d97b46e0a87e2cfc496045b43c9e26c1d6b0903c` |
| Shadowing RV-02 | La causa locale era la copia omonima in functions. Dopo lo spostamento, evitare di aggiungere archive al path. Usare `run(fullfile(projectRoot,'torque_disturbance.m'))` |
| Script torque | Contiene clear/clc/close all; fallback websave se IGRF manca. Il file dati deve essere disponibile localmente |
| Texture | Può mancare dalla figura da CWD neutra; il caller usa una superficie semplice come fallback |
| Ambiente di esecuzione | MATLAB/Simulink R2026b Update 1 (26.2) su maca64, licenza Simulink verificata nei run. Sandbox Codex bloccava avvio; batch specifici autorizzati fuori sandbox funzionanti |

Usare i percorsi canonici. Evitare `genpath` su archivio, riferimenti e copie diagnostiche.

## 4. Report, backup ed evidenze

| Materiale ricollocato | Percorso corrente |
|---|---|
| Studio M4 con relazione, LaTeX e figure | `docs/GEOMETRIA E SCELTA SUN SENSORS/` |
| Progetto di esempio di Daniele | `archive/examples/File Progetto Daniele/` |
| Script torque storico | `archive/legacy/functions/torque_disturbance.m` |
| Prompt usato per l’audit | `audit/SAD53_Audit_Prompt.md` |


| Percorso | Contenuto |
|---|---|
| `audit/SAD53_System_Verification_Review.md` | Audit iniziale A, anomalie e benchmark teorici/numerici |
| `audit/evidence/`, `audit/tools/`, `audit/work/` | Hash A, estrazioni fonti, inventari SLX, log, MAT, driver e copie |
| `audit/SAD53_Correction_Report.md` | Interventi approvati, risultati preliminari C |
| `audit/corrections/{before,work,tools,evidence}/` | Backup, copie C, script, hash prima/dopo, log e MAT |
| `audit/SAD53_System_Reverification_Report.md` | Casi analitici accoppiati, bilanci, convergenza e sensori R |
| `audit/reverification/{work,tools,evidence}/` | Copie R, driver, free/known/orbit MAT, statistiche e run da due CWD |
| `audit/SAD53_SunSensor_Integration_Report.md` | Integrazione S e confronto nominale prima/dopo |
| `audit/sun_sensor_integration/{before,work,tools,evidence}/` | Backup pre-S, copie, driver, before/after/sensors/diagnostic-pointing MAT, manifest e log |
| `audit/documentation_consolidation/` | Backup dei cinque Markdown precedenti, confronto delle revisioni, hash sorgenti/report prima e dopo il consolidamento |

I file di evidenza pregressi rimangono immutati. I risultati numerici sono quelli dei log finali, mentre file `first/second/third` documentano tentativi e limiti dei driver. Le cartelle di lavoro contengono cache diagnostiche e non vanno aggiunte in blocco al path o trasferite come sorgenti canonici.

## 5. Distribuzione

Questa cartella è una baseline temporanea. L’archivio, le copie diagnostiche e i riferimenti bibliografici citati sopra descrivono il workspace d’origine. Il contenuto distribuibile è identificato dal manifest dei sorgenti e dalla traccia della PR prevista.