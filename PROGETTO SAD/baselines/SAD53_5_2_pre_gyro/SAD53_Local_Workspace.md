# SAD-53 — Local Workspace

**Rev. documentale 6.10 — 19 dicembre 2026 · candidato funzionale AD autonoma su M11.** Checkpoint Sensor Suite M11 pubblicato, architettura D-M11-09. Il precedente checkpoint funzionale era la Rev. 5.4 M10.3. Baseline storica pre-gyro Rev. 5.2. Riordino locale verificato il 9 dicembre 2026 in M8.1.

## Percorsi e Git

| Elemento | Percorso o riferimento |
|---|---|
| Clone | `~/Desktop/MATLAB/SAD53_Phase_II/` |
| Radice applicativa unica, relativa al clone | `PROGETTO SAD/baselines/SAD53_5_2_pre_gyro/` |
| Alias Finder | `~/Desktop/MATLAB/SAD-53 — Avvio MATLAB`, verificato sulla radice applicativa |
| Configurazione Git in M8.1 | Branch `phase-ii/sensor-suite` creato da `cd026633109ae743d3c4e7725c5c79a04ece38df` e inizialmente privo di upstream |
| Configurazione Git al 10 dicembre 2026 | Branch `phase-ii/sensor-suite` con upstream `origin/phase-ii/sensor-suite` |
| Remote `origin` | `https://github.com/alessaaandras/SAD_project.git` |
| Workspace originale | `~/Desktop/MATLAB/PROGETTO SAD/`, conservato in attesa di una copia indipendente verificata |
| Archivio storico | `~/Desktop/MATLAB/SAD53_Backup_2026-12-09_M8.1/PROGETTO SAD/`, con manifest storico `SHA256SUMS` nella directory superiore |
| Evidenze e copia prima del riordino | `M8.1_evidence/` accanto al sottoalbero storico, con manifest proprio |

Sparse checkout in modalità cone sul sottoalbero applicativo. Git include file di antenati della cone e mantiene la storia. Il modello condiviso omonimo è fuori dalla radice operativa. Gli originali dei documenti del clone sono recuperabili al commit pre-gyro. Le varianti documentali locali del workspace precedente sono nel backup.

## Avvio e configurazione

Eseguire `SAD53_MAIN_SCRIPT.m` dalla radice applicativa o con percorso completo, quindi avviare `ProjectSimulink_V1.slx`. Il caller autonomo incorpora le funzioni operative e i coefficienti IGRF-14. Le directory delle precedenti librerie e il file dati originale restano archivi storici fuori dal path operativo. Lo script torque resta un’analisi separata. Il suo fallback web è condizionato all’assenza di IGRF14. In M8.1 l’identità dei 17 sorgenti è stata verificata prima e dopo il run, con risoluzione univoca in MATLAB. [Manifest operativo autonomo](audit/SAD53_sources.sha256) · [Manifest storico Rev. 5.2](audit/m10_3/SAD53_pre_gyro_sources.sha256)

`incoming/` conserva i contributi originali e la provenienza a livello di singolo file. La selezione locale completa di PDF per M8 e AD resta in `references/`. Usare `.runtime/` alla radice del clone per cache, codegen, preferenze isolate e output diagnostici delle prove future. `.git/info/exclude` esclude `/.runtime/`, la copia applicativa di `references/` e `.DS_Store` anche nelle directory antenate. Gli ignore tracciati coprono già cache, MAT di audit e metadati di piattaforma. [Inventario incoming](incoming/README.md)

## Tracciabilità

GitHub è la fonte autorevole per ChatGPT della configurazione pubblicata. Per identificare una configurazione riproducibile, usare il repository, il branch e lo SHA del commit. Dot è configurato per il monitoraggio quotidiano dei branch e della documentazione alle 22:00 `Europe/Rome`, esclusivamente in lettura. La prima esecuzione automatica resta da confermare. [Procedura checkpoint](docs/SAD53_Checkpoint_Procedure.md)

Report indispensabili, manifest e log selezionati restano nel clone. La mappa riporta i percorsi per recuperare i riferimenti storici completi, i driver, il comparatore e il materiale non distribuito. Il log MATLAB M8.1 e i driver sono in `audit/migration_m8_1/`. Consultare il rapporto per la lista esatta dei file destinati a ChatGPT. [Mappa delle evidenze](audit/migration_m8_1/Evidence_Map.md) · [Rapporto M8.1](audit/migration_m8_1/SAD53_M8_1_Migration_Report.md)

## Esito del riordino

- **CLN-01.** Il vecchio clone `~/Documents/GitHub/SAD_project/` è nel Cestino del Mac. I suoi 310 oggetti erano già presenti in Phase II. I 20 file di LAB03, LAB04, LAB05 e LAB07 sono stati letti e confrontati da `origin/main` locale al commit `dff591882a2ab5b7e0aabd989a404293ac93f046`. Il Cestino resta disponibile per il ripristino.
- **CLN-02.** Ripristinato dal workspace originale il solo `.DS_Store` divergente nel backup storico. Manifest conforme per 490 file su 490. La rimozione dell’originale resta pendente. Il backup e il clone risiedono sullo stesso volume e al 9 dicembre 2026 manca una copia indipendente verificata.
- **CLN-03–10.** Rimossi tre `.DS_Store` locali e il runtime rigenerabile M8.1 dopo l’archiviazione di `nominal.mat`. Conservati i PDF locali, gli incoming, i documenti e le evidenze ufficiali. Verificati i 17 SHA-256 operativi, le esclusioni Git e la destinazione dell’alias Finder. Branch, HEAD e sparse checkout cone confermati. Il checkpoint prima del riordino è stato ripristinato in una directory di prova e verificato con `git fsck`.

## Banco gyro M9

`GYROSCOPE/` contiene libreria, banco indipendente, init, driver e criteri. Lavorare da sessione separata e aggiungere soltanto questa cartella al path. I risultati, gli SHA-256 e il grafico finale sono sotto `.runtime/m9-gyro-implementation/run-verified/` alla radice del clone. I binari di evidenza, la scheda Exail scaricata e le fonti locali restano fuori dal pacchetto Git. [Rapporto M9 e istruzioni di riproduzione](audit/SAD53_M9_Gyroscope_Verification.md)

Il consolidamento del 12 dicembre usa la libreria annotata come fonte per il generatore del banco. Le nuove evidenze e il pacchetto da approvare sono sotto `.runtime/m9-gyro-consolidation-2026-12-12/`. Le evidenze originali restano nel percorso del 10 dicembre indicato sopra.

## Evidenze dell’integrazione M9

La sessione isolata, i backup verificati dei due entry point e gli hash delle evidenze sono sotto `.runtime/m9-gyro-integration/`. Il comparatore M8.1 è stato risolto nell’archivio sotto `VECCHIO/` e verificato tramite SHA-256. L’archivio non è una dipendenza del normale avvio. [Riproduzione e manifest](audit/m9_integration/Report.md)

## Banco magnetometro M10.2

`MAGNETOMETER/` contiene libreria, banco indipendente, init, generatori, driver e criteri. Da una sessione MATLAB neutra usare questa cartella sul path e una sottocartella nuova in `.runtime/m10.2/` per cache, codegen e output. Il generatore offline aggiunge esplicitamente le sole cartelle delle funzioni orbitali e geomagnetiche per il tempo necessario al calcolo. L’area diagnostica conserva il backup incoming verificato, la ricerca CFG-02, i log, i MAT e il grafico finale. Il MAT storico entra solo nel confronto CFG-02. [Rapporto](audit/m10_2/Report.md) · [Manifest](audit/m10_2/SAD53_M10_2_sources.sha256)

## Evidenze dell’integrazione M10.3

`.runtime/m10.3/pre/` conserva gli entry point M9 verificati e `.runtime/m10.3/run/` i log, i MAT e le figure della missione. `.runtime/m10.3/bench/` documenta la ripetizione T01–T10. I comparatori M9 restano nell’area diagnostica M9 e sono richiesti dal solo driver di verifica. Il PREPARE locale e il catalogo SHA-256 documentano il pacchetto sottoposto all’approvazione di M10.3. [Rapporto M10.3](audit/m10_3/Report.md)


## Evidenze M11.6 e M11.8

.runtime/m11 contiene il Run 03 isolato. .runtime/m11_integration/pre/M10_3 contiene la copia M10.3 verificata contro i 21 hash storici. Le quattro missioni sono nelle directory A, B, C e Cr. Il replay e l'analisi verify02 usano comparatori hashati senza duplicare i grandi MAT M8.1 e M9. Durante la verifica del 16 dicembre 2026, prima della pubblicazione e del riallineamento M11, il remoto osservato era `17cf9fc5ebad1f6f3c79f5c9fb7abbf025944582` e HEAD del clone principale era `266eafc8f3d301a1787470710b7e0c98ed9ffdd6`. Il manifest M11.8 identifica la configurazione verificata in quella fase. [Percorsi e riproduzione](audit/m11_integration/Report.md)


## M11.9 — Provenienza del checkpoint

Il pacchetto storico PREPARE M11.9 e il suo inventario sono in `.runtime/m11_checkpoint/`. Documentano la proposta antecedente alla revisione architetturale D-M11-09. Il manifest operativo M11 ha 22 voci. La copia del manifest operativo M10.3 conserva i 21 hash di quella configurazione e va verificata sulla copia pre/M10_3. Le evidenze locali M11.6 e M11.8 sono repertoriate per hash e percorso. Per i log inclusi nel pacchetto, il registro PP-01 accoppia l’originale locale e la copia anonimizzata. [Manifest operativo](audit/SAD53_sources.sha256) · [Manifest storico M10.3](audit/m10_3/SAD53_M10_3_operational.sha256) · [Review M11.9](audit/m11_checkpoint/Review.md)


## M11 — Evidenze dell’architettura a blocchi

.runtime/m11_architecture/pre conserva la copia verificata dei 42 file del PREPARE M11.9. Il pacchetto originale si trova nella precedente directory .runtime/m11_checkpoint. Per il candidato D-M11-09 furono preparati il manifest operativo e un nuovo pacchetto, poi approvato. Il PREPARE riallineato sul padre `17cf9fc5ebad1f6f3c79f5c9fb7abbf025944582` è archiviato in `.runtime/m11_architecture/realigned/`. Le acquisizioni definitive, la figura esportata dal modello e i log della suite H sono sotto .runtime/m11_architecture/final. [Rapporto e riproduzione](audit/m11_architecture/Report.md)

## Riallineamento operativo dopo M11

Al termine del riallineamento del 16 dicembre 2026, HEAD del clone principale e `origin/phase-ii/sensor-suite` coincidevano con il checkpoint funzionale M11 `ee07d1aedc57ef763105a706e14b773556891629`. Con la pubblicazione della Rev. documentale 6.3, HEAD avanzerà al commit documentale. Lo SHA M11 resta l’identificativo della configurazione funzionale verificata. L’alias MATLAB identifica la radice applicativa canonica. Il worktree di pubblicazione è stato scollegato da Codex e rimosso dopo averne verificato la pulizia. Il delta precedente e la verifica di recupero sono sotto `.runtime/m11_workspace_realign/`. Le evidenze di pubblicazione sono sotto `.runtime/m11_architecture/realigned/publish/`. [Commit pubblicato](https://github.com/alessaaandras/SAD_project/commit/ee07d1aedc57ef763105a706e14b773556891629)

## AD diretto — 19 dicembre 2026

Modello globale derivato dai sorgenti M11 `ee07d1ae`; AD incorporata in `ProjectSimulink_V1.slx`. Il caller è quello M11, quindi non richiede una libreria AD esterna. Originali `AD_def.slx`, `AD_test.slx` e `quest_test.m` da `17cf9fc5` visibili nella cartella condivisa `PROGETTO SAD/Attitude determination/`, fuori dal path operativo. Il precedente candidato intermedio e il suo PREPARE restano archiviati in `.runtime/ad-intermediate/` e `.runtime/ad-intermediate-v2/backup/` (24 file, manifest verificato). Il nuovo modello sostituisce il candidato precedente. M12 e M12-S restano nelle copie di recupero già verificate. Gli script diagnostici isolati e il log della sola verifica essenziale sono in `.runtime/ad-intermediate-v2/`.

Raggruppamento grafico AD, 19 dicembre 2026. La copia precedente è in `.runtime/ad-intermediate-layout/backup/` con manifest SHA-256 verificato. Modello precedente `0eaa7eb3cf8907acc6f22f8e1875f590c9130b485c043ddbce0775c1cda05f2d`, modello raggruppato `2a7415ddb317fa9030c2c4b0058d410a16772577e5b0853bf2956f665b3efa2c`. Il modello resta incorporato nel globale. Log diagnostico della verifica essenziale in `.runtime/ad-intermediate-layout/run/check.log`.

Verifica funzionale AD congelata, 19 dicembre 2026. Copia operativa di 22 sorgenti verificati, fixture deterministica e singola orbita nominale in `.runtime/ad-frozen-verification/`; `Sources.sha256` e `Evidence.sha256` identificano sorgenti, driver, input M11 e risultati. La configurazione congelata allora verificata aveva SHA-256 `2a7415ddb317fa9030c2c4b0058d410a16772577e5b0853bf2956f665b3efa2c`.

## Autonomia dei due file, 19 dicembre 2026

Il caller incorpora inizializzazioni, funzioni e coefficienti IGRF-14; non aggiunge cartelle di progetto al path. Le librerie originali in `GYROSCOPE/` e `MAGNETOMETER/`, le funzioni e i dati originari restano materiale storico. Copia e manifest di recupero in `.runtime/ad-two-files/backup/`; evidenze nominali isolate in `.runtime/ad-two-files/run/`.

PREPARE del 19 dicembre 2026. HEAD e remoto effettivo `a4674ca4a7ccd4e77844eb221f300eeadb00adf4`, branch `phase-ii/sensor-suite`, repository pubblico (lettura GitHub autenticata). M12 recuperabile in `.runtime/m12-simplification/backup/` (76 voci verificate); evidenze originali in `.runtime/ad_m12/`. M12-S recuperabile in `.runtime/ad-intermediate/M12-S-backup/` (86 voci verificate); evidenze in `.runtime/m12-simplification/`. Le prove restano associate ai propri manifest. [Inventario delle evidenze correnti](audit/ad_autonomous/Evidence.tsv).
