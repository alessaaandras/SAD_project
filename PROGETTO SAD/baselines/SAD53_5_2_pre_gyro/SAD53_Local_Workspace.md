# SAD-53 — Local Workspace

**Rev. documentale 5.7 — 12 dicembre 2026 · Integrazione gyro M9.** Baseline funzionale pre-gyro Rev. 5.2. Riordino locale verificato il 9 dicembre 2026 in M8.1.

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

Eseguire `SAD53_MAIN_SCRIPT.m` dalla radice applicativa o con percorso completo, quindi avviare `ProjectSimulink_V1.slx`. Il caller aggiunge esplicitamente `functions/`, `functions/m_mag_functions/` e `SUN_SENSORS/`. Dati geomagnetici da `igrf14coeffs.txt` locale. Lo script torque resta un’analisi separata. Il suo fallback web è condizionato all’assenza di IGRF14. In M8.1 l’identità dei 17 sorgenti è stata verificata prima e dopo il run, con risoluzione univoca in MATLAB. [Manifest operativo](audit/SAD53_sources.sha256)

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
