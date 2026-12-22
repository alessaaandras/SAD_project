# SAD-53 — Decision Log & Handoff

**Rev. documentale 6.10 — 19 dicembre 2026 · candidato funzionale AD autonoma su M11.** Decisioni del gruppo. Baseline funzionale pre-gyro Rev. 5.2. Le prove e i rilievi sono nel [Verification Register](SAD53_Verification.md).

## 1. Cronologia preservata

| Data | Decisione / osservazione | Evoluzione e fonte |
|---|---|---|
| 3–8 novembre 2026 | Missione iniziale imaging/nadir e pianta Orbit–Dynamics–Kinematics–Environment | PDF interno v1.0 resta storico. Mass budget separato telescopio/CMG e inerzia nominale diversa dal bus equivalente attuale |
| Novembre | Gruppo passa a Sun-pointing +z_B, DCM e CMG assegnati; target proposto P95≤0,5°, niente Star Tracker nella suite corrente | Riferimento completo a tre assi e prestazione ancora da definire/dimostrare |
| 23 novembre | AQUILA-H02 e confronto di geometrie a 4/5 unità, FOV conico | Storico; non trasferire automaticamente risultati alla variante Leonardo |
| 25–27 novembre | Leonardo S3, cinque unità, FOV rettangolare, copertura e pannelli | Datasheet locale 2017, ipotesi e riserva qualificazione LEO conservate |
| 27–29 novembre | SS1 rappresentativo, eclissi sintetica, sampling 10 Hz, rumore, log e Noise Test | Evidenze dell'utente e revisione statica antecedenti alle nuove esecuzioni; SS2–SS5 allora preliminari |
| 2 dicembre | Acquisizione snapshot attribuito a f373121; funzioni e IGRF14 disponibili, documenti rev. 4 | Commit associato al nome ZIP, senza verifica Git. Le precedenti mancanze di file diventano storiche |
| 2 dicembre, audit A | Riscontrati velocità imposta, stop 1000 s, portabilità, SRP inattiva con doppio CM; riprodotte coppie e SS1 | Report System Verification Review. H_N variava di 8,90 N·m·s nel caso libero; nessuna correzione durante l'audit |
| 3 dicembre, interventi manuali | Utente rimuove Constant4, collega w al Demux, corregge percorsi e durata | Collega conferma che Constant4 era una fixture cinematica. Stato ricevuto salvato prima delle ulteriori modifiche |
| 3 dicembre, correzioni C | Sun & Eclipse autonomo con Y/Z corretti; replica SS1 su SS2–SS5; commento nodo corretto | Modelli operativi modificati secondo incarico, backup e hash nel Correction Report |
| 3 dicembre, riverifica R | Pianta accoppiata, bilanci, convergenza, cinque sensori, riproducibilità da due CWD | Prove ed esiti nel System Reverification Report. Rilevati RV-01 bordo floating point e RV-02 shadowing |
| 3–4 dicembre, integrazione S | Approvata integrazione dei cinque sensori nel globale e isolamento dell'init | Prove del 3 dicembre, trasferimento operativo e chiusura del 4. Non regressione nominale superata, report SunSensor Integration |
| 4 dicembre, consolidamento | Approvato riallineamento dei cinque documenti locali | Nessun nuovo modello o run. Stato operativo identificato tramite manifest S, rev. documentale comune 5.0 |
| 4 dicembre, Comparative Design Review | Mantenere invariata l'implementazione attuale dei Sun Sensors; proseguire con giroscopio e magnetometro | Nessun errore bloccante architetturale emerso dalla review. Le semplificazioni hardware sono accettate provvisoriamente, da riesaminare nella SSFR; non costituisce nuova verifica tecnica |

Le vecchie procedure di handoff proponevano di completare SRP e integrare sensori in un secondo tempo. Il gruppo ha poi approvato la scelta GG+magnetico e l'integrazione della suite S3; i task precedenti sono ricondotti alle decisioni seguenti. La storia completa delle formulazioni e dei numeri precedenti resta nel backup documentale e nei report immutati.

## 2. Decisioni approvate

| ID | Scelta e motivazione | Alternative escluse o rinviate / stato |
|---|---|---|
| D-01 | Pianta usa omega dinamica nella cinematica; mantiene DCM N→B e normalizzatore esistente | Velocità costante riconosciuta come fixture e rimossa dal percorso operativo. R verifica conservazione di H_N e S il run di non regressione |
| D-02 | ode4 e passo operativo 0,1 s; tf arrotondato in eccesso al multiplo di dt per coprire un periodo con dati disponibili | Nessun cambio automatico di solver o normalizzazione. Il passo per manovre più veloci richiede riverifica |
| D-03 | GG e magnetico come sole perturbazioni attive; motivazione quantitativa sotto ipotesi dichiarate | SRP resta commentata; doppia sottrazione CM e correzione del ramo di momento rinviate. Drag disponibile nello studio, non integrato |
| D-04 | Sole ed eclissi autonomi rispetto a SRP, blocchi standard, singola propagazione orbitale | Ramo SRP non usato come sorgente attiva delle misure. Nuova geometria corretta Y=cos(epsilon)sin(lambda), Z=sin(epsilon)sin(lambda). Effemeridi e penombra rinviate |
| D-05 | Tutte e cinque le unità riusano geometria rettangolare ed elettronica SS1, con DCM/seed specifici | Modelli conici preliminari sostituiti nel banco in C. Bias, latenza e quantizzazione separati rinviati; la caratterizzazione hardware resta pendente |
| D-06 | `Sun Sensors` autonomo al livello della pianta; unica trasformazione N→B; misure generate dalla verità | Testbench mantenuto separato. Nessuno stimolo artificiale trasferito. DCM vera esclusa dall'interfaccia futura dell'estimatore |
| D-07 | Parametri unici in `SAD53_Sensors_Init.m`, eseguito da funzione locale del caller che restituisce `Sensors.Sun` | Esecuzione diretta dell'init nel workspace missione evitata per le sue variabili intermedie; nessuna duplicazione dei parametri |
| D-08 | Interfaccia sensori operativa come `SS_valid`, `SS_alpha_x`, `SS_alpha_y`, tre vettori 5×1 ordinati SS1–SS5; validità booleana e angoli double in gradi a 10 Hz | Dopo la baseline Rev. 5.0, l'incarico M1/M2 ha accorpato le precedenti quindici porte scalari con blocchi standard. Il confronto prima/dopo e i tipi/dimensioni compilati sono registrati in `audit/SAD53_Interface_Layout_Report.md`. Il salvataggio operativo e le prove successive sono registrati nel piano di rilascio |
| D-09 | RV-01 e RV-02 accettati dall'utente come non bloccanti per l'integrazione | Nessuna modifica alle soglie FOV o ai duplicati. Entry point canonici con percorso esplicito |
| D-10 | Consolidamento dei cinque Markdown dopo approvazione dei report | Report e log di audit conservati, nessuna attribuzione di PASS a revisioni diverse senza tracciabilità e non regressione |
| D-11 | Confermare senza modifiche l'attuale architettura e modello Sun Sensor dopo la Comparative Design Review | Non sono emersi errori bloccanti nell'architettura. Semplificazioni di accuratezza, rumore e fenomeni hardware sono provvisorie, non una qualificazione definitiva. Riesame differito alla SSFR; evitare doppi conteggi quando si combinano contributi d'errore |
| D-12 | Tenere nel path operativo la sola variante canonica dello script torque e una sola copia dei coefficienti IGRF14 | Variante Windows in archivio. Causa locale di RV-02 rimossa dal path ordinario; nessuna riverifica Simulink né modifica remota. [Manifest](../audit/workspace_cleanup/manifest.tsv) |
| D-13 | Checkpoint temporaneo pre-gyro Rev. 5.2 su branch dedicato con il modello approvato dopo il riordino delle porte | Preservare il modello d’integrazione su main e concordare la riconciliazione con il gruppo. Lo studio M4 sostiene la scelta geometrica con i limiti indicati nel Technical Baseline |

## 3. Decisioni ancora aperte

- Formalizzare obiettivo di rollio e riferimento completo di guida, criterio di acquisizione e metriche P95 per la missione Sun-pointing.
- Qualificare hardware S3 a 694 km, convenzioni reali degli angoli e montaggio; includere occultamenti fisici o altri errori solo dopo scelta motivata.
- Confermare distribuzione delle masse equivalenti, dipolo residuo e direzione, condizioni atmosferiche/ottiche e sensibilità in detumble e slew.
- Definire livello di precisione per epoca, ora solare media, ECI/ECEF e modello di campo da usare anche nel magnetometro.
- Decidere la politica numerica per il bordo FOV e discutere con il gruppo la gestione dei duplicati sul repository condiviso.
- Tracciare il passaggio di esportazione della fixture storica magnetometro. La variante ASTRIX NS Standard Performance è approvata in M9 e dispone del banco indipendente. Restano da acquisire i dati effettivi del CMG.

## 4. Roadmap: Sensor Suite Fidelity Review (SSFR)

**Stato: PLANNED.** Collocazione: dopo l'integrazione dei tre tipi di sensori (Sun Sensor, giroscopio e magnetometro) e una prima implementazione dell'Attitude Determination; prima della validazione finale della determinazione d'assetto. La Comparative Design Review non ha rilevato errori bloccanti nell'architettura Sun Sensor SAD-53; la soluzione corrente resta invariata mentre prosegue lo sviluppo di giroscopio e magnetometro.

La milestone dovrà:

- riesaminare i datasheet e la variante hardware effettivamente selezionata;
- distinguere accuratezza complessiva, precisione, rumore casuale ed errori sistematici;
- valutare bias, misalignment, scale factor, quantizzazione, latenza e gli altri fenomeni pertinenti ai sensori reali;
- controllare che contributi già inclusi nei modelli o nei budget non siano conteggiati due volte;
- propagare gli errori sensoriali attraverso la determinazione d'assetto, con ipotesi e covarianze esplicite;
- confrontare gli errori d'assetto risultanti con i requisiti di puntamento della missione;
- introdurre soltanto affinamenti giustificati dalla fisica dell'hardware e rilevanti per le prestazioni.

Queste attività sono pianificate e **non risultano eseguite**. Le semplificazioni attuali, inclusi i Sun Sensors, restano accettate provvisoriamente; la review non equivale a validazione hardware né dell'ADCS completo.

## 5. Punto di ripartenza approvato

**Completamento M8 e preparazione delle verifiche di giroscopio e magnetometro.** Richiedere sorgenti, datasheet/versione, stati, input/output, frame e unità, frequenze, timestamp, seed, bias e conversioni ARW/RRW applicabili, criteri ed evidenze di test. Per il magnetometro distinguere campo vero in N, trasformazione in B, errori di misura e contaminazioni del veicolo.

Dopo il banco di verifica di questi sensori, preparare le misure solari valide in B, allineare i timestamp e costruire l'Attitude Determination (TRIAD pianificato e gestione dell'eclissi da definire). Cinque sensori solari osservano un'unica direzione fisica e non forniscono da soli l'assetto completo.

CMG e steering/saturazioni, detumble, slew e puntamento stabilizzato sono sviluppi successivi distinti. Lab 9 guida la determinazione, Lab 10/11 gli attuatori e il controllo. Il checkpoint pre-gyro è pubblicato sul branch release con PR #1 in bozza. M8.1 ha predisposto un branch locale Phase II.

## 6. Phase II — Responsabilità e milestone

**Meeting dell’8 dicembre 2026.** Francesco Iorio cura verifica e integrazione di giroscopio e magnetometro, misalignment dei Sun Sensors e consolidamento della Sensor Suite. Una collega cura l’Attitude Determination, un collega gli attuatori e una collega il controllo.

| Milestone | Attività e stato |
|---|---|
| M8 | Sensor Models Acquisition & Review. Tre contributi registrati come INCOMING. M8.1 ha completato migrazione e verifica nominale della baseline. Il riesame delle consegne resta aperto. |
| M9 | Gyroscope Verification & Integration. ASTRIX NS Standard Performance approvato. Banco isolato e integrazione globale verificati. |
| M10 | Magnetometer Verification & Integration. Banco M10.2 verificato e integrazione M10.3 con I01–I09 PASS. |
| M11 | Misalignment dei Leonardo S3. Banco M11.6 T01–T13 PASS, integrazione locale M11.8 G01–G10 PASS. |
| M12 | Sensor Suite Consolidation. Fissare frame, timestamp e uscite. |
| M13 | Integrated Sensor Suite Verification. Provare la suite integrata. |
| M14 | Attitude Determination Handoff. Consegnare interfacce ed evidenze alla responsabile AD. |

Il 9 dicembre è stata adottata l’opzione C con clone dedicato e backup verificato. Il ramo locale `phase-ii/sensor-suite` deriva dal commit pre-gyro `cd026633109ae743d3c4e7725c5c79a04ece38df`. M11 anticipa il solo studio del misalignment solare. La SSFR resta PLANNED nella collocazione del §4. [Rapporto M8.1](../audit/migration_m8_1/SAD53_M8_1_Migration_Report.md)

## M9 — Decisioni D01–D12 del 10 dicembre 2026

L’utente ha approvato ASTRIX NS Standard Performance, preservando ARIETIS-NS come riferimento storico. Le decisioni D01–D12 disciplinano il banco isolato. D02, D03, D05 e D07 includono ipotesi statistiche di progetto. Il [rapporto M9](../audit/SAD53_M9_Gyroscope_Verification.md) registra la tracciabilità delle decisioni, il confronto fra schede e le prove. L’integrazione è stata poi autorizzata e verificata nel successivo incarico M9.

## M9 — Conclusione dell’integrazione, 12 dicembre 2026

L’autorizzazione M9 è stata attuata con link alla libreria annotata pubblicata e integrazione in sola lettura della velocità vera in B. D01–D12 conservate. La misura e i flag restano disponibili per una futura Attitude Determination. [Evidenza e manifest M9](../audit/m9_integration/Report.md)

## M10.2 — Decisioni del banco magnetometro

D-M10.2-A introduce tre errori reciproci a 1° a 3σ e separa la geometria degli assi da rotazione rigida e scala. D-M10.2-B usa stream locali e conserva i seed BLWN. D-M10.2-C mantiene l’opzione PEGASUS-30K ±60.000 nT e la catena originale nel banco collegato, con porte SI e diagnostica simulata. D-M10.2-D usa una fixture J₂/IGRF14 generata dal driver. Bias residuo, 3σ e disponibilità sono ipotesi di progetto. La revisione ChatGPT ha preceduto l’autorizzazione M10.3. [Tracciabilità delle decisioni e prove](../audit/m10_2/Report.md)

## M10.3 — Integrazione e perimetro del checkpoint

L’utente ha approvato l’integrazione del banco PEGASUS-30K verificato. Il ramo legge la `BN_ts` già prodotta dal caller con un secondo lettore identico a quello della coppia magnetica, preservando la gerarchia di Environment. Mantiene D-M10.2-A–D, campionamento e impostazioni approvate. Il PREPARE di M10.3 comprendeva banco e integrazione. Restano aperti la provenienza materiale della fixture storica, il budget di contaminazione e la qualifica dei flag di telemetria. La SSFR resta dopo una prima Attitude Determination e prima della verifica prestazionale finale. [Evidenza e decisioni](../audit/m10_3/Report.md)


## M11.7–M11.8 — Integrazione autorizzata del montaggio solare

D-M11-01–08 sono applicate nel ramo di generazione delle misure solari. Nella configurazione M11.8 sottoposta a verifica, il montaggio di missione era attivo con sigma progettuale 0,2° a 3σ e cinque seed dedicati. Il selettore di processo SAD53_SUN_MISALIGNMENT permette di ripetere OFF con lo stesso caller. La DCM nominale resta il riferimento disponibile alla futura stima. [Rapporto di integrazione](../audit/m11_integration/Report.md)


## M11.9 — Preparazione del checkpoint verificato Sensor Suite

L’utente ha approvato la preparazione dopo la revisione indipendente favorevole di ChatGPT. Le precisazioni M11-GREV-01–04 sono documentali e si riferiscono alla configurazione funzionale M11.8. I contributi QUEST della collega appartengono al commit remoto esterno alla radice applicativa. All’epoca del PREPARE M11.9 il riallineamento del branch e il PUBLISH restavano soggetti ad autorizzazione separata. Il successivo PREPARE D-M11-09 è stato approvato prima della pubblicazione di M11. La SSFR rimane pianificata dopo una prima Attitude Determination. [Review M11.9](../audit/m11_checkpoint/Review.md)


## D-M11-09 — Uniformazione architetturale della Sensor Suite

L’utente ha approvato l’applicazione esplicita di A_SB e A_mis in due blocchi standard, a banco e nel modello globale, per leggibilità, tracciabilità fisica e coerenza didattica. D-M11-09 sostituisce la parte implementativa di D-M11-07 relativa all’impiego della DCM precalcolata nel generatore. A_SB_real resta diagnostica. Le decisioni fisiche e statistiche M11 e la DCM nominale per la futura stima restano quelle approvate. La SSFR rimane pianificata dopo una prima Attitude Determination. [Criteri e risultati](../audit/m11_architecture/Report.md)

## Pubblicazione M11 e ritorno al clone operativo

Il 16 dicembre 2026 D-M11-09 è stata pubblicata nel checkpoint funzionale `ee07d1aedc57ef763105a706e14b773556891629` su `phase-ii/sensor-suite`. L’avanzamento di HEAD con la Rev. documentale 6.3 registrerà la chiusura M11. L’utente ha approvato il riallineamento fast-forward alla singola radice canonica. QUEST resta nella storia pubblicata fuori dalla radice applicativa. [Commit pubblicato](https://github.com/alessaaandras/SAD_project/commit/ee07d1aedc57ef763105a706e14b773556891629)

## D-AD-I-02 — AD diretta, 19 dicembre 2026

Approvata la proposta di selezione a priorità fissa SS1–SS5, adattamento di misure e riferimenti, profilo H originale e sostituzione del MATLAB Function SVD con l’equivalente a blocchi standard. Il ramo è incorporato nel modello generale. Il candidato intermedio precedente resta recuperabile.

**D-AD-I-03, 19 dicembre 2026.** Approvato il raggruppamento dei blocchi esistenti in adattatore solare, adattatore magnetometrico, profilo H originale e SVD. Il confronto essenziale conferma l’equivalenza della struttura dopo il raggruppamento.

**Verifica AD congelata, 19 dicembre 2026.** Rilevati AD-FV-01–03, registrati in Verification. Nessuna modifica funzionale autorizzata o eseguita nell’incarico di verifica.

**D-AD-I-04, 19 dicembre 2026.** Autorizzata l’autonomia operativa di due file mediante incorporamento dei sensori e delle dipendenze del caller; non regressione nominale PASS. Originali conservati.

**PREPARE AD autonoma, 19 dicembre 2026.** Il candidato comprende le correzioni autorizzate AD-FV-01/03 e il consolidamento dei due file. AD-FV-02 resta aperto; architettura AD congelata, M12 e M12-S archiviati. Approvazione del pacchetto richiesta prima di PUBLISH.
