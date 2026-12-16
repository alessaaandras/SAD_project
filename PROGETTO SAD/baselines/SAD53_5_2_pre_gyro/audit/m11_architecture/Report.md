# SAD-53 — Uniformazione architetturale M11 · D-M11-09

**Rev. documentale 1.0 · 16 dicembre 2026. Candidato funzionale M11 con architettura D-M11-09.** La base locale è M11.8 e il riferimento isolato è M11.6. Questo incarico copre implementazione, prove mirate e preparazione per la revisione della Sensor Suite.

## Cambiamento

In ciascun SunSensor_i, sia nel banco sia nel modello operativo, il Constant esistente alimenta Product1 con A_SB nominale. Il nuovo Constant A_mis alimenta il primo ingresso del Product matriciale Misalignment. L’altro ingresso riceve s_S_nom. L’uscita s_S_real va al Demux e alla catena ottica esistente. I due segnali sono indicati nello schema. Per ogni unità il generatore calcola s_S_real = A_mis × (A_SB × s_B) nell’ordine della convenzione passiva. A_SB_real resta disponibile come matrice composta di riferimento diagnostico. La futura Attitude Determination mantiene A_SB nominale come riferimento, salvo calibrazione autorizzata.

D-M11-09 rende leggibile nello schema la separazione fra montaggio nominale e rotazione d’errore, con la stessa impostazione a blocchi standard del giroscopio. Sostituisce l’uso della DCM precalcolata nel generatore previsto da D-M11-07. Caller, init condiviso e funzione Rodrigues conservano gli SHA-256 M11.8. La missione parte in ON. Per le prove si imposta SAD53_SUN_MISALIGNMENT=off nel processo MATLAB. La variabile persiste dopo clearvars. Per ripristinare ON usare setenv con valore vuoto o on e rieseguire il caller. L’init condiviso parte in OFF. I seed di montaggio sono 301–305. Per la singola estrazione nominale la componente assoluta massima è 0,13147° e il massimo modulo di rotazione è 0,14785°.

Il confronto esatto dei membri SLX identifica cinque XML di rami geometrici per modello e l’aggiornamento del contatore SID del root che consente l’aggiunta dei blocchi. Ogni ramo contiene due nuovi blocchi standard, tre collegamenti al posto del vecchio collegamento diretto e un aggiornamento geometrico di spaziatura, etichette e annotazione. Gli altri XML e le altre risorse coincidono byte per byte. Le undici porte globali conservano i contratti. In particolare, le porte 4–5 esprimono gradi per contratto e per conversione ottica, con unità ereditata in Simulink. [Criteri pre-run](Acceptance.md)

## Verifica e tracciabilità

Il PREPARE M11.9 è conservato nella sua directory precedente. I 42 file dell’inventario M11.9 sono stati copiati e verificati in pre/ prima della modifica. Gli SHA-256 delle evidenze M11.6 e M11.8 sono stati ricontrollati. Il MODELLO di riferimento pubblicato M10.3 è il commit locale 266eafc8f3d301a1787470710b7e0c98ed9ffdd6. La ref remota effettiva 17cf9fc5ebad1f6f3c79f5c9fb7abbf025944582 risulta avanti di un commit. I cinque file del delta sono fuori dalla radice applicativa e appartengono al contributo della collega. [Confronto GitHub](https://github.com/alessaaandras/SAD_project/compare/266eafc8f3d301a1787470710b7e0c98ed9ffdd6...17cf9fc5ebad1f6f3c79f5c9fb7abbf025944582)

La suite usa il banco M11.6 e quello esplicito, con lo stimolo Run 03 e ±0,8° su ciascuno dei tre assi nominali per isolare i segni. L’orbita riprende A M10.3 e B/C M11.8 archiviati e acquisisce OFF, ON e replica ON sul nuovo modello. Si riusano i comparatori a cui M11.8 si era attestata bit per bit. Il replay usa Sole vero in B e flag luce registrati nella missione. I driver storici sono riusati tramite adattatori generati dai file hashati. Gli adattatori aggiungono soltanto i punti di logging dei due versori. La matrice H registra le nuove prove. [Risultati H01–H06](Results.md)

T07 e le analisi Monte Carlo e geometriche T12/T13 restano evidenze M11.6. Parametri, geometria e funzioni di quelle prove sono conservati. H06 confronta i risultati ingegneristici sulla singola orbita acquisita e sul montaggio nominale ai seed di missione. L’ADCS completo resta fuori dal perimetro di verifica.

## Rilievi e limiti

| ID | Priorità e stato | File o blocco e fonte | Conseguenza | Proposta e verifica |
|---|---|---|---|---|
| RV-01 | Minore · OPEN | Confrontatori FOV, prova storica R/SS-01 | L’arrotondamento può cambiare la decisione al bordo esatto | Conservare la politica attuale. H02/H03 verificano i bordi dello stimolo, H04 l’orbita. Riesame separato del criterio numerico. |
| RV-02 | Maggiore · Storico aperto | Script torque condiviso, registro di verifica | La risoluzione per nome può dipendere dal path | Avviare da percorsi canonici. La copia storica del banco è caricata per percorso assoluto con l’omonimo operativo tolto dal path durante la prova di riferimento. |
| M11-LIM-01 | Media · OPEN | Ipotesi di montaggio e rumore, decisioni M11 | L’accuratezza del modello dipende dalla caratterizzazione hardware | Riesaminare nella SSFR, dopo una prima Attitude Determination. |
| M11-LIM-02 | Media · OPEN | Copertura di H06 e campionamento sferico T13 | Le conclusioni di copertura si riferiscono agli scenari provati | Usare geometria meccanica e scenari aggiuntivi nei milestone dedicati. |

## Riproduzione

Dalla radice del clone verificare la copia precedente con pre/checkpoint.sha256, relativo a pre/. La radice applicativa congelata contiene i due SLX M11.6/M11.8 originali e il manifest allora in uso. Il programma model_delta.py confronta ogni membro dei due SLX finali col delta riproducibile, passando come argomenti la radice applicativa corrente e la radice applicativa congelata. L’opzione --build è destinata a una copia di lavoro diagnostica che parte dai due modelli originali. make_adapters.py prende la radice applicativa e una nuova directory di output e verifica gli SHA-256 dei driver storici prima di produrre gli adattatori.

Avviare MATLAB R2026b Update 1 con Simulink 26.2 da una directory neutra. Impostare MATLAB_PREFDIR distinta per ogni sessione. Aggiungere i driver di audit m11_architecture, m11_integration, m11 e migration_m8_1/tools, la directory degli adattatori generati e, per il banco, SUN_SENSORS della radice applicativa corrente. Eseguire i comandi su directory di output nuove.

- SAD53_M11_ArchBench(app,appCongelata,run,matM11_6) usa il MAT Run 03. Produce bench.mat e stampa SunSensor_1.png direttamente dal modello.
- SAD53_M11_ArchAcquire(app,dest,modo) usa un workspace base vuoto e un processo per ciascuna modalità B, C e Cr. Prima di lanciare passare i tre argomenti come letterali dopo clearvars. Usare le sottocartelle B, C e Cr di run.
- SAD53_M11_ArchReplay(app,fullfile(run,'C','C.mat'),fullfile(run,'replay.mat')) riproduce il banco sull’intera missione.
- SAD53_M11_ArchVerify(run,precedente,dest) usa run/pre/delta.log prodotto da model_delta.py e precedente pari alla directory .runtime/m11_integration. Produce la matrice H e i risultati numerici. SAD53_M11_ArchReviewData(run,file) salva il sottoinsieme per il riesame.

Il manifest operativo candidato è relativo alla radice applicativa. I manifest storici dei run restano riferiti ai modelli allora verificati e si verificano nella copia congelata. File funzionali modificati in questo incarico sono i due SLX. Rapporti e driver dedicati sono in audit/m11_architecture. Evidenze locali complete, inventario e pacchetto di revisione sono in .runtime/m11_architecture.
