# SAD-53 — Integrazione e non regressione gyro M9

**12 dicembre 2026 · Rev. rapporto 1.0.** Base pubblicata `39e71e5f0316a64c6488ccd9638afc1f27b39ed7`, branch `phase-ii/sensor-suite`. Rev. funzionale 5.3 M9 proposta per il modello integrato. La Rev. 5.2 pre-gyro resta il riferimento storico.

## Guida per la revisione

- **MATLAB.** In fondo a `SAD53_MAIN_SCRIPT.m`, dopo l’inizializzazione solare, viene aggiunta al path la sola cartella `GYROSCOPE/` tramite `fullfile`. `SAD53_Gyro_Init` popola solo `Sensors.Gyro` nel chiamante. Il ramo solare mantiene seed 101–110. Le estrazioni iniziali gyro usano 111–113, ARW 123–125 e RRW 456–458. I 19 seed sono distinti e lo stato RNG globale è invariato. La scelta dei seed di integrazione determina la realizzazione, con D01–D12 e i default del banco invariati.
- **Simulink.** Al livello radice, seguire `Governing Equations/1` fino a `omega_B column` e al blocco `Gyroscope`, collegato a `SAD53_Gyro/Gyroscope`. Il Reshape rende esplicita la forma 3×1 senza ruotare né convertire il segnale. La velocità vera di B rispetto a N è espressa in B. La misura resta nel frame S. Le porte 6, 7 e 8 sono rispettivamente `omega_S_meas`, `Gyro_inRange` e `Gyro_available`. I flag diagnostici sono scalari e vanno interpretati secondo il contratto del banco. In particolare, `Gyro_inRange` deriva dalla verità simulata. L’Attitude Determination potrà consumare queste uscite in un incarico successivo.
- **Ispezione del modello.** I blocchi e i collegamenti radice preesistenti sono preservati. La verifica del contenitore SLX trova variazioni solo nel sistema radice, nell’interfaccia grafica e nei metadati del modello. I membri dei sottosistemi e le configurazioni del solver sono identici byte per byte. Anche la libreria gyro annotata è quella pubblicata nel checkpoint del banco.
- **Avvio ordinario.** Da radice applicativa eseguire `SAD53_MAIN_SCRIPT.m` e avviare `ProjectSimulink_V1.slx`. I materiali incoming e il banco isolato restano separati dalla configurazione della missione.

## Metodo ed evidenze

I [criteri fissati prima dell’implementazione](Acceptance.md) coprono porte compiliate, risoluzione dei path, riproducibilità stocastica e confronti numerici. Ambiente MATLAB R2026b Update 1, build 26.2.0.3433840, Simulink 26.2, macOS maca64. Solver `ode4`, passo fisso 0,1 s, 59.190 tick in [0, 5918,9] s, stesse IC M8.1. GG e magnetico attivi, SRP commentata.

Il [driver](SAD53_M9_Integration_Verify.m) ripete l’estrazione delle 26 serie M8.1, confrontandole con `current.mat` storico verificato con SHA-256 `18d0389a27a30b87825976a5cd0342e8821e019515844b7453f0098624c96341`. Allestisce i logger in memoria e chiude i modelli senza salvare i logger. Il banco riproduce l’ingresso vero della missione con la stessa struttura `Sensors` e gli stessi seed. Il riferimento analitico MATLAB verifica i prodotti matriciali, l’accumulo Forward Euler con IC e la somma in SI usando le innovazioni registrate. Il replay del banco verifica separatamente l’identità delle innovazioni. Le due griglie devono identificare gli stessi tick, con tolleranza di rappresentazione floating point `64*eps(tf)`.

Per replicare, avviare una sessione MATLAB neutra con preferenze isolate e nessun `MATLABPATH`. Definire `SAD53_M9_APP` come radice applicativa, `SAD53_M9_RUNTIME` come directory diagnostica esistente e `SAD53_M9_REFERENCE` come percorso al comparatore storico. Aggiungere `audit/m9_integration` al path prima di chiamare `SAD53_M9_Integration_Verify`. Il driver ripristina il path, separa cache e codegen, e aggiunge i soli percorsi necessari.

Il primo tentativo ha verificato la non regressione 26/26, poi si è interrotto nella lettura dei flag scalari. Il lettore M8.1 era adatto alle serie storiche vettoriali. Il nuovo driver converte separatamente i log gyro in righe per tick, trattando correttamente anche gli scalari. Il modello non è stato modificato tra i due tentativi.

## Risultati finali

| Verifica | Esito |
|---|---|
| Risoluzione, update e compilazione | **PASS.** 19 nomi univoci nel clone. Ingresso gyro double 3×1 rad/s. Porta 6 double 3×1 rad/s, porte 7–8 boolean scalari, tutte le tre uscite a 0,1 s con offset 0. |
| Non regressione nominale M8.1 | **PASS.** 26/26 serie esattamente identiche per tipo, forma, tempi e valori. Scarto massimo 0. Sole, ambiente, cinematica, dinamica e misure dei cinque Sun Sensors coincidono nel caso provato. Conteggi di validità Sun `[0 16191 0 38736 0]`. |
| Gyro integrato e banco | **PASS.** Ingressi, innovazioni e flag identici sui 59.190 tick. Scarto massimo della misura 0 rad/s. Disponibilità e range veri per 59.190/59.190 tick nominali. |
| Riferimento MATLAB | **PASS.** Scarto massimo 5,4210108624275222×10⁻²⁰ rad/s a fronte della soglia 10⁻¹² rad/s. Tutti i campioni finiti. |
| Banco isolato | **PASS.** Ripetizione T01–T14 con il banco pubblicato, incluse due frequenze di campionamento, latenza, range, quantizzazione e RNG. |
| Integrità | **PASS.** 17/17 file pre-gyro verificati prima dell’intervento. Dei 17 percorsi storici sono cambiati i soli due entry point autorizzati. Restanti 15, 9 incoming, archivio degli hash storici e libreria gyro annotata integri. Il [nuovo manifest operativo](SAD53_M9_sources.sha256) copre 19 file. |

Le evidenze locali si trovano sotto `.runtime/m9-gyro-integration/`. `run-final/` contiene il log finale, `nonregression.mat` e `gyro-comparison.mat`. `bench/` contiene la ripetizione T01–T14. Il manifest locale `evidence.sha256` registra le impronte delle evidenze. Il comparatore originale e le prove storiche M8.1 restano nel loro archivio.
