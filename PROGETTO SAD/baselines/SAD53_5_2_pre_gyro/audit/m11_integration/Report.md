# SAD-53 — M11.7 e M11.8 · Misalignment solare nel modello globale

**Rev. documentale 1.0 · 16 dicembre 2026.** Riferimento funzionale Rev. 5.4 M10.3. Configurazione funzionale locale M11.8. La review e il consolidamento M11.9 sono registrati nel documento dedicato.

## Configurazione e provenienza

Repository alessaaandras/SAD_project, branch phase-ii/sensor-suite. HEAD e tracking locali a 266eafc8f3d301a1787470710b7e0c98ed9ffdd6. Il connettore GitHub ha letto il branch remoto a 17cf9fc5ebad1f6f3c79f5c9fb7abbf025944582. Il confronto individua quattro aggiunte di Attitude Determination e una modifica al modello condiviso, tutti fuori dalla radice applicativa. [Confronto GitHub](https://github.com/alessaaandras/SAD_project/compare/266eafc8f3d301a1787470710b7e0c98ed9ffdd6...17cf9fc5ebad1f6f3c79f5c9fb7abbf025944582)

La copia diagnostica M10.3 in .runtime/m11_integration/pre/M10_3 contiene i 21 file del manifest verificato, inclusi i due entry point originali. I due file Sun già modificati nella M11.6 sono stati ricostruiti per A dalle copie originali verificate del banco. I sei MAT storici costituiscono i riferimenti M8.1, M9, M10.3 e M11.6. I loro hash e percorsi sono in pre/comparators.sha256. I controlli comprendono manifest M11.6, documenti ed evidenze del Run 03, nove file incoming e perimetro del diff Git. [M11.6 isolata](../m11/Report.md), [M10.3](../m10_3/Report.md).

## Integrazione e contratto

Il caller esplicita il montaggio ON, con sigma 0,2° diviso tre per componente e conversione in radianti, stream mt19937ar a seed 301–305 e override vuoto. La funzione locale initSunSensors mantiene opzioni e variabili temporanee nel proprio workspace. La variabile d'ambiente SAD53_SUN_MISALIGNMENT sceglie la configurazione di missione. Valore assente, vuoto oppure on seleziona ON. Il valore off seleziona OFF. Ogni altro valore genera un errore. La variabile persiste nel processo MATLAB, anche dopo clear o clearvars. Per tornare alla modalità operativa ON nella stessa sessione, impostare `setenv('SAD53_SUN_MISALIGNMENT','')` oppure `setenv('SAD53_SUN_MISALIGNMENT','on')` e rieseguire il caller prima della simulazione. Per un nuovo processo che erediti un valore dal terminale, rimuoverlo con `unset SAD53_SUN_MISALIGNMENT` oppure impostarlo a on prima dell’avvio. L’init condiviso mantiene il proprio default OFF. La suite avvia A, B, C e C′ in processi con workspace separati e usa la modalità di missione predefinita per C e C′.

La DCM normalizzata comune A_BN trasforma il versore inerziale del Sole in B. Per ogni unità i il modello usa A_SB_real,i = A_mis,i A_SB,i, con A_mis,i passiva calcolata in init mediante Rodrigues esatta. Il segno è quello di expm(−skew(εᵢ)), con εᵢ espresso negli assi nominali. Le tre componenti indipendenti hanno media nulla e l'errore è costante lungo la missione. I 0,2° sono un'ipotesi residua d'installazione di progetto. Il ramo fisico usa la DCM reale, mentre l'orientamento nominale è quello disponibile per ricostruire il versore dalla misura senza calibrazione dedicata.

La validità ottica richiede illuminazione, componente z positiva e proiezioni atan2 in gradi entro ±64° su entrambi gli assi. Flag e angoli passano per campionamento a 10 Hz. I dieci generatori elettronici a 0,01° per canale, seed 101–110, alimentano i due angoli di ciascuna unità. Il gating azzera le misure invalide. Le porte 3–5 del modello sono SS_valid (booleano), SS_alpha_x e SS_alpha_y (double, gradi), tutte 5×1 nell'ordine SS1–SS5. Per le porte 4 e 5 l’unità è ereditata in Simulink e risulta vuota nella compilazione. I gradi sono definiti dal contratto e dalla conversione nella catena ottica. Le undici porte, le proprietà compilate e i rispettivi timestamp sono tabulati negli output G02.

Il confronto scompattato dello SLX riconosce le cinque sole sostituzioni di Value nei Constant A_S1B–A_S5B, sotto Sun Sensors/SunSensor_i. Ogni altro membro interno coincide in contenuto. Solver ode4 a 0,1 s, IC M10.3, coppie GG e magnetica attive e SRP commentata. Tutti i log e gli stimoli aggiunti dalle verifiche sono diagnostici e in memoria.

## Metodo di verifica

Le quattro missioni durano 5.918,9 s e producono 59.190 tick. A aggiunge i log solari raw e ottici e ricompila i contratti dai due entry point M10.3 originali. B attiva il nuovo cablaggio con DCM reale impostata esattamente al nominale. C e C′ esercitano l'avvio operativo predefinito. Il confronto storico riusa le forme e la politica temporale M8.1, M9 e M10.3. Il riferimento solare indipendente usa la DCM N→B registrata e l'esponenziale matriciale passivo, genera proiezioni ideali e flag per ogni tick e ricostruisce le misure con le innovazioni raw registrate e il gating finale.

Il replay del banco usa il Sole vero in B con A_BN identità e il flag luce registrato in C. I campioni di ingresso sono mantenuti e ogni valore successivo viene reso disponibile un quarto di tick prima dell'acquisizione, per riprodurre la scelta esplicita del valore al tick durante il replay. Il logging confronta, per ciascuna unità, versore fisico, flag e angoli ottici, uscita dell'elettronica e due raw. Le simulazioni A, B, C, C′ e il replay hanno preferenze, cache e codegen diagnostici. [Criteri di accettazione](Acceptance.md)

La prestazione viene calcolata con atan2d della norma del prodotto vettoriale e del prodotto scalare fra versore ricostruito e vero in B. La ricostruzione usa i due angoli validi e A_SB nominale. Vengono prodotti i risultati sul campione valido di ogni caso e sul sottoinsieme comune OFF/ON. Le metriche descrivono l'orbita e il singolo montaggio a seed 301–305. Il P95 Monte Carlo di 0,1632° in M11.6 riguarda l'insieme dei montaggi casuali su direzioni fissate. [Risultati G01–G10](Results.md)

## Rilievi e limiti

| ID | Priorità e stato | File o blocco e fonte | Conseguenza | Proposta e prova |
|---|---|---|---|---|
| RV-01 | Minore · OPEN | Confrontatori FOV e prova storica R/SS-01 ripetuta in M11.6 | Su raggi a bordo matematico il confronto floating point può rifiutare una misura | Valutare la politica numerica in un incarico dedicato con i raggi esatti e i due lati del bordo. G05 verifica l'orbita con tracciamento dei casi limite. |
| RV-02 | Maggiore · Storico aperto sul repository condiviso | Risoluzione dello script torque, registro di verifica | Il duplicato storico può rendere ambiguo l'avvio per nome fuori dal path operativo | Usare i percorsi canonici e verificare lo shadowing in sede di consolidamento. G01 verifica il path corrente. |
| M11-LIM-01 | Media · OPEN | SAD53_Sun_Misalignment.m, D-M11-03/04 e SSFR | Accuratezza, calibrazione e tolleranze meccaniche sono ipotesi di modello | Riesaminare il budget di errore con dati hardware e ripetere T07/T12 e G09. |
| M11-LIM-02 | Media · OPEN | Copertura G08, M4 e T13 | La copertura osservata dipende da orbita, orientamento, montaggio e geometria considerati | Verificare scenari e meccanica aggiuntivi nella caratterizzazione dedicata. |
| M11-LIM-03 | Media · NOT RUN | Interfacce verso AD, controllo e attuatori, perimetro M11 | Mancano le prove di stima, controllo e prestazione ADCS | Validare nei milestone dedicati, includendo il requisito di puntamento P95 ≤ 0,5°. |

## Riproduzione e perimetro

I due file funzionali integrati sono [caller](../../SAD53_MAIN_SCRIPT.m) e [modello globale](../../ProjectSimulink_V1.slx). I driver M11.8 sono GlobalAcquire, GlobalSolar, GlobalReplay, GlobalVerify, GlobalReviewData e verify_structure.py sotto audit/m11_integration. Le funzioni storiche rv_log e rv_rows vengono risolte dalla cartella audit/migration_m8_1/tools. Le evidenze sono in .runtime/m11_integration. La configurazione provata è identificata dal [manifest M11.8](SAD53_M11_Integration_sources.sha256), relativo alla radice applicativa.

Verificare il manifest del candidato dalla radice applicativa e il manifest pre/M10_3.sha256 dalla radice della copia originale. Per ricreare la copia A usare git show sullo SHA M10.3 per i file del manifest storico, senza cambiare checkout. Per i comparatori usare pre/comparators.sha256 e, in caso di migrazione, attualizzare soltanto i percorsi. Il controllo strutturale G10 del run è registrato in verify02/structure-final.log. Il driver verify_structure.py appartiene alla configurazione storica M11.8.

Da un terminale, impostare il percorso del clone e avviare processi distinti con preferenze isolate. L'esempio riutilizza in sola lettura la copia e i comparatori di `pre/` e scrive in una nuova directory. Sostituire il percorso dell'eseguibile se MATLAB è installato altrove.

```sh
clone='/percorso/assoluto/SAD53_Phase_II'
app="$clone/PROGETTO SAD/baselines/SAD53_5_2_pre_gyro"
orig="$clone/.runtime/m11_integration"
fresh="$orig/replay-locale"
matlab='/Applications/MATLAB_R2026b.app/bin/matlab'
audit="$app/audit/m11_integration"
tools="$app/audit/migration_m8_1/tools"
mkdir "$fresh"
ln -s "$orig/pre" "$fresh/pre"
mkdir "$fresh/neutral"
cd "$fresh/neutral" || exit
for mode in A B C Cr; do
    caseApp="$app"
    if [ "$mode" = A ]; then caseApp="$orig/pre/M10_3"; fi
    mkdir "$fresh/$mode" "$fresh/prefs-$mode"
    MATLAB_PREFDIR="$fresh/prefs-$mode" "$matlab" -batch \
        "restoredefaultpath; addpath('$audit','$tools'); clearvars; SAD53_M11_GlobalAcquire('$caseApp','$fresh/$mode','$mode');" \
        > "$fresh/$mode/matlab.log" 2>&1 || exit
done
mkdir "$fresh/prefs-banco" "$fresh/prefs-verifica" "$fresh/verifica"
MATLAB_PREFDIR="$fresh/prefs-banco" "$matlab" -batch \
    "restoredefaultpath; addpath('$audit','$tools'); SAD53_M11_GlobalReplay('$app','$fresh/C/C.mat','$fresh/replay.mat');" \
    > "$fresh/replay.log" 2>&1 || exit
MATLAB_PREFDIR="$fresh/prefs-verifica" "$matlab" -batch \
    "restoredefaultpath; addpath('$audit'); SAD53_M11_GlobalVerify('$fresh','$fresh/verifica'); SAD53_M11_GlobalReviewData('$fresh','$fresh/verifica');" \
    > "$fresh/verifica/matlab.log" 2>&1
```

Gli output comprendono matrice, log, contratti, comparazioni numeriche, grafico d'orbita, statistiche angolari e tabella delle transizioni. GlobalReviewData produce le impronte delle serie storiche e delle nuove acquisizioni, calcolate sui byte dei valori in ordine MATLAB a colonne, con classe e forma registrate a parte. Il MAT di revisione solare include gli ingressi alla catena, le misure e i raw condivisi.

I cinque documenti di progetto registrano l'avanzamento locale M11.8 e rimandano alle evidenze dedicate. Il manifest operativo ufficiale identifica il checkpoint M10.3. La pubblicazione e il PREPARE CHECKPOINT seguono la revisione tecnica.
