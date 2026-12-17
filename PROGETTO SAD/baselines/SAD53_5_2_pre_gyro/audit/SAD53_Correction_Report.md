# SAD-53 · Rapporto delle correzioni approvate

> Copia per il checkpoint. Le evidenze selezionate sono collegate. Gli artefatti citati come conservati nel workspace di audit sono consultabili presso il gruppo.

**3 dicembre 2026 · Verifiche preliminari**

## Stato ricevuto

Ho conservato la versione operativa del 3 dicembre in corrections/before (`corrections/before`, conservato nel workspace di audit), separata dallo snapshot della System Verification Review. Il controllo statico ha confermato il collegamento `Kinematics/w → Demux` e la rimozione di `Constant4`, gli `addpath` portabili nel caller, nello script dei momenti in radice e nei quattro script `validation/`. Il caller usa `dt=0.1 s`, arrotonda `tEnd` per eccesso al multiplo di `dt` e assegna `tf=tEnd`. Il modello salvato usa `ode4`, passo fisso 0,1 s e Stop Time `tf`.

## Modifiche implementate

| File | Intervento |
|---|---|
| `ProjectSimulink_V1.slx` | Nuovo `Enviroment/Sun & Eclipse`. Riutilizzati Clock, Gain, trigonometria, prodotti e Mux dal ramo SRP. Sid 53 alimentava Y con `sin(epsilon)*sin(lambda)`, mentre SID 54 alimentava Z con `cos(epsilon)*sin(lambda)`. Nel ramo autonomo Y riceve il coseno dell'obliquità e Z il seno. `Reshape` espone `sunN` come matrice 3×1. Dot Product, Cross Product, quadrato della norma, radice, confronti stretti e NAND calcolano `sunVisible` booleano usando il segnale di posizione esistente. Nuove porte ambientali 3 e 4, esposte anche a livello radice. SRP resta commentato. Al sommatore arrivano solo gravity gradient e momento magnetico. |
| `SUN_SENSORS/SAD53_SunSensor_Testbench.slx` | Replicati i contenuti di `SunSensor_1` ed `Electronics_1` in SS2–SS5. Ripristinate le connessioni dal versore body e dal flag luce, e fra porte ideali ed elettronica. Ogni unità conserva nell'ordine validità campionata, X e Y. Parametrizzate DCM e coppie di seed 103/104, 105/106, 107/108, 109/110. Le unità usano soglie rettangolari ±64°, semispazio anteriore, ZOH a 10 Hz, rumore gaussiano a media nulla e σ=0,01° per asse e maschera con flag campionato. I sottosistemi interni SS1 e i suoi log originali sono conservati. |
| `functions/circularStateECI.m` | Corretto soltanto il commento: con argomento di latitudine misurato dal nodo ascendente, `u0=0` indica il nodo ascendente e `u0=pi` il discendente. |

## Risultati preliminari

MATLAB R2026b Update 1 (`maca64`), Simulink 26.2, controllo licenza 1. Sessioni batch fuori sandbox con autorizzazione, path e cache della sola sessione, copie isolate. Casi ausiliari, parametri di stimolo e log di misura temporanei in memoria. I file operativi sono quelli salvati prima dell'aggiunta dei log di test.

| Prova | Risultato osservato e criterio |
|---|---|
| Caller da path di fabbrica e modello accoppiato | **PASS.** Il caller parte con i percorsi definiti nei sorgenti. Run accoppiato di **5918,9 s** (59190 campioni rispetto a T=5918,845153 s), con dati `rN_ts`, `vN_ts` e `BN_ts` fino a `tf`. Collegamento `w` verificato sul grafo. Picco `norm(w)=4.00399511e-4 rad/s`. Residuo massimo con `dA/dt ≈ −[w]× A` tramite differenze centrate **6,02e−13 s⁻¹**, sotto 1e−8 s⁻¹. |
| Sole ed eclissi lungo l'orbita | **PASS.** Scarto massimo della norma **1,11e−16**, componenti coincidenti col riferimento analitico entro 1e−12, zero flag discordanti da confronto MATLAB sullo stesso campionamento. Eclissi circa **2045,4 s**, ingresso e uscita stimati ai mezzi campioni a 1879,25 e 3924,65 s. L'audit precedente dà 2046,934 s su un campionamento di circa 4,93 s. Differenza 1,534 s, entro 9,865 s (due intervalli del benchmark per le due transizioni). |
| Sole ed eclissi isolati | **PASS.** A λ=0, `[1;0;0]`. A λ=90° (con velocità solare di prova), `[0;0.9174820004;0.3977772983]` e dimensione loggata 3×1 per campione. Flag per davanti, dietro, dietro fuori cilindro, 10 m dentro, 10 m fuori, tangenza, `p=0`: **[1 0 1 0 1 1 1]**. Versore unitario anche in ombra. |
| Regressione SS1 | **PASS.** 1021 campioni angolari con i seed 101/102. Scostamento massimo zero sui due log e sui tempi rispetto ai dati dell'audit precedente. |
| SS1–SS5, FOV e rumore | **PASS.** Tutte le unità hanno dato [1 1 1 0 1 0 0] per asse, diagonale (63°,63°), X interno/esterno e Y interno/esterno a ±0,001° dalla soglia, e Sole posteriore. Deviazione angolare ideale max 1,42e−14°. SS4 è valido nel caso nominale con Sole +x_N e DCM iniziale del caller, angoli ideali nulli entro 1e−9°. Deviazioni standard misurate 0,008170–0,010676° (125 campioni in luce per unità, criterio preliminare 0,007–0,013°). Sulla griglia a 0,1 s tutte le unità passano a invalido a 19,5 s dopo lo Step a 19,45 s e azzerano X/Y. Il log più rapido di SS4 verifica il mantenimento fra due tick. |
| Portabilità e percorsi | **PASS** nel workspace isolato. Con `which -all` si risolvono le sette funzioni autentiche. Compaiono entrambe le copie dei dati IGRF e di `torque_disturbance.m`. Il file in radice precede il duplicato, e lo script risolve IGRF con percorso assoluto a partire dalla propria cartella. I cinque valori rappresentativi dei momenti coincidono con l'audit (scarto 0 N·m). Coverage, FOV e Sampling trovano l'init da `validation/`. Noise trova il banco e avvia Simulink. |

## Limiti e seguito

- La risoluzione dei percorsi resta sensibile alla presenza di un duplicato dello script dei momenti se si cambia entry point o cartella corrente. La copia sotto `functions/` conserva il vecchio percorso Windows. Il fallback di download di `igrf14coeffs.txt` nello script in radice resta presente e non è entrato in funzione.
- I casi preliminari del banco coprono i comportamenti richiesti con stimoli controllati. Restano da verificare qualificazione hardware, montaggio, fronte FOV completo e statistiche multisensore su più sequenze.
- Restano pendenti la riverifica estesa delle invarianti e della convergenza dinamica, l'integrazione dei sensori con l'ambiente orbitale, la determinazione d'assetto e le prestazioni in anello chiuso. SRP resta fuori dal modello attivo. I risultati non costituiscono validazione dell'ADCS.

## Evidenze e integrità

Driver in corrections/tools (`corrections/tools`, conservato nel workspace di audit), log in [test.log](corrections/evidence/test.log), backup in corrections/before (`corrections/before`, conservato nel workspace di audit). I MAT di prova e i manifest sono in [corrections/evidence](corrections/evidence). Il primo tentativo del banco in copia ha mostrato che la sostituzione dei contenuti rimuove le connessioni esterne. Il driver le ripristina esplicitamente prima del salvataggio. Il tentativo precedente è conservato in test-first.log (`corrections/evidence/test-first.log`, conservato nel workspace di audit).

Il confronto dei manifest indica esattamente tre file operativi cambiati. I file `README.md`, `docs/`, gli script aggiornati manualmente e i duplicati coincidono con lo stato in ingresso. Gli elementi SLX dei sottosistemi `Governing Equations`, `Kinematics`, normalizzatore DCM, `Gravity_Gradient`, `Magnetic_torque` e SRP sono identici byte per byte fra le due versioni. Anche gli XML interni di SS1 e il grafo dei collegamenti alla radice del banco coincidono. Le copie di test pubblicate coincidono con i tre sorgenti finali.

| File | SHA-256 prima | SHA-256 dopo |
|---|---|---|
| `ProjectSimulink_V1.slx` | `c7aa3049cb9592c605d3912d6dc7f798b0fe85c32eb2ad57ad3983de25bfb717` | `ee96a17d06f9a797436409519db6d31051881e4b21c7803018fdeda1d096c379` |
| `SUN_SENSORS/SAD53_SunSensor_Testbench.slx` | `d6aee13e11c40909a54ab2dedf8f957a48e0ad772d4c3268aed2177dc8fb1b7c` | `e3cea55c0aa922888cf6f3cc7dd5ca1201f22deebda90515902dc5f46c53e559` |
| `functions/circularStateECI.m` | `de40247681ee7460b663e93ed3d7d3885ad3d55d21d6a194ae1da0b2544c440f` | `26f0f528b5d0f999b4b31acb2dadb7aaad89b36daf778516665d44385b15b94e` |

Manifest completi prima (`corrections/evidence/before.sha256`, conservato nel workspace di audit) e [dopo](corrections/evidence/after.sha256).
