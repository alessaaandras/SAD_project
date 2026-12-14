# SAD-53 — M1/M2 Interface Consolidation and Simulink Layout

> Copia per il checkpoint. Le evidenze selezionate sono collegate. Gli artefatti citati come conservati nel workspace di audit sono consultabili presso il gruppo.

**4 dicembre 2026 · MATLAB R2026b Update 1 (`maca64`) · Simulink 26.2.** Intervento limitato a `ProjectSimulink_V1.slx`. La baseline in ingresso è la Rev. 5.0 approvata. Il modello operativo è stato sostituito soltanto dopo esito positivo delle prove sulla copia in `audit/interface_layout/work/`.

## Sorgenti e identità

| Sorgente | SHA-256 prima | SHA-256 dopo |
|---|---|---|
| `ProjectSimulink_V1.slx` | `c7789ea76d56a9ed25b83a0e05f84fa7e358663d04f759497717990755a94c98` | `82183c538ad0ec2111cb035c7eb62a72b573c66e21ba75cae34133a9eeb1570f` |
| `SAD53_MAIN_SCRIPT.m` | `6bc07bc0d36a348f1d6ca8c990c6d4359a5725496cb61fc99047bfdc270f53fb` | invariato |
| `SUN_SENSORS/SAD53_SunSensor_Testbench.slx` | `e3cea55c0aa922888cf6f3cc7dd5ca1201f22deebda90515902dc5f46c53e559` | invariato |
| `SUN_SENSORS/SAD53_Sensors_Init.m` | `271f3e73d8a610b2328192b4d776fe9d7570a7c85a8785b90dedb819dca19e98` | invariato |

Prima dell'intervento, il controllo dei 25 file sorgente/dati del manifest `audit/documentation_consolidation/sources-after.sha256` ha dato **25/25 corrispondenze** (`source-integrity-before.log`). La copia di backup è in `audit/interface_layout/before/`; il modello operativo finale è byte per byte identico alla copia verificata. I driver diagnostici e i risultati sono separati in `tools/` ed `evidence/`. I documenti principali e gli altri sorgenti non sono stati modificati.

Dopo la pubblicazione, gli altri **24/24** sorgenti/dati e i **5/5** documenti principali corrispondono ancora ai manifest precedenti. Dei 309 file dell'audit preesistente, **308/308** file sostanziali corrispondono; il solo `.DS_Store` di `audit/` ha hash diverso (metadato Finder, non evidenza tecnica). Log di integrità nella nuova directory `evidence/`.

## Interfaccia implementata

Le uscite radice 1–2 restano `sunN` e `sunVisible`. Le precedenti uscite scalari 3–17 sono sostituite da:

| Porta radice / `Sun Sensors` | Forma compilata | Tipo compilato | Sample time | Contenuto |
|---|---|---|---|---|
| 3 / 1 · `SS_valid` | 5×1 (`[2 5 1]` in API) | `boolean` / MATLAB `logical` | `[0.1 0]` s | Validità campionata, adimensionale |
| 4 / 2 · `SS_alpha_x` | 5×1 | `double` | `[0.1 0]` s | Angolo X misurato [deg] |
| 5 / 3 · `SS_alpha_y` | 5×1 | `double` | `[0.1 0]` s | Angolo Y misurato [deg] |

L'indice 1–5 è rispettivamente SS1–SS5. Per ciascuna delle tre grandezze, cinque uscite scalar della relativa `Electronics_i` alimentano `Vector Concatenate` e un `Reshape` esplicito a `[5 1]`. Le tre famiglie sono separate per tipo. Sono rimasti gli ingressi `sunN` 3×1, `sunVisible` booleano e `A_BN` 3×3; `N to B` calcola ancora una sola volta `s_B=A_BN*sunN`. I dieci sottosistemi ideali/elettronici e i loro percorsi sono conservati. Il modello non introduce ricostruzione, selezione o fusione.

## Disposizione grafica

La radice mostra i quattro sottosistemi attivi `Enviroment`, `Governing Equations`, `Kinematics` e `Sun Sensors` con i flussi fisici direttamente visibili. Le due uscite ambientali e le tre uscite vettoriali sono allineate a destra; sono stati eliminati i vecchi segmenti grafici delle quindici porte. Nel sottosistema sensori le cinque coppie `SunSensor_i`/`Electronics_i` sono allargate e allineate in righe, con tre collettori separati. In `Enviroment`, Sole/eclissi, Gravity Gradient e Magnetic Torque sono impilati come rami attivi, mentre SRP commentata è separata lateralmente e annotata. Le anteprime interne dei blocchi principali e del normalizzatore sono disattivate per rendere leggibili i nomi delle porte, senza toccare il contenuto.

Colori di sfondo: Environment e perturbazioni attive `#DCE8F5`; Governing Equations e Kinematics `#F5E5C8`; Sun Sensors, i cinque blocchi ideali e i cinque elettronici `#D7EBDD`. `SRP` resta commentato e non è stato colorato come ramo attivo. Un'annotazione specifica frame, dimensioni, tipo, unità, ordine e 10 Hz. Non sono stati aggiunti bus, Goto/From, gerarchie o placeholder.

Viste esportate dal modello con MATLAB:

| Vista | Prima | Dopo |
|---|---|---|
| Radice | PNG (`interface_layout/evidence/before-root.png`, conservato nel workspace di audit) | PNG (`interface_layout/evidence/after-root.png`, conservato nel workspace di audit) |
| `Sun Sensors` | PNG (`interface_layout/evidence/before-sun-sensors.png`, conservato nel workspace di audit) | PNG (`interface_layout/evidence/after-sun-sensors.png`, conservato nel workspace di audit) |
| `Enviroment` | PNG (`interface_layout/evidence/before-enviroment.png`, conservato nel workspace di audit) | PNG (`interface_layout/evidence/after-enviroment.png`, conservato nel workspace di audit) |
| `Governing Equations` | PNG (`interface_layout/evidence/before-governing-equations.png`, conservato nel workspace di audit) | PNG (`interface_layout/evidence/after-governing-equations.png`, conservato nel workspace di audit) |
| `Kinematics` | PNG (`interface_layout/evidence/before-kinematics.png`, conservato nel workspace di audit) | PNG (`interface_layout/evidence/after-kinematics.png`, conservato nel workspace di audit) |

La grafica all'interno di `Gravity_Gradient`, `Magnetic_torque`, `Sun & Eclipse`, `Governing Equations` e `Kinematics` conserva i percorsi diagnostici e il dettaglio originario. Solo i contenitori attivi di `Enviroment` sono stati spostati, oltre all'interfaccia e al layout di `Sun Sensors`.

## Verifica di non regressione

Run prima/dopo su copie separate, senza controllo: IC nominali `w0=[0;0;0]` rad/s e `A0=[0 0 -1;0 1 0;1 0 0]`, Gravity Gradient e Magnetic Torque attivi, SRP disattivata, `ode4` a passo fisso 0,1 s, `tf=5918,9` s, stessi parametri, seed e serie ambientali. La tabella orbitale copre l'intero intervallo. La baseline ha SHA-256 `c778…`, la candidata finale `82183…`. Accettazione: classe/dimensione/tempi identici e differenza **esattamente zero** a ogni tick per tutti i segnali; nessuna conversione di tipo.

**PASS.** I 59.190 tick coincidono. Scarto massimo assoluto **0** per tempi, DCM grezza, DCM normalizzata, `w`, `M_GG`, `M_mag`, `sunN`, `sunVisible`, e per i 5 flag e 10 angoli ricostruiti dalle tre nuove uscite. Anche la classe di ciascuna grandezza coincide. I tick validi SS1–SS5 restano `[0,16191,0,38736,0]`. I Dataset delle tre porte hanno forma effettiva `[5 1 59190]`; la porta validità è `logical`, gli angoli `double`. Le interfacce compilate, anche alle porte radice, sono 5×1 a 10 Hz (`[0.1 0]`). Nessuna porta di confine del modello o del sottosistema Sun Sensors è scollegata.

Il modello compila e simula senza errori o segnalazioni di nuovi algebraic loops. I collettori sono nel solo cammino dalle uscite elettroniche agli Outport, senza ritorni alla pianta. Il confronto statico normalizzato conferma contenuto funzionale invariato per `Governing Equations`, `Kinematics`, `Gravity_Gradient`, `Magnetic_torque`, `Sun & Eclipse`, `SRP` e tutti i dieci sottosistemi sensore/elettronica; il file di configurazione del solver è identico. Il salvataggio/aggiornamento Simulink ha aggiunto alcune etichette propagate e spostato lievemente un simbolo grafico interno, senza modifiche funzionali. Le prove non ripetono l'audit fisico o statistico pregresso.

Evidenze: run baseline (`interface_layout/evidence/before.log`, conservato nel workspace di audit), [run finale e ispezione compilata](interface_layout/evidence/final.log), [confronto strutturale](interface_layout/evidence/structure.log), `before.mat`, `after.mat`, `source-integrity-before.log`, `operational-after.sha256`, `drivers.sha256` nella stessa directory. I primi tentativi diagnostici sono stati superati: un confronto iniziale di `tf` usava uguaglianza floating point; la prima impaginazione lasciava segmenti grafici scollegati, rimossi prima del build finale. Non sono stati accettati risultati parziali come prova finale.

## Limiti e stato

RV-01 (frontiera FOV) e RV-02 (duplicato `torque_disturbance.m`) restano invariati. La Rev. 5.0 della documentazione principale descrive ancora le quindici porte scalari precedenti: l'interfaccia operativa corrente è quella di questo report; l'aggiornamento della baseline documentale richiederà un incarico successivo. Nessuna conclusione nuova su ADCS completo, hardware LEO, modelli fisici o controllo deriva da questa riorganizzazione.
