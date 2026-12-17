# SAD-53 · Non regressione del modello corrente e riproducibilità del pacchetto

**4 dicembre 2026 · Rev. 5.2 pre-gyro**

| Identità | SHA-256 |
|---|---|
| Riferimento M1/M2 | `82183c538ad0ec2111cb035c7eb62a72b573c66e21ba75cae34133a9eeb1570f` |
| Modello approvato e riprovato nel pacchetto | `8a69f4b4fe0382e0653b5eaadb58ab54bc3b3dd8b09c8009a7ea5a9b26221d0c` |
| Serie approvate come comparatore (MAT locale, escluso dal pacchetto) | `18d0389a27a30b87825976a5cd0342e8821e019515844b7453f0098624c96341` |

La prova già approvata confronta il binario M1/M2 con il salvataggio corrente. Il riordino di `Enviroment` ha scambiato le porte interne 3 e 4 mantenendo i destinatari per nome. La prova in copia pulita confronta nuovamente il salvataggio corrente con le serie approvate. Entrambi i risultati sono riferiti a MATLAB R2026b Update 1, Simulink 26.2, macOS Apple Silicon.

La copia di esecuzione contiene i 17 file del pacchetto. Il driver e il MAT di confronto sono separati. Ogni batch ha rimosso `MATLABPATH` e ripristinato il path predefinito. Il caller risolve le proprie funzioni e lo script torque usa IGRF14 già presente in radice, quindi il fallback di download non è invocato. La strumentazione Simulink opera in memoria e scrive cache fuori dal tree Git. Confronto con `w0=[0;0;0]`, `A0=[0 0 -1;0 1 0;1 0 0]`, GG e magnetico attivi, SRP commentata, `ode4` fisso a 0,1 s fino a 5918,9 s. Criterio di non regressione: identità esatta dei dati, delle dimensioni, delle classi e dei tempi confrontati.

| Controllo | Esito |
|---|---|
| M1/M2 → salvataggio corrente | PASS, delta max 0 per 26 serie, 59.190 tick e 15 componenti solari. [Log precedente](github_release_plan/current.log) |
| Pacchetto pulito, globale | PASS, compilazione nel run e delta max 0 rispetto alle serie approvate per tutte le 26 serie. DCM grezza e normalizzata, w, GG, magnetico, r, B, luce, direzione solare, uscite radice e timestamp. Tre uscite di dati `[5 1 59190]`, flag logici e angoli double. Tick validi [0,16191,0,38736,0]. [Log globale](github_release_readiness/global.log) |
| Coverage e banco | PASS, copertura geometrica su 50.000 direzioni 100%, nessuna perdita per pannelli nel campione. Noise SS1 su 1021 campioni, σ X/Y 0,010076°/0,009946°, correlazione 0,062310, angoli zero in ombra. [Log sensori](github_release_readiness/sensors.log) |
| Script FOV e Sampling | PASS per il loro ruolo di generatori, 6 e 401 campioni unitari su 5 e 4 s. Le prove dinamiche specifiche restano quelle di R con banco configurato. [Log sensori](github_release_readiness/sensors.log) |
| Torque e RV-02 | PASS da directory neutra. Picco/RMS nominale GG 6,699813e−5/5,237429e−5 N·m e limite magnetico 1,576781e−4 N·m. Dopo aver aggiunto solo la radice della copia al path temporaneo, `which -all` identifica un unico script torque. [Log torque](github_release_readiness/torque.log) |
| M4, riscontro geometrico | Un milione di direzioni Fibonacci, C₁=100%, C₂=47,7598%, peggior singolo guasto 87,3764%. Margine esatto 3,481376774°. Il riscontro riguarda la geometria ottica nominale e il mascheramento per conteggio. Le affermazioni sulla schermatura dei pannelli su un milione di direzioni restano risultati della relazione M4. [Log M4](github_release_readiness/m4-check.log) |

I primi tentativi del driver globale avevano il path del caller errato e poi perdevano due helper di logging con il reset del path. Ripetizione conclusa dopo la correzione del solo driver. Il primo controllo RV-02 interrogava una directory neutra senza la radice sul path e non trovava l'entry point. La ripetizione l'ha trovata in modo univoco dopo l'aggiunta temporanea della radice. I sorgenti distribuiti sono quelli originali, verificati con SHA-256 prima e dopo.

RV-01 rimane aperto sulla frontiera esatta del FOV. Restano pianificate la riconciliazione con il ramo d’integrazione, la portabilità su altre release/sistemi, la validazione della suite con gyro e magnetometro, la SSFR e la validazione finale dell’Attitude Determination.
