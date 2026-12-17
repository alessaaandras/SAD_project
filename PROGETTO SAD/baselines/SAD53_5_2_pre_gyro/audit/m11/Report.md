# SAD-53 — M11.5 e M11.6 · Misalignment dei cinque Leonardo S3

**Rev. documentale 1.0 · 15 dicembre 2026.** Riferimento funzionale Rev. 5.4 M10.3. Candidato M11.6 verificato al banco isolato. I risultati numerici e gli esiti puntuali sono nella [matrice T01–T13](Results.md).

## Configurazione e provenienza

Repository `alessaaandras/SAD_project`, branch `phase-ii/sensor-suite`. HEAD e ref di tracking locali alla partenza `266eafc8f3d301a1787470710b7e0c98ed9ffdd6`, working tree e indice puliti. Il connettore GitHub ha letto il remoto a `17cf9fc5ebad1f6f3c79f5c9fb7abbf025944582`, un commit avanti. Il confronto individua quattro aggiunte di Attitude Determination e una modifica al modello condiviso, tutti fuori dalla radice applicativa. [Confronto GitHub](https://github.com/alessaaandras/SAD_project/compare/266eafc8f3d301a1787470710b7e0c98ed9ffdd6...17cf9fc5ebad1f6f3c79f5c9fb7abbf025944582)

I 21 hash del manifest M10.3 coincidevano prima dell'intervento. Init e SLX originali sono stati copiati in `.runtime/m11/pre/` e verificati contro il manifest. Prima della modifica i due originali hanno prodotto il riferimento numerico di 2.601 campioni a passo base, 261 tick del rumore per canale e 1.021 campioni storici. Il riferimento definitivo è stato rieseguito dagli stessi originali immutati con identico logging a passo base su tutte le unità. I log separati registrano tentativi, ambiente e orari.

## Modello e decisioni

La DCM comune `A_BN` trasforma il versore solare `s_N` nel frame body secondo `s_B = A_BN*s_N`. Il banco riceve il versore e il flag luce, usa `A_BN = eye(3)` e non integra la dinamica d'assetto. Le posizioni SS1–SS5 sono espresse in metri dal centro geometrico del bus. Versori e DCM sono adimensionali. Il solver è FixedStepDiscrete con passo base 0,01 s nella fixture. Le matrici sono determinate all'init, le acquisizioni partono da t=0 e usano un periodo di 0,1 s.

Per ciascun sensore i, `A_SB(:,:,i)` trasforma da B agli assi nominali, εᵢ è espresso in radianti negli stessi assi e `skew(e_i)*v` rappresenta il prodotto vettoriale eᵢ × v. La convenzione passiva dà

```text
φᵢ = norm(εᵢ),   eᵢ = εᵢ / φᵢ
A_mis,i = cos(φᵢ) I + (1 − cos(φᵢ)) eᵢ eᵢᵀ − sin(φᵢ) skew(eᵢ)
A_SB_real,i = A_mis,i A_SB,i
```

Si calcola `1 − cos(φᵢ)` come `2 sin²(φᵢ/2)`. A errore nullo la DCM di errore è esattamente l'identità e la DCM reale coincide esattamente con quella nominale. Per il Sole centrato, εₓ positivo produce αᵧ positivo, εᵧ positivo produce αₓ negativo, e la rotazione z lascia fermo il centro ma ruota il campo fuori asse. T03 usa rotazioni elementari di entrambi i segni. T04 usa l'esponenziale matriciale indipendente.

Il Sole nel sensore reale è `s_S = A_SB_real*s_B`. Il flag ideale richiede luce, `s_z > 0`, `abs(αₓ) ≤ 64°` e `abs(αᵧ) ≤ 64°`, con `αₓ = atan2d(s_x,s_z)` e `αᵧ = atan2d(s_y,s_z)` in gradi. Tre ZOH campionano flag e angoli. L'elettronica aggiunge rumore gaussiano a media nulla, σ = 0,01°, varianza 10⁻⁴ deg² e seed 101–110. Il flag campionato azzera le misure invalide. Nel salvataggio SLX il confronto interno del pacchetto ZIP rileva cinque soli cambi di contenuto, ciascuno limitato alla proprietà `Value` del relativo Constant B→S. Il logging, gli stimoli e il rumore nullo delle prove sono impostazioni diagnostiche in memoria.

Le 15 componenti di ε sono gaussiane a media zero, indipendenti nel modello e con `σ = deg2rad(0.2/3)`. Ogni inizializzazione attiva fa un'estrazione da ciascuno dei cinque stream locali `mt19937ar`, seed 301–305. Ogni estrazione vale per l'intera simulazione e la distribuzione ha code oltre 3σ. I 0,2° a 3σ sono un'ipotesi di errore residuo d'installazione in linea con l'ampiezza adottata per il magnetometro. La separazione dal rumore intrinseco va riesaminata in SSFR.

### Opzioni del caller

L'init resta uno script. È sufficiente opzionalmente definire lo struct scalare `SAD53_SunMisalignmentOptions` nello stesso workspace prima di invocarlo.

| Campo | Valore predefinito e validazione |
|---|---|
| `enable` | `false`. Logico scalare o numero reale scalare 0/1. |
| `sigma_rad` | `deg2rad(0.2/3)`. Scalare numerico reale, finito e non negativo. |
| `seed` | `301:305`. Vettore di cinque interi esatti e distinti in [0, 2³²−1], riga o colonna, nell'ordine SS1–SS5. |
| `override_rad` | `[]`. Vuoto 0×0 o matrice reale numerica finita 3×5, una colonna per unità. |

La validazione precede la selezione del ramo. Un campo sconosciuto o non valido genera un errore, anche a configurazione disabilitata. `enable=false` annulla gli errori effettivi. Con `enable=true` l'override prevale su sigma e seed. In sua assenza, sigma zero azzera gli errori senza generazione e sigma positiva usa i cinque stream. Il risultato è esposto in `Sensors.Sun.A_mis`, `Sensors.Sun.A_SB_real` e `Sensors.Sun.misalignment`, inclusi `epsilon_rad` e generatore. Per tornare al default nell'avvio successivo, rimuovere la variabile opzionale o assegnarle `struct()`.

`Sensors.Sun.A_SB` conserva la geometria nominale. Il banco usa la DCM fisica nel generatore della misura. La stima potrà assumere la DCM nominale o una futura DCM calibrata identificata indipendentemente. M11.6 non introduce alcuna interfaccia verso l'Attitude Determination.

## Sensibilità, copertura e interpretazione

T12 ricostruisce il versore locale con `q_meas = normalize([tand(αₓ); tand(αᵧ); 1])` e quello in B con `s_B_meas = A_SB'*q_meas`. Il codice valuta l'angolo equivalente negli assi nominali, perché una DCM ortogonale comune preserva l'angolo. La metrica `atan2d(norm(cross(a,b)),dot(a,b))` mantiene la risoluzione vicino a zero. Si confrontano cinque ampiezze con le stesse estrazioni Monte Carlo e gli stessi campioni di rumore a ogni livello. Il contributo del solo montaggio usa tutte le estrazioni per le direzioni (0°,0°), (31°,−21°), (−54°,42°) e (63,8°,48°). La proiezione dell'errore gaussiano sul piano ortogonale al versore ha modulo Rayleigh al primo ordine, con `P95 = σ sqrt(−2 ln(0,05)) ≈ 2,448 σ`. Il contributo combinato Monte Carlo aggiunge rumore indipendente a 0,01° per asse e usa gli stessi campioni visibili per tutti e cinque i livelli, con seed locale 6102. Per il montaggio fissato dai seed 301–305 si usa invece la sequenza raw Simulink di 102 s, per ogni direzione visibile al livello considerato. Sono registrati media, RMS, P95 e massimo per sensore, direzione e livello, con conteggi e versione del solo montaggio anche sul sottoinsieme comune.

T13 usa 100.000 direzioni Fibonacci con campionamento uniforme in `sin(latitudine)` e pesi `4π/100000`. Il margine di una unità è la minima distanza angolare firmata dai semispazi che delimitano il rettangolo e dal semispazio anteriore. Il margine della suite è il minimo sulla griglia del massimo fra unità. Gli scenari sono nominale (1), attivo seed 301–305 (2), prime 20 estrazioni T07 (3–22), stress con −5° attorno all'asse x nominale dei tre laterali (23). La prova registra differenze nelle regioni di visibilità, molteplicità e direzioni scoperte in B. Il controllo separato di occultazione usa le aperture puntiformi di M4, il bus convesso e tre pannelli sottili larghi 1 m, estesi radialmente per 1,35 m a z=−0,20 m e azimut 0°, 120° e 240°. Il margine si riferisce ai FOV ideali. La copertura campionata fornisce un confronto con il bound analitico nominale di M4. I montaggi gaussiani arbitrari restano fuori da tale garanzia.

## Riferimenti effettivamente consultati

- Bernelli Zazzera, *Spacecraft Attitude Dynamics*, Part 1, dispensa locale senza revisione datata nel frontespizio, pp. stampate 16–20. Composizione a p. 19 e formula passiva a p. 20 (PDF pp. 20–21). Part 2, pp. stampate 1–9, Sun Sensors e sensori analogici/digitali.
- Corso SAD, *Lab 8 – Sensors*, A.Y. 2026–2027, slide datate 03/11/2026, pp. 4 e 6 sulla DCM d'errore e il montaggio. La sua forma al primo ordine serve da confronto teorico.
- Pesce, Colagrossi e Silvestrini (a cura di), *Modern Spacecraft Guidance, Navigation, and Control*. Capitolo *Sensors*, pp. stampate 265–266, 273–274, 291–292 (PDF pp. 280–281, 288–289, 306–307). Calibrazione, modello ortonormale di misalignment e misure dei Sun Sensors.
- Leonardo, *SMART SUN SENSOR S3*, MM07948 1-17, ©2017, p. 2. Riporta 128°×128°, 10 Hz, accuratezza <0,02° a 2σ e risoluzione <0,005°. Il valore d'installazione M11 è del progetto.
- [M9 ASTRIX NS](../SAD53_M9_Gyroscope_Verification.md) e [M10.2 PEGASUS-30K](../m10_2/Report.md), per la prassi di inizializzazione e isolamento dei generatori. [M4, 4 dicembre 2026](../../docs/GEOMETRIA%20E%20SCELTA%20SUN%20SENSORS/SAD53_M4_Report.pdf), pp. 1–3, copertura, margine e occultazione.
- [Incoming SunSensor_review](../../incoming/sun_sensor_review/SunSensor_review.slx), sola lettura statica. Il confronto individua trasformazione cartesiano-sferica, campo conico ed elettronica distinta.

## Rilievi e passaggio di consegne

| ID | Priorità e stato | File o blocco e fonte | Conseguenza | Proposta e verifica |
|---|---|---|---|---|
| RV-01 | Minore · OPEN | Confrontatori FOV nel banco, rapporto R/SS-01 e fixture M11 | Un raggio esattamente sul bordo matematico può essere rifiutato per arrotondamento | Mantenere la politica attuale in M11. Decidere in sede separata un criterio numerico, verificandolo sui bordi esatti e sui raggi ai due lati. |
| M11-LIM-01 | Media · OPEN | `SAD53_Sun_Misalignment.m` e ipotesi D-M11-03/04 | L'ampiezza d'installazione e la sua separazione dall'accuratezza intrinseca dipendono dalle ipotesi di progetto | In SSFR confrontare tolleranze di montaggio e calibrazione e ripetere T07/T12 con la caratterizzazione disponibile. |
| M11-LIM-02 | Media · OPEN | M4 e T13, aperture puntiformi e griglia finita | Discontinuità piccole o occultazioni da appendici reali possono sfuggire al campionamento | Verificare su geometria meccanica aggiornata e con raffinamento mirato dove il margine è basso. |
| M11-LIM-03 | Media · NOT RUN | Modello globale e futura Attitude Determination, perimetro di incarico | La prestazione ADCS e il trattamento dei dati di calibrazione restano da verificare | M11.7 e M11.8 richiedono un incarico dedicato. Verificare interfacce, non regressione globale e, separatamente, prestazione di puntamento. |

## File e riproduzione

- Modificati [init condiviso](../../SUN_SENSORS/SAD53_Sensors_Init.m) e [banco isolato](../../SUN_SENSORS/SAD53_SunSensor_Testbench.slx). Aggiunta la [funzione di montaggio](../../SUN_SENSORS/SAD53_Sun_Misalignment.m).
- Aggiunti [criteri](Acceptance.md), questo rapporto, [risultati](Results.md), [manifest dei sorgenti](SAD53_M11_sources.sha256), [driver M11](SAD53_M11_Verify.m), [driver di riferimento](SAD53_M11_Pre.m), [fixture](SAD53_M11_Fixture.m), [stimolo](SAD53_M11_Stimulus.m) e [analisi](SAD53_M11_Analysis.m).
- MAT, CSV, PNG, log, backup, preferenze, cache, codegen e manifest delle evidenze risiedono sotto `.runtime/m11/`. Il manifest M10.3 storico rimane il riferimento per gli originali.

Da una directory neutra avviare MATLAB R2026b Update 1 con una directory nuova in `MATLAB_PREFDIR`. Servono MATLAB e Simulink 26.2. Indicare il percorso assoluto del clone.

```matlab
clone = '/percorso/assoluto/SAD53_Phase_II';
project = fullfile(clone,'PROGETTO SAD','baselines','SAD53_5_2_pre_gyro');
runtime = fullfile(clone,'.runtime','m11');
addpath(fullfile(project,'audit','m11'));
% Per riacquisire il riferimento, verificare prima i due hash in pre/backup.sha256.
% Eseguire la chiamata seguente in una sessione dedicata al riferimento.
SAD53_M11_Pre(project,runtime);
% In una seconda sessione con MATLAB_PREFDIR distinta, prossimo output inedito.
output = fullfile(runtime,'replay');
mkdir(output);
SAD53_M11_Verify(project,runtime,output);
```

Per ricreare `pre/` su un clone senza backup, estrarre separatamente i due sorgenti dal Git object M10.3 `266eafc8f3d301a1787470710b7e0c98ed9ffdd6` con `git show <sha>:<percorso>`, senza cambiare checkout. Confrontare gli hash con le voci M10.3. Verificare il manifest M11 dalla radice applicativa con `shasum -a 256 -c audit/m11/SAD53_M11_sources.sha256`. Per la ripetizione storica R, il runtime include i driver storici copiati senza modifiche e i loro hash. Il comando entry point è `rv_sensors(work)` con `work` impostato sulla copia diagnostica e la directory `tools/` disponibile sul path.
