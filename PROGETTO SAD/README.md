# SAD-53 — Spacecraft Attitude Dynamics & Control

**Politecnico di Milano · Gruppo 53 · Documento operativo e passaggio di consegne**  
**Revisione 2.0 — 23 novembre 2026** · Stato: *Orbit–Dynamics–Kinematics–Environment* come baseline precedente + **Sun Sensor ideali, cinque unità, verificati in test isolato**. **Non ancora integrati nel modello ADCS completo**

> **Scopo di questo README**  
> Fonte operativa di continuità per SAD-53, da usare all'avvio delle nuove conversazioni. Integra il documento originale dell'8/11, preservando la baseline orbitale e dinamica e registrando l'avanzamento sui sensori fino al **test dei cinque Sun Sensor del 23/11**. **Un blocco presente in Simulink non è automaticamente un blocco validato.** I file `.m` e `.slx` locali aggiornati, come pure i commit GitHub dei colleghi, **non sono stati aperti direttamente** per questa revisione: i risultati più recenti dei sensori derivano da codice mostrato, output e screenshot forniti in chat.

## Stato rapido — checkpoint del 23/11/2026

**Missione corrente:** dimostratore ADCS **Sun-pointing** (`+z_B` verso il Sole); `P95(theta_sun) <= 0.5°` **proposto, non ancora dimostrato**. Sensori scelti: **5× AQUILA-H02**, **1× ARIETIS-NS**, **1× PEGASUS-30K**; **niente Star Tracker**. La selezione dei **due** momenti perturbativi dominanti e il modello CMG/controllo restano aperti.

**Checkpoint verificato dall'utente:** modello isolato `SAD53_SunSensor_Ideal_Test` con cinque sottosistemi, `SAD53_Sensors_Init.m` in workspace, `Sun_N=[0;0;1]`, `A_BN=eye(3)` => **visibilità `[0,0,0,1,0]`**. Test su SS1 a 0°, 20° (misura valida) e 80° (fuori FOV) superati. **Eclissi non ancora collegata ai sensori**, rumore e campionamento non ancora implementati.

**Ripartenza:** andare alla **§15**, introdurre `sunVisible` nella logica AND di validità e nei due Switch di ciascun sensore, testare luce/eclissi e solo poi campionamento ed errori secondo il Lab 8. **Prima dell'integrazione con il Simulink del gruppo**, controllare le versioni GitHub modificate dai colleghi: non ispezionate in questa revisione.

## Indice

1. [Progetto e requisiti](#1-progetto-e-requisiti)
2. [Baseline e convenzioni](#2-baseline-e-convenzioni)
3. [Stato di avanzamento](#3-stato-di-avanzamento)
4. [Architettura e modelli matematici](#4-architettura-e-modelli-matematici)
5. [Esecuzione MATLAB/Simulink](#5-esecuzione-matlabsimulink)
6. [Risultati e verifiche già effettuate](#6-risultati-e-verifiche-già-effettuate)
7. [Handoff: lavori da completare](#7-handoff-lavori-da-completare)
8. [Criteri per scegliere le perturbazioni dominanti](#8-criteri-per-scegliere-le-perturbazioni-dominanti)
9. [Organizzazione GitHub e decisioni aperte](#9-organizzazione-github-e-decisioni-aperte)
10. [Riferimenti](#10-riferimenti)
11. [Sensori — architettura e hardware selezionati](#11-sensori--architettura-e-hardware-selezionati)
12. [Implementazione MATLAB/Simulink dei cinque Sun Sensor](#12-implementazione-matlabsimulink-dei-cinque-sun-sensor)
13. [Test dei Sun Sensor, risultati e limiti di validità](#13-test-dei-sun-sensor-risultati-e-limiti-di-validità)
14. [Attitude determination, integrazione e problemi aperti](#14-attitude-determination-integrazione-e-problemi-aperti)
15. [Punto esatto di ripartenza — nuova conversazione](#15-punto-esatto-di-ripartenza--nuova-conversazione)
16. [Cronologia delle decisioni e registro delle fonti](#16-cronologia-delle-decisioni-e-registro-delle-fonti)

---

## 1. Progetto e requisiti

Il progetto SAD-53 è un **modello accademico di un satellite di classe large**, destinato a simulare la dinamica e il controllo d'assetto (ADCS). La geometria è ispirata a un satellite agile per l'osservazione terrestre, **non è una riproduzione certificata di un modello di volo**.

Le specifiche del corso richiedono:

- Dinamica e cinematica d'assetto, con i parametri d'assetto assegnati (**DCM**).
- Scelta motivata dei **due momenti perturbativi più rilevanti** per orbita e geometria.
- Sensore assegnato (**Sun sensor**) e attuatori assegnati (**CMG**); altri sensori/attuatori vanno giustificati.
- Scenari **de-tumbling**, **slew** e **puntamento stabilizzato su tre assi**.
- Confronto tra prestazioni controllate e non controllate, almeno un parametro di prestazione e analisi statistica.
- Simulazione di **almeno un'orbita completa**.

**Missione operativa corrente (scelta di lavoro del gruppo):** dimostratore ADCS con asse **`+z_B` rivolto al Sole** durante il puntamento stabilizzato. **Requisito progettuale proposto, ancora da dimostrare:** percentile 95 dell'errore di Sun-pointing ≤ **0.5°**, valutato **in luce, dopo il transitorio d'acquisizione**. L'errore solare misura l'allineamento di un asse; la **stabilizzazione su tre assi**, richiesta dal corso, necessita anche di un riferimento completo di rollio attorno al Sole, ancora **da formalizzare**. Il documento interno *Specifiche_Missione_Satellite_SAD_Gruppo53.pdf* (baseline v1.0, 3/11/2026) descriveva invece una missione imaging/nadir con Star Tracker: è **obsoleto per missione e sensori** e va mantenuto soltanto come storico. Il gruppo deve ratificare la specifica aggiornata prima del report finale.

**Scadenze:** prima verifica di Dynamics–Kinematics–Environment indicata dal gruppo per il **10 novembre 2026**; consegna ufficiale del progetto (report PDF e modelli Simulink in ZIP) il **7 gennaio 2027**, secondo *00 - Instructions for projects.pdf*.

## 2. Baseline e convenzioni

### 2.1 Geometria, massa e inerzia

| Parametro | Baseline attuale | Note |
|---|---:|---|
| Massa totale | **980 kg** | Classe large |
| Bus equivalente | **905 kg** | Prisma esagonale uniforme, inclusi i sottosistemi non modellati separatamente |
| Pannelli | **3 × 25 kg** | Disposti radialmente ogni 120° |
| Bus: altezza | **1.85 m** | Asse `z_B` |
| Bus: raggio ai vertici | **0.854 m** | Esagono regolare |
| Ogni pannello | **1.35 × 1.00 m** | Dimensione radiale × tangenziale |
| Piano pannelli | **z = −0.20 m** | Riferito al centro geometrico del bus |
| Raggio del centro di ciascun pannello | **1.4145857 m** | Rispetto all'asse del bus |
| Centro di massa | **[0, 0, −0.01530612] m** | Rispetto al centro geometrico |
| Matrice d'inerzia `J_B` | **diag(482.2501923, 482.2501923, 442.7324849) kg·m²** | Calcolata rispetto al centro di massa |

I pannelli sono considerati superfici piane sottili. La configurazione è **un modello equivalente**: non include elasticità, dettagli di telescopio o masse interne separate. In particolare, **non recuperare la vecchia distribuzione di massa e la vecchia inerzia del PDF baseline v1.0** quando si modificano i blocchi correnti.

### 2.2 Orbita nominale

| Parametro | Valore attuale |
|---|---:|
| Quota nominale | **694 km** |
| Raggio equatoriale terrestre `RE` | **6378.137 km** |
| Semiasse maggiore iniziale `a` | **7072.137 km** |
| Eccentricità iniziale | **0** |
| Inclinazione iniziale numericamente calibrata | **98.127573°** circa |
| RAAN iniziale | **157.5°** |
| Argomento di latitudine iniziale | **180°** (nodo discendente) |
| Epoca nominale | **20 marzo 2027, 20:25 UTC** (intorno all'equinozio) |
| Periodo kepleriano `T` | **5918.845 s** (≈ 98.65 min) |
| Modello | Gravitazione centrale + **J₂** |

**Motivazione SSO.** Il moto nodale richiesto è `360/365.2422 ≈ 0.985647 deg/day`. La formula secolare di primo ordine con elementi medi restituisce `i ≈ 98.163524°`; abbiamo calibrato numericamente **l'inclinazione osculatrice iniziale** mediante il propagatore J₂ e un fit della RAAN su 10 giorni, ottenendo `i ≈ 98.127573°`. La verifica indipendente su 30 giorni restituisce circa `0.985646 deg/day`. **Non confondere inclinazione analitica media e inclinazione osculatrice calibrata.**

La RAAN iniziale di `157.5°` deriva da una geometria semplificata di **ora solare locale apparente** `10:30` presso l'equinozio. **Non è ancora una verifica rigorosa di LTDN = 10:30 di ora solare media**; il riferimento inerziale/solare dovrà essere uniformato se servono effemeridi accurate su lunghi intervalli.

### 2.3 Frame, variabili e unità

| Simbolo / variabile | Significato | Frame | Unità |
|---|---|---|---|
| `rN`, `rN_ts` | Posizione Terra → satellite | `N` (ECI) | km |
| `vN`, `vN_ts` | Velocità orbitale | `N` (ECI) | km/s |
| `A_BN` | DCM che trasforma componenti `N → B` | — | adimensionale |
| `omega_B` | Velocità angolare del body rispetto a `N`, espressa in `B` | `B` | rad/s |
| `r_B = A_BN*r_N` | Vettore radiale nel body | `B` | km |
| `sunN`, `sunB` | Versore **dal satellite verso il Sole** | `N`, `B` | adimensionale |
| `sunVisible` | 1 illuminato, 0 in eclissi | — | booleano |
| `J_B` | Inerzia rispetto al centro di massa | `B` | kg·m² |
| `M_GG`, `M_SRP`, `M_D`, `M_mag` | Momenti esterni | `B` | N·m |

**Regola di unità:** il modello orbitale e GG usano `mu = 398600.4418 km³/s²` e posizione in **km**; nel rapporto `mu/r³` si ottengono correttamente `s⁻²`. Per SRP/drag i bracci e le aree sono in **m**, le forze in **N** e i momenti in **N·m**. Evitare conversioni parziali o doppie.

---

## 3. Stato di avanzamento

| Componente | Stato all'8/11/2026 | Evidenza / cosa manca |
|---|---|---|
| Orbit, two-body + J₂ | **Implementato e verificato** | Stato iniziale, propagazione e precessione SSO |
| Sun Geometry | **Implementato, modello approssimato** | Direzione solare variabile con velocità annuale media |
| Eclipse | **Implementato e testato su un'orbita** | Ombra terrestre cilindrica; no penombra |
| Gravity Gradient | **Implementato e testato** | Test isolato e poi accoppiato a Dynamics/Kinematics |
| Kinematics DCM | **Implementato e verificato** | Test di rotazione nota, ortogonalità e determinante |
| Dynamics (Eulero) | **Implementato; primo test accoppiato superato** | Eseguito con solo GG, ancora senza attuatori/controllo |
| Solar Radiation Pressure | **Incompleto / NON validato** | Struttura del Lab 7 recuperata; geometria SAD-53, eclissi e test da terminare |
| Atmospheric Drag | **In sviluppo da altro membro** | Verificare file, ipotesi, unità e momenti prodotti |
| Magnetic Torque | **Realizzato separatamente da altro membro** | Non ancora verificato né integrato nel modello comune |
| Selezione delle due perturbazioni | **Aperta** | Confronto quantitativo GG / SRP / drag / magnetico |
| **Sun Sensor ideali (5 AQUILA-H02)** | **Sviluppati in modello Simulink isolato e verificati su casi di prova** (23/11) | FOV, angoli locali e validità; test integrato visibilità `[0,0,0,1,0]`. **Mancano eclissi, rumore e campionamento**; vedere §§11–13 |
| Gyro e magnetometro | **Hardware di riferimento selezionato, nessun sottosistema implementato/confermato** | ARIETIS-NS e PEGASUS-30K, da tradurre in modelli ideali/reali |
| Attitude determination | **TRIAD scelto come prima implementazione, non codificato** | Proposta di propagazione gyro e stima del bias da valutare dopo TRIAD |
| CMG e controllo | **Da sviluppare** | Attuatori CMG assegnati; architettura di dettaglio e controllori non verificati |

> **Stato dei rami paralleli:** il modello **isolato** dei Sun Sensor ora esiste come architettura mostrata in chat; ciò **non** convalida né integra automaticamente la SRP, il drag, il momento magnetico o la versione del modello condiviso aggiornata dalla collega. Il vecchio Lab 7 descriveva **6 facce del corpo + 4 facce di pannelli**, con geometria e inerzia differenti: la SRP di SAD-53 richiede ancora un adeguamento esplicito.

---

## 4. Architettura e modelli matematici

```text
 MATLAB: SAD53_Orbit.m
   └── Orbita J₂ → rN_ts, vN_ts, T, tEnd
                     │
 Simulink             ▼
   ┌────────── Sun Geometry ── sunN ────────────────┐
   │                  │                              │
   │              Eclipse ── sunVisible              │
   │                                                 ▼
   │           ┌────────────── Environment ────────────────┐
   │           │ Gravity Gradient, SRP, [drag], [magnetic] │
   │           └──────────────── M_ext_B ──────────────────┘
   │                                    │
   │                                    ▼
   │                            Dynamics (Euler)
   │                                    │ omega_B
   │                                    ▼
   └─────────────── Kinematics (DCM A_BN) ◄─────────┘
                       │
                       └── A_BN torna a GG/SRP e agli altri modelli
```

La DCM è **calcolata una sola volta** e condivisa: non creare copie indipendenti della cinematica per i singoli disturbi.

### 4.1 Dinamica e cinematica

La dinamica senza attuatori attualmente implementata è:

$$
\dot{\boldsymbol\omega}_B = J_B^{-1}\left[M_{\mathrm{ext}}^B-\boldsymbol\omega_B\times(J_B\boldsymbol\omega_B)\right].
$$

Nel blocco del Lab 7 il `Cross Product` è stato impostato come `(J_B*omega_B) × omega_B`; **con quest'ordine** il suo contributo viene **sommato** al momento esterno nel `Sum`. Cambiare l'ordine degli ingressi senza cambiare il segno del sommatore invertirebbe il termine giroscopico.

Per la DCM `N → B`:

$$
\dot A_{B/N}=-[\boldsymbol\omega_B]_\times A_{B/N}.
$$

Condizioni iniziali del test accoppiato: `A0 = eye(3)`, `omega0_B = [0;0;0]`. Queste sono **condizioni di test**, non un profilo completo di de-tumbling o puntamento.

### 4.2 Gravity Gradient

$$
M_{GG}^B=\frac{3\mu}{r^3}\left[\hat r_B\times(J_B\hat r_B)\right],
\qquad \hat r_B=\frac{A_{B/N}r_N}{\lVert r_N\rVert}.
$$

Il sottosistema importato dal Lab 7 riceve `r_B` e `r`, restituisce `c_radial_B` e `M_GG`. Per SAD-53 `J_x = J_y`, perciò **`M_GG,z = 0` per qualsiasi assetto**, nel modello con inerzia diagonale adottata.

### 4.3 Sole ed eclissi

Per il primo modello solare, presso l'equinozio:

$$
\lambda_\odot(t)=\omega_\odot t,\qquad
\hat s_N=\begin{bmatrix}\cos\lambda_\odot\\
\cos\varepsilon\sin\lambda_\odot\\
\sin\varepsilon\sin\lambda_\odot\end{bmatrix},
\quad \omega_\odot=\frac{2\pi}{365.2422\cdot86400},\quad
\varepsilon=23.4393^\circ.
$$

Il modello di ombra **cilindrica** considera il satellite in eclissi quando valgono entrambe:

$$
r_N\cdot\hat s_N<0,
\qquad \lVert r_N\times\hat s_N\rVert<R_E.
$$

`sunVisible = NOT(inEclipse)`. È una semplificazione senza penombra, adeguata alla prima verifica su un'orbita.

### 4.4 Solar Radiation Pressure — da completare

Per una superficie piana `k`, con normale uscente `n_k` e direzione `sunB` **verso** il Sole:

$$
\eta_k=\max(0,\hat s_B\cdot\hat n_k),
$$

$$
F_k^B=-P_{SRP}A_k\eta_k\left[(1-\rho_{s,k})\hat s_B+
\left(2\rho_{s,k}\eta_k+\frac{2}{3}\rho_{d,k}\right)\hat n_k\right],
$$

$$
M_{SRP}^B=\texttt{sunVisible}\sum_k(r_{F,k}-r_{CM})\times F_k^B.
$$

L'attuale blocco `Body1_SRP` del Lab 7 contiene la logica `dot → saturation → forza → cross`: può essere riutilizzato, **ma deve essere verificato il segno effettivo di ogni Gain e la moltiplicazione per area/pressione una sola volta**.

---

## 5. Esecuzione MATLAB/Simulink

### 5.1 File effettivamente identificati

| File / modello | Ruolo |
|---|---|
| `SAD53_Orbit.m` | Inizializzazione orbitale, calibrazione SSO, propagazione J₂, output per Simulink |
| `environment.slx` | Modello di lavoro con Environment, Dynamics e Kinematics; durante lo sviluppo è comparso anche come modello non salvato `environment*` |
| `lab7_task3_model.slx` | Modello del laboratorio da cui sono stati recuperati DCM, equazioni di Eulero, GG e struttura SRP |
| `earth_texture.png` | Texture terrestre opzionale per la visualizzazione MATLAB |
| `Specifiche_Missione_Satellite_SAD_Gruppo53.pdf` | Documento interno **precedente**, utile come storico ma non aggiornato su tutte le scelte |
| `SAD53_Environment_Init.m` | **Proposto, non ancora confermato come file esistente**: destinato ai parametri delle superfici SRP |

**Percorsi GitHub:** il repository condiviso è `SAD_project` e contiene anche materiali dei laboratori (`LAB03`, `LAB04`, `LAB05`, `LAB07`). **Non sono stati verificati i percorsi esatti dei file di progetto nella versione online**: cercare i nomi con la ricerca del repository e aggiornare questa tabella con i percorsi reali. Non assumere che `environment.slx` si trovi nella cartella `LAB07`.

### 5.2 Sequenza per riprodurre il modello attuale

1. Aprire in MATLAB la cartella di lavoro contenente lo script orbitale; assicurarsi che il modello Simulink sia accessibile nel Current Folder o nel MATLAB path.
2. Eseguire `SAD53_Orbit.m` **prima** di lanciare Simulink, per definire lo stato orbitale, i parametri e i segnali temporali.
3. Verificare nel Workspace che esistano `rN_ts`, `vN_ts`, `mu`, `RE`, `J_B`, `Jinv_B`, `A0`, `omega0_B`, `omegaSun`, `epsilon`, `T` e `tEnd`. Se una variabile manca, controllare lo script di inizializzazione effettivamente salvato: **non eseguire automaticamente vecchi script Lab 7**, che sovrascrivono massa, inerzia e orbita.
4. Aprire `environment.slx`; verificare che i blocchi `From Workspace` leggano `rN_ts` (e `vN_ts` dove richiesto) con interpolazione abilitata.
5. Impostare `Stop Time = tEnd` (oppure `T` se si vuole un solo periodo). I segnali orbitali devono coprire **tutto** l'intervallo simulato.
6. Per il modello dinamico-cinematico accoppiato utilizzare, come nel Lab 7, **`Fixed-step` / `ode4 (Runge–Kutta)` / passo `0.1 s`**. Eseguire la simulazione.
7. Controllare gli Scope di `M_GG` e `omega_B`, applicando *Autoscale*: velocità dell'ordine di `10^-5`–`10^-4 rad/s` appaiono piatte se l'asse rimane su `[-1,1]`.

Esempio essenziale (adattare il nome del modello soltanto se è stato rinominato):

```matlab
SAD53_Orbit
A0 = eye(3);
omega0_B = [0;0;0];
out = sim('environment');
```

**Durata:** si parte da `nOrbits = 1`, perché per i test iniziali è sufficiente una rivoluzione. Aumentare a 5–10 orbite solo per studiare effetti cumulativi o passaggi ripetuti; **più orbite non significano maggiore precisione**. Se aumenta `tEnd`, rieseguire MATLAB affinché `rN_ts` e `vN_ts` coprano lo stesso intervallo.

**Dipendenze software:** file sviluppati in MATLAB/Simulink R2026a. Il lavoro deve risultare riproducibile anche senza screenshot o variabili lasciate accidentalmente nel Workspace da simulazioni precedenti.

---

## 6. Risultati e verifiche già effettuate

Questi risultati provengono da esecuzioni MATLAB/Scope effettuate durante lo sviluppo; **non sono test automatici**.

| Test | Risultato osservato | Significato |
|---|---|---|
| Orbita two-body, chiusura dopo un periodo | Errori di posizione ≈ `2×10^-8 km` e velocità ≈ `2×10^-11 km/s` | Primo test numerico del propagatore non perturbato |
| Target nodale SSO | `0.985647 deg/day` | Velocità richiesta |
| Precessione J₂ verificata su 30 giorni | `≈ 0.985646 deg/day` | Coerente con il target per la calibrazione adottata |
| Eclipse, un'orbita | Ingresso/uscita visibili; durata ≈ **34 min** dal grafico | Geometria qualitativa e ordine di grandezza corretti |
| GG con DCM di prova e poi DCM integrata | Componenti `x,y` nell'ordine di `10^-5 N·m`; `z = 0` | Coerente con l'inerzia assialsimmetrica |
| Un valore GG visualizzato nel test accoppiato | `[-1.397e-5, -3.960e-5, 0] N·m` circa | Controllo puntuale di plausibilità, non un limite globale |
| Evoluzione `omega_B` con solo GG | Componenti `x,y` variabili, `z = 0` | La retroazione Dynamics–Kinematics–GG produce una risposta non nulla |
| DCM: massimo errore di ortogonalità | **`2.467e-14`** | `||AᵀA-I||_F` sull'orbita simulata |
| DCM: massimo errore sul determinante | **`1.510e-14`** | `|det(A)-1|` sull'orbita simulata |

Il massimo teorico orientazionale del **modulo** GG, con inerzia nominale e quota circolare, è circa `6.68e-5 N·m`. Gli ordini di grandezza osservati sono compatibili. Questo non sostituisce un test indipendente dell'intera catena; per la versione finale confrontare gli output Simulink con un calcolo MATLAB di riferimento.

**Test ancora consigliati:** Dynamics senza momenti esterni (conservazione di energia cinetica rotazionale e momento angolare); controllo automatico delle unità; ripetibilità dei risultati con uno step di integrazione più piccolo.

---

## 7. Handoff: lavori ambientali da completare in parallelo

### Workstream ambientale A — Completare la SRP di SAD-53

**Situazione di partenza:** `SRP_Torque` e `Body1_SRP` del Lab 7 sono stati recuperati/analizzati. **Le 14 superfici e il momento totale non sono ancora stati verificati nel modello SAD-53.**

**Modello geometrico da usare** (posizioni riferite al centro geometrico del bus; sottrarre `rCM_B` nel calcolo del momento):

| Gruppo | Indici suggeriti | Numero | Area di ciascuna faccia | Normali e centri |
|---|---|---:|---:|---|
| Lati esagonali | 1–6 | 6 | `R_bus*H_bus = 1.5799 m²` | `n = [cosφ,sinφ,0]`, `rF = apothem*n`, `φ = 0°,60°,…,300°` |
| Basi del bus | 7–8 | 2 | `3√3/2 * R_bus² ≈ 1.89482 m²` | Normali `±z_B`, centri `z = ±H_bus/2` |
| Tre pannelli, doppia faccia | 9–14 | 6 | `1.35 m²` | Normali `±z_B`, centro radiale `1.4145857 m`, angoli `0°,120°,240°`, `z = −0.20 m` |

Parametri di prima approssimazione **assunti, da validare**:

```matlab
Fe = 1358;                  % W/m^2
c = 299792458;              % m/s
P_srp = Fe/c;               % ~4.53e-6 N/m^2
rho_s_body = 0.5;
rho_d_body = 0.1;
rho_s_panel = 0.1;
rho_d_panel = 0.1;
rCM_B = [0;0;-0.01530612];  % m
```

**Nota strutturale:** creare un file di inizializzazione separato `SAD53_Environment_Init.m` per gli array `N_srp (3×14)`, `rF_srp (3×14)`, `A_srp (1×14)`, `rho_s_srp`, `rho_d_srp`. Il file **è da creare**: non è parte validata della baseline attuale.

**Sequenza consigliata:**

1. Recuperare **una sola** faccia del Lab 7, aggiornare normale, area, centro, coefficienti ottici e riferimento del centro di massa.
2. Verificare la singola faccia con `sunB = [1;0;0]`: per la faccia laterale `+x_B` il test fornisce circa `F = [-1.1212e-5;0;0] N` e `M = [0;-1.716e-7;0] N·m`. Con `sunB = [-1;0;0]` il contributo della **stessa** faccia deve essere nullo.
3. Parametrizzare e replicare la stessa struttura per tutte le 14 superfici. Separare, dentro `SRP_Torque`, i contributi **Bus** e **Panels**; evitare 14 facce esposte sul livello principale.
4. Collegare `sunB = A_BN*sunN` (**senza una seconda DCM**).
5. Sommare i momenti delle superfici e moltiplicare **una sola volta** per `sunVisible` a valle della somma. Durante l'eclissi `M_SRP = [0;0;0]`.
6. Confrontare il momento complessivo con un calcolo indipendente MATLAB, controllare unità, compensazioni per simmetria e segni. **Non** sommare i moduli dei singoli momenti per ottenere il modulo del totale.
7. Collegare il momento validato al sommatore dei momenti esterni della Dynamics: `M_ext = M_GG + M_SRP` per un primo test.

**Ipotesi geometriche da dichiarare:** pannelli piani nel piano `x_By_B`, normali `±z_B`, nessun auto-ombreggiamento reciproco, nessuna penombra; superfici ideali senza modellazione dettagliata di telescopio e supporti.

### Workstream ambientale B — Audit di Atmospheric Drag e Magnetic Torque

Questi modelli sono stati sviluppati separatamente da un altro membro: **non integrarli come validati senza ispezionare gli script `.m`, i sottosistemi `.slx`, gli input e almeno un test numerico indipendente**.

- **Drag:** verificare `rho(h,t)` e fonte del modello atmosferico, `C_D`, velocità **relativa all'atmosfera** (unità m/s), area proiettata/orientamento, centro di pressione, braccio rispetto al CM, direzione della forza e momento `r×F`. A 694 km il momento può essere nell'ordine di `10^-5 N·m` sotto alcune ipotesi, **ma non è automaticamente un valore confermato**.
- **Magnetic:** distinguere il **momento magnetico residuo passivo** dal momento di un eventuale attuatore magnetico; verificare campo `B` (Tesla), riferimento, dipolo `m` (A·m²), equazione `M_mag = m × B`, modello/epoca del campo e unità.

**Output richiesti a chi sviluppa un perturbatore:** file MATLAB e Simulink, modello matematico, tabella dei parametri con fonte/unità, vettore del momento in `B` su un'orbita e almeno un caso-test controllabile analiticamente.

### Workstream ambientale C — Selezione delle due perturbazioni e test integrato

Eseguire GG, SRP, drag e magnetico con **stessa orbita, stessa epoca, stesso assetto e stesse ipotesi di simulazione**. Quindi confrontare i vettori risultanti per:

- massimo di `||M(t)||`, RMS di `||M(t)||`, percentile 95;
- intervalli di eclissi, variabilità temporale e sensitività alle principali ipotesi (densità, dipolo, proprietà ottiche);
- eventuali cancellazioni fra contributi delle superfici e possibili effetti cumulativi sulla dinamica.

Selezionare e motivare **i due momenti più rilevanti**. Il fatto che GG e SRP siano stati sviluppati per primi **non implica** che siano necessariamente i due dominanti.

Dopo la selezione: modello accoppiato con `M_ext = M_1 + M_2`, simulazione di almeno un'orbita, grafici di `M_ext`, `omega_B`, errore DCM e verifica numerica con controllo di passo. **I sensori si possono sviluppare e testare in isolamento prima di questa integrazione** (e così si è proceduto); non collegarli però in **closed loop** a un Environment/Dynamics non revisionato.

### Definizione di “completato” per il prossimo passaggio di consegne

- [ ] Script inizializzazione riproducibile da Workspace vuoto.
- [ ] Modello SRP aggiornato per 14 superfici e validato su casi elementari.
- [ ] SRP nulla durante eclissi; direzione solare trasformata correttamente nel body.
- [ ] Modelli drag e magnetic sottoposti ad audit indipendente.
- [ ] Confronto dei quattro momenti nelle **stesse** condizioni.
- [ ] Due perturbazioni dominanti selezionate e motivate.
- [ ] Simulazione Dynamics–Kinematics–Environment integrata, senza collegamenti provvisori.
- [ ] Log e figure con assi, unità e file/versione del modello utilizzato.

---

## 8. Criteri per scegliere le perturbazioni dominanti

**Non usare come unico criterio un ordine di grandezza annunciato a voce.** Un momento dipende da forza, punto di applicazione e assetto. In particolare, la simmetria di SAD-53 può produrre compensazioni anche quando la forza totale non è piccola. Confrontare **momenti**, non forze; usare le stesse condizioni per tutti i modelli.

In caso di risultati vicini, eseguire un controllo di sensitività sulle ipotesi incerte (es. densità atmosferica, dipolo residuo, coefficienti ottici), documentando se l'ordine di dominanza cambia.

## 9. Organizzazione GitHub e decisioni aperte

**Consigli di collaborazione:**

- Tenere questo `README.md` nella **radice** del repository `SAD_project`, per renderlo visibile all'apertura.
- Assegnare attività separate per SRP, audit drag/magnetico e confronto/integration test; usare GitHub Issues o una checklist condivisa.
- Evitare di modificare simultaneamente la stessa copia `.slx`: i file Simulink non sono semplici file di testo e i conflitti Git possono essere difficili da risolvere. Preferire rami di lavoro e integrazione controllata.
- Non committare cache Simulink (`*.slxc`), file autosave, log molto grandi o risultati generati se non necessari alla riproducibilità.
- Per ogni blocco consegnato indicare: **input/output, frame, unità, parametri, fonte, test eseguiti e stato di validazione**.
- Aggiornare la tabella di stato e questo README quando cambia la baseline; non lasciare che lo stesso parametro venga definito con valori diversi in script differenti.

**Questioni ancora aperte:**

1. Formalizzare il riferimento di puntamento solare completo su tre assi e allinearlo al concept missione precedente.
2. Scegliere/provare coefficienti ottici, densità atmosferica e dipolo residuo con fonti esplicite.
3. Confermare che il repository contenga tutti gli script di inizializzazione richiesti e aggiornare qui i percorsi effettivi.
4. Se necessario, raffinare epoca, frame solare e RAAN per LTDN di **ora solare media** esatta.
5. **Proseguire** dal modello ideale dei **cinque Sun Sensor già costruito**: eclissi, campionamento e rumore; poi gyro/magnetometro, TRIAD, CMG, controllo e metriche dei tre scenari.

---

## 10. Riferimenti

**Materiale del corso:**

- *00 - Instructions for projects.pdf* — requisiti e scadenza ufficiale.
- Bernelli, *Lecture Notes*, parti 1–3 — dinamica, cinematica, perturbazioni, determinazione e controllo.
- *03 - Euler equations.pdf*, *06 - Kinematics.pdf*, *07 - LVLH stability and gravity gradient.pdf*, *08 - Magnetic Torque.pdf*, *09 - Solar Radiation Pressure and Atmospheric Drag.pdf*.
- Modelli sviluppati nei laboratori, in particolare `lab7_task3_model.slx`.

**Documentazione interna:** *Specifiche_Missione_Satellite_SAD_Gruppo53.pdf*, baseline v1.0 del 3 novembre 2026 — **documento storico**, non fonte definitiva per i successivi aggiornamenti di massa, inerzia e obiettivo di puntamento.

---

**Sintesi operativa aggiornata al 23/11/2026:** il nucleo Orbit–Dynamics–Kinematics–Gravity Gradient ha superato i controlli descritti in questo README **sulla vecchia baseline**, ma la revisione GitHub dei colleghi non è stata ancora verificata. I **cinque Sun Sensor ideali** sono stati costruiti e testati in un modello isolato; **prossima azione immediata: aggiungere l'eclissi alla validità**. In parallelo, restano l'audit di SRP/drag/magnetico, la selezione dei due perturbatori e poi l'integrazione dell'ADCS completo.


---

## 11. Sensori — architettura e hardware selezionati

### 11.1 Stato della decisione e motivazione

**Decisione progettuale corrente, non requisito assegnato dal docente:** tre famiglie sensoriali, senza Star Tracker e senza Earth Horizon Sensor nella baseline iniziale. Si vuole una soluzione realistica e difendibile ma proporzionata ai laboratori e a una missione **Sun-pointing**, senza introdurre filtri avanzati prima di averne dimostrato la necessità.

| Famiglia | Hardware di riferimento | Quantità | Funzione e stato |
|---|---|---:|---|
| Sun Sensor digitale | **NewSpace Systems AQUILA-H02** | **5** | Modello geometrico e ideale in Simulink isolato già verificato nei test; accuratezza/comportamento reali da introdurre |
| Giroscopio triassiale | **InnaLabs ARIETIS-NS** | **1** | Selezionato come riferimento per misura di rotazione; **non ancora modellato** |
| Magnetometro triassiale | **NewSpace Systems PEGASUS-30K** | **1** | Selezionato come riferimento per seconda direzione d'assetto; **non ancora modellato** |

La scelta di 5 Sun Sensor è la **baseline di simulazione**: è motivata quantitativamente dai test nel §13, **non è ancora una qualificazione ottica/meccanica dell'installazione**. I cinque modelli commerciali non implicano già una spesa o un progetto di acquisto reale. L'asse `+z_B` dovrà essere rivolto al Sole durante il puntamento stabilizzato; SS4 (asse `+z_B`) sarà normalmente il Sun Sensor principale. SS1–SS3 e SS5 servono principalmente per acquisizione/riacquisizione e slew da assetti arbitrari. **In eclissi nessuno dei cinque misura il Sole**.

Dati di prima scelta **da verificare sulla revisione esatta del datasheet prima di fissare il rumore Simulink**:

- AQUILA-H02: FOV commerciale nominale **140°**, accuratezza dichiarata nell'ordine di **≤0.2° RMS**; il modello usa una **calotta sferica di semiapertura 70°** per convenienza. Non dedurre automaticamente dal numero 140° la forma esatta del FOV in due assi o la distribuzione statistica degli errori; il valore RMS non definisce da solo la deviazione standard di `alpha_x` e `alpha_y`.
- ARIETIS-NS: giroscopio triassiale, intervallo di misura nominale **±12°/s**, ARW di riferimento **≤0.005°/√h**, stabilità del bias in-run di riferimento **≤0.1°/h**. **Bias iniziale**, campionamento, unità effettivamente fornite dall'interfaccia e modelli di calibrazione vanno trattati separatamente. In particolare l'unità può esporre **incrementi angolari** anziché semplicemente `omega_B` istantanea: verificare la scheda prima di scegliere il blocco di acquisizione.
- PEGASUS-30K: magnetometro a tre assi; sensore di campo **non** sensore di assetto completo. Risoluzione e range vanno estratti dalla variante del datasheet effettivamente usata; non usare la sola risoluzione in nT come accuratezza angolare o rumore gaussiano senza conversione motivata. Verificare possibile interferenza dei CMG e delle elettroniche.

Fonti commerciali da consultare per il modello di hardware: `https://www.newspacesystems.com/products/sun-sensors/`, `https://www.innalabs.com/arietis-ns`, `https://www.newspacesystems.com/products/magnetometers/`. Questi dati non provengono dalle Lecture Notes; sono dati esterni di produttore e alcune parametrizzazioni rimangono **assunzioni**.

### 11.2 Requisiti e modalità operative

- **Richiesta del corso:** sensore solare assegnato, DCM assegnata, CMG assegnati, de-tumbling, slew, puntamento stabilizzato su tre assi, almeno una rivoluzione, confronto controllato/non controllato, indicatori statistici e due momenti perturbativi motivati.
- **Obiettivo proposto dal gruppo, non dimostrato:** `P95(theta_sun) <= 0.5 deg` in condizioni **illuminate e di regime**, **dopo il transitorio**; 0.1° solo eventuale obiettivo migliorativo.
- `theta_sun = acos( e3' * A_BN * sunN )` in radianti, con limitazione numerica del prodotto scalare a `[-1,1]`; convertire in gradi per report. `sunN` è dal satellite verso il Sole, `e3 = [0;0;1]`.
- **Attenzione:** minimizzare `theta_sun` controlla **due** gradi di libertà di orientamento, ma non l'angolo attorno alla direzione solare. Serve ancora la definizione di `A_ref_BN(t)` completa (ad esempio mediante una seconda direzione orbitale proiettata ortogonalmente al Sole, verificandone le singolarità) per soddisfare il puntamento a tre assi.
- Durante l'eclissi il requisito solare non si verifica con misure solari: si monitorano stima/deriva e prestazioni di riacquisizione all'uscita dall'ombra.

### 11.3 Metodo imposto/suggerito dalle fonti del corso

- `Lab8 - attitude sensors.pdf` (slide 3–7): **tipo/posizione/accuratezza → misura ideale → errori coerenti**; trasformare i vettori nel frame corretto; misalignment, `Zero-Order Hold`, rumore; per gyro separare rumore di misura e random walk del bias.
- `Lab 09 - attitude determination.pdf` (slide 3–5): misure ideali continue → reali discrete e perturbate → unità di elaborazione discreta → **assetto stimato**; confronto DCM stimata vs verità cinematica, valutazione errore e adeguatezza sensori. Il titolo della copertina riporta 'Spacecraft Attitude Dynamics', ma **il contenuto del Lab 9 è attitude sensing and determination**.
- `Lecture_notes_prof_Bernelli_part2.pdf`, sezione **Spacecraft attitude sensors** (pagine interne 1 ss.) e **Attitude determination** (pagine interne 32–36): FOV e riferimento locale del sensore, singoli vettori di riferimento, necessità di più informazioni non parallele per determinare l'orientamento completo; soluzione algebrica con due vettori e terne ortonormali, `A = S V^T`.
- **Preferenza esplicita riportata dall'utente:** il docente **sconsiglia `MATLAB Function` per implementazioni che sarebbe facile realizzare con blocchi Simulink**. Perciò usare prevalentemente `Constant`, `Matrix Multiply`, `Dot Product`, `Demux`, `Trigonometric Function`, `Gain`, `Compare To Constant`, `Switch`, `Logical Operator`, `Zero-Order Hold`, blocchi di rumore e integratori, motivando ciascuno. Gli script MATLAB restano appropriati per inizializzazioni e verifiche.

---

## 12. Implementazione MATLAB/Simulink dei cinque Sun Sensor

### 12.1 File effettivamente citati/mostrati nella conversazione

| Nome | Tipo e funzione | Stato delle evidenze |
|---|---|---|
| `SAD53_SunSensor_Coverage.m` | Script MATLAB: 4 vs 5 sensori, 50,000 direzioni, FOV, ostacolo pannelli | **Eseguito dall'utente**, output riportato nella chat; file `.m` non direttamente aperto qui |
| `SAD53_Sensors_Init.m` | Script MATLAB di parametri geometrici e cinque DCM locali | Parte del sorgente incollata dall'utente, sezione `A_SB` proposta e apparentemente utilizzata; **file finale non direttamente aperto** |
| `SAD53_SunSensor_Ideal_Test` | Modello Simulink **separato** dal progetto principale: cinque sottosistemi ideali | Screenshot e test di visibilità mostrati dall'utente; **`.slx` non fornito e non ispezionato byte per byte** |
| `SAD53_Orbit.m` e `environment.slx` | Modello Orbit/Environment/Dynamics/Kinematics già descritto nel README precedente | **Vecchie verifiche disponibili, revisione GitHub successiva della collega non ispezionata** |

**Riproducibilità:** per avviare `SAD53_SunSensor_Ideal_Test`, eseguire prima lo script `SAD53_Sensors_Init.m` in MATLAB e verificare che `Sensors.Sun.axes_B`, `Sensors.Sun.A_SB` e `Sensors.Sun.FOV_half_deg` esistano nel Workspace. Non utilizzare il vecchio campo `Sensors.Sun.A_S1B` come dipendenza del modello: è stato sostituito dalla matrice multidimensionale `A_SB`. Il blocco esterno `Sun_N` può contenere ancora espressioni dei test a 20° o 80° costruite con quel **vecchio** nome: nel test nominale usare `[0;0;1]`.

**Avvertenza per integrazione:** la versione dello script mostrata dall'utente iniziava con `clc; clear; close`. `clear` svuota il workspace e, in un progetto integrato, potrebbe eliminare `rN_ts`, `J_B` e gli altri parametri definiti dallo script orbitale. Rimuovere `clear` dagli script di inizializzazione richiamati in sequenza oppure orchestrare con uno script principale che gestisca un solo `clear` iniziale. `close` non è richiesto per generare variabili di sensori.

### 12.2 Parametri e posizioni adottati

```matlab
Sensors.Sun.model = 'AQUILA-H02';
Sensors.Sun.N = 5;
Sensors.Sun.FOV_half_deg = 70;  % deg, CONO IDEALIZZATO
az = [60 180 300];             % deg: assi dei 3 sensori laterali
n_side = [cosd(az); sind(az); zeros(1,3)];
Sensors.Sun.axes_B = [n_side, [0;0;1], [0;0;-1]]; % 3 x 5
R_bus = 0.854;                  % m, vertice esagono
H_bus = 1.85;                   % m, altezza
apothem = R_bus*cos(pi/6);
Sensors.Sun.pos_B = [apothem*n_side, [0;0;H_bus/2], [0;0;-H_bus/2]]; % 3 x 5 [m]
```

I commenti nel codice originale dell'utente su `n_side` usavano impropriamente la parola **'pannelli'**: i tre vettori sono assi dei **Sun Sensor montati sulle facce laterali del bus**, non normali dei tre pannelli fotovoltaici. Le posizioni sono assunte al centro delle tre facce laterali alternate (`z = 0`) e dei coperchi superiore/inferiore (`z = ±0.925 m`). Le coordinate numeriche osservate:

```text
axes_B (colonne SS1..SS5):
  0.5000  -1.0000   0.5000    0        0
  0.8660   0       -0.8660    0        0
  0        0        0         1       -1

pos_B [m]:
  0.3698  -0.7396   0.3698    0        0
  0.6405   0       -0.6405    0        0
  0        0        0         0.9250  -0.9250
```

**Riferimenti di ogni sensore:** per `i=1:5`, asse ottico locale `z_i = Sensors.Sun.axes_B(:,i)`, scegliere `ref = [0;0;1]` quando `abs(z_i(3)) < 0.9`, altrimenti `ref = [1;0;0]`. Poi `x_i = unit(cross(ref,z_i))`, `y_i = cross(z_i,x_i)`, `A_i = [x_i'; y_i'; z_i']`, `Sensors.Sun.A_SB(:,:,i) = A_i`. Sono DCM **Body → Sensor_i**: `s_Si = A_SB(:,:,i) * s_B`. Il frame locale ha asse ottico `+z_Si`. `A_SB` ha dimensioni **3×3×5**. Controlli raccomandati `A_i*A_i' ≈ I`, `det(A_i) ≈ +1`.

L'orientamento degli assi locali `x_Si,y_Si` è una **convenzione del modello**; un datasheet potrà richiedere una mappatura differente. **Le matrici `A_SB` non sostituiscono la DCM globale `A_BN`.**

### 12.3 Architettura Simulink isolata confermata dagli screenshot

```text
Constant Sun_N (3x1) ------┐
                           Matrix Multiply ---- s_B (3x1) ---+---- SunSensor_1
Constant A_BN (3x3) -------┘                                 +---- SunSensor_2
                                                             +---- SunSensor_3
                                                             +---- SunSensor_4
                                                             +---- SunSensor_5

Per ogni SunSensor_i:
  ingresso: s_B (3x1), versore satellite -> Sole espresso in B
  parametri interni: Axis_B(:,i), A_SB(:,:,i), FOV_half_deg
  uscite: visible_i (booleano), alpha_x_i (deg), alpha_y_i (deg)
```

Dentro ogni `SunSensor_i`, usando **blocchi standard Simulink**:

1. `Dot Product`: `c_i = n_i^T * s_B` (coseno dell'angolo fra Sole e asse ottico).
2. `Compare To Constant`, `>= cosd(Sensors.Sun.FOV_half_deg)`: visibilità **geometrica del FOV**, non ancora visibilità fisica in eclissi.
3. `Matrix Multiply`: `s_Si = A_SB(:,:,i) * s_B`, vettore solare nel frame locale.
4. `Demux` e due `Trigonometric Function (atan2)`: `alpha_x = atan2(s_Si(1), s_Si(3)) * 180/pi`; `alpha_y = atan2(s_Si(2), s_Si(3)) * 180/pi`. Sono **angoli di incidenza secondo la convenzione scelta dal gruppo**, non ancora un modello dell'interfaccia nativa AQUILA-H02.
5. `Switch` separato per ciascun angolo (`u2 >= 0.5`), governato da `visible_i`, con `0` come uscita convenzionale quando invalido. **Lo zero non è una misura: il bit `visible_i` deve sempre accompagnare gli angoli.** Il blocco `Switch` va aggiornato quando si aggiunge `sunVisible`.
6. Uscite `visible`, `alpha_x`, `alpha_y`; nello screenshot di alcune copie la terza `Outport` era etichettata **`3`**, da rinominare `alpha_y` per leggibilità se non è già stato fatto.

**Valori dei soli due Constant interni che cambiano da una copia all'altra:**

| Subsystem | Asse ottico `Constant` | DCM locale `Constant` |
|---|---|---|
| `SunSensor_1` | `Sensors.Sun.axes_B(:,1)` | `Sensors.Sun.A_SB(:,:,1)` |
| `SunSensor_2` | `Sensors.Sun.axes_B(:,2)` | `Sensors.Sun.A_SB(:,:,2)` |
| `SunSensor_3` | `Sensors.Sun.axes_B(:,3)` | `Sensors.Sun.A_SB(:,:,3)` |
| `SunSensor_4` | `Sensors.Sun.axes_B(:,4)` | `Sensors.Sun.A_SB(:,:,4)` |
| `SunSensor_5` | `Sensors.Sun.axes_B(:,5)` | `Sensors.Sun.A_SB(:,:,5)` |

**Perché un solo `Matrix Multiply` esterno:** `s_B=A_BN*sunN` è **comune a tutti e cinque i sensori**, mentre FOV e misure locali dipendono da `A_SiB`. Non creare cinque cinematiche indipendenti.

### 12.4 Limite intenzionale del modello attuale

L'architettura modellata è ancora **ideale, statica nei test e separata dal Simulink condiviso**: `Sun_N` e `A_BN` sono `Constant` per verificare i blocchi. Mancano: (i) `sunVisible` come ingresso temporale di eclissi; (ii) esecuzione con `sunN(t)` e `A_BN(t)` dinamiche; (iii) zero-order hold e rumore/misalignment/quantizzazione; (iv) occultamenti di bus/pannelli **dentro** Simulink (la verifica geometrica è stata svolta solo nello script MATLAB esterno); (v) selezione/fusione dei sensori disponibili; (vi) magnetometro/gyro, TRIAD, controllo.

---

## 13. Test dei Sun Sensor, risultati e limiti di validità

### 13.1 Test MATLAB di copertura 4 vs 5

**Condizione:** `Ntest=50000` direzioni solari uniformemente campionate mediante sequenza quasi-uniforme su sfera, ipotesi di FOV conico di semiapertura `70°`.

| Quantità | Configurazione 4 (tetraedrica) | Configurazione 5 (3 laterali + ±z_B) |
|---|---:|---:|
| Copertura numerica delle direzioni campionate | **99.98600%** | **100.00000%** |
| Peggior angolo fra direzione campionata e sensore più vicino | **70.345°** | **63.321°** (laterali 60°,180°,300°) |
| Massimo angolare teorico della geometria ideale | **70.5288°** | **≈63.435°** |
| FOV modellato | 70° | 70° |

Una precedente configurazione con azimut laterali `[0 120 240]` dava anch'essa `100%`, peggior angolo campionato `63.352°`. Il cambiamento a `[60 180 300]` serve a **collocare i sensori su facce alternate rispetto alle direzioni radiali dei pannelli**, **non** a migliorare teoricamente la copertura: la variazione di 0.031° è un effetto del campionamento.

- 4 sensori: non coprono l'intera sfera con semiapertura 70°, essendo `70.5288° > 70°`; il campionamento potrebbe **non** toccare tutte le piccole regioni scoperte.
- 5 sensori: margine teorico ideale `70° − 63.435° ≈ 6.565°`; copertura completa nel **modello geometrico**, non dimostrazione della copertura dell'hardware reale.

**Test di intersezione dei raggi con tre pannelli**, rettangoli sottili coplanari, raggio e larghezza dai parametri del bus/pannelli. Output osservato:

```text
PANEL OBSTRUCTION TEST
Coverage before: 100.00000 %
Coverage after:  100.00000 %
Directions lost: 0 / 50000
Sensor 1: 40 rays obstructed
Sensor 2: 42 rays obstructed
Sensor 3: 41 rays obstructed
Sensor 4: 0 rays obstructed
Sensor 5: 0 rays obstructed
```

**Limiti:** non è stata effettuata una verifica ottica dettagliata del FOV AQUILA-H02; i pannelli sono senza spessore, senza staffe/ombrandamenti multipli, e **il test non esegue intersezioni generali con tutte le superfici del bus**. Il test sui 50,000 campioni non è prova matematica di tutti i casi possibili. Il test *non simula* una vera traiettoria orbitale o un slew.

### 13.2 Test Simulink del sensore SS1 (riportati dall'utente)

| Test | Ingresso | Output osservato/atteso | Esito |
|---|---|---|---|
| Perfetto allineamento SS1 | `sunN = axes_B(:,1)`, `A_BN=eye(3)` | `s_S1 ≈ [5.551e-17;0;1]`; `alpha_x ≈ 3.181e-15°`, `alpha_y=0°`, `visible=1` | **Superato** |
| Incidenza nel piano `x_S1-z_S1` | `sunN = A_SB(:,:,1)' * [sind(20);0;cosd(20)]` | `alpha_x=20°`, `alpha_y=0°`, `visible=1`, `alpha_x_valid=20°` | **Superato** |
| Fuori FOV | `sunN = A_SB(:,:,1)' * [sind(80);0;cosd(80)]` | `alpha_x=80°` matematico, `visible=0`, `alpha_x_valid=0°` convenzionale | **Superato** |
| Visibilità delle 5 unità | `sunN=[0;0;1]`, `A_BN=eye(3)` | **`[visible_1,...,visible_5] = [0,0,0,1,0]`** | **Superato**, dichiarato dall'utente il 23/11 |

Gli esempi a 20° e 80° sono riportati qui usando il **nuovo** nome `A_SB(:,:,1)`; quando furono lanciati per la prima volta la costante MATLAB utilizzava ancora `A_S1B`. L'orientamento è equivalente. Nella fase di passaggio al nuovo script si è verificato l'errore `Unrecognized field name 'A_S1B'` nel blocco esterno **`Sun_N`**; è stato risolto reimpostando `Sun_N=[0;0;1]`. Questo errore non proveniva dalla DCM in `SunSensor_1`.

**Cosa NON risulta verificato:** valori angolari di SS2–SS5 con Sole inclinato, funzionamento in eclissi, output reali discretizzati, prestazioni TRIAD o accuratezza del puntamento 0.5°. I test dipendono da screenshot/output riferiti dall'utente, non da un audit del file `.slx` finale.

---

## 14. Attitude determination, integrazione e problemi aperti

### 14.1 Algoritmo e vincoli di osservabilità

**Baseline d'implementazione pianificata:** prima **TRIAD**, poi propagazione con gyro e, se richiesta dalle prestazioni, un osservatore complementare con correzione del bias. **Non sono ancora stati implementati**. La formula delle terne algebriche delle Lecture Notes, parte 2, sezione Attitude determination (p. interna 34 ss.): date due direzioni non parallele misurate nel body `p,q` e due corrispondenti direzioni inerziali `a,b`, si costruiscono terne ortonormali `S` e `V` e si ottiene `A_BN = S V'`.

Per il progetto si proporranno `p = sunB_meas`, `q = B_B_meas/||B_B_meas||`, `a = sunN`, `b = B_N/||B_N||`. **Il magnetometro senza un modello coerente del campo terrestre di riferimento `B_N` non basta**; durante l'eclissi manca `p` e non si può applicare TRIAD istantaneo Sole+campo. Un solo vettore magnetico non determina da solo tutte le tre rotazioni istantanee. La propagazione gyro e l'eventuale filtro devono essere trattati separatamente. Quando i due riferimenti sono quasi paralleli, l'algoritmo è mal condizionato.

**Non usare la DCM vera `A_BN` come ingresso del determinatore**: la DCM vera è lecita solo nel *generatore delle misure sensoriali* e per confronto a posteriori con la stima. I controllori devono usare le misure/stime e non la verità di simulazione.

### 14.2 Dipendenze dalla versione aggiornata del modello dei colleghi

La collega ha riferito di aver aggiornato sul GitHub del gruppo `SAD53_Orbit.m` e il Simulink comune, includendo o rivedendo cinematica, dinamica e momenti perturbativi. **Non sono stati aperti direttamente i file aggiornati**. Prima di collegare i sensori al modello principale occorre **un audit limitato ma tassativo** su:

- Verso e validità della DCM: `s_B = A_BN * s_N`, non `A_NB*s_N`.
- `omega_B` in **rad/s**, con frame e verso di rotazione coerenti con `dA/dt = -[omega_B]x*A_BN`.
- `rN_ts` / `vN_ts` in **km e km/s**, tempi/orbite coerenti; vettori del Sole `sunN` **unitari**, corretti nella direzione satellite→Sole.
- Segnale `sunVisible`: **1 in luce, 0 in eclissi**, sincronizzato con `sunN` e `rN`.
- Campo `B_N`: frame, modello, unità **Tesla** (o conversioni esplicite da nT) e coerenza con l'eventuale Magnetic Torque.
- `J_B`, frame di tutti i momenti ambientali, equazioni di Eulero, condizioni iniziali, solver/tempi di campionamento.
- Revisione SRP, drag e magnetic torque: termini **non automaticamente validati**, anche se i blocchi sono già presenti sul GitHub.

**Decisione di workflow:** i test isolati dei sensori sono indipendenti dalle modifiche del modello comune; **l'integrazione dei sensori e qualsiasi verifica closed-loop devono usare una baseline condivisa, unica e controllata**.

### 14.3 Altre questioni aperte

1. Verificare il **FOV effettivo** AQUILA-H02, la definizione dei suoi due angoli e la possibilità meccanica di montaggio; modellare eventuali occultamenti effettivi nel Simulink se il loro effetto è importante.
2. Validare datasheet effettivi, sampling time e conversione specifiche di accuratezza/ARW/RRW/bias in parametri discreti; verificare l'interfaccia ARIETIS-NS.
3. Definire il **riferimento completo a tre assi** `A_ref_BN(t)` evitando singolarità e documentando il requisito solare `P95 <= 0.5 deg` come **proposto**.
4. Modellare campo magnetico inerziale coerente con orbita, contaminazioni magnetiche e calibrazione PEGASUS.
5. Scegliere come gestire temporanee indisponibilità, misure non valide, riacquisizione, stima bias durante eclissi, e condizionamento TRIAD.
6. Audit del codice aggiornato GitHub, modellazione/validazione dei due momenti perturbativi scelti, integrazione del cluster CMG e controller.
7. Aggiornare il PDF missione v1.0 (Pléiades/nadir/Star Tracker) come **attività documentale distinta**; non usare il vecchio PDF come baseline attuale.
8. Verificare codice `.m` e file `.slx` reali salvati, inclusi nomi delle `Outport`, prima di considerarli revisionati riga-per-riga.

---

## 15. Punto esatto di ripartenza — nuova conversazione

### Stato al termine della chat del 23 novembre 2026

**ULTIMA ATTIVITÀ VALIDATA:** modello isolato `SAD53_SunSensor_Ideal_Test`, cinque unità `SunSensor_1`…`SunSensor_5`, tutte alimentate dallo stesso `s_B=A_BN*sunN`. Con `Sun_N=[0;0;1]`, `A_BN=eye(3)` e `SAD53_Sensors_Init.m` eseguito, visibilità **`0,0,0,1,0`** osservata. La verifica non riguarda ancora l'eclissi.

**PROSSIMA ATTIVITÀ IMMEDIATA — Lab 8, introduzione della validità in eclissi** (evitare di chiamarla automaticamente *glitch*):

1. Aprire `SAD53_SunSensor_Ideal_Test` e mantenere `Sun_N` e `A_BN` come ingressi di test **Costanti**. Verificare che lo script `SAD53_Sensors_Init.m` sia stato eseguito, che esistano `Sensors.Sun.A_SB(:,:,1:5)` e che non restino vecchi riferimenti al campo `A_S1B`.
2. Nel solo `SunSensor_1`, **aggiungere un ingresso** `sunVisible` (1 luce, 0 eclissi); nel modello isolato pilotarlo temporaneamente con un `Constant` esterno, inizialmente `1`, poi `0`. Il segnale reale dell'Environment verrà collegato **dopo** l'audit del Simulink comune.
3. Con un blocco **`Logical Operator` = AND**, combinare `visible_FOV` e `sunVisible`: `valid_SS1 = visible_FOV && sunVisible`. Questo **nuovo** segnale deve controllare **entrambi gli Switch** degli angoli e andare alla `Outport visible` (che significa ora `valid`, non solo FOV).
4. **Due test obbligatori**: `Sun_N=[0;0;1]`, `A_BN=eye(3)`, `sunVisible=1` ⇒ SS4 `valid=1`, gli altri `0`; `sunVisible=0` ⇒ tutti `valid=0`, gli angoli validi devono essere ignorabili/azzerati convenzionalmente.
5. Solo dopo il controllo su SS1, propagare il nuovo Inport e la logica AND a SS2–SS5, riutilizzando **lo stesso** `sunVisible`; fare un test di illuminazione e uno d'eclissi per tutte le uscite di validità. Se comodo, aggiornare tutte le copie tramite duplicazione della prima corretta, **ripristinando i Constant di orientamento del sensore `i`**.
6. Successivo blocco: **campionamento discreto**, usando `Zero-Order Hold` e sample time coerenti con i sensori (valori da verificare), poi **errore angolare** con rumore, bias/misalignment se necessari, test nominale e fuori FOV; non introdurre un filtro complesso in questa fase.
7. Prima dell'integrazione globale, audit delle modifiche dei colleghi su `SAD53_Orbit.m` e `.slx` e allineamento unità/frame/port interfaces.
8. Successivamente: misura ideal/reale gyro e magnetometro, TRIAD e confronto `Ahat_BN` vs `A_BN`; poi CMG, controllo e statistiche di puntamento.

**Regola di lavoro nella nuova chat:** procedure a **blocchi brevi e coerenti**, linguaggio chiaro con significato fisico delle equazioni, spiegazione dei blocchi Simulink, **senza `MATLAB Function`** se sostituibili con blocchi standard; non introdurre cinque cambi simultanei senza almeno un controllo intermedio. Usare Lecture Notes Bernelli come fonte teorica e Lab 8/9 come sequenza pratica.

**Cosa allegare idealmente alla nuova chat** (non sono file effettivamente inclusi in questo documento): `SAD53_Sensors_Init.m` salvato, `SAD53_SunSensor_Coverage.m`, `SAD53_SunSensor_Ideal_Test.slx` e, prima dell'integrazione, `SAD53_Orbit.m` e il modello GitHub comune. Le immagini nella vecchia chat dimostrano i passaggi fatti, ma non sostituiscono l'audit dei file finali.

---

## 16. Cronologia delle decisioni e registro delle fonti

### 16.1 Cronologia sintetica delle revisioni

| Quando | Decisione/evento | Stato e implicazione |
|---|---|---|
| Prima di novembre 2026 | Missione imaging/nadir *Pléiades-inspired*, inclusi 3 Star Tracker, alcuni parametri originali e scenari orientati al nadir | **Storico superato**; vedere PDF v1.0, non reintrodurre queste scelte silenziosamente |
| 8 novembre 2026 | README operativo Orbit–Dynamics–Kinematics–Environment, perturbazioni GG verificate; SRP/drag/magnetico in esame | Baseline precedente **preservata**, da revisionare quando si ricevono i file GitHub aggiornati |
| Novembre 2026 | Scelta del dimostratore **Sun-pointing** con `+z_B` verso il Sole, requisito di progetto `P95(theta_sun)<=0.5°` in luce/regime | Decisione missione + requisito **proposto** non ancora verificato in closed-loop |
| Novembre 2026 | Suite **AQUILA-H02, ARIETIS-NS, PEGASUS-30K**, senza Star Tracker e senza Earth Sensor | Baseline hardware modellistica; dati specifici dei datasheet/qualifiche da confermare |
| 23 novembre 2026 | Confronto MATLAB 4 vs 5 unità: 99.986% vs 100%; verifica occultamenti pannelli con 5: 0/50,000 direzioni completamente perse | **Cinque Sun Sensor** scelti come baseline geometrica idealizzata |
| 23 novembre 2026 | Modello Simulink di SS1: allineamento, test 20° e 80°, FOV e Switch | Verificati con screenshot e output utente; matrice locale e angoli funzionanti nel modello ideale |
| 23 novembre 2026 | Da singolo SS1 a cinque sottosistemi; verifica globale `0,0,0,1,0` | **Ultimo test superato** prima dell'integrazione eclissi |
| 23 novembre 2026 | Revisione di `README.md` come documento di trasferimento e continuità | Documento aggiornato; **non dimostra** l'ispezione dei `.m/.slx` locali o del GitHub dei colleghi |

### 16.2 Evidenze e grado di certezza

- **[ASSEGNAZIONE CORSO]:** `00 - Instructions for projects.pdf` (requisiti, consegna del 7 gennaio 2027, report massimo 20 pagine oltre copertina/indice). Non attribuire al professore scelte libere del gruppo come **precisione 0.5°**, numero di Sun Sensor o missione Sun-pointing.
- **[LECTURE NOTES]:** `Lecture_notes_prof_Bernelli_part1.pdf`, `Lecture_notes_prof_Bernelli_part2.pdf`, `Lecture_notes_prof_Bernelli_part3.pdf`. Parte 2: Sun Sensor e geometria locale, gyro, algebraic attitude determination; per formule avanzate consultare le note direttamente senza affidarsi a questo README come sostituto.
- **[LABORATORI]:** `Lab8 - attitude sensors.pdf`, `Lab 09 - attitude determination.pdf`, `03 - Euler equations.pdf`, `06 - Kinematics.pdf`, `07 - LVLH stability and gravity gradient.pdf`, `08 - Magnetic Torque.pdf`, `09 - Solar Radiation Pressure and Atmospheric Drag.pdf`, `10 - sensors.pdf`.
- **[MODELLO PRECEDENTE]:** `README.md` alla revisione 8/11/2026, contenuti Orbit–Dynamics–Kinematics–Environment; dati/risultati già documentati ma **non ricalcolati** in questa revisione.
- **[CONVERSAZIONE/SCHERMATE]:** codice `SAD53_Sensors_Init.m` incollato dall'utente, output MATLAB su visibilità e panel obstruction, screenshot Simulink di conversione DCM, angoli, gating e cinque sottosistemi; ultimo esito di visibilità riportato esplicitamente dall'utente.
- **[DOCUMENTO STORICO]:** `Specifiche_Missione_Satellite_SAD_Gruppo53.pdf`, **non** aggiornato al Sun-pointing, ancora utile per ricostruire i cambi di missione e i rischi di incoerenza.
- **[CONTESTO NON DISPONIBILE]:** il testo integrale di altre conversazioni precedenti non è stato recuperato in questo documento; esistono soltanto le parti già riportate nell'originario README o nella cronologia corrente. Il codice finale sul computer dell'utente e i commit GitHub dei colleghi **non** sono stati esaminati direttamente. Queste lacune devono restare esplicite, non colmate con supposizioni.

**Politica di versione e modifica:** mantenere `README.md` come fonte principale **per lo stato corrente**, aggiornandolo a ogni checkpoint che cambia la baseline. Il trasferimento dei laboratori precedenti resta in `SAD_Trasferimento_conoscenze_laboratori.md`. Quando si conclude l'audit del GitHub e si aggiornano i parametri nel modello condiviso, aggiornare anche questo documento. Il file storico PDF della missione si aggiornerà separatamente, conservando una copia della vecchia baseline per tracciabilità.
