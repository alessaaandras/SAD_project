# SAD-53 — Spacecraft Attitude Dynamics & Control

**Politecnico di Milano · Gruppo 53 · Documento operativo e passaggio di consegne**  
**Revisione 3.0 — 29 novembre 2026** · Baseline Orbit–Dynamics–Kinematics–Environment preservata dalla rev. 2.0; **Leonardo S3: modello rappresentativo SS1 ideale e reale validato in banco di prova isolato. SS2–SS5 preliminari. ADCS integrato non ancora validato.**

> **Scopo:** documento di continuità del progetto, riferimento per il gruppo e per le nuove conversazioni. La revisione 3.0 consolida il lavoro sui Sun Sensor; non aggiorna né convalida i rami ambientali dei colleghi. Distingue sorgenti ispezionati, risultati di simulazione riportati dall'utente, verifiche indipendenti e attività ancora aperte. Le ultime modifiche locali (logging, script, nome e annotazioni del testbench) sono riferite dall'utente e non ancora riesaminate sui file finali.

## Stato rapido — checkpoint del 29/11/2026

**Missione:** dimostratore Sun-pointing (`+z_B` verso il Sole); `P95(theta_sun) <= 0.5°` è un requisito proposto, non una prestazione dimostrata. Baseline sensoriale: **5× Leonardo S3**, 1× ARIETIS-NS, 1× PEGASUS-30K; niente Star Tracker. Il passaggio da AQUILA-H02 a Leonardo S3 è una scelta di progetto da condividere con il gruppo.

**Checkpoint:** SS1 dispone di FOV rettangolare idealizzato 128° × 128°, eclissi, ZOH a 10 Hz e rumore gaussiano additivo per canale (`sigma = 0.01 deg`). Copertura geometrica delle cinque unità: 50.000/50.000 direzioni campionate, anche dopo il test dei pannelli. Test SS1 di FOV, campionamento, rumore ed azzeramento in eclissi superati secondo gli output utente. SS2–SS5 mantengono il FOV conico conservativo e l'elettronica senza rumore; non considerarli cinque modelli reali validati.

**Ripartenza (§15):** condividere con i colleghi il testbench e i parametri MATLAB, discutere l'estensione a SS2–SS5 e preparare la bozza di relazione. Non iniziare Attitude Determination prima di questa discussione e del completamento dei sensori da parte del gruppo. La pubblicazione su GitHub e la bozza Overleaf non sono ancora effettuate.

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

| Componente | Stato documentato (baseline ambientale precedente; sensori aggiornati al 29/11) | Evidenza / cosa manca |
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
| **Sun Sensor (5 Leonardo S3 previsti)** | **SS1 ideale/reale validato in test isolato; SS2–SS5 preliminari** | FOV rettangolare, eclissi, 10 Hz, rumore e verifica statistica SS1; copertura delle cinque unità verificata nel modello geometrico. Integrazione e uniformazione SS2–SS5 aperte; §§11–15 |
| Gyro e magnetometro | **Hardware di riferimento selezionato; implementazione affidata ai colleghi, stato non verificato** | ARIETIS-NS e PEGASUS-30K; acquisire i file e concordare le interfacce |
| Attitude determination | **TRIAD scelto come prima implementazione, non codificato** | Proposta di propagazione gyro e stima del bias da valutare dopo TRIAD |
| CMG e controllo | **Da sviluppare** | Attuatori CMG assegnati; architettura di dettaglio e controllori non verificati |

> **Stato dei rami paralleli:** il modello **isolato** dei Sun Sensor è stato sviluppato e sottoposto a revisione statica nella versione precedente al consolidamento finale; ciò **non** convalida né integra automaticamente la SRP, il drag, il momento magnetico o la versione del modello condiviso aggiornata dalla collega. Il vecchio Lab 7 descriveva **6 facce del corpo + 4 facce di pannelli**, con geometria e inerzia differenti: la SRP di SAD-53 richiede ancora un adeguamento esplicito.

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
| `SAD53_Sensors_Init.m` | Parametri, posizioni, DCM e rumore Leonardo S3 |
| `SAD53_SunSensor_Testbench.slx` | Banco di prova isolato (nome finale riferito dall’utente) |
| `Validation/*.m` | Script di verifica Sun Sensor; elenco e istruzioni §§12–13 |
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
5. **Condividere il testbench Leonardo S3** e concordare con il gruppo la replica di SS1 sugli altri sensori; acquisire i modelli gyro/magnetometro dei colleghi. Attitude determination, CMG e controllo rimangono attività successive, non svolte in questa revisione.

---

## 10. Riferimenti

**Materiale del corso:**

- *00 - Instructions for projects.pdf* — requisiti e scadenza ufficiale.
- Bernelli, *Lecture Notes*, parti 1–3 — dinamica, cinematica, perturbazioni, determinazione e controllo.
- *03 - Euler equations.pdf*, *06 - Kinematics.pdf*, *07 - LVLH stability and gravity gradient.pdf*, *08 - Magnetic Torque.pdf*, *09 - Solar Radiation Pressure and Atmospheric Drag.pdf*.
- Modelli sviluppati nei laboratori, in particolare `lab7_task3_model.slx`.

**Documentazione interna:** *Specifiche_Missione_Satellite_SAD_Gruppo53.pdf*, baseline v1.0 del 3 novembre 2026 — **documento storico**, non fonte definitiva per i successivi aggiornamenti di massa, inerzia e obiettivo di puntamento.

---

**Sintesi operativa al 29/11/2026:** la baseline Orbit–Dynamics–Kinematics–Gravity Gradient rimane quella già documentata, senza nuovo audit dei file dei colleghi. Il modello rappresentativo SS1 è validato in isolamento. Restano la condivisione, le decisioni sui cinque sensori e l'integrazione futura; in parallelo restano aperti l'audit ambientale e la selezione dei due perturbatori.

---

## 11. Sensori — architettura e hardware selezionati

### 11.1 Scelta della suite sensoriale

| Famiglia | Hardware di riferimento | Quantità prevista | Stato |
|---|---|---:|---|
| Sun Sensor digitale | **Leonardo S3 (Smart Sun Sensor)** | 5 | SS1 rappresentativo validato; altri quattro preliminari |
| Giroscopio triassiale | InnaLabs ARIETIS-NS | 1 | Sviluppo affidato ai colleghi; stato dei file non verificato |
| Magnetometro triassiale | NewSpace Systems PEGASUS-30K | 1 | Sviluppo affidato ai colleghi; stato dei file non verificato |

Nessuno Star Tracker o Earth Horizon Sensor nella baseline attuale. Il sensore solare è assegnato dal corso; il numero di unità, l'hardware commerciale e la missione Sun-pointing sono scelte progettuali, non prescrizioni del docente. SS4 (asse `+z_B`) è il sensore nominale durante il puntamento solare; SS1–SS3 e SS5 consentono acquisizione/riacquisizione da assetti differenti. Cinque unità osservano lo stesso vettore fisico, non cinque riferimenti inerziali indipendenti. In eclissi non vi sono misure solari disponibili.

### 11.2 Passaggio da AQUILA-H02 a Leonardo S3

La scelta del Leonardo è motivata dalla maggiore accuratezza angolare dichiarata e dalla frequenza di aggiornamento. Il confronto non implica una verifica di prestazioni in closed loop né una qualificazione di volo.

| Specifica | Leonardo S3 | AQUILA-H02 (alternativa storica) |
|---|---|---|
| FOV dichiarato | 128° × 128°, ridimensionabile | ≤140° |
| Refresh rate | 10 Hz | ≤5 Hz |
| Accuratezza | <0.02° (2σ) | ≤0.2° RMS @120°; ≤0.4° RMS @140° |
| Risoluzione | <0.005° | Non confrontata |
| Massa/unità | <330 g | <37 g |
| Potenza/unità | <700 mW con alimentazione preregolata; <1 W a 50 V | <35 mA a 5 V (175 mW come stima cautelativa dal limite di corrente) |

Fonti: Leonardo, *S3 Smart Sun Sensor*, MM07948 1-17 (2017), p. 2, file `4S3_Smart_Sun_Sensor_LQ_mm07948_.pdf`; NewSpace Systems, *AQUILA Sun Sensors*, versione 26.08 (2025), p. 2, file `Aquila-Sun-Sensors-260825.pdf`. I valori di accuratezza usano convenzioni statistiche diverse e non sono direttamente equivalenti. L'AQUILA è mantenuto come storico, non come hardware corrente.

Il Leonardo è un sensore digitale a due assi, con detector APS, elettronica ASIC, misura del baricentro dell'energia incidente e interfaccia RS-422; dispone di un'indicazione di presenza solare. Cinque S3 comportano massa dichiarata complessiva <1.65 kg e potenza <3.5 W con alimentazione preregolata (<5 W a 50 V). Questi sono limiti di budget, non variazioni da aggiungere automaticamente alla massa del bus equivalente; verificare con il gruppo il budget finale.

**Riserva hardware:** il datasheet 2017 dichiara altitudine 3.000–40.000 km ma riporta heritage ISS e GOCE (LEO). La compatibilità specifica con la quota di 694 km e il montaggio non sono certificati in questo lavoro. La definizione esatta degli angoli forniti dall'interfaccia e la mappa ottica reale devono essere confermate se necessarie. Il modello usa una convenzione geometrica esplicita, non un'emulazione dell'interfaccia elettronica proprietaria.

Per gyro e magnetometro restano i riferimenti della rev. 2.0, non convalidati in questa revisione: ARIETIS-NS, range indicativo ±12°/s, ARW ≤0.005°/√h, stabilità bias in-run ≤0.1°/h (verificare specifica e uscita incrementale/velocità); PEGASUS-30K, verificare range, risoluzione, contaminazioni magnetiche e modello di riferimento. Fonti da verificare dai colleghi: `https://www.innalabs.com/arietis-ns`, `https://www.newspacesystems.com/products/magnetometers/`.

### 11.3 Requisiti e riferimenti del corso

- Lab 8, slide 3–7: definizione tipo/posizione/accuratezza, misura ideale, errori coerenti, campionamento discreto e confronto ideale/reale. Considerare disallineamento ed effetti specifici se applicabili. La misura dovrà essere disponibile nel body frame per l'elaborazione d'assetto.
- Lab 9, slide 3–5: sensori ideali continui e reali discreti/perturbati, poi CPU e assetto stimato. Il presente lavoro si ferma al modello del Sun Sensor, non all'algoritmo di determinazione.
- Bernelli, Lecture Notes parte 2, *Spacecraft attitude sensors* (pagine interne 1 ss.) e *Attitude determination* (32–36): riferimenti locali, geometria dei sensori, osservabilità e determinazione con direzioni non parallele.
- Preferenza didattica riferita dall'utente: usare blocchi standard Simulink ove possibile anziché `MATLAB Function`.

L'errore di Sun-pointing proposto è `theta_sun = acosd(clamp(e3' * A_BN * sunN,-1,1))`, con `e3=[0;0;1]`, in luce e a regime. È una metrica di allineamento di un asse, non la misura di un assetto completo su tre assi. Il requisito P95 ≤0.5° è ancora da dimostrare nel modello integrato.

---

## 12. Implementazione MATLAB/Simulink dei cinque Sun Sensor

### 12.1 File e organizzazione locale

```text
<cartella progetto>/
  SAD53_Sensors_Init.m
  SAD53_SunSensor_Testbench.slx
  README.md
  Validation/
    SAD53_SunSensor_Coverage_leonardo.m
    SAD53_SunSensor_FOV_Test.m
    SAD53_SunSensor_Sampling_Test.m
    SAD53_SunSensor_Noise_Test.m
  Archive/AQUILA_H02/
    SAD53_AQUILA_Coverage.m
    SAD53_AQUILA_Ideal_Test.slx
```

I file Orbit/Environment/Inertia e gli altri rami rimangono nella struttura del progetto esistente. La struttura sopra è quella locale concordata, non una verifica dei percorsi GitHub. Per riprodurre il testbench occorrono **sia `.slx` sia `SAD53_Sensors_Init.m`** e lo script di test selezionato, che fornisce i segnali del banco di prova. Conservare anche gli script Validation per riproducibilità; non versionare `slprj`, `*.slxc`, `*.autosave` o risultati temporanei. L'archivio AQUILA non è necessario al modello attuale e può non essere eseguibile con l'init Leonardo.

Il modello precedentemente revisionato si chiamava `SAD53_SunSensor_Ideal_Test.slx`; il nome finale `SAD53_SunSensor_Testbench.slx` e il corrispondente comando `sim` nello script Noise Test sono modifiche locali confermate dall'utente. L'init non contiene più `clc; clear; close` secondo la conferma utente: evitare di cancellare le variabili degli altri sottosistemi. Rimane da controllare l'eventuale collisione di variabili comuni nel Workspace quando si integreranno i rami.

### 12.2 Geometria e riferimenti

Frame `N` inerziale, `B` solidale al corpo, `S_i` solidale al sensore i con asse ottico locale `+z`. `sunN` è il versore satellite→Sole, non il verso di propagazione della luce. `A_BN` trasforma componenti N→B; `A_SB(:,:,i)` trasforma B→S_i.

Tre unità sulle facce laterali alternate del prisma esagonale (azimut 60°, 180°, 300°), due sui coperchi ±z. Raggio ai vertici 0.854 m, altezza 1.85 m, apotema `R_bus*cos(pi/6)`. Le posizioni sono riferite al **centro geometrico** del bus, non al centro di massa. I vettori `n_side` rappresentano gli assi dei sensori laterali, non le normali dei pannelli fotovoltaici.

```matlab
az = [60 180 300];
n_side = [cosd(az); sind(az); zeros(1,3)];
Sensors.Sun.axes_B = [n_side, [0;0;1], [0;0;-1]];
apothem = 0.854*cos(pi/6);
Sensors.Sun.pos_B = [apothem*n_side, [0;0;0.925], [0;0;-0.925]];
```

| Unità | Asse ottico in B | Posizione nominale [m] |
|---|---|---|
| SS1 | (0.5, 0.8660, 0) | (0.3698, 0.6405, 0) |
| SS2 | (-1, 0, 0) | (-0.7396, 0, 0) |
| SS3 | (0.5, -0.8660, 0) | (0.3698, -0.6405, 0) |
| SS4 | (0, 0, 1) | (0, 0, 0.925) |
| SS5 | (0, 0, -1) | (0, 0, -0.925) |

Per ciascuna unità: `z_i = axes_B(:,i)`; `ref=[0;0;1]` per i laterali, `ref=[1;0;0]` per gli assiali (nel codice condizione `abs(z_i(3))<0.9`). Si costruisce una terna destrorsa: `x_i = cross(ref,z_i)/norm(cross(ref,z_i))`, `y_i = cross(z_i,x_i)`, `A_i=[x_i';y_i';z_i']`. `A_SB` è 3×3×5; assert su ortogonalità e determinante +1 con tolleranza 1e-12. L'orientamento x/y locale è una scelta modellistica e condiziona il FOV rettangolare.

### 12.3 Modello ideale SS1

$$
\hat s_B=A_{B/N}\hat s_N,\qquad \hat s_{S_i}=A_{S_i/B}\hat s_B.
$$

La trasformazione globale viene calcolata una sola volta. Il vettore locale ha componenti `(s_x,s_y,s_z)`; gli angoli proiettati nei piani xz e yz sono:

$$
\alpha_x=\operatorname{atan2}(s_x,s_z)\,180/\pi,\qquad
\alpha_y=\operatorname{atan2}(s_y,s_z)\,180/\pi.
$$

Non sono angoli di Eulero né coordinate sferiche standard. Per la convenzione adottata e il semispazio anteriore, il FOV vale:

```text
visible_FOV = (abs(alpha_x)<=64) AND (abs(alpha_y)<=64) AND (s_z>0)
valid_ideal = visible_FOV AND sunVisible
```

FOV 128°×128° rappresentato come rettangolo nelle coordinate angolari proiettate. Il cono inscritto ha semiapertura 64° e non coincide con tutto il FOV rettangolare: le direzioni diagonali possono superare 64° di angolo rispetto all'asse ottico. `Sensors.Sun.FOV_half_deg = 64` resta per il riferimento conservativo e per i quattro sottosistemi preliminari.

Due Switch passano gli angoli geometrici quando `valid_ideal=1`, altrimenti restituiscono zero per convenzione. **Zero non significa misura valida:** il flag deve sempre accompagnare gli angoli. `sunVisible=1` in luce, `0` in eclissi. Nel banco di prova è imposto con Step o Constant; nell'ADCS sarà fornito da Environment. Non annullare il versore solare vero in eclissi.

Blocchi SS1: Constant DCM, Matrix Multiply, Demux, due `atan2`, Gain `180/pi`, due Abs dopo i Gain, due Compare To Constant `<=` e un confronto `s_z>0`, AND3 per FOV, AND2 per luce, due Switch e Constant 0. Le tre porte, nell'ordine, sono validità, alpha_x e alpha_y.

### 12.4 Elettronica e rumore SS1

Parametri nell'init (nomi effettivi):

```matlab
Sensors.Sun.model = 'Leonardo S3';
Sensors.Sun.N = 5;
Sensors.Sun.FOV_half_x_deg = 64;
Sensors.Sun.FOV_half_y_deg = 64;
Sensors.Sun.FOV_half_deg = 64;
Sensors.Sun.fs_Hz = 10;
Sensors.Sun.Ts = 1/Sensors.Sun.fs_Hz;
Sensors.Sun.accuracy_2sigma_deg = 0.02;
Sensors.Sun.resolution_deg = 0.005;
Sensors.Sun.noise_mean_deg = 0;
Sensors.Sun.noise_sigma_deg = Sensors.Sun.accuracy_2sigma_deg/2;
Sensors.Sun.noise_var_deg2 = Sensors.Sun.noise_sigma_deg^2;
Sensors.Sun.noise_seed = reshape(101:110,2,5);
```

Il datasheet indica un limite di accuratezza <0.02° a 2σ, senza specificare chiaramente ripartizione per asse, bias o distribuzione degli errori. Si assume a scopo di simulazione **rumore bianco gaussiano additivo, indipendente per canale e per campione, a media nulla, con σ=0.01° per asse e varianza 1e-4 deg²**. Non si tratta di una caratterizzazione sperimentale dell'hardware. La risoluzione <0.005° viene registrata, ma non modellata come quantizzazione separata; bias, misalignment, errori di guadagno, ritardo di elaborazione e dipendenza termica/FOV non sono separatamente modellati. Evitare il doppio conteggio degli errori già inclusi nell'accuratezza complessiva.

Tre Zero-Order Hold campionano validità e angoli a Ts=0.1 s. I blocchi Random Number usano lo stesso Ts e la varianza (non sigma), seed 101 e 102 per SS1. Per ogni asse:

$$
\alpha_{m}[k]=\begin{cases}\alpha_{id}[k]+n[k] & valid[k]=1\\0 & valid[k]=0.\end{cases}
$$

Gli Switch a valle dei Sum sono controllati dal flag **campionato**; così il rumore non genera misure apparenti quando il sensore è invalido. L'uscita si mantiene tra due acquisizioni. Non si perturba il bit di validità; non si ricontrolla il FOV sugli angoli rumorosi.

```text
Sun_N, A_BN -> s_B -> SunSensor_i -> Electronics_i
                       ^              |
                       sunVisible     +--> [valid_sampled, alpha_x_meas, alpha_y_meas]

Electronics_1:
  valid_ideal   -> ZOH -----------------------> valid_sampled
  alpha_x_ideal -> ZOH -> Sum(+n_x) -> Switch -> SS1_alpha_x_measure
  alpha_y_ideal -> ZOH -> Sum(+n_y) -> Switch -> SS1_alpha_y_measure
  Random Number x/y (Ts, mean, variance, distinct seeds)
  Switch control = valid_sampled; invalid output = 0
```

### 12.5 Stato reale dei cinque sottosistemi

| Unità | FOV | Gestione eclissi | ZOH | Rumore |
|---|---|---|---|---|
| SS1 | Rettangolare | Sì | 10 Hz | Sì, validato nei test descritti |
| SS2–SS5 | Cono conservativo 64° | Presente | 10 Hz | Assente; elettronica preliminare |

La revisione statica del file `.slx` precedente al consolidamento ha individuato questa architettura. Le annotazioni finali distinguono SS1 *reference sensor model* da SS2–SS5 *preliminary models*, secondo conferma utente. La decisione di rinviare la replica è intenzionale: discutere con il gruppo il livello di dettaglio richiesto, senza attribuire al docente una dispensa non documentata. Se tutte e cinque le unità saranno usate nell'ADCS, uniformare FOV ed elettronica cambiando DCM e seed per unità; **SS4 deve essere realistico se utilizzato per puntamento nominale**. Non trasferire i risultati SS1 come validazione automatica degli altri sensori.

### 12.6 Interfaccia futura (non implementata)

Ingressi del generatore di misura: `sunN` (3×1, unitario), `A_BN` (3×3), `sunVisible` (booleano); uscite di ogni unità: `valid_sampled` e due angoli locali in gradi. Dalla coppia valida si può ricostruire la direzione mediante `q=[tand(alpha_x);tand(alpha_y);1]`, `s_S=q/norm(q)`, `s_B_meas=A_SB(:,:,i)'*s_S`. Questa trasformazione è da predisporre a valle per rispettare la richiesta del Lab 8 sulle misure in body frame; non è ancora parte del testbench. Selezione/fusione, osservatore, TRIAD e gestione dell'eclissi a livello di stima non sono implementati. La DCM vera è lecita nel generatore della misura e nella valutazione della stima, non come scorciatoia per l'estimatore.

---

## 13. Test dei Sun Sensor, risultati e limiti di validità

### 13.1 Copertura e occultamenti — cinque Leonardo S3

`Validation/SAD53_SunSensor_Coverage_leonardo.m` genera 50.000 versori quasi-uniformi sulla sfera (sequenza Fibonacci), li trasforma nei cinque frame locali e applica il FOV rettangolare. Il test verifica poi intersezioni con tre pannelli rettangolari sottili, lunghezza radiale 1.35 m, larghezza 1 m, z=-0.20 m, direzioni radiali 0°,120°,240°; considera raggi in direzione Sole con parametro positivo. Un'intersezione all'interno del rettangolo elimina la visibilità della singola unità.

| Quantità | Risultato utente | Verifica numerica indipendente in Python sulla geometria dell'init e del Coverage Test |
|---|---:|---:|
| Direzioni campionate | 50.000 | 50.000 |
| Copertura geometrica | 100% | 100% |
| Copertura dopo pannelli | 100% | 100% |
| Direzioni completamente perse | 0 | 0 |
| Raggi validi ostruiti, SS1–SS5 | [0,0,0,0,0] | [0,0,0,0,0] |

Verifica indipendente delle DCM: massimo errore di ortogonalità Frobenius circa 2.10e-17, determinanti +1 entro precisione numerica. Distribuzione indipendente della molteplicità di copertura: 26.106 direzioni con un sensore (52.212%), 22.938 con due (45.876%), 956 con tre (1.912%). Non c'è ridondanza completa a guasto singolo.

Giustificazione geometrica: per tre assi equatoriali equispaziati e due assi polari, il peggior angolo rispetto al sensore più vicino nel modello ideale è arctan(2)≈63.435°. Il cono inscritto di semiapertura 64° fornisce un margine conservativo di circa 0.565°; questo dimostra copertura della geometria ideale priva di ostacoli. Il risultato sui pannelli rimane campionario, non una prova continua o una verifica meccanica. Cinque unità non sono dimostrate come numero minimo per il FOV rettangolare. Il modello assume sensori puntiformi, pannelli senza spessore e assenza di staffe, telescopio o altre ostruzioni; non esegue ray tracing completo del bus. Nessuna occultazione è implementata in tempo reale nel testbench. Per le cinque unità con FOV rettangolare lo script non rappresenta letteralmente l'attuale Simulink misto.

**Storico AQUILA:** confronto conico 70° del 23/11: 4 tetraedrici 99.986% campionato, peggiore angolo teorico 70.5288°; 5 unità 100% e margine 6.565°. In quel modello erano stati osservati 40/42/41 raggi ostruiti dei tre laterali ma nessuna perdita complessiva di direzione. Non usare questi numeri come risultati Leonardo.

### 13.2 Test FOV SS1

`SAD53_SunSensor_FOV_Test.m` ricostruisce i versori locali dagli angoli prescritti con `[tand(alpha_x),tand(alpha_y),1]`, normalizza e riporta in B con la trasposta della DCM. `A_BN=eye(3)` nei test isolati. Luce costante a 1. Risultati riportati dall'utente:

| Intervallo [s] | Angoli geometrici x,y [deg] | Validità attesa/osservata | Uscite ideali [deg] |
|---|---|---:|---|
| [0,1) | (0,0) | 1 | (0,0) |
| [1,2) | (63,63) | 1 | (63,63) |
| [2,3) | (68,0) | 0 | (0,0) |
| [3,4) | (0,-68) | 0 | (0,0) |
| [4,5] | (-30,20) | 1 | (-30,20) |

Il caso (63,63) distingue il FOV rettangolare dal cono inscritto. Sono casi rappresentativi, non test esaustivi di tutte le frontiere o del semispazio posteriore. Le uscite reali valide ora contengono anche rumore: confrontare le uscite ideali o disattivare temporaneamente il rumore se si vuole ripetere il confronto originario esatto.

### 13.3 Test dinamico e campionamento SS1

`SAD53_SunSensor_Sampling_Test.m`: alpha_x=10+5t deg, alpha_y=5+2t deg; durata 4 s, passo di input 0.01 s, eclissi imposta a 2.45 s. Verifica di versori unitari e condizioni rettangolari nel codice (assert aggiornati localmente su conferma utente). Campionamento Ts=0.1 s: incrementi nominali di 0.5° e 0.2°; ultimo campione valido a 2.4 s = (22°,9.8°); invalidazione campionata a 2.5 s. L'utente ha confermato l'andamento atteso negli Scope. Il test originale precede l'introduzione del rumore: nel modello corrente gli incrementi delle uscite reali includono perturbazioni.

### 13.4 Noise Test SS1 — risultato finale

`SAD53_SunSensor_Noise_Test.m`: Sole fisso con alpha_x=10°, alpha_y=5°, `A_BN=eye(3)`, durata 102 s, eclissi a 100.45 s. Due To Workspace collegati alle **porte 2 e 3** di Electronics_1, non alla porta di validità; variabili `SS1_x_log`, `SS1_y_log`, formato Timeseries, sample time `Sensors.Sun.Ts`, decimation 1, nessun limite di punti. Lo script esegue `sim`, sottrae i riferimenti alle misure valide prima di 100.45 s e calcola media, std campionaria, varianza e correlazione. Controlla inoltre che vi siano campioni da 100.5 s in poi e che entrambi gli angoli siano zero.

Risultati riportati dall'utente dopo il ripristino dei log e l'inserimento dell'analisi nello script:

| Statistica | Teorico | Simulato X | Simulato Y |
|---|---:|---:|---:|
| Media errore [deg] | 0 | -0.000082 | 0.000035 |
| Deviazione standard [deg] | 0.01 | 0.010076 | 0.009946 |
| Varianza [deg²] | 0.0001 | 0.00010153 | 0.00009892 |
| Massimo valore assoluto in eclissi [deg] | 0 | 0 | 0 |

Correlazione campionaria X–Y: **0.062310**. Output `Eclipse validation passed`. Le statistiche sono coerenti con il modello gaussiano assunto e con un numero finito di campioni; una piccola correlazione campionaria non prova l'indipendenza. Il controllo finale dimostra l'azzeramento degli angoli nei campioni considerati, non il funzionamento di un hardware reale. Lo script Noise Test riporta statistiche e impone assert per l'eclissi; non è una suite di test automatici con soglie di accettazione per tutte le statistiche. L'esecuzione MATLAB è dell'utente, non ripetuta direttamente dall'assistente.

### 13.5 Procedura per riprodurre le verifiche

Aprire MATLAB dalla cartella che contiene il testbench e l'init; aggiungere la cartella Validation al path. La configurazione salvata è destinata al Noise Test, secondo le modifiche locali confermate. MATLAB/Simulink R2026a era la baseline software indicata nella rev. 2.0.

```matlab
addpath('Validation');
SAD53_SunSensor_Noise_Test;
```

Il Noise Test richiama `SAD53_Sensors_Init`, crea `Sun_N_test_ts`, imposta `dt_test=0.01` e `tf_test=102` nel Workspace, poi esegue `sim('SAD53_SunSensor_Testbench','ReturnWorkspaceOutputs','on')` e l'analisi dei due log. Il file rinominato e i due To Workspace devono essere effettivamente presenti nella copia condivisa. Non usare il vecchio nome `Noise_Tes`.

| Configurazione del banco | FOV Test | Sampling Test | Noise Test (default) |
|---|---|---|---|
| From Workspace, Data | `Sun_N_test_ts` | `Sun_N_test_ts` | `Sun_N_test_ts` |
| Sample time | 1 s | 0 | 0 |
| Interpolate data | OFF | ON | ON |
| Output after final data | Holding final value | Holding final value | Holding final value |
| Illuminazione | Constant 1 (o Step senza transizione durante il test) | Step 1→0 a 2.45 s | Step 1→0 a 100.45 s |
| Stop time | `tf_test` (5 s) | `tf_test` (4 s) | `tf_test` (102 s) |
| Solver | Fixed-step discrete | Fixed-step discrete | Fixed-step discrete |
| Fixed-step size | `dt_test` (0.01 s) | `dt_test` (0.01 s) | `dt_test` (0.01 s) |

Per Coverage eseguire `SAD53_SunSensor_Coverage_leonardo` (nessuna simulazione). Per FOV e Sampling eseguire lo script corrispondente, configurare manualmente il banco secondo la tabella, lanciare la simulazione e confrontare i segnali ideali e campionati; non applicare i riferimenti statistici del Noise Test a questi segnali. Ripristinare il Noise Test prima di salvare il modello da condividere. I tre test non riconfigurano automaticamente il testbench. Il solver del testbench isolato non sostituisce quello richiesto da Dynamics/Kinematics nel modello completo.

### 13.6 Esito della revisione e limiti

I file caricati prima della fase finale sono stati letti direttamente: init, Coverage, FOV, Sampling, Noise (solo preparazione ingressi al momento dell'upload) e struttura interna del `.slx`. Sono stati individuati: `clear` nell'init, assert conico residuo nel Sampling Test, log e analisi non salvati nel Noise Test, documentazione obsoleta e SS2–SS5 non uniformati. L'utente ha confermato la correzione dei primi tre, il nuovo nome del testbench e le annotazioni; il test statistico/eclissi è stato rieseguito con successo dall'utente. Le copie finali modificate non sono state ricaricate per un nuovo audit byte-per-byte. Il modello SS1 soddisfa il flusso di modellazione ideale/reale del Lab 8 sotto le ipotesi adottate; non si afferma che l'intera suite sensoriale o l'ADCS siano validati. L'uscita in body frame resta da predisporre per l'integrazione (§12.6).

---


## 14. Attitude determination, integrazione e problemi aperti

> Sezione di pianificazione conservata dalla baseline precedente: nessun algoritmo di Attitude Determination è stato implementato in questa fase.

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

1. Concordare l’estensione del modello SS1 agli altri quattro Leonardo S3, verificare definizione hardware degli angoli, compatibilità LEO e possibilità meccanica di montaggio; modellare occultamenti effettivi in Simulink se rilevanti.
2. Validare datasheet effettivi, sampling time e conversione specifiche di accuratezza/ARW/RRW/bias in parametri discreti; verificare l'interfaccia ARIETIS-NS.
3. Definire il **riferimento completo a tre assi** `A_ref_BN(t)` evitando singolarità e documentando il requisito solare `P95 <= 0.5 deg` come **proposto**.
4. Modellare campo magnetico inerziale coerente con orbita, contaminazioni magnetiche e calibrazione PEGASUS.
5. Scegliere come gestire temporanee indisponibilità, misure non valide, riacquisizione, stima bias durante eclissi, e condizionamento TRIAD.
6. Audit del codice aggiornato GitHub, modellazione/validazione dei due momenti perturbativi scelti, integrazione del cluster CMG e controller.
7. Aggiornare il PDF missione v1.0 (Pléiades/nadir/Star Tracker) come **attività documentale distinta**; non usare il vecchio PDF come baseline attuale.
8. Verificare i file finali dopo il consolidamento e l’eventuale replica; i sorgenti antecedenti sono stati sottoposti a revisione statica. Non confondere tale audit con una simulazione MATLAB indipendente.

---


## 15. Punto esatto di ripartenza — nuova conversazione

**Stato corrente:** concluso lo sviluppo del modello rappresentativo SS1; consolidamento documentale in corso. Non iniziare nuove funzionalità di sensing/determination senza accordo con il gruppo.

- [x] Init Leonardo, geometria e orientamenti delle cinque unità.
- [x] Copertura geometrica e occultamenti campionati.
- [x] FOV rettangolare SS1, eclissi e campionamento 10 Hz.
- [x] Rumore gaussiano SS1 e confronto ideale/reale.
- [x] Verifica media/std/varianza/correlazione e angoli nulli in eclissi.
- [x] Rimozione clear, assert rettangolari, correzione nome script Noise Test (confermati dall'utente).
- [x] Logging e analisi nello Noise Test; esecuzione positiva dell'utente.
- [x] Rinomina testbench e annotazioni di stato (confermate dall'utente).
- [x] README aggiornato alla revisione 3.0.
- [ ] Verificare che le copie locali finali abbiano tutte le modifiche salvate e che il Noise Test funzioni dal nuovo nome del modello in una cartella pulita.
- [ ] Condividere su GitHub almeno testbench + init + README + script Validation; concordare percorsi e branch con il gruppo.
- [ ] Discutere con il gruppo il passaggio a Leonardo S3, le riserve hardware e l'estensione del modello reale a SS2–SS5 (in particolare SS4 nominale).
- [ ] Preparare bozza LaTeX per la collega su Overleaf: scelta hardware, geometria, modello ideale/reale, ipotesi, validazioni e limiti; non ancora redatta.
- [ ] Solo successivamente: ricevere sensori dei colleghi, audit della baseline condivisa e integrazione; Attitude Determination resta fuori dalla fase corrente.

Per la condivisione GitHub: non caricare soltanto il `.slx`, perché i blocchi dipendono dai parametri `Sensors.Sun` e dagli ingressi degli script di prova. Evitare di sovrascrivere il modello comune e il README remoto senza confrontare il lavoro degli altri. Preferire commit/branch dedicato ai sensori, con nomi di file coerenti e nessuna cache. Non risultano effettuati push in questa revisione.

Per continuare in una nuova chat: allegare le versioni finali di `SAD53_Sensors_Init.m`, `SAD53_SunSensor_Testbench.slx`, i quattro script Validation e questo README; usare Bernelli come fonte teorica primaria e Lab 8/9 per il flusso pratico. Lavorare per blocchi coerenti, mantenendo frame, unità, convenzioni e stato di validazione espliciti. Non rieseguire indiscriminatamente tutte le verifiche già concluse, salvo modifiche o problemi riproducibili.

---

## 16. Cronologia delle decisioni e registro delle fonti

### 16.1 Cronologia

| Data/periodo | Decisione o checkpoint | Stato |
|---|---|---|
| 3–8 novembre 2026 | Baseline missione iniziale imaging/nadir e sviluppo Orbit–Dynamics–Kinematics–Environment | Missione iniziale superata; baseline numerica precedente conservata e non ri-auditata |
| Novembre 2026 | Sun-pointing +z_B, P95≤0.5° proposto, DCM, CMG, niente Star Tracker | Requisito prestazionale non dimostrato; riferimento a tre assi da definire |
| 23 novembre | AQUILA-H02, cinque unità, confronto 4/5, FOV conico e test ideali | Storico; rev. 2.0 del README |
| 25–27 novembre | Passaggio Leonardo S3; FOV rettangolare; analisi copertura/pannelli | Cinque unità previste; copertura verificata per geometria adottata |
| 27 novembre | SS1: eclissi, 10 Hz, rumore e validazione statistica | Risultati utente coerenti con modello |
| 29 novembre, checkpoint | Revisione dei sorgenti caricati, rimozione residui, logging e Noise Test finale; rinomina/annotazioni riferite dall'utente | SS1 rappresentativo consolidato; SS2–SS5 preliminari; nessuna integrazione |
| 29 novembre | README rev. 3.0 | Documento di handoff aggiornato; GitHub/Overleaf non ancora eseguiti |

### 16.2 Fonti ed evidenze

- **Assegnazione corso:** `00 - Instructions for projects.pdf` (vincoli e consegna); non attribuire al docente il target 0.5°, il numero di sensori o la scelta Leonardo.
- **Lecture Notes:** Bernelli, parti 1–3; parte 2 per sensori e determinazione d'assetto. Slide `10 - sensors.pdf`, `Lab8 - attitude sensors.pdf`, `Lab 09 - attitude determination.pdf` per sequenza didattica. Il testo di questo README non sostituisce le dispense.
- **Datasheet:** Leonardo MM07948 1-17, 2017, p. 2, e NewSpace Systems AQUILA v26.08, 2025, p. 2 (storico); specifiche hardware distinte dalle assunzioni modellistiche.
- **Sorgenti ispezionati:** `SAD53_Sensors_Init.m`, `SAD53_SunSensor_Coverage_leonardo.m`, `SAD53_SunSensor_FOV_Test.m`, `SAD53_SunSensor_Sampling_Test.m`, `SAD53_SunSensor_Noise_Tes.m` e `SAD53_SunSensor_Ideal_Test.slx` caricati prima del consolidamento; struttura SLX ispezionata staticamente, nessuna esecuzione MATLAB dell'assistente.
- **Verifica indipendente:** ricostruzione numerica delle DCM, copertura Fibonacci a 50.000 versori, intersezioni con i pannelli e molteplicità di copertura in Python. Risultati limitati alle assunzioni geometriche; non è una simulazione Simulink o una prova di volo.
- **Evidenze utente:** screenshot FOV e sampling; output Noise Test, correlazione e test eclissi; conferme di correzione degli script e consolidamento del modello. Le versioni dopo queste correzioni non sono state riaperte direttamente.
- **Baseline precedente:** README rev. 2.0, 23/11, sezioni 1–10, risultati Orbit/Dynamics/Environment preservati senza ricalcolo. Il PDF missione v1.0 del 3/11 resta storico; le modifiche GitHub dei colleghi non sono state esaminate.

**Politica di versione:** aggiornare il README dopo ogni cambio di baseline, distinguere le attività pianificate dai risultati effettivi, riportare file/versione e condizioni dei test. Mantenere il documento `SAD_Trasferimento_conoscenze_laboratori.md` come materiale complementare, non come sostituto della baseline corrente. La rev. 3.0 non modifica il modello MATLAB/Simulink né pubblica alcun file su GitHub.
