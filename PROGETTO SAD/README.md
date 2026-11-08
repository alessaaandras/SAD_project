# SAD-53 — Spacecraft Attitude Dynamics & Control

**Politecnico di Milano · Gruppo 53 · Documento operativo e passaggio di consegne**  
**Aggiornato all'8 novembre 2026** · Stato: sviluppo e validazione del modello *Dynamics–Kinematics–Environment*

> **Scopo di questo README**  
> Permettere a tutti e quattro i membri del gruppo di capire la baseline del satellite, riprodurre i test già eseguiti e proseguire il lavoro sulle perturbazioni ambientali senza ricostruire le scelte precedenti. **Un blocco presente in Simulink non è automaticamente un blocco validato.** Le sezioni seguenti distinguono ciò che funziona, ciò che è stato verificato e ciò che resta da completare.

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

**Missione operativa adottata nel lavoro più recente:** dimostratore ADCS con orientamento dell'asse **`+z_B` verso il Sole**. Il riferimento completo di assetto su tre assi, compresa la rotazione attorno alla direzione solare, deve ancora essere specificato. Il documento interno *Specifiche_Missione_Satellite_SAD_Gruppo53.pdf* (baseline v1.0, 3/11/2026) descriveva invece una missione prevalentemente di imaging/nadir: **quel testo non va usato per sovrascrivere automaticamente le successive scelte di geometria, inerzia o puntamento**. L'allineamento definitivo della missione andrà concordato dal gruppo.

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
| Sensori, determinazione, CMG e controllo | **Fasi successive** | Non sono parte del modello accoppiato già validato |

> **Non dichiarare completata la SRP solo perché il sottosistema `SRP_Torque` compare nel file.** Il vecchio Lab 7 descriveva **6 facce del corpo + 4 facce di pannelli**, con geometria e inerzia differenti. SAD-53 richiede un adeguamento esplicito.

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

## 7. Handoff: lavori da completare

### Priorità 1 — Completare la SRP di SAD-53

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

### Priorità 2 — Audit di Atmospheric Drag e Magnetic Torque

Questi modelli sono stati sviluppati separatamente da un altro membro: **non integrarli come validati senza ispezionare gli script `.m`, i sottosistemi `.slx`, gli input e almeno un test numerico indipendente**.

- **Drag:** verificare `rho(h,t)` e fonte del modello atmosferico, `C_D`, velocità **relativa all'atmosfera** (unità m/s), area proiettata/orientamento, centro di pressione, braccio rispetto al CM, direzione della forza e momento `r×F`. A 694 km il momento può essere nell'ordine di `10^-5 N·m` sotto alcune ipotesi, **ma non è automaticamente un valore confermato**.
- **Magnetic:** distinguere il **momento magnetico residuo passivo** dal momento di un eventuale attuatore magnetico; verificare campo `B` (Tesla), riferimento, dipolo `m` (A·m²), equazione `M_mag = m × B`, modello/epoca del campo e unità.

**Output richiesti a chi sviluppa un perturbatore:** file MATLAB e Simulink, modello matematico, tabella dei parametri con fonte/unità, vettore del momento in `B` su un'orbita e almeno un caso-test controllabile analiticamente.

### Priorità 3 — Selezione delle due perturbazioni e test integrato

Eseguire GG, SRP, drag e magnetico con **stessa orbita, stessa epoca, stesso assetto e stesse ipotesi di simulazione**. Quindi confrontare i vettori risultanti per:

- massimo di `||M(t)||`, RMS di `||M(t)||`, percentile 95;
- intervalli di eclissi, variabilità temporale e sensitività alle principali ipotesi (densità, dipolo, proprietà ottiche);
- eventuali cancellazioni fra contributi delle superfici e possibili effetti cumulativi sulla dinamica.

Selezionare e motivare **i due momenti più rilevanti**. Il fatto che GG e SRP siano stati sviluppati per primi **non implica** che siano necessariamente i due dominanti.

Dopo la selezione: modello accoppiato con `M_ext = M_1 + M_2`, simulazione di almeno un'orbita, grafici di `M_ext`, `omega_B`, errore DCM e verifica numerica con controllo di passo. **Non aggiungere ancora sensori/CMG/controllo a un modello ambientale non verificato.**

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
5. Progettare in una fase successiva Sun sensor, eventuali gyro/magnetometro, determinazione, quattro CMG, controllo e prestazioni dei tre scenari.

---

## 10. Riferimenti

**Materiale del corso:**

- *00 - Instructions for projects.pdf* — requisiti e scadenza ufficiale.
- Bernelli, *Lecture Notes*, parti 1–3 — dinamica, cinematica, perturbazioni, determinazione e controllo.
- *03 - Euler equations.pdf*, *06 - Kinematics.pdf*, *07 - LVLH stability and gravity gradient.pdf*, *08 - Magnetic Torque.pdf*, *09 - Solar Radiation Pressure and Atmospheric Drag.pdf*.
- Modelli sviluppati nei laboratori, in particolare `lab7_task3_model.slx`.

**Documentazione interna:** *Specifiche_Missione_Satellite_SAD_Gruppo53.pdf*, baseline v1.0 del 3 novembre 2026 — **documento storico**, non fonte definitiva per i successivi aggiornamenti di massa, inerzia e obiettivo di puntamento.

---

**Sintesi operativa:** il nucleo Orbit–Dynamics–Kinematics–Gravity Gradient è funzionante e ha superato i primi controlli. Il passaggio successivo è **completare e validare SRP**, verificare indipendentemente **drag e magnetic torque**, confrontare i quattro disturbi e integrare **i due effettivamente dominanti** nel modello comune. La fase completa ADCS (sensori, CMG, controllo e metriche di prestazione) verrà dopo.
