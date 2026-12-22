# SAD-53 · Passaggio di consegne al gruppo

**Rev. 5.2 · 4 dicembre 2026 · Checkpoint pre-gyro**

Questo checkpoint raccoglie la configurazione SAD-53 usata per la revisione nominale della pianta libera e dei cinque Sun Sensors. Il modello di integrazione del gruppo su `main` resta il riferimento per la futura riconciliazione. La cartella autonoma è temporanea e serve a riprodurre le prove durante la revisione. L’obiettivo è riconciliare i sottosistemi con i contributi del gruppo e convergere verso un unico modello condiviso, con un solo insieme di interfacce e parametri operativi.

Modello `ProjectSimulink_V1.slx`, SHA-256 `8a69f4b4fe0382e0653b5eaadb58ab54bc3b3dd8b09c8009a7ea5a9b26221d0c`. Configurazione verificata con MATLAB R2026b Update 1 e Simulink 26.2 su macOS `maca64`. Gli hash dei 17 sorgenti e dati sono nel [manifest dei sorgenti](../audit/SAD53_sources.sha256).

## Avvio

Aprire MATLAB nella radice di questa baseline, in una sessione pulita. Il caller carica le funzioni orbitali e geomagnetiche, prepara le serie ambientali e inizializza i parametri sensore. Il file `igrf14coeffs.txt` è fornito in radice. Usare il percorso canonico e lasciare fuori dal path MATLAB le altre copie del progetto.

```matlab
projectRoot = pwd;
run(fullfile(projectRoot,'SAD53_MAIN_SCRIPT.m'));
out = sim(fullfile(projectRoot,'ProjectSimulink_V1.slx'), ...
    'ReturnWorkspaceOutputs','on','SaveOutput','on','SaveFormat','Dataset');
```

| Attività | Entry point e comportamento |
|---|---|
| Confronto delle coppie | `run(fullfile(projectRoot,'torque_disturbance.m'))`. Propaga due periodi, stampa metriche e apre grafici. Lo script inizia con `clear; clc; close all`, quindi eseguirlo in una sessione separata o quando i risultati precedenti sono stati salvati |
| Coverage | `validation/SAD53_SunSensor_Coverage_leonardo.m`. Valuta la copertura rettangolare e l’ostruzione dei pannelli su 50.000 direzioni |
| FOV e Sampling | `validation/SAD53_SunSensor_FOV_Test.m` e `validation/SAD53_SunSensor_Sampling_Test.m`. Preparano `Sun_N_test_ts` e gli altri input di prova. Per applicare gli stimoli al banco serve la configurazione diagnostica del rapporto R |
| Noise e banco | `validation/SAD53_SunSensor_Noise_Test.m`. Inizializza il banco e simula 102 s, calcola le statistiche SS1 e controlla l’azzeramento in ombra |

## Configurazione e convenzioni

`N` è il riferimento inerziale ECI, `B` è il riferimento solidale, `S_i` è il riferimento sensore. La DCM `A_BN` trasforma N→B. La velocità `w` è quella di B rispetto a N, espressa in B, in rad/s. Le coppie sono espresse in B, in N·m. La posizione `rN_ts` è in km, la velocità `vN_ts` in km/s e `BN_ts` in tesla. Per il modello geomagnetico si converte la posizione in metri e il risultato da nT a T.

| Voce | Configurazione nominale |
|---|---|
| Assetto iniziale | `w0=[0;0;0]` rad/s. `A0=[0 0 -1; 0 1 0; 1 0 0]`, quindi il Sole iniziale lungo +x_N va lungo +z_B |
| Orbita | Quota 694 km, a=7072,137 km, e=0 osculatrice, i≈98,127573°, RAAN 157,5°, u₀=π al nodo discendente. Epoca 20 marzo 2027, 20:25 UTC |
| Inerzia | `I=diag(482.250192297,482.250192297,442.732484935)` kg·m², bus e pannelli equivalenti |
| Dati orbitali | Propagazione J₂ con `ode113`, RelTol=AbsTol=1e−12, 1201 istanti richiesti e interpolazione lineare in Simulink |
| Pianta | `ode4` fisso a 0,1 s. `tf=ceil(nOrbits*T/dt)*dt` = 5918,9 s, pari a 59.190 tick inclusi gli estremi. Periodo T≈5918,845 s |
| Misure | ZOH con Ts=0,1 s. σ per asse 0,01°, seed X/Y SS1 101/102 fino a SS5 109/110. Flag di validità campionato |

### Come si costruisce la griglia temporale

| Livello | Configurazione e ruolo |
|---|---|
| Integrazione orbitale MATLAB | `ode113` integra la posizione e la velocità con J₂ e passo interno adattativo. `RelTol=AbsTol=1e−12` sono le tolleranze impostate, indipendenti dal passo Simulink |
| Istanti di output ambientale | Il caller chiede `tspan=linspace(0,tEnd,1200*nOrbits+1)`. Per `nOrbits=1` sono 1201 istanti equispaziati, circa 4,93 s fra punti. `rN_ts` e `vN_ts` usano `tOrbit` e `BN_ts` usa il campo calcolato sulla stessa griglia |
| Interpolazione in Simulink | I blocchi From Workspace attivi interpolano linearmente `rN_ts` e `BN_ts` ai tempi richiesti dalla pianta. Le tabelle arrivano a `tf=5918,9 s`, quindi nella prova nominale si usa solo il tratto coperto |
| Integrazione della pianta | `ode4` integra dinamica e cinematica con passo fisso `dt=0.1 s`. Il caller arrotonda `T≈5918,845 s` per eccesso al multiplo di `dt` e assegna `tf=tEnd`. In A lo stop Simulink era `1000 s` |
| Campionamento dei sensori | `Sensors.Sun.Ts=1/Sensors.Sun.fs_Hz=0.1 s`. Flag e angoli passano per ZOH, con rumore aggiornato alla griglia sensore. Il valore resta mantenuto fino al tick successivo |

Nel caso attuale passo della pianta e periodo sensore hanno lo stesso valore numerico, ma rappresentano due scelte distinte. La convergenza al passo verificata in R riguarda la pianta nominale. Con gyro, attuatori e controllo occorrerà rivalutare il passo fisso, la risoluzione delle dinamiche aggiunte e l’allineamento dei rate discreti.

## Modifiche e verifiche

| Configurazione precedente e limite | Modifica, motivazione e impatto | Evidenza |
|---|---|---|
| In A, una velocità imposta entrava nella cinematica al posto della velocità calcolata dalla dinamica. `tf=1000 s` limitava il run | Collegamento di `Governing Equations/w` a `Kinematics` e all’ingresso del Demux. Arrotondamento per eccesso al passo in modo che le serie ambientali coprano un’intera orbita | R, caso libero assialsimmetrico a 0,1 s: deriva vettoriale di H in N pari a 7,184e−11 N·m·s, rispetto a 8,90 N·m·s nel caso A. R, 0,1 contro 0,025 s: scarto massimo di w circa 2,48e−15 rad/s e scarto angolare 2,11e−13 rad nell’orbita nominale |
| La geometria solare locale era nel ramo SRP disattivato | Ramo autonomo `Sun & Eclipse` alimentato da `rN_ts`. La direzione solare resta disponibile al generatore. La pianta usa Gravity Gradient e Magnetic Torque. SRP resta commentata, drag resta nello studio analitico | C, norma del Sole con scarto max 1,11e−16 e zero flag discordanti rispetto alla formula. In S, 38.736 tick in luce e 20.454 in ombra |
| In A, SS1 era rappresentativo e SS2–SS5 preliminari, con modelli conici o elettronica semplificata | C completa cinque catene rettangolari con rumore e maschera. S distribuisce `s_B` calcolato una volta e usa l’init unico in `SUN_SENSORS/` | R, 10.000 direzioni nel banco, molteplicità [0,5232,4574,194] per 0–3 sensori. R, σ tra 0,009908° e 0,010089°. S, coincidenza del moto nominale e 100% di copertura campionata in luce |
| S esponeva 15 porte scalari | M1/M2 aggrega validità e angoli in tre colonne 5×1. Il successivo riordino scambia le porte interne ambiente 3 e 4 aggiornando i collegamenti radice | M1/M2 e salvataggio corrente: differenza massima esattamente zero per tempi, DCM, velocità, coppie, ambiente e tutte le 15 componenti. Validi SS1–SS5: [0,16191,0,38736,0] |
| La copia Windows di `torque_disturbance.m` in `functions/` poteva risolvere prima dello script canonico | La variante legacy è conservata nell’archivio locale. Il pacchetto contiene il solo entry point canonico e una sola copia IGRF14 | Verifica da directory neutra registrata nel report della prova del pacchetto |

## Scelta delle coppie perturbative

Il benchmark dell’audit A applica tutte e quattro le perturbazioni alla stessa traiettoria su due periodi, con assetto Sun-pointing imposto e rollio definito da `cross(z_N,s_N)`. Picco e P95 sono statistiche campionate del modulo della coppia. L’RMS usa l’integrazione trapezoidale nel tempo. Questi valori nominali si confrontano tra loro. Gli inviluppi nell’ultima colonna rispondono invece a domande diverse sull’orientamento e sulle ipotesi ambientali.

| Perturbazione | Picco nominale | RMS nominale | P95 nominale | Massimo orientazionale o limite |
|---|---:|---:|---:|---|
| Gravity Gradient | 6,699813e−5 | 5,237429e−5 | 6,677434e−5 | **Teorico** 6,700186e−5, pari a `3*mu*(Imax−Imin)/(2*r_min^3)` al raggio minimo campionato |
| Magnetica | 1,404275e−4 | 1,028510e−4 | 1,369421e−4 | **Limite superiore** 1,576781e−4, pari a `norm(m_res_B)*max(norm(B))`, con dipolo 3,43 A·m² e campo massimo 45,97028 µT. Suppone perpendicolarità al campo al massimo |
| SRP | ≈0 | ≈0 | 0 al livello riportato | **Massimo campionato in luce** 1,370494e−6 su griglia angolare da 1°. L’assetto nominale del benchmark produce cancellazione per simmetria |
| Drag | 8,070925e−7 | 6,088565e−7 | 7,984240e−7 | **Inviluppo campionato** 8,107731e−7, da massimo geometrico su griglia da 1° moltiplicato per `q_max*Cd`. Con densità ×10 sale a 8,107731e−6 |

Tutti i valori di coppia in tabella sono in N·m. La coppia magnetica è la maggiore nel benchmark nominale, seguita dal gradiente gravitazionale. Anche l’inviluppo drag con densità ×10 resta circa un fattore 8,3 sotto il picco nominale GG. Questo giustifica Gravity Gradient e Magnetic Torque come contributi attivi nelle condizioni provate. La graduatoria dipende da assetto, dipolo residuo ipotizzato, densità e proprietà ottiche e va riesaminata per detumble e slew. Il benchmark con assetto imposto è distinto dalla traiettoria libera simulata dalla baseline. [Audit A, §3](../audit/SAD53_System_Verification_Review.md) · [Verification Register, confronto perturbazioni](SAD53_Verification.md)

Il calcolo SRP dello script usa il braccio rispetto al centro di massa una sola volta. Nel ramo Simulink commentato, invece, i `rF_*` del caller sono già bracci e i blocchi `Sum2` delle 14 facce sottraggono nuovamente `rCM_B`. Al ramo manca anche il gate d’eclissi. Dato il livello SRP nel confronto e l’indipendenza del nuovo blocco Sole/eclissi, l’intervento è rinviato. Prima di attivare il ramo, concordare un solo contratto per centri o bracci e verificare la coppia per faccia, la somma vettoriale e l’azzeramento in ombra. [Rilievo V-03 dell’audit A](../audit/SAD53_System_Verification_Review.md)

## Equazioni e contratto delle porte

```text
I * dot(w) = M_GG + M_mag − w × (I*w)
C_norm     = 1.5*C_raw − 0.5*C_raw*C_rawᵀ*C_raw
dot(C_raw) = −[w]×*C_raw + (C_norm − C_raw)
rhat_B     = C_norm*rN/norm(rN)
M_GG       = 3*mu/norm(rN)^3 * (rhat_B × I*rhat_B)
M_mag      = m_res_B × (C_norm*BN)
lambda     = omegaSun*t
sunN       = [cos(lambda); cos(epsilon)*sin(lambda); sin(epsilon)*sin(lambda)]
sunVisible = ~((dot(rN,sunN)<0) && (norm(cross(rN,sunN))<RE))
s_B        = C_norm*sunN
q_i        = A_SB(:,:,i)*s_B
alpha_x    = atan2d(q_i(1),q_i(3))
alpha_y    = atan2d(q_i(2),q_i(3))
```

Il termine di rilassamento DCM ha coefficiente implicito 1/s. La matrice usata in ambiente e sensori è `C_norm`. Il prodotto antisimmetrico `[w]×` applica il prodotto vettoriale a sinistra. `m_res_B` vale 3,43 A·m² in modulo, con direzione ipotizzata lungo la diagonale del corpo. L’eclissi è cilindrica con r e raggio terrestre nelle stesse unità. Ogni sensore richiede Sole in luce, q_z>0 e |α_x|, |α_y|≤64°. L’elettronica campiona, somma il rumore sui canali angolari e azzera gli angoli se il flag è falso. Per i requisiti futuri, la DCM vera resta un ingresso della simulazione fisica. L’estimatore riceverà misure, timestamp e riferimenti indipendenti.

| Sede | Porta | Segnale |
|---|---:|---|
| `Enviroment` | 1–2 | `M_GG`, `M_mag` in N·m |
| `Enviroment` | 3–4 | `sunVisible` booleano, `sunN` double 3×1 |
| Radice | 1–2 | `sunN`, `sunVisible` |
| Radice | 3 | `SS_valid`, booleano 5×1 |
| Radice | 4–5 | `SS_alpha_x`, `SS_alpha_y`, double 5×1 in gradi nel frame di ciascun sensore |

Usare i nomi per la riconciliazione e conservare l’ordine SS1–SS5 in ogni vettore. RV-01 riguarda il confronto numerico esattamente sul bordo del FOV, con 14 rifiuti in R per arrotondamento. La prova RV-02 riguarda la risoluzione dei nomi nel path. Il duplicato remoto resta una decisione del gruppo.

### Variabili e frame

Le dimensioni dei vettori in tabella esprimono il contratto fisico per campione. Per le `timeseries` ambientali, il caller conserva i campioni nelle righe delle matrici MATLAB, con tre colonne per le componenti.

| Variabile | Frame o trasformazione | Dimensione e tipo | Unità | Evoluzione rispetto ad A |
|---|---|---|---|---|
| `tOrbit`, `dt`, `tf` | Tempo dall’epoca | `tOrbit` 1201×1, `dt` e `tf` scalari, double | s | Orizzonte unico arrotondato, con dati fino allo stop |
| `rN_ts`, `vN_ts` | N | `timeseries` di triplette double | km, km/s | Stessi ruoli fisici. `rN_ts` alimenta anche Sole/eclissi |
| `BN_ts` | N | `timeseries` di triplette double | T | Stesso frame e unità all’interfaccia Simulink |
| `I`, `m_res_B` | B | double 3×3, double 3×1 | kg·m², A·m² | Inerzia e ipotesi di dipolo conservate |
| `M_GG`, `M_mag` | B | triplette double | N·m | Le due coppie attive alimentano la pianta accoppiata |
| `w`, `w0` | B rispetto a N, espresso in B | triplette double | rad/s | Ingresso della cinematica ora dalla dinamica |
| `A0`, `C_raw`, `C_norm` / `A_BN` | N→B | double 3×3 | 1 | La dinamica alimenta la propagazione DCM. La matrice distribuita è quella normalizzata |
| `sunN`, `sunVisible` | N per `sunN` | double 3×1, booleano scalare | 1 | Da nuovo ramo indipendente dalla SRP e disponibili alla radice. Dopo M1/M2, porte interne `Enviroment` 4 e 3 rispettivamente |
| `A_SB(:,:,i)`, `Sensors.Sun.pos_B` | B→S_i, posizioni in B | double 3×3 per unità, double 3×5 | 1, m | Fonte unica nell’init delle cinque unità |
| `s_B`, `q_i` | B, S_i | double 3×1 | 1 | Un versore vero in B condiviso da tutte le catene, poi rotazione locale |
| `SS_valid`, `SS_alpha_x`, `SS_alpha_y` | Flag e angoli in S_i | booleano 5×1, due double 5×1 | 1, °, ° | Uscite della suite integrata. M1/M2 aggrega le 15 porte scalari di S senza alterare le misure |

## Installazione geometrica dei Leonardo S3

L’init `SUN_SENSORS/SAD53_Sensors_Init.m` dispone tre sensori sulle facce laterali e due sulle facce assiali. Le posizioni sono rispetto al centro geometrico del bus. Si usano circumraggio `R_bus=0.854 m`, altezza `H_bus=1.85 m` e apotema `a_p=R_bus*cos(pi/6)≈0,739586 m`. Per `az` in gradi, il versore laterale è `n(az)=[cosd(az);sind(az);0]`.

| Unità | Asse ottico in B, `Sensors.Sun.axes_B(:,i)` | Apertura in B, `Sensors.Sun.pos_B(:,i)` | Riferimento ausiliario per il frame |
|---|---|---|---|
| SS1 | `n(60°)` | `a_p*n(60°)` | +z_B |
| SS2 | `n(180°)` | `a_p*n(180°)` | +z_B |
| SS3 | `n(300°)` | `a_p*n(300°)` | +z_B |
| SS4 | `[0;0;1]` | `[0;0;0.925]` m | +x_B |
| SS5 | `[0;0;-1]` | `[0;0;-0.925]` m | +x_B |

Per ogni unità, `z_i=axes_B(:,i)`. Si sceglie `ref=+z_B` per `abs(z_i(3))<0.9`, altrimenti `ref=+x_B`. Gli altri due assi in B sono `x_i=normalize(cross(ref,z_i))` e `y_i=cross(z_i,x_i)`. La DCM `A_SB(:,:,i)=[x_i';y_i';z_i']` ha gli assi locali espressi in B come righe. Trasforma B→S_i, mentre la trasposta trasforma S_i→B. L’init controlla ortogonalità e determinante +1 con tolleranza 1e−12. [Init dei sensori](../SUN_SENSORS/SAD53_Sensors_Init.m)

### Ricostruzione futura del versore misurato

Per un campione valido della futura Attitude Determination, associare angoli e flag dello stesso tick e dello stesso indice i. Nel semispazio anteriore la scala è fissata dalla normalizzazione:

```text
u_i      = [tand(SS_alpha_x(i)); tand(SS_alpha_y(i)); 1]
q_i_meas = u_i / norm(u_i)
s_B_meas = A_SB(:,:,i)' * q_i_meas
```

La ricostruzione inverte gli angoli proiettati in gradi usando la DCM di montaggio. Quando `SS_valid(i)=false` la misura va scartata. Gli angoli azzerati dalla maschera darebbero altrimenti un falso versore lungo l’asse ottico. È una preparazione pianificata per la determinazione d’assetto. Il modello consegna ancora flag e angoli, e la ricostruzione non usa la DCM vera corpo-inerziale. [Technical Baseline, §5.3](SAD53_Technical_Baseline.md#53-uscite-e-futura-attitude-determination)

### Accuratezza, rumore e risoluzione

Il datasheet Leonardo S3 MM07948 1-17 (2017), p. 2, riporta accuratezza inferiore a 0,02° a 2σ e risoluzione inferiore a 0,005°. L’init assume il limite di riferimento 0,02° come ampiezza a due deviazioni standard per un errore gaussiano centrato per asse. Da qui `noise_sigma_deg=accuracy_2sigma_deg/2=0.01°` e `noise_var_deg2=1e-4 deg²`. È una semplificazione del modello. L’accuratezza dichiarata può includere contributi diversi dal rumore casuale bianco e non costituisce da sola una misura della σ per ciascun asse.

Il valore `resolution_deg=0.005` è registrato nell’init. La catena non applica una quantizzazione separata. In SSFR il gruppo dovrà caratterizzare con la variante selezionata rumore, bias, disallineamento, fattore di scala, latenza, non linearità ed effetti termici o ottici. Il budget dovrà evitare il doppio conteggio dei contributi già compresi nell’accuratezza dichiarata e aggiornare il modello solo dove la propagazione dell’errore lo giustifica. [Audit A, §3 e rilievo SS-01](../audit/SAD53_System_Verification_Review.md)

## Studio geometrico M4 e decisione

La Comparative Design Review ha confermato le cinque unità per l’integrazione corrente. Lo studio M4 separa geometria, ridondanza e disponibilità. Con aperture puntiformi e pannelli sottili fissi, cinque unità normali alle facce sono necessarie e sufficienti nel vincolo considerato. La semiapertura minima proiettata è 60°, il margine sferico peggiore 3,4814° e la copertura ridondante circa 47,76%. Il minimo globale dopo un singolo guasto è 87,38% sulla sfera campionata. Al puntamento esatto +z_B vede il Sole solo SS4. Rimuovendo SS4 dai conteggi storici, rimane osservabile il 41,80% dei tick in luce. Questo calcolo usa la traiettoria storica e non include reazione al guasto o manovra. Il montaggio reale, le tolleranze, la variante LEO e le prestazioni di stima restano da qualificare.

## Roadmap tecnica

- **Sensor Suite Fidelity Review (SSFR), PLANNED.** Dopo i tre sensori integrati e una prima Attitude Determination, prima della validazione finale. Distinguere accuratezza, precisione, rumore ed errori sistematici. Valutare bias, disallineamento, fattore di scala, quantizzazione e latenza. Evitare doppi conteggi e propagare gli errori fino ai requisiti di puntamento prima di introdurre affinamenti.
- CMG e controllo di detumble, slew e puntamento su tre assi restano attività successive. Il target P95≤0,5° in luce è proposto. Il rollio di riferimento e la prestazione in anello chiuso richiedono specifica e prove.

Le evidenze e le revisioni testate sono raccolte nel [Verification Register](SAD53_Verification.md), nei rapporti A/C/R/S/M1/M2 e nel [report di non regressione](../audit/SAD53_Current_Non_Regression_Report.md). I risultati riguardano il perimetro pre-gyro e i casi dichiarati.
