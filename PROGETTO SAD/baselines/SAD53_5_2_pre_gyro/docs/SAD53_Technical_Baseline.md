# SAD-53 — Technical Baseline

**Rev. documentale 6.10 — 19 dicembre 2026 · candidato funzionale AD autonoma su M11.** Checkpoint funzionale Sensor Suite M11 pubblicato, architettura D-M11-09. Il precedente checkpoint funzionale era la Rev. 5.4 M10.3. Baseline funzionale storica pre-gyro Rev. 5.2. Il modello di riferimento pre-gyro ha SHA-256 `8a69f4b4fe0382e0653b5eaadb58ab54bc3b3dd8b09c8009a7ea5a9b26221d0c`. Configurazione e prove sono descritte nel [Verification Register](SAD53_Verification.md).

## 1. Requisiti, decisioni e ipotesi

Le prescrizioni del corso comprendono dinamica/cinematica nei parametri assegnati, due perturbazioni motivate, sensore e attuatore assegnati, detumble, slew, puntamento su tre assi, confronto libero/controllato con statistica e almeno un'orbita. Classe large, DCM, Sun Sensor e CMG sono riportati nell'assegnazione di gruppo. Il PDF ufficiale `references/course/project_instructions/00 - Instructions for projects.pdf`, pp. 2–6, descrive i requisiti generali; p. 7 indica consegna 7 gennaio 2027.

Il gruppo adotta Sun-pointing `+z_B` e cinque Leonardo S3. I riferimenti hardware storici per gli altri sensori sono ARIETIS-NS e PEGASUS-30K. Il contributo gyro dichiara Astrix NS (standard performance) e include il relativo datasheet. In M9 l’utente ha approvato ASTRIX NS Standard Performance per il banco isolato. ARIETIS-NS resta il riferimento storico. Il contributo magnetometro dichiara NSS PEGASUS-30K. Gli originali restano archiviati come INCOMING. Il gyro è integrato in M9 e il magnetometro è verificato al banco in M10.2 e integrato in M10.3. [registro incoming](../incoming/README.md). Il target P95 dell'errore solare ≤0,5° in luce dopo acquisizione è proposto dal gruppo. Rollio di riferimento, transitorio d'acquisizione e profili di manovra restano da definire. Il modello non include attuazione, stima o controllo. Il PDF missione v1.0 imaging/nadir e Star Tracker è conservato come storico.

## 2. Parametri fisici e orbitali

| Grandezza | Valore implementato / ipotesi |
|---|---|
| Bus equivalente uniforme | 905 kg; prisma esagonale regolare, raggio ai vertici 0,854 m, altezza 1,85 m |
| Pannelli sottili | 3×25 kg, 1,35×1,00 m, azimut 0/120/240°, quota −0,20 m |
| Massa e centro pannelli | 980 kg totali; raggio del centro 1,41458569483 m |
| CM rispetto al centro geometrico | `[0;0;-0.015306122449]` m |
| Inerzia rispetto al CM in B | `J_B=I=diag(482.250192297,482.250192297,442.732484935)` kg·m² |
| Gravità | `mu=398600.4418 km³/s²`, `RE=6378.137 km`, `J2=1.08263e-3` |
| Orbita iniziale | h=694 km, a=7072,137 km, e=0 osculatrice, i≈98,127573°, RAAN=157,5°, u0=π (nodo discendente) |
| Epoca | 20 marzo 2027, 20:25 UTC; fase solare zero approssimata all'equinozio |
| Periodo / durata | T=5918,845152708 s; `nOrbits=1; dt=0.1; tEnd=ceil(nOrbits*T/dt)*dt; tf=tEnd` =5918,9 s |
| IC assetto | `w0=omega0_B=[0;0;0]` rad/s; `A0=[0 0 -1;0 1 0;1 0 0]` |
| Propagazione offline | `ode113`, RelTol=AbsTol=1e−12; 1201 istanti richiesti, interpolazione lineare dei dati in Simulink |
| Modello continuo | `ode4`, fixed step 0,1 s; StopTime=`tf` |

La funzione `inertiaMomentsMatrix` applica la geometria equivalente e Huygens–Steiner. Telescopio e CMG sono assorbiti nel bus, senza un modello interno distinto. La conferma matematica dell'inerzia non qualifica la distribuzione reale di massa. Il PDF storico usa un'altra distribuzione con CM e inerzia diversi. L'inclinazione analitica secolare è 98,163524°; il caller calibra l'inclinazione osculatrice con un fit J₂ di 10 giorni e controlla il trend su 30 giorni. La RAAN corrisponde a LTDN apparente approssimata 10:30, da distinguere dall'ora solare media rigorosa.

## 3. Frame e contratto dei segnali

| Segnale | Dimensione / unità | Definizione |
|---|---|---|
| `rN_ts`, `vN_ts` | 3 componenti, km e km/s | Terra→satellite e velocità in N (ECI) |
| `BN_ts` | 3 componenti, T | Campo magnetico in N |
| `A_BN` / `A_B_norm` | 3×3, adimensionale | DCM normalizzata N→B |
| `omega_B` / `w` | 3×1, rad/s | Velocità B rispetto a N, espressa in B |
| `sunN` | double 3×1, unitario | Satellite→Sole in N |
| `sunVisible` | booleano scalare | 1 in luce, 0 in ombra |
| `s_B` | 3×1, unitario | Direzione vera del Sole in B |
| `A_SB(:,:,i)` | 3×3, adimensionale | Trasforma B→frame locale S_i |
| `M_GG`, `M_mag` | 3 componenti, N·m | Momenti esterni in B |

La radice del modello contiene `Enviroment` (ortografia effettiva), `Governing Equations`, `Kinematics` e `Sun Sensors`. I segnali di verità fisica e misura restano distinti. I bracci fisici usano il CM, le posizioni di montaggio dei sensori sono riferite al centro geometrico del bus. Non mescolare km orbitali e m della geometria di superficie.

## 4. Pianta accoppiata e ambiente

### 4.1 Dinamica e cinematica

```text
I * dot(w) = M_ext - w × (I*w)
dot(A_BN) = -[w]× A_BN
M_ext = M_GG + M_mag
```

Il blocco dinamico calcola `(I*w)×w` e lo somma al momento esterno, poi risolve il sistema con I. La sua uscita raggiunge l'Inport `Kinematics/w` e direttamente il Demux interno. La velocità costante di test è stata rimossa dopo approvazione.

Sia `C_raw` la matrice interna integrata. Il normalizzatore implementa `C_norm=1.5*C_raw−0.5*C_raw*C_rawᵀ*C_raw`. La derivata implementata è `−[w]×C_raw+(C_norm−C_raw)`, con scala di rilassamento implicita 1/s. `C_norm` alimenta Environment e sensori. Il log originale `A` è pre-normalizzazione. L'ortogonalità della sola matrice normalizzata non dimostra l'accoppiamento fisico; le prove delle invarianti e del bilancio sono nel Verification Register.

### 4.2 Gravity gradient e campo geomagnetico

`rhat_B=A_BN*rN/norm(rN)`, `M_GG=3*mu/norm(rN)^3 * (rhat_B×I*rhat_B)`. Con Ixx=Iyy diagonale la componente z è nulla. `mu` e r sono entrambi nelle unità km, quindi il fattore ha unità s⁻².

Il caller autonomo contiene 195 coefficienti IGRF14 derivati dal file locale archiviato, aggiorna ciascun coefficiente come `coeff2025+(yearDecimal−2025)*SV`. `SAD53_GMST` assume UT1≈UTC. `MagneticField_perturbation` usa r in m, rotazione ECI→ECEF con `theta_G0+7.292115e-5*t`, armoniche Schmidt geocentriche fino a grado 13, raggio di riferimento 6371,2 km e derivata centrale dei Legendre a 1e−5 rad. Riporta B in N in nT; il caller converte a T.

`m_res=3.5e-3*980=3.43 A·m²`, `m_res_B=m_res*[1;1;1]/sqrt(3)`, `M_mag=m_res_B×(A_BN*BN)`. Il coefficiente di dipolo è un'ipotesi stimata secondo NASA SP-8018, Class II non spinning, non una misura. La prova del potenziale geomagnetico conferma la sintesi a parità di coefficienti/frame; precisione assoluta ECI/ECEF, EOP, epoca e comportamento ai poli richiedono qualificazione. La funzione rifiuta posizioni troppo vicine al polo geografico.

### 4.3 Sun & Eclipse autonomo

In `Enviroment/Sun & Eclipse`, blocchi standard implementano

```text
lambda = omegaSun*t
omegaSun = 2*pi/(365.2422*86400)
epsilon = deg2rad(23.4393)
sunN = [cos(lambda); cos(epsilon)*sin(lambda); sin(epsilon)*sin(lambda)]
p = dot(rN,sunN)
d = sqrt(dot(cross(rN,sunN),cross(rN,sunN)))
sunVisible = ~((p<0) && (d<RE))
```

La posizione arriva dalla propagazione esistente, in km come RE. Il versore resta unitario in ombra. L'uscita è indipendente da SRP. I confronti sono stretti, quindi sulla superficie geometrica e con p=0 il flag è luce. Nessuna penombra, parallasse o effemeride accurata è modellata. La correzione Y/Z è stata applicata nel nuovo ramo, riutilizzando blocchi dalla SRP commentata. Il ramo storico resta conservato.

Nel salvataggio operativo corrente le porte di `Enviroment` sono 1 GG, 2 magnetico, 3 `sunVisible`, 4 `sunN`. Il riordino rispetto a M1/M2 è registrato nel [piano di rilascio](../audit/SAD53_Current_Non_Regression_Report.md). A livello radice sunN e sunVisible sono le porte 1 e 2. Le serie ambientali coprono il tempo di run; i From Workspace conservano l'impostazione di extrapolation oltre l'ultimo campione, condizione evitata nel run verificato.

### 4.4 SRP, drag e script di confronto

`Enviroment/SRP` contiene 14 facce ma resta commentato. I bracci `rF_*` del caller sono già corretti rispetto al CM e ciascun `Sum2` del ramo sottrae nuovamente rCM_B. Correzione del momento e gate di eclissi nel ramo SRP sono rinviati. Drag non è collegato alla pianta.

Lo script canonico `torque_disturbance.m` in radice propaga due periodi su 2401 istanti. Definisce una terna nominale Sun-pointing per il GG, griglia angolare da 1° per SRP e drag, e limite magnetico `m_res*max(norm(B))`. La terna di analisi non costituisce guidance operativa. Distinguere picco/RMS nominale, massimo teorico GG, massimo di griglia e limite superiore magnetico. Risultati nel Verification Register.

Per le superfici, `eta=max(0,n_B·s_B)` e
`F_SRP=−P*A*eta*((1−rho_s)*s_B+(2*rho_s*eta+2*rho_d/3)*n_B)`,
`M=sum((rF−rCM)×F)`. Assunti P=1358/299792458 Pa, rho_s=0,5 bus e 0,1 pannelli, rho_d=0,1. Lo script corregge i bracci una sola volta.

Drag usa atmosfera corotante, `vRel=vN−omegaEarth×rN` convertiti in SI, `F=−0.5*rho*norm(vRel)^2*Cd*A*max(0,n·vhat)*vhat`. Cd=2,6; densità 3,10e−14 e 2,82e−14 kg/m³ a 690 e 700 km, interpolazione esponenziale locale, scenario ×10. Queste ipotesi e le proprietà ottiche non sono caratterizzazioni hardware o atmosferiche della missione. La graduatoria nominale resta da verificare nelle future manovre.

## 5. Cinque Sun Sensors

### 5.1 Geometria e parametri unici

Il codice originale `SUN_SENSORS/SAD53_Sensors_Init.m` è conservato in archivio. Il caller contiene l’init nella funzione locale `initSunSensors`, restituendo solo `Sensors.Sun`. Le variabili intermedie dell'init non sovrascrivono orbita, inerzia o tempi nel caller.

Gli assi ottici in B sono `[cosd(az);sind(az);0]` con az=[60,180,300]° per SS1–SS3, +z_B per SS4, −z_B per SS5. I laterali sono a distanza 0,854*cos(π/6) m dal centro geometrico. SS4/SS5 sono a z=±0,925 m. Per ciascuno, `z_i=axis_i`, ref=+z_B per laterali e +x_B per assiali, `x_i=normalize(cross(ref,z_i))`, `y_i=cross(z_i,x_i)`, `A_SB(:,:,i)=[x_i';y_i';z_i']`. Gli assert di init verificano ortogonalità e det=+1 a 1e−12.

| Parametro | Valore |
|---|---|
| Hardware di riferimento | Leonardo S3, datasheet MM07948 1-17 (2017), p. 2 |
| FOV implementato | Rettangolo negli angoli proiettati, semiaperture X/Y=64° e semispazio anteriore |
| Ts | 0,1 s, 10 Hz |
| Errore assunto | Gaussiano bianco additivo per asse, media 0, σ=0,01°, varianza 1e−4 deg² |
| Seed X/Y | SS1 101/102, SS2 103/104, SS3 105/106, SS4 107/108, SS5 109/110 |
| Risoluzione dichiarata | <0,005°, registrata ma quantizzazione separata assente |
| Accuratezza dichiarata | <0,02° a 2σ; trasformata in σ per asse come ipotesi modellistica |

Il datasheet indica 3000–40000 km e heritage ISS/GOCE. Compatibilità della variante a 694 km, montaggio, mappa ottica e angoli di interfaccia vanno confermati. Bias, latenza, disallineamento e dipendenza termica/FOV non sono separatamente modellati.

### 5.2 Catena implementata

Nel sottosistema radice `Sun Sensors` gli ingressi sono, nell'ordine, `sunN` double 3×1, `sunVisible` booleano scalare e `A_BN` double 3×3. Un solo Product matriciale calcola `s_B=A_BN*sunN` e lo distribuisce alle cinque unità, insieme al flag luce.

Nell’architettura D-M11-09, per ogni i, `s_S_nom=A_SB(:,:,i)*s_B` e `s_Si=A_mis(:,:,i)*s_S_nom`.
`alpha_x=atan2d(s_x,s_z)`, `alpha_y=atan2d(s_y,s_z)`.
`valid_ideal=(abs(alpha_x)<=64)&&(abs(alpha_y)<=64)&&(s_z>0)&&sunVisible`.
Gli angoli ideali sono nulli se invalidi. Tre ZOH campionano flag e angoli a Ts. Due Random Number con Ts, varianza e seed dedicati aggiungono il rumore. Il gate finale usa il flag campionato, annullando gli angoli quando è falso. L'uscita è mantenuta fra acquisizioni.

I dieci sottosistemi `SunSensor_i` ed `Electronics_i` sono copiati dal banco verificato, con proprietà e connessioni interne confrontate. Lo stimolo del banco non è stato trasferito nel globale. SS1–SS5 condividono architettura rettangolare ed elettronica completa.

### 5.3 Uscite e futura Attitude Determination

Le porte radice 3–5 espongono rispettivamente `SS_valid` (booleano), `SS_alpha_x` e `SS_alpha_y` (double in gradi). Ogni porta è un vettore 5×1 ordinato da SS1 a SS5. Gli angoli del sensore i sono espressi nel frame locale S_i. Il timestamp coincide con il tick a 10 Hz. Le quindici porte scalari appartengono alla revisione storica S.

La DCM vera serve al generatore e al confronto di verifica. La determinazione assoluta usa le misure valide. Ricostruzione: ricostruire `q=normalize([tand(alpha_x);tand(alpha_y);1])` e `s_B_meas=A_SB(:,:,i)'*q`, con unità e timestamp controllati. Si usa il primo Sun Sensor valido in ordine SS1–SS5. Più sensori solari osservano lo stesso riferimento fisico; il rollio attorno al Sole richiede un secondo riferimento non parallelo. Gestione eclissi, riacquisizione e qualità dell'osservabilità a livello stima restano da progettare.

### 5.4 Evidenza geometrica M4

Lo [studio M4](GEOMETRIA%20E%20SCELTA%20SUN%20SENSORS/SAD53_M4_Report.pdf) usa aperture puntiformi e pannelli sottili fissi. Alla semiapertura proiettata di 64° la copertura nominale è piena nel modello geometrico. La semiapertura minima sotto il vincolo di montaggio è 60°, il margine sferico peggiore 3,4814° e la copertura ridondante circa 47,76%. Il caso di guasto SS4 al puntamento nominale perde l'osservazione solare. I risultati geometrici e le deduzioni dai tick storici non sono prove hardware o di FDIR. Vedere il [passaggio di consegne](SAD53_Team_Handoff_IT.md) per gli assunti e la roadmap SSFR.

## 6. Limiti e riferimenti

Restano aperti precisione assoluta del modello geomagnetico, masse equivalenti e montaggio fisico, qualificazione LEO, ombra cilindrica e geometria solare semplificata, incertezze ottiche/atmosferiche/dipolo, e adeguatezza del passo nelle dinamiche di manovra non provate. RV-01 resta aperto sul bordo numerico del FOV. Il pacchetto include un unico script torque per RV-02. La gestione del duplicato remoto resta separata.

Teoria usata nelle verifiche già svolte: Bernelli I pp. interne 7–9, 28–29, 36–38, 63, 70–73, 82–87; Bernelli II sezioni Sun Sensors e Attitude determination; Lab 2, 3, 4, 6, 7, 8, 9. Pesce, Colagrossi e Silvestrini (a cura di), Elsevier 2023, capp. 2–6, pp. 210–211, 224–226, 232–245, 259–269, 291–297 per cinematica, Eulero, perturbazioni e misura. Lab 10/11 e cap. 7 del libro sono riferimenti per gli sviluppi attuatori/controllo successivi.

## M9 — Contratto del banco gyro isolato

Il banco ASTRIX NS Standard Performance riceve `omega_B` double 3×1 in rad/s e restituisce `omega_S_meas` double 3×1 in rad/s, con due flag boolean scalari per range e disponibilità. Il periodo nominale è 0,1 s. La trasformazione usa `O (I − skew(θ)) A_SB` e la misura applica scala diagonale, bias e ARW prima di quantizzazione opzionale e latenza. La DCM N→B della pianta resta la convenzione Rev. 5.2. I dettagli, le ipotesi e le prove sono nel [rapporto M9](../audit/SAD53_M9_Gyroscope_Verification.md). Le prove del banco precedono l’integrazione M9, descritta nella sezione successiva.

## M9 — Interfaccia gyro integrata

Ramo parallelo da `Governing Equations/1` al sottosistema incorporato `Gyroscope` attraverso un adattatore 3×1. Periodo 0,1 s e offset 0. Porte radice 6–8: misura double 3×1 in S [rad/s], range e disponibilità boolean scalari. `Sensors.Gyro` proviene dall’init dedicato. Il ramo non chiude una retroazione verso la pianta. [Contratto e guida M9](../audit/m9_integration/Report.md)

## M10.2 — Contratto del banco magnetometro

`B_N` double 3×1 [T] e `A_BN` double 3×3 portano la verità in ingresso. `B_M_meas` e `B_M_ideal` sono double 3×1 [T] rispetto al montaggio nominale in M. Il modello applica internamente in nT `diag(1+s) O A_mis A_MB A_BN B_N`, bias, BLWN e campionamento a 0,1 s da t=0, quindi quantizzazione 8 nT e saturazione ±60.000 nT. La misura ideale usa `A_MB A_BN` e lo stesso campionamento. I flag booleani indicano range analogico simulato prima della quantizzazione e disponibilità nominale dal primo tick. [Criteri e contratto](../MAGNETOMETER/M10_2_Acceptance.md) · [Rapporto M10.2](../audit/m10_2/Report.md)

## M10.3 — Interfaccia magnetometro integrata

Il sottosistema incorporato `Magnetometer` riceve `BN_ts` con le stesse impostazioni di lettura del ramo Magnetic Torque e la DCM normalizzata passiva N→B da `Kinematics/1`. Usa la sintesi IGRF14 già calcolata dal caller. La forma del campo è double 3×1 in T. Le porte nuove sono 9 `B_M_meas` double 3×1 [T] in M nominale, 10 `Mag_inRangeTruth` e 11 `Mag_available`, entrambe boolean scalari. Rate 0,1 s con offset 0. `B_M_ideal` resta un segnale di verità registrato in T. [Rapporto e manifest](../audit/m10_3/Report.md)


## M11.8 — Montaggio solare nel modello globale

Il frame fisico della misura usa A_SB_real = A_mis A_SB, con Rodrigues passiva e deviazione standard deg2rad(0.2/3) per componente. L'errore è espresso negli assi nominali del sensore e resta costante durante la simulazione. La DCM nominale A_SB fornisce il riferimento geometrico per la futura stima. Le porte 3–5 restano tre vettori 5×1 a 10 Hz nell'ordine SS1–SS5. Il caller abilita esplicitamente il montaggio con seed 301–305. [Contratto, equazioni e prove](../audit/m11_integration/Report.md)

### Precisioni documentali M11.9

Nell’estrazione nominale usata in M11.8, max su unità e assi di abs(εᵢⱼ) è 0,13147°. Il massimo su unità di norm(εᵢ), cioè il massimo angolo delle cinque rotazioni, è 0,14785°. I valori descrivono quella singola estrazione.

Le porte 4 e 5 forniscono in gradi per contratto le proiezioni solari X e Y. Il parametro Simulink di entrambe è inherit e l’unità compilata risulta vuota. La conversione numerica in gradi è nella catena ottica. [Review M11.9](../audit/m11_checkpoint/Review.md)


### D-M11-09 — Due trasformazioni solari esplicite

Product1 produce s_S_nom dalla DCM nominale B→S. Il Product Misalignment applica A_mis al versore nominale e consegna s_S_real al Demux. La matrice composta A_SB_real resta diagnostica. Le due porte angolari 4–5 usano gradi per contratto con unità Simulink ereditata. [Architettura verificata](../audit/m11_architecture/Report.md)

Il checkpoint funzionale M11 pubblicato con D-M11-09 è `ee07d1aedc57ef763105a706e14b773556891629`, riferimento dei sorgenti anche dopo l’avanzamento documentale di HEAD. L’avvio di missione conserva l’impostazione predefinita ON verificata nel clone canonico. [Commit pubblicato](https://github.com/alessaaandras/SAD_project/commit/ee07d1aedc57ef763105a706e14b773556891629)

## AD diretto — 19 dicembre 2026

Ramo incorporato nel globale M11, senza stati AD, solver della pianta ode4 passo 0,1 s. Ingressi: SS_valid e proiezioni solari in gradi, sunN in N, B_M_meas [T] in M, Mag_available e B_N [T] in N. Si seleziona il primo Sun Sensor valido, si ricostruisce il suo versore e si applica il montaggio nominale inverso. Campo misurato e riferimento magnetico normalizzati; montaggio nominale inverso per il campo misurato. Riferimenti ambientali campionati a 10 Hz. Il sottosistema `Attitude_profile_matrix_H` da AD_test conserva nomi, aritmetica, pesi 0,9/0,1 e 13 connessioni, con quattro Inport al posto delle fixture. Il fattore SVD proprio rango due è equivalente alla formula originale. DCM stimata N→B 3×3 double e flag booleano; NaN se l’assoluta è indisponibile. Indipendenza numerica richiesta nei due frame (norma prodotto vettoriale >1e-6). Nessuna propagazione; flag descrive disponibilità e rango, senza un criterio di accuratezza.

Il raggruppamento grafico successivo distingue i due adattatori, `Attitude_profile_matrix_H` e `SVD`. I blocchi e i collegamenti logici preesistenti sono mantenuti, con porte di interfaccia nei nuovi contenitori. Il contratto funzionale è invariato.

La verifica funzionale del 19 dicembre conferma il contratto nominale. Il flag dipende dalle disponibilità e dalle guardie di rango e norma effettivamente implementate; le guardie aggiuntive chiudono AD-FV-01 e AD-FV-03: dominio aperto degli angoli selezionati, misura magnetica strettamente entro fondo scala, DCM candidata finita. AD-FV-02 resta aperto vicino alla degenerazione. Il modello resta congelato.

Il 19 dicembre 2026 i link dei sottosistemi Gyroscope e Magnetometer sono stati rimossi e le relative implementazioni incorporate nel modello globale. Equazioni, parametri, frame e campionamenti conservati; il caller incorpora gli stessi sorgenti di inizializzazione e propagazione e i coefficienti IGRF utilizzati in missione.
