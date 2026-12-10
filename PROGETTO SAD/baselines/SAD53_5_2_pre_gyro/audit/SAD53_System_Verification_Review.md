# SAD-53 · System Verification Review

> Copia per il checkpoint. Le evidenze selezionate sono collegate. Gli artefatti citati come conservati nel workspace di audit sono consultabili presso il gruppo.

**Revisione 1.0 · 2 dicembre 2026 · Protocollo 2.0**

## 1. Verdetto

**La pianta di assetto acquisita non supera la verifica di accoppiamento.** Nel modello condiviso la dinamica calcola `omega_B`, mentre la DCM evolve con `[0;0;0.01]` rad/s. In un caso a coppia nulla la dinamica riproduce la soluzione di Eulero, ma il momento angolare ricostruito in inerziale varia di **8,90 N·m·s**. Anche la prova estesa a un'orbita conserva questo collegamento. Il modello salvato si ferma a 1000 s.

| Sottosistema | Verdetto e perimetro |
|---|---|
| Geometria e inerzia | **PASS** sotto le ipotesi di bus equivalente uniforme e pannelli sottili. Ricalcolo indipendente e funzione concordano. |
| Orbita e campo | **PASS** per il modello J₂ e per la sintesi sferica IGRF14 sui casi provati. Ora solare media, trasformazione terrestre di alta precisione e fasi solari reali restano da qualificare. |
| Momenti ambientali | **PASS** per segni e valori vettoriali di GG e magnetico nei casi Simulink. Nello scenario nominale confrontabile prevalgono magnetico e GG. La selezione resta condizionata da dipolo, geometria e scenari di manovra. |
| Dynamics e Kinematics | **PASS** nei casi isolati con ingressi imposti. **FAIL** per la conservazione di `H_N` con il cablaggio consegnato. |
| Sole ed eclissi | **FAIL** come interfaccia disponibile nel modello condiviso. Banco sensori con illuminazione sintetica, benchmark cilindrico separato. |
| Sun Sensors | **PASS** per SS1 rappresentativo in FOV, sampling, rumore e mascheramento in eclissi. SS2–SS5 preliminari, FOV conico ed elettronica senza rumore. Copertura geometrica del montaggio simulata separatamente. |
| Stima, controllo, attuatori | **NOT RUN**, sorgenti operativi e interfacce non acquisiti. Prestazioni di missione non dimostrate. |

## 2. Identità e isolamento

I file acquisiti sono uno snapshot ZIP attribuito dal nome della cartella a `f373121facdedb3022e426a7c11a7425764053f7`. Nessuna checkout Git nel workspace. I metadati SLX riportano **R2026b**, revisione **1.7** del modello condiviso e **1.11** del testbench. Il confronto con il manifest di trasferimento dà quattro corrispondenze esatte.

| File in radice | SHA-256 osservato e atteso |
|---|---|
| `SAD53_MAIN_SCRIPT.m` | `0660420971d4e4089bd8f329fde419d4a095963d45849dce6181f52bf4aba90a` |
| `ProjectSimulink_V1.slx` | `8dfbabd6be00047e2e7d245026f36cf8cf0ba87bae2d78eac7217c3f1778a19b` |
| `torque_disturbance.m` | `156a99207d5e4b80100cb2009a5af6ab73cf3333590d859c58320fad1902a3e8` |
| `igrf14coeffs.txt` | `8f8d88403028fc4ee92c4f38d97b46e0a87e2cfc496045b43c9e26c1d6b0903c` |

Le copie di `torque_disturbance.m` e `igrf14coeffs.txt` sotto `functions/` coincidono con quelle in radice. Il [manifest iniziale](evidence/originals-before.sha256) registra anche le sette funzioni, entrambi i modelli, l'init, i quattro script di validazione, documenti, riferimenti e archivio. Il manifest finale (`evidence/originals-after.sha256`, conservato nel workspace di audit) coincide con quello iniziale per tutti gli 80 file. Anche le copie dei sorgenti e dei dati (`evidence/work-copies.sha256`, conservato nel workspace di audit) coincidono con gli originali, escluse le cache di nuova generazione.

**Ambiente registrato.** MATLAB R2026b Update 1, build 26.2.0.3433840, `maca64`, Simulink 26.2, `license('test','Simulink')=1`. I run Simulink dimostrano l'uso effettivo della licenza. `ver` elenca tra gli altri Aerospace Toolbox e Blockset, Control System Toolbox, Navigation Toolbox, Sensor Fusion and Tracking Toolbox, Statistics and Machine Learning Toolbox e Stateflow. L'inventario dei prodotti installati non certifica le singole licenze. I rami attivi provati usano MATLAB e blocchi di libreria Simulink. Il primo preflight nella sandbox aveva riportato un errore Qt/NEON e scritture MathWorks negate. I batch della review hanno richiesto autorizzazione per il solo comando MATLAB fuori sandbox.

**Controlli prima del run.** Ispezionati script e funzioni, XML dei blocchi, configurazioni e metadati dei due modelli. Nessun callback di progetto non vuoto o codice integrato di progetto rilevato nei modelli. Riferimenti a librerie standard per Cross Product e Compare To Constant. Gli script usano workspace, path, figure e il file locale IGRF14. Il caller legge anche la texture opzionale dalla directory corrente. La riga 704 dello script torque invoca `websave` solo se manca il file dati: le due copie erano già presenti e controllate prima dell'esecuzione. Nessun dato richiesto alla rete dal run. Verifica delle funzioni e dei modelli con `which -all` all'avvio, dopo il caller e dopo l'aggiunta diagnostica dei percorsi.

**Configurazione dei run.** Directory `audit/work/`, copie inizialmente identiche, `restoredefaultpath` nella sessione batch, workspace pulito fra casi, figure invisibili. Cache e code generation instradate sotto `audit/work/` con `Simulink.fileGenControl`, cartella `archive/` esclusa. Log e MAT sotto `audit/evidence/`. Nessun `savepath` e nessun salvataggio dei modelli. FOV, sampling e casi dinamici aggiungono log o sovrascritture di parametri in memoria come indicato sotto. Il cablaggio originale della pianta è stato conservato anche nelle prove diagnostiche.

### 2.1 Riproducibilità degli entry point

| Entry point | Avvio pulito con impostazioni originali | Esecuzione diagnostica |
|---|---|---|
| `SAD53_MAIN_SCRIPT.m` | **BLOCKED** alla riga 117, `SAD53_readIGRF14` non risolta. L'aggiunta alla riga 5 rende visibili solo le funzioni a livello `functions/`. | **PASS** init con il path temporaneo della sola sottocartella magnetica. L'init non invoca `sim`. |
| `ProjectSimulink_V1.slx` | **BLOCKED** da workspace freddo, fra le cause `rN_ts` assente. | **PASS** per l'avvio dopo init e arresto a 1000 s con configurazione salvata. `Simulink.findVars` dopo il run risolve `A0, BN_ts, I, m_res_B, mu, rN_ts, w0`. |
| `torque_disturbance.m` | **BLOCKED**, `addpath("functions\")` non risolve la directory macOS, `fzero` fallisce perché `nodalRateJ2` non è visibile. | **PASS** completamento con i path espliciti di `functions/` e `functions/m_mag_functions/`. Persiste l'avviso del path Windows. La copia in radice ha precedenza su quella omonima nel path. |
| Coverage, FOV, Sampling, Noise | **BLOCKED** invocando gli script da `validation/` senza preparazione, tutti si fermano su `SAD53_Sensors_Init`. | Con `SUN_SENSORS/` e `validation/` sul path, Coverage MATLAB e Noise Simulink funzionano. FOV e Sampling sono generatori di input, completati da un comando di avvio e dalla configurazione del banco nel driver. |

Evidenze [primo batch](evidence/matlab-main.log), [run modello](evidence/model.log), mappa statica del modello (`evidence/ProjectSimulink_V1-static.txt`, conservato nel workspace di audit) e mappa statica del banco (`evidence/SAD53_SunSensor_Testbench-static.txt`, conservato nel workspace di audit). Il primo tentativo del driver si era fermato su `restoredefaultpath` in uno workspace statico. Corretto il driver spostando la chiamata nel workspace base. Il primo driver arrivato all'init bloccava il run modello interrogando la cache di `findVars` prima dell'update. Il secondo driver esegue prima `sim`. Le tracce dei tentativi sono in harness-first-attempt (`evidence/matlab-harness-first-attempt.log`, conservato nel workspace di audit) e main-initial (`evidence/matlab-main-initial.log`, conservato nel workspace di audit). Entrambi erano limiti della procedura di audit e sono distinti dai blocchi degli entry point originali.

## 3. Modello fisico e confronti indipendenti

### Geometria e inerzia

Ricalcolo MATLAB con quadratura esatta di grado due su sei settori triangolari per la sezione del bus, due quote lungo lo spessore e quattro nodi per pannello. Dati di ingresso: bus 905 kg, tre pannelli da 25 kg, raggio ai vertici 0,854 m, altezza 1,85 m, pannelli 1,35 × 1,00 m a quota −0,20 m e azimut 0°, 120°, 240°. Il primo momento dà **980 kg**, apotema 0,739585695 m, raggio dei centri pannello 1,414585695 m, `rCM_B=[0;0;-0.015306122449]` m rispetto al centro geometrico. Dal secondo momento attorno al CM si ottiene `diag(482.250192297,482.250192297,442.732484935)` kg·m², errore Frobenius **4,99e−13 kg·m²** rispetto a `I` del caller. I prodotti d'inerzia si annullano per simmetria. Area delle facce laterali 1,5799 m² per faccia, base 1,8948 m², pannello 1,35 m² per lato.

La funzione `inertiaMomentsMatrix.m` usa il teorema degli assi paralleli e coincide nelle ipotesi con `archive/mia_versione_precedente/Inertia_moments.m` (confronto statico). Il PDF storico v1.0, pp. 7–8, distribuisce separatamente telescopio e CMG, usa centri pannello a 1,60 m, riporta `zG≈+0.1865 m` e propone `diag(710,700,450)` kg·m² da una configurazione di massa diversa. Questi valori sono un altro modello. Il passaggio al bus equivalente va esplicitato nella giustificazione del gruppo. Riferimenti Bernelli I, pp. interne 7–9, e volume GNC, cap. 5, pp. 228–233.

### Orbita, frame e campo magnetico

Stato `[r_N;v_N]` in km e km/s, Terra al centro, `mu=398600.4418 km³/s²`, `RE=6378.137 km`, `J2=1.08263e-3`. Epoca 20 marzo 2027, 20:25 UTC. `a=7072.137 km`, `e=0` osculatore all'epoca, `u0=π`, RAAN 157,5°. La rotazione `R3(RAAN)*R1(i)` e `v0(3)=-7.4320621 km/s` identificano il nodo discendente. Il commento in `circularStateECI.m` lo chiama ascendente. Il fit su 10 giorni calibra 98,127573° contro 98,163524° di primo ordine secolare. Il fit su 30 giorni dà uno scarto di **−1,462e−6°/giorno** rispetto a 0,985647°/giorno. È una verifica temporale interna allo stesso modello J₂. L'ora 10:30 è apparente e approssimata all'equinozio. Il periodo kepleriano è 5918,845153 s, il primo ritorno al nodo discendente stimato dai campioni è 5914,563518 s. Quota radiale rispetto a `RE` da 686,849 a 694 km. L'uscita a circa 4,932 s non è il passo interno di `ode113`.

Riferimento indipendente: gradiente cartesiano del potenziale centrale con J₂ (differenze centrate a 0,02 km), integrato con `ode45`, RelTol 2e−11, AbsTol 1e−12 sulle stesse IC. Scarti massimi su un periodo **1,58e−6 km**, **1,70e−9 km/s**. Nelle due orbite originali massimi scarti da valori iniziali **2,73e−11 km²/s²** per l'energia con J₂ e **3,64e−9 km²/s** per `h_z`. Queste sono le due invarianti pertinenti a un potenziale stazionario assialsimmetrico. Riferimenti GNC capp. 2–4 (pp. 63–75, 79–86 e 147–149), Lab 2.3 e Lab 7 p. PDF 3.

Campo: `SAD53_readIGRF14` legge 195 coefficienti, aggiornando ciascuno come `coeff2025 + (epoch-2025)*SV`. `SAD53_GMST` assume UT1≈UTC. `MagneticField_perturbation` ruota N→ECEF con `theta_G0 + omega_E*t`, valuta armoniche Schmidt geocentriche fino al grado 13, riporta il vettore in N con la trasposta. Il caller converte km→m e nT→T. Riparsing indipendente delle colonne 2025 e SV: scarto zero. Benchmark su 21 punti con ricorrenza di Legendre indipendente e gradiente cartesiano del potenziale a 10 m: scarto vettoriale massimo **1,81e−5 nT** contro campo 21,859–44,299 µT nella prima orbita. Questo confronto condivide coefficienti ed angolo di rotazione, quindi isola il calcolo del campo. Non qualifica precessione/nutazione, EOP o epoca rispetto a un riferimento esterno. Il caso esatto ai poli è rifiutato dalla funzione e resta fuori dall'orbita provata. Riferimenti Bernelli I, pp. interne 70–73, GNC cap. 2 pp. 73–75 e cap. 3 pp. 85–87, 97–99.

### Momenti ambientali · output originale e benchmark comune

**MATLAB originale in copia**, 2401 istanti su due periodi (11837,690305 s), `ode113`, RelTol/AbsTol 1e−12. Valori presi da [matlab-main.log](evidence/matlab-main.log) e torque.mat (`evidence/torque.mat`, conservato nel workspace di audit).

| Quantità originale | Risultato [N·m] | Significato |
|---|---:|---|
| GG nominale, picco / RMS | 6,699813e−5 / 5,237429e−5 | Storia con `+z_B` al Sole e rollio definito da `cross(z_N,s_N)`. |
| GG massimo teorico orientazionale | 6,700186e−5 | `3mu*(Imax-Imin)/(2*r³)`, valutato al minimo r campionato. |
| SRP griglia 1° | 1,370494e−6 | Massimo campionato in luce, θ=43°, φ=90° come stampato. |
| Drag griglia 1° | 8,107731e−7 | Massimo geometrico campionato moltiplicato per `q_max Cd`, θ=137°, φ=270°. |
| Drag con densità ×10 | 8,107731e−6 | Sensibilità lineare a densità, a parità di geometria e velocità. |
| Magnetico, limite superiore | 1,576781e−4 | `3.43 A·m² × 45.97028 µT`, perpendicolarità al campo al massimo, t=117,47 min. |

**Benchmark MATLAB di audit**, stessa traiettoria, epoca, riferimento Sun-pointing e istanti per tutti. Terna locale costruita con assi espressi in N e inseriti come righe di `A_BN`. Dipolo costante `m_res_B=3.43*[1;1;1]/sqrt(3)` A·m². Sole semplice a longitudine crescente uniforme, ombra cilindrica quando `r_N·s_N<0` e `||r_N×s_N||<RE` (34,53% dei campioni). SRP su 14 facce e drag con atmosfera corotante, nessun occultamento reciproco delle superfici. RMS per integrale trapezoidale nel tempo, P95 sui moduli campionati uniformemente. Il benchmark nominale usa il campo del progetto verificato ai 21 punti sopra. Dati in benchmark.mat (`evidence/benchmark.mat`, conservato nel workspace di audit), log in [benchmark.log](evidence/benchmark.log).

| Momento nominale | Picco [N·m] | RMS [N·m] | P95 [N·m] |
|---|---:|---:|---:|
| Magnetico | 1,404275e−4 | 1,028510e−4 | 1,369421e−4 |
| Gravity gradient | 6,699813e−5 | 5,237429e−5 | 6,677434e−5 |
| Drag | 8,070925e−7 | 6,088565e−7 | 7,984240e−7 |
| SRP | ≈0 | ≈0 | 0 |

- **GG.** Con il versore radiale in B vale `M_GG=(3mu/r³) rhat_B×(I*rhat_B)`. Si annulla sugli assi principali, la componente z è nulla per `Ixx=Iyy`. Il benchmark e la storia originale concordano entro 3,93e−19 N·m per componente. Bernelli I p. interna 63, GNC 241–244, Lab 6 p. PDF 4 e Lab 7 p. 5.
- **SRP.** `P=1358/c`, incidenza positiva, termini assorbito/riflesso nella forma di Bernelli, e braccio `r_F−r_CM` una sola volta nello script comparativo. Per la sola faccia +x con Sole +x, `F_x=-1.1212056e-5 N` e `M_y=-1.7161311e-7 N·m`. Dal retro, coppia zero. In assetto nominale i contributi allineati e simmetrici si cancellano. Griglie 1°, 0,5°, 0,25°: 1,37049404e−6, 1,37058451e−6, 1,37059619e−6 N·m. La stabilità al raffinamento quantifica la griglia, mentre ottica, penombra e shadowing geometrico rimangono ipotesi. Bernelli I pp. interne 85–87, GNC pp. 89–91 e 246–247, Lab 7 p. PDF 4.
- **Drag.** Verificati 3,10e−17 e 2,82e−17 g/cm³ a 690 e 700 km nella tabella di Bernelli I (PDF p. 85), conversione ×1000 e interpolazione locale esponenziale. A 694 km, 2,984810e−14 kg/m³. `v_rel=v_N−omega_E×r_N`, 7604,303 m/s di massimo, `q_max=9.194717e-7 Pa`, `Cd=2.6`. La forza è opposta alla velocità relativa. Poiché è parallela per tutte le facce, si possono sommare i bracci pesati prima del prodotto vettoriale. Griglie 1°, 0,5°, 0,25°: 8,10773113e−7, 8,10816669e−7, 8,10827671e−7 N·m. Lo scenario ×10 resta circa un fattore 8,3 sotto il picco di GG. La legge di densità non rappresenta una previsione meteorologica spaziale e viene leggermente estrapolata sotto 690 km. Bernelli I pp. interne 82–84, GNC pp. 87–89 e 245–246.
- **Magnetico.** `m_B×(A_BN B_N)` fornisce coppia nulla con dipolo parallelo e il modulo `mB` con dipolo perpendicolare. L'attribuzione di `3.5e-3 A·m²/kg` a Class II non spinning è confermata dalla [NASA SP-8018, tabella IV](https://ntrs.nasa.gov/api/citations/19690020961/downloads/19690020961.pdf#page=20). Applicabilità e direzione restano assunzioni. Per la stessa direzione del benchmark il picco scala linearmente con la norma e scende sotto quello di GG a circa 1,64 A·m². Cambiare direzione cambia anche la storia. Lab 7 p. PDF 6 e GNC pp. 244–245.

La graduatoria GG + magnetico è sostenuta per la traiettoria e i parametri provati, anche confrontando gli inviluppi sotto lo scenario di densità ×10. Restano da confrontare le storie in de-tumbling/slew, l'incertezza ottica e atmosferica e le direzioni alternative del dipolo. Un picco di inviluppo non sostituisce la coppia nominale al medesimo istante.

### Dynamics, Kinematics ed Environment

Equazioni di riferimento: `I*dot(w)=M_ext−w×(I*w)` in B, `dot(A_BN)=−[w]×*A_BN`. In `Governing Equations` il cross calcola `(I*w)×w`, l'Add somma `M_ext`, il Product matriciale esegue la divisione a sinistra da `I`. Nei due rami attivi, `Enviroment/Gravity_Gradient` (831) usa `rN_ts` e la DCM normalizzata, e `Magnetic_torque` (931) usa `BN_ts` e lo stesso frame. `rN_ts` e `BN_ts` coprono [0,5918,845153 s]. `vN_ts` non è un ingresso attivo nel modello. Sommatore top-level SID 862 verso `TotalTorque`; `w` raggiunge l'Inport 68 ma il Demux 88 riceve il Constant4 SID 929.

Il normalizzatore SID 69 applica `C_n=1.5*C−0.5*C*C’*C`; l'integratore riceve `−[w_imposta]×*C+(C_n−C)`, con rilassamento implicito di 1/s se il tempo è in secondi. Il log originale `A` è pre-normalizzazione. I log diagnostici qui misurano `C_n` fornita ai momenti. Bernelli I pp. interne 28–29, 36–38, GNC cap. 5 pp. 210–211, 224–226 e 232–234, Lab 3 e Lab 4.

| Prova Simulink | Condizioni e valori misurati |
|---|---|
| Salvata | IC caller, `w0=[0;0;0]`, `A0=[0 0 -1;0 1 0;1 0 0]`, `A0*[1;0;0]=[0;0;1]`, ode4, 0,1 s, 1000 s. |
| Estesa | Stesse IC e cablaggio, log aggiunti, stop `T`, passo uniforme `T/ceil(T/0.1)` ≈ 0,099999073 s. Scarti GG 3,19e−19 e magnetico 6,64e−20 N·m, picchi rispettivi 6,699884e−5 e 1,507953e−4 N·m. Residuo derivata centrata di Eulero 1,56e−13 rad/s². Massimo `norm(w)=1.82366e-4 rad/s`; la DCM segue 0,01 rad/s con scarto max 7,19e−13 in norma Frobenius. Errori max `norm(CCᵀ−I,F)=9.42e-16` e `abs(det(C)−1)=6.66e-16`. Nessuna extrapolazione dei dati. |
| Torque-free | 120 s, 0,1 s, `mu=0` per il ramo GG e `m_res_B=0`, `w0=[.018;-.011;.03]` rad/s, `A0` caller e velocità cinematica salvata. Soluzione analitica assialsimmetrica `w_x+i*w_y=(w_x0+i*w_y0)*exp(i*a*t)`, `a=(I_z−I_x)*w_z0/I_x`. Max errore `w` 5,65e−17 rad/s, deriva energia 1,67e−16 J e modulo di H 3,55e−15 N·m·s. Deriva vettoriale `Cᵀ*I*w` **8,90 N·m·s**. |
| Coppia nota e rami | 120 s, 0,1 s, `A0=I3`, Constant4=0 e `w0=0`. Campo fisso +y 30 µT, dipolo +x 2 A·m², GG zero. Si ottiene `M=[0;0;6e-5]` N·m e errore massimo su rampa `w_z=M_z*t/I_z` 4,3e−19 rad/s. Campo +x: `M=w=0`. GG separato, r fisso a 7072,137 km, dipolo zero: su +x coppia nulla, con r inclinato 45° verso +z `M=[0;6.67988184e-5;0]` N·m, residuo osservato zero. La DCM fissa serve a imporre la geometria del test. |
| Rotazione nota e passo | Torque-free, 120 s, `w0=[0;0;.07]` e Constant4 uguale. `A_ref=exp(−[w]×t)*A0`. A passi 0,2 / 0,1 / 0,05 s, max errore Frobenius 3,7411e−9 / 2,3684e−10 / 1,4841e−11 (rapporti 15,8 e 16,0, ordine circa 4). A 0,1 s errori ortogonalità/determinante sotto 8e−16. Stress a 1 / 2 / 4 s: errori di DCM 1,02e−7 / 5,97e−4 / 2,76. A 4 s errore di ortogonalità 1,23 e del determinante 0,867. |

**Ramo SRP commentato.** In tutte e 14 le facce del modello, `Sum2` sottrae `rCM_B` da `rF_*`, già convertito in braccio nelle righe 330–348 del caller. Questo raddoppierebbe, per esempio, il modulo del momento della faccia laterale +x nell'incidenza normale. `SRP` SID 382 comprende una sorgente di Sole, ma è commentato e non connesso al sommatore. L'uscita chiamata `rN` SID 854 riceve il versore solare, mentre la vera posizione proviene da `rN_ts`. Il ramo non comprende il gate di eclissi e il modello attivo non rende disponibile un segnale Sole/luce per i sensori. La traccia statica SRP (`evidence/srp-static.log`, conservato nel workspace di audit) elenca tutte le 14 connessioni. Il ramo è rimasto commentato durante i run.

### Sun Sensors

Catena verificata: `s_B=A_BN*s_N`, `s_S=A_SB*s_B`, `alpha_x/y=atan2d(s_x/y,s_z)`. DCM delle cinque unità ortonormali e destrorse dagli assert di init a 1e−12. SS1 verifica soglie indipendenti ±64° e `s_z>0`; SS2–SS5 usano il prodotto scalare con soglia `cosd(64°)`. Il flag ideale combina FOV e illuminazione. L'elettronica SS1 campiona flag e angoli a 0,1 s, aggiunge rumore con seed 101/102 e annulla gli angoli se il flag campionato vale zero. Nel modello salvato `A_BN=eye(3)`, illuminazione da Step 100,45 s e input dal `timeseries` `Sun_N_test_ts`.

| Evidenza | Configurazione e risultato |
|---|---|
| Copertura MATLAB | Script originale, 50.000 direzioni Fibonacci, cinque rettangoli, tre pannelli sottili. **100%** prima e dopo pannelli, zero raggi validi ostruiti per ogni unità. Molteplicità 1/2/3: 26106/22938/956. |
| Copertura numerica indipendente Python | Stesso montaggio, test FOV sulle pendenze e intersezione raggio–rettangolo. Replica i conteggi MATLAB. Configurazione mista del banco in proiezione geometrica: a 50.000 direzioni 29016/20842/142, a 500.000 290122/208453/1425, sempre zero scoperte con questi pannelli. Circa 58% a copertura singola nel caso misto, quindi nessuna ridondanza completa a guasto singolo. Controllo continuo senza ostacoli: l'asse migliore fra i tre equatoriali e i due polari dista al massimo `atan(2)=63.435°`, meno del cono inscritto da 64°. Restano da provare bus, staffe, tolleranze e ingombri reali. |
| FOV SS1 Simulink | Script input, 5 s, `dt_test=0.01 s`, ZOH dell'ingresso, luce sempre attiva nell'intervallo, rumore a zero. Per verificare la catena N→B si imposta una DCM nota non identità e si ruotano gli ingressi lasciando invariati gli angoli fisici. Esiti ai tempi 0,5–4,5 s: validità [1 1 0 0 1], angoli rispettivamente (0,0), (63,63), (0,0), (0,0), (−30,20)°. Errore max 1,42e−14°. |
| Frontiere SS1 e SS4 | Otto ingressi costanti a tratti, 8 s, `dt_test=0.01 s`, rumore a zero, `A_BN=I3`. SS1 a 63,999°, 64,001°, lato posteriore e raggi radenti. SS4 sull'asse, all'angolo rettangolare (63°,63°), poi a 63,999° e 64,001° su un piano. Flag SS1 [1 0 0 0] e SS4 [1 0 1 0]. Risultati in [sensor-edges.log](evidence/sensor-edges.log). |
| Sampling SS1 Simulink | 4 s, solver FixedStepDiscrete 0,01 s, rampa 10+5t e 5+2t gradi, rumore originale, Step in memoria a 2,45 s. Primo flag zero a 2,50 s, flag a 2,45 s ancora 1, angoli zero dopo 2,50 s. Errore intervallo campioni 3,61e−16 s. Con log a 0,01 s, nessuna variazione X fra tick. Max residuo in luce X/Y 0,0236°/0,0187°. |
| Noise SS1 Simulink | Configurazione salvata, direzione (10°,5°), 102 s, solver fixed discrete 0,01 s, Step 100,45 s, 1005 campioni in luce e 16 da 100,5 s. Medie −0,000082/+0,000035°, std 0,010076/0,009946°, varianze 0,00010153/0,00009892 deg², correlazione +0,062310. Intervallo campioni entro 8,52e−15 s, angoli azzerati in tutti i campioni in eclissi. Risultati coincidono alle cifre pubblicate con lo storico. |

Datasheet Leonardo MM07948 1-17 (2017), p. 2, dà FOV 128°×128° ridimensionabile, refresh 10 Hz, accuratezza <0,02° a 2σ e risoluzione <0,005°. La scelta di convertire l'accuratezza in rumore bianco a σ=0,01° per asse è un'ipotesi. Risoluzione, bias, disallineamento, latenza e non linearità non sono parametrizzati separatamente. Il datasheet elenca 3000–40000 km e riporta anche heritage ISS/GOCE. Va qualificata la variante effettiva per 694 km. Riferimenti Bernelli II pp. interne 1–9 e sezione Attitude determination, GNC cap. 6 pp. 259–269 e 291–297, Lab 8 pp. PDF 3–7 e Lab 9 pp. 3–5.

**Contratto per futura integrazione.** L'ambiente fornisce `s_N` unitario satellite→Sole e flag illuminazione datato. Il generatore sensore usa la DCM vera per produrre `{t_k,valid_sampled,alpha_x,alpha_y,i}`. L'estimatore riceve solo dati misurati, usa la calibrazione `A_SB(:,:,i)'` con `normalize([tan(alpha_x);tan(alpha_y);1])` e scarta i campioni invalidi. Un solo vettore lascia il rollio attorno al Sole indeterminato, anche con più sensori solari. Con un secondo vettore verificare separazione angolare, sincronizzazione e comportamento in eclissi. SS4 è la sede nominale in puntamento +z_B e va caratterizzato prima del suo uso per la prestazione.

## 4. Registro dei rilievi

**Certezza** indica la natura della prova. **Priorità** esprime l'impatto sul progetto e sulla prossima integrazione. Le soglie riportate di seguito sono criteri di verifica ingegneristica locali, salvo i requisiti espliciti del corso.

| ID / priorità | Stato e posizione | Conseguenza | Correzione proposta e prova di accettazione |
|---|---|---|---|
| V-01 · **critical** | **FAIL**, statica e Simulink. `Kinematics` SID 67, 68/88/929. Bernelli I 28–29, 36–38. | La DCM non rappresenta il moto della dinamica. `H_N` varia di 8,90 N·m·s a coppia nulla. | Separare fixture a velocità imposta e plant operativo. Dopo approvazione provare `omega_B` dinamica all'ingresso del Demux e ripetere torque-free non banale, coppia nota, confronti a passo dimezzato e integrazione su un'orbita. |
| V-02 · **major** | **FAIL** durata salvata, statica più simulazione. `configSet0.json` StopTime=1000, caller 350–352. Corso p. 3. | 16,9% del periodo impostato. Il run esteso copre una rivoluzione ma conserva V-01. | Usare una durata coerente con il periodo e copertura temporale esplicita di tutti gli input. Verificare t finale, ritorno orbitale e assenza di extrapolazione. |
| V-03 · **major latente** | **Statico**, SRP SID 382 e `Sum2` di tutte le 14 facce, caller 330–348. Bernelli I 85–87, Lab 7 p. 4. | Sottrazione doppia del CM se si riattiva il ramo. Momenti in ombra possibili senza gate. | Definire un unico contratto centri o bracci. Verificare una faccia ±x, somme vettoriali su 14 facce, eclissi e separazione dell'interfaccia solare. |
| V-04 · **major** | **BLOCKED** avvio pulito, run eseguiti. Caller 5/117, torque 5/41/704, init richiamato dagli script validation. Lab 2.2 pp. PDF 4–5. | Dipendenze fisicamente presenti, risoluzione e riproducibilità dipendono da path/cwd. Possibile download implicito a file assente. | Definire setup portabile con `fullfile`, directory esplicite, errore informativo per dato assente e entry point univoci. Ripetere da sessione fredda e da due cwd. |
| V-05 · **design choice** | **PASS condizionato** a parametri e scenario, MATLAB. `torque_disturbance.m` §§4–7, benchmark comune. Corso p. 3, GNC cap. 5. | La motivazione ha ora valori riproducibili. L'incertezza del dipolo e l'assetto possono alterare il margine. | Ratificare parametri e scenari. Misurare o delimitare dipolo e confrontare picco/RMS/P95 in detumble e slew con densità e ottica concordate. |
| V-06 · **major** | **Statico**, `Enviroment/SRP` commentato, SID 854 chiamato `rN`, manca gate. Lab 8/9, GNC pp. 73–75, 291–297. | I sensori non possono ricevere Sole e illuminazione coerenti dal modello principale. L'etichetta può far scambiare Sole e posizione. | Rendere indipendenti ephemeris e flag dalla selezione dei momenti. Nominare e dimensionare i segnali e verificare ingressi/uscite d'ombra con casi geometrico/temporali. |
| V-07 · **minor** per SS1 / **major** per suite | **PASS** SS1 nei test, statica e verifica SS4. SS2–SS5 SID 117/137/157/177 e 217/227/237/247. Lab 8, datasheet p. 2. | Il test Coverage a cinque rettangoli sovrastima la ridondanza del banco misto. SS4 nominale non ha errori hardware modellati. | Fissare livello di fedeltà per unità, esplicitare variante S3, modellare montaggio e incertezze. Riprovare asincronia, angoli di bordo, seed per unità e guasto singolo. |
| V-08 · **design choice** | **PASS** la geometria iniziale, **FAIL** coerenza di `omega` con V-01. Caller 39–50, banco dinamico. GNC pp. 210–211 e 224–226. | `A0` punta correttamente al Sole t=0. `w0=0` descrive un caso vicino al puntamento, con IC diversa da un detumble. | Definire IC per ciascuna fase, riferimento completo a tre assi e metriche. Verificare orientamento, velocità iniziale e errori rispetto al riferimento per ogni fase. |
| ORB-01 · **minor** | **Statico + numerico**, `circularStateECI.m` commento su `u0`; caller 24/57. GNC cap. 4 pp. 147–149. | Errore di commento sul nodo. LTDN approssimato apparente può divergere dall'ora media richiesta. | Correggere commento dopo revisione. Ratificare frame, epoca e tipo di ora locale, poi confrontare con riferimento indipendente al crossing. |
| MAG-01 · **design choice** | **PASS** sintesi su casi provati, **non verificato** frame di precisione. `MagneticField_perturbation.m` 29–54 e 63–78. GNC cap. 2 pp. 73–75. | UT1≈UTC e rotazione semplice limitano accuratezza assoluta. Singolarità polare esplicita. | Stabilire accuratezza necessaria anche per magnetometro. Confrontare posizioni e vettori con implementazione esterna a frame dichiarato, inclusi casi limite polari se rilevanti. |
| NUM-01 · **minor** | **PASS** al passo nominale nel caso isolato, **FAIL** stress 4 s. `Kinematics/Sum` SID 109, ode4. Bernelli I p. 29, Lab 2.1 e Lab 4. | Rilassamento tramite aggiunta di `C_n−C` alla derivata, sensibile a passo e IC; vicino a SO(3) la correzione funziona. | Documentare la scala temporale, tracciare DCM grezza e normalizzata e fare analisi di passo per i rate di manovra. |
| GEO-01 · **design choice** | **PASS** matematica del modello equivalente, **non verificato** mass budget fisico. `inertiaMomentsMatrix.m`, PDF storico pp. 7–8. Bernelli I 7–9. | L'allineamento degli assi principali e la cancellazione di alcune componenti risentono della simmetria assunta. | Ratificare mass budget e frame con il gruppo, calcolare la sensitività di GG e della dinamica a prodotti d'inerzia o offset plausibili. |
| SS-01 · **major** se requisito hardware | **Statico**, datasheet p. 2, init 16–40. Lab 8 e GNC 259–269. | Qualificazione LEO non dimostrata; un modello di rumore non è specifica di bias/risoluzione. | Acquisire dati di variante, mappa ottica e budget di errore. Verificare risoluzione, bias, latenza e condizioni di volo prima di rivendicare la prestazione del sensore. |

## 5. Registro delle prove e criteri

`PASS` si riferisce al criterio della riga. `FAIL` è uno scostamento osservato dal criterio. `BLOCKED` indica un entry point che si arresta prima della prova prevista. `NOT RUN` indica un caso senza esecuzione. Identità e parametri dei sorgenti sono quelli dei manifest e delle §§2–3. I limiti numerici sotto sono sufficientemente più stretti delle scale fisiche dei casi e servono a rilevare errori di unità, segno, frame o campionamento. Non sono requisiti di missione. Il ricalcolo MATLAB e quello Python sono contrassegnati come benchmark.

| ID | Metodo e configurazione | Criterio | Risultato / stato / evidenza |
|---|---|---|---|
| A-01 | SHA-256 prima/dopo, script e modelli e resto del workspace | Quattro hash di trasferimento esatti e nessun cambiamento negli originali | **PASS**, manifest §2 |
| A-02, TQ-01 | MATLAB/Simulink path freddo poi temporaneo, §2.1 | Risoluzione autentica e completamento degli entry point | **BLOCKED** puri, **PASS** run diagnostici dove definiti. `matlab-main.log`, `model.log` |
| TQ-02 | MATLAB originale e benchmark quadratura + gradiente/ode45, §3 | `norm(ΔI,F)<1e-8 kg·m²`; 2401 istanti; errore posizione <0,01 km, velocità <1e−5 km/s; errore fit 30 giorni <1e−4°/giorno | **PASS**. 4,99e−13 kg·m², 2401, 1,58e−6 km, 1,70e−9 km/s, −1,462e−6°/giorno. `caller.mat`, `torque.mat`, `benchmark.log` |
| TQ-03 | GG nominale MATLAB e casi asse/45° Simulink, §3 | Errore vettoriale <1e−12 N·m, valore nullo sull'asse, picco nominale ≤ massimo teorico | **PASS**. Scarto 3,93e−19 N·m, casi limiti esatti, 6,699813e−5 ≤ 6,700186e−5 N·m. `benchmark.log`, `model.log` |
| TQ-04 | SRP benchmark MATLAB, fronte/retro e griglie 1/0,5/0,25° | Retro zero, segno della faccia +x corretto, variazione 1→0,25° <1% | **PASS** per lo script analitico e la griglia, 0,0075%, `benchmark.log`. **NOT RUN** per SRP Simulink inattiva e occultamenti reciproci |
| TQ-05 | Drag benchmark MATLAB e script, griglie, densità ×10 | Vettori e unità coerenti con `v_rel` e forza opposta, variazione 1→0,25° <1%, proporzionalità a ρ | **PASS** nel modello assunto. +0,0067% da 1° a 0,25°, 8,107731e−7→8,107731e−6 N·m. `torque.mat`, `benchmark.log` |
| TQ-06 | Campo benchmark MATLAB su 21 punti, coppia nota e parallela Simulink | Errore campo <1 nT con medesimi coefficienti/frame, momento <1e−12 N·m dal riferimento | **PASS**. Max 1,81e−5 nT e momenti prescritti riprodotti. Verifica frame esterna **NOT RUN**. `benchmark.log`, `model.log` |
| TQ-07 | MATLAB confronto omogeneo sulle due orbite nominali, §3 | Picco/RMS/P95 calcolati sui moduli delle quattro storie nelle stesse condizioni | **PASS** copertura del confronto nominale. Manovre e sensitività ottica **NOT RUN**, dipolo scalato analiticamente, densità ×10 dallo script. `benchmark.mat` |
| TQ-08a | Simulink pianta salvata e run esteso, ode4, §3 | Momenti attivi entro 1e−12 N·m dal benchmark vettoriale, Eulero entro 1e−10 rad/s² al passo dato | **PASS** equazioni dei rami attivi e dinamica, scarti §3. `model-baseline.mat`, `model-long.mat` |
| TQ-08b | Simulink libera, 120 s, IC non nulla, §3 | Errore `w<1e-10 rad/s`, energia <1e−8 J, `H_N` vettoriale <1e−6 N·m·s | **PASS** Eulero isolata. **FAIL** coerenza DCM e invariante inerziale, 8,90 N·m·s. `model-torque-free.mat` |
| TQ-08c | Simulink rotazione e passo, 120 s, §3 | A 0,1 s `ΔC_F<1e-7`, errori di ortogonalità/det <1e−8; rapporti di convergenza >8 al dimezzamento | **PASS** localmente, 2,37e−10 e rapporti 15,8/16. **FAIL** stress 4 s con stessi limiti. `model-convergence.mat` |
| TQ-08d | Simulink durata | Almeno una rivoluzione per la prova finale del corso | **FAIL** modello salvato 1000 s. **PASS** copertura temporale prova estesa 5918,845 s, **FAIL** accoppiamento comprovato in TQ-08b. |
| SS-C | MATLAB Coverage e benchmark Python rettangolare/misto | Zero direzioni senza visibilità e conteggi coerenti sul campione. Copertura al guasto singolo richiederebbe almeno due sensori sempre | **PASS** campione senza guasto. Ridondanza completa assente. `coverage.mat`, `coverage-independent.log` |
| SS-F | Simulink FOV e frontiere | 5 coppie entro 1e−9°, validità esatta. Frontiere a ±0,001° su un piano, retro e radente | **PASS** SS1. SS4 accetta asse e caso appena dentro, esclude l'angolo rettangolare e il caso appena fuori per il suo cono. `sensor-fov.mat`, `sensor-edges.mat` |
| SS-S | Simulink sampling, 41 tick e log più rapido | `ΔTs<1e-10 s`, hold senza variazione tra tick, invalidità al primo tick dopo Step, zero successivo. Residuo in luce <0,04° su questa breve rampa, margine 4σ | **PASS**, 3,61e−16 s, hold zero, invalidità a 2,50 s, max residuo 0,0236°. `sensor-sampling.mat` |
| SS-N | Simulink Noise con seed 101/102 fissi | Per N=1005: `abs(μ)<0.001°` (≈3,2 errori standard), std [0,009;0,011]°, `abs(corr)<0.10` (≈3 errori standard), intervallo entro 1e−10 s, eclissi zero esatto | **PASS** sul campione, statistiche §3. Nessuna inferenza di indipendenza dal solo coefficiente. `noise.mat`, `matlab-main.log` |
| INT-01 | ADCS completo, attuatori e controllo | De-tumbling, slew, puntamento stabilizzato, confronto controllato/libero e statistica | **NOT RUN**, integrazione fuori dal perimetro di versione ricevuta. |

## 6. Matrice dei requisiti

Fonte di assegnazione generale `00 - Instructions for projects.pdf`, pp. 2–6. Le specifiche del gruppo vengono dal README rev. 4 e dal materiale storico, pp. 2–3. Il valore P95 è un requisito proposto dal gruppo.

| Requisito | Evidenza acquisita | Gap per chiusura |
|---|---|---|
| Satellite large (>500 kg) | 980 kg con modello equivalente | Ratificare mass budget e geometria |
| Cinematica in DCM | DCM N→B verificata per una rotazione imposta | Far evolvere la DCM con `omega_B` fisica e verificare invarianti |
| Due perturbazioni motivate | Confronto originale e nominale, implementazione attiva GG e magnetico verificata per i vettori | Ratificare ipotesi e verificare scenari di manovra |
| Un'orbita completa | Input disponibili per T; run diagnostico raggiunge T e supera il primo ritorno al nodo | Configurazione operativa e plant accoppiato da verificare su almeno un'orbita |
| Sensore assegnato (Sun sensor) | Banco SS1 funzionante, init DCM e geometria a cinque sensori | SS4 e resto della suite, Sole/eclissi e scambio campionato con stima |
| Attuatore assegnato (CMG) | Solo ipotesi storiche e massa assorbita nel bus | Acquisire modello cluster, steering, saturazioni, energia/momento e singolarità |
| Determinazione | Modello misura solare isolato; proposta TRIAD | Acquisire gyro/magnetometro, stimatore, gestione qualità ed eclissi |
| De-tumbling e slew | Fixture analitiche di rotazione e coppia | Definire IC e metriche, leggi e casi di manovra |
| Puntamento a tre assi | Allineamento iniziale `+z_B`, riferimento solare nominale per il solo confronto coppie | Definire rollio di riferimento operativo, controllore, stima e azione attuatore |
| Confronto con/senza controllo e almeno una metrica statistica | Statistiche dei disturbi e del rumore disponibili a supporto | Su orbita e condizioni identiche, usare verità separata dalla stima e confrontare errore di puntamento, slew, settling e sforzo |
| P95 solare ≤0,5° post acquisizione in luce | Target proposto, evidenza di prestazione assente | Concordare maschera luce, t di acquisizione, statistica, casi e numero di run |

## 7. Ordine di lavoro proposto e consegne da acquisire

1. **Portabilità e pianta.** Stabilire entry point canonici e risolvere V-04. Chiarire scopo del Constant4, approvare il cablaggio operativo e mantenere una fixture separata. Ripetere i casi analitici e le invarianti con la DCM accoppiata, poi ricalcolare l'orbita intera a più passi.
2. **Ambiente e selezione dei momenti.** Ratificare frame, epoca, LTDN, parametri del dipolo e motivazione dei due momenti. Provare robustezza a ottica, densità, dipolo e manovre. Definire `s_N` e `sunVisible` e verificarne la temporizzazione. Se il gruppo decidesse di riprendere SRP, chiudere V-03 prima del collegamento.
3. **Sensing e determinazione.** Consolidare montaggi, SS4, incertezze e FOV. Verificare l'interfaccia misura con flag e timestamp. Acquisire gyro/magnetometro e verificare riferimenti e osservabilità prima del banco TRIAD e della logica di eclissi.
4. **CMG e controllo.** Acquisire limiti effettivi e modello attuatore. Come in Lab 10/11, verificare prima azione comandata con sensori ideali, poi attuazione effettiva e sensori reali. Confrontare libero/controllato con IC, finestra e disturbi identici, su almeno un'orbita. Valutare singolarità CMG, saturazioni e casi di guasto. Consultare Bernelli III pp. interne 60 e seguenti, Dozio §16.2.7–8, GNC cap. 7 pp. 366–369.

**Da recuperare dai colleghi:** commit o ZIP di provenienza verificata e log originali della selezione, dati e classifica di dipolo/ottica/densità, mass budget e disegno di montaggio, decisione su frame/epoca/rollio, specifica effettiva Leonardo S3 per LEO e mappa FOV. Per i sottosistemi non acquisiti occorrono sorgenti, datasheet, parametri, frame e unità, sample time, casi di test e limiti del gyro, magnetometro e cluster CMG. Concordare profili di detumble/slew, criterio di acquisizione, metrica P95 e intervalli statistici.

**Affermazioni documentali da aggiornare dopo revisione.** README e Technical Baseline riportano l'acquisizione di funzioni/IGRF14 e dei finali Validation come pendente in alcuni paragrafi. Il filesystem e gli hash attestano la presenza, mentre il path pulito rimane bloccato. Verification V-04/V-05 e Decision Log devono distinguere acquisizione, esecuzione con path temporaneo e nuovo confronto numerico. Verification V-01/V-02/V-07 passano dall'evidenza storica o statica alle misure di questa review, con configurazioni e copertura esplicite. Conservare il PDF imaging/nadir e gli altri risultati storici come contesto separato. Non attribuire i nuovi valori alla collega o a una revisione precedente.

## 8. Fonti e riproduzione

- **Prescrizioni:** `references/course/project_instructions/00 - Instructions for projects.pdf` pp. 2–6 e `SAD53_Audit_Prompt.md` rev. 2.0. Documentazione di confronto in `docs/` rev. 4.0 e `SAD_Laboratory_Knowledge.md` §§2–6.
- **Bernelli:** Lecture Notes I, pp. interne 7–9, 28–29, 36–38, 63, 70–73, 82–87. La tabella densità a p. PDF 85 usa g/cm³. Parte II, pp. interne 1–9 e Attitude determination per sensori e direzioni indipendenti. Parte III, pp. 60 ss. per attenuazione dei disturbi e de-tumbling. Dozio §16.2.7–8 per PID e compromessi su derivata e rumore, da valutare più avanti.
- **Laboratori:** Lab 2.1 e 2.2 per passo e caller, 2.3 per propagazione e discreto, Lab 3 per Eulero libero, Lab 4/5 per cinematica e casi di rotazione, Lab 6 p. 4 per GG, Lab 7 pp. 3–7 per forze, bracci, magnetico e sensi dei cross product. Lab 8 pp. 3–7 e Lab 9 pp. 3–5 per catena misura/stima, Lab 10 pp. 10–13 per azione effettiva dell'attuatore, Lab 11 pp. 3–6 per prove progressive di controllo. Numeri di pagina PDF per le slide.
- **Pesce, Colagrossi e Silvestrini (a cura di), Elsevier 2023:** `references/books/Modern Spacecraft Guidance, Navigation, And Control. From System Modeling To AI And Innovative Applications.pdf`. Capitoli e pagine stampate richiamati nei confronti sopra. La Fig. 1.2 (p. 18) separa sensori, navigazione, guida/controllo e plant. Gli schemi 7.9 (p. 364) e 7.15 (p. 375) mostrano rispettivamente il controllo del motore di una ruota di reazione e un magnetorquer con conversione tensione/corrente. Illustrano come distinguere il comando dall'azione effettiva nella futura prova CMG. Il cap. 11, pp. 650–652, separa fedeltà di plant, simulazione ed esecuzione dell'algoritmo; le pp. 663–665 descrivono tracciabilità e verifica funzionale MIL. Gli schemi del libro sono stati consultati come riferimenti, senza importare modelli eseguibili.
- **Hardware e storico:** Leonardo MM07948 1-17 p. 2, NASA SP-8018 tabella IV e `references/historical_mission/Specifiche_Missione_Satellite_SAD_Gruppo53.pdf` v1.0, pp. 2–8.

**Artefatti.** `audit/work/` contiene snapshot di prova e cache isolate. `audit/tools/` contiene `svr_run.m`, `svr_second.m`, driver dinamica/sensori, benchmark, script di lettura SLX/PDF e geometria Python. `audit/evidence/` contiene i manifest, i due inventari SLX, l'inventario delle connessioni SRP, gli hash dei driver MATLAB, log batch e log tematici, ed evidenze MAT: `caller`, `torque`, `coverage`, `noise`, `sensor-{fov,sampling,edges}`, `model-{baseline,long,torque-free,known-torque,convergence}` e `benchmark`. I log con suffisso `initial` e `matlab-harness-first-attempt.log` conservano i tentativi precedenti. Il primo benchmark contava anche il crossing numerico a t≈0, escluso nella ripetizione riportata. Le estrazioni PDF in `evidence/sources/` sono materiale di consultazione, con pagine identificate da PDFKit.

Per ripetere i batch da un Terminale macOS, con la stessa struttura di copie e i coefficienti già presenti, eseguire in ordine. Il secondo batch legge gli output MAT del primo. Eseguire i batch in una copia della cartella di audit per conservare questi log e MAT.

```sh
cd "<HOME>/Desktop/MATLAB/PROGETTO SAD/audit/work"
/Applications/MATLAB_R2026b.app/bin/matlab -batch "addpath('../tools'); svr_run"
/Applications/MATLAB_R2026b.app/bin/matlab -batch "addpath('../tools'); svr_second"
```

Dalla radice del progetto il benchmark geometrico si ripete con `python3 audit/tools/coverage_independent.py` (NumPy). Gli esiti del report derivano dai controlli misurati sui log ed evidenze, perché il completamento generico del driver non equivale al superamento dei criteri della §5.
