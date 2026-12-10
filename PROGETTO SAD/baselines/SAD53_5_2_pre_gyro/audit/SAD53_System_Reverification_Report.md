# SAD-53 · System Reverification

> Copia per il checkpoint. Le evidenze selezionate sono collegate. Gli artefatti citati come conservati nel workspace di audit sono consultabili presso il gruppo.

**Data di verifica: 3 dicembre 2026**

## Esito e perimetro

La **pianta accoppiata supera la riverifica** per il caso libero, il caso a coppia prescritta e la singola orbita nominale con gravity gradient e momento magnetico. Al passo operativo di 0,1 s la deriva massima del momento angolare inerziale nel caso libero è **7,18×10⁻¹¹ N·m·s**, rispetto agli **8,90 N·m·s** dell'audit con cinematica scollegata da `omega_B`.

Il banco **SS1–SS5** soddisfa i criteri su rumore, mantenimento fra acquisizioni, uscita dall'eclissi, FOV lontano dalla soglia e copertura campionata. Il test di **inclusione esatta** della frontiera ha rilevato **14 rifiuti** per arrotondamento su SS1 e SS3. La pianta e il banco sono idonei come base per la successiva integrazione in simulazione. La gestione esplicita della frontiera FOV, l'interfaccia con l'estimatore e la verifica del montaggio fisico rimangono temi aperti. Il giudizio riguarda i sottosistemi provati e le condizioni indicate.

## 1. Identità e ambiente

MATLAB R2026b Update 1, build 26.2.0.3433840, `maca64`, Simulink 26.2, controllo licenza 1. Batch macOS fuori sandbox con autorizzazione per i comandi diagnostici. Sorgenti e dati copiati da quelli operativi in `audit/reverification/work/`. Cache e prodotti di generazione restano nella copia, con directory distinte per batch. Le modifiche di connessioni, seed, passo, segnali d'ingresso e logging per i test esistono solo in memoria.

Il preflight (`reverification/evidence/preflight.txt`, conservato nel workspace di audit) registra gli hash della copia e l'ispezione dei file modello. Nei due SLX non sono emersi callback di progetto o blocchi custom eseguibili. Il fallback di rete di `torque_disturbance.m` resta condizionato all'assenza del file IGRF14. Il file è stato verificato prima dell'avvio e letto dalla copia locale. `archive/`, cache pregresse, `.slxc` e autosave sono esclusi dai run. Si verificano i file `.slx` salvati, identificati anche nel [Correction Report](SAD53_Correction_Report.md).

Fonti usate per i criteri: Bernelli, Lecture Notes I, pp. interne 28–29 (verso DCM, cinematica, normalizzazione), 36–38 (Eulero e conservazione), 63 e 70–73 (GG e magnetico). Lab 3, task 2 per il caso simmetrico, Lab 2.1 per solver e passo, Lab 4 per cinematica e Lab 8, pp. PDF 3–7, per separazione misura ideale, rumore e sampling. A cura di Pesce, Colagrossi e Silvestrini, *Modern Spacecraft Guidance, Navigation, and Control*, Elsevier 2023, pp. stampate 210–211, 224–226 e 232–234 (cinematica e dinamica), 241–245 (GG e magnetico), 259–269 e 291–297 (sensing e errori). Per geometria, orientamenti e precedenti risultati si vedano [System Verification Review](SAD53_System_Verification_Review.md) §§3, 5, il Correction Report e la Technical Baseline §§4.1–4.3, 12.2–12.4. Soglie numeriche e statistiche di seguito sono criteri di prova locali, non requisiti di volo.

## 2. Accoppiamento dinamica–cinematica

Convenzioni: `C=A_BN` trasforma N→B. In B, `I*dot(w)=M_B−w×(I*w)`. Cinematica ideale `dot(C)=−[w]×*C`. Il grafo salvato collega `Governing Equations/w` a `Kinematics/w` e internamente al `Demux`. Si registrano separatamente `C_raw` all'uscita dell'integratore (SID 102) e `C_norm` all'uscita del normalizzatore (SID 69). La correzione esistente è `C_norm=(3*C_raw−C_raw*C_rawᵀ*C_raw)/2`; `C_norm−C_raw` ritorna nella derivata. I test rispettano questa struttura. Il momento angolare inerziale viene ricostruito con `C_normᵀ I w`; si riporta anche il risultato usando `C_raw`.

### D-01 · Caso libero assialsimmetrico — PASS

120 s, fixed-step `ode4`, `w0=[0.018;−0.011;0.030]` rad/s e `A0=[0 0 −1;0 1 0;1 0 0]`, come nell'audit. `I=diag(482.2501923,482.2501923,442.7324849)` kg·m². Impostati `mu=0` nel ramo GG e `m_res_B=0` nel ramo magnetico nella sola configurazione di prova. Il log all'ingresso di Dynamics verifica coppia nulla.

Riferimento indipendente chiuso: `a=(Iz−Ix)*wz0/Ix`, `wx+i*wy=(wx0+i*wy0)*exp(i*a*t)`, `wz=wz0`. Posto `H0=A0ᵀ I w0`, la soluzione di assetto è `C(t)=exp(a*t*[e_z]×)*A0*exp(−t*[H0]×/Ix)`, ottenuta da `w=Iw/Ix−a*e_z`. Le invarianti sono `E=0.5*wᵀ*I*w`, `norm(Iw)` e il vettore `H0`.

| Max sul run, passo 0,1 s | Audit iniziale | Riverifica |
|---|---:|---:|
| Errore `w`, rad/s | 5,65e−17 | 5,65e−17 |
| Deriva energia, J | 1,67e−16 | 1,67e−16 |
| Deriva modulo `H`, N·m·s | 3,55e−15 | 3,55e−15 |
| Deriva vettoriale inerziale, N·m·s | 8,90 | 7,18e−11 con `C_norm`, 1,04e−9 con `C_raw` |
| Errore angolare `C_norm`, rad | — | 7,60e−12 |

Criteri: coppia applicata <1e−14 N·m, errore `w<1e−10 rad/s`, deriva E<1e−8 J, modulo H<1e−8 N·m·s, deriva vettoriale H<1e−6 N·m·s, angolo <1e−7 rad, difetti di ortogonalità e determinante <1e−8. Sono ben al di sotto delle scale del caso e il limite vettoriale riprende quello dell'audit. A 0,1 s: `norm(C_raw*C_rawᵀ−I,F)=4,16e−9` e `abs(det(C_raw)−1)=2,94e−9` ai rispettivi massimi. Con `C_norm` i massimi sono 6,86e−16 e 4,44e−16. I tre passi soddisfano i criteri.

### D-02 · Coppia prescritta e assetto analitico — PASS

120 s, stesso `A0` e inerzia, `w0=[0;0;0.02]` rad/s e `M_B=[0;0;0.03]` N·m. Nella copia in memoria è stato sostituito il solo collegamento fra sommatore e `Governing Equations/TotalTorque` con un Constant. `TotalTorque` è registrato **a valle** di quella connessione. Coppia applicata esattamente quella prescritta a tutti gli istanti e passi. L'asse principale z resta fermo in N e `wz=wz0+(Mz/Iz)*t`, `C=exp(−(wz0*t+0.5*(Mz/Iz)*t²)*[e_z]×)*A0`. Si prevede `wz(120)≈0,02813 rad/s`.

Criteri: errore coppia <1e−14 N·m, `w` entro 1e−10 rad/s, orientamento entro 1e−7 rad, difetti DCM entro 1e−8, come per D-01. Al passo 0,1 s errore massimo `w=1,78e−15 rad/s`, orientamento **9,37e−12 rad**, ortogonalità/determinante della DCM grezza 2,44e−9/1,72e−9 e della normalizzata 6,28e−16/4,44e−16. Il caso prova un'accelerazione angolare realmente propagata alla DCM. Il percorso ambientale è stato ripristinato nella copia in memoria prima del run orbitale. Log [plant.log](reverification/evidence/plant.log), stati e riferimenti `free-1..3.mat`, `known-1..3.mat`, `plant-metrics.mat`.

## 3. Convergenza e orbita completa

### N-01 · Confronto al passo — PASS

Tre run per caso, `ode4`, passi 0,1/0,05/0,025 s, con IC, spazio dei parametri e durata uguali all'interno di ciascuna famiglia. L'angolo tra DCM normalizzate usa `atan2` di parte antisimmetrica e traccia di `C1*C2ᵀ`, stabile vicino a zero. Si confrontano inoltre le matrici grezze in norma Frobenius e i loro difetti rispetto a SO(3). Nel caso libero l'errore angolare rispetto all'analitico scende da 7,60e−12 a 4,76e−13 e 3,31e−14 rad. Il rapporto al primo dimezzamento è 15,96, compatibile con il quarto ordine. Nel caso a coppia nota scende da 9,37e−12 a 6,81e−13 e 3,57e−13 rad. Ai livelli più piccoli l'arrotondamento può alterare i rapporti.

Caso orbitale: `w0=0`, `A0` del caller, input a interpolazione lineare identici, fine a 5918,9 s. Griglia comune 0,1 s con coincidenza esatta dei tempi. Criteri comparativi <1e−9 rad/s per `w`, <1e−8 rad per l'orientamento e <1e−8 per differenza Frobenius grezza. Le soglie servono a evidenziare una dipendenza dal passo in questa dinamica lenta. Nessun requisito di controllo futuro è dedotto.

| Coppia di passi [s] | Δw max [rad/s] | Angolo max di `C_norm` [rad] | Δ`C_raw` max Frobenius |
|---|---:|---:|---:|
| 0,1 / 0,05 | 2,85e−15 | 2,31e−13 | 3,97e−13 |
| 0,05 / 0,025 | 5,00e−16 | 4,08e−14 | 5,93e−14 |
| 0,1 / 0,025 | 2,48e−15 | 2,11e−13 | 3,66e−13 |

| Passo [s] | Ort. max grezza | Det. max grezza, scarto da 1 | Ort. max normalizzata | Det. max normalizzata, scarto da 1 |
|---|---:|---:|---:|---:|
| 0,1 | 4,97e−13 | 3,51e−13 | 8,55e−16 | 6,66e−16 |
| 0,05 | 3,08e−14 | 2,20e−14 | 8,64e−16 | 6,66e−16 |
| 0,025 | 2,84e−15 | 2,22e−15 | 8,64e−16 | 6,66e−16 |

Il picco della velocità è 4,004e−4 rad/s nell'orbita e circa 0,037 rad/s nel caso libero. Il passo 0,1 s risulta adeguato qui. Detumble, slew, campionamenti accoppiati e attuazione richiedono prove proprie. Nell'orbita le differenze fra passi sono troppo piccole per attribuire un ordine osservato robusto.

### O-01 · Bilanci fisici, frame e ingressi — PASS

Per `H_N=C_normᵀ I w` e `E_rot=0.5*wᵀ I w`, si confrontano gli incrementi con `∫ C_normᵀ M_B dt` e `∫ (w·M_B)dt`. Usano il momento **all'ingresso** del sottosistema Dynamics. Verifica vettoriale indipendente dalle equazioni dei blocchi: `c_B=C_norm*r_N/norm(r_N)`, `M_GG=(3mu/norm(r_N)^3) c_B × I c_B`; `B_B=C_norm*B_N`, `M_mag=m_res_B×B_B`. Massimi scarti fra riferimento e log ai tre passi: GG **4,37e−19 N·m**, magnetico **5,95e−20 N·m**, somma **1,52e−20 N·m**. Criterio vettoriale <1e−12 N·m, ben sotto la scala delle coppie.

Residui massimi nel tempo. Simpson cumulativo è valutato alle estremità di coppie di intervalli. Il confronto trapezio/Simpson usa solo questi istanti comuni. I dati ambientali sono lineari a tratti. Le formule di quadratura sono verifiche in postprocessing, separate da ode4.

| Passo [s] | ΔH − trap. [N·m·s] | ΔH − Simpson [N·m·s] | Trap. − Simpson, H [N·m·s] | ΔE − trap. [J] | ΔE − Simpson [J] | Trap. − Simpson, E [J] |
|---|---:|---:|---:|---:|---:|---:|
| 0,1 | 3,69e−10 | 7,69e−12 | 3,69e−10 | 5,90e−14 | 1,32e−15 | 5,90e−14 |
| 0,05 | 9,23e−11 | 1,37e−12 | 9,24e−11 | 1,48e−14 | 2,31e−16 | 1,48e−14 |
| 0,025 | 2,31e−11 | 2,38e−13 | 2,31e−11 | 3,71e−15 | 4,17e−17 | 3,71e−15 |

Criteri per entrambi i metodi: <1e−7 N·m·s e <1e−9 J. Per confronto, nel run la scala del massimo `norm(Iw)` è circa 0,19 N·m·s e quella dell'energia è dell'ordine di 4e−5 J. I residui trapezoidali si riducono di circa quattro volte al dimezzamento e sono comparabili con la differenza di quadratura. L'accordo con Simpson conferma che il residuo maggiore deriva principalmente dalla quadratura dei log, entro il caso provato.

Gli input attivi `rN_ts` in km e `BN_ts` in T coprono [0,5918,9] s e il solver non supera il termine delle tabelle. Anche `vN_ts`, disponibile nel caller, arriva a 5918,9 s. T kepleriano 5918,845152708 s. `From Workspace` consente extrapolation oltre l'ultimo campione, condizione che non si verifica in queste prove. SRP resta commentata. I vettori, le serie e le IC sono in `orbit-1..3.mat` e `plant-input.mat`.

### O-02 · Sole ed eclissi — PASS

`sunN` rimane unitario sia in luce sia in ombra (scarto max **1,11e−16**), coincide al livello numerico con il modello sole del caller. Flag booleano e zero discrepanze rispetto a ricalcolo MATLAB con `p=r_N·sunN`, `d=norm(r_N×sunN)`, ombra `p<0 && d<RE`. A passi 0,1/0,05/0,025 s durate **2045,400/2045,450/2045,475 s**. Ingresso/uscita stimati fra tick al passo più fine **1879,2125/3924,6875 s**. Criteri: norma e componenti <1e−12 e flag identico al riferimento a ogni campione. Il cambiamento della durata al raffinamento rientra nella quantizzazione temporale del flag. L'ombra geometrica cilindrica non include penombra.

## 4. Banco dei cinque Sun Sensors

### SS-01 · Frontiere rettangolari e diagonali

`A_BN=I3`, luce costante, campionamento e griglia del banco 0,1 s. Per ogni unità, i vettori locali vengono trasformati in B con la rispettiva `A_SB(:,:,i)ᵀ`. Sulla griglia sono inclusi asse ottico, frontiere X/Y di entrambi i segni con l'altro asse a 0° o ±25°, e tutte le combinazioni dei quattro angoli del rettangolo con moduli 63,999°, 64° e 64,001°. Si aggiungono quattro raggi radenti e uno posteriore. **78 casi per sensore**, 24 dei quali sulla frontiera matematica inclusiva. Si registra sia il flag campionato, sia l'angolo calcolato prima del gate e la componente locale z.

- **PASS fuori dalla soglia esatta**. Zero discrepanze. Si accettano anche diagonali con entrambi gli angoli a ±63,999°, si rigettano i casi esterni a 64,001° su almeno un asse, i radenti e i posteriori. Errore angolare massimo rispetto al comando 1,42e−14° (<1e−10°).
- **FAIL per inclusione matematica esatta**. Tra i 24 casi alla soglia inclusiva per ciascuna unità, SS1–SS5 rifiutano **[7, 0, 7, 0, 0]**. Tutti i flag coincidono con il predicato applicato ai valori floating point misurati prima del gate. I rifiuti derivano dallo scarto fino a 1,42e−14° dopo le trasformazioni e `atan2`, in presenza di `<=64` letterale. Il difetto è confinato alla soglia rappresentata numericamente nelle prove effettuate, di molti ordini più piccolo dell'accuratezza del sensore.

### SS-02 · Copertura effettiva del modello — PASS

10.000 direzioni Fibonacci distribuite sulla sfera, ingresso costante per ciascun tick, luce costante e `A_BN=I3`. Confronto indipendente con `s_z>0`, `abs(s_x)≤s_z*tan(64°)` e `abs(s_y)≤s_z*tan(64°)`. Criterio: zero discrepanze nei 50.000 flag per sensore/direzione e zero righe scoperte per la copertura campionata. Entrambi soddisfatti.

| Unità simultaneamente valide | Direzioni | Quota campionata |
|---|---:|---:|
| 0 | 0 | 0% |
| 1 | 5232 | 52,32% |
| 2 | 4574 | 45,74% |
| 3 | 194 | 1,94% |

I 5232 casi a una sola unità dimostrano l'assenza di ridondanza completa a guasto singolo. Il ray test indipendente sui tre pannelli sottili della geometria di audit ha trovato zero raggi utili schermati nel campione. Il banco verifica FOV ed eclissi sintetica, mentre l'occultamento dei pannelli è uno studio geometrico separato. Ingombri reali, auto-ombreggiamenti del bus e tolleranze di montaggio non sono qualificati. Artefatti `fov.mat`, `coverage.mat` e [sensors.log](reverification/evidence/sensors.log).

### SS-03 · Mantenimento, eclissi e riacquisizione

Dieci secondi di banco con base discreta 0,01 s. Per ogni unità, una finestra di 2 s con angoli locali variabili `alpha_x=3+2*t_locale`, `alpha_y=−1+t_locale` in gradi, entro FOV. Eclissi sintetica fra 0,45 e 0,75 s locali, volutamente fra tick di acquisizione. Il flag e gli angoli devono mantenersi ai valori dell'ultimo tick per tutti i campioni a 0,01 s, invalidarsi al tick 0,50 s, azzerarsi in ombra e riacquisire al tick 0,80 s. Si accetta errore di griglia <1e−10 s e scarto angolare a riacquisizione <0,05° (5σ del modello per questa singola misura).

**PASS su SS1–SS5.** Sonde diagnostiche Rate Transition a 0,01 s in parallelo ai log nativi a 0,1 s. Il flag SS2 con il primo logging diretto veniva campionato solo a 0,1 s dal sink. Le sonde risolvono il problema di osservabilità senza toccare la catena operativa. Esiti finali: nessuno scarto dai valori mantenuti e zero esatto su entrambi gli angoli durante invalidità. Errore di griglia nativa 1,42e−15 s, griglia delle sonde 1,56e−15 s. Le coppie perdita/riacquisizione per SS1–SS5 sono **0,50/0,80**, **2,50/2,80**, **4,50/4,80**, **6,50/6,80**, **8,50/8,80 s**. I massimi errori fra i due angoli alla riacquisizione sono **0,01017 / 0,02208 / 0,00733 / 0,00781 / 0,00534°**. Dati `sensor-hold.mat`.

### SS-04 · Rumore, autocorrelazioni e correlazioni incrociate — PASS

Quattro simulazioni con `dt_test=Ts=0,1 s`, 1500 s ciascuna. In ciascuna sequenza tutti i generatori corrono sincroni. Il versore illumina a turno i cinque assi ottici in finestre da 300 s e si acquisiscono **3000 campioni validi per asse e unità per sequenza** (12.000 aggregati). La luce resta attiva, `A_BN=I3` e l'angolo ideale sull'asse è nullo. Si verificano i log dei generatori `Random Number` rispetto agli errori di misura validi. Seed base 101–110. Disegni diagnostici aggiuntivi 1101–1110, 2101–2110 e 3101–3110, ottenuti aggiungendo 1000, 2000, 3000 alla matrice in memoria. I parametri operativi restano gli stessi.

Atteso: media zero, σ=0,01°, varianza 1e−4 deg², autocorrelazioni e correlazioni fra assi compatibili con zero. Criteri aggregati: media entro 5 errori standard (0,000456°), σ in [0,0095;0,0105]° e varianza nel quadrato dell'intervallo. ACF (autocorrelazione) ai ritardi 1–10 tick, stimata escludendo i salti fra sequenze, e correlazione X–Y nei campioni validi <0,05 in modulo. Correlazioni fra i 10 generatori confrontati in sincrono <0,025 in modulo, a lag 0 e a lag 1–10 fra canali diversi. Le soglie sulle correlazioni sono più ampie di cinque errori standard di campionamento per le serie aggregate e tengono conto dei confronti multipli. Per singola sequenza si usano media entro 5 errori standard (0,000913°), σ [0,009;0,011]°, ACF <0,10 e correlazione raw sincrona <0,05 per la minore cardinalità.

| Unità | Media X/Y [°] | σ X/Y [°] | Varianza X/Y [deg²] | Max ACF X/Y | ρ X–Y a lag 0 |
|---|---|---|---|---|---:|
| SS1 | 1,41e−4 / 5,71e−5 | 0,010089 / 0,009908 | 1,01792e−4 / 9,81650e−5 | 0,01759 / 0,01519 | 0,01038 |
| SS2 | −6,38e−6 / 1,17e−4 | 0,009988 / 0,009981 | 9,97642e−5 / 9,96242e−5 | 0,01415 / 0,02032 | 0,01541 |
| SS3 | −6,60e−5 / 8,70e−5 | 0,009972 / 0,009992 | 9,94338e−5 / 9,98479e−5 | 0,02193 / 0,01103 | 0,01963 |
| SS4 | −1,00e−5 / −1,88e−5 | 0,010005 / 0,010028 | 1,00091e−4 / 1,00553e−4 | 0,00865 / 0,01304 | −0,00944 |
| SS5 | −3,64e−5 / −7,07e−5 | 0,010005 / 0,010011 | 1,00100e−4 / 1,00228e−4 | 0,01549 / 0,01659 | 0,01532 |

Sui **60.004 campioni raw sincroni per generatore** (validi e invalidi), massimo fuori diagonale **0,00718** a lag zero e **0,01275** ai lag 1–10. Il confronto sincrono raw evita di correlare fra loro misure fisicamente prese in finestre diverse per i vari boresight. Per singola sequenza la media massima in valore assoluto è **4,79e−4°**, range di σ **0,009783–0,010295°**, ACF massima **0,06360**, correlazione raw massima **0,02015**. I log validi corrispondono al rumore raw nelle finestre del rispettivo asse ottico, entro 1e−12°. Questi test verificano il modello stocastico implementato e non costituiscono una misura di caratterizzazione Leonardo. Dati, matrici di correlazione e lag in noise.mat (`reverification/evidence/noise.mat`, conservato nel workspace di audit).

## 5. Riproducibilità

**R-01 — PASS** per gli entry point canonici. Due sessioni batch distinte. CWD di prova `work/` (radice della copia) e `work/foreign/` (directory neutra). Il driver ripristina path di fabbrica e workspace vuoto per ciascun entry point. Da `foreign/` la sola radice della copia è aggiunta per rendere raggiungibili i nomi del caller e dello script dei momenti. Gli script `validation/` sono richiamati tramite `run` e percorso assoluto. MATLAB si colloca temporaneamente nella loro cartella durante lo script e ripristina la directory di partenza. Criteri: risultato del caller con IGRF dalla radice, simulazione salvata fino a 5918,9 s, risultati momenti coerenti, init e Noise raggiungibili. I testbench FOV e Sampling sono avviati con stimoli propri nella §4. In R-01 si verifica il ruolo dei due script come preparazione degli input.

| Entry point | Radice | Directory neutra |
|---|---|---|
| Caller e simulazione con modello salvato | PASS, stop 5918,9 s | PASS, stop 5918,9 s. Figura senza texture opzionale per ricerca relativa al CWD |
| `torque_disturbance.m` in radice | PASS | PASS prima chiamata pulita e richiamo ripetuto via percorso assoluto |
| Coverage, FOV, Sampling, Noise | PASS tutti gli script. Noise 1021 campioni | PASS tutti gli script. Noise 1021 campioni |
| Script dei momenti, nuova invocazione solo per nome dopo la prima | PASS risoluzione canonica con radice come CWD | **FAIL risoluzione canonica**. `which -all` passa al duplicato dopo il primo `addpath(functions)` |

Il confronto dei MAT (`reverification/evidence/entry-comparison.log`, conservato nel workspace di audit) ha verificato uguaglianza esatta di 1201 stati orbitali e vettori di campo, sei metriche dei momenti e 1021 campioni temporali e angolari SS1 nelle due directory. Ai numeri mostrati nei log, le metriche dei momenti sono: nominale GG picco/RMS, inviluppi GG/SRP/drag/magnetico **[6,69981280105e−5, 5,23742859028e−5, 6,70018631116e−5, 1,37049403991e−6, 8,10773112958e−7, 1,57678055501e−4] N·m**. I percorsi di entrambe le copie dei coefficienti e dello script sono nel log. Con CWD `functions/` la copia obsoleta avrebbe precedenza per nome. È stata verificata la risoluzione senza eseguire il duplicato. Il percorso assoluto alla copia canonica risolve il problema nelle condizioni provate. Le due copie di IGRF14 coincidono byte per byte e le esecuzioni hanno letto quella della radice tramite `mfilename('fullpath')`.

Log [radice](reverification/evidence/entry-root.log), [directory neutra](reverification/evidence/entry-foreign.log) e serie `entry-{root,foreign}.mat`.

## 6. Rilievi residui e idoneità

| ID / priorità | Stato e posizione | Conseguenza, proposta da discutere e verifica |
|---|---|---|
| RV-01 · minor | **FAIL** soglia esatta, Simulink. `SunSensor_1` e `SunSensor_3`, comparatori FOV e trasformazione `A_SB`, SS-01. Riferimento: definizione rettangolare della Technical Baseline §12.3, modello digitale nel cap. 6 del volume GNC. | Alcuni ingressi esattamente sul bordo teorico possono essere rigettati per arrotondamento. Definire con il gruppo la politica di inclusione numerica o la forma della disuguaglianza. Riprovare i casi esatti con orientamenti diversi e garantire gli esiti a ±0,001°. |
| RV-02 · major di riproducibilità | **FAIL** ripetizione per nome da directory esterna, esecuzione MATLAB e `which -all`. `torque_disturbance.m` righe 4–7, omonimo in `functions/`. Riferimento: contratto di riproducibilità in AGENTS e Lab 2.2 (caller/path). | Il primo run canonico riordina il path, poi il duplicato con il vecchio percorso Windows può essere invocato per errore. Usare percorso assoluto nelle procedure, discutere una futura gestione dei nomi e ripetere da CWD neutra e da `functions/`. |
| RV-03 · design choice | **PASS** intervallo attuale, configurazione a **rischio fuori intervallo**. `Enviroment/From Workspace` e `Enviroment/Magnetic_torque/From Workspace`, O-01. Riferimento: coerenza temporale della Technical Baseline §4.3 e Lab 2.2. | `Extrapolation` sarebbe attiva oltre la copertura. Mantenere il controllo esplicito di copertura se la durata cambia e provare il rifiuto di run con input deliberatamente più corto. |
| RV-04 · design choice | **Verificato nel campione**. Banco e posizioni `Sensors.Sun.pos_B`, SS-02. Riferimento: Lab 8, pp. 3–7 e Technical Baseline §12.2. | Copertura campionata completa, ma 52,32% con una sola unità. Acquisire dati di montaggio e verificare la copertura a guasto singolo se il gruppo la richiede. |

**Idoneità.** Pianta, GG, magnetico e modello Sole/eclissi verificati per la dinamica e l'orizzonte descritti. Il banco separato è utilizzabile per la futura integrazione dei segnali solari, con le riserve su frontiera e montaggio. Nessun blocco nei run canonici con il percorso esplicito. Restano **NOT RUN** l'accoppiamento sensori–pianta, le manovre di detumble/slew, l'effetto di attuatori e stima, e la verifica delle prestazioni di puntamento. Le prove non qualificano l'intero ADCS.

## 7. Artefatti e integrità

Procedura di riproduzione, partendo dalla copia già predisposta. Ciascun comando avvia una sessione indipendente.

```sh
cd "<HOME>/Desktop/MATLAB/PROGETTO SAD/audit/reverification/work"
/Applications/MATLAB_R2026b.app/bin/matlab -batch "addpath('../tools'); rv_run('plant')"
/Applications/MATLAB_R2026b.app/bin/matlab -batch "addpath('../tools'); rv_run('sensors')"
/Applications/MATLAB_R2026b.app/bin/matlab -batch "addpath('../tools'); rv_run('root')"
/Applications/MATLAB_R2026b.app/bin/matlab -batch "addpath('../tools'); rv_run('foreign')"
```

Driver (`reverification/tools`, conservato nel workspace di audit), hash dei driver (`reverification/evidence/drivers.sha256`, conservato nel workspace di audit), [log e MAT](reverification/evidence). I tentativi con suffisso `first` o `second` conservano gli esiti del logging iniziale del Constant di coppia, delle sonde flag e del primo rilevamento dello shadowing. I log senza suffisso sono le esecuzioni finali.

I manifest [operativi prima](reverification/evidence/originals-before.sha256) e dopo (`reverification/evidence/originals-after.sha256`, conservato nel workspace di audit) coincidono per tutti gli **86 file** fuori da `audit/`. Anche i manifest delle 156 evidenze e copie pregresse prima (`reverification/evidence/prior-audit-before.sha256`, conservato nel workspace di audit) e dopo (`reverification/evidence/prior-audit-after.sha256`, conservato nel workspace di audit) coincidono. Hash chiave, identici prima e dopo:

| File | SHA-256 |
|---|---|
| `ProjectSimulink_V1.slx` | `ee96a17d06f9a797436409519db6d31051881e4b21c7803018fdeda1d096c379` |
| `SUN_SENSORS/SAD53_SunSensor_Testbench.slx` | `e3cea55c0aa922888cf6f3cc7dd5ca1201f22deebda90515902dc5f46c53e559` |
| `SAD53_MAIN_SCRIPT.m` | `9c778617c4e250276f1938d3746661baa82585144d0eec18e661f5083447a26a` |
