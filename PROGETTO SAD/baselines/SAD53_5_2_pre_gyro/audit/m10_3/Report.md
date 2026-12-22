# SAD-53 — M10.3 · Integrazione e non regressione magnetometro

**Rev. rapporto 1.0 · 12 dicembre 2026.** Checkpoint verificato proposto. Configurazione funzionale proposta Rev. 5.4 M10.3, a partire dalla configurazione M9, Rev. 5.3. La Rev. 5.2 resta il riferimento storico pre-gyro.

## Configurazione e contratto

Repository `alessaaandras/SAD_project`, branch `phase-ii/sensor-suite`, base `168e432cc7c21db0984091657af1dcf334f2c622`. Prima delle modifiche sono stati copiati e verificati i due entry point con SHA-256. Il [manifest M10.2](../m10_2/SAD53_M10_2_sources.sha256) coincide con quello della verifica finale del banco. I comparatori [M9](../m9_integration/Report.md) sono verificati contro il manifest delle evidenze M9. Contengono le 26 chiavi già identiche al riferimento M8.1 e tutte le sette serie gyro disponibili, con griglia comune M9. Il confronto M10.3 riusa questi due artefatti preesistenti.

- **Caller.** `SAD53_MAIN_SCRIPT.m` aggiunge `MAGNETOMETER/` con `fullfile` e passa `Sensors` a `SAD53_Mag_Init`. Le configurazioni `Sensors.Sun` e `Sensors.Gyro` coincidono con M9. I seed solari 101–110, i gyro 111–113, 123–125 e 456–458, i magnetometrici 201–203 e 211–214 sono distinti.
- **Campo.** Il blocco `From Workspace` alla radice è una copia del lettore `BN_ts` interno a `Enviroment/Magnetic_torque`, con gli stessi parametri. La copia preserva l’intero sottosistema ambientale e legge la serie IGRF14 già sintetizzata dal caller. `B_N column` adatta la forma a double 3×1 [T]. Campo identico alla coppia magnetica su tutti i tick.
- **DCM.** `Kinematics/1` fornisce la DCM normalizzata double 3×3 con convenzione passiva N→B. La diramazione alimenta il secondo ingresso del link verificato `SAD53_Magnetometer/Magnetometer`. La libreria gestisce in autonomia conversioni T↔nT, rumore, mantenimento, quantizzazione e clipping.
- **Porte.** 1–8 ereditate da M9. Porta 9 `B_M_meas`, double 3×1 [T], nel frame nominale M. Porte 10 e 11 `Mag_inRangeTruth` e `Mag_available`, boolean scalari. `B_M_ideal` è registrato in T sul ramo separato di verità ed è terminato al livello radice. Il rate nominale di misura, ideale e flag è 0,1 s con offset 0. I due ingressi appartengono alla parte continua della missione, campionata all’interno della libreria.

## Risultati

MATLAB R2026b Update 1 (26.2.0.3433840), Simulink 26.2, macOS Apple Silicon. Orbita nominale, `ode4`, passo fisso 0,1 s, 59.190 tick in [0, 5918,9] s, IC M9, Gravity Gradient e coppia magnetica attivi, SRP commentata. [Criteri pre-run](Acceptance.md) · [Matrice degli esiti](Results.tsv)

| ID | Esito | Risultato |
|---|---|---|
| I01 | PASS | Integrità dei manifest, 15 sorgenti univoci, link canonico, update, compilazione e numerazione delle 11 porte. |
| I02 | PASS | Forme, tipi, unità e rate compilati. DCM normalizzata M9 identica, inclusa l’IC. |
| I03 | PASS | Campo identico bit per bit al ramo della coppia magnetica. Scarto da interpolazione lineare di `BN_ts` 1,355×10⁻²⁰ T. |
| I04 | PASS | Scarti massimi Simulink–MATLAB di 1,455×10⁻¹¹ nT per l’ideale, 2,910×10⁻¹¹ nT per l’analogico e 7,276×10⁻¹² nT per la misura. Flag esatti. |
| I05 | PASS | Replay con campo, DCM, parametri e seed della missione. Tutte le sette serie del sensore identiche, scarto temporale zero. |
| I06 | PASS | 26/26 serie M8.1 e 7/7 serie M9 identiche per valori, classi e forme. Tick storici esatti. Tick gyro confrontati con la griglia comune M9 entro `64*eps(tf)`. |
| I07 | PASS | Tutti i 26 seed disgiunti, RNG MATLAB globale invariato, replica della missione identica bit per bit per i segnali magnetometrici. |
| I08 | PASS | T01–T10 ripetuti sulla libreria effettivamente linkata, SHA-256 conforme al banco M10.2. |
| I09 | PASS | 9 incoming, 19 voci M10.2 e 21 voci operative conformi. 17 blocchi e 20 collegamenti radice M9 preservati, 7 aggiunte di ciascun tipo. Membri SLX dei sottosistemi e configurazioni identici. Diff MATLAB limitato all’init. |

Orbita nominale con **0 campioni fuori range analogico, 0 al rail e 0 in clipping**, sia per tick sia per campioni per asse. L’RMS delle differenze reale–ideale sulle tre componenti è [146,878; 88,739; 56,766] nT. L’errore angolare usa `atan2d(norm(cross(B_ideal,B_meas)),dot(B_ideal,B_meas))` per ogni coppia non nulla e P95 con interpolazione lineare dei ranghi. Campioni validi 59.190, esclusi per vettore nullo 0.

| Metrica angolare | Valore |
|---|---:|
| Media | 0,244990° |
| RMS | 0,269723° |
| Massimo | 0,689865° |
| P95 | 0,443622° |

La metrica quantifica la direzione del singolo vettore magnetico misurato e il suo riferimento ideale. Attitude Determination e prestazioni d’assetto restano da verificare nei milestone dedicati. Saturazioni e accuratezza durante manovre o in presenza di contaminazione richiedono scenari e dati ulteriori.

## Riproduzione ed evidenze

Aprire MATLAB da una directory neutra, con workspace base vuoto e `MATLAB_PREFDIR` dedicata. Usare il percorso assoluto del clone. I comparatori preesistenti M9 `nonregression.mat` e `gyro-comparison.mat` sono verificati per SHA-256 dal driver.

```matlab
clone = '/percorso/assoluto/SAD53_Phase_II';
app = fullfile(clone,'PROGETTO SAD','baselines','SAD53_5_2_pre_gyro');
root = fullfile(clone,'.runtime','m10.3');
dest = fullfile(root,'replica');
m9 = fullfile(clone,'.runtime','m9-gyro-integration','run-final');
mkdir(dest);
addpath(fullfile(app,'audit','m10_3'));
results = SAD53_M10_Integration_Verify(app,dest,m9);
assert(all(results.Status=="PASS"));
```

Per I08 aggiungere la sola cartella applicativa `MAGNETOMETER` a una nuova sessione neutra ed eseguire `SAD53_Mag_Verify` in una directory diagnostica distinta. Per I09 eseguire `python3 audit/m10_3/verify_structure.py <radice-applicativa> <backup-pre-M10.3>`. Il [manifest operativo corrente](../SAD53_sources.sha256) è relativo alla radice applicativa. I confronti preservano i [manifest storici pre-gyro](SAD53_pre_gyro_sources.sha256) e [M9](../m9_integration/SAD53_M9_sources.sha256).

Il percorso `.runtime/m10.3/` contiene `pre/` con backup e hash, `preflight/build.log` con verifica del comparatore e derivazione del modello, `bench/` con ripetizione del banco e `run/` con log MATLAB/Simulink, matrice, `angle.tsv`, `saturation.tsv`, `magnetometer.mat`, `replay.mat`, `nonregression.mat` e controllo SLX. Le immagini in `run/` sono `model-root.png`, `magnetic-field.png` e `magnetic-error.png`, quest’ultima con tre errori in nT e angolo in gradi. Cache, preferenze, log integrali e grandi MAT sono archivi locali. Il manifest delle evidenze locali riporta i relativi SHA-256.

## Rilievi e limiti

| ID · priorità · stato | File o blocco e fonte | Conseguenza | Proposta e test |
|---|---|---|---|
| CFG-02 · Alta · Risolto operativamente, aperto per la provenienza materiale | `BN_ts`, MAT incoming, confronto M10.2 e I03 | La misura globale usa il campo corrente; la cronologia del MAT storico resta incompleta pur con riproduzione numerica entro 10⁻⁶ nT. | Conservare MAT e prova storica, cercare il driver o il comando di esportazione originale. T09 M10.2, I03, I08. |
| MAG-C01 · Media · Aperto per qualifica hardware | Porte 10–11, contratto M10.2 e datasheet v26.08 locale | Flag software di range analogico e disponibilità nominale dal primo tick. | Acquisire protocollo, timing e indicatori effettivi. I02, I04, I05 e T08. |
| MAG-L01 · Media · Ipotesi di progetto | Init magnetometro, datasheet locale e riferimenti M10.2 | Bias residuo, scala e montaggio sono assunzioni post-calibrazione; 1° a 3σ è un’interpretazione statistica. Il bias costante copre un offset residuo, con contaminazione di piattaforma da caratterizzare. | In SSFR confrontare prestazioni per variante, calibrazione, dinamica e contaminazione e propagare gli effetti sulla stima. I04, T04, T05, T06 e T09. Qualifica hardware **NOT RUN**. |

**PREPARE CHECKPOINT** riguarda il banco M10.2 e l’integrazione M10.3. La pubblicazione richiede l’approvazione separata del pacchetto.
