# SAD-53 — M10.3 · Matrice di accettazione pre-run

**Rev. prova 1.0 · 12 dicembre 2026.** Riferimento M9 al commit 168e432cc7c21db0984091657af1dcf334f2c622. Configurazione del sensore M10.2 da manifest. Orbita nominale, t=0…5918,9 s, 59.190 tick, ode4 a passo fisso 0,1 s. IC w0=[0;0;0] rad/s e A0=[0 0 −1;0 1 0;1 0 0]. GG e coppia magnetica attivi, SRP commentata. Gli stati della pianta restano quelli M9. Il ramo del sensore è in sola lettura e conserva campionamento, mantenimento e stato BLWN M10.2 da t=0. I parametri fissi vengono estratti a inizializzazione, senza modificare il generatore MATLAB globale.

B_N è campo vero double 3×1 [T], da BN_ts IGRF14 già calcolata in N. A_BN è double 3×3, DCM propria passiva normalizzata N→B. La verità e la misura double 3×1 sono in M nominale [T]. La disponibilità nominale e il range pre-quantizzazione sono booleani di simulazione. Verità, misura e diagnostica conservano le definizioni M10.2. L’uscita ideale è disponibile per logging. Le porte operative M10 seguono in ordine le otto porte M9.

| ID | Accettazione |
|---|---|
| I01 | Manifest M9 del backup e M10.2 effettivo conformi, path univoco e libreria risolta dal percorso canonico, update e compilazione riusciti, porte 1–8 preesistenti e porte nuove 9–11. Dipendenze applicative esplicite e licenza Simulink verificata. |
| I02 | Tipi, forme, unità e frame come sopra. Porte magnetometriche di uscita a [0,1 s, 0]. Ingressi di verità con i rate della missione, campionati all’interno della libreria. DCM proveniente dal normalizzatore di Kinematics e identica alla serie M9. |
| I03 | Identità bit per bit tra B_N ricevuto e sorgente della coppia magnetica a tutti i tick; rispetto all’interpolazione lineare di BN_ts errore massimo ≤1e−16 T. Confrontare anche il DCM con il ramo Kinematics al tick. |
| I04 | 59.190 campioni finiti. Riferimento MATLAB separato, condizionato al rumore registrato, per ideale, analogico e misura. Errore massimo ≤1e−7 nT equivalenti per ogni confronto. Flag esatti. Registrare tick/assi fuori range analogico, al rail e sottoposti a clipping dopo quantizzazione. |
| I05 | Replay del banco salvato con gli stessi B_N e A_BN effettivi ai tick, stessa configurazione e seed. Valori identici per misura, ideale, innovazioni, analogico e diagnostica. Timestamp entro 64 eps(tf), stessa origine, indice e numero di tick. |
| I06 | Le 26 chiavi M8.1 vengono confrontate con il comparatore M9 verificato, che ne attesta identità 26/26 con M8.1. Esatta identità di schema, classi, forme e dati. Confronto di tutte le sette serie gyro disponibili, incluse misura, innovazioni, bias e flag. Confronto dei timestamp gyro con il tick comune M9 entro 64 eps(tf). |
| I07 | Stato RNG MATLAB invariato dopo init, simulazioni e replay. 26 seed disgiunti tra Sun, gyro e magnetometro. Configurazione Sun e gyro identica al comparatore M9. Replica della missione identica per tutte le serie magnetometriche osservate. |
| I08 | T01–T10 M10.2 ripetuti sulla stessa libreria canonica usata dal globale, SHA-256 invariato. |
| I09 | Verifica presenti SHA-256 degli incoming, banco M10.2 e sorgenti M9 protetti. Confronto SLX strutturale: soli blocchi e connessioni additivi in radice, con ramo DCM in sola lettura. Membri dei sottosistemi, solver e configurazioni della missione identici. Diff MATLAB limitato all’init autorizzato. |

Le metriche angolari usano atan2d della norma del prodotto vettoriale e del prodotto scalare. Campioni con almeno un vettore nullo sono esclusi con conteggio esplicito. RMS, media, massimo e P95 sono metriche del vettore magnetico.
