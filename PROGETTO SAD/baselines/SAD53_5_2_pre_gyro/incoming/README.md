# SAD-53 — Contributi INCOMING

**M8.1 · 9 dicembre 2026.** I sette file ricevuti coincidono con il backup delle consegne e con `main` al commit `dff591882a2ab5b7e0aabd989a404293ac93f046`. A quel commit sono stati acquisiti anche SunSensor_review e il datasheet Pegasus. [Provenienza, blob e SHA-256 per file](provenance.tsv)

| Area | File e stato | Dipendenze ed evidenze mancanti |
|---|---|---|
| `gyroscope/` | `gyroscope.m`, `gyroscope.slx`, `AstrixNS_datasheet.pdf`, `desktop.ini`. Astrix NS dichiarato nell’init; ARIETIS-NS è il riferimento hardware storico. | CFG-01. Il modello usa anche `Ts` e `sensors.gyro`. Servono init/harness completo, definizione di matrici, ritardo e seed, e prova documentata. Chiarire la variante prima di modificare parametri. |
| `magnetometer/` | `SAD53_Mag_Init.m`, `SAD53_Mag_Testbench.slx`, `B_N_test_ts.mat` e `Datasheet_Pegasus-30K_Magnetometro.pdf`. L’init dichiara NSS PEGASUS-30K. Il MAT contiene `B_N_test_ts` e `tf_mag`. | CFG-02. Documentare generatore, unità e frame della fixture, le ipotesi di montaggio e il risultato atteso. Verificare il banco isolato con una DCM nota diversa da identità. |
| `sun_sensor_review/` | `SunSensor_review.slx`, acquisito da `PROGETTO SAD/SUN_SENSORS/` su GitHub. Studio esplorativo da Colagrossi. | Per un confronto in M11 verificare harness, frame, dipendenze e condizioni. Il riferimento operativo Leonardo S3 è il banco in `SUN_SENSORS/`. |

I PDF dei datasheet sono conservati solo localmente nel clone e non sono inclusi nei commit Phase II. I file locali sono verificabili con SHA-256 nel manifest di provenienza; restano esclusi tramite `.git/info/exclude`. La distribuzione al gruppo avviene mediante le pagine ufficiali dei produttori:
- Astrix NS — https://www.airbus.com/sites/g/files/jlcbta136/files/2022-05/AVIONICS_Astrix_NS_datasheet_2022_v2.pdf. Copia locale invariata, SHA-256 `70e8eac44be3ff5f8a0dad2b6e34732df096f3669a45454d6a8fc68dc0b99166`.
- PEGASUS-30K — https://www.newspacesystems.com/products/magnetometers/. La pagina fornisce il datasheet corrente. La copia locale acquisita è del 2025, versione 26.08, SHA-256 `32a39d545e7498509b14883d66c76977e4f6472d8f19d87b58c22a8796b0cc06`.

Il PDF PEGASUS-30K locale è una copia documentale acquisita per uso di progetto. Evitare di inserirlo nel repository senza una licenza di redistribuzione esplicita. I blob storici già presenti in main e nella release non vengono modificati.

L’area resta fuori dal path operativo. Le evidenze M8.1 coprono l’identità dei file acquisiti. I test dei contributi attendono gli incarichi M8–M11. Il file `desktop.ini` è preservato nella consegna ed è coperto dall’ignore della release. [Manifest dei riferimenti bibliografici locali](references.sha256)

## Contributo Attitude Determination — 19 dicembre 2026

Gli originali `AD_def.slx`, `AD_test.slx` e `quest_test.m` del commit `17cf9fc5ebad1f6f3c79f5c9fb7abbf025944582` sono visibili in `PROGETTO SAD/Attitude determination/` fuori dal path operativo. La DCM assoluta del modello generale usa il profilo H originale di AD_test e la sua formula SVD equivalente a blocchi standard. [Provenienza e hash](provenance.tsv).
