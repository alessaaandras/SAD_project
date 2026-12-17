# SAD-53 — Review indipendente e consolidamento M11.9

**Rev. documentale 6.1 · 16 dicembre 2026. Configurazione funzionale M11.8.** L’utente ha comunicato esito favorevole della revisione ChatGPT e autorizzato il PREPARE di tipo verificato per il perimetro Sensor Suite.

| Attività della review indipendente | Evidenza e perimetro |
|---|---|
| Ispezione statica | Sorgenti e componenti interessati, contratti del caller e delle porte, confronto del pacchetto del modello globale. |
| Verifica SHA-256 | Corrispondenza tra i sorgenti esaminati, i manifest di M11.6/M11.8 e il pacchetto di revisione. |
| Confronto delle impronte delle serie | Confronti A/B, B/C e replica sui byte delle serie repertoriate, con classe e forma documentate. [Impronte](impronte-serie.tsv) |
| Ricalcoli sui dati solari | Controlli numerici dai MAT del pacchetto, perimetro della misura solare sulla missione registrata. [Indice dei dati locali](evidenze-locali.tsv) |
| Nuova simulazione MATLAB/Simulink | **NOT RUN** per la review ChatGPT. Le esecuzioni effettive sono quelle già registrate a banco M11.6 e nel globale M11.8. |

Anche la preparazione M11.9 ha riutilizzato i run esistenti. I criteri e i driver dei run sono ancorati ai loro manifest originali. Matrici dei run effettuati in MATLAB R2026b Update 1 e Simulink 26.2. [T01–T13](T01-T13.csv) · [G01–G10](G01-G10.tsv)

## Rilievi della revisione

| ID | Priorità e stato | File o blocco e fonte | Conseguenza | Risoluzione e verifica |
|---|---|---|---|---|
| M11-GREV-01 | Minore · Chiuso documentale | Risultati G01, vettori ε di verify02 | La componente massima e l’angolo massimo di montaggio sono quantità diverse | Ricalcolati dall’estrazione registrata 0,1314696719° per max abs delle 15 componenti e 0,1478497251° per max norma dei cinque vettori. Aggiornati Results e Technical Baseline. |
| M11-GREV-02 | Minore · Chiuso documentale | initSunSensors nel caller, selettore SAD53_SUN_MISALIGNMENT | La modalità OFF può persistere nel processo dopo clearvars | Istruzioni di ripristino ON e riesecuzione del caller nel rapporto. Riscontro statico del ramo getenv e delle modalità effettivamente acquisite B/C. |
| M11-GREV-03 | Minore · Chiuso documentale | PP-01 della SOP, log M11.6 e M11.8 | Ogni copia con percorsi sostituiti ha una propria impronta | Verificati gli originali contro i manifest locali e confrontate le copie con la sola sostituzione documentata. [Registro PP-01](PP01.tsv) |
| M11-GREV-04 | Minore · Chiuso documentale | Porte 4 e 5, G02 e confronto angolare G05 | Il metadato di unità ereditato può rendere ambiguo il contratto | Dichiarati gradi per contratto e per conversione numerica. Le proprietà compilate di unità sono vuote, il parametro è inherit. [Contratti G02](G02-porte.tsv) |

## Evidenze e pubblicabilità

Il [manifest M11.6](../m11/SAD53_M11_sources.sha256) identifica il Run 03 di banco. Il [manifest M11.8](../m11_integration/SAD53_M11_Integration_sources.sha256) identifica il codice e i criteri delle quattro orbite A, B, C e C′ e del replay a 59.190 tick. Le serie A/B coincidono con M10.3 nel perimetro G03. L’orbita ON registra 100% di copertura in luce sul campione e 51 tick di ridondanza in meno per SS2.

Il registro PP-01 riporta percorso e SHA-256 degli originali locali e percorso e SHA-256 delle copie condivisibili. Le sole sostituzioni previste sono il percorso assoluto del clone con `<clone>` e la home utente con `<utente>` se presente. Le righe di criteri, misure ed esiti sono identiche dopo applicazione delle sostituzioni. Una copia senza dati da sostituire conserva il medesimo hash. Le identità Git autore/committer saranno controllate nella fase PUBLISH, come previsto da PP-01.

RV-01 sul bordo esatto, RV-02 sul duplicato storico e le ipotesi e qualifiche hardware restano aperti. La SSFR rimane pianificata dopo una prima Attitude Determination. I criteri prestazionali dell’ADCS completo restano da verificare nei milestone dedicati.
