# SAD-53 — Procedura per i checkpoint

**Rev. documentale 1.0 — 10 dicembre 2026.** Baseline funzionale di riferimento Rev. 5.2 pre-gyro.

Applicare la procedura al repository `alessaaandras/SAD_project`, sul branch operativo `phase-ii/sensor-suite`. Usare la [radice applicativa e i riferimenti Git registrati nel Local Workspace](../SAD53_Local_Workspace.md). GitHub è la fonte autorevole per ChatGPT della configurazione pubblicata. Identificarla con repository, branch e SHA. Il monitoraggio in lettura di Dot può segnalare novità tra checkpoint. PUBLISH richiede comunque una lettura diretta dello stato remoto.

## Tipi di checkpoint

| Tipo | Quando usarlo | Criteri |
|---|---|---|
| **Sviluppo** | Per registrare un avanzamento parziale o documentale | Perimetro e stato dichiarati, evidenze disponibili, prove mancanti e anomalie esplicite. |
| **Verificato** | Per fissare una configurazione provata entro un perimetro definito | Criteri soddisfatti, prove eseguite sulla configurazione identificata da SHA-256, risultati e limiti. Una prova al banco copre il banco. |
| **Release** | Per una consegna ufficiale | Approvazione dedicata, verifiche richieste per la consegna, identificazione del commit e istruzioni di recupero. Tag, release e operazioni su `main` richiedono un’autorizzazione separata. |

## PREPARE CHECKPOINT

1. **Fissare il punto di partenza.** Registrare repository, branch, HEAD, upstream, tipo e checkpoint precedente. Usare il checkpoint precedente per spiegare l’avanzamento e HEAD per identificare le variazioni locali. Registrare lo SHA remoto e la fonte del riscontro. Una ref di tracking locale va indicata come tale.
2. **Inventariare le modifiche.** Esaminare working tree, indice, file nuovi e output ignorati pertinenti. Classificare i percorsi come funzionali, documentali, evidenze o materiali locali. Identificare inclusioni, esclusioni, rinomine ed eliminazioni. Lasciare gli interventi di altre sessioni o dei colleghi fuori dal pacchetto, salvo approvazione esplicita.
3. **Verificare le evidenze.** Per ciascuna prova registrare revisione e SHA-256 dei sorgenti e degli input rilevanti, ambiente, configurazione, criterio, risultato e posizione dell’evidenza. Distinguere verifiche statiche, risultati storici, nuove prove e prove `NOT RUN`. Attribuire `PASS` solo a una prova effettivamente eseguita che soddisfa il criterio. Se un file cambia dopo una prova, conservare il risultato associato alla configurazione effettivamente provata.
4. **Aggiornare i documenti autorizzati.** Usare README per lo stato e la prossima attività, Technical Baseline per modelli e contratti, Verification per prove e anomalie, Decision Log per decisioni e rinvii, Local Workspace per percorsi e recupero e `incoming/` per provenienza e stato delle consegne. Registrare separatamente revisione documentale e funzionale. Aggiornare `audit/SAD53_sources.sha256` quando cambia la configurazione operativa autorizzata o il suo perimetro, dopo averne identificato i file. Conservare i manifest storici.
5. **Verificare l’idoneità alla condivisione.** Leggere la visibilità corrente del repository su GitHub e registrare esito e fonte. Esaminare ciascun file rispetto al pubblico abilitato, comprese proprietà di PDF e modelli. Controllare credenziali, indirizzi personali, percorsi locali, copyright, cache e temporanei. Includere fixture, manifest e log ufficiali in base alla loro funzione. Usare esclusioni mirate per i materiali locali. Se la visibilità o l’autorizzazione necessaria resta incerta, riportare il rilievo prima di dichiarare il pacchetto pronto. Le impostazioni di repository e accessi restano di competenza dei responsabili.
6. **Preparare il pacchetto da approvare.** Riportare tipo, HEAD, SHA remoto osservato, visibilità, lista esatta delle operazioni sui file, controlli, esito delle prove e messaggio di commit proposto. Per ogni aggiunta o modifica registrare SHA-256 e cambio di modalità se applicabile. Per una rimozione registrare il percorso, lo SHA-256 del contenuto di partenza e l’assenza attesa. Per una rinomina registrare origine e destinazione. Annotare esclusioni e motivi. Chiudere con `READY` se il pacchetto è pronto per l’approvazione del tipo dichiarato, oppure `BLOCKED` con ID, priorità, stato, file, fonte, conseguenza, proposta e verifica necessaria.

### Privacy e datasheet

- **PP-01.** Conservare il log originale in archivio locale con SHA-256. Nella copia condivisa sostituire i soli dati personali con segnaposto documentati e verificare che misure, criteri e risultati coincidano con l’originale. Controllare nel commit anche le identità Git di autore e committer.
- **PP-02.** Conservare i PDF locali con fonte, revisione e SHA-256. Se la ridistribuzione per la visibilità rilevata è priva di autorizzazione, pubblicare il riferimento ufficiale e tenere il PDF fuori dall’indice con un’esclusione mirata.

## PUBLISH CHECKPOINT

1. **Verificare l’approvazione esplicita** del pacchetto PREPARE e della destinazione. Ricontrollare immediatamente branch, HEAD, indice, azioni, modalità e SHA-256 contro il pacchetto approvato. Le modifiche manuali o di altre sessioni che toccano il pacchetto richiedono un nuovo PREPARE e una nuova approvazione. Lasciare fuori dall’indice il lavoro parallelo fuori perimetro. Se l’indice contiene modifiche estranee, sospendere e preservarlo.
2. **Controllare GitHub.** Rileggere la visibilità e verificare nuovamente la compatibilità del materiale in caso di variazione. Leggere la ref remota effettiva di `phase-ii/sensor-suite` e confrontarla con lo SHA approvato. Se il remoto è irraggiungibile, è avanzato o è divergente, sospendere e concordare come procedere.
3. **Committare i soli percorsi approvati.** Eseguire lo staging per percorsi espliciti. Verificare che differenze, contenuto e modalità nell’indice corrispondano al pacchetto, quindi committare con il messaggio approvato. Controllare l’identità del commit e verificare che l’intera serie in uscita contenga solo commit approvati. Se il commit o le ref si sono mossi nel frattempo, sospendere.
4. **Pubblicare sul solo branch operativo.** Usare un push ordinario con refspec esplicito, dal commit verificato a `refs/heads/phase-ii/sensor-suite` su `origin`. Rileggere la ref remota e verificarne la corrispondenza con lo SHA locale. Riportare branch, commit padre, commit locale, SHA remoto osservato e link GitHub al commit e al branch.
5. **Distinguere gli errori.** Una prova tecnica fallita o mancante si registra in Verification con il proprio esito. Un push respinto o interrotto si registra come errore di pubblicazione, con causa nota e SHA del commit locale da conservare. Se il push ha risposto con successo ma la rilettura fallisce, indicare «pubblicazione da confermare». Preservare il commit locale e l’indice. Reset, amend, rebase, merge e force push restano fuori da questa procedura di recupero.

### Modifiche concorrenti e conflitti Simulink

Se il remoto è avanzato, confrontare gli SHA e le modifiche dei colleghi, quindi concordare chi integra e ripetere PREPARE dopo l’integrazione autorizzata. Se due modifiche coinvolgono lo stesso `.slx`, preservare entrambe le versioni con SHA-256 e individuare sottosistemi, contratti e interfacce coinvolti. Usare il confronto modelli Simulink quando disponibile, concordare come integrare le modifiche e ripetere le prove pertinenti. La risoluzione richiede una decisione esplicita del gruppo. Il flusso di checkpoint prevede sospensione in caso di conflitto.

## Controlli ripetibili

Usare `git status --short --branch`, `git diff`, `git diff --cached`, `git diff --check`, `git check-ignore -v`, `git remote -v` e `git rev-parse` per ispezionare stato, contenuto, esclusioni e ref. Usare `git ls-remote --exit-code origin refs/heads/phase-ii/sensor-suite` o una lettura GitHub autenticata per verificare lo SHA remoto. Su macOS verificare i manifest con `shasum -a 256 -c` dalla radice prevista dal manifest. Questi controlli richiedono soltanto Git e uno strumento SHA-256. Confronti Simulink, giudizio sulle evidenze e autorizzazioni alla condivisione richiedono revisione umana.

## Esempio a fine M9

Se il banco gyro ha superato i criteri documentati e l’integrazione nel globale è ancora da provare, proporre il checkpoint verificato per il solo banco con messaggio `M9 - Record gyroscope bench verification`. Registrare variante, init e contratto nei documenti pertinenti, collegare log e hash in Verification, segnare l’integrazione `NOT RUN` e mantenere aperte le parti di CFG-01 prive di evidenza. Se la configurazione operativa resta Rev. 5.2, registrare gli hash del banco con la prova e conservare il manifest operativo. Dopo approvazione, applicare PUBLISH e verificare lo SHA pubblicato.
