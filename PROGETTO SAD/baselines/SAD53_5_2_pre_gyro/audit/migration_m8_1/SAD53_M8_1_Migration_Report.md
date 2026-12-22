# SAD-53 — Rapporto M8.1

**9 dicembre 2026 · Rev. documentale 5.3 · Baseline funzionale Rev. 5.2**

## Backup e configurazione Git

Prima della copia erano disponibili 293 GiB. La copia integrale in `~/Desktop/MATLAB/SAD53_Backup_2026-12-09_M8.1/PROGETTO SAD/` coincide con l’originale per 490 file, 359.622.541 byte e 177 directory. `SHA256SUMS` è relativo alla directory copiata. La verifica del bundle ha recuperato `cd026633109ae743d3c4e7725c5c79a04ece38df` e `9cae81d2383d1eb267b871fd70e23a9a8dd6a512` in un repository bare temporaneo caricato con il prerequisito `783463b00069cee75cbd801103ba4c8950180c9e`. `git fsck --full --no-dangling` completato. Il primo tentativo di fetch del prerequisito si era fermato per un’espansione del refspec nella shell. Entrambi i log sono nella directory del backup.

Clone nuovo in `~/Desktop/MATLAB/SAD53_Phase_II/` con `origin=https://github.com/alessaaandras/SAD_project.git`. Branch locale `phase-ii/sensor-suite`, HEAD `cd026633109ae743d3c4e7725c5c79a04ece38df`, senza upstream. Sparse checkout cone sulla radice `PROGETTO SAD/baselines/SAD53_5_2_pre_gyro/`. Il checkout iniziale coincide con tutte le 56 voci del manifest pubblicato. Il branch e l’indice Git contengono il checkpoint originale. Le nuove consegne, gli strumenti M8.1 e la revisione documentale sono modifiche di lavoro locali. [Local Workspace](../../SAD53_Local_Workspace.md)

## Verifica nominale

- **Ambiente.** MATLAB R2026b Update 1, build 26.2.0.3433840, Simulink 26.2, macOS `maca64`. Licenza MATLAB disponibile e checkout Simulink riuscito. `MATLABPATH` rimosso per il batch, path predefinito ripristinato dal driver. Preferenze, cache, codegen e MAT sotto `.runtime/m8.1/`.
- **Integrità ed entry point.** 17/17 SHA-256 conformi prima e dopo. Da directory neutra si avvia il caller con percorso completo e si usa `which -all` su tutti i 17 nomi. Ogni nome punta a un unico file canonico. Il globale è caricato per percorso completo e i logger operano in memoria. SHA-256 del globale `8a69f4b4fe0382e0653b5eaadb58ab54bc3b3dd8b09c8009a7ea5a9b26221d0c`.
- **Configurazione.** `ode4`, passo fisso 0,1 s, durata 5.918,9 s, `w0=[0;0;0]`, `A0=[0 0 -1;0 1 0;1 0 0]`, GG e magnetico attivi, SRP inattiva. `rN_ts`, `vN_ts`, `BN_ts` hanno ciascuno 1.201 campioni, dal tempo zero allo stop time. Si usa il dato IGRF14 locale.
- **Criterio ed esito.** Comparatore storico `audit/github_release_plan/current.mat` dal backup verificato, SHA-256 `18d0389a27a30b87825976a5cd0342e8821e019515844b7453f0098624c96341`. Uguaglianza esatta di tipi, forme, tempi e valori richiesta per tutti i 26 campi. **PASS** con 59.190 tick e scarto massimo assoluto 0 in tutti i campi. Le tre porte solari sono `[5 1 59190]`. Conteggi di validità `[0 16191 0 38736 0]`.
- **Perimetro.** Prova nominale del globale migrato e risoluzione delle dipendenze nella sessione isolata. R, banco isolato, test hardware, attuatori e controllo conservano la rispettiva storia di verifica. I contributi restano INCOMING.

Per ripetere il batch predisporre `SAD53_M8_APP` con la radice applicativa, `SAD53_M8_RUNTIME` con una directory neutra nuova, `SAD53_M8_REFERENCE` con il comparatore verificato. Rimuovere `MATLABPATH` per la sola sessione, impostare `MATLAB_PREFDIR` a una directory diagnostica separata e aggiungere `audit/migration_m8_1/tools/` prima di invocare `m8_verify`. [Driver](tools/m8_verify.m) · [Log MATLAB](nominal.log) · [Mappa delle evidenze](Evidence_Map.md)

## Consegna al progetto ChatGPT

Percorsi dei file da trasferire, relativi alla radice applicativa salvo la prima voce.

1. `AGENTS.md` alla radice **del clone**.
2. `README.md`.
3. `docs/SAD53_Technical_Baseline.md`.
4. `docs/SAD53_Verification.md`.
5. `docs/SAD53_Decision_Log.md`.
6. `SAD53_Local_Workspace.md`.
7. `audit/SAD53_sources.sha256`.
8. `audit/SAD53_Current_Non_Regression_Report.md`.
9. `audit/migration_m8_1/SAD53_M8_1_Migration_Report.md`.
10. `audit/migration_m8_1/Evidence_Map.md`.
11. `audit/migration_m8_1/nominal.log`.
12. `incoming/README.md`.
13. `incoming/provenance.tsv`.

I quattro sorgenti già identificati in ChatGPT e l’Interface Layout Report restano associati ai loro hash e alle relative prove. In una nuova chat Codex selezionare la cartella del clone, leggere AGENTS e completare M8 dai rilievi CFG-01 e CFG-02. Il Decision Log riporta responsabilità, roadmap e SSFR.
