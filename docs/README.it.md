<p align="center">
  <img src="../assets/volpe.png" alt="Volpe Studio" width="120">
</p>

<h1 align="center">Volpe Studio</h1>

<p align="center">
  <a href="../README.md">English</a> |
  <b>Italiano</b> |
  <a href="README.de.md">Deutsch</a> |
  <a href="README.fr.md">Français</a> |
  <a href="README.es.md">Español</a> |
  <a href="README.pt.md">Português</a> |
  <a href="README.zh.md">简体中文</a>
</p>

<p align="center">
  <a href="https://github.com/ALENOC/volpe-studio/releases"><img src="https://img.shields.io/github/v/release/ALENOC/volpe-studio?include_prereleases&label=release&color=f0954a" alt="Release"></a>
  <a href="../LICENSE"><img src="https://img.shields.io/badge/license-GPL--3.0--or--later-blue" alt="License: GPL-3.0-or-later"></a>
  <a href="https://github.com/ALENOC/volpe-studio/actions/workflows/package.yml"><img src="https://github.com/ALENOC/volpe-studio/actions/workflows/package.yml/badge.svg?branch=main" alt="Package"></a>
  <a href="https://github.com/ALENOC/volpe-studio/releases"><img src="https://img.shields.io/badge/status-beta-orange" alt="Status: beta"></a>
  <a href="https://github.com/ALENOC/volpe-studio/releases"><img src="https://img.shields.io/badge/Linux-amd64-333?logo=linux&logoColor=white" alt="Linux amd64"></a>
  <a href="../volpe/README.md"><img src="https://img.shields.io/badge/Rust-stable-b7410e?logo=rust&logoColor=white" alt="Written in Rust"></a>
  <a href="MANUAL.md"><img src="https://img.shields.io/badge/MCP%20server-18%20tools-6f42c1" alt="MCP server: 18 tools"></a>
</p>

Software gratuito e libero per Linux per lo scanner 3D 3DMakerpro **Fox**: scansiona, pulisce, misura ed esporta. Scritto in Rust.

<p align="center">
<picture>
  <source media="(prefers-color-scheme: light)" srcset="images/edit-light.png">
  <img src="images/edit-dark.png" alt="Volpe Studio con il modello finito di una statuina a forma di orso" width="100%">
</picture>
<br>
<sub>Una statuina a forma di orso scansionata con il Fox e aperta in Volpe Studio. Le scansioni grezze sono state pulite, allineate e unite <b>da un assistente AI tramite il server MCP</b> di Volpe Studio. Ha usato anche script propri: vedi sotto.</sub>
</p>

> **Questa è una beta.** È stata provata con un solo Fox, su un solo computer con Ubuntu. Conserva una copia di ciò che conta.
>
> **Serve il file di calibrazione del tuo scanner** (`calib_<numero di serie>.txt`). Volpe Studio non può crearlo né scaricarlo, e senza non può scansionare. Se non lo hai, chiedilo a chi ha venduto o prodotto il tuo scanner. Aprire, modificare e misurare modelli funziona anche senza scanner.

## Cosa fa

- **Scansiona** a mano o su piatto rotante, con anteprima 3D dal vivo
- **Pulisce**: sfondo, punti isolati, pezzi staccati, fori, levigatura
- **Ripara** le scansioni in cui l'oggetto è stato registrato due volte
- **Unisce** più scansioni dello stesso oggetto in un solo modello
- **Misura** distanze, angoli, aree, volumi, sezioni e spessori
- **Applica texture** da normali foto (il Fox vede solo toni di grigio)
- **Esporta** in PLY, OBJ, STL, XYZ, ASC e OFF, per stampa 3D o CAD
- **Lavora con gli assistenti AI** tramite il server MCP incluso
- Sette lingue, tema scuro e chiaro

## Dalla scansione grezza al modello finito, con l'AI

<p align="center">
<picture>
  <source media="(prefers-color-scheme: light)" srcset="images/before-light.png">
  <img src="images/before-dark.png" alt="Scansione grezza" width="49%">
</picture>
<picture>
  <source media="(prefers-color-scheme: light)" srcset="images/after-light.png">
  <img src="images/after-dark.png" alt="Dopo l'assistente AI" width="49%">
</picture>
<br>
<sub><b>L'ottimizzazione è stata fatta da un assistente AI con MCP, non con un solo clic nel programma.</b> A sinistra: una scansione grezza in cui il tracciamento si è perso e l'orso è stato registrato due volte. A destra: il risultato. L'assistente ha usato gli strumenti MCP per il primo allineamento e per la superficie finale, e propri script per ricollocare 940 fotogrammi di tre scansioni, togliere lo sfondo e correggere le punte del naso e dei piedi. Il fondo viene da due scansioni precedenti. Questi passaggi ora sono strumenti MCP e pulsanti del programma.</sub>
</p>

## Installazione

Scarica il `.deb` per Ubuntu 22.04 o successivo, oppure Debian 12 o successivo (amd64) dalle [release](https://github.com/ALENOC/volpe-studio/releases), poi:

```bash
sudo apt install ./volpe_*_amd64.deb
```

## Prima scansione

1. Collega lo scanner e importa il suo file di calibrazione dal menu **Dispositivo**.
2. Scegli **A mano**. Tieni l'oggetto a 25-40 cm e abbassa la luminosità finché non spariscono le zone rosse.
3. Se lo scanner sta fermo e giri l'oggetto, attiva **Ignora lo sfondo** e lascia almeno 5 cm di spazio vuoto dietro l'oggetto.
4. Premi **Scansiona** e muoviti piano. Se il tracciamento si perde, torna su una parte già ripresa e aspetta.
5. Premi **Termina** e attendi: è qui che vengono corretti i piccoli spostamenti.
6. In **Modifica** usa **Elabora** per trasformare i punti in una superficie.

Se l'oggetto appare doppio, apri **Dispositivo** > **Fotogrammi della scansione** e premi **Ripara scansione**: ogni fotogramma viene rimesso al suo posto.

Per completare il fondo, scansiona di nuovo l'oggetto in un'altra posizione. In **Modifica** rendi visibili le due scansioni e premi il pulsante grande **Allinea**. Poi scegli **Unisci dai fotogrammi (qualità migliore)**, oppure **Riempi solo ciò che manca al riferimento** per aggiungere solo le parti mancanti.

## Assistenti AI: il server MCP

MCP è un modo comune con cui gli assistenti AI usano i programmi. Volpe Studio include un server, `volpe-mcp`, che mette a disposizione dell'assistente 18 strumenti. Chiedi con parole tue, per esempio:

- "In questa scansione l'oggetto è doppio. Riparala e mostrami il risultato."
- "Pulisci questa scansione, chiudi i fori e salva un STL per la stampa."
- "Allinea queste due scansioni, uniscile e dimmi quanto è grande il modello."
- "Quanto sono spesse le pareti di questo pezzo? Misura una sezione a 20 mm."

### Cosa può fare

| Strumenti | A cosa servono |
|---|---|
| `check_scan` | dire quanto è buona una scansione e cosa fare dopo |
| `repair_scan` | rimettere a posto ogni fotogramma: elimina il doppione, o unisce più scansioni in una con il miglior dettaglio |
| `complete_scan` | riempire solo le parti mancanti con un'altra scansione |
| `clean_scan` | togliere sfondo e pezzi staccati |
| `view_model` | guardare il modello: immagini da un massimo di otto lati |
| `process_mesh` | riparare, levigare, semplificare e ricostruire una superficie, con dettaglio regolabile |
| `align_meshes` | allineare due scansioni e unirle |
| `measure_mesh` | area, volume, sezioni, spessore delle pareti, curvatura |
| `mesh_info` | dimensioni, punti e triangoli di un modello |
| `convert` | cambiare formato: PLY, OBJ, STL, ASC, XYZ |
| `fuse` | unire mappe di profondità in punti o superficie |
| `probe` `capture` | trovare lo scanner e scattare coppie di immagini |
| `calib_store` `calib_parse` `device_validate` `brightness_levels` | leggere e conservare i file di calibrazione, elencare i livelli di luminosità |
| `turntable_discover` | elencare le porte seriali dei piatti rotanti |

Un lavoro tipico: controllare la scansione, ripararla, riempire ciò che manca, creare la superficie, guardare il risultato.

### Cosa non può fare

Non comanda la finestra del programma e non esegue scansioni a mano. Lavora sui file: apri il risultato in Volpe Studio per vederlo. Non può inventare ciò che lo scanner non ha visto: i fori chiusi sono un'ipotesi.

### Collegare un assistente

Apri **File** > **Impostazioni** > **Assistenti AI**, premi **Copia** e incolla il testo nelle impostazioni MCP del tuo assistente. **Verifica il server** ti dice se funziona.

```json
{
  "mcpServers": {
    "volpe": { "command": "/usr/bin/volpe-mcp" }
  }
}
```

<p align="center">
<picture>
  <source media="(prefers-color-scheme: light)" srcset="images/mcp-settings-light.png">
  <img src="images/mcp-settings-dark.png" alt="La pagina Assistenti AI delle impostazioni" width="100%">
</picture>
</p>

### Decidi tu cosa è permesso

- **Consenti agli assistenti AI** attiva o blocca tutti gli strumenti.
- **Consenti l'uso dello scanner** riguarda lo scanner e le porte dei piatti rotanti.
- **Consenti immagini dei modelli** all'inizio è spento. Quando è acceso, l'assistente può vedere ciò che hai scansionato.
- **Limita a una cartella** tiene gli strumenti dentro una sola cartella.

Il server funziona sul tuo computer, solo quando l'assistente lo avvia, e non apre porte di rete. Le risposte degli strumenti (nomi dei file, dimensioni, numero di serie dello scanner, valori di un file di calibrazione) arrivano però all'assistente, ed eventualmente all'azienda che lo gestisce. Gli strumenti non sostituiscono mai un file che c'era già. Controlla comunque il risultato.

## Limiti da conoscere

- Gli oggetti lucidi, trasparenti o molto scuri lasciano buchi: aiuta uno spray opacizzante.
- Gli oggetti lisci e tondi (una palla, un cilindro) non danno appigli al tracciamento.
- I movimenti veloci possono far perdere il tracciamento e registrare l'oggetto due volte. **Ripara scansione** spesso lo corregge, ma non sempre.
- Non ancora verificati: altri Fox, piatti rotanti motorizzati, luce ad anello e progetti creati con il telefono.
- Le traduzioni vanno riviste da persone madrelingua.

## Problemi e idee

Apri una [issue](https://github.com/ALENOC/volpe-studio/issues/new/choose) e scegli il modulo adatto. Non pubblicare il file di calibrazione né il numero di serie, e ricorda che un file `.frames` contiene la forma di ciò che hai scansionato.

## Altro

- [Manuale: tutte le funzioni, riga di comando, compilazione (in inglese)](MANUAL.md)
- [Contribuire (in inglese)](../CONTRIBUTING.md)

## Licenza

<a href="../LICENSE"><img src="https://img.shields.io/badge/license-GPL--3.0--or--later-blue?style=for-the-badge" alt="GPL-3.0-or-later"></a>

Volpe Studio è software libero con licenza [GNU GPL](../LICENSE), versione 3 o successiva, senza alcuna garanzia. Ciò che scansioni è tuo. [La licenza spiegata in parole semplici](license/it.md).

Progetto indipendente, non affiliato a 3DMakerpro né approvato da essa. I nomi dei prodotti appartengono ai rispettivi proprietari e servono solo a indicare l'hardware supportato.
