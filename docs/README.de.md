<p align="center">
  <img src="../assets/volpe.png" alt="Volpe Studio" width="120">
</p>

<h1 align="center">Volpe Studio</h1>

<p align="center">
  <a href="../README.md">English</a> |
  <a href="README.it.md">Italiano</a> |
  <b>Deutsch</b> |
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

Freie Linux-Software für den 3D-Scanner 3DMakerpro **Fox**: scannen, bereinigen, messen und exportieren. In Rust geschrieben.

<p align="center">
<picture>
  <source media="(prefers-color-scheme: light)" srcset="images/edit-light.png">
  <img src="images/edit-dark.png" alt="Volpe Studio mit dem fertigen Modell einer Bärenfigur" width="100%">
</picture>
<br>
<sub>Eine mit dem Fox gescannte Bärenfigur, geöffnet in Volpe Studio. Die Rohscans wurden <b>von einem KI-Assistenten über den MCP-Server</b> von Volpe Studio bereinigt, ausgerichtet und vereint. Er nutzte auch eigene Skripte: siehe unten.</sub>
</p>

> **Dies ist eine Beta.** Sie wurde mit einem einzigen Fox auf einem einzigen Ubuntu-Computer getestet. Bewahren Sie Kopien wichtiger Daten auf.
>
> **Sie brauchen die Kalibrierungsdatei Ihres eigenen Scanners** (`calib_<Seriennummer>.txt`). Volpe Studio kann sie weder erstellen noch herunterladen und ohne sie nicht scannen. Falls sie fehlt, fragen Sie den Verkäufer oder Hersteller Ihres Scanners. Modelle öffnen, bearbeiten und messen geht auch ohne Scanner.

## Funktionen

- **Scannen** aus der Hand oder auf dem Drehteller, mit 3D-Vorschau in Echtzeit
- **Bereinigen**: Hintergrund, Streupunkte, lose Teile, Löcher, Glättung
- **Reparieren** von Scans, in denen das Objekt doppelt aufgenommen wurde
- **Vereinen** mehrerer Scans desselben Objekts zu einem Modell
- **Messen** von Abständen, Winkeln, Flächen, Volumen, Schnitten und Wandstärken
- **Textur** aus gewöhnlichen Fotos (der Fox selbst sieht nur Graustufen)
- **Exportieren** als PLY, OBJ, STL, XYZ, ASC und OFF, für 3D-Druck oder CAD
- **Arbeiten mit KI-Assistenten** über den eingebauten MCP-Server
- Sieben Sprachen, dunkles und helles Design

## Vom Rohscan zum fertigen Modell, mit KI

<p align="center">
<picture>
  <source media="(prefers-color-scheme: light)" srcset="images/before-light.png">
  <img src="images/before-dark.png" alt="Rohscan" width="49%">
</picture>
<picture>
  <source media="(prefers-color-scheme: light)" srcset="images/after-light.png">
  <img src="images/after-dark.png" alt="Nach dem KI-Assistenten" width="49%">
</picture>
<br>
<sub><b>Die Optimierung hat ein KI-Assistent mit MCP durchgeführt, nicht ein einzelner Klick im Programm.</b> Links: ein Rohscan, bei dem die Verfolgung verloren ging und der Bär doppelt aufgenommen wurde. Rechts: das Ergebnis. Der Assistent nutzte die MCP-Werkzeuge für die erste Ausrichtung und die endgültige Oberfläche sowie eigene Skripte, um 940 Bilder aus drei Scans neu zu platzieren, den Hintergrund zu entfernen und die Spitzen von Nase und Füßen zu korrigieren. Die Unterseite stammt aus zwei früheren Scans. Diese Schritte sind jetzt MCP-Werkzeuge und Schaltflächen im Programm.</sub>
</p>

## Installation

Laden Sie das `.deb` für Ubuntu ab 22.04 oder Debian ab 12 (amd64) von den [Releases](https://github.com/ALENOC/volpe-studio/releases) herunter, dann:

```bash
sudo apt install ./volpe_*_amd64.deb
```

## Erster Scan

1. Schließen Sie den Scanner an und importieren Sie seine Kalibrierungsdatei über das Menü **Gerät**.
2. Wählen Sie **Handscan**. Halten Sie das Objekt in 25 bis 40 cm Abstand und verringern Sie die Helligkeit, bis kein Rot mehr erscheint.
3. Wenn der Scanner stillsteht und Sie das Objekt drehen, aktivieren Sie **Hintergrund ignorieren** und lassen Sie hinter dem Objekt mindestens 5 cm frei.
4. Drücken Sie **Scannen** und bewegen Sie sich langsam. Geht die Verfolgung verloren, kehren Sie zu einem bereits gescannten Teil zurück und warten Sie.
5. Drücken Sie **Fertigstellen** und warten Sie: Jetzt werden kleine Abweichungen korrigiert.
6. In **Bearbeiten** machen Sie mit **Verarbeiten** aus den Punkten eine Oberfläche.

Erscheint das Objekt doppelt, öffnen Sie **Gerät** > **Einzelbilder des Scans** und drücken Sie **Scan reparieren**: Jedes Einzelbild wird neu an seinen Platz gesetzt.

Für die Unterseite scannen Sie das Objekt noch einmal in einer anderen Lage. Blenden Sie in **Bearbeiten** beide Scans ein und drücken Sie die große Schaltfläche **Ausrichten**. Wählen Sie dann **Aus Einzelbildern vereinen (beste Qualität)** oder **Nur Fehlendes der Referenz ergänzen**, um nur die fehlenden Bereiche hinzuzufügen.

## KI-Assistenten: der MCP-Server

MCP ist ein verbreiteter Weg, über den KI-Assistenten Programme benutzen. Volpe Studio enthält den Server `volpe-mcp`, der einem Assistenten 18 Werkzeuge gibt. Sie fragen in eigenen Worten, zum Beispiel:

- „In diesem Scan ist das Objekt doppelt. Repariere ihn und zeig mir das Ergebnis.“
- „Bereinige diesen Scan, schließe die Löcher und speichere ein STL zum Drucken.“
- „Richte diese zwei Scans aus, vereine sie und sag mir, wie groß das Modell ist.“
- „Wie dick sind die Wände dieses Teils? Miss einen Schnitt bei 20 mm.“

### Was er kann

| Werkzeuge | Aufgabe |
|---|---|
| `check_scan` | sagen, wie gut ein Scan ist und was als Nächstes zu tun ist |
| `repair_scan` | jedes Einzelbild neu platzieren: doppelte Objekte beheben oder mehrere Scans mit bestem Detail vereinen |
| `complete_scan` | nur die fehlenden Bereiche mit einem anderen Scan ergänzen |
| `clean_scan` | Hintergrund und lose Teile entfernen |
| `view_model` | das Modell ansehen: Bilder von bis zu acht Seiten |
| `process_mesh` | Oberflächen reparieren, glätten, vereinfachen und neu aufbauen, mit einstellbarem Detailgrad |
| `align_meshes` | zwei Scans ausrichten und vereinen |
| `measure_mesh` | Fläche, Volumen, Schnitte, Wandstärke, Krümmung |
| `mesh_info` | Größe, Punkte und Dreiecke eines Modells |
| `convert` | Format ändern: PLY, OBJ, STL, ASC, XYZ |
| `fuse` | Tiefenbilder zu Punkten oder einer Oberfläche verbinden |
| `probe` `capture` | den Scanner finden und Bildpaare aufnehmen |
| `calib_store` `calib_parse` `device_validate` `brightness_levels` | Kalibrierungsdateien lesen und ablegen, Helligkeitsstufen auflisten |
| `turntable_discover` | die seriellen Anschlüsse von Drehtellern auflisten |

Ein üblicher Ablauf: Scan prüfen, reparieren, Fehlendes ergänzen, Oberfläche erzeugen, Ergebnis ansehen.

### Was er nicht kann

Er steuert nicht das Programmfenster und führt keinen Handscan durch. Er arbeitet mit Dateien: Öffnen Sie das Ergebnis in Volpe Studio, um es zu sehen. Er kann nichts erfinden, was der Scanner nie gesehen hat: Geschlossene Löcher sind eine Annahme.

### Einen Assistenten verbinden

Öffnen Sie **Datei** > **Einstellungen** > **KI-Assistenten**, drücken Sie **Kopieren** und fügen Sie den Text in die MCP-Einstellungen Ihres Assistenten ein. **Server prüfen** zeigt, ob er funktioniert.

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
  <img src="images/mcp-settings-dark.png" alt="Die Seite KI-Assistenten in den Einstellungen" width="100%">
</picture>
</p>

### Sie bestimmen, was erlaubt ist

- **KI-Assistenten erlauben** schaltet alle Werkzeuge ein oder aus.
- **Verwendung des Scanners erlauben** betrifft den Scanner und die Anschlüsse der Drehteller.
- **Bilder der Modelle erlauben** ist anfangs aus. Ist es an, kann der Assistent sehen, was Sie gescannt haben.
- **Auf einen Ordner beschränken** hält die Werkzeuge in einem einzigen Ordner.

Der Server läuft auf Ihrem Computer, nur wenn der Assistent ihn startet, und öffnet keinen Netzwerkport. Die Antworten der Werkzeuge (Dateinamen, Maße, Seriennummer des Scanners, Werte einer Kalibrierungsdatei) gelangen jedoch zum Assistenten und möglicherweise zu dessen Betreiber. Die Werkzeuge ersetzen nie eine Datei, die schon vorher da war. Prüfen Sie das Ergebnis trotzdem.

## Bekannte Grenzen

- Glänzende, durchsichtige und sehr dunkle Objekte hinterlassen Löcher: Ein Mattierungsspray hilft.
- Glatte runde Objekte (Kugel, Zylinder) bieten der Verfolgung keinen Halt.
- Schnelle Bewegungen können die Verfolgung unterbrechen, sodass das Objekt doppelt aufgenommen wird. **Scan reparieren** behebt das oft, aber nicht immer.
- Noch nicht geprüft: andere Fox-Geräte, motorisierte Drehteller, das Ringlicht und mit dem Telefon erstellte Projekte.
- Die Übersetzungen sollten von Muttersprachlern geprüft werden.

## Probleme und Ideen

Öffnen Sie ein [Issue](https://github.com/ALENOC/volpe-studio/issues/new/choose) und wählen Sie das passende Formular. Veröffentlichen Sie weder Ihre Kalibrierungsdatei noch Ihre Seriennummer, und bedenken Sie, dass eine `.frames`-Datei die Form des gescannten Objekts enthält.

## Weiteres

- [Handbuch: alle Funktionen, Befehlszeile, Kompilieren (auf Englisch)](MANUAL.md)
- [Mitwirken (auf Englisch)](../CONTRIBUTING.md)

## Lizenz

<a href="../LICENSE"><img src="https://img.shields.io/badge/license-GPL--3.0--or--later-blue?style=for-the-badge" alt="GPL-3.0-or-later"></a>

Volpe Studio ist freie Software unter der [GNU GPL](../LICENSE), Version 3 oder später, ohne jede Garantie. Was Sie scannen, gehört Ihnen. [Die Lizenz in einfachen Worten](license/de.md).

Unabhängiges Projekt, weder mit 3DMakerpro verbunden noch von 3DMakerpro unterstützt. Produktnamen gehören ihren Eigentümern und bezeichnen nur die unterstützte Hardware.
