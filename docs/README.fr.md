<p align="center">
  <img src="../assets/volpe.png" alt="Volpe Studio" width="120">
</p>

<h1 align="center">Volpe Studio</h1>

<p align="center">
  <a href="../README.md">English</a> |
  <a href="README.it.md">Italiano</a> |
  <a href="README.de.md">Deutsch</a> |
  <b>Français</b> |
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

Logiciel libre pour Linux destiné au scanner 3D 3DMakerpro **Fox** : numériser, nettoyer, mesurer et exporter. Écrit en Rust.

<p align="center">
<picture>
  <source media="(prefers-color-scheme: light)" srcset="images/edit-light.png">
  <img src="images/edit-dark.png" alt="Volpe Studio avec le modèle terminé d'une figurine d'ours" width="100%">
</picture>
<br>
<sub>Une figurine d'ours numérisée avec le Fox et ouverte dans Volpe Studio. Les scans bruts ont été nettoyés, alignés et fusionnés <b>par un assistant IA au moyen du serveur MCP</b> de Volpe Studio. Il a aussi utilisé ses propres scripts : voir plus bas.</sub>
</p>

> **Ceci est une bêta.** Elle a été testée avec un seul Fox, sur un seul ordinateur sous Ubuntu. Gardez une copie de ce qui compte.
>
> **Il vous faut le fichier de calibrage de votre propre scanner** (`calib_<numéro de série>.txt`). Volpe Studio ne peut ni le créer ni le télécharger, et ne peut pas numériser sans lui. Si vous ne l'avez pas, demandez-le au vendeur ou au fabricant de votre scanner. Ouvrir, modifier et mesurer des modèles fonctionne sans scanner.

## Ce qu'il fait

- **Numériser** à main levée ou sur un plateau tournant, avec un aperçu 3D en direct
- **Nettoyer** : arrière-plan, points isolés, morceaux détachés, trous, lissage
- **Réparer** un scan où l'objet a été enregistré deux fois
- **Réunir** plusieurs scans du même objet en un seul modèle
- **Mesurer** distances, angles, surfaces, volumes, coupes et épaisseurs
- **Texturer** à partir de photos ordinaires (le Fox ne voit que des niveaux de gris)
- **Exporter** en PLY, OBJ, STL, XYZ, ASC et OFF, pour l'impression 3D ou la CAO
- **Travailler avec des assistants IA** grâce au serveur MCP intégré
- Sept langues, thèmes sombre et clair

## Du scan brut au modèle terminé, avec l'IA

<p align="center">
<picture>
  <source media="(prefers-color-scheme: light)" srcset="images/before-light.png">
  <img src="images/before-dark.png" alt="Scan brut" width="49%">
</picture>
<picture>
  <source media="(prefers-color-scheme: light)" srcset="images/after-light.png">
  <img src="images/after-dark.png" alt="Après l'assistant IA" width="49%">
</picture>
<br>
<sub><b>L'optimisation a été faite par un assistant IA avec MCP, et non par un simple clic dans le programme.</b> À gauche : un scan brut où le suivi a été perdu et où l'ours a été enregistré deux fois. À droite : le résultat. L'assistant a utilisé les outils MCP pour le premier alignement et la surface finale, et ses propres scripts pour replacer 940 images de trois scans, retirer l'arrière-plan et corriger le bout du nez et des pieds. Le dessous provient de deux scans antérieurs. Ces étapes sont désormais des outils MCP et des boutons du programme.</sub>
</p>

## Installation

Téléchargez le `.deb` pour Ubuntu 22.04 ou plus récent, ou Debian 12 ou plus récent (amd64) depuis les [versions publiées](https://github.com/ALENOC/volpe-studio/releases), puis :

```bash
sudo apt install ./volpe_*_amd64.deb
```

## Premier scan

1. Branchez le scanner et importez son fichier de calibrage depuis le menu **Appareil**.
2. Choisissez **Main levée**. Gardez l'objet à 25-40 cm et baissez la luminosité jusqu'à ce que le rouge disparaisse.
3. Si le scanner reste fixe et que vous tournez l'objet, cochez **Ignorer l'arrière-plan** et laissez au moins 5 cm de vide derrière l'objet.
4. Appuyez sur **Scanner** et bougez lentement. Si le suivi est perdu, revenez sur une partie déjà numérisée et attendez.
5. Appuyez sur **Terminer** et patientez : c'est là que les petites dérives sont corrigées.
6. Dans **Édition**, utilisez **Traiter** pour transformer les points en surface.

Si l'objet apparaît en double, ouvrez **Appareil** > **Images du scan** et appuyez sur **Réparer le scan** : chaque image est remise à sa place.

Pour compléter le dessous, numérisez l'objet une seconde fois dans une autre position. Dans **Édition**, affichez les deux scans et appuyez sur le grand bouton **Aligner**. Choisissez ensuite **Fusionner à partir des images (meilleure qualité)**, ou **Combler seulement ce qui manque à la référence** pour n'ajouter que les zones manquantes.

## Assistants IA : le serveur MCP

MCP est un moyen courant pour les assistants IA d'utiliser des programmes. Volpe Studio comprend un serveur, `volpe-mcp`, qui donne 18 outils à l'assistant. Vous demandez avec vos propres mots, par exemple :

- « Dans ce scan, l'objet est en double. Répare-le et montre-moi le résultat. »
- « Nettoie ce scan, ferme les trous et enregistre un STL pour l'impression. »
- « Aligne ces deux scans, fusionne-les et dis-moi la taille du modèle. »
- « Quelle est l'épaisseur des parois de cette pièce ? Mesure une coupe à 20 mm. »

### Ce qu'il peut faire

| Outils | À quoi ils servent |
|---|---|
| `check_scan` | dire si un scan est bon et ce qu'il faut faire ensuite |
| `repair_scan` | remettre chaque image à sa place : corriger un objet en double ou réunir plusieurs scans avec le meilleur détail |
| `complete_scan` | combler seulement les zones manquantes avec un autre scan |
| `clean_scan` | retirer l'arrière-plan et les morceaux détachés |
| `view_model` | regarder le modèle : images depuis huit côtés au plus |
| `process_mesh` | réparer, lisser, simplifier et reconstruire une surface, avec un niveau de détail réglable |
| `align_meshes` | aligner deux scans et les fusionner |
| `measure_mesh` | surface, volume, coupes, épaisseur des parois, courbure |
| `mesh_info` | taille, points et triangles d'un modèle |
| `convert` | changer de format : PLY, OBJ, STL, ASC, XYZ |
| `fuse` | réunir des cartes de profondeur en points ou en surface |
| `probe` `capture` | trouver le scanner et prendre des paires d'images |
| `calib_store` `calib_parse` `device_validate` `brightness_levels` | lire et ranger les fichiers de calibrage, lister les niveaux de luminosité |
| `turntable_discover` | lister les ports série des plateaux tournants |

Un travail habituel : vérifier le scan, le réparer, combler ce qui manque, créer la surface, regarder le résultat.

### Ce qu'il ne peut pas faire

Il ne commande pas la fenêtre du programme et ne réalise pas de scan à main levée. Il travaille sur des fichiers : ouvrez le résultat dans Volpe Studio pour le voir. Il ne peut pas inventer ce que le scanner n'a jamais vu : les trous fermés sont une supposition.

### Connecter un assistant

Ouvrez **Fichier** > **Paramètres** > **Assistants IA**, appuyez sur **Copier** et collez le texte dans les paramètres MCP de votre assistant. **Vérifier le serveur** indique s'il fonctionne.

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
  <img src="images/mcp-settings-dark.png" alt="La page Assistants IA des paramètres" width="100%">
</picture>
</p>

### Vous décidez de ce qui est permis

- **Autoriser les assistants IA** active ou bloque tous les outils.
- **Autoriser l'utilisation du scanner** concerne le scanner et les ports des plateaux tournants.
- **Autoriser les images des modèles** est désactivé au départ. Une fois activé, l'assistant peut voir ce que vous avez numérisé.
- **Limiter à un dossier** garde les outils dans un seul dossier.

Le serveur fonctionne sur votre ordinateur, seulement quand l'assistant le lance, et n'ouvre aucun port réseau. Les réponses des outils (noms de fichiers, dimensions, numéro de série du scanner, valeurs d'un fichier de calibrage) parviennent toutefois à l'assistant, et éventuellement à l'entreprise qui l'exploite. Les outils ne remplacent jamais un fichier qui existait déjà. Vérifiez tout de même le résultat.

## Limites à connaître

- Les objets brillants, transparents ou très sombres laissent des trous : un spray matifiant aide.
- Les objets lisses et ronds (balle, cylindre) n'offrent aucun repère au suivi.
- Des mouvements rapides peuvent faire perdre le suivi et enregistrer l'objet deux fois. **Réparer le scan** corrige souvent ce défaut, mais pas toujours.
- Pas encore vérifiés : d'autres Fox, les plateaux motorisés, l'anneau lumineux et les projets créés avec un téléphone.
- Les traductions doivent être relues par des locuteurs natifs.

## Problèmes et idées

Ouvrez une [issue](https://github.com/ALENOC/volpe-studio/issues/new/choose) et choisissez le formulaire adapté. Ne publiez ni votre fichier de calibrage ni votre numéro de série, et souvenez-vous qu'un fichier `.frames` contient la forme de ce que vous avez numérisé.

## En savoir plus

- [Manuel : toutes les fonctions, ligne de commande, compilation (en anglais)](MANUAL.md)
- [Contribuer (en anglais)](../CONTRIBUTING.md)

## Licence

<a href="../LICENSE"><img src="https://img.shields.io/badge/license-GPL--3.0--or--later-blue?style=for-the-badge" alt="GPL-3.0-or-later"></a>

Volpe Studio est un logiciel libre sous [GNU GPL](../LICENSE), version 3 ou ultérieure, sans aucune garantie. Ce que vous numérisez vous appartient. [La licence expliquée simplement](license/fr.md).

Projet indépendant, ni affilié à 3DMakerpro ni approuvé par cette société. Les noms de produits appartiennent à leurs propriétaires et indiquent seulement le matériel pris en charge.
