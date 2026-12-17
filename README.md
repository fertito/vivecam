# vivecam

Affiche une webcam en direct dans les deux yeux d'un HTC Vive (première génération),
sans OpenVR ni SteamVR. Option : orientation de la tête par l'IMU du casque, envoyée
au bridge PPM ESP32 (`ref/taranis_telem_udp.ino`).

Le même code tourne sous **Linux** et sous **Windows** : le système est détecté
automatiquement (`vive_platform.py`).

| Fonction        | Linux                            | Windows                                        |
|-----------------|----------------------------------|------------------------------------------------|
| Écrans du casque| bail DRM de la sortie via Xorg   | fenêtre sans bord sur le moniteur du casque    |
| HID (IMU, alim.)| hidraw (règle udev)              | `hid.dll`, accès partagé, aucune installation |
| Caméra          | V4L2, `/dev/videoN`              | DirectShow, index `N` ou partie du nom         |
| Aperçu          | fenêtre X11 (xcb)                | fenêtre GDI                                    |
| ESP32           | `/dev/rfcomm0`                   | port COM Bluetooth, recherché automatiquement  |
| Configuration   | `~/.config/vivecam/`             | `%APPDATA%\vivecam\`                           |

## Installation sous Windows

```bat
py -3 -m venv .venv
.venv\Scripts\pip install -r requirements.txt
```

Puis `run.bat` (équivalent de `run.sh`), ou `.venv\Scripts\python vive_cam.py --help`.
Les touches sont les mêmes que sous Linux ; elles marchent aussi quand la fenêtre
d'aperçu a le focus.

## Cohabitation avec SteamVR (Windows)

SteamVR pilote le casque en **Direct Display Mode** : le pilote graphique cache alors
le casque au bureau et SteamVR est seul à pouvoir y dessiner. vive_cam, comme tout
programme autre que SteamVR, ne peut dessiner que sur un moniteur du bureau. Il y a
donc deux modes :

- **Mode SteamVR** (par défaut) : Direct Display Mode activé. SteamVR fonctionne
  normalement ; vive_cam ne trouve pas le casque.
- **Mode vivecam** : Direct Display Mode désactivé. Le casque devient un moniteur
  du bureau, que vive_cam recouvre de son image.

**vive_cam bascule tout seul** : au démarrage, si le Direct Display Mode est actif,
il demande à SteamVR de le désactiver ; en quittant (touche Q), il le réactive. Comptez
environ 30 s au démarrage et 25 s à la sortie : SteamVR est lancé, bascule, redémarre,
puis il est refermé. Pour ne pas basculer : `--keep-direct-mode`.

La bascule est faite **par SteamVR lui-même**, via l'URL qu'utilise son propre bouton
(`vrmonitor://directmode/disable-noui` / `enable-noui`, voir `steamvr_direct.py`).
vivecam n'écrit jamais dans les fichiers de SteamVR ni dans le pilote graphique ; il ne
fait que lire `steamvr.vrsettings` (mode actuel) et le journal de vrmonitor (SteamVR prêt).

Garde-fous :

- vive_cam refuse de démarrer si SteamVR tourne ;
- si SteamVR démarre pendant que vive_cam tourne, vive_cam s'arrête, réactive le
  Direct Display Mode et laisse SteamVR ouvert ;
- si vive_cam est interrompu brutalement, un fichier témoin
  (`%APPDATA%\vivecam\direct_mode_off_by_vivecam`) le signale : le vive_cam suivant
  réactivera le mode en quittant, ou `vivecam_mode.py steamvr` le fait tout de suite.

### `vivecam_mode.py`

```bat
.venv\Scripts\python vivecam_mode.py status     :: mode actuel, et pourquoi
.venv\Scripts\python vivecam_mode.py vivecam    :: rester en mode vivecam (pas de bascule à chaque lancement)
.venv\Scripts\python vivecam_mode.py steamvr    :: revenir au mode SteamVR
```

Options : `vivecam --close-steamvr` ferme SteamVR d'abord ; `steamvr --start` laisse
SteamVR ouvert après la bascule.

Après `vivecam_mode.py vivecam`, vive_cam démarre immédiatement et laisse le mode
vivecam en quittant (c'est un choix explicite), jusqu'à `vivecam_mode.py steamvr`.

## Limites connues sous Windows

- `--mode` n'est pas disponible : le casque utilise le mode que Windows donne à son
  moniteur (2160x1200 à 90 Hz normalement).
- Les images passent par le compositeur de Windows (DWM) : un peu plus de latence
  qu'avec le bail DRM de Linux, mais pas de déchirure.
- `vivecam_mode.py vivecam` étend le bureau comme Win+P › Étendre, ce qui allume
  aussi les autres moniteurs branchés mais éteints.
- La réparation de l'écran du portable (`PanelRefresher`, problème Intel + Xorg)
  n'existe que sous Linux.
