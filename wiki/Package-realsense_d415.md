# Package — realsense_d415

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## Rôle

Launch local (`rs_launch.py`) du pilote externe `realsense2_camera` pour la caméra Intel RealSense D415. Namespace et nom `camera`, d’où les topics `/camera/camera/...`.

## Commande autonome

```bash
ros2 launch realsense_d415 rs_launch.py align_depth.enable:=true enable_sync:=true
```

Ne pas lancer la caméra en même temps que le bringup (`camera:=false` pour la tester seule).

## Paramètres principaux

| Argument | Défaut du launch | Passé par `robot.launch.py` |
|---|---|---|
| `enable_color` / `enable_depth` | `true` / `true` | `true` / `true` |
| `rgb_camera.color_profile` | `640,480,30` | — |
| `depth_module.depth_profile` | `640,480,30` | — |
| `enable_sync` | `false` | `true` |
| `align_depth.enable` | `false` | `true` |
| `publish_tf` | `true` | `true` |
| `pointcloud.enable` | `false` | — |
| `serial_no` | `''` | — (à fixer s’il y a plusieurs caméras) |

Liste complète : `ros2 launch realsense_d415 rs_launch.py --show-args`.

## Fichiers

`config/global_settings.yaml` : `use_lifecycle_node: false`. Le launch le cherche avec un chemin relatif à `__file__`; en cas de `FileNotFoundError`, vérifier l’installation ([État du code](Etat-du-code)).

Le pilote publie ses repères sous `camera_link`; la pose de `camera_link` vient du modèle ([Capteurs](Capteurs)).
