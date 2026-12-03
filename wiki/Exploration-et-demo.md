# Démonstration aller-retour avec le bras UR

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

> Les anciens explorateurs autonomes (`minos_explorer`) ont été retirés du code.

## Principe

Le nœud `aller_retour` (package [minos_demos](Package-minos_demos)) fait la boucle suivante avec Nav2 et un bras Universal Robots :

1. Aller au point **B**, lancer le programme UR `AA_MINOS_DROP.urp`, attendre la fin.
2. Revenir au point **A**, attendre 3 s.
3. Retourner à B et lancer `AA_MINOS_PICK.urp`, et ainsi de suite (DROP/PICK en alternance).

Si le bras signale un échec, le robot refait B → A → B et réessaie le même programme. La démo ne part que si `/robot_state` vaut **`Autonome`**; quitter ce mode annule le but Nav2 en cours.

## Lancer

1. Robot localisé avec Nav2 actif ([Navigation](Navigation)).
2. Pilote UR (Dashboard + RTDE), adresse du bras par défaut `10.71.30.63` :

```bash
ros2 launch minos_demos minos_ur.launch.py robot_ip:=10.71.30.63
```

3. La démo :

```bash
ros2 run minos_demos megageniale_demo
```

4. Passer en `Autonome` (panneau RViz, touche O ou bouton A).

## Définir les points A et B

Placer le robot à l’endroit voulu, puis :

```bash
ros2 run minos_demos set_point a    # point_a = pose actuelle (TF map → base_footprint)
ros2 run minos_demos set_point b
```

Les points (`[x, y, yaw]` dans `map`) sont enregistrés dans `~/Minos/src/minos_navigation/maps/aller_retour_points.yaml` et relus au démarrage. Ils dépendent de la carte : utiliser un fichier par carte avec `-p points_file:=...`. On peut aussi les passer directement : `--ros-args -p point_a:='[x, y, yaw]'`.

## Paramètres

| Paramètre | Défaut |
|---|---|
| `points_file` | `~/Minos/src/minos_navigation/maps/aller_retour_points.yaml` |
| `point_a`, `point_b` | Fichier, sinon valeurs codées |
| `programme_drop`, `programme_pick` | `AA_MINOS_DROP.urp`, `AA_MINOS_PICK.urp` |
| `timeout_ur` | 180 s |
| `state_topic` | `/robot_state` |

## Signaux du bras (RTDE)

| Registre | Signification |
|---|---|
| `output_bit_register_64` | Cycle terminé (DONE) |
| `output_bit_register_65` | Échec DROP |
| `output_bit_register_66` | Échec PICK |

Après une erreur (service UR indisponible, point invalide…), la démo se verrouille : la relancer.
