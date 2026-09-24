# Teleop Package
Ce package permet de lancer les noeuds nécessaires pour utiliser une manette de jeu pour contrôller le robot et les noeuds du multiplexeur pour choisir automatiquement la source de commande de vitesse que le véhicule utilise.

## Launch files
| Nom | Description |
| --- | --- |
| `joystick.launch.py` | Permet de lancer le noeud `joy_node` du package `joy` et le moeud `teleop_node` de `teleop_twist_joy` |
| `teleop.launch.py` | Permet de lancer `joystick.launch.py` ainsi que le `twist_mux`|


## Config files
| Nom | Description |
|---|---|
| `joystick.yaml` | Fichier de config pour les packages `joy` et `teleop_twist_joy`|
|`twist_mux.yaml`| Fichier de config pour définir les sources de commandes moteurs et les priorités pour le package `twist_mux`|



