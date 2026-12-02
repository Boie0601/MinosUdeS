# Installer les dépendances et compiler Minos

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

## 1. Cloner le workspace

Le dépôt **est** le workspace ROS (il contient `src/`). Le cloner dans `~/Minos` : les launchs enregistrent les cartes dans `~/Minos/src/minos_navigation/maps`.

```bash
git clone https://github.com/Boie0601/MinosUdeS.git "$HOME/Minos"
cd "$HOME/Minos"
test -f src/minos_bringup/package.xml
```

## 2. Installer les dépendances

```bash
sudo apt update
sudo apt install \
  ros-jazzy-ros-gz \
  ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-robot-localization ros-jazzy-rtabmap-ros \
  ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  ros-jazzy-joy ros-jazzy-teleop-twist-joy ros-jazzy-twist-mux \
  ros-jazzy-realsense2-camera ros-jazzy-tf2-tools \
  python3-yaml qtbase5-dev
```

Seulement pour la [démo avec le bras UR](Exploration-et-demo) :

```bash
sudo apt install ros-jazzy-ur-robot-driver ros-jazzy-ur-dashboard-msgs
```

La démo utilise aussi le paquet `ur_rtde_publisher` (dossier `src/RTDE_ROS2_Publisher`). Ce dossier est un sous-module Git sans fichier `.gitmodules` : il est **vide après un clone**. Y cloner manuellement le dépôt `RTDE_ROS2_Publisher` si la démo est nécessaire.

Les pilotes `sllidar_ros2` et `tm_imu` sont fournis en source avec leur SDK.

## 3. Résoudre les manifestes

```bash
cd "$HOME/Minos"
source /opt/ros/jazzy/setup.bash
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
```

Si rosdep bloque sur `ur_rtde_publisher` (sous-module absent) ou `libqt5-widgets`, ajouter `--skip-keys "ur_rtde_publisher libqt5-widgets"` : la clé Qt est déjà couverte par `qtbase5-dev`.

## 4. Compiler

Dans un terminal qui ne charge que Jazzy :

```bash
cd "$HOME/Minos"
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
source install/setup.bash
```

`colcon list` doit afficher 13 packages (14 si `ur_rtde_publisher` est présent). Le package du dossier `src/imu` s'appelle **`tm_imu`**. Sur l'IPC, ajouter `--executor sequential` si la mémoire manque.

## 5. Vérifier l’installation

```bash
ros2 pkg executables minos_hardware
ros2 interface show minos_interfaces/msg/MotorState
ros2 launch minos_bringup sim.launch.py --show-args
```

## 6. Recompiler après une modification

```bash
cd "$HOME/Minos"
colcon build --symlink-install --packages-select minos_navigation
source install/setup.bash
```

Après une modification de `minos_interfaces`, recompiler aussi ses dépendants (`--packages-up-to`). Relancer les nœuds pour qu'ils relisent leurs paramètres.

## Cartes

Aucune base RTAB-Map `.db` n'est fournie. Le dossier `~/Minos/src/minos_navigation/maps` est créé au lancement; la première cartographie crée la base. [SLAM et cartes](SLAM-et-cartes).
