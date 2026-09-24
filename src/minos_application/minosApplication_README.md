# Minos Application

## Launch files
| Nom | Description |
| --- | --- |
| `bringup_minos_SIMUL.launch.py` | Permet de  faire fonctionner le stack ROS avec une simulation Gazebo |
| `bringup_minos.launch` | Permet de faire fonctionner le stack ROS avec le vrai Robot|à


## Noeud
| Nom | Folder | Description |
| --- | --- | --- |
| `plc_com.py` | `minos_application/com_TCP`| Noeud permettant l'envoi et la réception de message avec le PLC. Fait le traitement des données pour bien remplir les messages |
| `motor_to_odom.py` | `minos_application/topics_publisher` | Traite l'info des encodeurs et publie un message de type `sensor_msgs/JointState` (état des roues) et un message de type `nav_msgs/Odometry` correspondant à l'estimation de l'état du robot par l'info des encodeurs |
| `stateMach.py` | `minos_application/stateMach` | Machine à état qui gère l'état d'urgence du robot ainsi que le mode d'utilisation (mode autonome, contrôle manuel, etc.) |
| `key_controller.py` | `minos_application/controller` | Permet de controller le robot avec un clavier d'ordinateur (contrôle avec 'wasd') |

## Message custom
| Nom | Description | 
| --- | --- |
| `MotorState.msg` |  Message contenant l'info en provenance du PLC de l'état d'un moteur |

## Config files
| Nom | Emplacement | Description | 
| --- | --- | --- |
| `ekf.yaml` | `config` | Paramètre que l'EKF du package `robot_localization` utilise|
| `constant.py` | `minos_application/config` | Paramètres décrivant le robot tel que la distance entre les roues, le rayon des roues, etc. |

## World files
| Nom | Description |
| --- | --- |
| `box_large.sdf` | Enclos de 20 m x 20 m sans obstacle |
| `box_large.sdf` | Enclos de 20 m x 20 m sans obstacle |
| `my_world.sdf` |  |
| `office.sdf` | Environnement de Clearpath Robotics. Environnement avec plusieurs obstacles et une géométrie complexe |
| `world.sdf` |  |

## Topic 
| Nom | Type | Description |
| --- | ---- | --- |
| `accel/filtered` | `geometry_msgs/AccelWithCovarianceStamped` | Données d'accélération estimées par l'EKF |
| `/block_autonome` | `std_msgs/Bool` | ### TODO ### |
| `/cluster` | `visualization_msgs/MarkerArray` | ### TODO ### |
| `/cluster_walls` | `visualization_msgs/MarkerArray` | ### TODO ### |
| `/cmd_vel` | `geometry_msgs/Twist` | Commande de vitesse du robot |
| `/cmd_vel_state_mach` | `geometry_msgs/Twist` | Commande de vitesse envoyée au PLC |
| `/emergency_stop` | `std_msgs/Bool` | ### TODO ### |
| `/imu_data` | `sensor_msgs/Imu` | Données du Imu |
| `/imu_data_rpy` | `sensor_msgs/MagneticField` | ### TODO ### |
| `/imu_data_mag` | `sensor_msgs/MagneticField` | ### TODO ### |
| `/joint_states` | `sensor_msgs/JointState` | ### TODO ### |
| `/key_state` | `std_msgs/String` | ### TODO ### |
| `/manuel_active` | `std_msgs/Bool` | Notifie la state machine |
| `/motor_right_state` | `minos_integaces/MotorStateMsg` | ### TODO ### |
| `/motor_left_state` | `minos_interfaces/MotorStateMsg` | ### TODO ### |
| `/odom` | `nav_msgs/Odometry` | Estimation de l'odometrie du robot par l'info des encodeurs |
| `odometry/filtered` | `nav_msgs/odometry` | Odometrie du robot filtrée par l'EKF |
| `/robot_command` | `std_msgs/String` | ### TODO ### |
| `/robot_state` | `std_msgs/String` | ### TODO ### |
| `/scan` | `sensor_msgs/LaserScan` | Scan du lidar | 
| `/wall_lines` | `visualization_msgs/MarkerArray` | ### TODO ### |
| topic output Rtab-map | `` | ### TODO ### |
| topic output Nav2 | | ### TODO ### |