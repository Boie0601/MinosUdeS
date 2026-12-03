# Référence des topics, services et actions

[Projet](Home) · [Mécanique](Mecanique) · [Électrique](Electrique) · [Logiciel](Logiciel)

[Accueil Logiciel](Logiciel) · [Packages](Packages) · [Dépannage](Depannage) · [Index logiciel](Index)

Tous les noms sont dans le namespace racine. Vérifier sur le système lancé avec `ros2 topic info NOM --verbose`.

## Capteurs et estimation

| Topic | Type | Producteur | Consommateur / rôle |
|---|---|---|---|
| `/clock` | rosgraph_msgs/Clock | Pont Gazebo | Temps de simulation |
| `/robot_description` | std_msgs/String | robot_state_publisher | Spawn Gazebo, RViz |
| `/joint_states` | sensor_msgs/JointState | Gazebo ou `motor_to_odom` | TF des roues |
| `/motor_left_state`, `/motor_right_state` | minos_interfaces/MotorState | `plc_com` | `motor_to_odom`, machine d’états |
| `/odom` | nav_msgs/Odometry | Gazebo ou `motor_to_odom` | EKF (vx, vy) |
| `/imu/data` | sensor_msgs/Imu | Pilote TM151 ou Gazebo | EKF, RTAB-Map |
| `/imu_data_mag`, `/imu_data_rpy` | sensor_msgs/MagneticField | `tm_imu` | Diagnostic |
| `/odometry/filtered` | nav_msgs/Odometry | EKF | RTAB-Map, Nav2 |
| `/accel/filtered` | geometry_msgs/AccelWithCovarianceStamped | EKF | Analyse |
| `/scan` | sensor_msgs/LaserScan | `sllidar_node` ou Gazebo | RTAB-Map, Nav2, machine d’états |
| `/camera/camera/color/image_raw` | sensor_msgs/Image | RealSense | RTAB-Map, machine d’états |
| `/camera/camera/aligned_depth_to_color/image_raw` | sensor_msgs/Image | RealSense | RTAB-Map |
| `/camera/camera/color/camera_info` | sensor_msgs/CameraInfo | RealSense | RTAB-Map |
| `/depth_camera/image_raw`, `/depth_camera/depth_image`, `/depth_camera/camera_info` | Image / CameraInfo | Pont Gazebo | RTAB-Map en simulation |
| `/voxel_cloud` | sensor_msgs/PointCloud2 | `voxel_cloud` (launch RViz) | Affichage RViz |
| `/camera/obstacle_cloud` | sensor_msgs/PointCloud2 | `camera_obstacle_cloud` (launch Nav2) | Non utilisé par les costmaps actuelles |
| `/map` | nav_msgs/OccupancyGrid | RTAB-Map | Nav2, RViz |
| `/tf`, `/tf_static` | tf2_msgs/TFMessage | Voir [TF](TF-et-odometrie) | Transformations |

## Commandes et états

| Topic | Type | Rôle |
|---|---|---|
| `/joy` | sensor_msgs/Joy | Manette → teleop_twist_joy et machine d’états |
| `/cmd_vel_joy` | geometry_msgs/Twist | Manette → mux (priorité 100) |
| `/cmd_vel_teleop` | geometry_msgs/Twist | Clavier → mux (priorité 90) |
| `/cmd_vel_student` | geometry_msgs/Twist | Code étudiant → mux (priorité 20) |
| `/cmd_vel_nav` | geometry_msgs/Twist | Contrôleur/comportements Nav2 → velocity_smoother |
| `/cmd_vel_smoothed` | geometry_msgs/Twist | velocity_smoother → collision_monitor |
| `/cmd_vel_nav_safe` | geometry_msgs/Twist | collision_monitor → mux (priorité 10) |
| `/cmd_vel` | geometry_msgs/Twist | Mux → machine d’états (réel) ou Gazebo (simulation) |
| `/cmd_vel_state_mach` | geometry_msgs/Twist | Machine d’états → `plc_com` |
| `/emergency_stop_lock` | std_msgs/Bool | Verrou d’urgence du mux (machine d’états) |
| `/block_stop` | std_msgs/Bool | Verrou Start/Stop du mux, republié à 1 Hz |
| `/block_autonome` | std_msgs/Bool | Verrou des sources autonomes en Manuel |
| `/robot_state` | std_msgs/String | État de la machine (1 Hz et à chaque transition) |
| `/plc_state` | std_msgs/String | État du PLC, publié aux changements (transient local) |
| `/key_state` | std_msgs/String | Demandes d’état du clavier |
| `/manuel_active` | std_msgs/Bool | Contrôle manuel démarré (transient local) |
| `/minos/state_request` | std_msgs/String | Demandes du panneau RViz |
| `/minos/state_info` | minos_interfaces/StateInfo | Urgences, refus, demandes en attente (transient local) |
| `/minos/linear_speed_limit/request` | std_msgs/Float64 | Demande de limite (clavier, panneau) |
| `/minos/linear_speed_limit/approved` | std_msgs/Float64 | Limite approuvée → `plc_com` |
| `/minos/linear_speed_limit` | std_msgs/Float64 | Limite appliquée (confirmation, 1 Hz) |
| `/minos/linear_speed_limit/info` | minos_interfaces/StateInfo | Refus d’une limite |
| `/speed_limit` | nav2_msgs/SpeedLimit | Limite absolue envoyée au contrôleur Nav2 |

## Démo UR

| Topic | Type | Rôle |
|---|---|---|
| `/rtde/output_bit_register_64` | example_interfaces/Bool | Fin de cycle du bras (DONE) |
| `/rtde/output_bit_register_65`, `_66` | example_interfaces/Bool | Échec DROP / PICK |
| `/minos/bras_ur_done` | std_msgs/Bool | Front de DONE (`ur_publisher`) |

## Actions et services

| Interface | Type | Usage |
|---|---|---|
| `/navigate_to_pose` | nav2_msgs/action/NavigateToPose | Objectif de pose (RViz, démo) |
| `/navigate_through_poses` | nav2_msgs/action/NavigateThroughPoses | Parcours de poses |
| `/start_motor`, `/stop_motor` | std_srvs/srv/Empty | Moteur du lidar |
| `/dashboard_client/load_program`, `/play`, `/stop`, `/program_state` | ur_dashboard_msgs | Commande du bras UR (démo) |
| Services RTAB-Map (`/rtabmap/...`) | std_srvs/srv/Empty, etc. | Lister avec `ros2 service list -t` |
