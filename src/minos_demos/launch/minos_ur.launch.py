from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import (
    AnyLaunchDescriptionSource,
    PythonLaunchDescriptionSource,
)
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


# Configure les communications avec le bras UR. Le nœud aller_retour et Nav2
# doivent être lancés séparément pour exécuter la démonstration complète.
def generate_launch_description():
    # L’adresse est résolue au lancement ; elle peut être remplacée avec robot_ip:=...
    robot_ip = LaunchConfiguration('robot_ip')

    # Le Dashboard expose les services ROS de commande des programmes UR :
    # arrêt, chargement, démarrage et lecture de l’état d’exécution.
    dashboard = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('ur_robot_driver'),
                'launch',
                'ur_dashboard_client.launch.py',
            ])
        ),
        launch_arguments={'robot_ip': robot_ip}.items(),
    )

    # RTDE lit les registres du contrôleur et les publie sur des topics ROS.
    # La recette sélectionne les données reçues ; la fréquence demandée est 50 Hz.
    rtde = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            PathJoinSubstitution([
                FindPackageShare('ur_rtde_publisher'),
                'launch',
                'rtde_publisher.launch.xml',
            ])
        ),
        launch_arguments={
            'robot_ip': robot_ip,
            # 64 = DONE, 65 = échec DROP, 66 = échec PICK.
            'output_recipe': (
                '["output_bit_register_64", '
                '"output_bit_register_65", '
                '"output_bit_register_66", '
                '"timestamp"]'
            ),
            'rtde_frequency': '50',
        }.items(),
    )

    # Convertit le bit DONE reçu par RTDE en signal /minos/bras_ur_done
    # pour les autres nœuds MINOS, en filtrant les valeurs répétées.
    done_publisher = Node(
        package='minos_demos',
        executable='ur_publisher',
        output='screen',
    )

    # Déclare l’argument et lance les trois composants. Leur disponibilité
    # effective reste asynchrone : cet ordre n’attend pas leur connexion au bras.
    return LaunchDescription([
        DeclareLaunchArgument('robot_ip', default_value='10.71.30.63'),
        dashboard,
        rtde,
        done_publisher,
    ])