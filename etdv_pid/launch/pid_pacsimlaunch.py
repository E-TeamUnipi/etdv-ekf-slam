import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import Command, LaunchConfiguration
from launch.event_handlers import OnProcessExit
from launch.actions import RegisterEventHandler, LogInfo, EmitEvent, DeclareLaunchArgument, OpaqueFunction, TimerAction
from launch.events import Shutdown

def getFullFilePath(name, dir, package='pacsim'):
    ret = os.path.join(
        get_package_share_directory(package),
        dir,
        name
    )
    return ret

def generate_launch_description():
    # PACSim configuration
    # track_name = "FSCZ24.yaml"
    # track_name = "FSE22.yaml"
    # track_name = "FSE23.yaml"
    # track_name = "FSE24.yaml"
    # track_name = "FSG19.yaml"
    # track_name = "FSG21.yaml"
    # track_name = "FSG23.yaml"
    # track_name = "FSG24.yaml"
    # track_name = "FSI24.yaml"
    # track_name = "FSO20.yaml"
    # track_name = "FSS19.yaml"
    # track_name = "FSS22_V1.yaml"
    track_name = "FSS22_V2.yaml"

    track_frame = "map"
    realtime_ratio = 0.5
    discipline = "autocross"
    xacro_file_name = 'separate_model.xacro'
    xacro_path = getFullFilePath(xacro_file_name, "urdf")
    
    # Launch arguments
    log_dir_arg = DeclareLaunchArgument(
        "log_dir",
        #default_value="/tmp/pid_logs",
        default_value="/pacsim_ws/etdv_pid/pid_logs/",
        description="PID logger directory"
    )
    pid_params_arg = DeclareLaunchArgument(
        "pid_params",
        default_value="",
        description="Optional PID params YAML file"
    )

    log_dir = LaunchConfiguration("log_dir")
    pid_params = LaunchConfiguration("pid_params")

    # PACSim Node
    nodePacsim = Node(
        package='pacsim',
        namespace='pacsim',
        executable='pacsim_node',
        name='pacsim_node',
        arguments=['--ros-args', '--log-level', 'WARN'],
        parameters=[
            {'use_sim_time': True}, 
            {"track_name": getFullFilePath(track_name, "tracks")}, 
            {"grip_map_path": getFullFilePath("gripMap.yaml", "tracks")}, 
            {"track_frame": track_frame}, 
            {"realtime_ratio": realtime_ratio}, 
            {"report_file_dir": "/tmp"}, 
            {"main_config_path": getFullFilePath("mainConfig.yaml", dir="config")}, 
            {"perception_config_path": getFullFilePath("perception.yaml", dir="config")}, 
            {"sensors_config_path": getFullFilePath("sensors.yaml", dir="config")}, 
            {"vehicle_model_config_path": getFullFilePath("vehicleModel.yaml", dir="config")}, 
            {"lidar_config_path": getFullFilePath("lidar.yaml", dir="config")}, 
            {"discipline": discipline}
        ],
        output="screen",
        emulate_tty=True
    )
    
    # Shutdown handler for PACSim
    nodePacsimShutdownEventHandler = RegisterEventHandler(
        OnProcessExit(
            target_action=nodePacsim,
            on_exit=[
                LogInfo(msg=('PACSim closed')),
                EmitEvent(event=Shutdown(
                    reason='PACSim closed, shutdown whole launchfile')),
            ]
        )
    )
    
    # Robot State Publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[
            {'use_sim_time': True}, 
            {'publish_frequency': float(1000),
             'robot_description': Command(['xacro', ' ', xacro_path])}
        ],
        arguments=[xacro_path]
    )
    
    ekf_config_path = os.path.join(
        get_package_share_directory('ekf_slam'),
        'config',             # Sostituisci con il nome della cartella se diversa
        'ekf_params.yaml'     # Sostituisci con il nome esatto del tuo file yaml
    )
    
    ekf_node = Node(
        package='ekf_slam',
        executable='ekf_node',
        name='ekf_node',
        output='screen',
        emulate_tty=True,
        parameters=[
            {'use_sim_time': True},
            ekf_config_path
        ]
    )

    # --- NUOVO NODO: TF TO POSE ---
    tf_to_pose_node = Node(
        package='ekf_slam',     # INSERISCI IL NOME DEL PACCHETTO REALE
        executable='tf_to_pose.py',       # INSERISCI IL NOME DELL'ESEGUIBILE
        name='tf_to_pose',
        output='screen',
        parameters=[
            {'use_sim_time': True},
            # Se il nodo richiede parametri specifici per i frame, aggiungili qui.
            # Esempio:
            # {'source_frame': 'map'},
            # {'target_frame': 'ekf_estimate'}
        ]
    )

    def create_pid_node(context, *args, **kwargs):
        pid_params_path = pid_params.perform(context).strip()
        resolved_log_dir = log_dir.perform(context).strip()

        parameters = [{
            'use_sim_time': True,
            'control_rate': 100.0,
            'max_torque_per_wheel': 100.0,
            'outer_steering_ratio': 0.23,
            'max_lateral_error': 3.0,
            'emergency_stop': False,
            'centerline_offset': 0.0,  # Positive = shift right, Negative = shift left
            'log_dir': resolved_log_dir,
            'pid_dt': 0.0,  # 0.0 = use control_rate
            'stop_on_trajectory_complete': False,
            #======lateral deviation pid gains======
            'lat_d_kp': 0.85,
            'lat_d_ki': 0.18,
            'lat_d_kd': 0.6,
            #======theta_e pid gains======
            'lat_theta_kp': 0.89,
            'lat_theta_ki': 0.15,
            'lat_theta_kd': 0.6,
            'lat_k_lat': 0.5,
            'lat_min_actuation': -3.14159 / 6.0,
            'lat_max_actuation': 3.14159 / 6.0,
            #======longitudinal pid gains======
            'lon_kp': 0.7,
            'lon_ki': 0.22,
            'lon_kd': 0.25,
            'lon_min_actuation': -7.0,
            'lon_max_actuation': 1.0,
            #======dynamic setpoint speed params======
            'dyn_speed_tau': 0.5,
            'dyn_speed_mu': 1.2,
            'dyn_speed_safety_factor': 0.8,
            'dyn_speed_max_v': 12.0,    
            'dyn_speed_min_v': 3.5,
            #======filter params======
            'last_throttle_actuation_' : 0.0,
            'last_steering_actuation_' : 0.0
        }]

        if pid_params_path:
            parameters.insert(0, pid_params_path)

        pid_node = Node(
            package='etdv_pid',
            executable='pid_pacsim_node',
            name='pid_controller',
            arguments=['--ros-args', '--log-level', 'WARN'],
            output='log',
            emulate_tty=False,
            parameters=parameters
        )
        return [pid_node]

    # 2. AVVOLGI LA CREAZIONE DEL NODO PID IN UN TimerAction (es. 3.5 secondi):
    delayed_pid_node = TimerAction(
        period=5.0,
        actions=[
            LogInfo(msg="Ambiente ed EKF inizializzati: avvio del controllore PID..."),
            OpaqueFunction(function=create_pid_node)
        ]
    )
    
    return LaunchDescription([
        log_dir_arg,
        pid_params_arg,
        nodePacsim,
        nodePacsimShutdownEventHandler,
        robot_state_publisher,
        ekf_node,
        tf_to_pose_node,
        delayed_pid_node
    ])
