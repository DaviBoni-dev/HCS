import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    # 1. DEFINIR CAMINHOS (Opcional, útil para carregar arquivos YAML ou URDF)
    # pkg_share = get_package_share_directory('vwalker_proxemics')

    # 2. DECLARAR ARGUMENTOS DE LANÇAMENTO (Podem ser alterados via terminal)
    # Ex: ros2 launch meu_pacote meu_launch.py use_sim_time:=true
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation (Gazebo) clock if true'
    )

    # 3. CONFIGURAR OS NÓS
    
    # Exemplo do seu nó de proxêmica
    proxemics_node = Node(
        package='vwalker_proxemics',      # Nome do pacote no package.xml
        executable='proxemics_node',     # Nome do executável no CMakeLists
        name='meu_no_proxemica',         # (Opcional) Sobrescreve o nome do nó
        output='screen',                 # Exibe o log no terminal principal
        parameters=[{
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'A': 1.5,                    # Parâmetros fixos
            'B': 1.0
        }],
        remappings=[                     # (Opcional) Troca nomes de tópicos
            ('/scan', '/scan_filtered')
        ]
    )

    # Exemplo de outro nó (ex: um visualizador ou controlador)
    # outro_node = Node(
    #     package='meu_outro_pacote',
    #     executable='controller_exe',
    #     parameters=['/caminho/para/meu_config.yaml'] # Carregar de arquivo
    # )

    # 4. RETORNAR A DESCRIÇÃO DO LANÇAMENTO
    return LaunchDescription([
        use_sim_time_arg,
        proxemics_node,
        # outro_node
    ])
