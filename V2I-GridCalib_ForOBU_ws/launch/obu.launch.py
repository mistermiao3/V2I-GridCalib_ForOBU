from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        Node(
            package='v2i_gridcalib_obu',
            executable='obu_node',
            name='v2i_gridcalib_obu_node',
            output='screen',
            emulate_tty=True,
            parameters=[
                {'handshake_mode': 'gnss'}, # or 'vision'
                {'num_particles': 200}
            ]
        )
    ])