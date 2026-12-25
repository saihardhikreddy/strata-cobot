'''
Strata Cobot - robotics course project, Amrita Vishwa Vidyapeetham.

The full mission from one terminal, without the dashboard: the eBot hauls the ore package to
the arm, the arm places it on the conveyor intake, the eBot drives home.

    ros2 launch strata_cobot full_mission.launch.py             # headless
    ros2 launch strata_cobot full_mission.launch.py gui:=true   # with the Gazebo window

It follows the dashboard's sequence (MISSIONS['mission'] in dashboard/app.py): launch the
eBot's world, wait until it reports it is ready, spawn the arm into it, wait until the arm is
verified, then start the three nodes. tests/test_full_mission_launch.py keeps the two in step.
'''
import codecs
import subprocess

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, LogInfo, OpaqueFunction, RegisterEventHandler, Shutdown
from launch.event_handlers import OnProcessExit, OnProcessIO
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

# The lines the simulation prints when each stage is up, and the planner's when it is over.
WORLD_READY = 'world ready'
ARM_READY = 'ready: arm verified'
MISSION_DONE = 'Lap complete'

# Without this, a Python process holds back its output when it is not writing to a terminal,
# and the readiness lines would arrive late.
UNBUFFERED = {'PYTHONUNBUFFERED': '1'}


def simulation_launch(name, *args):
    '''
    Run one of the simulation's launch files as its own `ros2 launch`, as the dashboard does.
    Including it instead would lose readiness lines that it logs itself ([launch.user]):
    those are not the output of any process, so OnProcessIO would never see them.
    '''
    # On Ctrl+C the inner launch takes up to 10 s to end its own processes. Give it that long
    # before escalating, or it could be killed first and leave Gazebo running.
    return ExecuteProcess(cmd=['ros2', 'launch', *args], name=name, output='screen',
                          additional_env=UNBUFFERED, sigterm_timeout='15', sigkill_timeout='5')


def when_printed(process, text, actions):
    '''Run the actions once, the first time the process prints a line containing text.'''
    # Output arrives in chunks that can end mid-line (or mid-character), so join them up.
    streams = {}
    fired = False

    def on_output(event):
        nonlocal fired
        if fired:
            return None
        decoder, tail = streams.get(event.from_stderr) or (codecs.getincrementaldecoder('utf-8')('replace'), '')
        lines = (tail + decoder.decode(event.text)).split('\n')
        streams[event.from_stderr] = (decoder, lines[-1])
        if not any(text in line for line in lines):
            return None
        fired = True
        return actions

    return RegisterEventHandler(OnProcessIO(target_action=process, on_stdout=on_output, on_stderr=on_output))


def refuse_second_simulation(context):
    '''Two simulations on one computer would answer on the same topics.'''
    if subprocess.run(['pgrep', '-f', 'gz sim'], capture_output=True).returncode == 0:
        raise RuntimeError('Another simulation is already running on this computer. Close it first.')


def generate_launch_description():
    world = simulation_launch('world', 'eyantra_kepler_colony', 'task2b.launch.py',
                              ['gui:=', LaunchConfiguration('gui')], 'rviz:=false')
    arm = simulation_launch('arm', 'ur_description', 'spawn_ur7e.launch.py')

    # With handoff on, the planner makes the eBot wait at the arm until the package is off it.
    planner = Node(package='strata_cobot', executable='path_planning.py', output='screen',
                   parameters=[{'handoff': True}], additional_env=UNBUFFERED)
    follower = Node(package='strata_cobot', executable='path_following.py', output='screen',
                    additional_env=UNBUFFERED)
    handoff = Node(package='strata_cobot', executable='package_handoff.py', output='screen',
                   additional_env=UNBUFFERED)

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='false', choices=['true', 'false'],
                              description='Also open the Gazebo 3D window'),
        OpaqueFunction(function=refuse_second_simulation),

        # Registered before the processes start, so that no output is missed.
        when_printed(world, WORLD_READY, [LogInfo(msg='World ready. Adding the arm to it...'), arm]),
        when_printed(arm, ARM_READY, [LogInfo(msg='Arm ready. Starting the robot nodes.'),
                                      planner, follower, handoff]),
        when_printed(planner, MISSION_DONE, [LogInfo(msg='Mission complete. Press Ctrl+C to close the simulation.')]),
        RegisterEventHandler(OnProcessExit(target_action=world, on_exit=[
            Shutdown(reason='the simulated world stopped')])),
        RegisterEventHandler(OnProcessExit(target_action=arm, on_exit=[
            Shutdown(reason='the arm\'s launch stopped')])),

        LogInfo(msg='Launching the simulated world (about a minute)...'),
        world,
    ])
