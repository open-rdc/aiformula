import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _launch_nodes(context):
    real = LaunchConfiguration('real').perform(context).lower() == 'true'
    topomap = LaunchConfiguration('topomap').perform(context).lower() == 'true'
    model_dir = os.path.expanduser(LaunchConfiguration('model_dir').perform(context))

    train_args = ['--model-dir', model_dir,
                  '--episode-sec', LaunchConfiguration('episode_sec').perform(context)]
    if real:
        train_args.append('--real')
    if topomap:
        train_args.append('--topomap')
    save_name = LaunchConfiguration('save_name').perform(context)
    if save_name:
        train_args += ['--save-name', save_name]
    train_args += ['--save-every', LaunchConfiguration('save_every').perform(context),
                   '--max-episodes', LaunchConfiguration('max_episodes').perform(context)]
    resume = LaunchConfiguration('resume').perform(context)
    if resume:
        train_args += ['--resume', os.path.expanduser(resume)]
    if LaunchConfiguration('resume_buffer').perform(context).lower() == 'true':
        train_args.append('--resume-buffer')
    if LaunchConfiguration('auto_reset').perform(context).lower() == 'true':
        train_args.append('--auto-reset')

    lane_observation = Node(
        package='rl',
        executable='lane_observation',
        output='screen',
        parameters=[{'use_sim_time': not real}],
    )
    train = Node(
        package='rl',
        executable='train',
        output='screen',
        emulate_tty=True,
        arguments=train_args,
        parameters=[{'use_sim_time': not real}],
    )
    nodes = [lane_observation, train]
    if topomap:
        # トポロジカルマップを RViz に出す
        nodes.append(Node(
            package='rl',
            executable='topomap_publisher',
            output='screen',
            parameters=[{'use_sim_time': not real, 'gnss_topic': '/vectornav/gnss' if real else '/navsat'}],
        ))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('real', default_value='false', description='実機で学習する'),
        DeclareLaunchArgument('topomap', default_value='false', description='報酬にトポロジカルマップを使う'),
        DeclareLaunchArgument('auto_reset', default_value='false',
                              description='シムで車を自動で初期位置に戻す（false: Share で手動にして人が戻し、Share で自動に戻したら再開）'),
        DeclareLaunchArgument('episode_sec', default_value='300.0',
                              description='エピソードの制限時間 [s]（自動モードで走り始めてから）'),
        DeclareLaunchArgument('save_name', default_value='',
                              description='Ctrl-C で保存するファイル名（sac_actor_<名前>.pth / sac_ckpt_<名前>.pth）。空なら日時_ep番号'),
        DeclareLaunchArgument('max_episodes', default_value='500',
                              description='このエピソード数だけ走ったら保存して終了する（再開したときは再開した位置から数える）'),
        DeclareLaunchArgument('save_every', default_value='150',
                              description='このエピソード数ごとに自動で保存する（0 で自動保存しない）'),
        DeclareLaunchArgument('resume', default_value='',
                              description='再開するモデル（sac_ckpt_*.pth か sac_actor_*.pth）。空なら最初から'),
        DeclareLaunchArgument('resume_buffer', default_value='false',
                              description='resume のチェックポイントと一緒に保存したリプレイバッファも読み込む（報酬を変えたときは false）'),
        DeclareLaunchArgument('model_dir', default_value='~/formula_ws/src/rl/rl/train/models',
                              description='モデルの保存先'),
        OpaqueFunction(function=_launch_nodes),
    ])
