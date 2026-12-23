import argparse
import os
import sys
import time
import torch
import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory

from rl.envs.aiformula_env import AiformulaEnv, EnvConfig
from rl.agents.sac import SACAgent
from rl.utitites.repley_buffer import ReplayBuffer

def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--real", action="store_true", help="実機で学習する（省略時はシム）")
    parser.add_argument("--topomap", action="store_true", help="報酬にトポロジカルマップのノード到達を使う（省略時は物体検出）")
    parser.add_argument("--model-dir", default="models", help="モデルの保存先（launch からは絶対パスを渡す）")
    parser.add_argument("--auto-reset", action="store_true", help="シムで車を自動で初期位置に戻す（省略時は Share で手動にして人が戻し、Share で自動に戻したら再開）")
    parser.add_argument("--episode-sec", type=float, default=300.0, help="エピソードの制限時間 [s]（既定 5 分）")
    parser.add_argument("--resume", default=None,
                        help="再開するモデル。sac_ckpt_*.pth（Ctrl-C で保存した全部入り）か sac_actor_*.pth（重みだけ）")
    parser.add_argument("--save-name", default="", help="保存ファイル名。同じ名前のファイルがあれば上書きする")
    parser.add_argument("--resume-buffer", action="store_true",
                        help="--resume のチェックポイントと一緒に保存したリプレイバッファも読み込む（報酬を変えたときは付けない）")
    parser.add_argument("--max-episodes", type=int, default=500,
                        help="このエピソード数だけ走ったら保存して終了する（再開したときは再開した位置から数える）")
    parser.add_argument("--save-every", type=int, default=150,
                        help="このエピソード数ごとに自動で保存する（sac_*_<名前>_ep<番号>.pth）。0 で自動保存しない")
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])

    rclpy.init(args=sys.argv, signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)

    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    print(f"Using device: {device}")

    topomap_path = os.path.join(get_package_share_directory("rl"), "config", "aiformula_topomap.osm") if args.topomap else None
    env = AiformulaEnv(EnvConfig(sim=not args.real, topomap_path=topomap_path, auto_reset=args.auto_reset,
                                max_episode_sec=args.episode_sec))
    
    state_shape = env.observation_space.shape
    in_channels = state_shape[0]
    action_dim = env.action_space.shape[0]

    print(f"Observation Shape: {state_shape} | Action Dim: {action_dim}")

    agent = SACAgent(
        in_channels=in_channels,
        action_dim=action_dim,
        vec_dim=env.VEC_DIM,
        device=device,
        lr=3e-4,
        gamma=0.99,
        tau=0.005
    )
    
    buffer_capacity = 100_000
    memory = ReplayBuffer(
        capacity=buffer_capacity,
        img_shape=state_shape,
        action_dim=action_dim,
        vec_dim=env.VEC_DIM
    )

    max_episodes = args.max_episodes
    batch_size = 256
    start_steps = 5000
    update_after = 5000
    updates_per_step = 1

    total_steps = 0

    # リプレイバッファの保存先（最新 1 つを上書き）
    replay_path = os.path.join(args.model_dir, "replay_buffer_latest.npz")

    def load_buffer(path, ckpt_steps):
        nonlocal update_after
        if not path or not os.path.exists(path):
            print(f"--> リプレイバッファ {path} がないので空から始めます")
            return
        try:
            t = time.time()
            meta = memory.load(path)
        except Exception as e:  # 形が違う・壊れている
            print(f"--> リプレイバッファ {path} を読み込めないので空から始めます: {e}")
            return
        print(f"--> リプレイバッファ {path} を読み込みました（{memory.size} 件, {time.time() - t:.1f}s）")
        if meta.get('total_steps') != ckpt_steps:
            print(f"    注意: バッファは total steps {meta.get('total_steps')} のとき、チェックポイントは {ckpt_steps} のときに保存したもの"
                  "（あとから別の学習で上書きされた可能性があります）")
        if memory.size >= batch_size:
            update_after = 0  # すぐ更新を始める

    start_episode = 1
    if args.resume:
        path = os.path.expanduser(args.resume)
        data = torch.load(path, map_location=device)
        if 'actor' in data:
            agent.load_checkpoint(data)
            start_episode = data.get('episode', 0) + 1
            total_steps = data.get('total_steps', 0)
            print(f"Resumed from checkpoint {path} (episode {start_episode - 1}, total steps {total_steps})")
            if args.resume_buffer:
                load_buffer(data.get('replay_path'), total_steps)
        else:
            critic_path = os.path.join(os.path.dirname(path), os.path.basename(path).replace('sac_actor_', 'sac_critic_', 1))
            critic = torch.load(critic_path, map_location=device) if critic_path != path and os.path.exists(critic_path) else None
            agent.load_networks(data, critic)
            print(f"Resumed weights from {path}" + (f" + {critic_path}" if critic is not None else " (critic は初期値から)"))
            if args.resume_buffer:
                print("--> リプレイバッファは sac_ckpt_*.pth から再開したときだけ読み込めます（空から始めます）")
        start_steps = 0
    run_steps = 0

    # 自動保存のファイル名の頭（--save-name か開始日時）
    autosave_prefix = args.save_name or time.strftime('%Y%m%d_%H%M%S')

    def save(name: str, label: str):
        os.makedirs(args.model_dir, exist_ok=True)
        actor_path = os.path.join(args.model_dir, f"sac_actor_{name}.pth")
        ckpt_path = os.path.join(args.model_dir, f"sac_ckpt_{name}.pth")
        if os.path.exists(ckpt_path):
            print(f"\n--> {name} は既にあるので上書きします")
        torch.save(agent.actor.state_dict(), actor_path)
        torch.save({**agent.checkpoint(), 'episode': episode, 'total_steps': total_steps,
                    'replay_path': replay_path}, ckpt_path)
        print(f"\n--> {label}: saved {actor_path}")
        print(f"--> {label}: saved {ckpt_path} (episode {episode}, total steps {total_steps})")
        t = time.time()
        memory.save(replay_path, {'total_steps': total_steps, 'episode': episode})
        print(f"--> {label}: saved {replay_path} ({memory.size} 件, {time.time() - t:.1f}s)")
        print(f"    再開: ros2 launch rl train.launch.py resume:={ckpt_path} [resume_buffer:=true]")

    print("=== Training Start ===")

    episode = start_episode - 1
    try:
        for episode in range(start_episode, start_episode + max_episodes):
            state, info = env.reset()
            episode_reward = 0.0
            episode_steps = 0
            done = False

            while not done:
                if run_steps < start_steps:
                    action = env.action_space.sample()
                else:
                    action = agent.select_action(state, evaluate=False)

                next_state, reward, terminated, truncated, info = env.step(action)
                done = terminated or truncated

                memory.add(state, action, next_state, reward, terminated)

                state = next_state
                episode_reward += reward
                episode_steps += 1
                total_steps += 1
                run_steps += 1

                if run_steps >= update_after:
                    for _ in range(updates_per_step):
                        critic_loss, actor_loss, alpha_loss = agent.update_parameters(memory, batch_size)


            print(f"Episode: {episode:3d} | Steps: {episode_steps:4d} | Total Steps: {total_steps:6d} | Reward: {episode_reward:8.2f}")

            # save_every エピソードごとに保存（リプレイバッファも）
            if args.save_every > 0 and episode % args.save_every == 0:
                save(f"{autosave_prefix}_ep{episode}", "auto save")

        # 終了時も保存（直前に自動保存していれば同じ名前）
        if args.save_every > 0 and episode % args.save_every == 0:
            print(f"\n--> 最後のエピソード {episode} は自動保存済み")
        else:
            save(args.save_name or f"{autosave_prefix}_ep{episode}", "finished")
    except KeyboardInterrupt:
        save(args.save_name or f"{time.strftime('%Y%m%d_%H%M%S')}_ep{episode}", "Ctrl-C")

    env.close()
    print("=== Training Finished ===")

if __name__ == "__main__":
    main()