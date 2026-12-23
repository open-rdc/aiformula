import argparse
import math
import os
import sys

import rclpy
import torch

from rl.envs.aiformula_env import AiformulaEnv, EnvConfig
from rl.net.network import Actor


def load_actor_state(path: str, device: torch.device) -> dict:
    data = torch.load(os.path.expanduser(path), map_location=device)
    return data['actor'] if 'actor' in data else data


# モデルの入力画像のチャンネル数（最初の畳み込みの重みから読む）
def image_channels(state: dict) -> int:
    return next(w.shape[1] for k, w in state.items() if k.endswith('conv1.weight'))


def load_actor(data: dict, in_channels: int, action_dim: int, vec_dim: int, device: torch.device) -> Actor:
    actor = Actor(in_channels, action_dim, vec_dim).to(device)
    actor.load_state_dict(data)
    actor.eval()
    return actor


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--model", required=True, help="sac_actor_*.pth か sac_ckpt_*.pth")
    parser.add_argument("--real", action="store_true", help="実機で走らせる（省略時はシム）")
    parser.add_argument("--no-stop-on-departure", action="store_true",
                        help="脱線を検出しても止まらずに走り続ける（省略時は止まって Share を待つ）")
    args = parser.parse_args(rclpy.utilities.remove_ros_args()[1:])
    rclpy.init(args=sys.argv, signal_handler_options=rclpy.signals.SignalHandlerOptions.NO)

    device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
    state_dict = load_actor_state(args.model, device)
    # 6 チャンネルのモデルなら debug 画像を観測に入れる
    channels = image_channels(state_dict)
    env = AiformulaEnv(EnvConfig(sim=not args.real, max_episode_sec=math.inf, obs_debug_image=(channels == 6)))
    actor = load_actor(state_dict, env.observation_space.shape[0], env.action_space.shape[0], env.VEC_DIM, device)
    print(f"Loaded {args.model} on {device}（画像 {channels} チャンネル"
          + (": カメラ + /lane_observation/debug）" if channels == 6 else ": カメラだけ）"))

    try:
        state, _ = env.reset()
        while True:
            with torch.no_grad():
                img, vec = state
                x = (torch.as_tensor(img, dtype=torch.float32, device=device).unsqueeze(0) / 255.0,
                     torch.as_tensor(vec, dtype=torch.float32, device=device).unsqueeze(0))
                _, _, action = actor.sample(x)
            state, _, terminated, truncated, info = env.step(action.cpu().numpy()[0])

            if info["intervened"]:
                print("Share で手動に切り替わりました。Share で自動にすると再開します")
                state, _ = env.reset()
            elif terminated:
                if args.no_stop_on_departure:
                    env.departure = 0
                    print(f"脱線を検出しました（{info['departure']:+d}）。走行を続けます")
                else:
                    print(f"脱線を検出したので止まりました（{info['departure']:+d}）")
                    state, _ = env.reset()
    except KeyboardInterrupt:
        print("\nCtrl-C: 停止します")
    finally:
        env.close()


if __name__ == "__main__":
    main()
