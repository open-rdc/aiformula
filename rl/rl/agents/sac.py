import torch
import torch.nn as nn
import torch.optim as optim
import torch.nn.functional as F
import numpy as np
from typing import Optional
from rl.net.network import Actor, Critic

class SACAgent:
    def __init__(
        self,
        in_channels: int,
        action_dim: int,
        vec_dim: int,
        device: torch.device,
        lr: float = 3e-4,
        gamma: float = 0.99,
        tau: float = 0.005,
        alpha: float = 0.2,
        automatic_entropy_tuning: bool = True
    ):
        self.device = device
        self.gamma = gamma
        self.tau = tau

        self.actor = Actor(in_channels, action_dim, vec_dim).to(device)
        self.critic = Critic(in_channels, action_dim, vec_dim).to(device)
        self.critic_target = Critic(in_channels, action_dim, vec_dim).to(device)
        self.critic_target.load_state_dict(self.critic.state_dict())

        self.actor_optimizer = optim.Adam(self.actor.parameters(), lr=lr)
        self.critic_optimizer = optim.Adam(self.critic.parameters(), lr=lr)

        self.automatic_entropy_tuning = automatic_entropy_tuning
        if self.automatic_entropy_tuning:
            self.target_entropy = -1.0  # 探索を増やすため -action_dim (-2) から上げた
            self.log_alpha = torch.zeros(1, requires_grad=True, device=device)
            self.alpha_optimizer = optim.Adam([self.log_alpha], lr=lr)
            self.alpha = self.log_alpha.exp()
        else:
            self.alpha = alpha

    def checkpoint(self) -> dict:
        ckpt = {
            'actor': self.actor.state_dict(),
            'critic': self.critic.state_dict(),
            'critic_target': self.critic_target.state_dict(),
            'actor_optimizer': self.actor_optimizer.state_dict(),
            'critic_optimizer': self.critic_optimizer.state_dict(),
        }
        if self.automatic_entropy_tuning:
            ckpt['log_alpha'] = self.log_alpha.detach().cpu()
            ckpt['alpha_optimizer'] = self.alpha_optimizer.state_dict()
        return ckpt

    # 少ないチャンネルで学習した重みの最初の畳み込みを 0 埋めで広げる（広げたら True）
    @staticmethod
    def _widen_in_channels(state: dict, model: nn.Module) -> bool:
        widened = False
        own = model.state_dict()
        for k, w in list(state.items()):
            if k in own and w.dim() == 4 and own[k].dim() == 4 and w.shape != own[k].shape \
                    and w.shape[0] == own[k].shape[0] and w.shape[2:] == own[k].shape[2:] and w.shape[1] < own[k].shape[1]:
                pad = torch.zeros(w.shape[0], own[k].shape[1] - w.shape[1], *w.shape[2:], dtype=w.dtype, device=w.device)
                state[k] = torch.cat([w, pad], dim=1)
                widened = True
        return widened

    def load_checkpoint(self, ckpt: dict):
        widened = False
        for name, model in (('actor', self.actor), ('critic', self.critic), ('critic_target', self.critic_target)):
            state = dict(ckpt[name])
            widened |= self._widen_in_channels(state, model)
            model.load_state_dict(state)
        if widened:
            # 広げたときは optimizer を読み込まない（形が違う）
            print("画像のチャンネル数が増えたので、最初の畳み込みの重みの増えた分を 0 で埋めました（optimizer は初期値から）")
        else:
            self.actor_optimizer.load_state_dict(ckpt['actor_optimizer'])
            self.critic_optimizer.load_state_dict(ckpt['critic_optimizer'])
        if self.automatic_entropy_tuning and 'log_alpha' in ckpt:
            with torch.no_grad():
                self.log_alpha.copy_(ckpt['log_alpha'].to(self.device))
            self.alpha_optimizer.load_state_dict(ckpt['alpha_optimizer'])
            self.alpha = self.log_alpha.exp()

    def load_networks(self, actor_state: dict, critic_state: Optional[dict] = None):
        actor_state = dict(actor_state)
        self._widen_in_channels(actor_state, self.actor)
        self.actor.load_state_dict(actor_state)
        if critic_state is not None:
            critic_state = dict(critic_state)
            self._widen_in_channels(critic_state, self.critic)
            self.critic.load_state_dict(critic_state)
            self.critic_target.load_state_dict(critic_state)

    def select_action(self, state, evaluate: bool = False) -> np.ndarray:
        # state = (画像 (C, 84, 84) 0〜255, 数値 (vec_dim,))
        img, vec = state
        img = torch.FloatTensor(img).unsqueeze(0).to(self.device) / 255.0
        vec = torch.FloatTensor(vec).unsqueeze(0).to(self.device)
        state = (img, vec)
        
        with torch.no_grad():
            if evaluate:
                _, _, action = self.actor.sample(state)
            else:
                action, _, _ = self.actor.sample(state)
        
        return action.cpu().numpy()[0]

    def update_parameters(self, memory, batch_size: int):
        state, action, next_state, reward, not_done = memory.sample(batch_size, self.device)

        with torch.no_grad():
            next_state_action, next_state_log_pi, _ = self.actor.sample(next_state)
            
            target_q1, target_q2 = self.critic_target(next_state, next_state_action)
            target_q = torch.min(target_q1, target_q2) - self.alpha * next_state_log_pi
            
            target_q = reward + not_done * self.gamma * target_q

        current_q1, current_q2 = self.critic(state, action)
        
        critic_loss = F.mse_loss(current_q1, target_q) + F.mse_loss(current_q2, target_q)

        self.critic_optimizer.zero_grad()
        critic_loss.backward()
        self.critic_optimizer.step()

        pi, log_pi, _ = self.actor.sample(state)
        actor_q1, actor_q2 = self.critic(state, pi)
        actor_q = torch.min(actor_q1, actor_q2)
        
        actor_loss = (self.alpha * log_pi - actor_q).mean()

        self.actor_optimizer.zero_grad()
        actor_loss.backward()
        self.actor_optimizer.step()

        if self.automatic_entropy_tuning:
            alpha_loss = -(self.log_alpha.exp() * (log_pi + self.target_entropy).detach()).mean()

            self.alpha_optimizer.zero_grad()
            alpha_loss.backward()
            self.alpha_optimizer.step()

            self.alpha = self.log_alpha.exp()
            alpha_loss_val = alpha_loss.item()
        else:
            alpha_loss_val = 0.0

        for param, target_param in zip(self.critic.parameters(), self.critic_target.parameters()):
            target_param.data.copy_(self.tau * param.data + (1.0 - self.tau) * target_param.data)

        return critic_loss.item(), actor_loss.item(), alpha_loss_val