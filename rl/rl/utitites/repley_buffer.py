import os

import numpy as np
import torch

# 保存・読み込みで一度に扱う件数（一時メモリを約 100 MB に抑える）
_CHUNK = 4096

class ReplayBuffer:
    def __init__(self, capacity: int, img_shape: tuple, action_dim: int, vec_dim: int):
        self.capacity = capacity
        self.ptr = 0
        self.size = 0

        self.images = np.zeros((capacity, *img_shape), dtype=np.uint8)
        self.next_images = np.zeros((capacity, *img_shape), dtype=np.uint8)
        self.vecs = np.zeros((capacity, vec_dim), dtype=np.float32)
        self.next_vecs = np.zeros((capacity, vec_dim), dtype=np.float32)

        self.actions = np.zeros((capacity, action_dim), dtype=np.float32)
        self.rewards = np.zeros((capacity, 1), dtype=np.float32)
        self.not_dones = np.zeros((capacity, 1), dtype=np.float32)

    def add(self, state, action, next_state, reward, done):
        img, vec = state
        next_img, next_vec = next_state

        self.images[self.ptr] = img
        self.next_images[self.ptr] = next_img
        self.vecs[self.ptr] = vec
        self.next_vecs[self.ptr] = next_vec

        self.actions[self.ptr] = action
        self.rewards[self.ptr] = reward
        self.not_dones[self.ptr] = 1.0 - float(done)

        self.ptr = (self.ptr + 1) % self.capacity
        self.size = min(self.size + 1, self.capacity)

    def sample(self, batch_size: int, device: torch.device):
        ind = np.random.randint(0, self.size, size=batch_size)

        img = torch.FloatTensor(self.images[ind]).to(device) / 255.0
        next_img = torch.FloatTensor(self.next_images[ind]).to(device) / 255.0
        vec = torch.FloatTensor(self.vecs[ind]).to(device)
        next_vec = torch.FloatTensor(self.next_vecs[ind]).to(device)

        action = torch.FloatTensor(self.actions[ind]).to(device)
        reward = torch.FloatTensor(self.rewards[ind]).to(device)
        not_done = torch.FloatTensor(self.not_dones[ind]).to(device)

        state = (img, vec)
        next_state = (next_img, next_vec)

        return state, action, next_state, reward, not_done

    # start〜end-1 番目の遷移の次の位置にある画像
    def _following_images(self, start: int, end: int) -> np.ndarray:
        return self.images[(np.arange(start, end) + 1) % self.capacity]

    # .npz に保存（書き終えてから置き換える。next_images は違うものだけ保存）
    def save(self, path: str, meta: dict = None):
        n = self.size
        diff = []
        for s in range(0, n, _CHUNK):
            e = min(s + _CHUNK, n)
            same = (self.next_images[s:e] == self._following_images(s, e)).reshape(e - s, -1).all(axis=1)
            diff.append(np.flatnonzero(~same) + s)
        next_idx = np.concatenate(diff) if diff else np.zeros(0, dtype=np.int64)
        tmp = path + '.tmp'
        with open(tmp, 'wb') as f:
            np.savez(f, capacity=self.capacity, ptr=self.ptr, size=n,
                     images=self.images[:n], vecs=self.vecs[:n], next_vecs=self.next_vecs[:n],
                     actions=self.actions[:n], rewards=self.rewards[:n], not_dones=self.not_dones[:n],
                     next_idx=next_idx, next_images=self.next_images[next_idx],
                     **{f'meta_{k}': v for k, v in (meta or {}).items()})
        os.replace(tmp, path)
        return len(next_idx)

    # save() のファイルを読み込む（形が違えば ValueError）
    def load(self, path: str) -> dict:
        with np.load(path) as d:
            n = int(d['size'])
            shapes = {'容量': (int(d['capacity']), self.capacity),
                      '画像': (d['images'].shape[1:], self.images.shape[1:]),
                      'ベクトル': (d['vecs'].shape[1:], self.vecs.shape[1:]),
                      '行動': (d['actions'].shape[1:], self.actions.shape[1:])}
            bad = {k: v for k, v in shapes.items() if v[0] != v[1]}
            if bad:
                raise ValueError('形が違う（保存 / 今）: ' + ', '.join(f'{k} {a} / {b}' for k, (a, b) in bad.items()))
            self.images[:n] = d['images']
            self.vecs[:n] = d['vecs']
            self.next_vecs[:n] = d['next_vecs']
            self.actions[:n] = d['actions']
            self.rewards[:n] = d['rewards']
            self.not_dones[:n] = d['not_dones']
            for s in range(0, n, _CHUNK):
                e = min(s + _CHUNK, n)
                self.next_images[s:e] = self._following_images(s, e)
            self.next_images[d['next_idx']] = d['next_images']
            self.ptr, self.size = int(d['ptr']), n
            return {k[len('meta_'):]: d[k].item() for k in d.files if k.startswith('meta_')}
