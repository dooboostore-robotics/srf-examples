from pathlib import Path

import numpy as np
import torch


class Crops(torch.utils.data.Dataset):
    """make_crops.py 가 낸 폴더 → (그림 (3, h, w) uint8, 종류)"""

    def __init__(self, folder):
        folder = Path(folder)
        self.crops, self.cls, self.group = np.load(folder / "crops.npy", mmap_mode="r"), np.load(folder / "cls.npy"), np.load(folder / "group.npy")

    def __len__(self):
        return len(self.cls)

    def __getitem__(self, i):
        return torch.from_numpy(self.crops[i].transpose(2, 0, 1).copy()), self.cls[i]

    def weights(self):
        """종류 x 묶음 (시뮬 · 붙인 것 · 사진) 마다 수의 제곱근만큼: 많은 것이 다 차지하지도, 몇 장뿐인 것이 끝없이 되풀이되지도 않게"""
        which = self.cls * 3 + self.group
        return 1 / np.sqrt(np.bincount(which)[which])
