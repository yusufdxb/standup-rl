import torch

torch.set_num_threads(1)   # small batches: more threads only add overhead and load shared machines
