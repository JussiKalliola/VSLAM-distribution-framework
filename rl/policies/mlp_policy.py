"""MLP distribution policy for the DSLAM RL framework.

A thin named subclass of SB3's ActorCriticPolicy. The architecture is
configured entirely through policy_kwargs in train.py (net_arch, activation_fn).
This class is the extensibility hook — future GNN or attention-based policies
will subclass here or replace this file.
"""

from stable_baselines3.common.policies import ActorCriticPolicy


class MlpDistributionPolicy(ActorCriticPolicy):
    """Binary offloading policy: MLP → Discrete(2) (local or offload).

    Architecture and hyperparameters are controlled through policy_kwargs:
        net_arch      : dict(pi=[128, 128], vf=[128, 128])
        activation_fn : torch.nn.Tanh or torch.nn.ReLU
    """
