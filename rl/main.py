#!/usr/bin/env python3
import os
import numpy as np
#import torch

#from stable_baselines3.common.env_checker import check_env
from py_env.orbslam3_wrapper import VecORBSLAM3Env


def main():
    env = VecORBSLAM3Env()
# If the environment don't follow the interface, an error will be thrown
    #check_env(env, warn=True)

    print(env.observation_space)
    print(env.action_space)
    print(env.action_space.sample())

    GO_LEFT = 0
# Hardcoded best agent: always go left!
    n_steps = 2
    for step in range(n_steps):
        print(f"Step {step + 1}")
        obs, reward, terminated, truncated, info = env.step(GO_LEFT)
        done = terminated or truncated
        print("obs=", obs, "reward=", reward, "done=", done)
        #env.render()
        if done:
            print("Goal reached!", "reward=", reward)
            break


if __name__ == "__main__":
    main()
