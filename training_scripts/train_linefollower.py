#!/usr/bin/env python3
import random
import gym_gazebo
import gymnasium as gym
import numpy as np
from torch.utils.tensorboard.writer import SummaryWriter

def main():
    writer = SummaryWriter()
    env = gym.make('LineFollowerEnv-v0')

    observation_space = env.observation_space
    action_space = env.action_space

    epsilon = 0.8
    epsilon_decay = 0.99

    q_table = np.zeros((observation_space.n, action_space.n))

    highest_reward = 0

    try:
        state, _ = env.reset()
        for episode in range(1000):
            total_reward = 0
            actions_per_episode = 0
            done = False

            while not done:
                actions_per_episode += 1
                action = choose_action(state, q_table, epsilon, action_space)
                
                next_state, reward, terminated, truncated, _ = env.step(action)
                
                done = terminated or truncated

                q_table = learn(state, action, next_state, reward, q_table)

                state = next_state
                total_reward += reward

            # Log data
            print(f"Episode {episode}: Epsilon: {epsilon} | Total Reward: {total_reward}")
            print("Q values:")
            print(q_table)
            writer.add_scalar("Total Reward", total_reward, episode)
            writer.add_scalar("Actions per episode", actions_per_episode, episode)

            if total_reward > highest_reward:
                highest_reward = total_reward
                print("New highest reward: {total_reward}.")

            env.reset()
            epsilon = max(0.01, epsilon * epsilon_decay)  # Decay epsilon

    except KeyboardInterrupt:
        print("Training interrupted by user!")
    
    finally:
        env.close()
        writer.flush()
        writer.close()


def learn(state, action, next_state, reward, q_table):
    alpha = 0.1
    gamma = 0.9

    # Update Q-table using the Q-learning formula
    current_q = q_table[state, action]
    best_future_q = np.max(q_table[next_state])
    q_table[state, action] = (current_q + 
                              alpha * (reward + gamma * best_future_q - current_q))

    return q_table


def choose_action(state, q_table, epsilon, action_space):

    if random.random() < epsilon:
        # Explore
        action = action_space.sample()
    else:
        # Exploit
        q_values = q_table[state]
        max_q = np.max(q_values)
        
        # np.where returns an array of indices where the condition is true
        best_actions = np.where(q_values == max_q)[0]
        
        # Randomly select one of the tied best actions
        action = np.random.choice(best_actions)
    
    return action

def saveQ(q_table):
    return

def loadQ(q_table):
    return

if __name__ == "__main__":
    main()