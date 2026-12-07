import os
import time
import subprocess

import gymnasium as gym
from gymnasium.utils import seeding
from ament_index_python.packages import get_package_prefix

# Gazebo Transport Imports
from gz.msgs.world_control_pb2 import WorldControl
from gz.transport import Node as GzNode
from gz.msgs.int32_pb2 import Int32
from gz.msgs.boolean_pb2 import Boolean

class GazeboEnv(gym.Env):
    def __init__(self, launch_pkg, launch_file, world_name):
        # Passing arguments to parent class
        super(GazeboEnv, self).__init__()

        print(f"Launching {launch_file} from {launch_pkg}.")

        # Copy the terminal environment
        terminal_env = os.environ.copy()

        # Launch gazebo using the launch file
        self.sim_process = subprocess.Popen(
            ["ros2", "launch", launch_pkg, launch_file],
            env=terminal_env,            
            stderr=subprocess.STDOUT,      
            preexec_fn=os.setsid          
        )

        # Buffer to wait for Gazebo to finish booting
        time.sleep(4.0)

        # Setting up Gazebo nodes
        self.gz_node = GzNode()

        # Gazebo topics
        reset_topic = "/keyboard/keypress"
        self.world_control_service = f"/world/{world_name}/control"

        # Setting up reset node
        self.pub_reset_msg = self.gz_node.advertise(reset_topic, Int32)
        self.reset_msg = Int32(data=114)

        self._timeout_ms = 500
        self._control_call_count = 0

        print("Simulation ready!")
    

    # MAIN FUNCTIONS
    def step(self, action):
        raise NotImplementedError
    
    def reset(self, seed=None, options=None):
        raise NotImplementedError
    
    def user_close(self): 
        raise NotImplementedError
    
    def close(self):
        # Run user logic first
        self.user_close()

        # Terminate the Gazebo process
        subprocess.run(["pkill", "-f", "gz sim"])
        subprocess.run(["pkill", "-f", "gz sim server"])
        subprocess.run(["pkill", "-f", "gz sim gui"])   
        subprocess.run(["pkill", "-9", "-f", "ros_gz_bridge"])
        subprocess.run(["pkill", "-9", "-f", "ros2 launch"])

    # HELPER FUNCTIONS
    def _seed(self, seed=None):
        self.np_random, seed = seeding.np_random(seed)
        return [seed]
    
    def _pause_sim(self, pause: bool):
        # Creating message request
        sim_pause_req = WorldControl()
        sim_pause_req.pause = pause

        self._control_call_count += 1
        start_time = time.perf_counter()

        # Sending request to Gazebo server
        result, response = self.gz_node.request(
            self.world_control_service,
            sim_pause_req,
            WorldControl,
            Boolean,
            self._timeout_ms # Maximum timeout in ms
        )

        end_time = time.perf_counter()
        elapsed_time = (end_time - start_time) * 1000.0

        if not result:
            print(
                f"[GazeboEnv] _pause_sim(pause={pause}) TIMED OUT / FAILED "
                f"on call #{self._control_call_count} after {elapsed_time:.1f}ms "
                f"(service={self.world_control_service})"
            )

        if response is None or not response.data:
            print(
                f"[GazeboEnv] _pause_sim(pause={pause}) REJECTED by Gazebo "
                f"on call #{self._control_call_count} after {elapsed_time:.1f}ms "
            )
    
    def _step_physics(self, iterations: int):
        # Creating stepping message request
        sim_step_req = WorldControl()
        sim_step_req.pause = True
        sim_step_req.multi_step = iterations

        # Sending request to Gazebo server
        result, response = self.gz_node.request(
            self.world_control_service,
            sim_step_req,
            WorldControl,
            Boolean,
            self._timeout_ms # Maximum timeout in ms
        )
    
    def _reset_agents(self):
        # Sending the reset message
        self.pub_reset_msg.publish(self.reset_msg)