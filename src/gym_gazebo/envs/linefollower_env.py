import cv2
import rclpy
import time
import gym_gazebo
import gymnasium as gym
import numpy as np
from cv_bridge import CvBridge
from gym_gazebo.core.gazebo_env import GazeboEnv
from rclpy.node import Node as RosNode
from sensor_msgs.msg import Image as RosImage
from geometry_msgs.msg import Twist as RosTwist

NUM_OBS_STATES = 3
NUM_ACTIONS = 3

class LineFollowerEnv(GazeboEnv):
    def __init__(self):
        # Intializing ROS2
        rclpy.init(args=None)
        
        super(LineFollowerEnv, self).__init__(launch_pkg='linefollow_ros',
                                    launch_file='my_agent.launch.xml',
                                    world_name='monza_gym')

        # Setting up ROS2 node
        self.ros_node = RosNode('line_follower_RL')

        # Initializing variables
        self.is_resetting = False
        self.latest_obs = None
        self.new_obs_event = False

        # Setting the observation and action spaces
        self.observation_space = gym.spaces.Discrete(NUM_OBS_STATES)
        self.action_space = gym.spaces.Discrete(NUM_ACTIONS)

        # ROS2 topics
        observation_topic = "/camera/image_raw"
        velocity_topic = "/cmd_vel"

        # Publishing and subscribing to ROS2 topics
        self.pub_cmd_vel_msg = self.ros_node.create_publisher(
            RosTwist, velocity_topic, 10)
            
        self.sub_obs = self.ros_node.create_subscription(
            RosImage, observation_topic, self.callback_obs_feed_, 10)


    def callback_obs_feed_(self, msg: RosImage):
        '''
        @brief observation callback resets the new_obs_event flag
        @param msg: Image from Gazebo sim
        '''
        # Takes in observation, returns a flag an observation is recieved
        if not self.is_resetting:
            self.latest_obs = msg
            self.new_obs_event = True


    ## MAIN FUNCTIONS:
    def reset(self, seed=None, options=None):
        '''
        @brief resets the simulation
        '''
        self.is_resetting = True
        print("Resetting")

        # Zero out velocities
        vel_cmd = RosTwist()
        vel_cmd.linear.x = 0.0
        vel_cmd.angular.z = 0.0
        self.pub_cmd_vel_msg.publish(vel_cmd)

        # Reset position and joints
        self._reset_agents()

        # Unpause the sim
        self._pause_sim(False)

        # Allow some time to settle
        time.sleep(0.1) # Wait 100 ms
        
        self.is_resetting = False

        # Wait for next observation to come in before kickstarting the data loop
        self.new_obs_event = False
        while not self.new_obs_event:
            # Telling executor (node) to spin
            rclpy.spin_once(self.ros_node, timeout_sec=0.01)

        # # Pause the sim after the first observation comes in
        self._pause_sim(True)
        
        state, _ = self.process_obs(self.latest_obs)

        print("Done resetting")
        return state, {}
    
    
    def step(self, action: int):
        '''
        @brief takes a step in the simulation
        @param action
        @retval state
        @retval reward
        @retval terminated
        @retval truncated
        '''
        # Process the action
        vel_cmd = self.process_action(action)

        # Unpause the sim
        self._pause_sim(False)

        # Moving the agent
        self.pub_cmd_vel_msg.publish(vel_cmd)

        # Leave running until next observation comes in
        self.new_obs_event = False
        while not self.new_obs_event:
            rclpy.spin_once(self.ros_node, timeout_sec=0.01)

        # Pause the simulation after the next observation comes in
        self._pause_sim(True)

        state, terminated = self.process_obs(self.latest_obs)
        
        reward = self.process_reward(action, state, terminated)

        truncated = False # Used if we ran maximum number of steps.
        return state, reward, terminated, truncated, {}

    
    ## HELPER FUNCTIONS
    def find_centroid(self, cv_image, height, width):
        '''
        @brief finds the centroid of the line in the cv_image
        @param cv_image: raw image from Gazebo in opencv format
        @param height: raw image height
        @param width: raw image width
        @retval x_centroid: x position of the line
        @retval y_centroid: y position of the line
        '''
        lower_bound = np.array([99, 60, 60])
        upper_bound = np.array([120, 255, 255])
        x_centroid = -1
        y_centroid = -1

        ## @brief crop image to just bottom quarter
        cv_image =  cv_image[int(3*height/4):int(height), 0:int(width)]

        ## @brief Convert to HSV
        cv_image = cv2.cvtColor(cv_image, cv2.COLOR_BGR2HSV)

        ## @brief Removes holes in binary threshold output without introducing gradient
        cv_image = cv2.GaussianBlur(cv_image, (5,5), 15)
        
        ## @brief Threshold masking to make only the path white
        mask = cv2.inRange(cv_image, lower_bound, upper_bound)

        ## @brief Find centroid of the white path; prevents division by zero
        Moment = cv2.moments(mask, binaryImage = True)
        if (Moment['m00'] != 0):
            x_centroid = float(Moment['m10']/Moment['m00'])
            y_centroid = float(Moment['m01']/Moment['m00']) + int(3*height/4)

        return x_centroid, y_centroid


    def process_action(self, action: int):
        '''
        @brief Translate the action the robot is taking into a Twist message
        @param action: an integer where 0 is left, 1 is forward and 2 is right 
        @retval vel_cmd: Twist message equivalent of the action
        '''
        vel_cmd = RosTwist()

        if action == 0: # Left
            vel_cmd.linear.x = 1.0
            vel_cmd.angular.z = 1.5
        elif action == 1: # Forward
            vel_cmd.linear.x = 1.0
            vel_cmd.angular.z = 0.0
        elif action == 2: # Right
            vel_cmd.linear.x = 1.0
            vel_cmd.angular.z = -1.5
        
        return vel_cmd


    def process_reward(self, action, state, terminated):
        '''
        @brief depending on the action, state and terminated values assign
               a reward
        @retval reward: the reward for the current step
        '''
        if action == 0: # Left
            reward = 4
        elif action == 1: # Forward
            reward = 5
        elif action == 2: # Right
            reward = 4
        reward = 0
        if terminated:
            reward = -10
        
        return reward


    def process_obs(self, obs: RosImage):
        '''
        @brief Identifies the line in the image and populates the state array
               based on the line position (i.e. [0, 1, 0] line is in the center)
        @param obs raw image from Gazebo sim
        @retval state: the line position as a list
        @retval terminated: the termination condition occured - the line is no 
                    longer in the field of the camera
        '''
        cv_image = CvBridge().imgmsg_to_cv2(obs, desired_encoding='bgr8')
        
        height, width, _ = cv_image.shape

        x_centroid, y_centroid = self.find_centroid(cv_image, height, width)

        if x_centroid == -1:
            terminated = True
            state = -1
        else:
            terminated = False
            idx = int((x_centroid * NUM_OBS_STATES) // width)
            idx = np.clip(idx, 0, NUM_OBS_STATES-1)
            state = idx

        return state, terminated


    # Shutting down ROS2
    def user_close(self):
        self.ros_node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()