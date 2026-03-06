#!/usr/bin/env python3
import rospy
from std_msgs.msg import String
# For task recognition
import re
# For clearing terminal in each iteration
import os
# For navigation
import numpy as np
# from include.project_py.no_avoidance import rotate_and_go, just_go
from include.project_py.utilities import dt
from include.project_py.text_and_speech import speak
from include.project_py.a_star import a_star_algorithm

start       = np.array([ 0,  0])
bathroom    = np.array([ 1,  1])
kitchen     = np.array([ 1, -1])
office      = np.array([-1, -1])
bedroom     = np.array([-1,  1])

speak_filename = './src/project_py/src/audiofiles/speak.mp3'

# Function that seperates one string after "seperation" and returns the rest string
def create_saying (seperation, string):
    # Seperate command from string
    temp = string.split(seperation, 1)

    saying = temp[1].strip()

    return saying

if __name__ == '__main__':
    rospy.init_node('my_llm_navingation', anonymous=True)

    rate = rospy.Rate(1 / dt)

    while not rospy.is_shutdown():
        # Wait for command from the LLM
        msg = rospy.wait_for_message('/my_command', String, timeout=None)
        os.system('clear')
        rospy.loginfo(msg.data)
        print('\n\n')

        # From command keep the enumerated tasks and save them as an array
        command_array = re.findall(r'\d+\.s*(.*)', msg.data)
        for i in range(len(command_array)):
            command = command_array[i].lower()
            # Variable used for text-to-speech
            text = ''

            if 'go' in command:
                # Goal point for move command
                goal = np.array([-10, -10])

                # Check if command has valid places to move
                if ('bathroom' in command):
                    text = 'went to bathroom'
                    goal = bathroom
                elif ('kitchen' in command):
                    text = 'went to kitchen'
                    goal = kitchen
                elif ('office' in command):
                    text = 'went to office'
                    goal = office
                elif ('bedroom' in command):
                    text = 'went to bedroom'
                    goal = bedroom
                elif ('start' in command):
                    text = 'went to start'
                    goal = start
                elif ('back' in command):
                    text = 'went to start'
                    goal = start
                else:
                    text = 'nothing'
                # speak
                saying = text
                if (goal[0] != -10):
                    a_star_algorithm(goal)
            elif ('say' in command):
                text = create_saying('say', command)
            elif ('pick up' in command):
                text = 'picked up ' + create_saying('pick up', command)
            elif ('pickup' in command):
                text = 'picked up ' + create_saying('pickup', command)
            elif ('put down' in command):
                text = 'put down ' + create_saying('put down', command)
            else:
                text = 'could not understand command'
            # Print message to terminal and play it as a sound
            rospy.loginfo(f'decoded: {text}')
            speak(speak_filename, text)

        rate.sleep()