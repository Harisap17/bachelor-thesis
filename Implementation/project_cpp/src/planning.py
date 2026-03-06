#!/usr/bin/env python3
import re
import rospy
import numpy as np

from nav_msgs.msg import OccupancyGrid

from include.project_py.llama3 import *
from include.project_py.a_star import a_star_algorithm
from include.project_py.utilities import get_neighbours
from include.project_py.text_and_speech import *

dt = 0.01 # Time between measurements

start       = np.array([ 0,  0])
kitchen     = np.array([ 1,  1])
bathroom    = np.array([ 1, -1])
office      = np.array([ 6, -6])
bedroom     = np.array([-1, -1])
workshop    = np.array([ 5, 11])
garage      = np.array([14, -6])

# Filename for generate the speaking commands
speak_filename = "/home/charalampos/champ_ws/src/project_cpp/src/audiofiles/speak.mp3"

# Inflates obstacles in current OccupancyGrid message 
def create_inflated_map():
    # Wait for the current map 
    mapMessage = rospy.wait_for_message("/map", OccupancyGrid, None)

    # Save usefull variables
    data = mapMessage.data
    width = mapMessage.info.width
    height = mapMessage.info.height

    # Initialize a new map with every cell equal to free (0)
    inflatedData = np.full((height * width), 0, dtype=np.int8)

    # Loop that passes from all map cells
    for y in range(0, height):
        for x in range(0, width):
            # Check if cell is an obstacle, then set neighbours to obstacles too
            if (data[y * width + x] != 0):
                # Find neighbour cells with distance equal to 5
                for i in range(1, 5):
                    nx, ny = get_neighbours(x, y, i)
                    for j in range(0, 8):
                        # Check if neighbour cell is out of bounds
                        if (-1 < nx[j] < width and -1 < ny[j] < height):
                            # Set cell as occuppied
                            inflatedData[ny[j] * width + nx[j]] = 100

    # Change frame id to odometry for visualization
    mapMessage.header.frame_id = "odom"

    # Change current map with inflated map
    mapMessage.data = inflatedData

    return mapMessage

# Function that seperates one string after "seperation" and returns the rest string
def create_saying (seperation, string):
    # Seperate command from string
    temp = string.split(seperation, 1)

    saying = temp[1].strip()

    return saying

if __name__ == "__main__":
    # Create an new ROS node
    rospy.init_node("llm_planner")

    rate = rospy.Rate(1 / dt)

    # Define map publisher and topic
    mapPub = rospy.Publisher("/inflated_map", OccupancyGrid, queue_size=10)

    # Create inflated map and publish it for visualization
    rospy.loginfo("Inflating map...")
    inflatedMap = create_inflated_map()

    # Initialize LLaMA 3 to answer to commands
    rospy.loginfo("Initializing llama3...")
    first_response = initialize_llm()

    while not rospy.is_shutdown():
        # Publish inflated map to RViz
        mapPub.publish(inflatedMap)

        # Give llm input via microphone
        rospy.loginfo("Please tell me a command?:")
        query = speech_to_text()

        # # Gather string from microphone
        # query = input("Tell me what to do: ")

        # Check if user is happy with input
        rospy.loginfo("You said: %s", query.lower())

        # Check if user wants to exit
        if query.lower() != "exit":
            user_input = input("Do you want to continue with this? (y/n): ")

            # If user is happy with input, perform commands
            if user_input.lower() == "y":
                # Save llm respone to message
                response = send_llm_queries(query)

                # From command keep the enumerated tasks and save them as an array
                command_array = re.findall(r'\d+\.s*(.*)', response)
                rospy.loginfo("Commands from LLM are:")
                for i, c in enumerate(command_array):
                    rospy.loginfo("%d. %s", i+1, c.lower())
                
                # Loop for each command
                for i in range(len(command_array)):
                    command = command_array[i].lower()
                    # Variable used for text-to-speech
                    text = ''

                    # Check if command is "say"
                    if "say" in command:
                        text = create_saying("say", command)
        
                    # Check if command is "pick up" / "pickup"
                    elif "pick up" in command:
                        text = "Picking up " + create_saying("pick up", command)

                    elif "pickup" in command:
                        text = "Picking up " + create_saying("pickup", command)

                    # Check if command is "put down"
                    elif "put down" in command:
                        text = "Putting down " + create_saying("put down", command)

                    elif "come back" in command or "comeback" in command:
                        text = "Went to start"
                        goal = start

                    # Check if command is "go"
                    elif "go" in command:
                        goal = np.array([np.inf, np.inf])

                        # Check for valid locations to move
                        if "bathroom" in command:
                            # text = "to bathroom"
                            goal = bathroom
                        elif "garage" in command:
                            # text = "to garage"
                            goal = garage
                        elif "workshop" in command:
                            # text = "to workshop"
                            goal = workshop
                        elif "office" in command:
                            # text = "to office"
                            goal = office
                        elif "bedroom" in command:
                            # text = "to bedroom"
                            goal = bedroom
                        elif "start" in command or "back" in command:
                            # text = "to start"
                            goal = start
                        else:
                            text = "nothing"
                            goal = np.array([np.inf, np.inf])

                        # Check if goal is a valid point and move
                        if np.sum(goal) != np.inf:
                            text = "Going " + create_saying("go", command)
                            rospy.loginfo("%s", text)
                            speak(speak_filename, text)
                            a_star_algorithm(goal, inflatedMap)
                            text = "Went " + create_saying("go", command)

                    else:
                        text = "Command: " + command + " is not recognised"

                    # Print message that will be speeched
                    rospy.loginfo("%s", text)
                    speak(speak_filename, text)

            rate.sleep()
        else:
            # Terminate program
            rospy.signal_shutdown("Terminating proccess")
