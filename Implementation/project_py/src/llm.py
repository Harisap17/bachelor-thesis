#!/usr/bin/env python3
import rospy
from std_msgs.msg import String
# For text and speech
from include.project_py.text_and_speech import create_tts, translate_stt
# For llm
from include.project_py.llama3 import initialize_llm, send_llm_queries
# For rate
from include.project_py.utilities import dt

# For tts-stt
filename_mp3 = './src/path_planning/src/command.mp3'
filename_wav = './src/path_planning/src/command.wav'

if __name__ == '__main__':
    rospy.init_node('goal_publisher', anonymous=True)

    rate = rospy.Rate(1 / dt)

    pub = rospy.Publisher('/my_command', String, queue_size=10)

    # Training LLM before use
    initialize_llm()

    while not rospy.is_shutdown():
        # Create a text-to-speech mp3 file using Google
        input_text = input('Where do you want to go to? ')

        if input_text != 'exit()':
            create_tts(filename_mp3, input_text)

            # Translate the created speech-to-text mp3 file
            query = translate_stt(filename_mp3, filename_wav)

            # Send query to LLM
            string_msg = String()
            string_msg.data = send_llm_queries(query)

            # Publish command
            pub.publish(string_msg)

            rate.sleep()
        else:
            rospy.signal_shutdown('Terminating llm')