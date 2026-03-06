#!/usr/bin/env python3
import rospy
# For publishing msg
from std_msgs.msg import String
# For llm
import json
import requests
# For visualizing initialization
from tqdm import tqdm

# For llm queries
initialize = []
initialize.append('I have some  tasks, can you help me break them down to simpler ones and enumerate them?')
initialize.append('The subtasks should be either: go to [location] or say [something] or pick up [something] or put down [something]')
initialize.append('"Bring" or "grab" me [something] from [location] translate to: [go to [location],  pick up [something], go to start, put down [something]]')
initialize.append('"come back" or "comeback"  translate to: go to start')
initialize.append('if there are multiple say commands one next to another can you merge them to one')
initialize.append('Please answer using only the subtasks and for each input enumerate the subtasks')

url = 'http://localhost:11434/api/chat'

headers = {
    'Content-Type' : 'aplication/json'
}

data = {
    'model' : 'llama3:latest',
    'messages' : [
        {
            'role' : 'user',
            'content' : initialize[0]
        }
    ], 
    'stream' : False
}

# Send queries to llm (llama3)
def initial_queries():
    response = requests.post(url, json.dumps(data), headers=headers)
    # Check for errors
    if response.status_code == 200:
        # Find the actual response of the llm
        response_json = json.loads(response.text)
        message = response_json['message']

        # Save respose to keep chat history
        data['messages'].append(message)

        # Return response of LLM
        return message['content']
    else:
        print("Error:", response.status_code, response.text)

def send_llm_queries(query):
    data['messages'].append({'role' : 'user', 'content' : query})
    response = requests.post(url, json.dumps(data), headers=headers)
    # Check for errors
    if response.status_code == 200:
        # Find the actual response of the llm
        response_json = json.loads(response.text)
        message = response_json['message']

        # Save respose to keep chat history
        data['messages'].append(message)

        # Return response of LLM
        return message['content']
    else:
        print("Error:", response.status_code, response.text)

def initialize_llm():
    pub = rospy.Publisher('/my_command', String, queue_size=10)

    size = len(initialize) + 1
    for i in tqdm(range(1, size), desc='Initializing LLM'):
        # Send query to llm
        string_msg = String()
        string_msg.data = initial_queries()
        pub.publish(string_msg)

        # Append new
        if i < len(initialize):
            data['messages'].append({'role' : 'user', 'content' : initialize[i]})