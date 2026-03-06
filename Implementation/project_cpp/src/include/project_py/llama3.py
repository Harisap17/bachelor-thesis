#!/usr/bin/env python3
import json
import requests

# Message to train llm for breaking down tasks.
initial_msg = """
I have some  tasks, can you help me break them down to simpler ones and enumerate them?
The subtasks should be either: go to [location] or say [something] or pick up [something] or put down [something]
"Bring" or "grab" "me" or "to [location]" [something] from [location] translates to: [go to [location],  pick up [something], go to start or [location], put down [something]
"come back" or "comeback" translates to: go to start
if there are multiple say commands one next to another can you merge them to one
Please answer using only the subtasks
"""
# bring a wheel from the garage to the workshop then say here you go and finally say "here you go"

url = 'http://localhost:11434/api/chat'

headers = {
    'Content-Type' : 'aplication/json'
}

data = {
    'model' : 'llama3:latest',
    'messages' : [
        {
            'role' : 'user',
            'content' : initial_msg
        }
    ], 
    'stream' : False
}

# Send queries to llm (llama3)
def initialize_llm():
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