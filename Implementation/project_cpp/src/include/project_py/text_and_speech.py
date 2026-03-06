#!/usr/bin/env python3
import rospy
import pydub
import speech_recognition as sr
import pyttsx3

from gtts import gTTS
from playsound import playsound

# Translate microphone input into a string and return it.
def speech_to_text ():
    # Create a microphone instance
    r = sr.Recognizer()

    # Loop in case of errors
    while(1):
        try:
            # Use microphone as input source
            with sr.Microphone() as source1:
                # Prepare recogniser to receive input

                # Listen to user's input
                audio1 = r.listen(source1)

                # Using google to recognize audio
                MyText = r.recognize_google(audio1)

                # Return user's input as string
                return MyText
        except sr.RequestError as e:
            print("Could not request results")
        except sr.UnknownValueError:
            print("Unknown error occurred")


# Given a string create an audio file that the string is a speech
def create_audio_from_text (filename, text_input):
    # Create a TTS object with the desired voice and language
    tts = gTTS(text=text_input, lang='en')

    # Save the audio file
    tts.save(filename)

# Speech-To-Text from an audio file
def audio_speech_to_text (mp3, wav):
    # Converting the mp3 file to wav
    sound = pydub.AudioSegment.from_mp3(mp3)
    sound.export(wav, format='wav')

    # Start the speech-to-text conversion
    r = sr.Recognizer()
    with sr.AudioFile(wav) as source:
        audio_text = r.listen(source)
    try:
        text = r.recognize_google(audio_text, show_all=False)

        return text

    except sr.RequestError as e:
        rospy.loginfo(f"Could not request results; {e}")

    except sr.UnknownValueError:
        rospy.loginfo(f"Unknown error")

    return None

def speak (filename, text_input):
    create_audio_from_text(filename, text_input)
    playsound(filename)
