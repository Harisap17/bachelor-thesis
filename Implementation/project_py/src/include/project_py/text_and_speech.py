#!/usr/bin/env python3
import rospy
import pydub
import speech_recognition as sr
from gtts import gTTS
from playsound import playsound

def create_tts (filename, text_input):
    # Create a TTS object with the desired voice and language
    tts = gTTS(text=text_input, lang='en')

    # Save the audio file
    tts.save(filename)

# Speech-To-Text
def translate_stt (mp3, wav):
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
    create_tts(filename, text_input)
    playsound(filename)
