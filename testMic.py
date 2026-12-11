from pocketsphinx import AudioFile
for phrase in AudioFile(audio_file="test16k.wav"):
	print(phrase)

