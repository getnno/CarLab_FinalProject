from pocketsphinx import AudioFile

for phrase in AudioFile(
	audio_file="test2_16k.wav",
	lm=False,
	jsgf="commands.gram",
):

	print("Matched: ", phrase)
