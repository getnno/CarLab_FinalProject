# Code made with Gemini

import os
import subprocess
from pocketsphinx import Decoder, get_model_path

# Defining location for program here and tying commands.gram to file 
HERE = os.path.dirname(os.path.abspath(__file__))
GRAMMAR = os.path.join(HERE, "robot_commands.gram")

# Configuring the Decoder model
model = get_model_path();
config = Decoder.default_config();					# Set variable using default settings of Decoder object
config.set_string("-hmm", os.path.join(model, "en-us"))			# US English Model
config.set_string("-dict", os.path.join(model, "cmudict-en-us.dict"))	# Dictionary: Words --> Sounds
config.set_string("-jsgf", GRAMMAR)					# Grammar: taking in words allowed by commands.gram
config.set_int("-vad_postspeech", 90)					# Waits 0.9 seconds of quiet (90 frames per 10 ms) so commands don't get axd 
config.set_string("-logfn", "/dev/null")				# Hides start-up diagnostic of config

decoder = Decoder(config)						# Reconfigure decoder with new settings defined above

# Configuring microphone settings for recording and sampling (running at 16 kHz sampling)
rec = subprocess.Popen(
    ["arecord", "-D", "plughw:1,0", "-q", "-t", "raw", "-f", "S16_LE", "-c", "1", "-r", "16000"],
    stdout=subprocess.PIPE,
)

# Recording process from microphone
decoder.start_utt()							# Begin feeding in raw audio using the microphone
in_speech = False							# Set legacy in_speech parameter off
print("Listening... (Ctrl+C to stop)", flush=True)			# Echoes that the mic is listening for audio input

try: 
	while True:
		buf = rec.stdout.read(2048)
		if not buf:
			break
		decoder.process_raw(buf, False, False)			# Process the raw audio input
		now_speech = decoder.get_in_speech()			# Return speech status (Speaking (true) or background noise (false))
		if in_speech and not now_speech:			# Detect speech BEFORE and CURRENT if we had previous sound and no more speaking
			decoder.end_utt()				# Stops feeding raw audio
			hyp = decoder.hyp()				# Get current hypothesis of what was spoken 
			if hyp:
				text = hyp.hypstr.strip()
			else:
				text = ""

			if text:
				print("Heard:", text.lower(), flush=True)	# Return text in all lowercase
			else:
				print("Heard: (no match)", flush=True)
			decoder.start_utt()				# Begin recording audio once more 
		in_speech = now_speech 
except KeyboardInterrupt:
	pass
finally:
	rec.terminate()
