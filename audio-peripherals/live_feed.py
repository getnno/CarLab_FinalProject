# Code made with Gemini

import os
import socket
import subprocess
from pocketsphinx import Decoder, get_model_path

# Defining location for program here and tying commands.gram to file 
HERE = os.path.dirname(os.path.abspath(__file__)
GRAMMAR = os.path.join(HERE, "commands.gram)
TARGET = ("127.0.0.1", 5005)						# Defining destination address -- IP + Port on Pi

# Configuring the Decoder model
model = get_model_path();
config = Decoder.default_config();					# Set variable using default settings of Decoder object
config.set_string("-hmm", os.path.join(model, "en-us"))			# US English Model
config.set_string("-dict", os.path.join(model, "cmudict-en-us.dict"))	# Dictionary: Words --> Sounds
config.set_string("-jsgf", GRAMMAR)					# Grammar: taking in words allowed by commands.gram
config.set_int("-vad_postspeech", 90)					# Waits 0.9 seconds of quiet (90 frames per 10 ms) so commands don't get axd 
config.set_string("-logfn", "/dev/null")				# Hides start-up diagnostic of config

decoder = Decoder(config)						# Reconfigure decoder with new settings defined above
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)			# Creates an IPv4 UDP socket object -- an outbound mailbox of somekind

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
            		hyp = decoder.hyp()				# Probability method to best guess what was spoken 
			if hyp and hyp.hypstr.strip():			
                		cmd = hyp.hypstr.strip().lower()
                		sock.sendto(cmd.encode("utf-8"), TARGET)
                		print("Heard -> sent:", cmd, flush=True)
            	  	decoder.start_utt()
        	in_speech = now_speech
		
	except KeyboardInterrupt:
    		pass
	finally:
    		rec.terminate()
