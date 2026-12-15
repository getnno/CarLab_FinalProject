# Code made with Gemini

import os
import socket
import subprocess
import time
from pocketsphinx import Decoder, get_model_path
from pathlib import Path

# Defining location for program here and tying commands.gram to file 
HERE = os.path.dirname(os.path.abspath(__file__))
GRAMMAR = os.path.join(HERE, "robot_commands.gram")
KEYWORDS = os.path.join(HERE, "keywords.list")

CARSON_WAKE = Path(__file__).resolve().parent / "audio_files/HeyCarson.wav"
NO = Path(__file__).resolve().parent / "audio_files/No.wav"



# Create a UDP socket for the robot (fire-and-forget; never blocks if main.py isn't running yet)
sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
TARGET = ("127.0.0.1", 5005)

# Configuring the Decoder model
model = get_model_path();
config = Decoder.default_config();					# Set variable using default settings of Decoder object
config.set_string("-hmm", os.path.join(model, "en-us"))			# US English Model
config.set_string("-dict", os.path.join(model, "cmudict-en-us.dict"))	# Dictionary: Words --> Sounds
config.set_string("-jsgf", GRAMMAR)					# Grammar: taking in words allowed by commands.gram
config.set_int("-vad_postspeech", 90)					# Waits 0.9 seconds of quiet (90 frames per 10 ms) so commands don't get axd 
config.set_float("-kws_threshold", 1e-25)				# Setting up the confidence threshold for command word
config.set_string("-logfn", "/dev/null")				# Hides start-up diagnostic of config


decoder = Decoder(config)						# Reconfigure decoder with new settings defined above

# Setting up wake-phrase for the robot to hear before beginning
#decoder.set_keyphrase("kws", "hey carson")
decoder.set_kws("kws", KEYWORDS)

# decoder.set_kws_threshold("kws", 1e-25)

# Registering command grammar search, i.e., load .gram file and save as "cmd" to hold two rulesets within decoder obj
decoder.set_jsgf_file("cmd", GRAMMAR)

# Start in wake-word mode
decoder.set_search("kws")
decoder.start_utt()

# Configuring microphone settings for recording and sampling (running at 16 kHz sampling)
rec = subprocess.Popen(
    ["arecord", "-D", "plughw:1,0", "-q", "-t", "raw", "-f", "S16_LE", "-c", "1", "-r", "16000"],
    stdout=subprocess.PIPE,
)

# Recording process from microphone
# decoder.start_utt()							# Begin feeding in raw audio using the microphone
in_speech = False							# Set legacy in_speech parameter off

cmd_deadline = 0.0
print("Sleeping (state 'Hey Carson' to wake)...", flush = True)

print("Listening... (Ctrl+C to stop)", flush=True)			# Echoes that the mic is listening for audio input

try: 
	while True:
		buf = rec.stdout.read(2048)
		if not buf:
			break

		decoder.process_raw(buf, False, False)			# Process the raw audio input
		now_speech = decoder.get_in_speech()			# Return speech status (Speaking (true) or background noise (false))
		
		# 1st Waiting for the wake word
		if decoder.get_search() == "kws":
			hyp = decoder.hyp()
			if hyp is not None:
				# Wake word detected, switch to grammar command
				heard = hyp.hypstr.strip().lower()
				decoder.end_utt()
				if "emergency stop" in heard:
					# Kill-switch: send "Stop" over UDP
					sock.sendto(b"stop", TARGET)
					print("\n[EMERGENCY STOP SENT]", flush=True)
					decoder.start_utt()
				else:
					# print("\n I'm awake! Waiting for your command...", flush=True)
					# try:
					# 	subprocess.run(["aplay", "-q", "-D", "plughw:2,0", str(CARSON_WAKE)],check=True,)
					# except Exception as e:
					# 	print("Error playing wake sound:", e, flush=True)
					# decoder.set_search("cmd")
					# rec.stdout.read(4096)		# flushing the tail end of the wake phrase
					# decoder.start_utt()
					# in_speech = False
					# cmd_deadline = time.time() + 6.0  # Give a 5 second window to speak
		
					# Ethan update #2
					try:
						wake_audio = subprocess.Popen(["aplay", "-q", "-D", "plughw:2,0", str(CARSON_WAKE)])
						while wake_audio.poll() is None:
							if not rec.stdout.read(2048):
								break

						return_code = wake_audio.wait()
						if return_code != 0:
							raise subprocess.CalledProcessError(return_code, wake_audio.args)
					except Exception as e:
						print("Error playing wake sound:", e, flush=True)

					decoder.set_search("cmd")
					decoder.start_utt()
					in_speech = False
					cmd_deadline = time.time() + 6.0
					print("\n I'm awake! Waiting for your command...", flush=True)
		# 2nd Listen for the actual command
		else:
			# Timeout if you said "Carson" and abandoned robot
			if (time.time() > cmd_deadline and not now_speech) or (time.time() > cmd_deadline + 3.0):
				decoder.end_utt()
				print("Timed out. Going away now.", flush=True)
				try:
					subprocess.run(["aplay", "-q", "-D", "plughw:2,0", str(NO)],check=True,)
				except Exception as e:
					print("Error playing wake sound:", e, flush=True)
				decoder.set_search("kws")
				decoder.start_utt()
				in_speech = False
				continue
			
			# Speaker paused after giving command 
			if in_speech and not now_speech:
				decoder.end_utt()
				hyp = decoder.hyp()
				
				# Sending command to main.py for the robot to act on
				if hyp and hyp.hypstr.strip():
					cmd = hyp.hypstr.strip().lower()
					sock.sendto(cmd.encode("utf-8"), TARGET)
					print("Send command:", cmd, flush=True)

				# Failing to capture the command
				else:
					print("Didn't catch that man.", flush=True)
				
				# Go back to sleep waiting for "Okay Carson"
				decoder.set_search("kws")
				decoder.start_utt()
				in_speech = False
			
			in_speech = now_speech
except KeyboardInterrupt:
	pass
finally:
	rec.terminate()
