from pathplanlite import pathPlanLite
import numpy as np
import paho.mqtt.client as mqtt
import serial
import time
import json
from imu import yaw_setup, yaw_degrees
import socket
import subprocess
from pathlib import Path

CAR_MESSAGE_TIMEOUT = 10.0
WATCHDOG_INTERVAL = 1.0

# audio files for voice feedback
STOP = Path(__file__).resolve().parent / "Audio/Stop.wav"
ONCE = Path(__file__).resolve().parent / "Audio/Once.wav"
TAB = Path(__file__).resolve().parent / "Audio/Tab.wav"
FOLLOW = Path(__file__).resolve().parent / "Audio/Follow.wav"
BACK = Path(__file__).resolve().parent / "Audio/Home.wav"
LOOP = Path(__file__).resolve().parent / "Audio/Loop.wav"


#predetermined path for the car to follow as a default
path = np.array([[5,5],[1,6.5],[1,3.5],[5,1.5]])
home_path = np.array([[5.25, 2], [5.25, 0], [5.25, -1]])
#this is how the car determines which point on the path it wants to go to
#it finds points on each path segment that are lookAheadDist away from the car
# see pathplanlite.py for more detials
lookAheadDist = 1
heading = 0

#this is the distance from the final point which the car will stop during the "once" mode
# and the distance from the mobile tag which the car will stop during the "follow" mode
resetDist = 1.6
mode = 'stop'
car_id = "8029" # this is specific to the DWM1001 module and cannot be changed
tag_id = ["d60c", "8a04"] #include multiple ones if using the TAB mode (there and back)
pathPlan = pathPlanLite(path, home_path, lookAheadDist, heading, mode, resetDist) #initialize path planning algorithm with the path and other parameters
pathPlan.defaultMode = "stop"
last_car_message_at = None
last_telemetry = None
stale_connection_reported = False
started = False

# pyserial setup copied from Gemini - just setting things up
ser = serial.Serial("/dev/ttyACM0", 115200, timeout=1, write_timeout=30, rtscts=False, dsrdtr=False, xonxoff=False)
time.sleep(2)

# Binding to exact IP and port voice_commander.py sends to for the microphone
voice_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
voice_sock.bind(("127.0.0.1", 5005))
voice_sock.setblocking(False)  # Necessary to prevent the microphone from blocking DWM1001 processing

# Command list from the voice_commander.py mapped to commands here
VOICE_MODE_MAP = {
    "loop around": "loop",
    "travel": "once",
    "follow me": "follow",
    "return home": "back", 
    "find target": "tab",
    "stop": "stop"
}

# Different audio files that can be played based on the command
def modeAudio():
    try:
        if (pathPlan.mode == "stop"):
            subprocess.run(["aplay", "-q", "-D", "plughw:2,0", str(STOP)],check=True,)
        elif (pathPlan.mode == "once"):
            subprocess.run(["aplay", "-q", "-D", "plughw:2,0", str(ONCE)],check=True,)
        elif (pathPlan.mode == "follow"):
            subprocess.run(["aplay", "-q", "-D", "plughw:2,0", str(FOLLOW)],check=True,)
        elif (pathPlan.mode == "back"):
            subprocess.run(["aplay", "-q", "-D", "plughw:2,0", str(BACK)],check=True,)
        elif (pathPlan.mode == "tab"):
            subprocess.run(["aplay", "-q", "-D", "plughw:2,0", str(TAB)],check=True,)
        elif (pathPlan.mode == "loop"):
            subprocess.run(["aplay", "-q", "-D", "plughw:2,0", str(LOOP)],check=True,)
    except Exception as e:
        print("Error playing mode audio:", e, flush=True)

def checkMessage(): #this runs every single loop to check for messages from the PSoC, allowing us to change variables through the XBee and PuTTY on a computer
    #PSoC sends a USBUART stream through a serial port on the Pi, we then read the entire message at once
    if ser.in_waiting > 0:
        incoming = ser.read(ser.in_waiting).decode('utf-8', errors='replace')
        if 'r' in incoming: # 'r' is a reserved character-the only time it appears is if we are resetting the car
            print("Resetting path to segment 0", flush=True)
            ser.write("MSG: Resetting path\n".encode('utf-8'))
            pathPlan.reset() #reset the car-see pathplanlite.py
            time.sleep(1)
        if 'd' in incoming: #adjust the lookahead distance - primarily for testing
            try:
                lookAhead = float(incoming.split('d ')[1].split(',')[0])
                pathPlan.lookAheadDist = lookAhead
                print("Setting lookahead distance to {}".format(lookAhead), flush=True)
                ser.write("MSG: Setting lookahead distance to {}\n".format(lookAhead).encode('utf-8'))
            except Exception as e:
                print("Error setting lookahead distance: {}".format(e), flush=True)
                ser.write("Error setting lookahead distance: {}\n".format(e).encode('utf-8'))            
            time.sleep(1)
        if 'm' in incoming: #adjust the mode
            try:
                pathPlan.mode = incoming.split('m ')[1].split(',')[0]
                pathPlan.completed = False #whenever we change the mode, make sure to allow for the car to resume
                print("Setting mode to {}".format(pathPlan.mode), flush=True)
                ser.write("MSG: Setting mode to {}\n".format(pathPlan.mode).encode('utf-8'))
                pathPlan.defaultMode = pathPlan.mode
                pathPlan.reset() # reset the car to the beginning of the path whenever we change stuff
                modeAudio()
            except Exception as e:
                print("Error setting mode: {}".format(e), flush=True)
                ser.write("Error setting mode: {}\n".format(e).encode('utf-8'))
            time.sleep(1)

# Receives voice from voice_commander.py and processes it here
def grabVoice():
    try:
        while True:
            data, _ = voice_sock.recvfrom(256)
            cmd = data.decode("utf-8").strip().lower()
            print("[VOICE RX] Raw packet received: '{}'".format(cmd), flush=True)
            if cmd in VOICE_MODE_MAP:
                new_mode = VOICE_MODE_MAP[cmd]
                if (new_mode != "stop"):
                    #pathPlan.defaultMode = new_mode
                    #pathPlan.reset()
                    #if (new_mode == "follow"):
                    #    time.sleep(2)

                    # Ethan edit
                    if (new_mode == "tab"):
                        if (pathPlan.selTag == 1):
                            pathPlan.selTag = 2
                        else:
                            pathPlan.selTag = 1
                        pathPlan.tagPos = None

                    pathPlan.defaultMode = new_mode
                    pathPlan.reset()
                    if new_mode == "follow":
                        time.sleep(2)

                    modeAudio()
                else:
                    pathPlan.mode = new_mode
                    pathPlan.stopNotif = True
                print("Voice setting mode to {}".format(new_mode), flush=True)
                ser.write("MSG: Voice mode {}\n".format(new_mode).encode("utf-8"))
            else:
                print("[VOICE IGNORED] Not in VOICE_MODE_MAP", flush=True)
    except BlockingIOError:
        pass

def on_connect(client, userdata, flags, rc):
    global bno, last_car_message_at, started
    print("Connected with result code " + str(rc))

    # Subscribing in on_connect() means that if we lose the connection and
    # reconnect then subscriptions will be renewed.
    client.subscribe([("dwm/node/+/uplink/location", 1)])
    if not started:
        print('waiting for enable signal from PSoC...')
        while True:
            c = ser.read().decode('utf-8', errors='replace')
            if c == 'r':
                print("Starting path")
                pathPlan.reset()
                bno = yaw_setup()
                started = True
                last_car_message_at = time.monotonic()
                break
            else:
                print("Ignoring command: {}".format(c))

# this runs every time we receive new data from the DWM1001 bridge module (so either from the tag or from the car-only one per loop)
# thus, we made it our main control loop, setting the pace of control updates to the DWM update speed
def on_message(client, userdata, message):
    global last_car_message_at, last_telemetry, stale_connection_reported

    # Always check for messages from PSoC. 
    # When the car is actually enabled, PSoC can't adjust paramteres so this is a pretty quick loop-the only expected things would be 'r' commands to reset
    checkMessage()
    # Always check for a voice command from a person
    grabVoice()

    # formatting code copied from Gemini
    print("got message on {}".format(message.topic), flush=True)

    try: #load the message and decode (code from Gemini)
        raw_str = message.payload.decode('utf-8')
        data = json.loads(raw_str)
        # messages are loaded as dictionaries, then we can access.
        x = float(data['position']['x'])
        y = float(data['position']['y'])
        z = float(data['position']['z'])
        qual = data['position']['quality'] #each message gives us 3d position, quality, and node_id of the module
        if not (np.isfinite(x) and np.isfinite(y)): #this only fires when we get x or y = NaN-meaning that the DWM is not receiving all anchors
            print("Ignoring message with non-finite coordinates: x={}, y={}".format(x, y), flush=True)
            return

    except Exception as e:
        print("Error formatting: {}".format(e))
        return

    node_id = message.topic.split('/')[2]
    if node_id == car_id:
        last_car_message_at = time.monotonic()
        stale_connection_reported = False

    if node_id == car_id:
        pathPlan.currentPos = np.array([x, y], dtype = float)
    elif node_id == tag_id[pathPlan.selTag - 1]:
        pathPlan.tagPos = np.array([x, y], dtype = float)

    try:
        heading = yaw_degrees(bno.game_quaternion)
    except Exception as e:
        print("error with IMU: {}".format(e))
        return

    if (pathPlan.currentPos is None):
        print("Waiting for  car position to be available...")
        return

    elif (pathPlan.mode in ("follow", "tab") and pathPlan.tagPos is None):
        print("Waiting for tag position to be available...")
        return

    pt = [0, 0] # Defauts so "stop" mode doesn't crash
    angle = 0

    if (pathPlan.mode == "once" or pathPlan.mode == "loop" or pathPlan.mode == "back"):
        pt, angle, _ = pathPlan.purePursuitStep(pathPlan.currentPos, heading)
        # print("once or loop!")
    elif (pathPlan.mode == "follow" or pathPlan.mode == "tab"):
        pt, angle = pathPlan.followStep(pathPlan.currentPos, pathPlan.tagPos, heading)
        # print("follow or there and back step!")

    if (pathPlan.completed):
        pathPlan.mode = 'stop'
    format_out = "mode: {}, node_id: {}, quality: {}, pos: ({}, {}, {}), pathPoint: ({}, {}), heading: {}, turn_angle: {}, segmentIndex: {};\n".format(pathPlan.mode, node_id, qual, x, y, z, pt[0], pt[1], heading, angle, pathPlan.segmentIndex)
    # print(format_out)
    ser.write(format_out.encode('utf-8'))
    last_telemetry = format_out
    if (pathPlan.mode == "stop" and pathPlan.stopNotif):
        pathPlan.stopNotif = False
        modeAudio()


broker_address = "localhost"  # Broker address
port = 1883  # Broker port
# user = "yourUser"                    # Connection username
# password = "yourPassword"            # Connection password

client = mqtt.Client()  # create new instance
# client.username_pw_set(user, password=password)    # set username and password
client.on_connect = on_connect  # attach function to callback
client.on_message = on_message  # attach function to callback
client.reconnect_delay_set(min_delay=1, max_delay=30)

client.connect(broker_address, port=port)  # connect to broker

client.loop_start()
try:
    while True:
        grabVoice()  # Can test voice reception here before the MQTT/PSoC process starts
        time.sleep(WATCHDOG_INTERVAL)
        if (last_car_message_at is not None
                and time.monotonic() - last_car_message_at > CAR_MESSAGE_TIMEOUT
                and not stale_connection_reported):
            stale_connection_reported = True
            client.loop_stop()
            try:
                if time.monotonic() - last_car_message_at > CAR_MESSAGE_TIMEOUT:
                    print("No car location update for {:.0f} seconds; stopping the car and reconnecting MQTT".format(
                        CAR_MESSAGE_TIMEOUT), flush=True)
                    if last_telemetry is not None:
                        stop_telemetry = "mode: stop," + last_telemetry.split(",", 1)[1]
                        ser.write(stop_telemetry.encode('utf-8'))
                    try:
                        client.reconnect()
                    except Exception as e:
                        print("MQTT reconnect attempt failed: {}".format(e), flush=True)
                else:
                    stale_connection_reported = False
            finally:
                client.loop_start()
except KeyboardInterrupt:
    client.loop_stop()
    voice_sock.close()
