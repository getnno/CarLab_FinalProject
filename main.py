from pathplanlite import purePursuitStep, dist
import numpy as np
import paho.mqtt.client as mqtt
import serial
import time
import json
from imu import yaw_setup, yaw_degrees

path = np.array([[5,5],[0,5],[0,1.5],[5,1.5]])
lookAheadDist = 1
segmentIndex = 0
heading = 0

resetDist = 3

# pyserial setup copied from Gemini
ser = serial.Serial("/dev/ttyACM0", 115200, timeout=1, write_timeout=30, rtscts=False, dsrdtr=False, xonxoff=False)
time.sleep(2)


def on_connect(client, userdata, flags, rc):
    global bno, segmentIndex
    print("Connected with result code " + str(rc))

    # Subscribing in on_connect() means that if we lose the connection and
    # reconnect then subscriptions will be renewed.
    client.subscribe([("dwm/node/+/uplink/location", 1)])
    print('waiting for enable signal from PSoC...')
    while (True):
        c = ser.read().decode('utf-8')
        if (c == 'r'):
            print("Starting path")
            segmentIndex = 0
            # IMU setup
            bno = yaw_setup()
            break
        else:
            print("Ignoring command: {}".format(c))


def on_message(client, userdata, message):
    # 1. Always check for a PSoC reset signal regardless of car position (section written by Gemini)
    if ser.in_waiting > 0:
        incoming = ser.read(ser.in_waiting).decode('utf-8', errors='replace')
        if 'r' in incoming:
            print("Resetting path to segment 0", flush=True)
            ser.write("MSG: Resetting path\n".encode('utf-8'))
            segmentIndex = 0
    # formatting code copied from Gemini
    print("got message on {}".format(message.topic), flush=True)
    
    try:
        raw_str = message.payload.decode('utf-8')
        data = json.loads(raw_str)
        # messages are loaded as dictionaries, then we can access.
        x = float(data['position']['x'])
        y = float(data['position']['y'])
        z = float(data['position']['z'])
        qual = data['position']['quality']
        if not (np.isfinite(x) and np.isfinite(y)):
            print("Ignoring message with non-finite coordinates: x={}, y={}".format(x, y), flush=True)
            return
        # if message.topic == 'ep_mqtt/topic2':
        #     with open('/home/pi/mqtt_update.txt', 'a+') as f:
        #         f.write("received topic2")
    except Exception as e:
        print("Error formatting: {}".format(e))
        ser.write("Error formatting: {}\n".format(e).encode('utf-8'))
        return
    node_id = message.topic.split('/')[2]
    currentPos = np.array([x, y], dtype = float)
    try:
        heading = yaw_degrees(bno.game_quaternion)
    except Exception as e:
        print("error with IMU: {}".format(e))
        return
    pt, angle, segIndex = purePursuitStep(path, currentPos, lookAheadDist, segmentIndex, heading)
    if (segIndex is not None):
        segmentIndex = segIndex
    if segmentIndex >= len(path) - 1 and dist(currentPos, path[-1]) < resetDist:
        print("Path finished, waiting for reset command...")
        if ser.in_waiting > 0:
            c = ser.read().decode('utf-8', errors='replace')
            if c == 'r':
                print("Resetting path")
                ser.write("Resetting path\n".encode('utf-8'))
                segmentIndex = 0
                return
            else:
                print("Ignoring command: {}".format(c))
    if segmentIndex >= len(path) - 1 and dist(currentPos, path[-1]) < resetDist:
        str = "Path finished, waiting for reset command..."
        print(str, flush=True)
        ser.write(str.encode('utf-8'))
    format_out = "node_id: {}, quality: {}, pos: ({}, {}, {}), pathPoint: ({}, {}), heading: {}, turn_angle: {}, segmentIndex: {};\n".format(node_id, qual, x, y, z, pt[0], pt[1], heading, angle, segmentIndex)
    print(format_out)
    ser.write(format_out.encode('utf-8'))


broker_address = "localhost"  # Broker address
port = 1883  # Broker port
# user = "yourUser"                    # Connection username
# password = "yourPassword"            # Connection password

client = mqtt.Client()  # create new instance
# client.username_pw_set(user, password=password)    # set username and password
client.on_connect = on_connect  # attach function to callback
client.on_message = on_message  # attach function to callback

client.connect(broker_address, port=port)  # connect to broker

client.loop_forever()
