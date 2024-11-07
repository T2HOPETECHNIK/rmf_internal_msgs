import os
import socket
import sys
import time 
import json

UDP_IP = "localhost"
UDP_PORT = 11300
FILE = "otsaw_format.json"

print("UDP target IP: %s" % UDP_IP)
print("UDP target port: %s" % UDP_PORT)

dir_path = os.path.dirname(os.path.realpath(__file__))
json_file_path = dir_path  +  '/' + FILE

with open(json_file_path, 'r') as file:
    json_string = file.read()
MESSAGE = json_string.encode("utf-8")
print(MESSAGE)

try:
    packet_count = 0
    # Listen for incoming datagrams
    while True:
        time.sleep(2)
        print("sending again")
        sock = socket.socket(socket.AF_INET, # Internet
                        socket.SOCK_DGRAM) # UDP
        sock.sendto(MESSAGE, (UDP_IP, UDP_PORT))

except KeyboardInterrupt:
    print("\nUDP server shutting down...")
    sys.exit(0)