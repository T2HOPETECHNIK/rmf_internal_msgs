#! /usr/bin/env python3
import requests
import random
import json
import time

# List of JSON messages
json_messages = [
    {
        "MessageID": "CAD20170401124701976",
        "EventType": "EntityLocationUpdate",
        "EntityID": "WC0002",
        "EntityName": "Stretcher",
        "Date": "20170401144653",
        "LastLocID": "WardB",
        "LastLocName": "Ward B",
        "PreviousLocID": "WardA",
        "EntityCase": "",
        "EntityType": "ASSET",
        "EntitySubType": "EQ",
        "EntityTagID": "94F55013CCF",
        "ExtSystemID": "AAA",
        "MapID": "WardB",
        "X": "120",
        "Y": "110",
        "Z": "210",
    },
    {
        "MessageID": "CAD20170401124701977",
        "EventType": "EntityLocationUpdate",
        "EntityID": "WC0003",
        "EntityName": "Monitor",
        "Date": "20170401154653",
        "LastLocID": "WardC",
        "LastLocName": "Ward C",
        "PreviousLocID": "WardB",
        "EntityCase": "",
        "EntityType": "ASSET",
        "EntitySubType": "EQ",
        "EntityTagID": "94F55013CCD",
        "ExtSystemID": "AAA",
        "MapID": "WardC",
        "X": "130",
        "Y": "120",
        "Z": "220",
    },
    {
        "MessageID": "CAD20170401124701978",
        "EventType": "EntityLocationUpdate",
        "EntityID": "WC0004",
        "EntityName": "Infusion Pump",
        "Date": "20170401164653",
        "LastLocID": "WardD",
        "LastLocName": "Ward D",
        "PreviousLocID": "WardC",
        "EntityCase": "",
        "EntityType": "ASSET",
        "EntitySubType": "EQ",
        "EntityTagID": "94F55013CCE",
        "ExtSystemID": "AAA",
        "MapID": "WardD",
        "X": "140",
        "Y": "130",
        "Z": "230",
    },
    {
        "MessageID": "CAD20170401124701979",
        "EventType": "EntityLocationUpdate",
        "EntityID": "WC0005",
        "EntityName": "Bed",
        "Date": "20170401174653",
        "LastLocID": "WardE",
        "LastLocName": "Ward E",
        "PreviousLocID": "WardD",
        "EntityCase": "",
        "EntityType": "ASSET",
        "EntitySubType": "EQ",
        "EntityTagID": "94F55013CCF",
        "ExtSystemID": "AAA",
        "MapID": "WardE",
        "X": "150",
        "Y": "140",
        "Z": "240",
    },
    {
        "MessageID": "CAD20170401124701980",
        "EventType": "EntityLocationUpdate",
        "EntityID": "WC0006",
        "EntityName": "Ventilator",
        "Date": "20170401184653",
        "LastLocID": "WardF",
        "LastLocName": "Ward F",
        "PreviousLocID": "WardE",
        "EntityCase": "",
        "EntityType": "ASSET",
        "EntitySubType": "EQ",
        "EntityTagID": "94F55013CD0",
        "ExtSystemID": "AAA",
        "MapID": "WardF",
        "X": "160",
        "Y": "150",
        "Z": "250",
    },
    {
        "MessageID": "CAD20170401124701981",
        "EventType": "EntityLocationUpdate",
        "EntityID": "WC0007",
        "EntityName": "ECG Machine",
        "Date": "20170401194653",
        "LastLocID": "WardG",
        "LastLocName": "Ward G",
        "PreviousLocID": "WardF",
        "EntityCase": "",
        "EntityType": "ASSET",
        "EntitySubType": "EQ",
        "EntityTagID": "94F55013CD1",
        "ExtSystemID": "AAA",
        "MapID": "WardG",
        "X": "170",
        "Y": "160",
        "Z": "260",
    },
    {
        "MessageID": "CAD20170401124701982",
        "EventType": "EntityLocationUpdate",
        "EntityID": "WC0008",
        "EntityName": "Defibrillator",
        "Date": "20170401204653",
        "LastLocID": "WardH",
        "LastLocName": "Ward H",
        "PreviousLocID": "WardG",
        "EntityCase": "",
        "EntityType": "ASSET",
        "EntitySubType": "EQ",
        "EntityTagID": "94F55013CD2",
        "ExtSystemID": "AAA",
        "MapID": "WardH",
        "X": "180",
        "Y": "170",
        "Z": "270",
    },
    {
        "MessageID": "CAD20170401124701983",
        "EventType": "EntityLocationUpdate",
        "EntityID": "WC0009",
        "EntityName": "Syringe Pump",
        "Date": "20170401214653",
        "LastLocID": "WardI",
        "LastLocName": "Ward I",
        "PreviousLocID": "WardH",
        "EntityCase": "",
        "EntityType": "ASSET",
        "EntitySubType": "EQ",
        "EntityTagID": "94F55013CD3",
        "ExtSystemID": "AAA",
        "MapID": "WardI",
        "X": "190",
        "Y": "180",
        "Z": "280",
    },
    {
        "MessageID": "CAD20170401124701984",
        "EventType": "EntityLocationUpdate",
        "EntityID": "WC0010",
        "EntityName": "Patient Bed",
        "Date": "20170401224653",
        "LastLocID": "WardJ",
        "LastLocName": "Ward J",
        "PreviousLocID": "WardI",
        "EntityCase": "",
        "EntityType": "ASSET",
        "EntitySubType": "EQ",
        "EntityTagID": "94F55013CD4",
        "ExtSystemID": "AAA",
        "MapID": "WardJ",
        "X": "200",
        "Y": "190",
        "Z": "290",
    },
    {
        "MessageID": "CAD20170401124701985",
        "EventType": "EntityLocationUpdate",
        "EntityID": "WC0011",
        "EntityName": "Infant Incubator",
        "Date": "20170401234653",
        "LastLocID": "WardK",
        "LastLocName": "Ward K",
        "PreviousLocID": "WardJ",
        "EntityCase": "",
        "EntityType": "ASSET",
        "EntitySubType": "EQ",
        "EntityTagID": "94F55013CD5",
        "ExtSystemID": "AAA",
        # MapID field is missing
        "X": "210",
        "Y": "200",
        "Z": "300",
    },
]


def create_message():
    x = random.uniform(300.0, 2000.0)
    y = random.uniform(300.0, 2000.0)
    z = 2.0
    print(x, y)

    message = random.choice(json_messages)
    message["X"] = x
    message["Y"] = y
    message["Z"] = z

    return message


# URL to send the POST request to
URL = "http://localhost:5000/cadi_rtls"
HEADERS = {"Content-Type": "application/json"}

while True:
    msg = create_message()
    json_data = json.dumps(msg).encode("utf-8")
    response = requests.post(URL, data=json_data, headers=HEADERS)

    # Print response status
    print(f"Sent: {msg['MessageID']} | Response Status: {response.status_code} | Response Text: {response.text}")
    time.sleep(2.0)
