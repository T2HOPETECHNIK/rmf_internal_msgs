FROM python:3.10-alpine AS cgh_swisslog

RUN mkdir -p /root/cgh_swisslog/
RUN mkdir /mosquitto/
RUN mkdir /mosquitto/log/
RUN mkdir /mosquitto/data
RUN touch /mosquitto/log/mosquitto.log
RUN ["chmod", "777", "/mosquitto/log/mosquitto.log"]

COPY swisslog_mqtt_server.py /root/cgh_swisslog/

RUN apk update && apk add bash py3-pip mosquitto mosquitto-clients
SHELL ["bash", "-c"]

ADD requirements.txt /tmp/requirements.txt
RUN pip3 install --no-cache-dir -r /tmp/requirements.txt