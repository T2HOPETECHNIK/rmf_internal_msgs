FROM python:3.10-alpine AS cgh_beacon

RUN mkdir -p /root/cgh_beacon/
COPY beacon_mqtt_server.py /root/cgh_beacon/
COPY entrypoint.sh /root/cgh_beacon/

RUN apk update && apk add bash py3-pip mosquitto mosquitto-clients libgpiod
SHELL ["bash", "-c"]

ADD requirements.txt /tmp/requirements.txt
RUN pip3 install --no-cache-dir -r /tmp/requirements.txt

RUN cd /root/cgh_beacon/
RUN ["chmod", "+x", "/root/cgh_beacon/entrypoint.sh"]

WORKDIR /root/cgh_beacon/
ENTRYPOINT ["/root/cgh_beacon/entrypoint.sh"]