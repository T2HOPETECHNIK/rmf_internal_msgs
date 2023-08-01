FROM python:3.10-alpine AS cgh_door

RUN mkdir -p /root/cgh_door/
COPY door_mqtt_server.py /root/cgh_door/
COPY entrypoint.sh /root/cgh_door/

RUN apk update && apk add bash py3-pip mosquitto mosquitto-clients libgpiod
SHELL ["bash", "-c"]

ADD requirements.txt /tmp/requirements.txt
RUN pip3 install --no-cache-dir -r /tmp/requirements.txt

RUN cd /root/cgh_door/
RUN ["chmod", "+x", "/root/cgh_door/entrypoint.sh"]

WORKDIR /root/cgh_door/
ENTRYPOINT ["/root/cgh_door/entrypoint.sh"]