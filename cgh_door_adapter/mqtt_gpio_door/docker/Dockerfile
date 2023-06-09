FROM python:3.10-alpine

RUN mkdir -p /root/cgh_door/configs/
COPY mqtt_gpio_door /root/cgh_door/mqtt_gpio_door

RUN apk update && apk add bash py3-pip mosquitto mosquitto-clients libgpiod
SHELL ["bash", "-c"]

ADD requirements.txt /tmp/requirements.txt
RUN pip3 install --no-cache-dir -r /tmp/requirements.txt

RUN cd /root/cgh_door/
RUN ["chmod", "+x", "/root/cgh_door/mqtt_gpio_door/entrypoint.sh"]

WORKDIR /root/cgh_door/mqtt_gpio_door/
ENTRYPOINT ["/root/cgh_door/mqtt_gpio_door/entrypoint.sh"]