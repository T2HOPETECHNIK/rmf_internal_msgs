FROM python:3.10-alpine

RUN mkdir -p /root/cgh_beacon/configs/
COPY mqtt_gpio_beacon /root/cgh_beacon/mqtt_gpio_beacon

RUN apk update && apk add bash py3-pip mosquitto mosquitto-clients libgpiod
SHELL ["bash", "-c"]

ADD requirements.txt /tmp/requirements.txt
RUN pip3 install --no-cache-dir -r /tmp/requirements.txt

RUN cd /root/cgh_beacon/
RUN ["chmod", "+x", "/root/cgh_beacon/mqtt_gpio_beacon/entrypoint.sh"]

WORKDIR /root/cgh_beacon/mqtt_gpio_beacon/
ENTRYPOINT ["/root/cgh_beacon/mqtt_gpio_beacon/entrypoint.sh"]