FROM python:3.10-alpine as base

# Builder
FROM base as builder
RUN mkdir -p /orio
WORKDIR /orio

RUN cd $WORKDIR

COPY beacon_mqtt_server.py .
COPY door_mqtt_server.py .
COPY requirements.txt .

RUN apk update && apk add py3-pip libgpiod
RUN pip wheel --no-cache-dir --no-deps --wheel-dir /orio/wheels -r requirements.txt

# Trimmed deployment
FROM base

RUN mkdir -p /orio
COPY --from=builder /orio/wheels /orio/wheels
COPY --from=builder /orio/requirements.txt /orio
COPY beacon_mqtt_server.py /orio/beacon_mqtt_server.py
COPY door_mqtt_server.py /orio/door_mqtt_server.py
COPY docker/multiapp_image.sh .

RUN pip install --no-cache /orio/wheels/*

# Required
RUN apk add mosquitto

# Optional
RUN apk add bash mosquitto-clients curl

ENTRYPOINT ["/multiapp_image.sh"]