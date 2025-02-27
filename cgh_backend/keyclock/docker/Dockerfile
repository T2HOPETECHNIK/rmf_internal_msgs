FROM python:3.10-alpine AS cgh_keycloak_apps

RUN mkdir -p /root/cgh_keycloak_apps/
RUN mkdir -p /root/cgh_keycloak_apps/config
COPY delete_inactive_user.py /root/cgh_keycloak_apps/
RUN cd /root/cgh_keycloak_apps/
RUN ls
RUN apk update && apk add bash py3-pip
SHELL ["bash", "-c"]

ADD requirements.txt /tmp/requirements.txt
RUN pip3 install --no-cache-dir -r /tmp/requirements.txt

WORKDIR /root/cgh_keycloak_apps/