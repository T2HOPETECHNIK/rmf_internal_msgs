#! /bin/bash
docker buildx build --platform linux/arm64 -t orio-door_beacon-cgh:latest -f Dockerfile ../ --load