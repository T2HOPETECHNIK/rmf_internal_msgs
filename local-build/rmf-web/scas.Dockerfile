FROM ubuntu:22.04

RUN apt update && apt install -y python3 git curl
RUN curl -sSL https://install.python-poetry.org | python3 -
ENV PATH=/root/.local/bin:$PATH

COPY local-build/rmf-web/rmf-web-src/smart_cart_api_server/ /build

RUN cd /build && poetry build -fwheel

FROM ubuntu:22.04

RUN apt update && apt install -y python3 python3-pip git \
  # additional tools for degugging
  vim
COPY --from=0 /build/dist/ /dist
RUN pip3 install /dist/*

ENTRYPOINT ["smart_cart_api_server"]