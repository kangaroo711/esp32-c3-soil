ARG BUILD_FROM=python:3.12-slim
FROM ${BUILD_FROM}

RUN apt-get update \
    && apt-get install -y --no-install-recommends dbus libdbus-1-3 \
    && pip install --no-cache-dir bleak \
    && rm -rf /var/lib/apt/lists/*

COPY run.sh /run.sh
COPY soil_bridge.py /opt/soil_bridge.py
RUN chmod a+x /run.sh

CMD [ "/run.sh" ]
