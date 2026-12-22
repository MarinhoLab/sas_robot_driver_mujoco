# The display of docker/compose.macos.yaml: an X server without a screen (Xvnc), shown in the web browser of the host
# (noVNC). The drivers draw their windows on it with the software OpenGL of Mesa.
FROM ubuntu:24.04

RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        novnc \
        openbox \
        tigervnc-standalone-server \
        websockify && \
    apt-get clean && \
    rm -rf /var/lib/apt/lists/*

COPY start_display.sh /usr/local/bin/start_display.sh

EXPOSE 6080
CMD ["bash", "/usr/local/bin/start_display.sh"]
