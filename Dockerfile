# =============================================================================
# Stage 1: Build ArduPilot SITL (arducopter) natively for host arch (arm64/amd64)
# =============================================================================
FROM ubuntu:22.04 AS ardupilot-builder

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates \
    g++ \
    gcc \
    git \
    make \
    pkg-config \
    python3 \
    python3-dev \
    python3-empy \
    python3-future \
    python3-pexpect \
    python3-pip \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /src

RUN git clone --depth 1 --branch Copter-4.5.7 --recurse-submodules --shallow-submodules \
    https://github.com/ArduPilot/ardupilot.git

WORKDIR /src/ardupilot

RUN ./waf configure --board sitl && ./waf copter

# =============================================================================
# Stage 2: Build mavlink-router (mavlink-routerd) natively
# =============================================================================
FROM ubuntu:22.04 AS router-builder

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates \
    g++ \
    gcc \
    git \
    meson \
    ninja-build \
    pkg-config \
    python3 \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /src

RUN git clone --depth 1 --recurse-submodules --shallow-submodules \
    https://github.com/mavlink-router/mavlink-router.git

WORKDIR /src/mavlink-router

RUN meson setup build --prefix=/usr/local -Dsystemdsystemunitdir='' \
    && ninja -C build \
    && ninja -C build install

# =============================================================================
# Stage 3: Runtime image (ArduPilot SITL + mavlink-routerd + FastAPI)
# =============================================================================
FROM ubuntu:22.04 AS runtime

ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONUNBUFFERED=1 \
    QGC_HOST=host.docker.internal \
    QGC_PORT=14550 \
    SITL_HOME=25.033964,121.564468,10,0

RUN apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates \
    curl \
    libstdc++6 \
    python3 \
    python3-pip \
    supervisor \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /app

# Copy compiled binaries and official ArduPilot default copter parameters
COPY --from=ardupilot-builder /src/ardupilot/build/sitl/bin/arducopter /usr/local/bin/arducopter
COPY --from=ardupilot-builder /src/ardupilot/Tools/autotest/default_params/copter.parm /app/config/copter.parm
COPY --from=router-builder /usr/local/bin/mavlink-routerd /usr/local/bin/mavlink-routerd

# Install Python dependencies for FastAPI + pymavlink
COPY app/requirements.txt /app/app/requirements.txt
RUN pip3 install --no-cache-dir -r /app/app/requirements.txt

# Copy configuration, scripts, and FastAPI application
COPY config/ /app/config/
COPY scripts/entrypoint.sh /app/scripts/entrypoint.sh
COPY app/ /app/app/

RUN chmod +x /app/scripts/entrypoint.sh && mkdir -p /etc/mavlink-router /tmp/sitl

EXPOSE 8000 5790

ENTRYPOINT ["/app/scripts/entrypoint.sh"]
