#!/usr/bin/env bash
set -euo pipefail

QGC_HOST="${QGC_HOST:-host.docker.internal}"
QGC_PORT="${QGC_PORT:-14550}"
SITL_HOME="${SITL_HOME:-25.033964,121.564468,10,0}"

# Resolve QGC_HOST to an IPv4 address because mavlink-routerd expects numeric IPs
QGC_IP="$(python3 -c "import socket, sys; print(socket.gethostbyname(sys.argv[1]))" "$QGC_HOST" 2>/dev/null || echo "$QGC_HOST")"

echo "[entrypoint] SITL_HOME = ${SITL_HOME}"
echo "[entrypoint] QGC target = ${QGC_HOST} -> ${QGC_IP}:${QGC_PORT}"

mkdir -p /etc/mavlink-router /tmp/sitl

cat > /etc/mavlink-router/main.conf <<EOF
[General]
TcpServerPort = 5790
ReportStats = false
MavlinkDialect = ardupilotmega

[TcpEndpoint sitl]
Address = 127.0.0.1
Port = 5760
RetryTimeout = 2

[UdpEndpoint qgc]
Mode = Normal
Address = ${QGC_IP}
Port = ${QGC_PORT}

[UdpEndpoint api]
Mode = Normal
Address = 127.0.0.1
Port = 14540
EOF

echo "[entrypoint] Generated /etc/mavlink-router/main.conf:"
cat /etc/mavlink-router/main.conf

exec /usr/bin/supervisord -c /app/config/supervisord.conf
