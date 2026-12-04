#!/usr/bin/env bash
set -e

# Clean up any leftover X lock files from previous runs
sudo rm -f /tmp/.X1-lock /tmp/.X11-unix/X1

# Set XDG runtime directory
mkdir -p /tmp/runtime-developer && chmod 700 /tmp/runtime-developer
export XDG_RUNTIME_DIR=/tmp/runtime-developer

# 1. Start Virtual Framebuffer X Server (1920x1080, 24-bit color)
echo "Starting Xvfb on display :1..."
Xvfb :1 -screen 0 1920x1080x24 -ac +extension GLX +render -noreset &
XVFB_PID=$!
sleep 1

export DISPLAY=:1

# 2. Start Openbox Window Manager & Taskbar
echo "Starting Openbox window manager..."
openbox &
sleep 1

# Start desktop panel if available
if command -v tint2 >/dev/null 2>&1; then
    tint2 &
fi

# 3. Start VNC server (x11vnc) on port 5900 without password
echo "Starting x11vnc..."
x11vnc -display :1 -nopw -listen 0.0.0.0 -forever -shared -bg -quiet

# 4. Start noVNC WebSocket proxy on port 6080
echo "Starting noVNC web proxy on port 6080..."
websockify --web /usr/share/novnc 6080 localhost:5900 &
WEBSOCKIFY_PID=$!

echo "================================================================="
echo " Webots R2025a Web Desktop Ready!"
echo " Open your browser at: http://localhost:6080"
echo " (or http://localhost:6080/vnc.html)"
echo " Inside the terminal, run:"
echo "   webots worlds/test_office.wbt"
echo "================================================================="

# If an interactive or custom command is provided, execute it.
# Otherwise, launch an interactive terminal inside the desktop session and keep container alive.
if [ $# -gt 0 ]; then
    exec "$@"
else
    # Launch an initial terminal window inside the desktop session
    if command -v xfce4-terminal >/dev/null 2>&1; then
        xfce4-terminal --working-directory=/workspace --geometry=120x35+50+50 --title="Webots Simulation Terminal" &
    elif command -v xterm >/dev/null 2>&1; then
        xterm -geometry 120x35+50+50 -T "Webots Simulation Terminal" &
    fi
    # Keep container alive by waiting on the web server process
    wait $WEBSOCKIFY_PID
fi

