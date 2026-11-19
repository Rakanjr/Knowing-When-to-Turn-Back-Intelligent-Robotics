FROM ubuntu:22.04

# Prevent interactive prompts during apt installations
ENV DEBIAN_FRONTEND=noninteractive

# 1. Install base utilities and Python
RUN apt-get update && apt-get install -y --no-install-recommends \
    software-properties-common \
    curl \
    wget \
    git \
    nano \
    sudo \
    build-essential \
    ca-certificates \
    python3 \
    python3-pip \
    python3-setuptools \
    && rm -rf /var/lib/apt/lists/*

# 2. Install Desktop GUI components, Mesa software rasterizer, and Web VNC (noVNC)
RUN apt-get update && apt-get install -y --no-install-recommends \
    xvfb \
    openbox \
    tint2 \
    xfce4-terminal \
    xterm \
    x11vnc \
    novnc \
    websockify \
    net-tools \
    mesa-utils \
    libgl1-mesa-dri \
    libgl1-mesa-glx \
    dbus-x11 \
    && ln -s /usr/share/novnc/vnc.html /usr/share/novnc/index.html \
    && rm -rf /var/lib/apt/lists/*

# 3. Install Webots R2025a from official Debian release
ARG WEBOTS_VERSION=R2025a
RUN wget -q "https://github.com/cyberbotics/webots/releases/download/${WEBOTS_VERSION}/webots_2025a_amd64.deb" \
    && apt-get update \
    && apt-get install -y --no-install-recommends ./webots_2025a_amd64.deb \
    && rm -f webots_2025a_amd64.deb \
    && rm -rf /var/lib/apt/lists/*

# 4. Install Python dependencies for the exploration project
RUN pip3 install --no-cache-dir numpy matplotlib

# 5. Create non-root developer user with UID 1000 and passwordless sudo
ARG USERNAME=developer
ARG USER_UID=1000
ARG USER_GID=1000

RUN groupadd --gid $USER_GID $USERNAME \
    && useradd --uid $USER_UID --gid $USER_GID -m $USERNAME -s /bin/bash \
    && echo "$USERNAME ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/$USERNAME \
    && chmod 0440 /etc/sudoers.d/$USERNAME

# 6. Set up workspace directory and cache permissions
WORKDIR /workspace
RUN chown -R $USERNAME:$USERNAME /workspace \
    && mkdir -p /home/$USERNAME/.cache \
    && chown -R $USERNAME:$USERNAME /home/$USERNAME/.cache

# 7. Copy entrypoint script
COPY entrypoint.sh /usr/local/bin/entrypoint.sh
RUN chmod +x /usr/local/bin/entrypoint.sh

# Webots, graphics, and runtime environment variables for Apple Silicon / Mesa LLVMpipe
ENV DISPLAY=:1
ENV LIBGL_ALWAYS_SOFTWARE=1
ENV GALLIUM_DRIVER=llvmpipe
ENV QT_X11_NO_MITSHM=1
ENV QTWEBENGINE_DISABLE_SANDBOX=1
ENV WEBOTS_DISABLE_SAVE_PERSPECTIVE_ON_CLOSE=1
ENV WEBOTS_HOME=/usr/local/webots
ENV PATH="/usr/local/webots:${PATH}"

USER $USERNAME

# Expose noVNC web port
EXPOSE 6080

ENTRYPOINT ["/usr/local/bin/entrypoint.sh"]

