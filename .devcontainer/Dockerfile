FROM espressif/idf:v6.1
RUN /opt/esp/python_env/idf6.1_py3.12_env/bin/pip3 install catkin_pkg lark-parser colcon-common-extensions empy==3.3.4 
RUN apt update &&\
    apt install -y udev
RUN echo "source /opt/esp/idf/export.sh" >> ~/.bashrc

# Non-root "admin" user with the host user's uid/gid so files shared with the host
# stay host-owned. The base image already has "ubuntu" (uid 1000), so rename it.
ARG USERNAME=admin
ARG USER_UID=1000
ARG USER_GID=1000
RUN groupmod -n ${USERNAME} -g ${USER_GID} ubuntu && \
    usermod -l ${USERNAME} -u ${USER_UID} -g ${USER_GID} -d /home/${USERNAME} -m ubuntu && \
    usermod -aG dialout,plugdev ${USERNAME} && \
    echo "source /opt/esp/idf/export.sh" >> /home/${USERNAME}/.bashrc
