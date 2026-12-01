docker build -t esp32-idf:latest --build-arg USER_UID=$(id -u) --build-arg USER_GID=$(id -g) -f Dockerfile .
