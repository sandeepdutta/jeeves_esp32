# Workspace is mounted at /workspaces and ~/.claude is shared with the host, so Claude Code
# conversations are shared (~/.claude/projects/-workspaces links to this project's history).
docker run -it --rm --volume="/etc/timezone:/etc/timezone:ro" \
  --user admin --hostname "$(hostname)" \
  -v "$(pwd)":/workspaces --workdir /workspaces \
  -v "$HOME/.claude":/home/admin/.claude \
  -v /dev:/dev --privileged \
  esp32-idf:latest /bin/bash
