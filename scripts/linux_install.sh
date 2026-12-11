#!/bin/bash

set -e

cd "$(dirname "$0")/.."

# Check Docker
docker compose version
docker info > /dev/null

# Check Git configuration
if [ ! -f "$HOME/.gitconfig" ]; then
    echo "Git configuration not found."
    exit 1
fi

# Check SSH agent
if [ ! -S "${SSH_AUTH_SOCK:-}" ]; then
    echo "SSH agent not available."
    exit 1
fi

# Generate local configuration
printf 'HOST_UID=%s\nHOST_GID=%s\n' \
    "$(id -u)" "$(id -g)" > .docker/.env

# Initialize submodules
git submodule update --init --recursive

# Build and start development container
cd .docker

unset HOST_UID HOST_GID

docker compose up -d --build