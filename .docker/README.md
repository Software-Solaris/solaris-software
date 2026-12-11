# Solaris Development Environment

This guide assumes that the initial installation described in the [main README](../README.md) has been completed.

On Linux, use your normal host terminal. On Windows, start Docker Desktop and open Ubuntu 24.04 (WSL 2). Work from the repository inside WSL, not the initial Windows clone.

## Windows: before opening the environment

From Ubuntu:

```bash
cd ~/solaris-software
export SSH_AUTH_SOCK="$HOME/.ssh/solaris-agent.sock"
ssh-add -l
```

If the agent has no identities (for example, after a WSL restart), reload the key:

```bash
ssh-add ~/.ssh/solaris_ed25519
```

If the agent is unavailable, start it with `systemctl --user start solaris-ssh-agent.service` and retry. If SSH works in WSL but not inside a previously created container, recreate the container using `docker compose up -d --force-recreate` from `.docker`.

Windows support is currently experimental.

## Using VS Code (optional)

Install the **Dev Containers** extension and open the repository in VS Code. Windows users also need the **WSL** extension; open the repository by running `code .` from its root in Ubuntu after preparing SSH as described above.

Press `Ctrl+Shift+P` to access the following commands:

| Action | Command |
| --- | --- |
| Open the development environment | `Dev Containers: Reopen in Container` |
| Rebuild the development environment | `Dev Containers: Rebuild Container` |
| Return to the host environment | `Dev Containers: Reopen Folder Locally` |

Closing VS Code or reopening the folder locally does not stop the container. To stop or remove it, use the commands below from the host terminal (Ubuntu on Windows).

## Using Docker Compose

Dev Containers and VS Code are not required. Run the following commands from a terminal on your host, starting at the repository root:

```bash
cd .docker
```

### Open the development environment

```bash
docker compose up -d
docker compose exec solaris-development bash
```

### Rebuild the development environment

Run this after changes to the Dockerfile or its dependencies:

```bash
docker compose up -d --build
docker compose exec solaris-development bash
```

### Exit the container terminal

```bash
exit
```

The container remains running in the background.

### Stop the development environment

```bash
docker compose stop
```

### Remove the development container and its network

```bash
docker compose down
```

This preserves the repository, Docker image and build cache. To work again, follow the opening instructions above.