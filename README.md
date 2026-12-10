# Solaris

Open-source embedded software for amateur rocketry, developed by **Solaris (UVigo Aerotech)**.

Solaris Software provides reusable sensor drivers and a software architecture built around the
**Solaris Packet Protocol (SPP)**, designed so that teams without the time or resources
to build their own stack can get flying faster.

---

## Documentation

| Document | Contents |
|---|---|
| [Software Architecture](docs/software-architecture.md) | Repo structure, firmware layers (HAL / SPP), components |
| [System Architecture](docs/system-architecture.md) | Remote development setup: WireGuard VPN, VPS, VS Code |
| [Development Environment](.docker/README.md) | Opening, rebuilding and managing the Docker environment |
| [Website](website/README.md) | How the project website is hosted and updated |

---

## Quick start

### Step 0 — Install Linux

Windows users, don't panic. WSL counts. Your precious Windows installation may live another day.

The development environment runs in Docker. VS Code is optional, and no embedded toolchain needs to be installed on the host.

### Linux

#### 1. Install the prerequisites

Install Git and the OpenSSH client if you do not already have them:

| OS | Command |
|---|---|
| Ubuntu / Debian | `sudo apt install git openssh-client` |
| Fedora | `sudo dnf install git openssh-clients` |
| Arch | `sudo pacman -S git openssh` |

Install [Docker Engine](https://docs.docker.com/engine/install/) with the Docker Compose plugin. Follow the [Linux post-installation instructions](https://docs.docker.com/engine/install/linux-postinstall/) to enable Docker access without `sudo` (the `docker` group grants root-level privileges).

Verify that Docker is running and accessible from your normal user account:

```bash
docker info
docker compose version
```

#### 2. Configure Git and SSH

If not already configured, set your Git identity:

```bash
git config --global user.name "Your Name"
git config --global user.email "your.email@example.com"
```

The installer requires a `~/.gitconfig` file and a working SSH agent. If you already have a GitHub SSH key and agent configured, reuse them and skip the key-generation step.

Otherwise, follow [GitHub's SSH key setup guide](https://docs.github.com/en/authentication/connecting-to-github-with-ssh/generating-a-new-ssh-key-and-adding-it-to-the-ssh-agent). For a new key, the usual commands are:

```bash
ssh-keygen -t ed25519 -C "your.email@example.com"
```

Do not overwrite an existing key. If no SSH agent is available, start one with:

```bash
eval "$(ssh-agent -s)"
```

Load your key (adjust the path if you use a different key):

```bash
ssh-add ~/.ssh/id_ed25519
```

Add the **public** key to [your GitHub account](https://github.com/settings/keys) if it is not already registered. Verify GitHub's [SSH host fingerprint](https://docs.github.com/en/authentication/keeping-your-account-and-data-secure/githubs-ssh-key-fingerprints) before accepting an unfamiliar host key.

```bash
ssh -T git@github.com
```

A successful authentication message is expected; GitHub does not provide shell access. Make sure your account can access both the Solaris Software and SPP repositories.

#### 3. Clone and install

```bash
git clone -b dev/migration-RP2350B git@github.com:Software-Solaris/solaris-software.git
cd solaris-software
./scripts/linux/install.sh
```

Run the installer as your normal user, **without `sudo`**. It generates the local Docker configuration, downloads the required submodules (including Pico SDK and SPP), and builds and starts the development container.

### Windows

> **Experimental:** Windows installation is pending validation on a Windows machine.

#### 1. Install the prerequisites

- Install [Git for Windows](https://git-scm.com/download/win), or run `winget install --id Git.Git -e` in PowerShell and open a new terminal.
- Install [WSL 2](https://learn.microsoft.com/en-us/windows/wsl/install) with Ubuntu 24.04. From PowerShell **as Administrator**, run:

  ```powershell
  wsl --install -d Ubuntu-24.04
  ```

  Restart Windows if requested. Open Ubuntu once and create your Linux username and password. Use a regular Linux user, not root. Verify that Ubuntu uses WSL version 2 with `wsl -l -v` in PowerShell.
- Install and start [Docker Desktop](https://docs.docker.com/desktop/setup/install/windows-install/). Use Linux containers and the WSL 2 backend. In **Settings > Resources > WSL Integration**, enable Ubuntu 24.04 and apply the changes. See the [Docker WSL integration guide](https://docs.docker.com/desktop/features/wsl/).

#### 2. Clone and run the installer

Open PowerShell as your **normal Windows user**. Clone the repository to obtain the installer:

```powershell
git clone -b dev/migration-RP2350B https://github.com/Software-Solaris/solaris-software.git
cd solaris-software
Set-ExecutionPolicy -Scope Process -ExecutionPolicy Bypass
.\scripts\windows\install.ps1
```

The installer prepares Git and SSH inside Ubuntu, guides you through registering a public key with GitHub if needed, and clones the working repository into `~/solaris-software` inside WSL. It then runs the common Linux installer and checks the development environment.

Follow the prompts, including any requests for your Ubuntu password, Git identity or SSH key passphrase. You may need to request access to the repositories from the Solaris team.

#### 3. Find your working repository

Once installation succeeds, open Ubuntu (WSL), not PowerShell, and run:

```bash
cd ~/solaris-software
```

**This is your working copy.** The initial Windows clone is only used to launch the installer. Keep development files inside WSL rather than the Windows filesystem.

### Start developing

After installation, follow the [Development Environment guide](.docker/README.md) to open, rebuild, stop or remove the container.

You can use Docker Compose directly or, if you use VS Code, the optional Dev Containers extension. Windows users should follow the WSL instructions in that guide.

---

## Build

> 🚧 **Under construction** — the build system is being migrated to RP2350B and Pico SDK. Build instructions will be added once the new toolchain and firmware configuration are validated.

## Flash and debug

> 🚧 **Under construction** — flashing, serial monitoring and debugging procedures are being adapted to the new platform.

For remote development infrastructure, see [System Architecture](docs/system-architecture.md). Parts of the existing architecture documentation still describe V2 and will be updated during the migration.

---

## Versions

| Version | Status | Description |
|---|---|---|
| `solaris-v0.1` | Legacy | BMP390 barometer — standalone ESP-IDF driver |
| `solaris-v0.2` | Legacy | ICM20948 IMU — standalone ESP-IDF driver |
| `solaris-v1` | Superseded | Combined sensors + SPP v2 bare-metal superloop |
| `solaris-v2` | Released | Modular FSM, improved PUBSUB, expanded HAL and new services |
| `solaris-v3` | **In development** | Migration to RP2350B and Pico SDK |

The current firmware is maintained in `firmware/`.

---

### Checkout a specific release tag

Solaris uses git submodules. A tag in the main repository stores the exact commit of each
submodule that was used when that tag was created.

To checkout a tagged version of Solaris and make sure all submodules are also placed at
the correct commits, run:

```bash
git fetch --tags
git checkout <tag-name>
git submodule update --init --recursive
```

Do not manually checkout branches inside the submodules unless you are developing them.
For a released tag, the submodules should remain at the commits recorded by the main
repository.

To verify the submodule state:

```bash
git submodule status
```

The commit shown for each submodule is the one associated with the checked-out tag of the
main repository.

## Collaboration

Contributions, ideas and improvements are welcome.
Fork the repository, make your changes on a branch, and open a pull request against `main`.

## License

**Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International (CC BY-NC-SA 4.0)** — key points:

- Free to share and adapt for personal, educational and amateur rocketry use.
- **Commercial use is not permitted.**
- **Attribution** to Team Solaris — UVigo Aerotech is required.
- Any adaptations must be shared under the same license (ShareAlike).

See [LICENSE.md](LICENSE.md) for the full terms.