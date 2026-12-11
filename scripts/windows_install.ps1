# Solaris Windows installer. Run in PowerShell as your normal Windows user.
# Prerequisites: Ubuntu 24.04 on WSL 2 and Docker Desktop with WSL integration.
[CmdletBinding()]
param([string]$Branch = '')

$ErrorActionPreference = 'Stop'
$Distribution = 'Ubuntu-24.04'

if (-not (Get-Command wsl.exe -ErrorAction SilentlyContinue)) {
    throw 'Install WSL 2 and Ubuntu 24.04 first (see the README).'
}

# Use the current branch if run from a Windows Git checkout.
$head = Join-Path $PSScriptRoot '..\..\.git\HEAD'
if (-not $Branch -and (Test-Path -LiteralPath $head -PathType Leaf)) {
    $ref = (Get-Content -LiteralPath $head -Raw).Trim()
    if ($ref -match '^ref: refs/heads/(.+)$') { $Branch = $Matches[1] }
}

# All Linux-specific setup is embedded here; no second installer is needed.
$setup = @'
#!/bin/bash
set -euo pipefail

fail() { printf '\n[ERROR] %s\n' "$*" >&2; exit 1; }

BRANCH=${1:-}
REPO=git@github.com:Software-Solaris/solaris-software.git
SPP=git@github.com:Software-Solaris/solaris-packet-protocol.git
ROOT="$HOME/solaris-software"
KEY="$HOME/.ssh/solaris_ed25519"
SOCKET="$HOME/.ssh/solaris-agent.sock"

# Check the host environment before making changes.
[[ $(id -u) != 0 ]] || fail 'Open Ubuntu once and create a regular Linux user.'
[[ "$HOME" != /mnt/* ]] || fail 'Use an Ubuntu home directory, not a Windows drive.'
grep -qi 'microsoft-standard' /proc/sys/kernel/osrelease || fail 'WSL 2 is required.'
command -v docker >/dev/null || fail 'Enable Ubuntu 24.04 in Docker Desktop > Settings > Resources > WSL Integration.'
docker compose version
docker info >/dev/null || fail 'Start Docker Desktop and enable WSL integration.'
[[ $(docker info --format '{{.OSType}}') == linux ]] || fail 'Docker must use Linux containers.'
[[ -f /etc/localtime ]] || fail 'Ubuntu /etc/localtime is missing.'

# Install Git and SSH only if needed.
if ! command -v git >/dev/null || ! command -v ssh-agent >/dev/null; then
    sudo apt-get update
    sudo apt-get install -y git openssh-client ca-certificates
fi

# Preserve existing Git settings. The common installer mounts ~/.gitconfig.
touch "$HOME/.gitconfig"
for field in name email; do
    if [[ -z $(git config --file "$HOME/.gitconfig" --get "user.$field" || true) ]]; then
        value=$(git config --global --get "user.$field" || true)
        if [[ -z "$value" ]]; then
            read -r -p "Git $field: " value
        fi
        [[ -n "$value" ]] || fail "Git $field cannot be empty."
        git config --file "$HOME/.gitconfig" "user.$field" "$value"
    fi
done

# Use a dedicated WSL key; never copy private keys into the container.
mkdir -p "$HOME/.ssh"
chmod 700 "$HOME/.ssh"
if [[ ! -f "$KEY" ]]; then
    ssh-keygen -t ed25519 -C "$(git config --file "$HOME/.gitconfig" --get user.email) (Solaris WSL)" -f "$KEY"
fi
[[ -f "$KEY.pub" ]] || fail "Missing public key: $KEY.pub"

# Keep a stable SSH socket across terminal sessions. The user service starts
# automatically in WSL; after a restart the key must be unlocked again.
systemctl --user show-environment >/dev/null 2>&1 || fail 'Open Ubuntu normally with systemd enabled and retry.'
mkdir -p "$HOME/.config/systemd/user"
unit="$HOME/.config/systemd/user/solaris-ssh-agent.service"
if [[ ! -f "$unit" ]]; then
    cat > "$unit" <<'UNIT'
[Unit]
Description=Solaris SSH agent

[Service]
ExecStartPre=/usr/bin/rm -f %h/.ssh/solaris-agent.sock
ExecStart=/usr/bin/ssh-agent -D -a %h/.ssh/solaris-agent.sock
Restart=on-failure

[Install]
WantedBy=default.target
UNIT
fi
systemctl --user daemon-reload
systemctl --user enable --now solaris-ssh-agent.service
export SSH_AUTH_SOCK="$SOCKET"
for ((i=0; i<30; i++)); do
    [[ -S "$SOCKET" ]] && break
    sleep 0.2
done
[[ -S "$SOCKET" ]] || fail 'The Solaris SSH agent did not start.'
fingerprint=$(ssh-keygen -lf "$KEY.pub" | awk '{print $2}')
if ! ssh-add -l | grep -F "$fingerprint" >/dev/null; then
    ssh-add "$KEY"
fi

printf '\nVerify any GitHub SSH host fingerprint at:\n%s\n' \
    'https://docs.github.com/en/authentication/keeping-your-account-and-data-secure/githubs-ssh-key-fingerprints'
check_access() {
    git ls-remote "$REPO" HEAD >/dev/null && git ls-remote "$SPP" HEAD >/dev/null
}
if ! check_access; then
    printf '\nAdd this PUBLIC key to https://github.com/settings/keys:\n\n'
    cat "$KEY.pub"
    read -r -p 'Press Enter after adding the key and checking repository permissions: ' _
    check_access || fail 'GitHub access failed. Check your SSH key and access to both repositories.'
fi

# Clone in WSL, not on the Windows filesystem. Never overwrite an existing checkout.
if [[ ! -e "$ROOT" ]]; then
    args=(clone)
    [[ -z "$BRANCH" ]] || args+=(--branch "$BRANCH")
    git "${args[@]}" "$REPO" "$ROOT"
else
    [[ -d "$ROOT/.git" ]] || fail "$ROOT already exists and is not a Git checkout."
    [[ $(git -C "$ROOT" remote get-url origin) == "$REPO" ]] || fail 'Existing checkout has a different origin.'
    [[ -z "$BRANCH" || $(git -C "$ROOT" branch --show-current) == "$BRANCH" ]] || fail 'Existing checkout is on another branch. Switch branches manually.'
fi
cd "$ROOT"
[[ -f scripts/linux/install.sh ]] || fail 'Update the WSL checkout to a branch containing scripts/linux/install.sh.'

# Reuse the common installation and persist the WSL agent socket for Compose.
[[ "$SOCKET" != *"'"* ]] || fail 'Apostrophes in the Linux home path are not supported.'
bash scripts/linux/install.sh
printf "SSH_AUTH_SOCK='%s'\n" "$SOCKET" >> .docker/.env

# Validate the actual container. Refresh a stale socket mount if necessary.
cd .docker
if ! docker compose exec -T solaris-development ssh-add -l >/dev/null 2>&1; then
    docker compose up -d --force-recreate
fi
docker compose exec -T solaris-development ssh-add -l | grep -F "$fingerprint" >/dev/null || fail 'Docker could not access the WSL SSH agent. Check Docker Desktop integration.'
docker compose exec solaris-development git ls-remote "$REPO" HEAD
docker compose exec solaris-development git ls-remote "$SPP" HEAD
docker compose exec -T solaris-development arm-none-eabi-gcc --version
docker compose exec -T solaris-development cmake --version
docker compose exec -T solaris-development test -f /solaris-software/firmware/pico-sdk/pico_sdk_init.cmake

printf '\n[OK] Solaris is ready. Open Ubuntu and run: cd ~/solaris-software\n'
printf 'Follow .docker/README.md for daily use.\n'
'@

# A temporary LF/UTF-8 script avoids PowerShell quoting and CRLF issues.
# It is removed even if WSL setup fails.
$temp = [System.IO.Path]::GetTempFileName()
try {
    [System.IO.File]::WriteAllText($temp, $setup.Replace("`r`n", "`n") + "`n", [System.Text.UTF8Encoding]::new($false))
    $linuxPath = & wsl.exe -d $Distribution --exec wslpath -a -u $temp
    if ($LASTEXITCODE -ne 0 -or -not $linuxPath) {
        throw 'Cannot access Ubuntu 24.04. Finish WSL setup and retry.'
    }
    $linuxPath = ([string]$linuxPath).Trim()
    if ($Branch) {
        & wsl.exe -d $Distribution --cd '~' --exec bash $linuxPath $Branch
    } else {
        & wsl.exe -d $Distribution --cd '~' --exec bash $linuxPath
    }
    if ($LASTEXITCODE -ne 0) { throw 'Solaris setup failed. Resolve the error above and retry.' }
} finally {
    Remove-Item -LiteralPath $temp -Force -ErrorAction SilentlyContinue
}