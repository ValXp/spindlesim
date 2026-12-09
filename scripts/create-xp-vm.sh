#!/usr/bin/env bash
set -euo pipefail

if [ "$#" -lt 1 ]; then
  echo "Usage: $0 <vm-name> [windows-xp-iso-path] [iscsi-iqn] [iscsi-port]"
  echo "Example: $0 \"Windows XP Retro\" ./winxp.iso"
  exit 1
fi

VM_NAME="$1"
ISO_PATH="${2:-}"
TARGET_IQN="${3:-iqn.2000-01.local.spindlesim:hdd0}"
ISCSI_PORT="${4:-3260}"

if ! command -v VBoxManage >/dev/null 2>&1; then
  echo "Error: VBoxManage not found in PATH. Install VirtualBox first." >&2
  exit 1
fi

VBoxManage createvm --name "$VM_NAME" --ostype WindowsXP --register

VBoxManage modifyvm "$VM_NAME" \
  --cpus 1 \
  --cpuexecutioncap 40 \
  --memory 384 \
  --vram 32 \
  --graphicscontroller vboxvga \
  --audio-enabled on \
  --audio-controller ac97 \
  --nic1 nat \
  --nictype1 Am79C973 \
  --mouse ps2 \
  --keyboard ps2 \
  --boot1 dvd \
  --boot2 disk \
  --boot3 none \
  --boot4 none

VBoxManage storagectl "$VM_NAME" --name "IDE" --add ide --controller PIIX4

VBoxManage storageattach "$VM_NAME" \
  --storagectl "IDE" \
  --port 0 \
  --device 0 \
  --type hdd \
  --medium iscsi \
  --server 127.0.0.1 \
  --tport "$ISCSI_PORT" \
  --target "$TARGET_IQN" \
  --lun 0

if [ -n "$ISO_PATH" ]; then
  VBoxManage storageattach "$VM_NAME" \
    --storagectl "IDE" \
    --port 1 \
    --device 0 \
    --type dvddrive \
    --medium "$ISO_PATH"
fi

echo "Created VirtualBox VM '$VM_NAME' attached to iscsi://127.0.0.1:${ISCSI_PORT}/${TARGET_IQN}"
echo "Make sure spindlesim is running before starting the VM."
