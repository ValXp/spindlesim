# VirtualBox Windows XP Setup Guide

VirtualBox includes a built-in iSCSI initiator, which lets a Windows XP virtual machine boot directly from `spindlesim` over localhost (`127.0.0.1:3260`) without needing any OS-level iSCSI drivers inside Windows XP.

## Era-Accurate VM Profile (~2001 Desktop)

- **Guest OS**: Windows XP (32-bit)
- **CPU**: 1 vCPU with a 35%–50% execution cap (keeps CPU speed closer to a Pentium III / Athlon era system while still feeling responsive)
- **RAM**: 256 MB or 512 MB
- **Storage Controller**: PIIX4 IDE (native Windows XP driver out of the box; no F6 slipstream required)
- **Primary Master**: 30 GB iSCSI disk served by `spindlesim`
- **Secondary Master**: Your Windows XP installation ISO
- **Audio**: ICH AC97
- **Video**: VBoxVGA (16–32 MB VRAM)

## Step 1: Start `spindlesim`

Keep `spindlesim` running in a terminal before starting the VM:

```bash
spindlesim --preset quantum-fireball --disk ./winxp-30gb.img
```

You can also try `maxtor-diamondmax`, `ibm-deskstar-75gxp`, or `wd-caviar` (5400 RPM).

## Step 2: Create the VM

Use one of the included helper scripts (supply your own Windows XP ISO):

### Linux / macOS

```bash
./scripts/create-xp-vm.sh "Windows XP Retro" /path/to/winxp.iso
```

### Windows (PowerShell)

```powershell
.\scripts\create-xp-vm.ps1 -VmName "Windows XP Retro" -IsoPath C:\path\to\winxp.iso
```

### Manual `VBoxManage` Commands

If you prefer to run the commands yourself:

```bash
VM="Windows XP Retro"
ISO="/path/to/winxp.iso"

VBoxManage createvm --name "$VM" --ostype WindowsXP --register
VBoxManage modifyvm "$VM" \
  --cpus 1 --cpuexecutioncap 40 \
  --memory 384 --vram 32 \
  --graphicscontroller vboxvga \
  --audio-enabled on --audio-controller ac97 \
  --nic1 nat --nictype1 Am79C973 \
  --mouse ps2 --keyboard ps2 \
  --boot1 dvd --boot2 disk --boot3 none --boot4 none

VBoxManage storagectl "$VM" --name "IDE" --add ide --controller PIIX4

VBoxManage storageattach "$VM" \
  --storagectl "IDE" --port 0 --device 0 \
  --type hdd --medium iscsi \
  --server 127.0.0.1 --tport 3260 \
  --target "iqn.2000-01.local.spindlesim:hdd0" \
  --lun 0

VBoxManage storageattach "$VM" \
  --storagectl "IDE" --port 1 --device 0 \
  --type dvddrive --medium "$ISO"
```

## Step 3: Install & Experience

1. Start the VM in VirtualBox while `spindlesim` is running.
2. You will hear the spindle spin up when VirtualBox connects to the iSCSI target.
3. Format the 30 GB drive (NTFS or FAT32) and install Windows XP as usual.
4. After installation, try booting, opening large apps, or running Windows XP Disk Defragmenter (`dfrg.msc`) to hear rapid short track-to-track seek chatter and longer head sweeps across the platter.

## Tips

- **Pure mechanical latency (no buffer cache):** pass `--cache-mb 0` to `spindlesim` to feel every single read/write hit the platter.
- **Adjusting idle whine:** pass `--spindle-volume 0.35` if you want softer idle whine while keeping crisp seek clicks.
- **Always shut down the VM before stopping `spindlesim`** so Windows XP flushes NTFS metadata cleanly. Pressing `Ctrl+C` in `spindlesim` syncs the sparse image, finalizes any WAV recording and exits promptly. To hear a full shutdown, stop the virtual drive from the guest while the simulator is still running or use the standalone demo.
