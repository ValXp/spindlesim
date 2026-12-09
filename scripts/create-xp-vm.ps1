param(
    [Parameter(Mandatory = $true)]
    [string]$VmName,

    [Parameter(Mandatory = $false)]
    [string]$IsoPath = "",

    [Parameter(Mandatory = $false)]
    [string]$TargetIqn = "iqn.2000-01.local.spindlesim:hdd0",

    [Parameter(Mandatory = $false)]
    [int]$IscsiPort = 3260
)

$ErrorActionPreference = "Stop"

$vbox = Get-Command VBoxManage -ErrorAction SilentlyContinue
if (-not $vbox) {
    $defaultPath = "C:\Program Files\Oracle\VirtualBox\VBoxManage.exe"
    if (Test-Path $defaultPath) {
        $vbox = $defaultPath
    } else {
        throw "VBoxManage.exe not found. Install VirtualBox or add it to PATH."
    }
} else {
    $vbox = $vbox.Source
}

& $vbox createvm --name $VmName --ostype WindowsXP --register

& $vbox modifyvm $VmName `
    --cpus 1 `
    --cpuexecutioncap 40 `
    --memory 384 `
    --vram 32 `
    --graphicscontroller vboxvga `
    --audio-enabled on `
    --audio-controller ac97 `
    --nic1 nat `
    --nictype1 Am79C973 `
    --mouse ps2 `
    --keyboard ps2 `
    --boot1 dvd `
    --boot2 disk `
    --boot3 none `
    --boot4 none

& $vbox storagectl $VmName --name "IDE" --add ide --controller PIIX4

& $vbox storageattach $VmName `
    --storagectl "IDE" `
    --port 0 `
    --device 0 `
    --type hdd `
    --medium iscsi `
    --server 127.0.0.1 `
    --tport $IscsiPort `
    --target $TargetIqn `
    --lun 0

if ($IsoPath -ne "") {
    & $vbox storageattach $VmName `
        --storagectl "IDE" `
        --port 1 `
        --device 0 `
        --type dvddrive `
        --medium $IsoPath
}

Write-Host "Created VirtualBox VM '$VmName' attached to iscsi://127.0.0.1:$IscsiPort/$TargetIqn"
Write-Host "Make sure spindlesim.exe is running before starting the VM."
