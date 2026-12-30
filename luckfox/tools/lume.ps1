<#
  Build the phone button inspection app for the Luckfox Lume, on this PC or on the NAS's SDK container, and put it on
  the board.

    luckfox\tools\lume.ps1 build             # on this PC (Ubuntu under WSL, tools/build_wsl.sh) -> D:\esp\build\ehmi_lume_phone\ehmi
    luckfox\tools\lume.ps1 build -Nas root@<TrueNAS>  # the same, built in the NAS container lume-build-watch
    luckfox\tools\lume.ps1 deploy -Board root@<IP>   # that file -> board /opt/ehmi, init script, restart
    luckfox\tools\lume.ps1 all -Board root@<IP>      # both
    luckfox\tools\lume.ps1 log -Board root@<IP>      # last lines of the board's /var/log/ehmi.log
    luckfox\tools\lume.ps1 cmd "topo" -Board root@<IP>   # one console command on the board

  -Nas root@<TrueNAS>, or the variable LUME_NAS (Docker container lume-build-watch); -Lvgl <LVGL 9.6 source> when it is not in
  firmware\managed_components (or in those of the watch machine's project next to this one). ssh/scp are Windows OpenSSH: your keys in ~\.ssh, or they ask for the password.
  'deploy' is for the image built for this machine (luckfox/README.md): on another Lume image the display, SPI
  and UARTs are not set up, and it deletes the Luckfox LVGL demo, which draws on the same screen.
#>
param(
    [Parameter(Position = 0)][ValidateSet('build', 'deploy', 'all', 'log', 'cmd')][string]$Action = 'all',
    [Parameter(Position = 1)][string]$Command = '',
    [string]$Nas = $env:LUME_NAS,
    [string]$Container = 'lume-build-watch',
    [string]$Board = '',
    [string]$Out = '',
    [string]$Lvgl = ''
)
$ErrorActionPreference = 'Stop'
$Repo = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path
if (-not $Out) {
    $drive = if (Test-Path 'D:\esp') { 'D:' } else { 'C:' }
    $Out = "$drive\esp\build\ehmi_lume_phone"
}
New-Item -ItemType Directory -Force $Out | Out-Null
$Bin = Join-Path $Out 'ehmi'

function Invoke-Checked([string]$exe, [string[]]$argv) {
    & $exe @argv
    if ($LASTEXITCODE -ne 0) { throw "$exe failed ($LASTEXITCODE)" }
}

function ConvertTo-Wsl([string]$path) {
    '/mnt/' + $path.Substring(0, 1).ToLower() + $path.Substring(2).Replace('\', '/')
}

function Build-Lume {
    if (-not $Lvgl) {
        $Lvgl = Join-Path $Repo 'firmware\managed_components\lvgl__lvgl'
        $other = Join-Path (Split-Path $Repo) '8\firmware\managed_components\lvgl__lvgl'
        if (-not (Test-Path $Lvgl) -and (Test-Path $other)) { $Lvgl = $other }
    }
    if (-not (Test-Path (Join-Path $Lvgl 'lvgl.h'))) {
        throw "LVGL 9.6 missing in ${Lvgl}: build the ESP firmware once (it downloads it), or pass -Lvgl"
    }
    $version = (& git -C $Repo describe --always --dirty --tags)
    if (-not $Nas) {
        Write-Host 'Building on this PC (Ubuntu under WSL)...'
        Invoke-Checked wsl.exe @('-d', 'Ubuntu', '-u', 'root', '-e', 'bash', (ConvertTo-Wsl (Join-Path $PSScriptRoot 'build_wsl.sh')),
            (ConvertTo-Wsl $Repo), (ConvertTo-Wsl $Lvgl), (ConvertTo-Wsl $Bin), "$version")
        Write-Host "Built: $Bin ($([math]::Round((Get-Item $Bin).Length / 1KB)) KB)"
        return
    }
    $tgz = Join-Path $Out 'ehmi-src.tgz'
    Write-Host "Packing sources..."
    Invoke-Checked "$env:SystemRoot\System32\tar.exe" @('-czf', $tgz, '-C', $Repo,
        '--exclude=*/docs', '--exclude=*/demos', '--exclude=*/examples', '--exclude=*/tests',
        '--exclude=*/scripts', '--exclude=*/.git', '--exclude=*/__pycache__',
        'luckfox', 'firmware/components', 'firmware/main', '-C', (Split-Path $Lvgl), (Split-Path $Lvgl -Leaf))
    Write-Host ("Sending {0:N1} MB to {1}..." -f ((Get-Item $tgz).Length / 1MB), $Nas)
    Invoke-Checked scp @('-q', $tgz, "${Nas}:/tmp/phone-src.tgz")
    $remote = @"
set -e
docker cp /tmp/phone-src.tgz ${Container}:/work/phone-src.tgz
docker exec ${Container} bash -c 'rm -rf /work/phone-src && mkdir -p /work/phone-src && tar xzf /work/phone-src.tgz -C /work/phone-src && EHMI_VERSION=$version LVGL_DIR=/work/phone-src/lvgl__lvgl bash /work/phone-src/luckfox/tools/build_in_container.sh /work/phone-src /work/phone-build'
docker cp ${Container}:/work/phone-build/ehmi.stripped /tmp/phone-ehmi
"@
    Write-Host "Building in $Container..."
    Invoke-Checked ssh @($Nas, ($remote -replace "`r", ''))
    Invoke-Checked scp @('-q', "${Nas}:/tmp/phone-ehmi", $Bin)
    Write-Host "Built: $Bin ($([math]::Round((Get-Item $Bin).Length / 1KB)) KB)"
}

function Deploy-Lume {
    if (-not (Test-Path $Bin)) { throw "$Bin missing: run 'build' first" }
    Write-Host "Copying to $Board..."
    Invoke-Checked ssh @($Board, 'mkdir -p /opt/ehmi')
    Invoke-Checked scp @('-q', $Bin, "${Board}:/opt/ehmi/ehmi.new")
    Invoke-Checked scp @('-q', (Join-Path $Repo 'luckfox\rootfs\S90ehmi'), "${Board}:/etc/init.d/S90ehmi")
    Invoke-Checked scp @('-q', (Join-Path $Repo 'luckfox\rootfs\ehmi-cmd'), "${Board}:/usr/bin/ehmi-cmd")
    $remote = @'
set -e
chmod +x /opt/ehmi/ehmi.new /etc/init.d/S90ehmi /usr/bin/ehmi-cmd
/etc/init.d/S90ehmi stop || true
# the Luckfox LVGL demo draws on the same frame buffer
killall luckfox_lvgl_demo 2>/dev/null || true
rm -f /etc/init.d/S71lvgl_launcher /usr/bin/luckfox_lvgl_demo
# the program before this one stays as ehmi.old
if [ -f /opt/ehmi/ehmi ]; then mv -f /opt/ehmi/ehmi /opt/ehmi/ehmi.old; fi
mv -f /opt/ehmi/ehmi.new /opt/ehmi/ehmi
sync
/etc/init.d/S90ehmi start
sleep 3
tail -n 30 /var/log/ehmi.log
'@
    Invoke-Checked ssh @($Board, ($remote -replace "`r", ''))
}

if ($Action -ne 'build' -and -not $Board) { throw 'Which board? -Board root@<IP>' }
switch ($Action) {
    'build' { Build-Lume }
    'deploy' { Deploy-Lume }
    'all' { Build-Lume; Deploy-Lume }
    'log' { Invoke-Checked ssh @($Board, 'tail -n 60 /var/log/ehmi.log') }
    'cmd' { Invoke-Checked ssh @($Board, "ehmi-cmd $Command") }
}
