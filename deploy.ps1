[CmdletBinding()]
param(
    [ValidatePattern('^[A-Za-z0-9.-]+:\d{1,5}$')]
    [string]$ControlHubAddress = '192.168.43.1:5555',
    [string]$DriverHubSerial,
    [switch]$SkipBuild,
    [switch]$SkipLaunch
)

$ErrorActionPreference = 'Stop'

$script:AdbPath = $null
$targetSerial = $null
$driverHubSerialResolved = $null
$relayPort = $null
$relayTarget = $null
$relayPid = $null
$relayProcessStarted = $false
$relayForwardCreated = $false
$relayConnectionCreated = $false

function Get-AdbDeviceRows {
    $lines = & $script:AdbPath devices -l
    if ($LASTEXITCODE -ne 0) {
        throw 'Could not list ADB devices.'
    }
    return @($lines | Where-Object {
        $_ -match '^\s*\S+\s+(device|offline|unauthorized)(\s|$)'
    })
}

function Find-AdbDeviceSerial {
    param(
        [object[]]$Rows,
        [string]$DevicePattern
    )

    foreach ($row in $Rows) {
        if ($row -match '^\s*(?<serial>\S+)\s+device(?:\s+.*)?$') {
            $serial = $Matches['serial']
            if ($row -match $DevicePattern) {
                return $serial
            }
        }
    }
    return $null
}

function Write-AdbOutput {
    param([object[]]$Lines)
    foreach ($line in $Lines) {
        if ($null -ne $line -and "$line".Length -gt 0) {
            Write-Host "$line"
        }
    }
}

function Remove-TemporaryRelay {
    if (-not $script:AdbPath -or -not $driverHubSerialResolved -or -not $relayPort) {
        return
    }

    if ($relayConnectionCreated -and $relayTarget) {
        & $script:AdbPath disconnect $relayTarget *> $null
    }
    if ($relayForwardCreated) {
        & $script:AdbPath -s $driverHubSerialResolved forward --remove "tcp:$relayPort" *> $null
    }

    if ($relayProcessStarted) {
        $cleanupCommand = 'pid=$(cat /data/local/tmp/biobuzz-adb-relay-{0}.pid 2>/dev/null); case "$pid" in ""|*[!0-9]*) ;; *) kill "$pid" 2>/dev/null ;; esac; rm -f /data/local/tmp/biobuzz-adb-relay-{0}.pid /data/local/tmp/biobuzz-adb-relay-{0}.log' -f $relayPort
        & $script:AdbPath -s $driverHubSerialResolved shell $cleanupCommand *> $null
    }
}

try {
    $addressParts = $ControlHubAddress -split ':', 2
    $hubHost = $addressParts[0]
    $hubPort = [int]$addressParts[1]
    if ($hubPort -lt 1 -or $hubPort -gt 65535) {
        throw "Invalid Control Hub port in '$ControlHubAddress'."
    }

    $sdkAdbPath = Join-Path $env:LOCALAPPDATA 'Android\Sdk\platform-tools\adb.exe'
    if (Test-Path -LiteralPath $sdkAdbPath) {
        $script:AdbPath = $sdkAdbPath
    } else {
        $adbCommand = Get-Command adb -ErrorAction SilentlyContinue
        if (-not $adbCommand) {
            throw 'ADB was not found. Install Android platform-tools or add adb.exe to PATH.'
        }
        $script:AdbPath = $adbCommand.Source
    }

    Write-Host "Using ADB: $script:AdbPath"
    $deviceRows = Get-AdbDeviceRows
    $targetSerial = Find-AdbDeviceSerial -Rows $deviceRows `
        -DevicePattern '(?:model:Control_Hub|product:ch_v1_box)'

    if (-not $targetSerial) {
        Write-Host "Trying Control Hub at $ControlHubAddress ..."
        $connectOutput = & $script:AdbPath connect $ControlHubAddress 2>&1
        Write-AdbOutput $connectOutput
        Start-Sleep -Milliseconds 700
        $deviceRows = Get-AdbDeviceRows
        $targetSerial = Find-AdbDeviceSerial -Rows $deviceRows `
            -DevicePattern '(?:model:Control_Hub|product:ch_v1_box)'

        $connectText = $connectOutput -join [Environment]::NewLine
        $noAdbDevices = @($deviceRows).Count -eq 0
        $socketDenied = $connectText -match '10013|forbidden by its access permissions'
        if (-not $targetSerial -and $noAdbDevices -and $socketDenied) {
            Write-Host 'ADB has no visible devices and returned Windows socket error 10013; restarting the local ADB server and retrying once.'
            $killOutput = & $script:AdbPath kill-server 2>&1
            Write-AdbOutput $killOutput
            if ($LASTEXITCODE -ne 0) {
                throw 'Could not restart the local ADB server.'
            }
            $startOutput = & $script:AdbPath start-server 2>&1
            Write-AdbOutput $startOutput
            if ($LASTEXITCODE -ne 0) {
                throw 'Could not restart the local ADB server.'
            }

            $connectOutput = & $script:AdbPath connect $ControlHubAddress 2>&1
            Write-AdbOutput $connectOutput
            Start-Sleep -Milliseconds 700
            $deviceRows = Get-AdbDeviceRows
            $targetSerial = Find-AdbDeviceSerial -Rows $deviceRows `
                -DevicePattern '(?:model:Control_Hub|product:ch_v1_box)'
        }
    }

    if (-not $targetSerial) {
        if ($DriverHubSerial) {
            $escapedDriverHubSerial = [regex]::Escape($DriverHubSerial)
            $driverPattern = '^\s*{0}\s+device\s+.*(?:model:Driver_Hub|product:PX30_RDS)' -f $escapedDriverHubSerial
            $driverHubRow = $deviceRows | Where-Object {
                $_ -match $driverPattern
            } | Select-Object -First 1
            if (-not $driverHubRow) {
                throw "Driver Hub '$DriverHubSerial' is not connected as an authorized Driver Hub."
            }
            $driverHubSerialResolved = $DriverHubSerial
        } else {
            $driverHubSerialResolved = Find-AdbDeviceSerial -Rows $deviceRows `
                -DevicePattern '(?:model:Driver_Hub|product:PX30_RDS)'
        }

        if (-not $driverHubSerialResolved) {
            $lastConnectText = $connectOutput -join [Environment]::NewLine
            if ($lastConnectText -match '10013|forbidden by its access permissions') {
                throw "Windows still denies adb.exe network access (10013) after a local ADB restart. Allow '$script:AdbPath' on the robot's Private Wi-Fi network, or connect a Hub over USB."
            }
            throw "No Control Hub was found. Connect it by USB or Wi-Fi, or connect a Driver Hub by USB so the script can relay ADB."
        }

        $relayPort = Get-Random -Minimum 23000 -Maximum 45000
        $relayTarget = "127.0.0.1:$relayPort"
        Write-Host "Direct ADB did not find the Control Hub; trying a temporary relay through Driver Hub $driverHubSerialResolved."

        $relayStartCommand = 'nohup toybox nc -s 127.0.0.1 -p {0} -L toybox nc {1} {2} </dev/null >/data/local/tmp/biobuzz-adb-relay-{0}.log 2>&1 & echo $! > /data/local/tmp/biobuzz-adb-relay-{0}.pid' -f $relayPort, $hubHost, $hubPort
        $null = & $script:AdbPath -s $driverHubSerialResolved shell $relayStartCommand
        if ($LASTEXITCODE -ne 0) {
            throw 'Could not start the temporary ADB relay on the Driver Hub.'
        }
        $relayProcessStarted = $true

        $pidPath = "/data/local/tmp/biobuzz-adb-relay-$relayPort.pid"
        $pidLines = & $script:AdbPath -s $driverHubSerialResolved shell "cat $pidPath"
        $relayPidLine = $pidLines | Select-Object -Last 1
        $relayPid = if ($null -ne $relayPidLine) { "$relayPidLine".Trim() } else { '' }
        if ($relayPid -notmatch '^\d+$') {
            throw 'The Driver Hub relay did not return a process ID.'
        }

        $null = & $script:AdbPath -s $driverHubSerialResolved forward "tcp:$relayPort" "tcp:$relayPort"
        if ($LASTEXITCODE -ne 0) {
            throw 'Could not forward the temporary ADB relay over USB.'
        }
        $relayForwardCreated = $true

        $relayConnectionCreated = $true
        $connectOutput = & $script:AdbPath connect $relayTarget 2>&1
        Write-AdbOutput $connectOutput
        Start-Sleep -Milliseconds 700
        $deviceRows = Get-AdbDeviceRows
        $escapedRelayTarget = [regex]::Escape($relayTarget)
        $relayDeviceRow = $deviceRows | Where-Object {
            $_ -match ('^\s*' + $escapedRelayTarget + '\s+device\s+.*(?:model:Control_Hub|product:ch_v1_box)')
        } | Select-Object -First 1
        if (-not $relayDeviceRow) {
            throw 'The relay connected, but ADB did not identify a Control Hub. No APK was installed.'
        }
        $targetSerial = $relayTarget
    }

    $targetRow = $deviceRows | Where-Object {
        $_ -match ('^\s*' + [regex]::Escape($targetSerial) + '\s+device\s+')
    } | Select-Object -First 1
    Write-Host "Verified Control Hub target: $targetRow"

    if (-not $SkipBuild) {
        Push-Location $PSScriptRoot
        try {
            Write-Host 'Building :TeamCode:assembleDebug ...'
            & (Join-Path $PSScriptRoot 'gradlew.bat') :TeamCode:assembleDebug
            if ($LASTEXITCODE -ne 0) {
                throw 'Gradle build failed; the Control Hub was not updated.'
            }
        } finally {
            Pop-Location
        }
    }

    $apkPath = Join-Path $PSScriptRoot 'TeamCode\build\outputs\apk\debug\TeamCode-debug.apk'
    if (-not (Test-Path -LiteralPath $apkPath)) {
        throw "APK not found at '$apkPath'. Build the project first."
    }

    Write-Host "Installing on $targetSerial ..."
    $installOutput = & $script:AdbPath -s $targetSerial install -r $apkPath 2>&1
    $installExitCode = $LASTEXITCODE
    Write-AdbOutput $installOutput
    if ($installExitCode -ne 0) {
        $installText = $installOutput -join [Environment]::NewLine
        if ($installText -match 'INSTALL_FAILED_UPDATE_INCOMPATIBLE|signatures do not match') {
            throw 'Install refused because the signing key differs. The script will not uninstall Robot Controller because that clears its private settings; see the README deployment notes.'
        }
        throw "ADB install failed with exit code $installExitCode."
    }

    if (-not $SkipLaunch) {
        & $script:AdbPath -s $targetSerial shell monkey -p com.qualcomm.ftcrobotcontroller 1
        if ($LASTEXITCODE -ne 0) {
            throw 'APK installed, but Robot Controller did not launch. Open it from the Control Hub.'
        }

        $registrationFound = $false
        for ($attempt = 0; $attempt -lt 10; $attempt++) {
            Start-Sleep -Seconds 1
            $logLines = & $script:AdbPath -s $targetSerial logcat -d -t 2000 2>$null
            if ($logLines | Select-String -SimpleMatch 'registered {TurretFeedbackCalibration} as {Turret Feedback Calibration}') {
                $registrationFound = $true
                break
            }
        }
        if ($registrationFound) {
            Write-Host 'Confirmed: Turret Feedback Calibration is registered.'
        } else {
            Write-Warning 'Install completed. Check the Driver Station OpMode list and Robot Controller status.'
        }
    }

    Write-Host "Deployment complete. APK: $apkPath"
} finally {
    Remove-TemporaryRelay
}
