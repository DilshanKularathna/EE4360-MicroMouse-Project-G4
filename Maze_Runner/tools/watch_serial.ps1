# Logs the Arduino serial output to a file so it can be read back.
# Close the PlatformIO/Arduino serial monitor first (only one program can use the port).
# Usage: powershell -File tools\watch_serial.ps1 -Seconds 60
# If the USB connection drops (cable pulled, robot unplugged), it says so once, waits for the
# port to come back and carries on logging.
param(
    [string]$Port = "",          # empty = find the robot's USB port (CH340 / Arduino) by itself
    [int]$Baud = 115200,
    [int]$Seconds = 60,
    [string]$Log = "$PSScriptRoot\serial_log.txt"
)

# The COM number changes when the cable goes into another USB socket, so look it up.
if ($Port -eq "") {
    $dev = Get-CimInstance Win32_PnPEntity -Filter "Name LIKE '%(COM%)'" |
        Where-Object { $_.Name -match 'CH340|Arduino|USB.SERIAL|USB Serial' } | Select-Object -First 1
    if ($null -eq $dev) {
        Write-Host "No robot USB port found. Plug the robot in, or pass -Port COMx." -ForegroundColor Red
        Write-Host "Ports seen: $([System.IO.Ports.SerialPort]::GetPortNames() -join ', ')"
        exit 1
    }
    $Port = [regex]::Match($dev.Name, 'COM\d+').Value
    Write-Host "Found robot on $Port ($($dev.Name))"
}

function Open-Port {
    $p = New-Object System.IO.Ports.SerialPort $Port, $Baud, 'None', 8, 'One'
    $p.NewLine = "`n"
    $p.ReadTimeout = 500
    $p.Open()
    return $p
}

$writer = New-Object System.IO.StreamWriter $Log, $true   # append, keep earlier runs
$end = (Get-Date).AddSeconds($Seconds)

try {
    $sp = Open-Port
} catch {
    Write-Host "Cannot open ${Port}: $($_.Exception.Message)" -ForegroundColor Red
    Write-Host "Close any other serial monitor / logger, check the cable, or pass -Port COMx."
    Write-Host "Ports seen: $([System.IO.Ports.SerialPort]::GetPortNames() -join ', ')"
    $writer.Close()
    exit 1
}

$writer.WriteLine("===== Session $(Get-Date -Format 'yyyy-MM-dd HH:mm:ss') =====")
$writer.Flush()
Write-Host "Logging $Port for $Seconds s to $Log (Ctrl+C to stop)"

try {
    while ((Get-Date) -lt $end) {
        try {
            $line = $sp.ReadLine().TrimEnd("`r")
            $writer.WriteLine($line)
            $writer.Flush()
            Write-Host $line
        } catch [System.TimeoutException] {
            # no data yet
        } catch {
            # Port lost (USB disconnected or taken by another program): wait and reconnect
            Write-Host "Connection to $Port lost ($($_.Exception.Message)). Waiting for it to come back..." -ForegroundColor Yellow
            $writer.WriteLine("===== Connection lost $(Get-Date -Format 'HH:mm:ss') =====")
            $writer.Flush()
            try { $sp.Close() } catch {}
            $sp = $null
            while ($null -eq $sp -and (Get-Date) -lt $end) {
                Start-Sleep -Milliseconds 1000
                try { $sp = Open-Port } catch { $sp = $null }
            }
            if ($null -ne $sp) {
                Write-Host "Reconnected to $Port." -ForegroundColor Green
                $writer.WriteLine("===== Reconnected $(Get-Date -Format 'HH:mm:ss') =====")
                $writer.Flush()
            }
        }
    }
} finally {
    $writer.Close()
    if ($null -ne $sp) { try { $sp.Close() } catch {} }
    Write-Host "Done."
}
