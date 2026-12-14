# Reads the last run saved in the robot's EEPROM and appends it to serial_log.txt.
# The otg_goal / otg_turn_* and mission_* firmware print the saved run at start-up; opening the
# port with DTR on resets the board, so this catches that print.
# Close the PlatformIO/Arduino serial monitor first (only one program can use the port).
# Usage: powershell -File tools\dump_log.ps1            (finds the robot's port; or -Port COMx)
param(
    [string]$Port = "",
    [int]$Baud = 115200,
    [int]$Seconds = 20,
    [string]$Log = "$PSScriptRoot\serial_log.txt"
)

if ($Port -eq "") {
    $dev = Get-CimInstance Win32_PnPEntity -Filter "Name LIKE '%(COM%)'" |
        Where-Object { $_.Name -match 'CH340|Arduino|USB.SERIAL|USB Serial' } | Select-Object -First 1
    if ($null -eq $dev) { Write-Host "No robot USB port found. Plug the robot in, or pass -Port COMx." -ForegroundColor Red; exit 1 }
    $Port = [regex]::Match($dev.Name, 'COM\d+').Value
}

$sp = New-Object System.IO.Ports.SerialPort $Port, $Baud, 'None', 8, 'One'
$sp.NewLine = "`n"
$sp.ReadTimeout = 500
$sp.DtrEnable = $true      # resets the Arduino -> it prints the saved run
$sp.Open()

$writer = New-Object System.IO.StreamWriter $Log, $true   # append, keep earlier runs
$writer.WriteLine("===== EEPROM dump $(Get-Date -Format 'yyyy-MM-dd HH:mm:ss') =====")
$writer.Flush()
$end = (Get-Date).AddSeconds($Seconds)
$found = $false
Write-Host "Reading the saved run from $Port into $Log"

while ((Get-Date) -lt $end) {
    try {
        $line = $sp.ReadLine().TrimEnd("`r")
        $writer.WriteLine($line)
        $writer.Flush()
        Write-Host $line
        if ($line -match 'END SAVED LOG') { $found = $true; break }
        if ($line -match 'NO SAVED LOG')  { break }
    } catch [System.TimeoutException] {
    }
}

$writer.Close()
$sp.Close()
if ($found) {
    Write-Host "Done: saved run appended to $Log"
    # Draw the mapped mazes (tools/plot_map.py -> tools/map.png, opens it)
    try { python "$PSScriptRoot\plot_map.py" } catch { Write-Host "Map picture not made (python not found)." }
}
else        { Write-Host "No saved run received (wrong port, or nothing saved yet)." }
