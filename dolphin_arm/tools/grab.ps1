param([string]$Port)

$ErrorActionPreference = 'Stop'
if (-not $Port) {
    Write-Host "Available ports: $([System.IO.Ports.SerialPort]::GetPortNames() -join ', ')"
    $Port = Read-Host 'Enter UART10 adapter port (e.g. COM5)'
}

$serial = [System.IO.Ports.SerialPort]::new($Port.Trim(), 115200, 'None', 8, 'One')
$serial.WriteTimeout = 500
try {
    $serial.Open()
    Write-Host "Connected to $Port. Mode 10: A/B/C/G axis test. Mode 9: G pick and place. Esc disconnects."
    $lastKey = [Diagnostics.Stopwatch]::StartNew()
    $previousKey = $null
    while ($true) {
        $reply = $serial.ReadExisting()
        if ($reply) { [Console]::Write($reply) }
        if ([Console]::KeyAvailable) {
            $key = [Console]::ReadKey($true).Key
            if ($key -eq 'Escape') { break }
            if ($key.ToString() -in 'A', 'B', 'C', 'G') {
                # Suppress Windows key repeat while a key is held.
                if ($key -ne $previousKey -or $lastKey.ElapsedMilliseconds -gt 1200) {
                    $serial.Write($key.ToString())
                    $previousKey = $key
                }
                $lastKey.Restart()
            }
        }
        Start-Sleep -Milliseconds 15
    }
} finally {
    $serial.Dispose()
}
