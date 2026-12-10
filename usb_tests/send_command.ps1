param([string]$PortName = 'COM6', [string]$Command = '#STATE')

$port = New-Object System.IO.Ports.SerialPort $PortName, 115200, 'None', 8, 'One'
$port.ReadTimeout = 500
$port.WriteTimeout = 2000
$port.DtrEnable = $true
$port.RtsEnable = $true

try {
    $port.Open()
    Start-Sleep -Milliseconds 500
    $early = $port.ReadExisting()
    Write-Output ("on open: [" + $early + "]")

    $port.Write($Command + "`n")
    $deadline = (Get-Date).AddSeconds(4)
    $received = ''
    while ((Get-Date) -lt $deadline) {
        Start-Sleep -Milliseconds 200
        $received += $port.ReadExisting()
    }
    Write-Output ("reply to " + $Command + ": [" + $received + "]")
}
catch {
    Write-Output ("ERROR: " + $_.Exception.Message)
    exit 1
}
finally {
    if ($port.IsOpen) { $port.Close() }
}
