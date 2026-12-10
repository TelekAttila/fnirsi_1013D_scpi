param([string]$PortName = 'COM6')

# Sends each #SET command, reads the state back, then restores the original value.

$port = New-Object System.IO.Ports.SerialPort $PortName, 115200, 'None', 8, 'One'
$port.ReadTimeout = 500
$port.WriteTimeout = 2000
$port.DtrEnable = $true
$port.RtsEnable = $true

function Send-ScopeCommand {
    param([string]$Text)
    $null = $port.ReadExisting()
    $port.Write($Text + "`n")
    $deadline = (Get-Date).AddSeconds(3)
    $received = ''
    while ((Get-Date) -lt $deadline) {
        Start-Sleep -Milliseconds 100
        $received += $port.ReadExisting()
        if ($received.Contains("`n")) { Start-Sleep -Milliseconds 300; $received += $port.ReadExisting(); break }
    }
    return $received.Trim()
}

function Get-ScopeState {
    $line = Send-ScopeCommand '#STATE'
    $state = @{ Raw = $line }
    foreach ($pair in $line.Split(',')) {
        $kv = $pair.Split('=')
        if ($kv.Count -eq 2) { $state[$kv[0]] = $kv[1] }
    }
    return $state
}

try {
    $port.Open()
    Start-Sleep -Milliseconds 500

    $original = Get-ScopeState
    Write-Output ("START  " + $original.Raw)
    if (-not $original.Raw.StartsWith('#OK,RUN=')) { Write-Output 'ERROR: no valid #STATE reply, stopping'; exit 1 }

    # name, #STATE key, command prefix, test value (must differ from original), original value
    $alt = { param($current, $a, $b) if ($current -eq $a) { $b } else { $a } }
    $tests = @(
        @{ Name = 'TIME';      Key = 'TIME';    Prefix = '#SET,TIME,';    Test = (& $alt $original.TIME '12' '14') },
        @{ Name = 'VDIV ch1';  Key = 'CH1VDIV'; Prefix = '#SET,VDIV,1,';  Test = (& $alt $original.CH1VDIV '3' '4') },
        @{ Name = 'VDIV ch2';  Key = 'CH2VDIV'; Prefix = '#SET,VDIV,2,';  Test = (& $alt $original.CH2VDIV '3' '4') },
        @{ Name = 'COUP ch1';  Key = 'CH1COUP'; Prefix = '#SET,COUP,1,';  Test = (& $alt $original.CH1COUP '1' '0') },
        @{ Name = 'COUP ch2';  Key = 'CH2COUP'; Prefix = '#SET,COUP,2,';  Test = (& $alt $original.CH2COUP '1' '0') },
        @{ Name = 'CHEN ch2';  Key = 'CH2EN';   Prefix = '#SET,CHEN,2,';  Test = (& $alt $original.CH2EN '0' '1') },
        @{ Name = 'PROBE ch1'; Key = 'CH1PROBE'; Prefix = '#SET,PROBE,1,'; Test = (& $alt $original.CH1PROBE '5' '1') },
        @{ Name = 'PROBE ch2'; Key = 'CH2PROBE'; Prefix = '#SET,PROBE,2,'; Test = (& $alt $original.CH2PROBE '5' '1') },
        @{ Name = 'INV ch1';   Key = 'CH1INV';   Prefix = '#SET,INV,1,';   Test = (& $alt $original.CH1INV '1' '0') },
        @{ Name = 'INV ch2';   Key = 'CH2INV';   Prefix = '#SET,INV,2,';   Test = (& $alt $original.CH2INV '1' '0') },
        @{ Name = 'TEDGE';     Key = 'TEDGE';   Prefix = '#SET,TEDGE,';   Test = (& $alt $original.TEDGE '0' '1') },
        @{ Name = 'TCH';       Key = 'TCH';     Prefix = '#SET,TCH,';     Test = (& $alt $original.TCH '1' '0') },
        @{ Name = 'TMODE';     Key = 'TMODE';   Prefix = '#SET,TMODE,';   Test = (& $alt $original.TMODE '2' '0') },
        @{ Name = 'TLEVEL';    Key = 'TLEVEL';  Prefix = '#SET,TLEVEL,';  Test = (& $alt $original.TLEVEL '150' '250') }
    )

    foreach ($t in $tests) {
        $before = (Get-ScopeState)[$t.Key]
        $reply = Send-ScopeCommand ($t.Prefix + $t.Test)
        $after = (Get-ScopeState)[$t.Key]
        $restoreReply = Send-ScopeCommand ($t.Prefix + $before)
        $restored = (Get-ScopeState)[$t.Key]

        $verdict = if ($reply -eq '#OK,SET' -and $after -eq $t.Test -and $restored -eq $before) { 'PASS' } else { 'FAIL' }
        Write-Output ("{0,-4} {1,-9} before={2} set={3} reply=[{4}] after={5} restored={6} (restore reply [{7}])" -f $verdict, $t.Name, $before, $t.Test, $reply, $after, $restored, $restoreReply)
    }

    Write-Output ("RUN/STOP: stop=[" + (Send-ScopeCommand '#STOP') + "] RUN=" + (Get-ScopeState).RUN + " run=[" + (Send-ScopeCommand '#RUN') + "] RUN=" + (Get-ScopeState).RUN)
    Write-Output ("bad #SET: [" + (Send-ScopeCommand '#SET,NOPE,1') + "]  #VER: [" + (Send-ScopeCommand '#VER') + "]  #INFO: [" + (Send-ScopeCommand '#INFO') + "]  #ECHO: [" + (Send-ScopeCommand '#ECHO,hello') + "]")

    $final = Get-ScopeState
    Write-Output ("END    " + $final.Raw)
    Write-Output ("state identical to start: " + ($final.Raw -eq $original.Raw))
}
catch {
    Write-Output ("ERROR: " + $_.Exception.Message)
    exit 1
}
finally {
    if ($port.IsOpen) { $port.Close() }
}
