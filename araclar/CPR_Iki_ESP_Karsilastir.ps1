param([switch]$Kayit)
$ErrorActionPreference = 'Stop'
$writer = $null
$clock = [Diagnostics.Stopwatch]::StartNew()
$devices = @{}
$points = [Collections.Generic.List[object]]::new()
$cycles = [Collections.Generic.List[object]]::new()
$running = $false
$lastSync = -1000000.0
$syncNumber = 0

function HostUs {
    return $clock.Elapsed.TotalMilliseconds * 1000.0
}

function Process-Line($name, $line) {
    $device = $devices[$name]
    $received = HostUs
    if ($writer) { $writer.WriteLine(("{0:F0}`t{1}`t{2}" -f $received, $name, $line)) }
    $fields = $line.Split(',')

    if ($fields[0] -eq 'SYNC' -and $fields.Count -eq 4) {
        $id = $fields[1]
        if (!$device.Pending.ContainsKey($id)) { return }
        $sent = $device.Pending[$id]
        $device.Pending.Remove($id)
        $rx = [double]::Parse($fields[2], [cultureinfo]::InvariantCulture)
        $tx = [double]::Parse($fields[3], [cultureinfo]::InvariantCulture)
        $roundTrip = ($received - $sent) - ($tx - $rx)

        if ($roundTrip -ge 0 -and $roundTrip -lt $device.BestRtt) {
            $device.BestRtt = $roundTrip
            $device.Offset = (($sent + $received) - ($rx + $tx)) / 2
        }
        $device.Replies++
        return
    }

    if ($line.StartsWith('#')) {
        if ($name -eq 'Saat' -and $line -eq '#VERSION,SAAT_QMI8658_V2') {
            $device.SupportsSession = $true
            return
        }
        if ($running -and $line.StartsWith('#BOOT')) {
            throw "$name yeniden basladi. Programi yeniden calistir."
        }
        Write-Host "[$name] $line"
        return
    }

    if ($name -eq 'VL' -and $fields[0] -eq 'T' -and $fields.Count -eq 5) {
        $points.Add(@{
            Start = [double]::Parse($fields[1], [cultureinfo]::InvariantCulture)
            End = [double]::Parse($fields[2], [cultureinfo]::InvariantCulture)
            Status = [int]$fields[3]
            Range = [int]$fields[4]
            Arrival = $received
        })
        return
    }

    if ($name -eq 'Saat' -and $fields[0] -eq 'D' -and $fields.Count -eq 6) {
        if (!$running) { return }
        $cycles.Add(@{
            Number = [int]$fields[1]
            Start = [double]::Parse($fields[2], [cultureinfo]::InvariantCulture)
            End = [double]::Parse($fields[3], [cultureinfo]::InvariantCulture)
            Depth = [double]::Parse($fields[4], [cultureinfo]::InvariantCulture)
            Bpm = [double]::Parse($fields[5], [cultureinfo]::InvariantCulture)
            Arrival = $received
        })
    }
}

try {
    if ($Kayit) {
        $filename = 'CPR_test_{0}.txt' -f (Get-Date -Format 'yyyyMMdd_HHmmss_fff')
        $path = Join-Path $PSScriptRoot $filename
        $writer = [IO.StreamWriter]::new([IO.File]::Open($path, 'CreateNew', 'Write', 'Read'))
        $writer.WriteLine("pc_us`tkaynak`tveri")
        Write-Host "Test kaydi: $path"
    }
    foreach ($entry in @(@('Saat', 'COM6'), @('VL', 'COM5'))) {
        $port = [IO.Ports.SerialPort]::new($entry[1], 115200)
        $port.DtrEnable = $false
        $port.RtsEnable = $false
        $port.WriteTimeout = 500
        $port.NewLine = "`n"
        $devices[$entry[0]] = @{
            Port = $port
            Buffer = ''
            Pending = @{}
            BestRtt = [double]::PositiveInfinity
            Offset = $null
            Replies = 0
            SupportsSession = $false
        }
        $port.Open()
        if ($entry[0] -eq 'Saat') { $port.WriteLine('TRACE,0') }
        Write-Host "$($entry[0]) baglandi: $($entry[1])"
    }

    Write-Host 'Saatleri eslestiriyorum. Karti sabit tut.'
    Write-Host 'Cikmak icin Ctrl+C.'

    while ($true) {
        $now = HostUs

        if ($now - $lastSync -ge 170000 -and !$running) {
            $lastSync = $now
            $syncNumber++
            if (!$devices.Saat.SupportsSession) {
                $devices.Saat.Port.WriteLine('VERSION?')
            }
            foreach ($device in $devices.Values) {
                $id = [string]$syncNumber
                $device.Pending[$id] = HostUs
                $device.Port.WriteLine("SYNC,$id")
            }
        }

        foreach ($name in @('Saat', 'VL')) {
            $device = $devices[$name]
            $device.Buffer += $device.Port.ReadExisting()
            if ($device.Buffer.Length -gt 16384) {
                throw "$name okunamayan uzun veri gonderdi."
            }

            $newline = $device.Buffer.IndexOf("`n")
            while ($newline -ge 0) {
                $line = $device.Buffer.Substring(0, $newline).Trim()
                $device.Buffer = $device.Buffer.Substring($newline + 1)
                if ($line.Length -gt 0) { Process-Line $name $line }
                $newline = $device.Buffer.IndexOf("`n")
            }
        }

        if (!$running) {
            $ready = $true
            foreach ($device in $devices.Values) {
                if ($device.Replies -lt 3 -or $device.BestRtt -gt 50000) {
                    $ready = $false
                }
            }
            if ($ready) {
                $running = $true
                $points.Clear()
                $cycles.Clear()
                if ($devices.Saat.SupportsSession) {
                    $devices.Saat.Port.WriteLine('SESSION')
                } else {
                    $devices.Saat.Port.WriteLine('r')
                }
                Write-Host 'Esleme tamam. Saatin HAZIR mesajini bekle.'
                foreach ($name in @('Saat', 'VL')) {
                    if ($writer) {
                        $offset = $devices[$name].Offset.ToString('R', [cultureinfo]::InvariantCulture)
                        $writer.WriteLine(("0`tPC`tOFFSET,{0},{1}" -f $name, $offset))
                    }
                    Write-Host ('{0} en kisa gidis-donus: {1:F1} ms' -f
                        $name, ($devices[$name].BestRtt / 1000))
                }
                if ($writer) { $devices.Saat.Port.WriteLine('TRACE,1') }
            } elseif ($now -gt 15000000) {
                throw 'Zaman eslemesi kurulamadi. Iki karta da yeni kodu yukledigini kontrol et.'
            }
        }

        for ($index = $cycles.Count - 1; $index -ge 0; $index--) {
            $cycle = $cycles[$index]
            if ($now - $cycle.Arrival -lt 300000) { continue }

            $start = $cycle.Start + $devices.Saat.Offset
            $end = $cycle.End + $devices.Saat.Offset
            $ranges = [Collections.Generic.List[int]]::new()
            $first = [double]::PositiveInfinity
            $last = [double]::NegativeInfinity

            foreach ($point in $points) {
                $time = ($point.Start + $point.End) / 2 + $devices.VL.Offset
                if ($point.Status -eq 0 -and $time -ge $start -and $time -le $end) {
                    $ranges.Add($point.Range)
                    $first = [math]::Min($first, $time)
                    $last = [math]::Max($last, $time)
                }
            }

            $comparison = 'VL derinlik: -- | Fark: --'
            if ($ranges.Count -ge 3 -and
                $first - $start -le 200000 -and $end - $last -le 200000) {
                $minimum = ($ranges | Measure-Object -Minimum).Minimum
                $maximum = ($ranges | Measure-Object -Maximum).Maximum
                $vlDepth = ($maximum - $minimum) / 10.0
                $difference = $vlDepth - $cycle.Depth
                $comparison = 'VL derinlik: {0:F2} cm | Fark(VL-Ivme): {1:+0.00;-0.00;0.00} cm' -f $vlDepth, $difference
            }

            Write-Host ('Dongu: {0} | Ivme: {1:F2} cm | {2} | BPM: {3:F1} | VL ornek: {4}' -f
                $cycle.Number, $cycle.Depth, $comparison, $cycle.Bpm, $ranges.Count)

            $cycles.RemoveAt($index)
        }

        while ($points.Count -gt 0 -and $now - $points[0].Arrival -gt 60000000) {
            $points.RemoveAt(0)
        }

        Start-Sleep -Milliseconds 5
    }
}
finally {
    if ($writer) {
        $writer.Dispose()
        if ($devices.Saat -and $devices.Saat.Port.IsOpen) {
            try { $devices.Saat.Port.WriteLine('TRACE,0') } catch {}
        }
    }
    foreach ($device in $devices.Values) {
        if ($device.Port.IsOpen) { $device.Port.Close() }
        $device.Port.Dispose()
    }
}
