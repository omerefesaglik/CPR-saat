param(
    [ValidateRange(10, 90)][int]$HareketMm = 40,
    [string]$PortAdi = 'COM5'
)
$ErrorActionPreference = 'Stop'

function Read-Plateau($port, [string]$instruction) {
    Write-Host $instruction
    $null = Read-Host 'Hedef sabitken Enter tusuna bas. Olcum bitene kadar tut'
    Start-Sleep -Milliseconds 350
    $port.DiscardInBuffer()
    $samples = [Collections.Generic.List[int]]::new()
    $invalid = 0
    $timer = [Diagnostics.Stopwatch]::StartNew()
    while ($samples.Count -lt 17 -and $timer.Elapsed.TotalSeconds -lt 8) {
        try { $line = $port.ReadLine().Trim() }
        catch [TimeoutException] { continue }
        if ($line -notmatch '^T,\d+,\d+,(\d+),(\d+)$') { continue }
        if ([int]$Matches[1] -ne 0) { $invalid++; continue }
        $samples.Add([int]$Matches[2])
    }
    if ($samples.Count -lt 17) {
        throw "Gecerli ornek yetersiz ($($samples.Count)/17). Hedefi ve VL portunu kontrol et."
    }
    $sorted = @($samples | Sort-Object)
    $median = $sorted[8]
    Write-Host ("Medyan {0} mm, min-max {1}-{2} mm, hatali ornek {3}." -f
        $median, $sorted[0], $sorted[-1], $invalid)
    return $median
}

$port = [IO.Ports.SerialPort]::new($PortAdi, 115200)
$port.ReadTimeout = 400
try {
    $port.Open()
    Write-Host 'Cetveli tabana sabitle. Sert hedefin sensor ustundeki noktasini izle.'
    $top = Read-Plateau $port '1. Sungeri serbest birak. Hedefin cetveldeki baslangic hizasini isaretle.'
    foreach ($mark in @(($HareketMm / 2), $HareketMm)) {
        $pressed = Read-Plateau $port "Hedefi BASLANGIC hizasindan $mark mm asagi indir ve sabit tut."
        $travel = $top - $pressed
        Write-Host ("Cetvel {0} mm | VL hareketi {1} mm | VL eksi cetvel {2:+0.0;-0.0;0.0} mm" -f
            $mark, $travel, ($travel - $mark))
    }
    $released = Read-Plateau $port 'Son olarak hedefi serbest birak ve baslangic hizasina dondugunu kontrol et.'
    Write-Host ("Baslangic {0} mm | Son {1} mm | Geri donus farki {2} mm" -f
        $top, $released, ($released - $top))
}
finally {
    $port.Dispose()
}
