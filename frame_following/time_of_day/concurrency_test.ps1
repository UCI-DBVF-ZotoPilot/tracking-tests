# concurrency_test.ps1 - small-scale checks of run_sweep.ps1 -Workers (sim2real docs/pipelining.md, E0-E2).
# Renders the first -Frames rows of real sweep jobs into renders\tod\_ctest_<tag>_<job> (unversioned), with
# a host sampler (RAM, commit, CPU every 2 s) next to run_sweep's total-VRAM log, then summarises.
#   -Tag serialA -Workers 1 -JobNames 1300_worstyaw_drone                  # E2 serial reference (run twice: serialA, serialB)
#   -Tag n3 -Workers 3 -JobNames 1300_worstyaw_drone,1400_worstyaw_drone,1500_worstyaw_drone   # E1 / E2 concurrent
#   -Tag e0 -Workers 1 -Frames 1 -Profile                                   # E0: pbrt --stats (set-up vs render)
# Compare outputs: python compare_ctest.py <dirA> <dirB>
param([string]$Tag, [int]$Workers = 1, [int]$Frames = 5, [string[]]$JobNames = @('1300_worstyaw_drone'),
      [int]$MaxSamples = 1146880, [int]$MaxPbrt = 0, [switch]$Profile)
$ErrorActionPreference = 'Stop'
$tt = (Resolve-Path "$PSScriptRoot\..").Path
$dir = "$tt\renders\tod\_ctest\$Tag"; New-Item -ItemType Directory -Force "$dir\traj" | Out-Null
$all = Import-Csv "$PSScriptRoot\jobs.csv"
$rows = foreach ($name in $JobNames) {
    $j = $all | Where-Object { $_.name -eq $name }
    if (-not $j) { throw "no job $name in jobs.csv" }
    $src = Join-Path $tt $j.trajectory
    $sub = "$dir\traj\$name.csv"
    $lines = Get-Content $src; $lines[0..$Frames] | Set-Content -Encoding ascii $sub
    if ($j.drone_dir -and -not (Test-Path (Join-Path $tt "$($j.drone_dir)\drone_model.json"))) {
        # generate from the FULL trajectory (as run_sweep would for the real job): run_sweep would otherwise
        # generate only this subset's includes into the real job's folder and the real job would then lack them
        $sim = (Resolve-Path "$PSScriptRoot\..\..\..\sim2real").Path
        $py = "$sim\.venv\Scripts\python.exe"; if (-not (Test-Path $py)) { $py = 'python' }
        $env:PYTHONPATH = "$sim\python"
        & $py -m s2r.scene.drone frames $src (Join-Path $tt $j.drone_dir) | Out-Host
        if ($LASTEXITCODE -ne 0) { throw "drone include generation failed for $name" }
    }
    [pscustomobject]@{name = "_ctest_$($Tag)_$name"; trajectory = $sub; sun_el = $j.sun_el; sun_az = $j.sun_az;
                      sun_lux = $j.sun_lux; drone_dir = $j.drone_dir}
}
$rows | Export-Csv -NoTypeInformation "$dir\jobs.csv"
if ($Profile) { $env:S2R_PBRT_PROFILE = '1' }
$hostLog = "$dir\host.csv"
$hs = Start-Job -ArgumentList $hostLog -ScriptBlock {
    param($f)
    'time,avail_gib,commit_free_gib,cpu_pct' | Set-Content $f
    while ($true) {
        $os = Get-CimInstance Win32_OperatingSystem
        $cpu = (Get-Counter '\Processor(_Total)\% Processor Time').CounterSamples[0].CookedValue
        "{0},{1:N2},{2:N2},{3:N0}" -f (Get-Date -Format HH:mm:ss), ($os.FreePhysicalMemory / 1MB), ($os.FreeVirtualMemory / 1MB), $cpu |
            Add-Content $f
        Start-Sleep 1
    }
}
$t0 = Get-Date
& "$PSScriptRoot\run_sweep.ps1" -Jobs "$dir\jobs.csv" -MaxSamples $MaxSamples -Workers $Workers -MaxPbrt $MaxPbrt 2>&1 |
    ForEach-Object { "$_" } | Tee-Object "$dir\console.txt"
$code = $LASTEXITCODE
$el = ((Get-Date) - $t0).TotalSeconds
Stop-Job $hs; Remove-Job $hs
$h = @(); if (Test-Path $hostLog) { $h = @(Import-Csv $hostLog) }
$n = 0; foreach ($r in $rows) { $n += @(Get-ChildItem "$tt\renders\tod\$($r.name)\f*\3_mjpeg.png" -ErrorAction SilentlyContinue).Count }
$sum = [ordered]@{tag = $Tag; workers = $Workers; max_pbrt = $MaxPbrt; max_samples = $MaxSamples; frames = $n; seconds = [math]::Round($el);
    s_per_frame = [math]::Round($el / [math]::Max($n, 1), 2); exit = $code
    min_avail_gib = ($h | ForEach-Object { [double]$_.avail_gib } | Measure-Object -Minimum).Minimum
    min_commit_free_gib = ($h | ForEach-Object { [double]$_.commit_free_gib } | Measure-Object -Minimum).Minimum
    mean_cpu_pct = [math]::Round(($h | ForEach-Object { [double]$_.cpu_pct } | Measure-Object -Average).Average)}
$vlog = Get-ChildItem "$tt\renders\tod\_logs\vram_total_*.csv" -ErrorAction SilentlyContinue | Where-Object { $_.LastWriteTime -ge $t0 } |
    Sort-Object LastWriteTime | Select-Object -Last 1
if ($vlog) {
    $mem = Get-Content $vlog.FullName | ForEach-Object { [double](($_ -split ',\s*')[1]) }
    $gpu = Get-Content $vlog.FullName | ForEach-Object { [double](($_ -split ',\s*')[2]) }
    $sum.peak_vram_mib = ($mem | Measure-Object -Maximum).Maximum
    $sum.mean_gpu_util_pct = [math]::Round(($gpu | Measure-Object -Average).Average)
}
$sum | ConvertTo-Json | Set-Content "$dir\summary.json"
$sum | ConvertTo-Json
