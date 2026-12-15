# Time-of-day + drone-shadow sweep: one renderPayloadPoses job per line of jobs.csv, run in order.
# Resumable: finished frames are skipped. Stops between jobs on sim2real\work\STOP_SWEEP, and on the
# first failed job (never retries blindly). Waits (up to 30 min) for >= 8.5 GiB free commit before each job.
#   powershell -File run_sweep.ps1 [-Jobs jobs.csv]
# jobs.csv columns: name,trajectory,sun_el,sun_az,sun_lux,drone_dir   (drone_dir empty = no drone)
param([string]$Jobs = "$PSScriptRoot\jobs.csv")
$ErrorActionPreference = 'Stop'
$env:PBRT_MAX_SAMPLES = '327680'; $env:PBRT_DEVICE = 'gpu'; $env:S2R_LINT_LAMBDA_PER_RAY = '16'
$tt = '%USERPROFILE%\projects\dbvf_studies\tracking_tests\frame_following'
$stop = '%USERPROFILE%\projects\dbvf_studies\sim2real\work\STOP_SWEEP'
$logDir = "$tt\renders\tod\_logs"; New-Item -ItemType Directory -Force $logDir | Out-Null
foreach ($j in (Import-Csv $Jobs)) {
    if (Test-Path $stop) { "STOP_SWEEP present: stopping before $($j.name)"; break }
    $out = "$tt\renders\tod\$($j.name)"
    $n = (Import-Csv $j.trajectory).Count
    $done = @(Get-ChildItem "$out\f*\3_mjpeg.png" -ErrorAction SilentlyContinue).Count
    if ($done -ge $n) { "$($j.name): done ($done/$n), skipping"; continue }
    for ($k = 0; $k -lt 30; $k++) {
        $free = (Get-CimInstance Win32_OperatingSystem).FreeVirtualMemory / 1MB
        if ($free -ge 8.5) { break }
        "$(Get-Date -Format HH:mm:ss) $($j.name): waiting for memory ($([math]::Round($free,1)) GiB free commit)"; Start-Sleep 60
    }
    $drone = ''
    if ($j.drone_dir) { $drone = ", 'Drone', '$($j.drone_dir)'" }
    $m = "cd('%USERPROFILE%\projects\dbvf_studies\sim2real'); startup_sim2real; " +
         "s2r.renderPayloadPoses('$($j.trajectory)', '$out', 'Rings', '0.055:0.075,0.095:0.125,0.130:0.148@k7', " +
         "'Floor', '0.010:0.025', 'Sun', [$($j.sun_el) $($j.sun_az) $($j.sun_lux)]$drone);"
    $log = "$logDir\$($j.name)_$(Get-Date -Format yyyyMMdd_HHmmss).log"
    "$(Get-Date -Format HH:mm:ss) start $($j.name) ($n frames, $done done) -> $log"
    matlab -batch $m 2>&1 | ForEach-Object { "$_" } | Out-File -Encoding utf8 $log
    if ($LASTEXITCODE -ne 0) { "$(Get-Date -Format HH:mm:ss) FAILED $($j.name) (exit $LASTEXITCODE): see $log; stopping the sweep"; exit 1 }
    "$(Get-Date -Format HH:mm:ss) finished $($j.name)"
}
"sweep loop ended $(Get-Date -Format HH:mm:ss)"
