# Time-of-day + drone-shadow sweep: one renderPayloadPoses job per line of a jobs file, run in order.
#   powershell -File run_sweep.ps1                                # all 24 jobs (jobs.csv)
#   powershell -File run_sweep.ps1 -Jobs jobs_remaining.csv       # only what the laptop did not finish
# Portable: paths in the jobs file are relative to frame_following\; sim2real is found as the sibling of
# tracking_tests (..\..\sim2real from here). A job's drone include folder is generated (s2r.scene.drone frames,
# default placeholder and seed) when it does not exist yet.
# Resumable: finished frames are skipped. Stops between frames/jobs on sim2real\work\STOP_SWEEP.
# Stops on the first failed job, with one exception: a host-gate refusal ('[host] FAIL commit charge',
# raised before pbrt starts, so no GPU work is interrupted) waits for memory and retries the job, up to 6
# times. Before each attempt it waits (up to 2 h) for >= 9.3 GiB free commit: the 7.9 GiB frame gate +
# ~1.2 GiB MATLAB + margin.
# jobs columns: name,trajectory,sun_el,sun_az,sun_lux,drone_dir   (drone_dir empty = no drone)
param([string]$Jobs = "$PSScriptRoot\jobs.csv")
$ErrorActionPreference = 'Stop'
$env:PBRT_MAX_SAMPLES = '327680'; $env:PBRT_DEVICE = 'gpu'; $env:S2R_LINT_LAMBDA_PER_RAY = '16'
$tt = (Resolve-Path "$PSScriptRoot\..").Path                       # ...\tracking_tests\frame_following
$sim = (Resolve-Path "$PSScriptRoot\..\..\..\sim2real").Path       # ...\sim2real
$py = "$sim\.venv\Scripts\python.exe"; if (-not (Test-Path $py)) { $py = 'python' }
$stop = "$sim\work\STOP_SWEEP"
$logDir = "$tt\renders\tod\_logs"; New-Item -ItemType Directory -Force $logDir | Out-Null
function Resolve-Tt([string]$p) { if ([System.IO.Path]::IsPathRooted($p)) { $p } else { Join-Path $tt $p } }
"sweep start $(Get-Date -Format HH:mm:ss): jobs $Jobs, sim2real $sim"
foreach ($j in (Import-Csv $Jobs)) {
    $traj = Resolve-Tt $j.trajectory
    $out = "$tt\renders\tod\$($j.name)"
    $n = (Import-Csv $traj).Count
    $done = @(Get-ChildItem "$out\f*\3_mjpeg.png" -ErrorAction SilentlyContinue).Count
    if ($done -ge $n) { "$($j.name): done ($done/$n), skipping"; continue }
    if (Test-Path $stop) { "STOP_SWEEP present: stopping before $($j.name) ($done/$n done)"; exit 0 }
    $drone = ''
    if ($j.drone_dir) {
        $dd = Resolve-Tt $j.drone_dir
        if (-not (Test-Path "$dd\drone_model.json")) {
            "$(Get-Date -Format HH:mm:ss) $($j.name): generating drone includes -> $dd"
            $env:PYTHONPATH = "$sim\python"
            & $py -m s2r.scene.drone frames $traj $dd
            if ($LASTEXITCODE -ne 0) { "FAILED generating drone includes for $($j.name)"; exit 1 }
        }
        $drone = ", 'Drone', '$dd'"
    }
    $m = "cd('$sim'); startup_sim2real; " +
         "s2r.renderPayloadPoses('$traj', '$out', 'Rings', '0.055:0.075,0.095:0.125,0.130:0.148@k7', " +
         "'Floor', '0.010:0.025', 'Sun', [$($j.sun_el) $($j.sun_az) $($j.sun_lux)]$drone);"
    for ($try = 1; $try -le 6; $try++) {
        for ($k = 0; $k -lt 120; $k++) {
            if (Test-Path $stop) { "STOP_SWEEP present: stopping before $($j.name)"; exit 0 }
            $free = (Get-CimInstance Win32_OperatingSystem).FreeVirtualMemory / 1MB
            if ($free -ge 9.3) { break }
            if ($k % 5 -eq 0) { "$(Get-Date -Format HH:mm:ss) $($j.name): waiting for memory ($([math]::Round($free,1)) GiB free commit, need 9.3)" }
            Start-Sleep 60
        }
        $done = @(Get-ChildItem "$out\f*\3_mjpeg.png" -ErrorAction SilentlyContinue).Count
        $log = "$logDir\$($j.name)_$(Get-Date -Format yyyyMMdd_HHmmss).log"
        "$(Get-Date -Format HH:mm:ss) start $($j.name) ($n frames, $done done, attempt $try) -> $log"
        $ErrorActionPreference = 'Continue'   # MATLAB stderr lines must not abort the script
        matlab -batch $m 2>&1 | ForEach-Object { "$_" } | Out-File -Encoding utf8 $log
        $code = $LASTEXITCODE; $ErrorActionPreference = 'Stop'
        if ($code -eq 0) { break }
        if (Select-String -Path $log -SimpleMatch 'STOP_SWEEP present' -Quiet) {
            "$(Get-Date -Format HH:mm:ss) STOP_SWEEP: $($j.name) stopped between frames"; exit 0
        }
        if (Select-String -Path $log -SimpleMatch '[host] FAIL commit charge' -Quiet) {
            "$(Get-Date -Format HH:mm:ss) $($j.name): host gate refused a frame (low memory, pbrt not started); waiting to retry"; continue
        }
        "$(Get-Date -Format HH:mm:ss) FAILED $($j.name) (exit $code): see $log; stopping the sweep"; exit 1
    }
    if ($code -ne 0) { "$(Get-Date -Format HH:mm:ss) FAILED $($j.name): host gate refused 6 attempts; stopping the sweep"; exit 1 }
    "$(Get-Date -Format HH:mm:ss) finished $($j.name)"
}
"sweep loop ended $(Get-Date -Format HH:mm:ss)"
