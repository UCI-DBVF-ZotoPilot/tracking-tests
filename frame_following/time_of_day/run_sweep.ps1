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
# -MaxSamples: pbrt's wavefront queue cap. 327680 = the laptop (16 GB card, 4 passes per frame). A 32 GB
# card fits a whole 1344x840 frame in one pass with 1146880 (9.6 GiB peak, lint budget 28.8): radiance
# equal to the 4-pass render within float summation order (relative L1 1.2e-7; RTX 5090, 2026-12-17).
# -Workers N (> 1): N jobs at once, each its own matlab -batch with its own scene folder
# (payload_grass_w<slot>), longest job first; s2r.renderLocal then admits each pbrt through launch_gate.ps1
# (S2R_MAX_PBRT = N: VRAM total <= card - 3 GiB from measured peaks, host RAM/commit, driver health). Each
# job's frames are rendered exactly as in a serial run (same order, fresh MATLAB, same noise sequence).
# One nvidia-smi sampler logs total VRAM for the whole run (_logs\vram_total_*.csv). The event log is
# polled every 30 s; an NVIDIA/WHEA/Kernel-Power/BugCheck error creates STOP_SWEEP (nothing is killed).
# After a failed job no new job starts; running ones finish. sim2real docs/pipelining.md.
# -MaxPbrt M (default = Workers): at most M pbrt renders in flight. M < Workers lets the extra workers do
# their CPU stages (scene write, lint, EXR read, camera, MJPEG) while M renders keep the GPU busy.
param([string]$Jobs = "$PSScriptRoot\jobs.csv", [int]$MaxSamples = 327680, [int]$Workers = 1, [int]$MaxPbrt = 0)
if ($MaxPbrt -le 0) { $MaxPbrt = $Workers }
$ErrorActionPreference = 'Stop'
$env:PBRT_MAX_SAMPLES = "$MaxSamples"; $env:PBRT_DEVICE = 'gpu'; $env:S2R_LINT_LAMBDA_PER_RAY = '16'
$tt = (Resolve-Path "$PSScriptRoot\..").Path                       # ...\tracking_tests\frame_following
$sim = (Resolve-Path "$PSScriptRoot\..\..\..\sim2real").Path       # ...\sim2real
$py = "$sim\.venv\Scripts\python.exe"; if (-not (Test-Path $py)) { $py = 'python' }
$stop = "$sim\work\STOP_SWEEP"
$logDir = "$tt\renders\tod\_logs"; New-Item -ItemType Directory -Force $logDir | Out-Null
function Resolve-Tt([string]$p) { if ([System.IO.Path]::IsPathRooted($p)) { $p } else { Join-Path $tt $p } }
if ($Workers -gt 1) {
    $env:S2R_MAX_PBRT = "$([math]::Max(2, $MaxPbrt))"     # >= 2 keeps renderLocal on the concurrent gate
    "sweep start $(Get-Date -Format HH:mm:ss): jobs $Jobs, sim2real $sim, PBRT_MAX_SAMPLES $MaxSamples, $Workers workers, max $env:S2R_MAX_PBRT pbrt"
    $queue = @()
    foreach ($j in (Import-Csv $Jobs)) {
        $traj = Resolve-Tt $j.trajectory
        $out = "$tt\renders\tod\$($j.name)"
        $n = @(Import-Csv $traj).Count
        $done = @(Get-ChildItem "$out\f*\3_mjpeg.png" -ErrorAction SilentlyContinue).Count
        if ($done -ge $n) { "$($j.name): done ($done/$n), skipping"; continue }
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
        $queue += [pscustomobject]@{name = $j.name; traj = $traj; out = $out; n = $n; left = $n - $done; drone = $drone;
                                    sun = "$($j.sun_el) $($j.sun_az) $($j.sun_lux)"}
    }
    $queue = @($queue | Sort-Object left -Descending)            # longest first: the shortest tail
    "order: $(($queue | ForEach-Object { "$($_.name) ($($_.left))" }) -join ', ')"
    $ts = Get-Date -Format yyyyMMdd_HHmmss
    $vlog = "$logDir\vram_total_$ts.csv"
    $sampler = Start-Process nvidia-smi -ArgumentList '--query-gpu=timestamp,memory.used,utilization.gpu', `
        '--format=csv,noheader,nounits', '-lms', '1000' -RedirectStandardOutput $vlog -WindowStyle Hidden -PassThru
    $boot = (Get-CimInstance Win32_OperatingSystem).LastBootUpTime
    $slots = @{}; $stopping = $false; $failed = $false; $lastStart = [datetime]::MinValue; $lastEv = [datetime]::MinValue
    while ($true) {
        if (((Get-Date) - $lastEv).TotalSeconds -ge 30) {         # same filter as the gates
            $lastEv = Get-Date
            $bad = Get-WinEvent -FilterHashtable @{LogName = 'System'; StartTime = $boot; Level = 1, 2} -ErrorAction SilentlyContinue |
                Where-Object { $_.ProviderName -match 'nvlddmkm|WHEA|Kernel-Power|BugCheck' }
            if ($bad -and -not (Test-Path $stop)) {
                "$(Get-Date -Format HH:mm:ss) DRIVER/POWER ERROR in the event log ($(($bad | Select-Object -First 1).ProviderName)): creating STOP_SWEEP, waiting for running jobs to stop between frames"
                New-Item -ItemType File $stop | Out-Null
            }
        }
        if (Test-Path $stop) { $stopping = $true }
        foreach ($s in @($slots.Keys)) {
            $w = $slots[$s]
            if (-not $w.proc.HasExited) { continue }
            $code = $w.proc.ExitCode; $slots.Remove($s)
            $done = @(Get-ChildItem "$($w.job.out)\f*\3_mjpeg.png" -ErrorAction SilentlyContinue).Count
            if ($code -eq 0 -and $done -ge $w.job.n) { "$(Get-Date -Format HH:mm:ss) finished $($w.job.name) (slot $s)" }
            elseif ($code -eq 0) { "$(Get-Date -Format HH:mm:ss) $($w.job.name) stopped between frames ($done/$($w.job.n))" }
            else { "$(Get-Date -Format HH:mm:ss) FAILED $($w.job.name) (exit $code): see $($w.log); no new jobs start"; $failed = $true }
        }
        $free = (Get-CimInstance Win32_OperatingSystem).FreeVirtualMemory / 1MB
        if (-not $stopping -and -not $failed -and $queue.Count -and $slots.Count -lt $Workers -and
            ((Get-Date) - $lastStart).TotalSeconds -ge 20 -and $free -ge 9.3) {
            $slot = (1..$Workers | Where-Object { -not $slots.ContainsKey($_) } | Select-Object -First 1)
            $job = $queue[0]; $queue = @($queue | Select-Object -Skip 1)
            $log = "$logDir\$($job.name)_$(Get-Date -Format yyyyMMdd_HHmmss).log"
            $m = "cd('$sim'); startup_sim2real; " +
                 "s2r.renderPayloadPoses('$($job.traj)', '$($job.out)', 'Rings', '0.055:0.075,0.095:0.125,0.130:0.148@k7', " +
                 "'Floor', '0.010:0.025', 'Sun', [$($job.sun)]$($job.drone), 'SceneName', 'payload_grass_w$slot');"
            $p = Start-Process matlab -ArgumentList '-batch', "`"$m`"" -RedirectStandardOutput $log `
                -RedirectStandardError "$log.err" -WindowStyle Hidden -PassThru
            $null = $p.Handle                                      # keeps the exit code readable
            $slots[$slot] = @{proc = $p; job = $job; log = $log}; $lastStart = Get-Date
            "$(Get-Date -Format HH:mm:ss) start $($job.name) in slot $slot ($($job.left) frames left) -> $log"
        }
        if (-not $slots.Count -and ($stopping -or $failed -or -not $queue.Count)) { break }
        Start-Sleep 5
    }
    Stop-Process -Id $sampler.Id -Force -ErrorAction SilentlyContinue   # our own sampler only (no CUDA context)
    "sweep loop ended $(Get-Date -Format HH:mm:ss): $(if ($failed) { 'a job FAILED' } elseif ($stopping) { 'STOP_SWEEP' } else { 'all jobs done' }); VRAM log $vlog"
    if ($failed) { exit 1 } else { exit 0 }
}
"sweep start $(Get-Date -Format HH:mm:ss): jobs $Jobs, sim2real $sim, PBRT_MAX_SAMPLES $MaxSamples"
foreach ($j in (Import-Csv $Jobs)) {
    $traj = Resolve-Tt $j.trajectory
    $out = "$tt\renders\tod\$($j.name)"
    $n = @(Import-Csv $traj).Count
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
