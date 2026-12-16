# validation_07: run one or more MATLAB render batches in sequence (one GPU job at a time), each with a
# new timestamped UTF-8 log, plus a host-memory sampler (pbrt private bytes = its commit, system commit
# free, GPU memory) every second into a CSV, so the host RAM cost of each queue cap is measured.
#   powershell -ExecutionPolicy Bypass -File run_val.ps1 -Jobs "orig:val_nadir1.csv"
#   powershell -ExecutionPolicy Bypass -File run_val.ps1 -Jobs "main:b,c,a1;orig:val_nadir6.csv" -MaxSamples 327680
# Jobs: ';'-separated "main:<sets>" (VAL_SETS for val_render_main.m) or "orig:<csv>" (VAL_ORIG_CSV for
# val_render_orig.m, run with PYTHONPATH = the 5f185b2 worktree's python/).
# Never kills anything: to stop, create sim2real\work\STOP_SWEEP (and the worktree's) between frames.
# -KModel 16: the K16 sets (b, c) use sim2real's opt-in K16 lint memory model (S2R_LINT_LAMBDA_PER_RAY);
# 61-wavelength sets never do (val_render_main.m clears it for a1; the 5f185b2 lint has no such option).
param([string]$Jobs = 'orig:val_nadir1.csv', [string]$MaxSamples = '327680', [string]$Tag = 'val', [string]$KModel = '')
$env:VAL_KMODEL = $KModel
Remove-Item Env:S2R_LINT_LAMBDA_PER_RAY -ErrorAction SilentlyContinue
$ErrorActionPreference = 'Stop'
$here = Split-Path -Parent $MyInvocation.MyCommand.Path
$tt = "$env:USERPROFILE\projects\dbvf_studies\tracking_tests\frame_following"
$wt = "$env:USERPROFILE\projects\dbvf_studies\sim2real_orig_e76f256"
$ts = Get-Date -Format 'yyyyMMdd_HHmmss'
$logDir = Join-Path $tt 'results\validation_07\data\logs'
New-Item -ItemType Directory -Force $logDir | Out-Null
$memCsv = Join-Path $logDir "hostmem_${Tag}_$ts.csv"
$doneFlag = Join-Path $env:TEMP "val07_done_$ts.flag"
# sampler: a separate process, so it keeps sampling while matlab -batch blocks this one
$sampler = @"
`$f = '$memCsv'; 'time,pbrt_private_gib,pbrt_ws_gib,commit_free_gib,avail_gib' | Out-File -Encoding utf8 `$f
while (-not (Test-Path '$doneFlag')) {
  `$p = Get-Process pbrt -ErrorAction SilentlyContinue | Select-Object -First 1
  `$os = Get-CimInstance Win32_OperatingSystem
  `$pp = 0; `$pw = 0; if (`$p) { `$pp = `$p.PrivateMemorySize64 / 1GB; `$pw = `$p.WorkingSet64 / 1GB }
  ('{0},{1:N3},{2:N3},{3:N2},{4:N2}' -f (Get-Date -Format 'HH:mm:ss'), `$pp, `$pw, (`$os.FreeVirtualMemory / 1MB), (`$os.FreePhysicalMemory / 1MB)) | Out-File -Append -Encoding utf8 `$f
  Start-Sleep -Seconds 1
}
"@
$sp = Start-Process powershell -ArgumentList '-NoProfile', '-Command', $sampler -WindowStyle Hidden -PassThru
try {
    foreach ($job in ($Jobs -split ';')) {
        $kind, $arg = $job -split ':', 2
        # one log per job (2026-12-15 fix: the batch timestamp alone made every job overwrite the last one's log)
        $jobName = $arg -replace '[^A-Za-z0-9]+', '-'
        if ($jobName.Length -gt 40) { $jobName = $jobName.Substring($jobName.Length - 40) }
        $log = Join-Path $logDir "render_${Tag}_${kind}_${jobName}_$(Get-Date -Format yyyyMMdd_HHmmss).log"
        $env:PBRT_MAX_SAMPLES = $MaxSamples
        $env:PBRT_DEVICE = 'gpu'
        if ($kind -eq 'main') {
            $env:VAL_SETS = $arg; Remove-Item Env:PYTHONPATH -ErrorAction SilentlyContinue
            $m = "run('$here\val_render_main.m')"
        } elseif ($kind -eq 'orig') {
            $env:VAL_ORIG_CSV = $arg; $env:PYTHONPATH = "$wt\python"
            $m = "run('$here\val_render_orig.m')"
        } else { throw "unknown job kind $kind" }
        "[run_val] $(Get-Date -Format s) job $kind ($arg), PBRT_MAX_SAMPLES=$MaxSamples, log $log" | Out-File -Append -Encoding utf8 (Join-Path $logDir "run_val_$ts.txt")
        # MATLAB's stderr must not become a terminating NativeCommandError (2026-12-15 smoke lost the message)
        $ErrorActionPreference = 'Continue'
        & matlab -batch $m 2>&1 | ForEach-Object { "$_" } | Out-File -Encoding utf8 $log
        $ErrorActionPreference = 'Stop'
        "[run_val] $(Get-Date -Format s) job $kind exit $LASTEXITCODE" | Out-File -Append -Encoding utf8 (Join-Path $logDir "run_val_$ts.txt")
        if (Test-Path "$env:USERPROFILE\projects\dbvf_studies\sim2real\work\STOP_SWEEP") { break }
    }
} finally {
    New-Item -ItemType File $doneFlag -Force | Out-Null
    Remove-Item Env:PYTHONPATH -ErrorAction SilentlyContinue
}
