# Final render of descent_mounted_light_s1 (prompt 09). Exact command from render_plan.md.
$ErrorActionPreference = 'Continue'
$env:PBRT_MAX_SAMPLES = '327680'
$env:PBRT_DEVICE = 'gpu'
$env:S2R_LINT_LAMBDA_PER_RAY = '16'
$tt = "$env:USERPROFILE\projects\dbvf_studies\tracking_tests\frame_following"
$seq = 'descent_mounted_light_s1'
$log = "$tt\renders_${seq}_$(Get-Date -Format yyyyMMdd_HHmmss).log"
Write-Output "LOG=$log"
matlab -batch "cd('$env:USERPROFILE\projects\dbvf_studies\sim2real'); startup_sim2real; s2r.renderPayloadPoses('$tt\trajectories\$seq.csv', '$tt\renders\$seq', 'Rings', '0.055:0.075,0.095:0.125,0.130:0.148@k7', 'Floor', '0.010:0.025')" 2>&1 | ForEach-Object { "$_" } | Out-File -Encoding utf8 $log
Write-Output "MATLAB_EXIT=$LASTEXITCODE"
