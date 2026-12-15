# Samples host commit free every 5 s while a MATLAB process exists (waits up to 5 min for it to appear).
param([string]$Out)
"time,free_commit_gib,free_phys_gib,pbrt_priv_gib" | Out-File -Encoding utf8 $Out
$t0 = Get-Date
while (-not (Get-Process -Name MATLAB -ErrorAction SilentlyContinue)) {
  if (((Get-Date) - $t0).TotalSeconds -gt 300) { exit 1 }
  Start-Sleep -Seconds 2
}
while (Get-Process -Name MATLAB -ErrorAction SilentlyContinue) {
  $os = Get-CimInstance Win32_OperatingSystem
  $pb = (Get-Process -Name pbrt -ErrorAction SilentlyContinue | Measure-Object PrivateMemorySize64 -Sum).Sum
  "{0},{1:N3},{2:N3},{3:N3}" -f (Get-Date -Format s), ($os.FreeVirtualMemory/1MB), ($os.FreePhysicalMemory/1MB), ($pb/1GB) | Out-File -Append -Encoding utf8 $Out
  Start-Sleep -Seconds 5
}
