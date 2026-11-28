$platformPython = 'C:\Program Files\WindowsApps\OpenAI.CodexPrimaryRuntime.v26-1111-570-0_26.1111.570.0_x64__3k8sg7r9htsxt\dependencies\python\python.exe'
if (-not (Test-Path -LiteralPath $platformPython)) {
    $platformFallback = Get-Command python -ErrorAction SilentlyContinue
    if (-not $platformFallback) { Write-Host 'Python 3.10+ is required.'; Read-Host 'Press Enter'; exit 1 }
    $platformPython = $platformFallback.Source
}
$platformScript = Join-Path $PSScriptRoot 'server.py'
$platformArguments = @('-X','utf8',('"' + $platformScript + '"'),'--open')
$platformLogs = Join-Path $PSScriptRoot 'logs'
New-Item -ItemType Directory -Path $platformLogs -Force | Out-Null
$platformStamp = Get-Date -Format 'yyyyMMdd_HHmmss_fff'
Start-Process -FilePath $platformPython -ArgumentList $platformArguments -WorkingDirectory $PSScriptRoot -WindowStyle Hidden -RedirectStandardOutput (Join-Path $platformLogs ($platformStamp + '.log')) -RedirectStandardError (Join-Path $platformLogs ($platformStamp + '.error.log'))
