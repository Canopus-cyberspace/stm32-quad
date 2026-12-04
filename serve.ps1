$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $PSScriptRoot
Write-Host 'Open http://localhost:8765 in desktop Chrome or Edge.'
python -m http.server 8765 --bind 127.0.0.1
