param([string]$Python='', [string]$Archive='')
$ErrorActionPreference='Stop'
$source=Split-Path -Parent $PSScriptRoot
if(-not $Python){
    foreach($name in @('python','py')){ $command=Get-Command $name -ErrorAction SilentlyContinue; if($command){$Python=$command.Source;break} }
}
if(-not $Python){
    $runtime=Get-ChildItem -LiteralPath 'C:/Program Files/WindowsApps' -Directory -Filter 'OpenAI.CodexPrimaryRuntime*' -ErrorAction SilentlyContinue |
        Sort-Object Name -Descending | ForEach-Object {Join-Path $_.FullName 'dependencies/python/python.exe'} | Where-Object {Test-Path -LiteralPath $_} | Select-Object -First 1
    if($runtime){$Python=$runtime}
}
if(-not $Python){throw 'Install Python 3.10+ with numpy and Pillow, then use -Python PATH.'}
& $Python -c 'import numpy; from PIL import Image'
if($LASTEXITCODE -ne 0){throw 'Missing dependencies: run python -m pip install numpy Pillow'}
Write-Host 'Original model: miHoYo; MMD adaptation: 观海. Non-commercial, no redistribution.'
Write-Host 'Official release: https://www.bilibili.com/blackboard/activity-Fgh0dzKDrr.html'
$downloaded=$false
if(-not $Archive){
    $Archive=Join-Path ([IO.Path]::GetTempPath()) ('szu-nilou-'+[guid]::NewGuid().ToString('N')+'.zip')
    Invoke-WebRequest -Uri 'https://activity.hdslb.com/blackboard/static/20220926/c84ef0977c17fb1198f6887261fea35f/UKro3x2Pg0.zip' -OutFile $Archive
    $downloaded=$true
}
try{
    & $Python (Join-Path $PSScriptRoot 'prepare_nilou.py') $Archive --output (Join-Path $source 'assets/characters')
    if($LASTEXITCODE -ne 0){throw 'Model conversion failed.'}
    $runtimeDir=Get-ChildItem -LiteralPath (Split-Path -Parent $source) -Directory -Filter '*_可执行文件' | Select-Object -First 1
    if($runtimeDir){
        $target=Join-Path $runtimeDir.FullName 'assets/characters';New-Item -ItemType Directory -Path $target -Force | Out-Null
        Copy-Item -LiteralPath (Join-Path $source 'assets/characters/nilou.skin') -Destination $target -Force
        Copy-Item -LiteralPath (Join-Path $source 'assets/characters/local_nilou') -Destination $target -Recurse -Force
    }
    Write-Host 'Installed locally. Restart SzuYuehai.exe. Do not redistribute nilou.skin or local_nilou/.'
}finally{if($downloaded -and (Test-Path -LiteralPath $Archive)){Remove-Item -LiteralPath $Archive}}
