param([int]$ProcessId = 0)
$ErrorActionPreference = 'Stop'
$sw = if ($ProcessId) {Get-Process -Id $ProcessId} else {Get-Process SLDWORKS | Select-Object -First 1}
$dll = Join-Path (Split-Path $sw.Path) 'SolidWorks.Interop.sldworks.dll'
$scratch = New-Item -ItemType Directory (Join-Path $env:TEMP ([guid]::NewGuid().ToString('N')))
$ref = Join-Path $scratch.FullName 'SolidWorks.Interop.sldworks.dll'
$exe = Join-Path $scratch.FullName OriginalEnvelope.exe
try {
    Copy-Item -LiteralPath $dll -Destination $ref
    $session = (Resolve-Path (Join-Path $PSScriptRoot '../../MagneticDock/Native/SolidWorksSession.cs')).Path
    & "$env:WINDIR\Microsoft.NET\Framework64\v4.0.30319\csc.exe" /nologo /reference:System.Xml.Linq.dll "/reference:$ref" "/out:$exe" (Join-Path $PSScriptRoot 'OriginalEnvelope.cs') $session
    if ($LASTEXITCODE) {throw 'Compilation failed'}
    $urdf = (Resolve-Path (Join-Path $PSScriptRoot '../../../swarm-bots/assets/robots/tetrahedral/tetrahedral_4leg_20cm_2cm_700g.urdf')).Path
    & $exe $PSScriptRoot $urdf $sw.Id (Join-Path $env:ProgramData 'SOLIDWORKS/SOLIDWORKS 2025/templates')
    if ($LASTEXITCODE) {throw 'Envelope build or reopen verification failed'}
} finally {
    [System.IO.File]::Delete($exe)
    [System.IO.File]::Delete($ref)
    [System.IO.Directory]::Delete($scratch.FullName, $false)
}
