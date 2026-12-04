param(
    [string]$Layout = (Join-Path $PSScriptRoot 'layout.xml'),
    [string]$Output = $PSScriptRoot,
    [int]$SolidWorksProcessId = 0,
    [switch]$AuditOnly,
    [switch]$FullAudit,
    [string]$MeshDirectory,
    [switch]$AddHinges,
    [switch]$FullHinges
)
$ErrorActionPreference = 'Stop'
$install = (Get-Process SLDWORKS | Select-Object -First 1).Path | Split-Path
$work = New-Item -ItemType Directory -Path (Join-Path $env:TEMP ([guid]::NewGuid().ToString('N')))
$refs = foreach ($file in 'SolidWorks.Interop.sldworks.dll','SolidWorks.Interop.swconst.dll') {
    $dll = Copy-Item (Join-Path $install $file) $work.FullName -PassThru
    '/reference:' + $dll.FullName
}
$exe = Join-Path $work.FullName NativeLayout.exe
if ($AddHinges -or $FullHinges) {
    & "$env:WINDIR/Microsoft.NET/Framework64/v4.0.30319/csc.exe" /nologo $refs "/out:$exe" (Join-Path $PSScriptRoot Hinges.cs) (Resolve-Path (Join-Path $PSScriptRoot '../MagneticDock/Native/SolidWorksSession.cs')).Path
    if ($LASTEXITCODE) { throw 'Hinge compilation failed' }
    $extra=@()
    if($FullHinges){$extra=@('full')}
    & $exe $Output $SolidWorksProcessId @extra
    if ($LASTEXITCODE) { throw 'Hinge verification failed' }
    return
}
if ($MeshDirectory) {
    & "$env:WINDIR/Microsoft.NET/Framework64/v4.0.30319/csc.exe" /nologo $refs "/out:$exe" (Join-Path $PSScriptRoot NativeMesh.cs) (Resolve-Path (Join-Path $PSScriptRoot '../MagneticDock/Native/SolidWorksSession.cs')).Path
    if ($LASTEXITCODE) { throw 'Mesh exporter compilation failed' }
    & $exe $Output $SolidWorksProcessId $MeshDirectory
    if ($LASTEXITCODE) { throw 'Native mesh export failed' }
    return
}
if ($AuditOnly -or $FullAudit) {
    & "$env:WINDIR/Microsoft.NET/Framework64/v4.0.30319/csc.exe" /nologo $refs "/out:$exe" (Join-Path $PSScriptRoot NativeAudit.cs) (Resolve-Path (Join-Path $PSScriptRoot '../MagneticDock/Native/SolidWorksSession.cs')).Path
    if ($LASTEXITCODE) { throw 'Audit compilation failed' }
    $extra=@()
    if ($FullAudit) { $extra=@('full') }
    & $exe $Output $SolidWorksProcessId @extra
    if ($LASTEXITCODE) { throw 'Audit failed' }
    return
}
& "$env:WINDIR/Microsoft.NET/Framework64/v4.0.30319/csc.exe" /nologo /reference:System.Xml.Linq.dll $refs "/out:$exe" (Join-Path $PSScriptRoot 'NativeLayout.cs') (Resolve-Path (Join-Path $PSScriptRoot '../MagneticDock/Native/SolidWorksSession.cs')).Path
if ($LASTEXITCODE) { throw 'Compilation failed' }
$templates = Join-Path $env:ProgramData 'SOLIDWORKS/SOLIDWORKS 2025/templates'
$flat = Join-Path $work.FullName CC_CF12_flat.step
& (Join-Path $PSScriptRoot '../../swarm-bots/.venv/Scripts/python.exe') (Join-Path $PSScriptRoot vendor_part.py) --braces $Layout $work.FullName
if ($LASTEXITCODE) { throw 'Brace preparation failed' }
if (-not (Test-Path (Join-Path $Output 'Parts/CC_CF12_6.SLDPRT'))) {
    & (Join-Path $PSScriptRoot '../../swarm-bots/.venv/Scripts/python.exe') (Join-Path $PSScriptRoot vendor_part.py) (Join-Path $PSScriptRoot '../../swarm-bots/runs/mechanical_design_300g/vendor_inputs/cf12.step') $flat
    if ($LASTEXITCODE) { throw 'CF12 import preparation failed' }
}
& $exe $Output $templates $Layout $SolidWorksProcessId $flat
if ($LASTEXITCODE) { throw 'SolidWorks build or native checks failed' }
