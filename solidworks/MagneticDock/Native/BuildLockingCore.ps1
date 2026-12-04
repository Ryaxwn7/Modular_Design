[CmdletBinding()]
param([Parameter(Mandatory)][string]$StudyDirectory,[string]$AssemblyTemplate)
$ErrorActionPreference = 'Stop'
$study = (Resolve-Path -LiteralPath $StudyDirectory).Path
$swInstall = Split-Path (Get-Process SLDWORKS | Select-Object -First 1).Path
$build = New-Item -ItemType Directory -Path (Join-Path ([IO.Path]::GetTempPath()) ([guid]::NewGuid().ToString('N')))
$lib = Copy-Item -LiteralPath (Join-Path $swInstall 'SolidWorks.Interop.sldworks.dll') -Destination $build.FullName -PassThru
$exe = Join-Path $build.FullName 'LockingCore.exe'
& "$env:WINDIR\Microsoft.NET\Framework64\v4.0.30319\csc.exe" /nologo /target:exe "/reference:$($lib.FullName)" "/out:$exe" (Join-Path $PSScriptRoot 'LockingCore.cs')
if ($LASTEXITCODE) { throw "Compilation failed ($LASTEXITCODE)" }
if (!$AssemblyTemplate) {
    $AssemblyTemplate = Join-Path $env:ProgramData 'SOLIDWORKS\SOLIDWORKS 2025\templates\gb_assembly.asmdot'
}
$poses = Get-Content (Join-Path $PSScriptRoot '..\Geometry\poses.json') -Raw | ConvertFrom-Json
$gap = (Get-Content (Join-Path $study 'SeatedPair\full_head_check.json') -Raw | ConvertFrom-Json).loaded_seating.face_gap_mm
$table = Join-Path $build.FullName 'poses.tsv'
foreach ($pose in $poses) {
    $separation = if ($pose.name -eq 'LoadedLocked') { $gap } else { $pose.face_gap_mm }
    $numbers = @($pose.active_tray_dz_mm,$pose.active_tray_rot_deg,$separation)
    $columns = @($pose.name) + @($numbers | ForEach-Object { ([double]$_).ToString('R',[cultureinfo]::InvariantCulture) })
    ($columns -join "`t") | Add-Content $table -Encoding ascii
}
& $exe (Join-Path $study 'MD_Compact_Locking_Core.SLDASM') (Join-Path $study 'MD_Compact_Hook_Study.SLDPRT') (Join-Path $study 'MD_Compact_Receiver_Study.SLDPRT') $table $AssemblyTemplate
if ($LASTEXITCODE) { throw "Locking core assembly check failed ($LASTEXITCODE)" }
