[CmdletBinding()]
param([string]$SolidWorksDirectory, [switch]$RecordHashes)

$ErrorActionPreference = 'Stop'
if (-not $SolidWorksDirectory) {
    $app = Get-Process SLDWORKS -ErrorAction SilentlyContinue | Select-Object -First 1
    if ($app) {
        $SolidWorksDirectory = Split-Path $app.Path
    } else {
        $registration = 'Registry::HKEY_LOCAL_MACHINE\SOFTWARE\Microsoft\Windows\CurrentVersion\App Paths\SLDWORKS.exe'
        if (Test-Path -LiteralPath $registration) {
            $SolidWorksDirectory = Split-Path (Get-Item $registration).GetValue('')
        }
    }
}
if (-not $SolidWorksDirectory) { throw 'Specify your SOLIDWORKS installation with -SolidWorksDirectory.' }
$interop = Join-Path $SolidWorksDirectory 'SolidWorks.Interop.sldworks.dll'
if (-not (Test-Path -LiteralPath $interop)) { throw 'Supply the SOLIDWORKS installation directory with -SolidWorksDirectory.' }
$compiler = Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319\csc.exe'
$product = (Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$scratch = New-Item -ItemType Directory -Path (Join-Path ([IO.Path]::GetTempPath()) ([guid]::NewGuid().ToString('N')))
$runFile = Join-Path $scratch.FullName 'Verify.exe'
Copy-Item -LiteralPath $interop -Destination $scratch.FullName
$poses = Get-Content (Join-Path $product 'Geometry\poses.json') -Raw | ConvertFrom-Json
$stateFile = Join-Path $scratch.FullName 'poses.tsv'
foreach ($state in $poses) {
    $values = @($state.face_gap_mm, $state.active_tray_dz_mm, $state.active_tray_rot_deg, $state.active_drive_rot_deg, $state.ejector_lift_mm)
    $columns = @($state.name) + @($values | ForEach-Object { ([double]$_).ToString('R', [cultureinfo]::InvariantCulture) })
    ($columns -join "`t") | Add-Content $stateFile -Encoding ascii
}
try {
    & $compiler /nologo /target:exe "/reference:$interop" "/out:$runFile" (Join-Path $PSScriptRoot 'Verify.cs')
    if ($LASTEXITCODE) { throw "Compiler returned $LASTEXITCODE" }
    & $runFile $product $stateFile
    if ($LASTEXITCODE) { throw "SOLIDWORKS verification returned $LASTEXITCODE" }
    if ($RecordHashes) {
        $files = @(Get-ChildItem -Path $product -Recurse -File | Where-Object {
            $_.Extension -in '.SLDASM', '.SLDPRT' -and -not $_.Name.StartsWith('~')
        })
        foreach ($registry in @('Geometry\geometry.csv', 'Geometry\poses.json', 'Drive\drive.csv', 'Electronics\electronics.csv', 'Electronics\pitch_bus.csv', 'Native\Materials\Modular_Robot.sldmat')) {
            $files += Get-Item -LiteralPath (Join-Path $product $registry)
        }
        $files | Sort-Object FullName | ForEach-Object {
            [pscustomobject]@{
                path = $_.FullName.Substring($product.Length + 1).Replace('\', '/')
                sha256 = (Get-FileHash -LiteralPath $_.FullName -Algorithm SHA256).Hash.ToLowerInvariant()
            }
        } | Export-Csv -NoTypeInformation -Encoding utf8 -Path (Join-Path $PSScriptRoot 'verified_sha256.csv')
    }
} finally {
    foreach ($file in @($runFile, $stateFile, (Join-Path $scratch.FullName 'SolidWorks.Interop.sldworks.dll'))) {
        if (Test-Path -LiteralPath $file) { Remove-Item -LiteralPath $file }
    }
    if ((Get-ChildItem -LiteralPath $scratch.FullName -Force | Measure-Object).Count -eq 0) {
        Remove-Item -LiteralPath $scratch.FullName
    }
}
