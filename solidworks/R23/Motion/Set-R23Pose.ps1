param(
    [ValidateRange(-360,360)][double]$Yaw = 0,
    [ValidateRange(-120,120)][double]$Pitch = 0,
    [switch]$Measure
)

$ErrorActionPreference = 'Stop'
$sw = [Runtime.InteropServices.Marshal]::GetActiveObject('SldWorks.Application')
$installation = Split-Path -Parent (Get-Process SLDWORKS | Select-Object -First 1 -ExpandProperty Path)
$interop = Join-Path $installation 'SolidWorks.Interop.sldworks.dll'
[void][Reflection.Assembly]::LoadFrom($interop)
if (-not ('R23Pose' -as [type])) {
    Add-Type -Path (Join-Path $PSScriptRoot 'R23Pose.cs') -ReferencedAssemblies $interop,System.Core.dll
}
$file = Join-Path $PSScriptRoot 'R23_Leg1_Motion.SLDASM'
$result = [R23Pose]::Apply($sw, $file, $Yaw, $Pitch)
if ($Measure) {
    [R23Pose]::Measure($sw, $file)
} else {
    $result
}


