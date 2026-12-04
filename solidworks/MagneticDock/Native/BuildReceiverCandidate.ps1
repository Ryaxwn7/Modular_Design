[CmdletBinding()]
param(
    [Parameter(Mandatory)] [string]$BlankStep,
    [Parameter(Mandatory)] [string]$Target,
    [Parameter(Mandatory,ParameterSetName='Numeric')] [double]$ExpectedVolume,
    [Parameter(Mandatory,ParameterSetName='Step')] [string]$ReferenceStep,
    [switch]$Rotor,
    [switch]$MP35N,
    [switch]$CamClearance,
    [switch]$FollowerPocket,
    [switch]$HookRib,
    [switch]$LoadedCam,
    [switch]$InnerThrustRace
)
$ErrorActionPreference = 'Stop'
if ($PSCmdlet.ParameterSetName -eq 'Step') {
    $dock=(Resolve-Path (Join-Path $PSScriptRoot '..')).Path
    $python=Join-Path $dock '..\..\swarm-bots\.venv\Scripts\python.exe'
    $measure=@'
import sys
from pathlib import Path
sys.path.insert(0,str(Path(sys.argv[1])/"Geometry"))
from build_heads import read_servo
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
props=GProp_GProps()
error=BRepGProp.VolumeProperties_s(read_servo(Path(sys.argv[2]))[0],props,1e-8)
if error>1e-7 or props.Mass()<=0:raise ValueError("Reference volume integration did not converge")
print(props.Mass())
'@
    $referenceVolume=& $python -c $measure $dock $ReferenceStep
    if ($LASTEXITCODE) { throw 'Reference STEP measurement failed' }
    $ExpectedVolume=[double]::Parse($referenceVolume,[cultureinfo]::InvariantCulture)
}
$swInstall = Split-Path (Get-Process SLDWORKS | Select-Object -First 1).Path
$build = New-Item -ItemType Directory -Path (Join-Path ([IO.Path]::GetTempPath()) ([guid]::NewGuid().ToString('N')))
$libraries = foreach ($name in @('SolidWorks.Interop.sldworks.dll','SolidWorks.Interop.swconst.dll')) {
    $item = Copy-Item -LiteralPath (Join-Path $swInstall $name) -Destination $build.FullName -PassThru
    '/reference:' + $item.FullName
}
$exe = Join-Path $build.FullName 'ReceiverCandidate.exe'
& "$env:WINDIR\Microsoft.NET\Framework64\v4.0.30319\csc.exe" /nologo /target:exe $libraries "/out:$exe" (Join-Path $PSScriptRoot 'ReceiverCandidate.cs')
if ($LASTEXITCODE) { throw "Compilation failed ($LASTEXITCODE)" }
$extension=if($InnerThrustRace){'.SLDPRT'}else{'.step'}
if($InnerThrustRace -and [IO.Path]::GetExtension($BlankStep) -ine '.SLDPRT'){throw 'The inner race starts from its native parent part.'}
$blank = Copy-Item -LiteralPath $BlankStep -Destination (Join-Path $build.FullName ('MD_Receiver_'+$build.Name+$extension)) -PassThru
$targetPath = [IO.Path]::GetFullPath($Target)
$material = Join-Path $PSScriptRoot 'Materials\Modular_Robot.sldmat'
$mode = @()
if ($MP35N -and !$Rotor) { throw 'The MP35N material is for the hook rotor.' }
if ($Rotor) { $mode = @('rotor') }
if ($MP35N) { $mode = @('rotor-mp35n') }
if ($CamClearance) {
    if (!$Rotor -or !$MP35N) { throw 'The peer cam clearance feature requires an MP35N rotor.' }
    $mode = @('rotor-cam')
}
if ($FollowerPocket) {
    if ($Rotor) { throw 'The follower pocket is a feature of the receiver.' }
    $mode = @('receiver-pocket')
}
if ($HookRib) {
    if (!$Rotor -or !$MP35N -or $CamClearance) { throw 'The hook rib uses its own machining feature on the MP35N rotor.' }
    $mode = @('rotor-rib')
}
if ($LoadedCam) {
    if (!$HookRib -or $CamClearance) { throw 'Loaded cam machining requires the MP35N rib blank.' }
    $mode = @('rotor-loaded-cam')
}
if($InnerThrustRace){
    if($Rotor -ne $MP35N -or $CamClearance -or $FollowerPocket -or $HookRib -or $LoadedCam){throw 'Select the native rotor or receiver stock for the inner thrust race.'}
    $mode=@(if($Rotor){'rotor-race'}else{'receiver-race'})
}
& $exe $blank.FullName $targetPath ($ExpectedVolume.ToString('R',[cultureinfo]::InvariantCulture)) $material @mode
if ($LASTEXITCODE) { throw "Native receiver check failed ($LASTEXITCODE)" }
