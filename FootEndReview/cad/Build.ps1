param(
    [Parameter(Mandatory=$true)][int]$SolidWorksProcessId,
    [ValidateSet("Snapshot","Build","VerifyPair","VerifyRobot","Measure")][string]$Stage="VerifyPair",
    [string]$SnapshotDirectory=(Join-Path $env:TEMP "FE_current_snapshot"),
    [string]$NativeDirectory=(Join-Path $PSScriptRoot "SolidWorks")
)
$ErrorActionPreference="Stop"
$process=Get-Process -Id $SolidWorksProcessId
if($process.ProcessName -ne "SLDWORKS"){throw "Select a SOLIDWORKS process."}
$install=Split-Path $process.Path
$work=New-Item -ItemType Directory -Path (Join-Path $env:TEMP ([guid]::NewGuid().ToString("N")))
$refs=foreach($name in "SolidWorks.Interop.sldworks.dll","SolidWorks.Interop.swconst.dll"){
    $dll=Copy-Item (Join-Path $install $name) $work.FullName -PassThru
    "/reference:"+$dll.FullName
}
$src=switch($Stage){"Snapshot"{"Snapshot"} "Build"{"BuildNative"} "VerifyPair"{"CompareStates"} "VerifyRobot"{"CheckRobot"} "Measure"{"Measure"}}
$exe=Join-Path $work.FullName ($src+".exe")
$session=(Resolve-Path (Join-Path $PSScriptRoot "../../solidworks/MagneticDock/Native/SolidWorksSession.cs")).Path
& "$env:WINDIR/Microsoft.NET/Framework64/v4.0.30319/csc.exe" /nologo /reference:System.Xml.Linq.dll $refs "/out:$exe" (Join-Path $PSScriptRoot ($src+".cs")) $session
if($LASTEXITCODE){throw "Failed to compile the verification helper."}
$base=(Resolve-Path (Join-Path $PSScriptRoot "../../solidworks/CF12Compact")).Path
if($Stage -eq "Snapshot"){
    foreach($model in "CC_Distal.SLDASM","../MagneticDock/Iterations/RT28AU/RT28AU_Docking_Pair.SLDASM"){
        & $exe $SolidWorksProcessId $SnapshotDirectory (Resolve-Path (Join-Path $base $model)).Path
        if($LASTEXITCODE){throw "Snapshot failed for $model"}
    }
} elseif($Stage -eq "Build"){
    & $exe $SolidWorksProcessId $NativeDirectory $base $SnapshotDirectory
    if($LASTEXITCODE){throw "Native generation or assembly check failed."}
} elseif($Stage -eq "VerifyRobot"){
    & $exe $SolidWorksProcessId $NativeDirectory (Join-Path $base "full_layout.xml")
    if($LASTEXITCODE){throw "Robot poses differ from the baseline."}
} elseif($Stage -eq "Measure"){
    & $exe $SolidWorksProcessId $NativeDirectory
    if($LASTEXITCODE){throw "Native part measurement failed."}
} else{
    & $exe $SolidWorksProcessId (Join-Path $NativeDirectory "FE_docking_pair.SLDASM") $SnapshotDirectory (Join-Path $NativeDirectory "pair_pose_check.csv")
    if($LASTEXITCODE){throw "Stored configurations differ from the source pose inventory."}
}
