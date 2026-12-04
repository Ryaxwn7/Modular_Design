[CmdletBinding()]
param(
    [Parameter(Mandatory)][string]$Candidate,
    [string]$ComparisonLoad,
    [ValidateSet('shared','0','1','2')][string]$GuidePath='shared',
    [ValidateSet('tension','compression')][string]$Witness='tension',
    [double]$Mesh=0.15,
    [double]$FaceMesh=0.062,
    [switch]$OwnGuides,
    [double]$GuideBandFraction=(1.0/3.0),
    [string]$Python=(Join-Path $env:TEMP 'magdock-strength-fem/Scripts/python.exe'),
    [string]$OutputDirectory
)
$ErrorActionPreference='Stop'
$candidatePath=(Resolve-Path -LiteralPath $Candidate).Path
$argsForPython=@('--guide-path',$GuidePath,'--front-sectors','18','--elastic-seats','--face-errors',
    '--witness',$Witness,'--mesh',$Mesh.ToString('R',[cultureinfo]::InvariantCulture),
    '--face-mesh',$FaceMesh.ToString('R',[cultureinfo]::InvariantCulture))
$studyName='ElasticSeats'
if($ComparisonLoad){
    $reference=(Resolve-Path -LiteralPath $ComparisonLoad).Path
    $argsForPython+=@('--comparison-load',$reference)
    $studyName='Matched_'+(Split-Path -Leaf $reference)
}
if($OwnGuides){
    $argsForPython+=@('--own-guides','--guide-band-fraction',$GuideBandFraction.ToString('R',[cultureinfo]::InvariantCulture))
    $studyName+='_GuideBearings'
}
if(!$OutputDirectory){
    $OutputDirectory=Join-Path $candidatePath (Join-Path 'Joint' ($studyName+'_'+$Witness+'_'+$GuidePath))
}
$env:OPENBLAS_NUM_THREADS='1'
$env:OMP_NUM_THREADS='1'
$mutex=[Threading.Mutex]::new($false,'Local\MagneticDockFiniteElementSolver')
$owns=$false
try {
    try {$owns=$mutex.WaitOne()} catch [Threading.AbandonedMutexException] {$owns=$true}
    & $Python (Join-Path $PSScriptRoot 'joint_faces.py') $candidatePath $OutputDirectory @argsForPython
    if($LASTEXITCODE){throw "Elastic joint calculation failed ($LASTEXITCODE)"}
} finally {
    if($owns){$mutex.ReleaseMutex()}
    $mutex.Dispose()
}
