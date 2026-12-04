[CmdletBinding()]
param(
    [Parameter(Mandatory)][string]$Candidate,
    [string]$Drive,
    [double]$KeyAllowance=0.030,
    [switch]$NativeAssembly
)
$ErrorActionPreference='Stop'
$dock=Split-Path $PSScriptRoot
$loads=Join-Path $dock 'Loads'
$broad=Join-Path $loads 'Qualification/BroadFit'
$folder=(Resolve-Path -LiteralPath $Candidate).Path
$p=Join-Path $folder 'Proof'
$model=Join-Path $folder 'model.json'
$settings=Get-Content -LiteralPath $model -Raw | ConvertFrom-Json
$rotor=Join-Path (Split-Path (Join-Path $loads $settings.rotor)) 'nominal.step'
$cap=Join-Path $loads $settings.cap
$back=Join-Path $loads $settings.nominal_back
$rim=Join-Path $loads $settings.rim_laser_weld
if(!$Drive){$Drive=Join-Path $dock 'DriveJournal/Root016'}
$cad=(Resolve-Path (Join-Path $dock '../../swarm-bots/.venv/Scripts/python.exe')).Path
$seating=Join-Path $p 'SeatedPair'
$caseLoads=Join-Path $p 'Loads'
& $cad (Join-Path $dock 'Geometry/check_candidate_head.py') --rotor $rotor --cap $cap --back $back --rim $rim --hardware $broad --drive (Join-Path $Drive 'drive.csv') --output $seating
if($LASTEXITCODE){throw 'Two-head geometry calculation failed'}
$result=Get-Content -LiteralPath (Join-Path $seating 'full_head_check.json') -Raw | ConvertFrom-Json
if($result.states.Count -ne 9 -or @($result.states | Where-Object positive_intersections -gt 0).Count){throw 'The nine docking states did not pass the two-head geometry check'}
& $cad (Join-Path $dock 'Geometry/key_engagement_at_stop.py') $rotor $cap (Join-Path $seating 'full_head_check.json') (Join-Path $p 'torque_key_depth.csv')
if($LASTEXITCODE){throw 'Torque key measurement failed'}
& $cad (Join-Path $loads 'candidate_loads.py') --rotor $rotor --cap $cap --drive $Drive --output $caseLoads --model $model --key-allowance $KeyAllowance --mp35n
if($LASTEXITCODE){throw 'Candidate mass and wrench calculation failed'}
& $cad (Join-Path $loads 'guide_engagement.py') $p
if($LASTEXITCODE){throw 'Guide engagement calculation failed'}
if($NativeAssembly){
    $out=Join-Path (Join-Path $dock 'Iterations') (Split-Path -Leaf $folder)
    & (Join-Path $PSScriptRoot 'BuildCandidateAssembly.ps1') -Study $p -Drive $Drive -OutputDirectory $out
}
