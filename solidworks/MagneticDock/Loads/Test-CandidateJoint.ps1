[CmdletBinding()]
param(
    [Parameter(Mandatory)][string]$Candidate,
    [ValidateSet('shared','0','1','2')][string]$GuidePath='shared',
    [ValidateSet('tension','compression')][string]$Witness='tension',
    [string]$BearingDirectory,
    [string]$OutputDirectory
)
$ErrorActionPreference='Stop'
$folder=(Resolve-Path -LiteralPath $Candidate).Path
$proof=Join-Path $folder 'Proof'
$dock=Split-Path $PSScriptRoot
$cad=(Resolve-Path (Join-Path $dock '../../swarm-bots/.venv/Scripts/python.exe')).Path
$fem=Join-Path $env:TEMP 'magdock-strength-fem/Scripts/python.exe'
if(!$BearingDirectory){$BearingDirectory=Join-Path $folder 'Dual_x_240'}
$manifest=Get-Content -Raw -LiteralPath (Join-Path $proof 'Loads/cad_inputs.json') | ConvertFrom-Json
$model=Join-Path $folder 'model.json'
$inputs=Get-Content -Raw -LiteralPath (Join-Path $BearingDirectory 'inputs.json') | ConvertFrom-Json
if($inputs.'model.json' -ne (Get-FileHash -LiteralPath $model).Hash -or $inputs.'receiver_plate.step' -ne $manifest.receiver_plate.sha256){
    throw 'The bearing solution belongs to a different model or stationary receiver.'
}
$cells=Import-Csv -LiteralPath (Join-Path $BearingDirectory 'contact_cells.csv')
if(@($cells.profile | Sort-Object -Unique).Count -ne 9){throw 'Nine solved bearing profiles are required.'}
foreach($sign in 'aligned','positive','negative'){
    $stem=Join-Path $folder ("Release_"+$sign)
    $record=Get-Content -Raw -LiteralPath ($stem+'.json') | ConvertFrom-Json
    if($record.'nominal.step' -ne $manifest.lift_rotor.sha256 -or $record.'receiver_plate.step' -ne $manifest.receiver_plate.sha256){
        throw "Different mating geometry in $sign release"
    }
    $poses=Import-Csv -LiteralPath ($stem+'.csv')
    if($poses.Count -ne 29 -or @($poses | Where-Object {
        [double]$_.self_cap_mm3 -gt 1e-6 -or [double]$_.peer_cap_mm3 -gt 1e-6 -or [double]$_.peer_rotor_mm3 -gt 1e-6
    }).Count){throw "Incomplete or interfering release in $sign"}
}
$rotor=Join-Path $dock $manifest.lift_rotor.path
$cap=Join-Path $dock $manifest.receiver_plate.path
$caseLoads=Join-Path $proof 'Loads'
$jaw=Join-Path $proof 'compression_jaw_overlap.csv'
& $cad (Join-Path $PSScriptRoot 'guide_engagement.py') $proof
if($LASTEXITCODE){throw 'Guide penetration check failed'}
& $cad (Join-Path $dock 'Geometry/compression_rim.py') $cap (Join-Path $proof 'compression_rim.csv')
if($LASTEXITCODE){throw 'Receiver rim calculation failed'}
& $cad (Join-Path $dock 'Geometry/opposed_jaw_overlap.py') $rotor $cap $jaw --height 52.854
if($LASTEXITCODE){throw 'Compression jaw calculation failed'}
& $cad (Join-Path $PSScriptRoot 'seat_centroid_bounds.py') $caseLoads --radii 3.96 5.95
if($LASTEXITCODE){throw 'Wrench calculation failed'}
& $fem (Join-Path $PSScriptRoot 'rim_reactions.py') $caseLoads $BearingDirectory (Join-Path $proof 'SeatedPair/full_head_check.json') --jaw-table $jaw
if($LASTEXITCODE){throw 'Contact witness calculation failed'}
& (Join-Path $PSScriptRoot 'Test-ElasticJoint.ps1') -Candidate $folder -GuidePath $GuidePath -Witness $Witness -OwnGuides -OutputDirectory $OutputDirectory
