[CmdletBinding()]
param(
    [Parameter(Mandatory)][string]$Candidate,
    [string]$OutputDirectory,
    [string]$Python=(Join-Path $env:TEMP 'magdock-strength-fem/Scripts/python.exe'),
    [double]$Load=64.0,
    [double]$Mesh=0.130,
    [double]$FaceMesh=0.043,
    [double]$KeyDepth=0.0445,
    [ValidateCount(5,5)][double[]]$ReceiverLocalMesh,
    [ValidateSet(5,6)][int]$SurfaceAlgorithm,
    [string]$ReuseMesh,
    [switch]$MeshOnly,
    [string]$Solver=(Join-Path $PSScriptRoot 'mating_contact.py')
)
$ErrorActionPreference='Stop'
$folder=(Resolve-Path -LiteralPath $Candidate).Path
$model=Join-Path $folder 'model.json'
$settings=Get-Content -LiteralPath $model -Raw | ConvertFrom-Json
$rotor=Join-Path (Split-Path (Join-Path $PSScriptRoot $settings.rotor)) 'mesh_limit.step'
if(!$OutputDirectory){$OutputDirectory=Join-Path $folder 'Dual_x_240'}
$parameters=@('--model',$model,'--output',$OutputDirectory,'--active-site','240','--passive-site','240',
    '--formed-rotor',$rotor,'--mesh',$Mesh.ToString('R',[cultureinfo]::InvariantCulture),
    '--face-mesh',$FaceMesh.ToString('R',[cultureinfo]::InvariantCulture),'--radial-cells','5','--arc-cells','15',
    '--radial-offset','-.064','--tangential-offset','.020','--roll','.16','--load',$Load.ToString('R',[cultureinfo]::InvariantCulture),
    '--shear-xy','5.4','0','--distributed-stops','--master-side','receiver','--beta-cap',
    '--rotor-alloy',(Join-Path $PSScriptRoot 'rotor_alloy_comparison.json'),'--vertex-stress','--key-depths','.080',
    $KeyDepth.ToString('R',[cultureinfo]::InvariantCulture))
if($ReceiverLocalMesh){
    $parameters+='--receiver-local-mesh'
    $parameters+=@($ReceiverLocalMesh|ForEach-Object {$_.ToString('R',[cultureinfo]::InvariantCulture)})
}
if($SurfaceAlgorithm){$parameters+=@('--receiver-surface-algorithm',[string]$SurfaceAlgorithm)}
if($ReuseMesh){$parameters+=@('--reuse-mesh',(Resolve-Path -LiteralPath $ReuseMesh).Path)}
if($MeshOnly){$parameters+='--mesh-only'}
$env:OPENBLAS_NUM_THREADS='1';$env:OMP_NUM_THREADS='1'
$mutex=[Threading.Mutex]::new($false,'Local\MagneticDockFiniteElementSolver');$owns=$false
try {
    try {$owns=$mutex.WaitOne()} catch [Threading.AbandonedMutexException] {$owns=$true}
    & $Python $Solver @parameters
    if($LASTEXITCODE){throw "Bearing-face calculation failed ($LASTEXITCODE)"}
} finally {
    if($owns){$mutex.ReleaseMutex()}
    $mutex.Dispose()
}
