[CmdletBinding()]
param(
    [Parameter(Mandatory)][string]$Study,
    [Parameter(Mandatory)][string]$Drive,
    [Parameter(Mandatory)][string]$OutputDirectory,
    [string]$PreviousHook,
    [string]$ReuseStudy,
    [int]$SolidWorksProcessId
)
$ErrorActionPreference='Stop'
$dock=(Resolve-Path (Join-Path $PSScriptRoot '..')).Path
$cad=(Resolve-Path (Join-Path $dock '..\..\swarm-bots\.venv\Scripts\python.exe')).Path
$outputPath=[IO.Path]::GetFullPath($OutputDirectory)
$work=New-Item -ItemType Directory -Path (Join-Path $env:TEMP ([guid]::NewGuid().ToString('N')))
$sourceArgs=@()
if($ReuseStudy){$sourceArgs+=@('--reuse',(Resolve-Path -LiteralPath $ReuseStudy).Path)}
& $cad (Join-Path $PSScriptRoot 'candidate_manifest.py') --study $Study --drive $Drive --output $outputPath --work $work.FullName @sourceArgs
if($LASTEXITCODE){throw 'Manifest preparation failed'}
$install=Split-Path (Get-Process SLDWORKS | Select-Object -First 1).Path
$references=foreach ($name in 'SolidWorks.Interop.sldworks.dll','SolidWorks.Interop.swconst.dll'){
    $item=Copy-Item -LiteralPath (Join-Path $install $name) -Destination $work.FullName -PassThru
    '/reference:'+$item.FullName
}
$exe=Join-Path $work.FullName 'CandidateAssembly.exe'
& "$env:WINDIR\Microsoft.NET\Framework64\v4.0.30319\csc.exe" /nologo /target:exe $references "/out:$exe" (Join-Path $PSScriptRoot 'CandidateAssembly.cs') (Join-Path $PSScriptRoot 'SolidWorksSession.cs')
if($LASTEXITCODE){throw 'Native builder compilation failed'}
$template=Join-Path $env:ProgramData 'SOLIDWORKS\SOLIDWORKS 2025\templates\gb_assembly.asmdot'
$extra=@()
if($PreviousHook){$extra=@((Resolve-Path -LiteralPath $PreviousHook).Path)}
$priorPid=$env:MAGDOCK_ASSEMBLY_SW_PID
try {
    $env:MAGDOCK_ASSEMBLY_SW_PID=[string]$SolidWorksProcessId
    & $exe $dock $outputPath $work.FullName $template @extra
} finally {$env:MAGDOCK_ASSEMBLY_SW_PID=$priorPid}
if($LASTEXITCODE){
    $backup=Join-Path $work.FullName 'original_head.SLDASM'
    if($PreviousHook -and (Test-Path -LiteralPath $backup)){
        $head=Join-Path $outputPath ((Split-Path -Leaf $outputPath)+'_Common_Head.SLDASM')
        Copy-Item -LiteralPath $backup -Destination $head -Force
    }
    throw 'Candidate assembly generation or validation failed'
}
