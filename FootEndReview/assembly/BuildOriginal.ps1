param([Parameter(Mandatory=$true)][int]$SolidWorksProcessId)
$ErrorActionPreference="Stop"
$root=(Resolve-Path (Join-Path $PSScriptRoot "../..")).Path
$build=New-Item -ItemType Directory (Join-Path $env:TEMP ([guid]::NewGuid().ToString("N")))
$sw=Get-Process -Id $SolidWorksProcessId
$ref=Copy-Item -LiteralPath (Join-Path (Split-Path $sw.Path) "SolidWorks.Interop.sldworks.dll") -Destination $build.FullName -PassThru
$csc="$env:WINDIR/Microsoft.NET/Framework64/v4.0.30319/csc.exe"
$exe=Join-Path $build.FullName "OriginalFootReview.exe"
& $csc /nologo /debug:pdbonly /main:OriginalFootReview /reference:System.Xml.Linq.dll "/reference:$($ref.FullName)" "/out:$exe" (Join-Path $PSScriptRoot "OriginalFootReview.cs") (Join-Path $root "FootEndReview/cad/BuildNative.cs") (Join-Path $root "solidworks/MagneticDock/Native/SolidWorksSession.cs")
if($LASTEXITCODE){throw "C# compilation failed"}
$frames=(Get-Content (Join-Path $root "solidworks/OriginalEnvelope/baseline.json") -Raw|ConvertFrom-Json).neutral_link_to_base_transforms_mm
$data=[System.Collections.Generic.List[string]]::new()
$data.Add("OE_Body_sphere,1,0,0,0,1,0,0,0,1,0,0,0,1,0,0,0")
foreach($leg in 1..4){
 foreach($type in "upper","lower"){
  $m=$frames.("leg_"+$leg+"_"+$type)
  $v=@(foreach($c in 0..2){foreach($r in 0..2){$m[$r][$c]}};foreach($r in 0..2){$m[$r][3]/1000};1;0;0;0)
  $kind=if($type -eq "upper"){"OE_Upper_cylinder"}else{"lower"}
  $data.Add($kind+","+($v -join ","))
 }
}
$csv=Join-Path $build.FullName "poses.csv";[IO.File]::WriteAllLines($csv,$data)
& $exe $SolidWorksProcessId $root "$env:ProgramData/SOLIDWORKS/SOLIDWORKS 2025/templates/gb_assembly.asmdot" $csv
if($LASTEXITCODE){throw "Native audit failed ($LASTEXITCODE)"}
