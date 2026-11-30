# Verify the R23 STEP files against their export manifest before CAD import.
[CmdletBinding()]
param(
    [string]$PartDirectory
)

$ErrorActionPreference = 'Stop'
if (!$PartDirectory) {
    $PartDirectory = Join-Path $PSScriptRoot '../runs/mechanical_design_300g/r23_first_article'
}
$manifest = Join-Path $PartDirectory 'first_article_parts.csv'
$parts = @(Import-Csv -LiteralPath $manifest -Encoding UTF8)
if ($parts.Count -ne 43 -or @($parts.step | Sort-Object -Unique).Count -ne 43) {
    throw "Expected 43 distinct STEP files in $manifest."
}

foreach ($part in $parts) {
    $step = Join-Path $PartDirectory $part.step
    $digest = Get-FileHash -LiteralPath $step -Algorithm SHA256
    if ($digest.Hash -ne $part.step_sha256) {
        throw "R23 STEP digest mismatch: $step"
    }
}

Write-Output "Verified $($parts.Count) R23 STEP files against $manifest"
