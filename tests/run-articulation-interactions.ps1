param(
    [string]$Executable = "$PSScriptRoot/../build-td1/Release/PxwArticulationInteractionTests.exe",
    [ValidateRange(30, 100000)][int]$Frames = 3000
)

# Every mismatch is a failure, including diagnostic solver/cache configurations.
$failedCases = 0
$totalCases = 0
foreach ($tgs in @($false, $true)) {
    foreach ($pcm in @($false, $true)) {
        foreach ($floating in @($false, $true)) {
            foreach ($scenario in @('baseline', 'equal', 'unequal', 'correction', 'disabled')) {
                $caseArgs = @('--frames', "$Frames")
                if ($tgs) { $caseArgs += '--tgs' }
                if ($pcm) { $caseArgs += '--pcm' }
                if ($floating) { $caseArgs += '--floating' }
                if ($scenario -eq 'unequal') { $caseArgs += @('--lead-b', '8') }
                if ($scenario -in @('equal', 'correction', 'disabled')) {
                    $caseArgs += @('--lead-a', '6', '--lead-b', '6')
                }
                if ($scenario -in @('correction', 'disabled')) { $caseArgs += '--wrong-prediction' }
                if ($scenario -eq 'disabled') { $caseArgs += '--no-collision' }
                & $Executable @caseArgs
                $totalCases++
                if ($LASTEXITCODE -ne 0) { $failedCases++ }
            }
        }
    }
}
Write-Output "Articulation interaction matrix: $totalCases cases, $failedCases failures, $Frames confirmed ticks per case."
if ($failedCases -ne 0) { exit 1 }
exit 0
