param(
    [string]$Executable = "$PSScriptRoot/../build-td1/Release/PxwArticulationInteractionTests.exe",
    [ValidateRange(600, 100000)][int]$Frames = 3000
)

# Both self-collision and inter-humanoid collision remain enabled in every case.
$failedCases = 0
$totalCases = 0
foreach ($tgs in @($false, $true)) {
    foreach ($pcm in @($false, $true)) {
        foreach ($friction in @('0', '0.5')) {
            foreach ($scenario in @('baseline', 'unequal', 'correction')) {
                $caseArgs = @('--humanoid', '--hz', '120', '--frames', "$Frames", '--friction', $friction)
                if ($tgs) { $caseArgs += '--tgs' }
                if ($pcm) { $caseArgs += '--pcm' }
                if ($scenario -eq 'unequal') { $caseArgs += @('--lead-b', '8') }
                if ($scenario -eq 'correction') { $caseArgs += @('--lead-a', '6', '--lead-b', '6', '--wrong-prediction') }
                & $Executable @caseArgs
                $totalCases++
                if ($LASTEXITCODE -ne 0) { $failedCases++ }
            }
        }
    }
}
Write-Output "Humanoid interaction matrix: $totalCases cases, $failedCases failures, $Frames confirmed ticks per case."
if ($failedCases -ne 0) { exit 1 }
exit 0
