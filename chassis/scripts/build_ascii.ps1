[CmdletBinding()]
param(
    [ValidateSet("configure", "build", "clean", "download-dap", "download-jlink")]
    [string]$Action = "build",
    [ValidateSet("Debug", "Release", "RelWithDebInfo", "MinSizeRel")]
    [string]$BuildType = "Debug"
)

# GNU ld on Windows can return an uninformative exit code 5 when a linker
# script/output path contains non-ASCII characters.  Reuse the same temporary
# ASCII drive mapping as the gimbal project; no sources or outputs are copied.
$ErrorActionPreference = "Stop"
$project = Split-Path -Parent $PSScriptRoot
$framework = Split-Path -Parent $project
$drive = $null
$mapped = $false
try {
    foreach ($candidate in @("Z:", "Y:", "X:", "W:", "V:", "U:", "T:")) {
        $name = $candidate.TrimEnd(":")
        if (-not (Get-PSDrive -Name $name -ErrorAction SilentlyContinue)) {
            $drive = $candidate
            break
        }
    }
    if (-not $drive) { throw "No free temporary drive letter is available" }
    cmd /c "subst $drive `"$framework`"" | Out-Null
    $mapped = $true
    & "$drive\chassis\scripts\project.ps1" -Action $Action -BuildType $BuildType
}
finally {
    if ($mapped) { cmd /c "subst $drive /D" | Out-Null }
}
