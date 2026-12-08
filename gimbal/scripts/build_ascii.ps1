[CmdletBinding()]
param(
    [ValidateSet("configure", "build", "clean", "download-dap", "download-jlink")]
    [string]$Action = "build",
    [ValidateSet("Debug", "Release", "RelWithDebInfo", "MinSizeRel")]
    [string]$BuildType = "Release"
)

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
    if (-not $drive) {
        throw "No free temporary drive letter is available"
    }
    cmd /c "subst $drive `"$framework`"" | Out-Null
    $mapped = $true
    & "$drive\gimbal\scripts\project.ps1" -Action $Action -BuildType $BuildType
}
finally {
    if ($mapped) {
        cmd /c "subst $drive /D" | Out-Null
    }
}
