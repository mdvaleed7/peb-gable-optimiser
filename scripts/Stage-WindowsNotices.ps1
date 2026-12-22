param([Parameter(Mandatory)][string]$OutputRoot)

$ErrorActionPreference = 'Stop'
$repo = Split-Path -Parent $PSScriptRoot
$cli = Get-Content -LiteralPath (Join-Path $repo 'src-dotnet/PebOptimiser.Cli/obj/project.assets.json') -Raw |
    ConvertFrom-Json -AsHashtable
$ui = Get-Content -LiteralPath (Join-Path $repo 'src-dotnet/PebOptimiser.Ui/obj/project.assets.json') -Raw |
    ConvertFrom-Json -AsHashtable
$packageRoots = @($cli.packageFolders.Keys) + @($ui.packageFolders.Keys) | Sort-Object -Unique
$out = (Resolve-Path -LiteralPath $OutputRoot).Path
$legal = Join-Path $out 'licenses'
New-Item -Path $legal -ItemType Directory -Force | Out-Null

function Copy-Notices([string]$Package, [string]$Version, [bool]$RequireNotices) {
    $source = $null
    foreach ($base in $packageRoots) {
        $p = Join-Path $base ($Package.ToLowerInvariant() + '/' + $Version)
        if (Test-Path -LiteralPath $p -PathType Container) { $source = $p; break }
    }
    if (!$source) { throw "Restored package missing for notice staging: $Package/$Version" }
    $files = @(Get-ChildItem -LiteralPath $source -File | Where-Object {
        $_.Name -match '^(LICENSE(\..*)?|THIRD[-_ ]?PARTY[-_ ]?NOTICES(\..*)?)$'
    })
    if (!($files | Where-Object Name -Match '^LICENSE') -or
        ($RequireNotices -and !($files | Where-Object Name -Match '^THIRD'))) {
        throw "Required license or notice is missing: $Package/$Version"
    }
    $to = Join-Path $legal ($Package + '-' + $Version)
    New-Item -Path $to -ItemType Directory -Force | Out-Null
    foreach ($file in $files) { Copy-Item -LiteralPath $file.FullName -Destination $to }
}
foreach ($id in @('WPF-UI', 'WPF-UI.Abstractions')) {
    $entries = @($ui.libraries.Keys | Where-Object { $_.Split('/')[0] -eq $id })
    if ($entries.Count -ne 1) { throw "Cannot identify exact UI dependency: $id" }
    Copy-Notices $id ($entries[0].Split('/')[1]) $true
}
foreach ($id in @('Microsoft.NETCore.App.Runtime.win-x64', 'Microsoft.WindowsDesktop.App.Runtime.win-x64')) {
    $matched = @(foreach ($asset in @($cli, $ui)) {
        foreach ($framework in $asset.project.frameworks.Values) {
            foreach ($item in $framework.downloadDependencies) {
                if ($item.name -eq $id -and $item.version -match '^\[([^,]+),\s*\1\]$') { $Matches[1] }
            }
        }
    })
    $versions = @($matched | Sort-Object -Unique)
    if ($versions.Count -ne 1) { throw "Cannot identify exact restored Windows runtime: $id" }
    Copy-Notices $id $versions[0] ($id -eq 'Microsoft.NETCore.App.Runtime.win-x64')
}
$sumFile = Join-Path $out 'SHA256SUMS.txt'
$lines = Get-ChildItem -LiteralPath $out -Recurse -File | Where-Object FullName -NE $sumFile |
    Sort-Object FullName | ForEach-Object {
        (Get-FileHash -LiteralPath $_.FullName -Algorithm SHA256).Hash.ToLowerInvariant() + '  ' +
            [IO.Path]::GetRelativePath($out, $_.FullName).Replace('\', '/')
    }
[IO.File]::WriteAllLines($sumFile, [string[]]$lines)
