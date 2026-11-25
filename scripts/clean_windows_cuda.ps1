param(
    [Parameter(Mandatory=$true)][string]$OriginalUserSid,
    [Parameter(Mandatory=$true)][string]$OutputDirectory
)
$ErrorActionPreference = 'Stop'
$principal = New-Object Security.Principal.WindowsPrincipal([Security.Principal.WindowsIdentity]::GetCurrent())
if (-not $principal.IsInRole([Security.Principal.WindowsBuiltInRole]::Administrator)) { throw 'Administrator approval is required.' }
New-Item -ItemType Directory -Path $OutputDirectory -Force | Out-Null
Start-Transcript -Path (Join-Path $OutputDirectory 'cleanup.log') -Force | Out-Null
$result = @{ success = $false; rebootRequired = $false; removed = @() }
try {
    $registry = 'HKLM:\SOFTWARE\Microsoft\Windows\CurrentVersion\Uninstall\*'
    $entries = @(Get-ItemProperty $registry | Where-Object { $_.DisplayName -match 'CUDA|CUDART|CUDNN' })
    $entries | Select-Object PSChildName,DisplayName,DisplayVersion,UninstallString | ConvertTo-Json -Depth 3 | Set-Content (Join-Path $OutputDirectory 'installed-before.json') -Encoding UTF8
    $userEnvironment = "Registry::HKEY_USERS\$OriginalUserSid\Environment"
    $backup = @{ machinePath = [Environment]::GetEnvironmentVariable('Path','Machine'); user = @{}; machine = @{} }
    foreach ($scope in @('Machine')) {
        foreach ($entry in [Environment]::GetEnvironmentVariables($scope).GetEnumerator()) {
            if ($entry.Key -match '^CUDA_(PATH.*|HOME|CACHE_MAXSIZE)$') { $backup.machine[$entry.Key] = $entry.Value }
        }
    }
    $userKey = Get-Item $userEnvironment
    foreach ($name in $userKey.GetValueNames()) {
        if ($name -eq 'Path' -or $name -match '^CUDA_(PATH.*|HOME|CACHE_MAXSIZE)$') { $backup.user[$name] = $userKey.GetValue($name) }
    }
    $backup | ConvertTo-Json -Depth 4 | Set-Content (Join-Path $OutputDirectory 'environment-before.json') -Encoding UTF8
    $dll = 'C:\Program Files\NVIDIA Corporation\Installer2\InstallerCore\NVI2.DLL'
    $signature = Get-AuthenticodeSignature $dll
    if ($signature.Status -ne 'Valid' -or $signature.SignerCertificate.Subject -notmatch 'NVIDIA') { throw 'NVIDIA uninstaller signature is not valid.' }
    $packages = @('cudnn_dev_cuda12.9_9.20','cudnn_dev_cuda13.2_9.20','cudnn_samples_9.20','cudnn_cuda12.9_9.20','cudnn_cuda13.2_9.20','CUDAToolkit_12.8','CUDAToolkit_13.1')
    foreach ($package in $packages) {
        $target = @($entries | Where-Object { $_.PSChildName.EndsWith('_' + $package) })
        if ($target.Count -eq 0) { continue }
        Write-Output "Uninstalling $package"
        $arguments = '"' + $dll + '",UninstallPackage ' + $package + ' -silent -n'
        $process = Start-Process -FilePath 'C:\Windows\SysWOW64\RunDll32.EXE' -ArgumentList $arguments -Wait -PassThru
        Write-Output "Exit code: $($process.ExitCode)"
        if ($process.ExitCode -notin @(0,1)) { throw "NVIDIA uninstall failed for $package with code $($process.ExitCode)" }
        if ($process.ExitCode -eq 1) { $result.rebootRequired = $true }
        $result.removed += $package
    }
    $remaining = @(Get-ItemProperty $registry | Where-Object { $_.DisplayName -match '^(NVIDIA CUDA|CUDA |CUDART |CUDNN )' })
    $remaining | Select-Object DisplayName,DisplayVersion | ConvertTo-Json | Set-Content (Join-Path $OutputDirectory 'remaining.json') -Encoding UTF8
    if ($remaining.Count) { throw 'CUDA components remain registered; see remaining.json. No installation directories were manually deleted.' }
    $pattern = 'NVIDIA GPU Computing Toolkit[\\/]CUDA|NVIDIA[\\/]CUDNN'
    $machinePath = [Environment]::GetEnvironmentVariable('Path','Machine')
    $cleanPath = ($machinePath.Split(';') | Where-Object { $_ -and $_ -notmatch $pattern }) -join ';'
    [Environment]::SetEnvironmentVariable('Path',$cleanPath,'Machine')
    foreach ($name in $backup.machine.Keys) { [Environment]::SetEnvironmentVariable($name,$null,'Machine') }
    if ($backup.user.ContainsKey('Path')) {
        $cleanUserPath = ($backup.user.Path.Split(';') | Where-Object { $_ -and $_ -notmatch $pattern }) -join ';'
        Set-ItemProperty -Path $userEnvironment -Name Path -Value $cleanUserPath
    }
    foreach ($name in $backup.user.Keys) {
        if ($name -ne 'Path') { Remove-ItemProperty -Path $userEnvironment -Name $name }
    }
    $result.success = $true
    Write-Output 'Windows CUDA Toolkits/cuDNN removed. Windows NVIDIA display driver retained. No reboot performed.'
} catch {
    $result.error = $_.Exception.Message
    Write-Output $result.error
} finally {
    $result | ConvertTo-Json -Depth 4 | Set-Content (Join-Path $OutputDirectory 'result.json') -Encoding UTF8
    Stop-Transcript | Out-Null
}
if (-not $result.success) { exit 1 }
exit 0
