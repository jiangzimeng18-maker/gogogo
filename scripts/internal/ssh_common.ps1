Set-StrictMode -Version 2.0

# 烧录入口内部使用的 SSH、TCP 预检和原生命令执行工具。
# 本文件不保存凭据，也不单独发起部署或修改机器人状态。
function Get-SystemOpenSshTool {
    [CmdletBinding()]
    param(
        [Parameter(Mandatory = $true)]
        [ValidateSet('ssh', 'scp', 'sftp')]
        [string]$Name
    )

    $systemDirectory = if ([Environment]::Is64BitOperatingSystem -and -not [Environment]::Is64BitProcess) {
        Join-Path $env:WINDIR 'Sysnative\OpenSSH'
    } else {
        Join-Path $env:WINDIR 'System32\OpenSSH'
    }
    $toolPath = Join-Path $systemDirectory ($Name + '.exe')
    if (-not (Test-Path -LiteralPath $toolPath -PathType Leaf)) {
        throw "找不到 Windows 系统 OpenSSH 工具：$toolPath"
    }
    return (Resolve-Path -LiteralPath $toolPath).Path
}

function Get-RobotSshOptions {
    [CmdletBinding()]
    param(
        [string]$IdentityFile = ''
    )

    $options = @(
        '-o', 'BatchMode=yes',
        '-o', 'ConnectTimeout=8',
        '-o', 'ConnectionAttempts=2',
        '-o', 'ServerAliveInterval=15',
        '-o', 'ServerAliveCountMax=3',
        '-o', 'TCPKeepAlive=yes'
    )
    if ($IdentityFile) {
        $resolvedIdentity = (Resolve-Path -LiteralPath $IdentityFile -ErrorAction Stop).Path
        $options += @('-o', 'IdentitiesOnly=yes', '-i', $resolvedIdentity)
    }
    return $options
}

function Invoke-NativeCommandCapture {
    [CmdletBinding()]
    param(
        [Parameter(Mandatory = $true)][string]$FilePath,
        [Parameter(Mandatory = $true)][string[]]$ArgumentList,
        [string]$StandardInputText,
        [switch]$HasStandardInput
    )

    # Windows PowerShell 5 会在 ErrorActionPreference=Stop 时把原生命令的 stderr
    # 提前升级为终止异常，导致调用方来不及读取真实退出码。这里统一降为 Continue，
    # 同时把 stdout/stderr 和退出码成套返回；PowerShell 7 也沿用同一条路径。
    $previousErrorActionPreference = $ErrorActionPreference
    $ErrorActionPreference = 'Continue'
    try {
        if ($HasStandardInput) {
            # Windows PowerShell 5 会按 Console.InputEncoding 向原生命令 stdin
            # 写入 UTF-8 BOM。临时固定为无 BOM UTF-8，避免 Base64 首字节被污染；
            # 原生命令仍会追加 CRLF，由远端接收器显式移除。
            $previousConsoleInputEncoding = [Console]::InputEncoding
            [Console]::InputEncoding = New-Object System.Text.UTF8Encoding($false)
            try {
                $output = $StandardInputText | & $FilePath @ArgumentList 2>&1
                $exitCode = $LASTEXITCODE
            } finally {
                [Console]::InputEncoding = $previousConsoleInputEncoding
            }
        } else {
            $output = & $FilePath @ArgumentList 2>&1
            $exitCode = $LASTEXITCODE
        }
    } finally {
        $ErrorActionPreference = $previousErrorActionPreference
    }

    return [pscustomobject]@{
        ExitCode = $exitCode
        Output   = @($output)
    }
}

function Invoke-NativeCommandChecked {
    [CmdletBinding()]
    param(
        [Parameter(Mandatory = $true)][string]$FilePath,
        [Parameter(Mandatory = $true)][string[]]$ArgumentList,
        [string]$FailureKind = 'NATIVE_COMMAND'
    )

    $result = Invoke-NativeCommandCapture -FilePath $FilePath -ArgumentList $ArgumentList
    foreach ($line in $result.Output) {
        Write-Host $line.ToString()
    }
    if ($result.ExitCode -ne 0) {
        throw "${FailureKind}：命令退出码为 $($result.ExitCode)：$FilePath $($ArgumentList -join ' ')"
    }
}

function Invoke-RobotRemoteScript {
    [CmdletBinding()]
    param(
        [Parameter(Mandatory = $true)][string]$SshPath,
        [Parameter(Mandatory = $true)][string[]]$SshOptions,
        [Parameter(Mandatory = $true)][string]$RemoteHost,
        [Parameter(Mandatory = $true)][string]$ScriptText,
        [string]$FailureKind = 'REMOTE_COMMAND'
    )

    $scriptBytes = [System.Text.Encoding]::UTF8.GetBytes($ScriptText)
    $encodedScript = [System.Convert]::ToBase64String($scriptBytes)
    # PowerShell 向原生命令 stdin 追加 CRLF；GNU base64 会把 CR 视为非法输入，
    # 却仍可能把已解码脚本交给后级 Bash，造成“执行成功但解码报错”。远端先用
    # 八进制写法移除 CR/LF，避开 PowerShell 5 对内层双引号的重组，再由 pipefail
    # 保留 tr、base64 或脚本任一阶段的失败码。
    $remoteCommand = 'bash -o pipefail -c ''tr -d \\015\\012 | base64 -d | bash'''
    $result = Invoke-NativeCommandCapture `
        -FilePath $SshPath `
        -ArgumentList ($SshOptions + @($RemoteHost, $remoteCommand)) `
        -StandardInputText $encodedScript `
        -HasStandardInput
    if ($result.ExitCode -ne 0) {
        $details = (($result.Output | ForEach-Object { $_.ToString() }) -join [Environment]::NewLine).Trim()
        if (-not $details) {
            $details = '远端没有返回错误文本。'
        }
        throw "${FailureKind}：SSH 远端脚本退出码为 $($result.ExitCode)。$([Environment]::NewLine)$details"
    }
    return $result.Output
}

function Get-ExpandedSshConfiguration {
    [CmdletBinding()]
    param(
        [Parameter(Mandatory = $true)][string]$SshPath,
        [Parameter(Mandatory = $true)][string[]]$SshOptions,
        [Parameter(Mandatory = $true)][string]$RemoteHost
    )

    $result = Invoke-NativeCommandCapture -FilePath $SshPath -ArgumentList ($SshOptions + @('-G', $RemoteHost))
    if ($result.ExitCode -ne 0) {
        throw "SSH_CONFIG：无法展开 SSH 配置：$($result.Output -join ' ')"
    }

    $configuration = @{}
    foreach ($lineObject in $result.Output) {
        $line = $lineObject.ToString()
        if ($line -match '^([^ ]+)\s+(.+)$') {
            $key = $Matches[1].ToLowerInvariant()
            if (-not $configuration.ContainsKey($key)) {
                $configuration[$key] = $Matches[2]
            }
        }
    }
    return $configuration
}

function Test-TcpPortFast {
    [CmdletBinding()]
    param(
        [Parameter(Mandatory = $true)][string]$ComputerName,
        [Parameter(Mandatory = $true)][int]$Port,
        [int]$TimeoutMilliseconds = 3500
    )

    $client = New-Object System.Net.Sockets.TcpClient
    try {
        $task = $client.ConnectAsync($ComputerName, $Port)
        if (-not $task.Wait($TimeoutMilliseconds)) {
            return $false
        }
        return $client.Connected
    } catch {
        return $false
    } finally {
        $client.Dispose()
    }
}

function Get-LocalIpv4Addresses {
    [CmdletBinding()]
    param()

    if (-not (Get-Command Get-NetIPAddress -ErrorAction SilentlyContinue)) {
        return @()
    }
    return @(
        Get-NetIPAddress -AddressFamily IPv4 -ErrorAction SilentlyContinue |
            Where-Object {
                $_.IPAddress -ne '127.0.0.1' -and
                $_.IPAddress -notlike '169.254.*' -and
                $_.AddressState -ne 'Tentative'
            } |
            Select-Object -ExpandProperty IPAddress -Unique
    )
}

function Test-RobotSshPreflight {
    [CmdletBinding()]
    param(
        [Parameter(Mandatory = $true)][string]$SshPath,
        [Parameter(Mandatory = $true)][string[]]$SshOptions,
        [Parameter(Mandatory = $true)][string]$RemoteHost
    )

    if ($RemoteHost -notmatch '^(?!-)[A-Za-z0-9_.:-]+$') {
        throw "SSH_CONFIG：RemoteHost 含有不受支持的字符：$RemoteHost"
    }

    $configuration = Get-ExpandedSshConfiguration -SshPath $SshPath -SshOptions $SshOptions -RemoteHost $RemoteHost
    $hostName = if ($configuration.ContainsKey('hostname')) { $configuration['hostname'] } else { $RemoteHost }
    $port = if ($configuration.ContainsKey('port')) { [int]$configuration['port'] } else { 22 }
    $user = if ($configuration.ContainsKey('user')) { $configuration['user'] } else { '' }
    $identityFile = if ($configuration.ContainsKey('identityfile')) { $configuration['identityfile'] } else { '' }
    $localAddresses = @(Get-LocalIpv4Addresses)

    if (-not (Test-TcpPortFast -ComputerName $hostName -Port $port)) {
        $localText = if ($localAddresses.Count -gt 0) { $localAddresses -join ', ' } else { '未取得有效 IPv4 地址' }
        $networkHint = if ($hostName -like '192.168.10.*' -and -not ($localAddresses | Where-Object { $_ -like '192.168.10.*' })) {
            '本机不在 192.168.10.0/24；请先连接 606-robot-5g 或建立明确路由。'
        } else {
            '请检查机器人电源、AP、DHCP 地址和 TCP 22。'
        }
        throw "NETWORK：无法在 3.5 秒内连接 ${hostName}:${port}。本机 IPv4：${localText}。${networkHint}"
    }

    $probeResult = Invoke-NativeCommandCapture -FilePath $SshPath -ArgumentList ($SshOptions + @($RemoteHost, 'true'))
    if ($probeResult.ExitCode -ne 0) {
        $details = (($probeResult.Output | ForEach-Object { $_.ToString() }) -join [Environment]::NewLine).Trim()
        throw "SSH_AUTH_OR_PROTOCOL：TCP ${hostName}:${port} 可达，但 BatchMode SSH 失败。$([Environment]::NewLine)$details"
    }

    return [pscustomobject]@{
        Alias         = $RemoteHost
        HostName      = $hostName
        Port          = $port
        User          = $user
        IdentityFile  = $identityFile
        LocalIpv4     = $localAddresses
        OpenSshClient = $SshPath
    }
}
