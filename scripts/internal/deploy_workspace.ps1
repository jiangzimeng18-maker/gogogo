[CmdletBinding()]
# 把本机餐厅赛项工作空间以事务方式部署到小车独立工作空间。
# 部署前后执行文件哈希、运行/构建门禁与失败回滚，默认保护现场地图。
param(
    [string]$RemoteHost = 'robot-606',
    [string]$RemoteRoot = '/home/bcsh/restaurant_2026_ws',
    [string]$IdentityFile = '',
    [switch]$Build,
    [ValidatePattern('^(auto|[1-9][0-9]*)$')][string]$Jobs = 'auto',
    [ValidateSet('Full', 'FieldFrame', 'Mapping')][string]$Scope = 'Full',
    [switch]$PreserveRemoteMaps,
    [switch]$PreserveRemoteRoute,
    [switch]$AllowMapOverwrite,
    [string]$ResumeDeploymentId = '',
    [switch]$LocalSelfTest
)

Set-StrictMode -Version 2.0
$ErrorActionPreference = 'Stop'
. (Join-Path $PSScriptRoot 'ssh_common.ps1')

if ($RemoteRoot -notmatch '^/home/([A-Za-z_][A-Za-z0-9_.-]*)/restaurant_2026_ws$') {
    throw "为了避免误操作，RemoteRoot 必须是 /home/<user>/restaurant_2026_ws：$RemoteRoot"
}
if ($RemoteHost -notmatch '^(?!-)[A-Za-z0-9_.:-]+$') {
    throw "RemoteHost 只能包含主机名或 IP 地址中的安全字符：$RemoteHost"
}
if ($ResumeDeploymentId -and $ResumeDeploymentId -notmatch '^\d{8}T\d{6}Z_[0-9a-f]{8}$') {
    throw "ResumeDeploymentId 格式非法：$ResumeDeploymentId"
}
if ($PreserveRemoteMaps -and $AllowMapOverwrite) {
    throw 'PreserveRemoteMaps 与 AllowMapOverwrite 语义冲突，不能同时使用。'
}

$localWorkspace = (Resolve-Path (Join-Path $PSScriptRoot '..\..')).Path

function Convert-ToPosixRelativePath {
    param(
        [Parameter(Mandatory = $true)][string]$BasePath,
        [Parameter(Mandatory = $true)][string]$FullPath
    )

    $base = [System.IO.Path]::GetFullPath($BasePath).TrimEnd('\') + '\'
    $full = [System.IO.Path]::GetFullPath($FullPath)
    if (-not $full.StartsWith($base, [System.StringComparison]::OrdinalIgnoreCase)) {
        throw "文件不在工作空间内：$full"
    }
    $relative = $full.Substring($base.Length).Replace('\', '/')
    if ($relative -match "[`r`n]") {
        throw "部署文件名不能包含换行：$relative"
    }
    return $relative
}

function Get-DeploymentFileSet {
    param(
        [Parameter(Mandatory = $true)][string]$WorkspaceRoot,
        [Parameter(Mandatory = $true)][string]$DeploymentScope
    )

    $files = New-Object System.Collections.Generic.List[System.IO.FileInfo]
    if ($DeploymentScope -eq 'Mapping') {
        # 建图定向部署包含启动器、看门狗、诊断器、雷达中点时间戳、轻量 RViz、
        # GMapping 参数和中文文档；因包含 C++ 雷达过滤器，部署后必须构建。
        # 使用逐文件事务，避免影响导航路线、地图和机械臂代码。
        $mappingFiles = @(
            'scripts/mapping.sh',
            'scripts/internal/mapping_watchdog.sh',
            'scripts/internal/mapping_teleop.py',
            'scripts/internal/verify_repository_assets.py',
            'src/restaurant_3d_clean/CMakeLists.txt',
            'src/restaurant_3d_clean/package.xml',
            'src/restaurant_3d_clean/docs/MAPPING_GUIDE.md',
            'src/restaurant_3d_clean/docs/OPERATION_GUIDE.md',
            'src/restaurant_3d_clean/docs/README.md',
            'src/restaurant_3d_clean/launch/mapping_session.launch',
            'src/restaurant_3d_clean/rviz/mapping_diagnostics.rviz',
            'src/restaurant_3d_clean/scripts/mapping_diagnostics_logger.py',
            'src/upros_lidar_filter/src/blob_lidar_filter.cpp',
            'src/upros_navigation/launch/gmapping.launch',
            'src/upros_navigation/launch/view_nav.launch'
        )
        foreach ($relativePath in $mappingFiles) {
            $path = Join-Path $WorkspaceRoot $relativePath
            if (-not (Test-Path -LiteralPath $path -PathType Leaf)) {
                throw "建图定向部署文件不存在：$relativePath"
            }
            $files.Add((Get-Item -LiteralPath $path))
        }
        return @($files | Sort-Object FullName -Unique)
    }
    if ($DeploymentScope -eq 'FieldFrame') {
        $fieldFiles = @(
            'scripts/run.sh',
            'scripts/mapping.sh',
            'scripts/internal/mapping_watchdog.sh',
            'scripts/internal/mapping_teleop.py',
            'scripts/internal/preview_field.sh',
            'scripts/internal/calibrate_field.sh',
            'scripts/internal/stop_run.sh',
            'scripts/internal/verify_repository_assets.py',
            'src/restaurant_3d_clean/CMakeLists.txt',
            'src/restaurant_3d_clean/package.xml',
            'src/restaurant_3d_clean/config/field_frame_alignment.yaml',
            'src/restaurant_3d_clean/config/localization_recovery_2026.yaml',
            'src/restaurant_3d_clean/config/manual_field_map_2026.yaml',
            'src/restaurant_3d_clean/config/navigation_route_2026.yaml',
            'src/restaurant_3d_clean/config/restaurant_2026.yaml',
            'src/restaurant_3d_clean/config/run_logging_2026.yaml',
            'src/restaurant_3d_clean/config/segment_test_5_3_6_1.yaml',
            'src/restaurant_3d_clean/include/restaurant_3d_clean/localization_matcher.hpp',
            'src/restaurant_3d_clean/include/restaurant_3d_clean/localization_recovery.hpp',
            'src/restaurant_3d_clean/include/restaurant_3d_clean/navigation_safety.hpp',
            'src/restaurant_3d_clean/include/restaurant_3d_clean/route_config.hpp',
            'src/restaurant_3d_clean/include/restaurant_3d_clean/trash_drop_region.hpp',
            'src/restaurant_3d_clean/launch/field_frame_preview.launch',
            'src/restaurant_3d_clean/launch/mapping_session.launch',
            'src/restaurant_3d_clean/launch/navigation_calibration.launch',
            'src/restaurant_3d_clean/launch/restaurant_2026.launch',
            'src/restaurant_3d_clean/launch/restaurant_navigation_only.launch',
            'src/restaurant_3d_clean/rviz/field_frame_preview.rviz',
            'src/restaurant_3d_clean/rviz/mapping_diagnostics.rviz',
            'src/restaurant_3d_clean/rviz/restaurant_full.rviz',
            'src/restaurant_3d_clean/scripts/field_asset_validator.py',
            'src/restaurant_3d_clean/scripts/generate_manual_field_map.py',
            'src/restaurant_3d_clean/scripts/mapping_diagnostics_logger.py',
            'src/restaurant_3d_clean/scripts/navigation_field_calibrator.py',
            'src/restaurant_3d_clean/scripts/plot_trajectory_on_map.py',
            'src/restaurant_3d_clean/scripts/restaurant_field_frame_aligner.py',
            'src/restaurant_3d_clean/scripts/restaurant_field_frame_publisher.py',
            'src/restaurant_3d_clean/scripts/restaurant_field_position_publisher.py',
            'src/restaurant_3d_clean/scripts/restaurant_route_marker_publisher.py',
            'src/restaurant_3d_clean/scripts/restaurant_tag_rviz_publisher.py',
            'src/restaurant_3d_clean/scripts/restaurant_run_logger.py',
            'src/restaurant_3d_clean/scripts/segment_test_logger.py',
            'src/restaurant_3d_clean/scripts/restaurant_trajectory_image_recorder.py',
            'src/restaurant_3d_clean/scripts/route_config.py',
            'src/restaurant_3d_clean/scripts/plot_restaurant_run.py',
            'src/restaurant_3d_clean/src/restaurant_2026.cpp',
            'src/restaurant_3d_clean/src/restaurant_navigation_only.cpp',
            'src/upros_lidar_filter/src/blob_lidar_filter.cpp',
            'src/upros_navigation/config/costmap/costmap_common_params.yaml',
            'src/upros_navigation/config/costmap/global_costmap_params.yaml',
            'src/upros_navigation/config/costmap/local_costmap_params.yaml',
            'src/upros_navigation/config/costmap/prohibition_areas.yaml',
            'src/upros_navigation/config/move_base_params.yaml',
            'src/upros_navigation/config/planner/global_planner_params.yaml',
            'src/upros_navigation/config/planner/teb_local_planner_params.yaml',
            'src/upros_navigation/launch/gmapping.launch',
            'src/upros_navigation/launch/include/amcl.launch.xml',
            'src/upros_navigation/launch/include/move_base.launch.xml',
            'src/upros_navigation/launch/navigation.launch',
            'src/upros_navigation/launch/view_nav.launch',
            'src/upros_navigation/maps/restaurant_2026.field.yaml',
            'src/upros_navigation/maps/restaurant_2026.pgm',
            'src/upros_navigation/maps/restaurant_2026.yaml',
            'src/upros_navigation/rviz/show.rviz',
            'src/upros_odometry/launch/robot_pose_ekf.launch',
            'src/upros_odometry/scripts/odom_ekf.py'
        )
        foreach ($relativePath in $fieldFiles) {
            $path = Join-Path $WorkspaceRoot $relativePath
            if (-not (Test-Path -LiteralPath $path -PathType Leaf)) {
                throw "定向部署文件不存在：$relativePath"
            }
            $files.Add((Get-Item -LiteralPath $path))
        }
        return @($files | Sort-Object FullName -Unique)
    }

    foreach ($rootName in @('src', 'scripts')) {
        $rootPath = Join-Path $WorkspaceRoot $rootName
        if (-not (Test-Path -LiteralPath $rootPath -PathType Container)) {
            throw "部署目录不存在：$rootPath"
        }
        foreach ($file in Get-ChildItem -LiteralPath $rootPath -Recurse -Force -File) {
            $relative = Convert-ToPosixRelativePath -BasePath $WorkspaceRoot -FullPath $file.FullName
            if ($relative -match '(^|/)(__pycache__|build|devel|logs)(/|$)' -or $relative -match '[.](pyc|pyo)$') {
                continue
            }
            if ($file.Name.StartsWith('~$') -or
                $relative -eq 'src/restaurant_3d_clean/docs/餐厅3D清洁-技术文档.docx') {
                # Word 临时锁文件和用户明确要求忽略的原始技术文档不属于部署资产。
                continue
            }
            $files.Add($file)
        }
    }
    foreach ($rootFile in @('.catkin_workspace', '.gitignore')) {
        $path = Join-Path $WorkspaceRoot $rootFile
        if (-not (Test-Path -LiteralPath $path -PathType Leaf)) {
            throw "部署文件不存在：$path"
        }
        $files.Add((Get-Item -LiteralPath $path))
    }
    return @($files | Sort-Object FullName -Unique)
}

function Get-EffectiveDeploymentFileSet {
    param(
        [Parameter(Mandatory = $true)][string]$WorkspaceRoot,
        [Parameter(Mandatory = $true)][string]$DeploymentScope
    )

    $files = @(Get-DeploymentFileSet -WorkspaceRoot $WorkspaceRoot -DeploymentScope $DeploymentScope)
    if ($DeploymentScope -eq 'Full') {
        return $files
    }

    # 定向部署逐文件切换，直接排除需要保留的现场资产即可。全量部署会切换
    # 整个 src，必须把这些文件放进完整归档，再由远端事务复制回现场版本。
    return @(
        $files | Where-Object {
            $relative = Convert-ToPosixRelativePath -BasePath $WorkspaceRoot -FullPath $_.FullName
            (-not $PreserveRemoteMaps -or $relative -notlike 'src/upros_navigation/maps/*') -and
            (-not $PreserveRemoteRoute -or $relative -ne 'src/restaurant_3d_clean/config/navigation_route_2026.yaml')
        }
    )
}

function Get-StableSharedFileHash {
    param(
        [Parameter(Mandatory = $true)][string]$LiteralPath
    )

    for ($attempt = 1; $attempt -le 3; $attempt++) {
        $before = Get-Item -LiteralPath $LiteralPath -Force
        $stream = $null
        $algorithm = $null
        try {
            $stream = [System.IO.File]::Open(
                $LiteralPath,
                [System.IO.FileMode]::Open,
                [System.IO.FileAccess]::Read,
                ([System.IO.FileShare]::ReadWrite -bor [System.IO.FileShare]::Delete)
            )
            $algorithm = [System.Security.Cryptography.SHA256]::Create()
            $bytes = $algorithm.ComputeHash($stream)
            $hash = ([System.BitConverter]::ToString($bytes)).Replace('-', '').ToLowerInvariant()
        } finally {
            if ($algorithm) { $algorithm.Dispose() }
            if ($stream) { $stream.Dispose() }
        }
        $after = Get-Item -LiteralPath $LiteralPath -Force
        if ($before.Length -eq $after.Length -and
            $before.LastWriteTimeUtc.Ticks -eq $after.LastWriteTimeUtc.Ticks) {
            return $hash
        }
        Start-Sleep -Milliseconds 300
    }
    throw "文件在哈希期间持续变化：$LiteralPath"
}

function Get-WorkspaceTarTool {
    $gitCommand = Get-Command 'git.exe' -ErrorAction SilentlyContinue
    if ($gitCommand) {
        $gitRoot = Split-Path (Split-Path $gitCommand.Source -Parent) -Parent
        $gnuTar = Join-Path $gitRoot 'usr\bin\tar.exe'
        if (Test-Path -LiteralPath $gnuTar -PathType Leaf) {
            return $gnuTar
        }
    }
    $windowsTar = Join-Path $env:WINDIR 'System32\tar.exe'
    if (Test-Path -LiteralPath $windowsTar -PathType Leaf) {
        return $windowsTar
    }
    throw '找不到 Git GNU tar 或 Windows tar，无法创建部署事务包。'
}

function Convert-ToTarArgumentPath {
    param(
        [Parameter(Mandatory = $true)][string]$TarPath,
        [Parameter(Mandatory = $true)][string]$WindowsPath
    )
    $full = [System.IO.Path]::GetFullPath($WindowsPath)
    if ($TarPath -match '[\\/]usr[\\/]bin[\\/]tar[.]exe$' -and
        $full -match '^([A-Za-z]):\\(.*)$') {
        return '/' + $Matches[1].ToLowerInvariant() + '/' + $Matches[2].Replace('\', '/')
    }
    return $full
}

function Write-DeploymentMetadata {
    param(
        [Parameter(Mandatory = $true)][System.IO.FileInfo[]]$Files,
        [Parameter(Mandatory = $true)][string]$WorkspaceRoot,
        [Parameter(Mandatory = $true)][string]$FileListPath,
        [Parameter(Mandatory = $true)][string]$ManifestPath,
        [Parameter(Mandatory = $true)][string]$MapManifestPath
    )

    $relativePaths = New-Object System.Collections.Generic.List[string]
    $manifestLines = New-Object System.Collections.Generic.List[string]
    $mapManifestLines = New-Object System.Collections.Generic.List[string]
    foreach ($file in $Files) {
        $relative = Convert-ToPosixRelativePath -BasePath $WorkspaceRoot -FullPath $file.FullName
        $hash = $null
        for ($attempt = 1; $attempt -le 3; $attempt++) {
            try {
                $hash = (Get-FileHash -LiteralPath $file.FullName -Algorithm SHA256 -ErrorAction Stop).Hash.ToLowerInvariant()
                break
            } catch {
                try {
                    $hash = Get-StableSharedFileHash -LiteralPath $file.FullName
                    break
                } catch {
                    if ($attempt -eq 3) {
                        throw "LOCAL_FILE_LOCKED_OR_UNREADABLE：连续三次无法稳定读取部署文件：$($file.FullName)。请停止修改该文件后重试。"
                    }
                    Start-Sleep -Milliseconds 300
                }
            }
        }
        if (-not $hash) {
            throw "LOCAL_FILE_HASH_EMPTY：部署文件没有生成 SHA-256：$($file.FullName)"
        }
        $line = "$hash  $relative"
        $relativePaths.Add($relative)
        $manifestLines.Add($line)
        if ($relative -like 'src/upros_navigation/maps/*') {
            $mapManifestLines.Add($line)
        }
    }

    $utf8NoBom = New-Object System.Text.UTF8Encoding($false)
    $fileListText = if ($relativePaths.Count) { ($relativePaths -join "`n") + "`n" } else { '' }
    $manifestText = if ($manifestLines.Count) { ($manifestLines -join "`n") + "`n" } else { '' }
    $mapManifestText = if ($mapManifestLines.Count) { ($mapManifestLines -join "`n") + "`n" } else { '' }
    [System.IO.File]::WriteAllText($FileListPath, $fileListText, $utf8NoBom)
    [System.IO.File]::WriteAllText($ManifestPath, $manifestText, $utf8NoBom)
    [System.IO.File]::WriteAllText($MapManifestPath, $mapManifestText, $utf8NoBom)
}

function Wait-RemoteDeployment {
    param(
        [Parameter(Mandatory = $true)][string]$DeploymentId
    )

    $remoteState = "$RemoteRoot/.deployments/$DeploymentId"
    $lastStatus = ''
    while ($true) {
        $queryTemplate = @'
set -eu
state='__REMOTE_STATE__'
if [ ! -f "$state/status" ]; then
  echo 'MISSING'
  echo '0'
  exit 0
fi
status=$(cat "$state/status")
alive=0
if [ -f "$state/apply.pid" ]; then
  pid=$(cat "$state/apply.pid")
  case "$pid" in
    ''|*[!0-9]*) ;;
    *)
      if kill -0 "$pid" 2>/dev/null; then
        command_line=$(ps -p "$pid" -o args= 2>/dev/null || true)
        case "$command_line" in
          *"$state/apply.sh"*) alive=1 ;;
        esac
      fi
      ;;
  esac
fi
printf '__DEPLOY_STATUS__=%s\n__DEPLOY_ALIVE__=%s\n' "$status" "$alive"
'@
        $queryScript = $queryTemplate.Replace('__REMOTE_STATE__', $remoteState)
        try {
            $queryOutput = @(Invoke-RobotRemoteScript -SshPath $sshPath -SshOptions $sshOptions -RemoteHost $RemoteHost -ScriptText $queryScript -FailureKind 'DEPLOYMENT_STATUS')
        } catch {
            Write-Warning "监控连接中断；远端部署事务会自行继续或回滚。恢复网络后运行："
            Write-Warning "pwsh -NoLogo -File `"$PSCommandPath`" -RemoteHost $RemoteHost -RemoteRoot $RemoteRoot -ResumeDeploymentId $DeploymentId"
            throw
        }

        $status = 'MISSING'
        $alive = '0'
        foreach ($lineObject in $queryOutput) {
            $line = $lineObject.ToString().Trim()
            if ($line -match '^__DEPLOY_STATUS__=(.*)$') {
                $status = $Matches[1]
            } elseif ($line -match '^__DEPLOY_ALIVE__=([01])$') {
                $alive = $Matches[1]
            }
        }
        if ($status -ne $lastStatus) {
            Write-Host "部署事务 ${DeploymentId}：$status"
            $lastStatus = $status
        }

        if ($status -match '^SUCCESS') {
            $logTemplate = @'
set -eu
state='__REMOTE_STATE__'
echo '--- 最终日志 ---'
tail -n 40 "$state/console.log" 2>/dev/null || true
echo '--- 哈希验收 ---'
tail -n 20 "$state/verify.log" 2>/dev/null || true
'@
            $logScript = $logTemplate.Replace('__REMOTE_STATE__', $remoteState)
            Invoke-RobotRemoteScript -SshPath $sshPath -SshOptions $sshOptions -RemoteHost $RemoteHost -ScriptText $logScript -FailureKind 'DEPLOYMENT_FINAL_LOG'
            return
        }
        if ($status -match '^FAILED' -or $status -eq 'MISSING' -or ($alive -eq '0' -and $status -notmatch '^SUCCESS')) {
            $failureTemplate = @'
set -eu
state='__REMOTE_STATE__'
cat "$state/status" 2>/dev/null || true
tail -n 80 "$state/console.log" 2>/dev/null || true
'@
            $failureScript = $failureTemplate.Replace('__REMOTE_STATE__', $remoteState)
            $failureOutput = @(Invoke-RobotRemoteScript -SshPath $sshPath -SshOptions $sshOptions -RemoteHost $RemoteHost -ScriptText $failureScript -FailureKind 'DEPLOYMENT_FAILURE_LOG')
            throw "远端部署事务失败或状态丢失：$status$([Environment]::NewLine)$($failureOutput -join [Environment]::NewLine)"
        }
        Start-Sleep -Seconds 5
    }
}

$requiredPaths = if ($Scope -eq 'Full') {
    @(
        '.catkin_workspace',
        '.gitignore',
        'src/CMakeLists.txt',
        'src/restaurant_3d_clean',
        'src/upros_message',
        'src/upros_navigation',
        'src/upros_hardware/orbbecsdk',
        'scripts/flash_robot.bat',
        'scripts/mapping.sh',
        'scripts/run.sh',
        'scripts/internal/deploy_workspace.ps1',
        'scripts/internal/ssh_common.ps1',
        'scripts/internal/verify_repository_assets.py'
    )
} else {
    @('src/restaurant_3d_clean', 'src/upros_navigation', 'scripts')
}
foreach ($relativePath in $requiredPaths) {
    if (-not (Test-Path -LiteralPath (Join-Path $localWorkspace $relativePath))) {
        throw "部署前检查失败，工作空间内容不存在：$relativePath"
    }
}

if ($LocalSelfTest) {
    $testTemp = Join-Path ([System.IO.Path]::GetTempPath()) ('restaurant_deploy_selftest_' + [Guid]::NewGuid().ToString('N'))
    try {
        New-Item -ItemType Directory -Path $testTemp -Force | Out-Null
        $testFiles = @(Get-EffectiveDeploymentFileSet -WorkspaceRoot $localWorkspace -DeploymentScope $Scope)
        $testList = Join-Path $testTemp 'files.txt'
        $testManifest = Join-Path $testTemp 'manifest.sha256'
        $testMapManifest = Join-Path $testTemp 'map-manifest.sha256'
        $testArchive = Join-Path $testTemp 'payload.tar'
        Write-DeploymentMetadata -Files $testFiles -WorkspaceRoot $localWorkspace -FileListPath $testList -ManifestPath $testManifest -MapManifestPath $testMapManifest
        $tarPath = Get-WorkspaceTarTool
        $tarWorkspace = Convert-ToTarArgumentPath -TarPath $tarPath -WindowsPath $localWorkspace
        $tarArchive = Convert-ToTarArgumentPath -TarPath $tarPath -WindowsPath $testArchive
        $tarList = Convert-ToTarArgumentPath -TarPath $tarPath -WindowsPath $testList
        Invoke-NativeCommandChecked -FilePath $tarPath -ArgumentList @('-C', $tarWorkspace, '-cf', $tarArchive, '-T', $tarList) -FailureKind 'LOCAL_SELFTEST_ARCHIVE'
        $testExtract = Join-Path $testTemp 'extracted'
        New-Item -ItemType Directory -Path $testExtract -Force | Out-Null
        $tarExtract = Convert-ToTarArgumentPath -TarPath $tarPath -WindowsPath $testExtract
        Invoke-NativeCommandChecked -FilePath $tarPath -ArgumentList @('-xf', $tarArchive, '-C', $tarExtract) -FailureKind 'LOCAL_SELFTEST_EXTRACT'
        $expectedFiles = @(Get-Content -LiteralPath $testList -Encoding UTF8)
        $archiveFiles = @(
            Get-ChildItem -LiteralPath $testExtract -Recurse -Force -File |
                ForEach-Object { Convert-ToPosixRelativePath -BasePath $testExtract -FullPath $_.FullName }
        )
        $difference = @(
            Compare-Object -ReferenceObject ($expectedFiles | Sort-Object) -DifferenceObject ($archiveFiles | Sort-Object)
        )
        if ($difference.Count -ne 0) {
            throw "LOCAL_SELFTEST_MANIFEST：归档文件与清单不一致。$([Environment]::NewLine)$($difference | Out-String)"
        }
        foreach ($line in Get-Content -LiteralPath $testManifest -Encoding UTF8) {
            if ($line -notmatch '^([0-9a-f]{64})  (.+)$') {
                throw "LOCAL_SELFTEST_MANIFEST_FORMAT：非法清单行：$line"
            }
            $expectedHash = $Matches[1]
            $relativePath = $Matches[2]
            $extractedPath = Join-Path $testExtract $relativePath.Replace('/', '\')
            $actualHash = (Get-FileHash -LiteralPath $extractedPath -Algorithm SHA256).Hash.ToLowerInvariant()
            if ($actualHash -ne $expectedHash) {
                throw "LOCAL_SELFTEST_HASH：归档内容哈希不一致：$relativePath"
            }
        }
        Write-Host "本地部署自检通过：Scope=$Scope，文件数=$($testFiles.Count)，归档与 SHA-256 清单一致。"
        return
    } finally {
        if (Test-Path -LiteralPath $testTemp) {
            $safeTestTemp = [System.IO.Path]::GetFullPath($testTemp)
            $tempBase = [System.IO.Path]::GetFullPath([System.IO.Path]::GetTempPath())
            if (-not $safeTestTemp.StartsWith($tempBase, [System.StringComparison]::OrdinalIgnoreCase)) {
                throw "拒绝清理不在系统临时目录中的自检路径：$safeTestTemp"
            }
            Remove-Item -LiteralPath $safeTestTemp -Recurse -Force
        }
    }
}

$sshPath = Get-SystemOpenSshTool -Name 'ssh'
$scpPath = Get-SystemOpenSshTool -Name 'scp'
$sshOptions = @(Get-RobotSshOptions -IdentityFile $IdentityFile)
$connection = Test-RobotSshPreflight -SshPath $sshPath -SshOptions $sshOptions -RemoteHost $RemoteHost
Write-Host "SSH 分层预检通过：$($connection.User)@$($connection.HostName):$($connection.Port)"
Write-Host "固定客户端：$sshPath"

if ($ResumeDeploymentId) {
    Wait-RemoteDeployment -DeploymentId $ResumeDeploymentId
    return
}

$deploymentId = [DateTime]::UtcNow.ToString('yyyyMMddTHHmmssZ') + '_' + ([Guid]::NewGuid().ToString('N').Substring(0, 8))
$remoteState = "$RemoteRoot/.deployments/$deploymentId"
$remoteStage = "$remoteState/stage"
$localTemp = Join-Path ([System.IO.Path]::GetTempPath()) ("restaurant_deploy_" + [Guid]::NewGuid().ToString('N'))
$archivePath = Join-Path $localTemp 'payload.tar'
$fileListPath = Join-Path $localTemp 'files.txt'
$manifestPath = Join-Path $localTemp 'manifest.sha256'
$mapManifestPath = Join-Path $localTemp 'map-manifest.sha256'
$applyScriptPath = Join-Path $localTemp 'apply.sh'

try {
    New-Item -ItemType Directory -Path $localTemp -Force | Out-Null
    $deploymentFiles = @(Get-EffectiveDeploymentFileSet -WorkspaceRoot $localWorkspace -DeploymentScope $Scope)
    if ($deploymentFiles.Count -eq 0) {
        throw '部署文件清单为空。'
    }
    Write-DeploymentMetadata -Files $deploymentFiles -WorkspaceRoot $localWorkspace -FileListPath $fileListPath -ManifestPath $manifestPath -MapManifestPath $mapManifestPath

    $tarPath = Get-WorkspaceTarTool
    $tarWorkspace = Convert-ToTarArgumentPath -TarPath $tarPath -WindowsPath $localWorkspace
    $tarArchive = Convert-ToTarArgumentPath -TarPath $tarPath -WindowsPath $archivePath
    $tarList = Convert-ToTarArgumentPath -TarPath $tarPath -WindowsPath $fileListPath
    Invoke-NativeCommandChecked -FilePath $tarPath -ArgumentList @('-C', $tarWorkspace, '-cf', $tarArchive, '-T', $tarList) -FailureKind 'LOCAL_ARCHIVE'

    $allowMapValue = if ($AllowMapOverwrite) { '1' } else { '0' }
    $buildValue = if ($Build) { '1' } else { '0' }
    $applyTemplate = @'
#!/usr/bin/env bash
set -Eeuo pipefail

ROOT='__REMOTE_ROOT__'
STATE='__REMOTE_STATE__'
STAGE="$STATE/stage"
BACKUP="$STATE/backup"
STATUS="$STATE/status"
LOCK="$ROOT/.deployments/active.lock"
BUILD_LOCK="$ROOT/.deployments/build.lock"
BUILD='__BUILD__'
JOBS='__JOBS__'
SCOPE='__SCOPE__'
PRESERVE_REMOTE_MAPS='__PRESERVE_REMOTE_MAPS__'
PRESERVE_REMOTE_ROUTE='__PRESERVE_REMOTE_ROUTE__'
ACTIVATION_STARTED=0
SUCCESS=0

write_status() {
  printf '%s\n' "$1" >"$STATUS"
}

release_lock() {
  if [ -f "$LOCK/state" ] && [ "$(cat "$LOCK/state" 2>/dev/null)" = "$STATE" ]; then
    rm -rf -- "$LOCK"
  fi
}

run_low_priority() {
  if command -v ionice >/dev/null 2>&1; then
    ionice -c 2 -n 7 nice -n 10 "$@"
  else
    nice -n 10 "$@"
  fi
}

restore_item() {
  item="$1"
  if [ -e "$BACKUP/$item" ] || [ -L "$BACKUP/$item" ]; then
    rm -rf -- "$ROOT/$item"
    mv -- "$BACKUP/$item" "$ROOT/$item"
  elif [ ! -e "$STAGE/$item" ] && [ ! -L "$STAGE/$item" ]; then
    rm -rf -- "$ROOT/$item"
  fi
}

restore_build_item() {
  item="$1"
  if [ -e "$BACKUP/$item" ] || [ -L "$BACKUP/$item" ]; then
    rm -rf -- "$ROOT/$item"
    mv -- "$BACKUP/$item" "$ROOT/$item"
  elif [ -f "$STATE/build-phase-started" ]; then
    rm -rf -- "$ROOT/$item"
  fi
}

restore_targeted_file() {
  relative_path="$1"
  backup_path="$BACKUP/files/$relative_path"
  stage_path="$STAGE/$relative_path"
  root_path="$ROOT/$relative_path"
  if [ -f "$backup_path" ] || [ -L "$backup_path" ]; then
    rm -f -- "$root_path"
    mkdir -p "$(dirname "$root_path")"
    mv -- "$backup_path" "$root_path"
  elif [ ! -f "$stage_path" ] && [ ! -L "$stage_path" ]; then
    rm -f -- "$root_path"
  fi
}

rollback() {
  code="$1"
  set +e
  if [ "$ACTIVATION_STARTED" -eq 1 ]; then
    write_status "ROLLING_BACK:$code"
    if [ "$SCOPE" = 'Full' ]; then
      restore_item src
      restore_item scripts
      restore_item .catkin_workspace
      restore_item .gitignore
    else
      tac "$STATE/manifest.sha256" | while IFS= read -r entry; do
        [ -n "$entry" ] || continue
        relative_path=${entry#*  }
        restore_targeted_file "$relative_path"
      done
    fi
    if [ "$BUILD" -eq 1 ]; then
      restore_build_item build
      restore_build_item devel
    fi
    write_status "FAILED_ROLLED_BACK:$code"
  else
    write_status "FAILED_BEFORE_ACTIVATION:$code"
  fi
}

on_exit() {
  code=$?
  trap - EXIT
  if [ "$SUCCESS" -ne 1 ]; then
    rollback "$code"
  fi
  release_lock
  exit "$code"
}
trap on_exit EXIT

if [ ! -f "$LOCK/state" ] || [ "$(cat "$LOCK/state" 2>/dev/null)" != "$STATE" ]; then
  echo '部署事务没有持有远端部署锁，拒绝激活。' >&2
  exit 64
fi

command -v flock >/dev/null 2>&1 || {
  echo '远端缺少 flock，无法建立构建/部署互斥锁。' >&2
  exit 41
}
exec 9>"$BUILD_LOCK"
if ! flock -n 9; then
  echo '另一个构建或部署事务正在使用该工作空间。' >&2
  exit 41
fi

process_belongs_to_workspace() {
  target="$1"
  pid="$2"
  if [ -r "/proc/$pid/environ" ]; then
    prefix=$(tr '\000' '\n' 2>/dev/null <"/proc/$pid/environ" |
      sed -n 's/^CMAKE_PREFIX_PATH=//p' | head -n 1)
    first_prefix=${prefix%%:*}
    [ "$first_prefix" = "$target/devel" ] && return 0
    case "$first_prefix" in */restaurant_2026_ws*/devel) return 1 ;; esac
    prefix=$(tr '\000' '\n' 2>/dev/null <"/proc/$pid/environ" |
      sed -n 's/^ROS_PACKAGE_PATH=//p' | head -n 1)
    first_prefix=${prefix%%:*}
    [ "$first_prefix" = "$target/src" ] && return 0
    case "$first_prefix" in */restaurant_2026_ws*/src) return 1 ;; esac
  fi
  if [ -r "/proc/$pid/cmdline" ]; then
    command_line=$(tr '\000' ' ' 2>/dev/null <"/proc/$pid/cmdline" || true)
    case "$command_line" in *"$target/"*) return 0 ;; esac
  fi
  cwd=$(readlink -f "/proc/$pid/cwd" 2>/dev/null || true)
  case "$cwd" in "$target"|"$target"/*) return 0 ;; esac
  return 1
}
scoped_runtime() {
  { pgrep -af '[b]uild_and_run_restaurant\.sh|[s]tart_mapping_session\.sh|[s]tart_field_frame_preview\.sh|[s]tart_vision_guided_pick\.sh|[v]ision_guided_pick\.launch|[r]estaurant_vision_guided_pick|[r]estaurant_navigation_only\.launch|[r]estaurant_navigation_only_node|[r]estaurant_2026\.launch|[r]estaurant_2026_node|[n]avigation_calibration\.launch|[f]ield_frame_preview\.launch|[r]estaurant_field_frame_(aligner|publisher)\.py|[r]estaurant_run_logger\.py|[m]apping_session\.launch|[s]lam_gmapping|[m]ove_base(/move_base|.*__name:=move_base)' || true; } |
    while read -r pid command; do
      process_belongs_to_workspace "$ROOT" "$pid" && printf '%s %s\n' "$pid" "$command"
    done
  return 0
}
runtime=$(scoped_runtime)
if [ -n "$runtime" ]; then
  printf '%s\n' "$runtime" >&2
  exit 42
fi
builds=$(pgrep -af '[c]atkin_make|[c]atkin build|(^|/)[m]ake( |$)|[c]make --build' || true)
if [ -n "$builds" ]; then
  printf '%s\n' "$builds" >&2
  exit 41
fi

mkdir -p "$BACKUP"
write_status 'ACTIVATING'
ACTIVATION_STARTED=1
if [ "$SCOPE" = 'Full' ]; then
  if [ "$PRESERVE_REMOTE_MAPS" -eq 1 ]; then
    if [ ! -d "$ROOT/src/upros_navigation/maps" ]; then
      echo '要求保留远端地图，但部署前地图目录不存在。' >&2
      exit 65
    fi
    # 完整复制一份现场地图；原 src 仍会进入常规备份，保证后续任一步失败时
    # rollback 可以恢复整个旧工作空间。
    cp -a -- "$ROOT/src/upros_navigation/maps" "$BACKUP/preserved-maps"
  fi
  if [ "$PRESERVE_REMOTE_ROUTE" -eq 1 ]; then
    route_path="$ROOT/src/restaurant_3d_clean/config/navigation_route_2026.yaml"
    if [ ! -f "$route_path" ]; then
      echo '要求保留远端路线，但部署前路线文件不存在。' >&2
      exit 67
    fi
    cp -a -- "$route_path" "$BACKUP/preserved-navigation-route.yaml"
  fi
  for item in src scripts .catkin_workspace .gitignore; do
    if [ -e "$ROOT/$item" ] || [ -L "$ROOT/$item" ]; then
      mv -- "$ROOT/$item" "$BACKUP/$item"
    fi
    mv -- "$STAGE/$item" "$ROOT/$item"
  done
  if [ "$PRESERVE_REMOTE_MAPS" -eq 1 ]; then
    rm -rf -- "$ROOT/src/upros_navigation/maps"
    mkdir -p "$ROOT/src/upros_navigation"
    cp -a -- "$BACKUP/preserved-maps" "$ROOT/src/upros_navigation/maps"
  fi
  if [ "$PRESERVE_REMOTE_ROUTE" -eq 1 ]; then
    route_path="$ROOT/src/restaurant_3d_clean/config/navigation_route_2026.yaml"
    mkdir -p "$(dirname "$route_path")"
    cp -a -- "$BACKUP/preserved-navigation-route.yaml" "$route_path"
  fi
else
  while IFS= read -r entry; do
    [ -n "$entry" ] || continue
    relative_path=${entry#*  }
    root_path="$ROOT/$relative_path"
    stage_path="$STAGE/$relative_path"
    backup_path="$BACKUP/files/$relative_path"
    mkdir -p "$(dirname "$root_path")" "$(dirname "$backup_path")"
    if [ -f "$root_path" ] || [ -L "$root_path" ]; then
      mv -- "$root_path" "$backup_path"
    fi
    mv -- "$stage_path" "$root_path"
  done <"$STATE/manifest.sha256"
fi

find "$ROOT/scripts" -type f \( -name '*.sh' -o -name '*.py' \) -exec chmod +x {} +
find "$ROOT/src" -type f -path '*/scripts/*.py' -exec chmod +x {} +

restore_orbbec_runtime_links() {
  # Windows/Git 只保存两份真实 ARM64 库。Full 原子复制会整体替换 src，因而也会
  # 删除上次 CMake 生成的 SONAME 符号链接；即使本轮不需要重新编译，也必须在
  # 激活阶段原子重建，否则旧相机二进制会报 libOrbbecSDK.so.1.10 not found。
  [ "$SCOPE" = 'Full' ] || return 0
  library_dir="$ROOT/src/upros_hardware/orbbecsdk/SDK/lib/arm64"
  orbbec_versioned="$library_dir/libOrbbecSDK.so.1.10.8"
  depth_versioned="$library_dir/libdepthengine.so.2.0"
  if [ ! -f "$orbbec_versioned" ] || [ ! -f "$depth_versioned" ]; then
    echo 'Full 部署缺少 Orbbec ARM64 真实运行库，拒绝留下不可启动的相机。' >&2
    return 1
  fi
  rm -f -- \
    "$library_dir/libOrbbecSDK.so" \
    "$library_dir/libOrbbecSDK.so.1.10" \
    "$library_dir/libdepthengine.so"
  ln -s -- libOrbbecSDK.so.1.10.8 "$library_dir/libOrbbecSDK.so.1.10"
  ln -s -- libOrbbecSDK.so.1.10 "$library_dir/libOrbbecSDK.so"
  ln -s -- libdepthengine.so.2.0 "$library_dir/libdepthengine.so"
  [ "$(readlink "$library_dir/libOrbbecSDK.so.1.10")" = 'libOrbbecSDK.so.1.10.8' ]
  [ "$(readlink "$library_dir/libOrbbecSDK.so")" = 'libOrbbecSDK.so.1.10' ]
  [ "$(readlink "$library_dir/libdepthengine.so")" = 'libdepthengine.so.2.0' ]
}
restore_orbbec_runtime_links

if [ "$BUILD" -eq 1 ]; then
  for item in build devel; do
    if [ -e "$ROOT/$item" ] || [ -L "$ROOT/$item" ]; then
      mv -- "$ROOT/$item" "$BACKUP/$item"
    fi
  done
  touch "$STATE/build-phase-started"
  write_status 'BUILDING'
  # ROS Noetic 的 setup.bash 会读取尚未定义的环境变量，不能在 nounset 下加载。
  # 加载完成后立即恢复 nounset，后续事务脚本仍保持严格变量检查。
  set +u
  . /opt/ros/noetic/setup.bash
  set -u
  cd "$ROOT"
  if [ "$JOBS" = 'auto' ]; then
    run_low_priority catkin_make --pkg upros_message
    run_low_priority catkin_make
  else
    run_low_priority catkin_make --pkg upros_message "-j$JOBS" "-l$JOBS"
    run_low_priority catkin_make "-j$JOBS" "-l$JOBS"
  fi
fi

write_status 'VERIFYING'
cd "$ROOT"
verify_manifest="$STATE/manifest.sha256"
if [ "$PRESERVE_REMOTE_MAPS" -eq 1 ] || [ "$PRESERVE_REMOTE_ROUTE" -eq 1 ]; then
  verify_manifest="$STATE/deployed-manifest.sha256"
  cp -- "$STATE/manifest.sha256" "$verify_manifest"
  if [ "$PRESERVE_REMOTE_MAPS" -eq 1 ]; then
    sed -i '/  src\/upros_navigation\/maps\//d' "$verify_manifest"
  fi
  if [ "$PRESERVE_REMOTE_ROUTE" -eq 1 ]; then
    sed -i '/  src\/restaurant_3d_clean\/config\/navigation_route_2026[.]yaml$/d' "$verify_manifest"
  fi
  [ -s "$verify_manifest" ] || {
    echo '排除保留的现场资产后，部署验收清单为空。' >&2
    exit 66
  }
fi
sha256sum -c "$verify_manifest" >"$STATE/verify.log"

if [ "$BUILD" -eq 1 ]; then
  write_status 'SUCCESS_BUILT'
else
  write_status 'SUCCESS_COPY_ONLY'
fi
SUCCESS=1
trap - EXIT
release_lock || true
rm -rf -- "$BACKUP" || true
rm -rf -- "$STAGE"
rm -f -- "$STATE/payload.tar"
'@
    $preserveRemoteMapsValue = if ($PreserveRemoteMaps) { '1' } else { '0' }
    $preserveRemoteRouteValue = if ($PreserveRemoteRoute) { '1' } else { '0' }
    $applyScript = $applyTemplate.Replace('__REMOTE_ROOT__', $RemoteRoot).Replace('__REMOTE_STATE__', $remoteState).Replace('__BUILD__', $buildValue).Replace('__JOBS__', $Jobs).Replace('__SCOPE__', $Scope).Replace('__PRESERVE_REMOTE_MAPS__', $preserveRemoteMapsValue).Replace('__PRESERVE_REMOTE_ROUTE__', $preserveRemoteRouteValue)
    [System.IO.File]::WriteAllText($applyScriptPath, $applyScript, (New-Object System.Text.UTF8Encoding($false)))

    $prepareTemplate = @'
set -eu
root='__REMOTE_ROOT__'
state='__REMOTE_STATE__'
stage="$state/stage"
if [ -e "$state" ]; then
  echo "部署事务目录已存在：$state" >&2
  exit 60
fi
process_belongs_to_workspace() {
  target="$1"
  pid="$2"
  if [ -r "/proc/$pid/environ" ]; then
    prefix=$(tr '\000' '\n' 2>/dev/null <"/proc/$pid/environ" |
      sed -n 's/^CMAKE_PREFIX_PATH=//p' | head -n 1)
    first_prefix=${prefix%%:*}
    [ "$first_prefix" = "$target/devel" ] && return 0
    case "$first_prefix" in */restaurant_2026_ws*/devel) return 1 ;; esac
    prefix=$(tr '\000' '\n' 2>/dev/null <"/proc/$pid/environ" |
      sed -n 's/^ROS_PACKAGE_PATH=//p' | head -n 1)
    first_prefix=${prefix%%:*}
    [ "$first_prefix" = "$target/src" ] && return 0
    case "$first_prefix" in */restaurant_2026_ws*/src) return 1 ;; esac
  fi
  if [ -r "/proc/$pid/cmdline" ]; then
    command_line=$(tr '\000' ' ' 2>/dev/null <"/proc/$pid/cmdline" || true)
    case "$command_line" in *"$target/"*) return 0 ;; esac
  fi
  cwd=$(readlink -f "/proc/$pid/cwd" 2>/dev/null || true)
  case "$cwd" in "$target"|"$target"/*) return 0 ;; esac
  return 1
}
scoped_runtime() {
  { pgrep -af '[b]uild_and_run_restaurant\.sh|[s]tart_mapping_session\.sh|[s]tart_field_frame_preview\.sh|[s]tart_vision_guided_pick\.sh|[v]ision_guided_pick\.launch|[r]estaurant_vision_guided_pick|[r]estaurant_navigation_only\.launch|[r]estaurant_navigation_only_node|[r]estaurant_2026\.launch|[r]estaurant_2026_node|[n]avigation_calibration\.launch|[f]ield_frame_preview\.launch|[r]estaurant_field_frame_(aligner|publisher)\.py|[r]estaurant_run_logger\.py|[m]apping_session\.launch|[s]lam_gmapping|[m]ove_base(/move_base|.*__name:=move_base)' || true; } |
    while read -r pid command; do
      process_belongs_to_workspace "$root" "$pid" && printf '%s %s\n' "$pid" "$command"
    done
  return 0
}
runtime=$(scoped_runtime)
if [ -n "$runtime" ]; then
  printf '%s\n' "$runtime" >&2
  exit 42
fi
builds=$(pgrep -af '[c]atkin_make|[c]atkin build|(^|/)[m]ake( |$)|[c]make --build' || true)
if [ -n "$builds" ]; then
  printf '%s\n' "$builds" >&2
  exit 41
fi
mkdir -p "$stage"
printf 'UPLOADING\n' >"$state/status"
'@
    $prepareScript = $prepareTemplate.Replace('__REMOTE_ROOT__', $RemoteRoot).Replace('__REMOTE_STATE__', $remoteState)
    Invoke-RobotRemoteScript -SshPath $sshPath -SshOptions $sshOptions -RemoteHost $RemoteHost -ScriptText $prepareScript -FailureKind 'REMOTE_PREPARE'

    Write-Host "上传事务包：$deploymentId（$($deploymentFiles.Count) 个文件）"
    Invoke-NativeCommandChecked -FilePath $scpPath -ArgumentList @(
        $sshOptions + @(
            $archivePath,
            $manifestPath,
            $mapManifestPath,
            $applyScriptPath,
            "${RemoteHost}:$remoteState/"
        )
    ) -FailureKind 'SCP_TRANSACTION_UPLOAD'

    $verifyTemplate = @'
set -eu
root='__REMOTE_ROOT__'
state='__REMOTE_STATE__'
stage="$state/stage"
lock="$root/.deployments/active.lock"
allow_map_overwrite='__ALLOW_MAP_OVERWRITE__'
scope='__SCOPE__'
preserve_remote_maps='__PRESERVE_REMOTE_MAPS__'
preserve_remote_route='__PRESERVE_REMOTE_ROUTE__'
lock_acquired=0
apply_started=0

release_stage_lock() {
  if [ "$lock_acquired" -eq 1 ] && [ -f "$lock/state" ] && [ "$(cat "$lock/state" 2>/dev/null)" = "$state" ]; then
    rm -rf -- "$lock"
  fi
}

on_stage_exit() {
  code=$?
  trap - EXIT
  if [ "$apply_started" -eq 0 ]; then
    printf 'FAILED_STAGE_VERIFY:%s\n' "$code" >"$state/status" 2>/dev/null || true
    release_stage_lock
  fi
  exit "$code"
}
trap on_stage_exit EXIT

pid_is_alive() {
  candidate="$1"
  case "$candidate" in
    ''|*[!0-9]*) return 1 ;;
    *) kill -0 "$candidate" 2>/dev/null ;;
  esac
}

acquire_deployment_lock() {
  if ! mkdir "$lock" 2>/dev/null; then
    owner_state=$(cat "$lock/state" 2>/dev/null || true)
    owner_live=0
    owner_verify_pid=$(cat "$lock/verify.pid" 2>/dev/null || true)
    owner_apply_pid=''
    if [ -n "$owner_state" ]; then
      owner_apply_pid=$(cat "$owner_state/apply.pid" 2>/dev/null || true)
    fi
    if pid_is_alive "$owner_verify_pid" || pid_is_alive "$owner_apply_pid"; then
      owner_live=1
    fi
    if [ "$owner_live" -eq 1 ]; then
      owner_status=$(cat "$owner_state/status" 2>/dev/null || echo UNKNOWN)
      echo "已有部署事务持有锁：state=$owner_state status=$owner_status" >&2
      return 1
    fi
    if [ -z "$owner_state" ] && ! find "$lock" -maxdepth 0 -mmin +1 -print -quit | grep -q .; then
      echo '部署锁正在初始化，暂不回收；请稍后重试。' >&2
      return 1
    fi
    echo "回收没有存活协调/应用进程的旧部署锁：$owner_state" >&2
    rm -rf -- "$lock"
    mkdir "$lock"
  fi
  printf '%s\n' "$$" >"$lock/verify.pid"
  printf '%s\n' "$state" >"$lock/state"
  lock_acquired=1
}

tar -xf "$state/payload.tar" -C "$stage"
cd "$stage"
sha256sum -c "$state/manifest.sha256" >"$state/stage-verify.log"

sed -E 's/^[0-9a-fA-F]{64}  //' "$state/manifest.sha256" | LC_ALL=C sort >"$state/expected-files.txt"
{
  find src scripts -type f -print
  [ -f .catkin_workspace ] && echo .catkin_workspace
  [ -f .gitignore ] && echo .gitignore
} | LC_ALL=C sort >"$state/actual-files.txt"
if ! cmp -s "$state/expected-files.txt" "$state/actual-files.txt"; then
  echo '事务包实际文件与本机清单不一致。' >&2
  diff -u "$state/expected-files.txt" "$state/actual-files.txt" >&2 || true
  exit 61
fi

if ! acquire_deployment_lock; then
  exit 63
fi

if [ "$preserve_remote_maps" -eq 1 ] && [ ! -d "$root/src/upros_navigation/maps" ]; then
  echo '要求保留远端地图，但远端地图目录不存在。' >&2
  exit 62
fi

if [ "$preserve_remote_route" -eq 1 ] && [ ! -f "$root/src/restaurant_3d_clean/config/navigation_route_2026.yaml" ]; then
  echo '要求保留远端路线，但远端路线文件不存在。' >&2
  exit 62
fi

if [ "$preserve_remote_maps" -ne 1 ] && [ "$allow_map_overwrite" -ne 1 ] && [ -d "$root/src/upros_navigation/maps" ]; then
  mismatch=0
  remote_map_directory_has_files=0
  if find "$root/src/upros_navigation/maps" -type f -print -quit | grep -q .; then
    remote_map_directory_has_files=1
  fi
  while IFS= read -r entry; do
    [ -n "$entry" ] || continue
    expected_hash=${entry%%  *}
    relative_path=${entry#*  }
    if [ -f "$root/$relative_path" ]; then
      remote_hash=$(sha256sum "$root/$relative_path" | awk '{print $1}')
      if [ "$remote_hash" != "$expected_hash" ]; then
        echo "远端地图与本机不同：$relative_path" >&2
        mismatch=1
      fi
    elif [ "$remote_map_directory_has_files" -eq 1 ]; then
      echo "远端已有地图，但缺少本次正式命名资产：$relative_path" >&2
      mismatch=1
    fi
  done <"$state/map-manifest.sha256"

  if [ "$scope" = 'Full' ]; then
    sed -E 's/^[0-9a-fA-F]{64}  //' "$state/map-manifest.sha256" | LC_ALL=C sort >"$state/expected-map-files.txt"
    (cd "$root" && find src/upros_navigation/maps -type f -print | LC_ALL=C sort) >"$state/remote-map-files.txt"
    extras=$(comm -23 "$state/remote-map-files.txt" "$state/expected-map-files.txt" || true)
    if [ -n "$extras" ]; then
      echo '远端存在本机没有的地图文件；默认拒绝静默删除：' >&2
      printf '%s\n' "$extras" >&2
      mismatch=1
    fi
  fi
  if [ "$mismatch" -ne 0 ]; then
    echo '请先把远端地图拉回本机并纳入版本控制，或明确使用 -AllowMapOverwrite。' >&2
    exit 62
  fi
fi

chmod +x "$state/apply.sh"
printf 'READY\n' >"$state/status"
nohup setsid bash "$state/apply.sh" >"$state/console.log" 2>&1 </dev/null &
apply_pid=$!
apply_started=1
printf '%s\n' "$apply_pid" >"$state/apply.pid"
if [ -f "$lock/state" ] && [ "$(cat "$lock/state" 2>/dev/null)" = "$state" ]; then
  rm -f -- "$lock/verify.pid"
fi
trap - EXIT
echo "DEPLOYMENT_ID=__DEPLOYMENT_ID__"
'@
    $verifyScript = $verifyTemplate.Replace('__REMOTE_ROOT__', $RemoteRoot).Replace('__REMOTE_STATE__', $remoteState).Replace('__ALLOW_MAP_OVERWRITE__', $allowMapValue).Replace('__PRESERVE_REMOTE_MAPS__', $preserveRemoteMapsValue).Replace('__PRESERVE_REMOTE_ROUTE__', $preserveRemoteRouteValue).Replace('__DEPLOYMENT_ID__', $deploymentId).Replace('__SCOPE__', $Scope)
    Invoke-RobotRemoteScript -SshPath $sshPath -SshOptions $sshOptions -RemoteHost $RemoteHost -ScriptText $verifyScript -FailureKind 'REMOTE_STAGE_VERIFY'

    Wait-RemoteDeployment -DeploymentId $deploymentId
    Write-Host "部署完成：${RemoteHost}:$RemoteRoot"
    Write-Host "事务编号：$deploymentId"
    if (-not $Build) {
        Write-Warning '本次为原子复制，未编译；旧二进制可能与新源码不一致，运行前必须使用 -Build 完成事务构建。'
    }
} finally {
    if (Test-Path -LiteralPath $localTemp) {
        $resolvedTemp = [System.IO.Path]::GetFullPath($localTemp)
        $tempBase = [System.IO.Path]::GetFullPath([System.IO.Path]::GetTempPath())
        if (-not $resolvedTemp.StartsWith($tempBase, [System.StringComparison]::OrdinalIgnoreCase)) {
            throw "拒绝清理不在系统临时目录中的路径：$resolvedTemp"
        }
        Remove-Item -LiteralPath $resolvedTemp -Recurse -Force
    }
}
