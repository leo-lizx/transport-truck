# 舵机应用主机行为测试

模式 5 编译真实应用与 `drv_servo.c`，用 GPIO、PWM 桩核对 C15、C12 输入和 D14 输出。模式 6 使用转台舵机桩。主机测试不验证实车转角、供电和实际波形。

- 模式 5 覆盖上电直接锁仓、开仓和抽销中复位、C15 首次开仓、再次锁仓，C12 从两端回中保持、两键同时按下回中优先、回中后 C15 先锁仓、长按、上电按住、去抖、丢帧、时间回绕、运动中反向与限速。按实车方向检查 D14 脉宽下降时快速抽销、上升时慢速插销。
- 模式 6：上电保持 90°、四键粗调与微调、按键去抖、长按只调一次、
  重启时按住须先松开、Live Watch 与按键交替调角、端点限幅和回写。
  复用 `tests/stepper/stubs/zf_driver_gpio.h` 的四键声明，执行固件相同的按键扫描代码。

## Windows／MSVC 运行

需要已安装 Visual Studio C++ 工具链。以下命令把所有产物放在临时目录：

```powershell
$repoRoot = 'E:\car\transport-truck'
$vswhere = 'C:\Program Files (x86)\Microsoft Visual Studio\Installer\vswhere.exe'
$vsRoot = & $vswhere -latest -products '*' -requires Microsoft.VisualStudio.Component.VC.Tools.x86.x64 -property installationPath
if (-not $vsRoot) { throw '未找到 MSVC C++ 工具链' }
$devScript = Join-Path $vsRoot 'VC\Auxiliary\Build\vcvars64.bat'
$buildDir = Join-Path ([IO.Path]::GetTempPath()) 'transport-servo-host-tests'
New-Item -ItemType Directory -Path $buildDir -Force | Out-Null
Push-Location -LiteralPath $buildDir
try {
    foreach ($app in 'servo_test', 'servo_sequence') {
        $test = if ($app -eq 'servo_sequence') { 'servo_sequence_test' } else { 'servo_test' }
        $driver = if ($app -eq 'servo_test') { ' "' + $repoRoot + '\project\code\drv_servo.c"' } else { '' }
        $command = 'call "' + $devScript + '" >nul && cl /nologo /W4 /WX /utf-8 /TC /I"' + $repoRoot + '\tests\servo\stubs" /I"' + $repoRoot + '\tests\stepper\stubs" /I"' + $repoRoot + '\project\code" "' + $repoRoot + '\tests\servo\test_app_' + $test + '.c" "' + $repoRoot + '\project\code\app_' + $app + '.c"' + $driver + ' /Fe:test_' + $app + '.exe && test_' + $app + '.exe'
        & cmd.exe /d /c $command
        if ($LASTEXITCODE -ne 0) { throw "$app 编译或行为测试失败" }
    }
} finally {
    Pop-Location
}
```

通过时两组测试都输出 `0 failures`。实机标定步骤见[运行模式说明](../../docs/运行模式说明.md)的模式 5 和模式 6。
