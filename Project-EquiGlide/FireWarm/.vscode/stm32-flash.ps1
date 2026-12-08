param(
    [Parameter(Mandatory = $true)]
    [ValidateSet('BuildFlash', 'Flash', 'Detect')]
    [string]$Action,
    [ValidateSet('DFU', 'ST-Link')]
    [string]$Transport,
    [string]$Elf
)

$ErrorActionPreference = 'Stop'

function Invoke-DebugConfigure {
    $output = & cmake --preset Debug
    $configureExit = $LASTEXITCODE
    $output | Write-Host
    if ($configureExit -ne 0) {
        throw "CMake configure failed (exit $configureExit)."
    }
    $directory = $output | Select-String '^-- Build files have been written to: (.+)$' |
        Select-Object -Last 1
    if (-not $directory) {
        throw 'CMake did not report the Debug build directory.'
    }
    return $directory.Matches[0].Groups[1].Value
}

try {
    Set-Location -LiteralPath (Split-Path -Parent $PSScriptRoot)
    if ($Action -ne 'Detect') {
        $buildDir = Invoke-DebugConfigure
        if (-not $Elf) {
            $queryDir = Join-Path $buildDir '.cmake/api/v1/query'
            $query = Join-Path $queryDir 'codemodel-v2'
            if (-not (Test-Path -LiteralPath $query)) {
                $null = [IO.Directory]::CreateDirectory($queryDir)
                [IO.File]::WriteAllText($query, '')
                $buildDir = Invoke-DebugConfigure
            }
        }
        if ($Action -eq 'BuildFlash') {
            & cmake --build --preset Debug
            if ($LASTEXITCODE -ne 0) {
                throw "CMake build failed (exit $LASTEXITCODE)."
            }
        }

        if (-not $Elf) {
            $replyDir = Join-Path $buildDir '.cmake/api/v1/reply'
            $index = Get-ChildItem -LiteralPath $replyDir -Filter 'index-*.json' -File |
                Sort-Object Name -Descending | Select-Object -First 1
            if (-not $index) {
                throw "CMake File API index missing in $replyDir."
            }
            $modelFile = (Get-Content -Raw -Encoding UTF8 -LiteralPath $index.FullName |
                ConvertFrom-Json).reply.'codemodel-v2'.jsonFile
            if (-not $modelFile) {
                throw 'CMake did not return the codemodel-v2 reply.'
            }
            $model = Get-Content -Raw -Encoding UTF8 -LiteralPath (Join-Path $replyDir $modelFile) |
                ConvertFrom-Json
            $config = @($model.configurations | Where-Object { $_.name -in @('Debug', '') })
            $artifacts = @(foreach ($target in $config.targets) {
                $details = Get-Content -Raw -Encoding UTF8 -LiteralPath (Join-Path $replyDir $target.jsonFile) |
                    ConvertFrom-Json
                if ($details.type -eq 'EXECUTABLE') {
                    $details.artifacts.path | Where-Object { $_ -like '*.elf' }
                }
            })
            if ($artifacts.Count -ne 1) {
                throw "Expected one Debug ELF target. Found $($artifacts.Count): $($artifacts -join ', '). Set -Elf on the flash task to select one explicitly."
            }
            $Elf = $artifacts[0]
            if (-not [IO.Path]::IsPathRooted($Elf)) {
                $Elf = Join-Path $buildDir $Elf
            }
        }
        if (-not (Test-Path -LiteralPath $Elf -PathType Leaf)) {
            throw "Debug ELF missing: $Elf. Run the build-and-flash task first."
        }
        $elfPath = (Resolve-Path -LiteralPath $Elf).Path
        Write-Host "Firmware: $elfPath"
    }

    $exe = 'STM32_Programmer_CLI.exe'
    $cli = (Get-Command $exe -CommandType Application -ErrorAction SilentlyContinue |
        Select-Object -First 1).Source
    if (-not $cli) {
        $cli = @(
            "C:/Dev/STM32CubeCLT/STM32CubeProgrammer/bin/$exe"
            (Join-Path $env:ProgramFiles "STMicroelectronics/STM32Cube/STM32CubeProgrammer/bin/$exe")
        ) | Where-Object { Test-Path -LiteralPath $_ -PathType Leaf } | Select-Object -First 1
    }
    if (-not $cli) {
        throw 'STM32CubeProgrammer CLI not found. Add its bin directory to PATH and restart VS Code.'
    }

    Write-Host "CubeProgrammer: $cli"
    if ($Transport -eq 'DFU') {
        $listing = & $cli -l usb
        $listExit = $LASTEXITCODE
        $listing | Write-Host
        if ($listExit -ne 0) {
            throw "USB enumeration failed (exit $listExit)."
        }
        $ports = [regex]::Matches(($listing -join "`n"), '(?im)^\s*Device Index[ \t]*:[ \t]*(USB\d+)\b')
        if ($ports.Count -eq 0) {
            throw 'No STM32 USB DFU device found. Hold BOOT0, tap RESET, then release BOOT0 and retry.'
        }
        if ($Action -eq 'Detect') {
            exit 0
        }
        if ($ports.Count -ne 1) {
            throw 'Multiple USB DFU devices found. Disconnect the other boards and retry.'
        }

        $sections = & arm-none-eabi-objdump.exe -h $elfPath
        if ($LASTEXITCODE -ne 0) {
            throw "Cannot read ELF sections (exit $LASTEXITCODE)."
        }
        $vector = $sections | Select-String '^\s*\d+\s+\.isr_vector\s+[0-9a-f]+\s+[0-9a-f]+\s+([0-9a-f]+)\s' |
            Select-Object -First 1
        if (-not $vector) {
            throw 'The ELF has no .isr_vector section for determining the DFU start address.'
        }
        $startAddress = '0x' + $vector.Matches[0].Groups[1].Value

        $hexPath = [IO.Path]::ChangeExtension($elfPath, '.hex')
        & arm-none-eabi-objcopy.exe -O ihex $elfPath $hexPath
        if ($LASTEXITCODE -ne 0) {
            throw "HEX conversion failed (exit $LASTEXITCODE)."
        }
        $port = $ports[0].Groups[1].Value
        $flashArgs = @('-c', "port=$port", '-w', $hexPath, '-v', '-g', $startAddress)
    }
    else {
        $flashArgs = @('-c', 'port=SWD', 'freq=4000', '-w', $elfPath, '-v', '-rst')
    }

    $programmerInfo = [Diagnostics.ProcessStartInfo]::new()
    $programmerInfo.FileName = $env:ComSpec
    $programmerInfo.UseShellExecute = $false
    $programmerInfo.EnvironmentVariables['STM32_FLASH_CLI'] = $cli
    $commandArgs = for ($index = 0; $index -lt $flashArgs.Count; $index++) {
        $argumentName = "STM32_FLASH_ARGUMENT_$index"
        $programmerInfo.EnvironmentVariables[$argumentName] = $flashArgs[$index]
        '"!' + $argumentName + '!"'
    }
    # Match the BreathLight terminal task: CP437 and native console output.
    $programmerInfo.Arguments = '/d /v:on /s /c "chcp 437 >nul && "!STM32_FLASH_CLI!" ' +
        ($commandArgs -join ' ') + '"'
    $programmer = [Diagnostics.Process]::Start($programmerInfo)
    try {
        $programmer.WaitForExit()
        $flashExit = $programmer.ExitCode
    }
    finally {
        $programmer.Dispose()
    }
    if ($flashExit -ne 0) {
        throw "$Transport programming, verification, or application start failed (exit $flashExit)."
    }
}
catch {
    [Console]::Error.WriteLine($_.Exception.Message)
    exit 1
}
