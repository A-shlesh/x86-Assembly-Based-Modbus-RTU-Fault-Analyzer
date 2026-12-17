# Assemble src/modbus.asm with JWasm, run it in DOSBox with keys "AQ",
# and compare the output against tools/reference.py.
$ErrorActionPreference = "Stop"
$RepoRoot = Split-Path -Parent $PSScriptRoot
Set-Location $RepoRoot

$DosBox = "C:\Program Files (x86)\DOSBox-0.74-3\DOSBox.exe"
if (-not (Test-Path $DosBox)) {
    Write-Error "DOSBox not found at $DosBox. Install via: winget install --id DOSBox.DOSBox -e"
    exit 1
}

$OutDir = "tests\out"
New-Item -ItemType Directory -Force -Path $OutDir | Out-Null
Remove-Item "$OutDir\ACTUAL.RAW", "$OutDir\modbus.exe" -ErrorAction SilentlyContinue

# 1. Assemble with JWasm
$AsmOut = & jwasm -W3 -mz -Fo="$OutDir\modbus.exe" src\modbus.asm 2>&1 | Out-String
if ($AsmOut -notmatch "0 warnings, 0 errors" -or -not (Test-Path "$OutDir\modbus.exe")) {
    Write-Host $AsmOut
    Write-Error "Assembly failed."
    exit 1
}
$ExeSize = (Get-Item "$OutDir\modbus.exe").Length
Write-Host "Assembled: $ExeSize bytes (0 warnings, 0 errors)"

# 2. Run in DOSBox with keys A (run all) then Q (quit)
[System.IO.File]::WriteAllText("$OutDir\keys.txt", "AQ")
$ArgStr = "-noconsole -c `"mount c .`" -c `"c:`" -c `"modbus.exe < keys.txt > actual.raw`" -c `"exit`""
$Proc = Start-Process -FilePath $DosBox -WorkingDirectory $OutDir -ArgumentList $ArgStr -Wait -PassThru
if ($Proc.ExitCode -ne 0 -or -not (Test-Path "$OutDir\ACTUAL.RAW")) {
    Write-Error "DOSBox execution failed (exit code $($Proc.ExitCode))."
    exit 1
}

# 3. Compare output with tools/reference.py (strip non-echoed keys on Choice lines under < redirection)
$CheckPy = @"
import difflib, subprocess, sys

exp_raw = subprocess.check_output(['python', 'tools/reference.py', 'expected', 'AQ']).decode('ascii')
act_raw = open('tests/out/ACTUAL.RAW', 'rb').read().decode('ascii')

exp_lines = [l.replace('Choice: A', 'Choice: ').replace('Choice: Q', 'Choice: ')
             for l in exp_raw.replace('\r\n', '\n').splitlines()]
act_lines = act_raw.replace('\r\n', '\n').splitlines()

if exp_lines == act_lines:
    for t in range(1, 9):
        print(f'T{t}: PASS')
    print('ALL 8 TESTS PASS IN DOSBOX (output identical to tools/reference.py)')
    sys.exit(0)

print('\n'.join(difflib.unified_diff(exp_lines, act_lines)))
sys.exit(1)
"@

$CheckPy | python -
exit $LASTEXITCODE
