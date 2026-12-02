param([string]$PythonExe = '')
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $PSScriptRoot
if (-not $PythonExe) {
    $pythonDoProjeto = Join-Path (Split-Path -Parent $PSScriptRoot) '.venv\Scripts\python.exe'
    if (Test-Path -LiteralPath $pythonDoProjeto) { $PythonExe = $pythonDoProjeto }
    else { $PythonExe = 'python' }
}
$env:OPENBLAS_NUM_THREADS = '1'
$env:OMP_NUM_THREADS = '1'
$saidaNova = Join-Path 'resultados' ('execucao_' + (Get-Date -Format 'yyyyMMdd_HHmmss_fff'))
& $PythonExe -m unittest discover -s tests -v
if ($LASTEXITCODE -ne 0) { throw 'Falharam os testes do motor.' }
& $PythonExe scripts/processar_offline.py --saida $saidaNova
if ($LASTEXITCODE -ne 0) { throw 'Falhou o processamento.' }
& $PythonExe scripts/visualizar_offline.py $saidaNova
if ($LASTEXITCODE -ne 0) { throw 'Falhou a visualização.' }
& $PythonExe analysis_results.py $saidaNova
if ($LASTEXITCODE -ne 0) { throw 'Falhou a análise dos CSV.' }
& $PythonExe scripts/verificar_resultados.py $saidaNova
if ($LASTEXITCODE -ne 0) { throw 'Falhou a verificação dos resultados.' }
Write-Output "Concluído: $saidaNova"
