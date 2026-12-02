# Protótipo de perceção

Esta versão separa o cálculo das deteções, a visualização e a produção de gráficos. Em Windows, a análise offline usa Python.

## Testar e processar

Em PowerShell, nesta pasta:

```powershell
python -m pip install -r requirements.txt
python -m unittest discover -s tests -v
```

Com os recortes completos em `dados/video_1/` e `dados/video_2/`, corre `./executar_offline.ps1`. O script guarda o resultado numa pasta com a data e hora.

Se tens a gravação original, podes gerar os recortes e processá-los em pastas novas:

```powershell
python scripts/recortar_dados.py "C:/caminho/para/a/gravacao" --saida dados_recortados
python scripts/processar_offline.py --dados dados_recortados --saida resultados/execucao_nova
python scripts/visualizar_offline.py resultados/execucao_nova
python analysis_results.py resultados/execucao_nova
```

Cada pasta de recorte deve conter o MCAP e o respetivo `metadata.yaml`. Vê o [contrato dos dados](docs/CONTRATO.md) para interpretar os campos. A implementação final de ROS 2 está em [`trabalho_ubuntu/`](../../trabalho_ubuntu/README.md).
