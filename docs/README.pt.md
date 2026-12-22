<p align="center">
  <img src="../assets/volpe.png" alt="Volpe Studio" width="120">
</p>

<h1 align="center">Volpe Studio</h1>

<p align="center">
  <a href="../README.md">English</a> |
  <a href="README.it.md">Italiano</a> |
  <a href="README.de.md">Deutsch</a> |
  <a href="README.fr.md">Français</a> |
  <a href="README.es.md">Español</a> |
  <b>Português</b> |
  <a href="README.zh.md">简体中文</a>
</p>

<p align="center">
  <a href="https://github.com/ALENOC/volpe-studio/releases"><img src="https://img.shields.io/github/v/release/ALENOC/volpe-studio?include_prereleases&label=release&color=f0954a" alt="Release"></a>
  <a href="../LICENSE"><img src="https://img.shields.io/badge/license-GPL--3.0--or--later-blue" alt="License: GPL-3.0-or-later"></a>
  <a href="https://github.com/ALENOC/volpe-studio/actions/workflows/package.yml"><img src="https://github.com/ALENOC/volpe-studio/actions/workflows/package.yml/badge.svg?branch=main" alt="Package"></a>
  <a href="https://github.com/ALENOC/volpe-studio/releases"><img src="https://img.shields.io/badge/status-beta-orange" alt="Status: beta"></a>
  <a href="https://github.com/ALENOC/volpe-studio/releases"><img src="https://img.shields.io/badge/Linux-amd64-333?logo=linux&logoColor=white" alt="Linux amd64"></a>
  <a href="../volpe/README.md"><img src="https://img.shields.io/badge/Rust-stable-b7410e?logo=rust&logoColor=white" alt="Written in Rust"></a>
  <a href="MANUAL.md"><img src="https://img.shields.io/badge/MCP%20server-18%20tools-6f42c1" alt="MCP server: 18 tools"></a>
</p>

Software livre para Linux para o scanner 3D 3DMakerpro **Fox**: digitalizar, limpar, medir e exportar. Escrito em Rust.

<p align="center">
<picture>
  <source media="(prefers-color-scheme: light)" srcset="images/edit-light.png">
  <img src="images/edit-dark.png" alt="Volpe Studio com o modelo terminado de uma figura de urso" width="100%">
</picture>
<br>
<sub>Uma figura de urso digitalizada com o Fox e aberta no Volpe Studio. As digitalizações em bruto foram limpas, alinhadas e unidas <b>por um assistente de IA através do servidor MCP</b> do Volpe Studio. Usou também scripts próprios: ver abaixo.</sub>
</p>

> **Esta é uma versão beta.** Foi testada com um único Fox, num único computador com Ubuntu. Guarde uma cópia do que é importante.
>
> **Precisa do ficheiro de calibração do seu próprio scanner** (`calib_<número de série>.txt`). O Volpe Studio não o pode criar nem descarregar, e não digitaliza sem ele. Se não o tiver, peça-o a quem vendeu ou fabricou o seu scanner. Abrir, editar e medir modelos funciona sem scanner.

## O que faz

- **Digitalizar** à mão ou num prato giratório, com pré-visualização 3D em direto
- **Limpar**: fundo, pontos isolados, peças soltas, buracos, suavização
- **Reparar** uma digitalização em que o objeto ficou registado duas vezes
- **Unir** várias digitalizações do mesmo objeto num só modelo
- **Medir** distâncias, ângulos, áreas, volumes, secções e espessuras
- **Texturizar** com fotos comuns (o Fox só vê tons de cinzento)
- **Exportar** para PLY, OBJ, STL, XYZ, ASC e OFF, para impressão 3D ou CAD
- **Trabalhar com assistentes de IA** através do servidor MCP incluído
- Sete idiomas, tema escuro e claro

## Da digitalização em bruto ao modelo terminado, com IA

<p align="center">
<picture>
  <source media="(prefers-color-scheme: light)" srcset="images/before-light.png">
  <img src="images/before-dark.png" alt="Digitalização em bruto" width="49%">
</picture>
<picture>
  <source media="(prefers-color-scheme: light)" srcset="images/after-light.png">
  <img src="images/after-dark.png" alt="Depois do assistente de IA" width="49%">
</picture>
<br>
<sub><b>A otimização foi feita por um assistente de IA com MCP, e não com um único clique no programa.</b> À esquerda: uma digitalização em bruto em que o seguimento se perdeu e o urso ficou registado duas vezes. À direita: o resultado. O assistente usou as ferramentas MCP para o primeiro alinhamento e para a superfície final, e scripts próprios para recolocar 940 fotogramas de três digitalizações, retirar o fundo e corrigir as pontas do nariz e dos pés. A parte de baixo vem de duas digitalizações anteriores. Estes passos são agora ferramentas MCP e botões do programa.</sub>
</p>

## Instalação

Descarregue o `.deb` para Ubuntu 22.04 ou posterior, ou Debian 12 ou posterior (amd64) das [versões publicadas](https://github.com/ALENOC/volpe-studio/releases) e depois:

```bash
sudo apt install ./volpe_*_amd64.deb
```

## Primeira digitalização

1. Ligue o scanner e importe o ficheiro de calibração dele no menu **Dispositivo**.
2. Escolha **À mão**. Mantenha o objeto a 25-40 cm e baixe o brilho até não aparecer vermelho.
3. Se o scanner estiver parado e rodar o objeto, assinale **Ignorar o fundo** e deixe pelo menos 5 cm livres atrás do objeto.
4. Prima **Digitalizar** e mova-se devagar. Se o seguimento se perder, volte a uma parte já digitalizada e espere.
5. Prima **Terminar** e aguarde: é nesta altura que os pequenos desvios são corrigidos.
6. Em **Editar**, use **Processar** para transformar os pontos numa superfície.

Se o objeto aparecer a dobrar, abra **Dispositivo** > **Fotogramas da digitalização** e prima **Reparar digitalização**: cada fotograma volta ao seu lugar.

Para completar a parte de baixo, digitalize o objeto outra vez noutra posição. Em **Editar**, mostre as duas digitalizações e prima o botão grande **Alinhar**. Depois escolha **Unir a partir dos fotogramas (melhor qualidade)**, ou **Preencher só o que falta à referência** para acrescentar só as zonas em falta.

## Assistentes de IA: o servidor MCP

O MCP é uma forma comum de os assistentes de IA usarem programas. O Volpe Studio inclui um servidor, `volpe-mcp`, que dá 18 ferramentas ao assistente. Peça por palavras suas, por exemplo:

- "Nesta digitalização o objeto está a dobrar. Repara-a e mostra-me o resultado."
- "Limpa esta digitalização, fecha os buracos e guarda um STL para impressão."
- "Alinha estas duas digitalizações, une-as e diz-me o tamanho do modelo."
- "Que espessura têm as paredes desta peça? Mede uma secção a 20 mm."

### O que pode fazer

| Ferramentas | Para que servem |
|---|---|
| `check_scan` | dizer se uma digitalização está boa e o que fazer a seguir |
| `repair_scan` | recolocar cada fotograma: corrigir um objeto a dobrar ou unir várias digitalizações com o melhor detalhe |
| `complete_scan` | preencher só as zonas em falta com outra digitalização |
| `clean_scan` | retirar o fundo e as peças soltas |
| `view_model` | ver o modelo: imagens de até oito lados |
| `process_mesh` | reparar, suavizar, simplificar e reconstruir uma superfície, com detalhe ajustável |
| `align_meshes` | alinhar duas digitalizações e uni-las |
| `measure_mesh` | área, volume, secções, espessura das paredes, curvatura |
| `mesh_info` | tamanho, pontos e triângulos de um modelo |
| `convert` | mudar de formato: PLY, OBJ, STL, ASC, XYZ |
| `fuse` | juntar mapas de profundidade em pontos ou numa superfície |
| `probe` `capture` | encontrar o scanner e captar pares de imagens |
| `calib_store` `calib_parse` `device_validate` `brightness_levels` | ler e guardar ficheiros de calibração, listar os níveis de brilho |
| `turntable_discover` | listar as portas série dos pratos giratórios |

Um trabalho habitual: verificar a digitalização, repará-la, preencher o que falta, criar a superfície e ver o resultado.

### O que não pode fazer

Não controla a janela do programa e não faz digitalizações à mão. Trabalha com ficheiros: abra o resultado no Volpe Studio para o ver. Não pode inventar o que o scanner nunca viu: os buracos fechados são uma suposição.

### Ligar um assistente

Abra **Ficheiro** > **Definições** > **Assistentes de IA**, prima **Copiar** e cole o texto nas definições MCP do seu assistente. **Verificar o servidor** indica se funciona.

```json
{
  "mcpServers": {
    "volpe": { "command": "/usr/bin/volpe-mcp" }
  }
}
```

<p align="center">
<picture>
  <source media="(prefers-color-scheme: light)" srcset="images/mcp-settings-light.png">
  <img src="images/mcp-settings-dark.png" alt="A página Assistentes de IA das definições" width="100%">
</picture>
</p>

### É você que decide o que é permitido

- **Permitir assistentes de IA** ativa ou bloqueia todas as ferramentas.
- **Permitir o uso do scanner** abrange o scanner e as portas dos pratos giratórios.
- **Permitir imagens dos modelos** está desligado no início. Quando está ligado, o assistente pode ver o que digitalizou.
- **Limitar a uma pasta** mantém as ferramentas dentro de uma só pasta.

O servidor funciona no seu computador, só quando o assistente o inicia, e não abre portas de rede. No entanto, as respostas das ferramentas (nomes de ficheiros, dimensões, número de série do scanner, valores de um ficheiro de calibração) chegam ao assistente e, possivelmente, à empresa que o gere. As ferramentas nunca substituem um ficheiro que já existia. Verifique o resultado mesmo assim.

## Limites a conhecer

- Objetos brilhantes, transparentes ou muito escuros deixam buracos: um spray matificante ajuda.
- Objetos lisos e redondos (uma bola, um cilindro) não dão referências ao seguimento.
- Movimentos rápidos podem perder o seguimento e registar o objeto duas vezes. **Reparar digitalização** corrige muitas vezes o problema, mas nem sempre.
- Ainda por verificar: outros Fox, pratos giratórios motorizados, o anel de luz e projetos criados com um telemóvel.
- As traduções precisam de revisão por falantes nativos.

## Problemas e ideias

Abra uma [issue](https://github.com/ALENOC/volpe-studio/issues/new/choose) e escolha o formulário adequado. Não publique o seu ficheiro de calibração nem o número de série, e lembre-se de que um ficheiro `.frames` contém a forma do que digitalizou.

## Mais

- [Manual: todas as funções, linha de comandos, compilação (em inglês)](MANUAL.md)
- [Contribuir (em inglês)](../CONTRIBUTING.md)

## Licença

<a href="../LICENSE"><img src="https://img.shields.io/badge/license-GPL--3.0--or--later-blue?style=for-the-badge" alt="GPL-3.0-or-later"></a>

O Volpe Studio é software livre sob a [GNU GPL](../LICENSE), versão 3 ou posterior, sem qualquer garantia. O que digitaliza é seu. [A licença explicada em palavras simples](license/pt.md).

Projeto independente, não afiliado à 3DMakerpro nem aprovado por ela. Os nomes de produtos pertencem aos seus proprietários e indicam apenas o hardware suportado.
