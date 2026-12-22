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
  <a href="README.pt.md">Português</a> |
  <b>简体中文</b>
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

适用于 3DMakerpro **Fox** 三维扫描仪的 Linux 自由软件：扫描、清理、测量和导出。使用 Rust 编写。

<p align="center">
<picture>
  <source media="(prefers-color-scheme: light)" srcset="images/edit-light.png">
  <img src="images/edit-dark.png" alt="Volpe Studio 中显示的小熊摆件成品模型" width="100%">
</picture>
<br>
<sub>用 Fox 扫描并在 Volpe Studio 中打开的小熊摆件。原始扫描数据<b>由 AI 助手通过 Volpe Studio 的 MCP 服务器</b>清理、对齐并合并。 助手还使用了自己编写的脚本，详见下文。</sub>
</p>

> **这是测试版。** 仅在一台 Fox 和一台 Ubuntu 电脑上测试过。请备份重要数据。
>
> **您需要自己扫描仪的标定文件**（`calib_<序列号>.txt`）。Volpe Studio 无法创建或下载该文件，没有它就不能扫描。如果没有，请向扫描仪的销售商或制造商索取。打开、编辑和测量模型不需要扫描仪。

## 功能

- **扫描**：手持或使用转台，实时三维预览
- **清理**：背景、孤立点、分离碎片、孔洞、平滑
- **修复**：处理物体被记录两次的扫描
- **合并**：把同一物体的多次扫描合成一个模型
- **测量**：距离、角度、面积、体积、截面和壁厚
- **纹理**：来自普通照片（Fox 本身只能看到灰度）
- **导出**：PLY、OBJ、STL、XYZ、ASC 和 OFF，用于 3D 打印或 CAD
- **与 AI 助手协作**：通过内置的 MCP 服务器
- 七种语言，深色和浅色主题

## 借助 AI，从原始扫描到成品模型

<p align="center">
<picture>
  <source media="(prefers-color-scheme: light)" srcset="images/before-light.png">
  <img src="images/before-dark.png" alt="原始扫描" width="49%">
</picture>
<picture>
  <source media="(prefers-color-scheme: light)" srcset="images/after-light.png">
  <img src="images/after-dark.png" alt="AI 助手处理后" width="49%">
</picture>
<br>
<sub><b>优化工作由 AI 助手借助 MCP 完成，并非在程序中一键得到。</b> 左图：一次原始扫描，跟踪丢失后小熊被记录了两次。右图：处理结果。助手使用 MCP 工具完成初次对齐和最终表面，并用自己编写的脚本重新定位三次扫描的 940 帧、去除背景、修正鼻尖和脚尖。底部来自之前的两次扫描。 这些步骤现在已成为 MCP 工具和程序中的按钮。</sub>
</p>

## 安装

从[发布页面](https://github.com/ALENOC/volpe-studio/releases)下载适用于 Ubuntu 22.04 及以上或 Debian 12 及以上（amd64）的 `.deb`，然后运行：

```bash
sudo apt install ./volpe_*_amd64.deb
```

## 第一次扫描

1. 连接扫描仪，在 **设备** 菜单中导入它的标定文件。
2. 选择 **手持**。物体保持在 25 到 40 厘米处，降低亮度直到不再出现红色。
3. 如果扫描仪不动而您转动物体，请勾选 **忽略背景**，并在物体后面留出至少 5 厘米的空间。
4. 按 **扫描** 并缓慢移动。如果跟踪丢失，请回到已扫描的部分并等待。
5. 按 **完成** 并等待：此时会修正微小的偏移。
6. 在 **编辑** 中使用 **处理** 把点转换为表面。

如果物体出现重影，请打开 **设备** > **扫描帧** 并按 **修复扫描**：每一帧都会重新放到正确位置。

要补全底部，请换一个姿势再次扫描物体。在 **编辑** 中显示两次扫描，按大按钮 **对齐**。然后选择 **从帧合并（最佳质量）**，或选择 **只补全参考对象缺少的部分** 只添加缺少的部分。

## AI 助手：MCP 服务器

MCP 是 AI 助手使用程序的一种通用方式。Volpe Studio 自带服务器 `volpe-mcp`，为助手提供 18 个工具。您可以用自己的话提出要求，例如：

- “这个扫描里物体出现了两次。请修复它并让我看看结果。”
- “清理这个扫描，封闭孔洞，并保存用于打印的 STL。”
- “对齐这两次扫描，合并它们，并告诉我模型有多大。”
- “这个零件的壁有多厚？在 20 毫米处测量一个截面。”

### 它能做什么

| 工具 | 用途 |
|---|---|
| `check_scan` | 说明扫描质量如何以及下一步该做什么 |
| `repair_scan` | 重新放置每一帧：修正重影的物体，或把多次扫描合成细节最佳的一次 |
| `complete_scan` | 用另一次扫描只补全缺少的部分 |
| `clean_scan` | 去除背景和分离碎片 |
| `view_model` | 查看模型：最多八个方向的图像 |
| `process_mesh` | 修复、平滑、简化和重建表面，细节可调 |
| `align_meshes` | 对齐两次扫描并合并 |
| `measure_mesh` | 面积、体积、截面、壁厚、曲率 |
| `mesh_info` | 模型的尺寸、点数和三角形数 |
| `convert` | 转换格式：PLY、OBJ、STL、ASC、XYZ |
| `fuse` | 把深度图融合为点云或表面 |
| `probe` `capture` | 查找扫描仪并拍摄成对图像 |
| `calib_store` `calib_parse` `device_validate` `brightness_levels` | 读取和保存标定文件，列出亮度级别 |
| `turntable_discover` | 列出转台的串口 |

常见流程：检查扫描，修复，补全缺少的部分，生成表面，查看结果。

### 它不能做什么

它不控制程序窗口，也不执行手持扫描。它处理的是文件：请在 Volpe Studio 中打开结果查看。它无法凭空生成扫描仪从未看到的部分：封闭的孔洞只是推测。

### 连接助手

打开 **文件** > **设置** > **AI 助手**，按 **复制**，把内容粘贴到助手的 MCP 设置中。**检查服务器** 会告诉您它是否正常工作。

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
  <img src="images/mcp-settings-dark.png" alt="设置中的 AI 助手页面" width="100%">
</picture>
</p>

### 由您决定允许什么

- **允许 AI 助手**：开启或关闭所有工具。
- **允许使用扫描仪**：涉及扫描仪和转台端口。
- **允许模型图像**：默认关闭。开启后，助手可以看到您扫描的内容。
- **限制到一个文件夹**：让工具只能使用一个文件夹。

服务器在您的电脑上运行，仅在助手启动它时运行，不打开任何网络端口。但工具返回的内容（文件名、尺寸、扫描仪序列号、标定文件中的数值）会传给助手，也可能传给运营该助手的公司。工具绝不会替换原先已存在的文件。但仍请检查结果。

## 需要了解的限制

- 反光、透明或很暗的物体会留下孔洞：使用哑光喷剂会有帮助。
- 光滑的圆形物体（球、圆柱）无法为跟踪提供参照。
- 移动过快可能丢失跟踪，使物体被记录两次。**修复扫描** 通常可以修正，但并非总是有效。
- 尚未验证：其他 Fox 设备、电动转台、环形灯以及用手机创建的项目。
- 译文需要母语人士审阅。

## 问题与建议

请提交 [issue](https://github.com/ALENOC/volpe-studio/issues/new/choose) 并选择合适的表单。不要公开您的标定文件或序列号，并请注意 `.frames` 文件包含所扫描物体的形状。

## 更多

- [手册：全部功能、命令行、从源码构建（英文）](MANUAL.md)
- [参与贡献（英文）](../CONTRIBUTING.md)

## 许可证

<a href="../LICENSE"><img src="https://img.shields.io/badge/license-GPL--3.0--or--later-blue?style=for-the-badge" alt="GPL-3.0-or-later"></a>

Volpe Studio 是自由软件，采用 [GNU GPL](../LICENSE) 第 3 版或更高版本，不提供任何担保。您扫描的内容归您所有。[用通俗的话解释许可证](license/zh.md)。

独立项目，与 3DMakerpro 没有从属关系，也未获其认可。产品名称归其所有者所有，仅用于说明支持的硬件。
