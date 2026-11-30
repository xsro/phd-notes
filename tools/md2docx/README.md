# md2docx — Markdown 开题报告 → Word

把 `defense/2026开题/draft.md` 一键转成 **中文排版、文献交叉引用、可直接修改** 的 `.docx`。
脚本自带样式模板（不依赖任何 Word 模板文件），只依赖 `pandoc` 与 `lxml`。

## 快速开始

```bash
# 默认：把 defense/2026开题/draft.md 转成 defense/2026开题/draft.docx
uv run --no-project --with lxml tools/md2docx/md2docx.py

# 指定输入/输出
uv run --no-project --with lxml tools/md2docx/md2docx.py \
    "defense/2026开题/draft.md" -o "defense/2026开题/开题报告-2026.docx"

# 系统里已装好 pandoc + lxml 时也可以直接跑
python tools/md2docx/md2docx.py --refresh-refdoc
```

没有 pandoc 时用 `--with pypandoc-binary` 让 uv 自带一份：

```bash
uv run --no-project --with lxml --with pypandoc-binary tools/md2docx/md2docx.py
```

## 产物

```
defense/2026开题/
├── draft.md                     输入
├── draft.docx                   最终成果（默认输出）
└── build/draft/                 中间产物（--clean 可删）
    ├── draft_prep.md            ① 改写后的 Markdown（可核对引用替换）
    ├── draft_pandoc.docx        ② pandoc 原始输出
    └── build.log                构建日志
```

## 流程

```
draft.md
  │ ① steps/mdprep.py        <sup>[N]</sup>→上标内链；文献条目→书签；首个 H1→Title
  ▼
draft_prep.md
  │ ② pandoc + assets/reference.docx    宋体小四 / 1.5 倍行距 / 首行缩进 2 字符
  ▼
draft_pandoc.docx
  │ ③ steps/postprocess.py    文献样式、引用可跳转、表格框线与列宽、页脚页码
  ▼
draft.docx
```

## 处理规则

| 项 | 处理方式 |
|---|---|
| 文档标题 | 首个 `# 标题` 变成 pandoc 的 `title` 元数据 → `Title` 样式（黑体小二居中）；`--keep-heading` 可关闭 |
| 正文引用 | `<sup>[1]</sup>` → `[^\[1\]^](#ref_1)`：**上标 + 内链**；`[1]`（非上标，如表格里）→ 普通内链；`[7][8]`、`[28]–[31]` 均正确拆分 |
| 参考文献表 | 标题含「参考文献」的小节（如 `### 2.4 主要参考文献`）自动识别；条目 `[3] 作者…` 改为书签 `{#ref_3}`，**只包住 `[3]` 标签本身**，并套 `Bibliography` 样式（五号、悬挂缩进 0.85 cm） |
| 编号 | 默认**保留原编号**（本文献表按主题分组、组内非严格递增，如 `[1][2][6][40]`）；`--renumber` 可按出现顺序重排并同步改写正文引用 |
| 图注 | `**图 1** 说明` → 书签；正文 `图 1` → 内链（本稿暂无图，能力保留） |
| 引号 | 直角引号 `「」『』` → 中文双/单引号 `“”‘’`；ASCII 直引号 `"…"` 也配对成 `“…”`（`--keep-corner-quotes` 可保留直角引号） |
| 数学公式 | `$…$` / `$$…$$` 由 pandoc 转成 Word 原生 OMML 公式（显示公式居中），可在 Word 里双击编辑 |
| 表格 | 保留 pandoc 的表格，补全框线、宽度 100%、按内容估算列宽（`tblLayout=fixed`）、表头加粗居中、单元格五号、行不跨页断开 |
| 页脚 | 居中「第 X 页」页码域 |
| 版式 | A4，上下 2.54 cm、左右 3.17 cm；正文宋体/Times New Roman 小四；标题黑体 |

## 命令行参数

| 参数 | 说明 |
|---|---|
| `md` | 输入 Markdown，默认 `defense/2026开题/draft.md` |
| `-o, --output` | 输出 docx，默认 `<md 目录>/<md 文件名>.docx` |
| `--build-dir` | 中间产物目录，默认 `<md 目录>/build/<md 文件名>/` |
| `--reference-doc` | 直接指定现成的 `reference.docx`（跳过自动生成） |
| `--refresh-refdoc` | 强制重新生成 `assets/reference.docx` |
| `--renumber` | 按文献出现顺序重排编号，并同步改写正文引用 |
| `--keep-heading` | 不把首个一级标题转成 `Title` 样式 |
| `--keep-corner-quotes` | 保留直角引号 `「」`（默认转成双引号 `“”`） |
| `--skip-refs` | 不做文献交叉引用（引用退化为纯文本） |
| `--skip-figures` | 不做图注交叉引用 |
| `--ref-fields` | 引用改用 `REF` 交叉引用域（见下方说明） |
| `--no-page-numbers` | 不添加页脚页码 |
| `--clean` | 构建成功后删除中间产物目录 |
| `--pandoc` | 指定 pandoc 可执行文件 |

## 关于「REF 域」与「超链接」的选择

`--ref-fields` 会把引用写成 Word 交叉引用域（`REF _ref_3 \h`），好处是文献表改号后
全选按 F9 就能同步正文引用。但它有个坑：**Word 一旦更新域（打印、导出 PDF 时默认会
更新），域结果里的上标格式就会丢失**，正文引用变成正常大小的 `[3]`。

本稿的引用绝大多数是上标形式，因此默认**保留超链接 + 上标**（黑色、无下划线、Ctrl+点击
可跳到文献表），需要改号时用 `--renumber` 重新构建即可。只有在引用都不用上标、且更在意
「F9 自动更新」时才建议加 `--ref-fields`。

## 与 `2026changsha/tools` 的差异

参考了同仓库另一项目的 `tools/`（`main.py` + `steps/`）的思路，但这里是**独立实现**：

- 不需要 Word 模板：`assets/reference.docx` 由 pandoc 默认模板 + 本工具的中文样式定义生成；
- 文献**不做 Word 自动编号**（原编号被显式分组、并非递增），因此不需要重建 `numbering.xml`；
- 引用默认用超链接而非 `REF` 域（原因见上）；
- 增加表格列宽/表头、页码页脚、`&nbsp;` 长缩进折叠等针对本稿的排版处理。

## 目录结构

```
tools/md2docx/
├── md2docx.py         # 统一入口（0–3 步编排 + 参数）
├── steps/
│   ├── common.py      # 日志 / 默认路径 / pandoc 定位
│   ├── mdprep.py      # 步骤 1：文献与图注交叉引用、标题、引号与标签清理
│   ├── refdoc.py      # 步骤 0：生成中文 reference.docx（样式 + 页面设置）
│   └── postprocess.py # 步骤 3：文献样式、引用链接、表格、页脚页码
└── assets/
    └── reference.docx # 生成产物（--refresh-refdoc 重建）
```

## 已知限制

- 参考文献与正文引用的对应关系靠编号：正文引用了文献表里没有的编号时，会告警并保留纯文本。
- 数学公式是 pandoc 生成的 OMML，个别 LaTeX 命令（如 `\substack`）可能转换不完美。
- 表格列宽是按内容长度估算的，遇到「一格特别长」的情况可手动在 Word 里拖一下。
- 删除 `assets/reference.docx` 后首次构建会自动重建（需要 pandoc）。
