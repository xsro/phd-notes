#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Markdown 开题报告 → Word（.docx）一键构建。

默认把 `defense/2026开题/draft.md` 转成同名 docx，可以直接打开继续修改。

用法::

    # 依赖由 uv 现场提供（需要系统里有 pandoc）
    uv run --no-project --with lxml tools/md2docx/md2docx.py

    # 指定输入/输出
    uv run --no-project --with lxml tools/md2docx/md2docx.py \
        "defense/2026开题/draft.md" -o "defense/2026开题/开题报告.docx"

    # 装好 lxml + pandoc 后也可以直接跑
    python tools/md2docx/md2docx.py --refresh-refdoc

构建流程（详见 README.md）::

    draft.md
      │ ① steps/mdprep.py     <sup>[N]</sup> → 上标内链；文献条目 → 书签；标题 → Title
      ▼
    build/draft/draft_prep.md
      │ ② pandoc + assets/reference.docx   中文样式（宋体小四/1.5 倍行距/首行缩进）
      ▼
    build/draft/draft_pandoc.docx
      │ ③ steps/postprocess.py   文献样式、引用 → REF 交叉引用域、表格、页脚页码
      ▼
    draft.docx   （可直接编辑；Ctrl+点击引用可跳转，F9 可更新域）
"""
import argparse
import os
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
if HERE not in sys.path:
    sys.path.insert(0, HERE)

for _stream in (sys.stdout, sys.stderr):
    try:
        _stream.reconfigure(encoding="utf-8", errors="replace")
    except Exception:  # noqa: BLE001
        pass

from steps import common, mdprep  # noqa: E402


def _load_lxml_steps():
    """refdoc/postprocess 依赖 lxml，缺失时给出友好提示。"""
    try:
        from steps import postprocess, refdoc
    except ImportError as e:  # noqa: BLE001
        print("[error] 缺少依赖 lxml（%s）。" % e)
        print("        请改用：uv run --no-project --with lxml tools/md2docx/md2docx.py")
        return None, None
    return refdoc, postprocess


def parse_args(argv):
    p = argparse.ArgumentParser(
        prog="md2docx.py",
        description="Markdown 开题报告 -> Word（中文样式 + 文献交叉引用）",
        formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="默认输入: %s" % common.DEFAULT_MD)
    p.add_argument("md", nargs="?", default=common.DEFAULT_MD,
                   help="输入 Markdown（默认 defense/2026开题/draft.md）")
    p.add_argument("-o", "--output", default=None,
                   help="输出 docx（默认 <md 所在目录>/<md 文件名>.docx）")
    p.add_argument("--build-dir", default=None,
                   help="中间产物目录（默认 <md 所在目录>/build/<md 文件名>/）")
    p.add_argument("--reference-doc", default=None,
                   help="直接指定 reference.docx（跳过自动生成）")
    p.add_argument("--refresh-refdoc", action="store_true",
                   help="强制重新生成 assets/reference.docx")
    p.add_argument("--ref-order", choices=("citation", "list"), default="citation",
                   help="文献编号顺序：citation=按正文首次引用顺序（默认，国标顺序编码制），"
                        "list=按文献表现有顺序")
    p.add_argument("--keep-ref-groups", action="store_true",
                   help="保留文献表中的分组小标题（默认合并为单一连续列表）")
    p.add_argument("--keep-ref-notes", action="store_true",
                   help="保留 okb #id /“作者信息待补”等内部标记（默认删除）")
    p.add_argument("--no-gbt", action="store_true",
                   help="不做 GB/T 7714 条目规范化（作者姓名改序、>3 作者取前 3 等）")
    p.add_argument("--keep-heading", action="store_true",
                   help="不把首个一级标题转成 Title 样式")
    p.add_argument("--keep-corner-quotes", action="store_true",
                   help="保留直角引号「」（默认转成双引号“”）")
    p.add_argument("--skip-refs", action="store_true",
                   help="跳过文献交叉引用（只做排版转换）")
    p.add_argument("--skip-figures", action="store_true",
                   help="跳过图注交叉引用")
    p.add_argument("--no-page-numbers", action="store_true",
                   help="不添加页脚页码")
    p.add_argument("--ref-fields", action="store_true",
                   help="引用改用 REF 交叉引用域（可 F9 更新；但 Word 更新域后会丢失上标）")
    p.add_argument("--clean", action="store_true",
                   help="构建成功后删除中间产物目录")
    p.add_argument("--pandoc", default=None, help="指定 pandoc 可执行文件")
    return p.parse_args(argv)


def main(argv=None):
    args = parse_args(argv if argv is not None else sys.argv[1:])
    refdoc, postprocess = _load_lxml_steps()
    if refdoc is None:
        return 5

    md_abs = os.path.abspath(args.md)
    if not os.path.isfile(md_abs):
        print("[error] 找不到输入文件: %s" % md_abs)
        return 2
    stem = os.path.splitext(os.path.basename(md_abs))[0]
    md_dir = os.path.dirname(md_abs)

    build_dir = os.path.abspath(
        args.build_dir or os.path.join(md_dir, "build", stem))
    os.makedirs(build_dir, exist_ok=True)
    log = common.Logger(os.path.join(build_dir, "build.log"))

    out_docx = os.path.abspath(args.output or os.path.join(md_dir, stem + ".docx"))
    prep_md = os.path.join(build_dir, stem + "_prep.md")
    raw_docx = os.path.join(build_dir, stem + "_pandoc.docx")

    log("=" * 66)
    log("输入: %s" % md_abs)
    log("输出: %s" % out_docx)
    log("=" * 66)

    pandoc = common.find_pandoc(args.pandoc)
    if not pandoc and not args.reference_doc:
        log("[error] 未找到 pandoc。请安装 pandoc，或改用 "
            "`uv run --no-project --with lxml --with pypandoc-binary "
            "tools/md2docx/md2docx.py`。")
        log.close()
        return 3

    # ── 0. reference.docx（中文样式模板）──
    log("[0] 样式模板 ...")
    if args.reference_doc:
        ref = os.path.abspath(args.reference_doc)
        if not os.path.isfile(ref):
            log("[error] 指定的 reference.docx 不存在: %s" % ref)
            log.close()
            return 2
        log("  使用指定模板: %s" % ref)
    else:
        ref = refdoc.ensure(pandoc, refresh=args.refresh_refdoc, log=log)

    # ── 1. Markdown 预处理（文献交叉引用 / 图注 / 标题）──
    log("[1] Markdown 预处理 ...")
    mdprep.run(
        md_abs, prep_md,
        ref_order=args.ref_order,
        flat_refs=not args.keep_ref_groups,
        clean_refs=not args.keep_ref_notes,
        gbt_refs=not args.no_gbt,
        extract_title=not args.keep_heading,
        corner_quotes=not args.keep_corner_quotes,
        log=log)
    src_md = prep_md
    if args.skip_refs or args.skip_figures:
        src_md = _strip_links(prep_md, build_dir, stem,
                              drop_refs=args.skip_refs,
                              drop_figs=args.skip_figures, log=log)

    # ── 2. pandoc -> docx ──
    log("[2] pandoc 转 docx ...")
    cmd = [pandoc, src_md, "-o", raw_docx,
           "--reference-doc=%s" % ref,
           "--resource-path=%s" % md_dir]
    log("  $ " + " ".join(cmd))
    try:
        subprocess.run(cmd, check=True)
    except subprocess.CalledProcessError as e:
        log("[error] pandoc 失败（退出码 %s）" % e.returncode)
        log.close()
        return 4
    log("  -> %s" % raw_docx)

    # ── 3. docx 后处理（REF 域 / 文献样式 / 表格 / 页码）──
    log("[3] docx 后处理 ...")
    try:
        postprocess.run(raw_docx, out_docx,
                        page_numbers=not args.no_page_numbers,
                        ref_fields=args.ref_fields, log=log)
    except ImportError:
        log("[error] 缺少 lxml。请用 `uv run --no-project --with lxml "
            "tools/md2docx/md2docx.py ...` 重新运行，或 pip install lxml。")
        log.close()
        return 5
    except Exception as e:  # noqa: BLE001
        log("[error] 后处理失败：%s" % e)
        log.close()
        return 6

    log("-" * 66)
    log("完成: %s" % out_docx)
    log("提示: 在 Word 中 Ctrl+点击文献引用可跳转到文献表。")

    if args.clean:
        shutil.rmtree(build_dir, ignore_errors=True)
        log.close()
    else:
        log("中间产物: %s" % build_dir)
        log.close()
    return 0


def _strip_links(md_path, build_dir, stem, drop_refs, drop_figs, log):
    """`--skip-refs/--skip-figures` 时把内链还原成纯文本。"""
    import re
    with open(md_path, encoding="utf-8") as f:
        text = f.read()

    def _unlink(kind):
        pattern = re.compile(r"\[((?:\\.|[^\]\\])*)\]\(#%s_\d+\)" % kind)
        return pattern.sub(lambda m: m.group(1), text)

    if drop_refs:
        text = re.sub(r"\{\#ref_\d+\}", "", text)
        text = _unlink("ref")
    if drop_figs:
        text = re.sub(r"\{\#fig_\d+\}", "", text)
        text = _unlink("fig")
    dst = os.path.join(build_dir, stem + "_nolinks.md")
    with open(dst, "w", encoding="utf-8") as f:
        f.write(text)
    log("  已按参数去掉交叉引用内链 -> %s" % dst)
    return dst


if __name__ == "__main__":
    sys.exit(main())
