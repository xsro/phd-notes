# -*- coding: utf-8 -*-
"""公共工具：日志、路径解析、pandoc 定位。"""
import os
import shutil

# tools/md2docx 目录（本文件位于 tools/md2docx/steps/common.py）
TOOL_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ASSETS_DIR = os.path.join(TOOL_DIR, "assets")
REFERENCE_DOCX = os.path.join(ASSETS_DIR, "reference.docx")

# 仓库根目录（phd-notes）与默认输入文档
REPO_DIR = os.path.dirname(os.path.dirname(TOOL_DIR))
DEFAULT_MD = os.path.join(REPO_DIR, "defense", "2026开题", "draft.md")


class Logger:
    """同时输出到控制台与日志文件。"""

    def __init__(self, logfile=None):
        self.logfile = logfile
        self._fh = open(logfile, "w", encoding="utf-8") if logfile else None

    def __call__(self, msg=""):
        try:
            print(msg, flush=True)
        except UnicodeEncodeError:  # 控制台代码页不支持时退化为替换字符
            print(str(msg).encode("utf-8", "replace").decode("utf-8", "replace"), flush=True)
        if self._fh:
            self._fh.write(str(msg) + "\n")
            self._fh.flush()

    def close(self):
        if self._fh:
            self._fh.close()
            self._fh = None


def find_pandoc(explicit=None):
    """按 显式路径 → PATH → pypandoc 自带二进制 的顺序查找 pandoc。"""
    if explicit:
        if os.path.isfile(explicit):
            return explicit
        found = shutil.which(explicit)
        if found:
            return found
        raise FileNotFoundError("指定的 pandoc 不存在: %s" % explicit)
    found = shutil.which("pandoc")
    if found:
        return found
    try:
        import pypandoc
        return pypandoc.get_pandoc_path()
    except Exception:  # noqa: BLE001
        return None
