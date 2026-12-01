# -*- coding: utf-8 -*-
"""步骤 1/2：Markdown 预处理（文献交叉引用 + 图注 + 排版规范化）。

文献部分：

1. **按正文首次引用顺序重编号**（GB/T 7714 顺序编码制）：正文第一次出现的引用为
   [1]，依次类推；文献表按新编号重排为单一平坦列表（`--ref-order list` 可改为
   保持文献表顺序，`--keep-ref-groups` 可保留分组小标题）。
2. **条目规范化**（`--no-gbt` 可关）：删除 `okb #id`、「（作者信息待补）」等内部标记；
   英文作者改为“姓 名缩写”（`B. M. Chen` → `CHEN B M`），作者多于 3 位取前 3 +
   等/et al；页区间改用半角连字符；括号内全为西文时改用半角括号。
3. **引用 → 内链**：`<sup>[3]</sup>` → 上标内链，`[3]` → 普通内链；区间引用（如
   `[3]–[6]`）按新编号重新压缩成若干连续段（`[5]–[8]`、`[9]、[24]–[27]`）。
   数学公式 `$…$`、行内代码 `` `…` `` 内的方括号一律不处理。

其他：

4. **标题提取**：文档首个一级标题 `# 题目` 变成 pandoc 的 `title` 元数据，由
   reference.docx 的 `Title` 样式排版（居中、黑体、小二）。
5. **图注**：`**图 1** 说明` → 书签，正文 `图 1` → 内链。
6. **排版清理**：去残留的 `<sup>` / `<br>` 标签、折叠长 `&nbsp;` 缩进、直角引号
   `「」` 转中文双/单引号 `“”‘’`、ASCII 直引号配对成 `“…”`。
"""
import re

HEAD_RE = re.compile(r"^\s{0,3}(#{1,6})\s+(.*?)\s*#*\s*$")
ENTRY_RE = re.compile(r"^\[(\d+)\](?:[ \t]+(.*))?$")
CITE_RE = re.compile(r"\[(\d+)(?:[-\u2013~](\d+))?\]")
SUP_RE = re.compile(r"<sup>(.*?)</sup>", re.S)
MATH_RE = re.compile(r"\$\$.+?\$\$|\$[^$\n]+\$|`[^`\n]*`")
QUOTE_PAIR_RE = re.compile(r'"([^"\n]*)"')
FIG_CAPTION_RE = re.compile(r"^\s*\*\*图\s*(\d+)\*\*\s*(.*?)\s*$")
FIG_NUM_RE = re.compile(r"图\s*(\d+)")
LINK_RE = re.compile(r"!?\[[^\]]*\]\([^)]*\)")

TOKEN = "\x00T%d\x00"
TOKEN_RE = re.compile(r"\x00T(\d+)\x00")

# 直角引号 → 中文双/单引号（Word 里的“” ‘’）
CORNER_QUOTES = str.maketrans({"「": "\u201c", "」": "\u201d",
                               "『": "\u2018", "』": "\u2019"})
CORNER_CHARS = "「」『』"


class _Line:
    """把需要保护的内容（公式/代码/已生成的链接）换成占位符，最后再还原。"""

    def __init__(self, text):
        self.cache = []
        self.text = MATH_RE.sub(self._protect, text)

    def _protect(self, m):
        return self.token(m.group(0))

    def token(self, s):
        self.cache.append(s)
        return TOKEN % (len(self.cache) - 1)

    def restore(self, text):
        for _ in range(20):
            if not TOKEN_RE.search(text):
                break
            text = TOKEN_RE.sub(lambda m: self.cache[int(m.group(1))], text)
        return text


# ── 文献块 ────────────────────────────────────────────────────────────────

def _detect_blocks(lines):
    """返回 [(start, end)]（1-based，区间为 [start, end)）：标题含「参考文献」的小节。"""
    heads = [(i, m) for i, l in enumerate(lines, 1) for m in [HEAD_RE.match(l)] if m]
    blocks = []
    for k, (i, m) in enumerate(heads):
        if "参考文献" not in m.group(2):
            continue
        # 任何后续标题（同级或更高级）都结束文献块
        end = next((j for j, _ in heads[k + 1:]), len(lines) + 1)
        blocks.append((i, end))
    return blocks


def _collect_entries(lines, blocks):
    """按文档顺序收集文献条目编号 → [(块序号, 行号, 旧编号)]。"""
    found = []
    for bi, (s, e) in enumerate(blocks):
        for idx in range(s, e):
            m = ENTRY_RE.match(lines[idx - 1])
            if m:
                found.append((bi, idx, int(m.group(1))))
    return found


# ── 引用改写 ──────────────────────────────────────────────────────────────

def _sup_wrap(text):
    """把上标里的非引用片段也置为上标；含空格时退化为普通文本。"""
    if not text:
        return ""
    if re.search(r"[\s^]", text) or text.startswith("~"):
        return text
    return "^%s^" % text


def _cite_label(num, end):
    return "[%d\u2013%d]" % (num, end) if end else "[%d]" % num


def _cite_link(num, end, sup):
    """生成指向 `#ref_<num>` 的书签内链（上标或普通正文）。"""
    label = _cite_label(num, end).replace("[", "\\[").replace("]", "\\]")
    if sup:
        return "[^%s^](#ref_%d)" % (label, num)
    return "[%s](#ref_%d)" % (label, num)


# 单条引用 [3] / [3-6]，或成对区间 [3]–[6]（本文稿用的是后者）
CITE_ANY_RE = re.compile(r"\[(\d+)\]\s*[-\u2013~]\s*\[(\d+)\]"
                         r"|\[(\d+)(?:[-\u2013~](\d+))?\]")


def _cite_md(m, mapping, sup, stats):
    """把一个引用片段转成内链文本；区间会按新编号重新压缩。"""
    if m.group(1):
        a, b = int(m.group(1)), int(m.group(2))
    else:
        a = int(m.group(3))
        b = int(m.group(4)) if m.group(4) else None

    if b is None:
        new = mapping.get(a)
        if new is None:
            stats["missing"].add(a)
            return None
        stats["sup" if sup else "cite"] += 1
        return _cite_link(new, None, sup)

    lo, hi = (a, b) if a <= b else (b, a)
    olds = list(range(lo, hi + 1))
    for n in olds:
        if n not in mapping:
            stats["missing"].add(n)
    news = sorted({mapping[n] for n in olds if n in mapping})
    if not news:
        return None
    # 把新编号切成连续段：单条 → [7]，连续段 → [7]–[9]
    runs = []
    for n in news:
        if runs and n == runs[-1][-1] + 1:
            runs[-1].append(n)
        else:
            runs.append([n])
    dash = "^\u2013^" if sup else "\u2013"
    parts = []
    for run in runs:
        if len(run) == 1:
            parts.append(_cite_link(run[0], None, sup))
        else:
            parts.append(_cite_link(run[0], None, sup) + dash +
                         _cite_link(run[-1], None, sup))
        stats["sup" if sup else "cite"] += len(run)
    sep = "^\u3001^" if sup else "\u3001"
    return sep.join(parts)


def _transform_body(line, mapping, stats):
    """改写正文中的引用（文献块之外的行）。mapping: 旧编号 -> 新编号。"""
    if "](#ref_" in line:  # 幂等：已处理过
        return line
    ln = _Line(line)

    # 1) <sup>[1]</sup> / <sup>[7][8]</sup> / <sup>[28]–[31]</sup>
    def _sup(m):
        inner = m.group(1)
        out, pos, hit = [], 0, False
        for cm in CITE_ANY_RE.finditer(inner):
            pre = inner[pos:cm.start()]
            if pre:
                out.append(_sup_wrap(pre))
            md = _cite_md(cm, mapping, True, stats)
            if md:
                hit = True
                out.append(ln.token(md))
            else:
                out.append(cm.group(0))
            pos = cm.end()
        tail = inner[pos:]
        if tail:
            out.append(_sup_wrap(tail))
        if not hit:
            return inner
        return "".join(out)

    text = SUP_RE.sub(lambda m: _sup(m), ln.text)
    text = text.replace("<sup>", "").replace("</sup>", "")
    text = re.sub(r"<br\s*/?>", "", text)
    # 连续 &nbsp; 改成单个全角空格，避免签名栏之类的超长缩进把正文顶到下一行
    text = re.sub(r"(?:&nbsp;){2,}", "\u3000", text)

    # 2) 普通引用 [1] / [3]–[6]
    def _plain(m):
        md = _cite_md(m, mapping, False, stats)
        return ln.token(md) if md else m.group(0)

    text = CITE_ANY_RE.sub(_plain, text)
    text = _normalize_quotes(text)
    return ln.restore(text)


def _normalize_quotes(text):
    """ASCII 直引号 → 中文引号（配对优先，落单的按出现顺序交替）。"""
    if '"' not in text:
        return text
    prev = None
    while prev != text:
        prev = text
        text = QUOTE_PAIR_RE.sub(lambda m: "\u201c" + m.group(1) + "\u201d", text)
    if '"' in text:
        state = {"open": True}

        def _alt(_m):
            ch = "\u201c" if state["open"] else "\u201d"
            state["open"] = not state["open"]
            return ch

        text = re.sub(r'"', _alt, text)
    return text


# ── 图注 ──────────────────────────────────────────────────────────────────

def _link_figures(lines, log):
    captions = 0
    for i, ln in enumerate(lines):
        m = FIG_CAPTION_RE.match(ln)
        if not m or "{#fig_" in ln:
            continue
        num, desc = m.group(1), m.group(2).strip()
        lines[i] = "[**图 %s** %s]{#fig_%s}" % (num, desc, num)
        captions += 1

    figs = set()
    for ln in lines:
        figs.update(re.findall(r"\{#fig_(\d+)\}", ln))

    refs = 0
    for i, ln in enumerate(lines):
        if "{#fig_" in ln or "](#fig_" in ln:
            continue
        cache = []

        def _protect(m):
            cache.append(m.group(0))
            return TOKEN % (len(cache) - 1)

        tmp = LINK_RE.sub(_protect, ln)

        def _link(m):
            nonlocal refs
            if m.group(1) not in figs:
                return m.group(0)
            refs += 1
            return "[图 %s](#fig_%s)" % (m.group(1), m.group(1))

        tmp = FIG_NUM_RE.sub(_link, tmp)
        lines[i] = TOKEN_RE.sub(lambda m: cache[int(m.group(1))], tmp)

    if captions or refs:
        log("  图注书签: %d，正文图引用: %d（图号: %s）"
            % (captions, refs, ", ".join(sorted(figs, key=int)) or "无"))
    return {"captions": captions, "refs": refs, "figs": sorted(figs, key=int)}


# ── GB/T 7714 条目规范化 ─────────────────────────────────────────────

# 非国标要素：okb 库编号、作者信息待补/会议版/未入库等内部备注
_OKB_RE = re.compile(r"`?okb\s*#[^`），、]*`?")
_NOTE_RES = [re.compile(p) for p in (
    r"（会议版[^）]*）",
    r"（作者信息待补）",
    r"（\*\*[^）]*）",
    r"（\s*未入库[^）]*）",
)]

_EN_SURNAME = r"(?:(?:de|van|von|der|den|da|di|le|la)\s+)*[A-Z][A-Za-z'\u2019\-]+"
_EN_NAME = r"[A-Z]\.(?:\s*[A-Z]\.)*\s*%s" % _EN_SURNAME
_EN_ITEM = r"(?:et al\.?|%s)" % _EN_NAME
_EN_LIST = re.compile(r"^(%s(?:\s*,\s*%s)*)\.\s+" % (_EN_NAME, _EN_ITEM))
_EN_ONE = re.compile(r"^((?:[A-Z]\.\s*)+)\s*(%s)$" % _EN_SURNAME)

_CN_NAME = r"[\u4e00-\u9fff]{2,4}"
_CN_ITEM = r"(?:%s|等)" % _CN_NAME
_CN_LIST = re.compile(r"^(%s(?:\s*,\s*%s)*)\.\s*" % (_CN_NAME, _CN_ITEM))


def clean_entry(text):
    """去掉条目里的 okb 编号与“作者信息待补”一类内部备注。"""
    s = text
    for rx in _NOTE_RES:
        s = rx.sub("", s)
    s = _OKB_RE.sub("", s)
    s = s.replace("**", "").replace("`", "")
    s = re.sub(r"\s+", " ", s).strip()
    s = re.sub(r"\s+([,.;:。，；：])", r"\1", s)
    s = re.sub(r"\(\s*\)|（\s*）", "", s)
    return s.strip(" ,;，；")


def _en_author(item):
    """`B. M. Chen` → `CHEN B M`（国标：姓在前、名缩写、姓全大写）。"""
    item = item.strip()
    if item.lower().rstrip(".") == "et al":
        return "et al"
    m = _EN_ONE.match(item)
    if not m:
        return item
    initials = " ".join(re.findall(r"[A-Z]", m.group(1)))
    return "%s %s" % (m.group(2).upper(), initials)


def _gbt_authors(s):
    """规范化作者项：英文姓名改序、多于 3 位时取前 3 + 等/et al。"""
    m = _EN_LIST.match(s)
    if m:
        items = [_en_author(x) for x in m.group(1).split(",")]
        if len(items) > 3 and "et al" not in items:
            items = items[:3] + ["et al"]
        return ", ".join(items) + ". " + s[m.end():]

    m = _CN_LIST.match(s)
    if m:
        items = [x.strip() for x in m.group(1).split(",")]
        if len(items) > 3 and "等" not in items:
            items = items[:3] + ["等"]
        return ", ".join(items) + ". " + s[m.end():]
    return s


_ASCII_PAREN = re.compile(r"（([^（）]*)）")


def _halfwidth_parens(s):
    """括号内全是西文时改用半角括号（全角括号夹西文会留下很大的字间距）。"""
    def repl(m):
        inner = m.group(1)
        if not inner.strip() or re.search(r"[\u4e00-\u9fff]", inner):
            return m.group(0)
        return " (%s)" % inner.strip()

    return _ASCII_PAREN.sub(repl, s)


def gbt_entry(text):
    """将一条文献整理为国标（GB/T 7714）形式。"""
    s = clean_entry(text)
    s = re.sub(r"(?<=\d)[\u2013\u2014](?=\d)", "-", s)  # 页/年区间用半角连字符
    s = _gbt_authors(s)
    s = _halfwidth_parens(s)
    s = re.sub(r"\s+", " ", s).strip()
    if not s.endswith((".", "．", "。", "）")):
        s += "."
    return s


# ── 文献顺序 ────────────────────────────────────────────────────────────

def _cite_sequence(lines, blocks, known):
    """按正文首次出现顺序返回被引用的编号（忽略公式/代码里的方括号）。"""
    seq, seen = [], set()
    for idx, ln in enumerate(lines, 1):
        if any(s <= idx < e for s, e in blocks):
            continue
        text = MATH_RE.sub("", ln)
        for m in CITE_RE.finditer(text):
            for num in (m.group(1), m.group(2)):
                if not num:
                    continue
                num = int(num)
                if num in known and num not in seen:
                    seen.add(num)
                    seq.append(num)
    return seq


# ── 入口 ──────────────────────────────────────────────────────────────────

def run(src, dst, ref_order="citation", flat_refs=True, clean_refs=True,
        gbt_refs=True, extract_title=True, corner_quotes=True, log=print):
    with open(src, encoding="utf-8") as f:
        lines = f.read().split("\n")

    # 0) 首个一级标题 → title 元数据
    title = None
    if extract_title:
        for i, ln in enumerate(lines):
            if not ln.strip():
                continue
            m = HEAD_RE.match(ln)
            if m and len(m.group(1)) == 1:
                title = m.group(2).strip()
                lines[i] = ""
                log("  标题（Title 样式）: %s" % title)
            break

    # 1) 文献块与条目
    blocks = _detect_blocks(lines)
    entries = _collect_entries(lines, blocks)
    old_nums = [n for _, _, n in entries]
    if not blocks:
        log("  [warn] 未发现含“参考文献”的标题，跳过文献交叉引用")
        old_nums, entries, blocks = [], [], []

    entry_text = {}
    for _, idx, num in entries:
        rest = (ENTRY_RE.match(lines[idx - 1]).group(2) or "").strip()
        if num in entry_text:
            log("  [warn] 文献编号 [%d] 重复，只保留首次出现的条目" % num)
            continue
        entry_text[num] = rest

    # 2) 编号：默认按正文首次引用顺序（国标顺序编码制）
    if ref_order == "citation":
        cited = _cite_sequence(lines, blocks, set(old_nums))
        order = list(cited)
        order += [n for n in old_nums if n not in order]
        uncited = [n for n in old_nums if n not in cited]
        log("  文献编号：按正文首次引用顺序重排（%d 条被引用，%d 条未引用置尾）"
            % (len(cited), len(uncited)))
        if uncited:
            log("    未在正文引用：%s" % ", ".join("[%d]" % n for n in uncited))
    else:
        order = list(old_nums)
        log("  文献编号：保持文献表现有顺序")

    mapping = {old: i for i, old in enumerate(order, 1)}
    if blocks:
        log("  文献块: %s；条目: %d 条"
            % (", ".join("L%d" % s for s, _ in blocks), len(order)))

    # 3) 条目文本：清理内部标记 + 国标格式
    fmt = {}
    todo = []
    for num in order:
        raw = entry_text.get(num, "")
        base = clean_entry(raw) if clean_refs else raw
        if gbt_refs and not (_CN_LIST.match(base) or _EN_LIST.match(base)):
            todo.append(mapping[num])
        fmt[mapping[num]] = gbt_entry(raw) if gbt_refs else base
    if gbt_refs:
        log("  文献条目：GB/T 7714 格式规范化（>3 作者取前 3 + 等/et al）")
    if clean_refs:
        dropped = sum(1 for n in order if clean_entry(entry_text.get(n, "")) != entry_text.get(n, ""))
        log("  删除 okb #id / “作者信息待补”等内部标记：%d 条" % dropped)
    if todo:
        log("  [warn] 以下条目未能识别作者，需人工补全：%s"
            % ", ".join("[%d]" % n for n in todo))

    # 4) 文献表：默认合并为单一平坦列表（删除分组小标题/说明/待办）
    def entry_line(num):
        return "[\\[%d\\]]{#ref_%d} %s" % (num, num, fmt[num])

    in_block = lambda idx: any(s <= idx < e for s, e in blocks)
    stats = {"cite": 0, "sup": 0, "missing": set()}
    out = []
    if not blocks:
        out = list(lines)
    elif flat_refs:
        first = blocks[0][0]
        section = [lines[first - 1], ""]
        for num in sorted(mapping.values()):
            section.extend([entry_line(num), ""])
        for idx, ln in enumerate(lines, 1):
            if in_block(idx):
                if idx == first:
                    out.extend(section)
                continue
            out.append(_transform_body(ln, mapping, stats))
    else:
        ref_line_map = {idx: num for _, idx, num in entries}
        for idx, ln in enumerate(lines, 1):
            if idx in ref_line_map:
                out.append(entry_line(mapping[ref_line_map[idx]]))
            elif in_block(idx):
                if clean_refs and ln.lstrip().startswith((">", "---")):
                    continue  # 文献块内的说明/待办引用块
                out.append(ln)
            else:
                out.append(_transform_body(ln, mapping, stats))

    fig_stats = _link_figures(out, log)

    # 直角引号「」→ 双引号“”（『』→ ‘’）
    if corner_quotes:
        n = sum(ln.count(ch) for ln in out for ch in CORNER_CHARS)
        out = [ln.translate(CORNER_QUOTES) for ln in out]
        if title:
            title = title.translate(CORNER_QUOTES)
        if n:
            log("  直角引号「」→ 双引号“”：%d 处" % n)

    body = "\n".join(out)
    if title:
        head = "---\ntitle: '%s'\n---\n\n" % title.replace("'", "''")
        body = head + body
    with open(dst, "w", encoding="utf-8") as f:
        f.write(body)

    log("  正文引用 → 内链: %d（其中上标 %d），文献条目: %d"
        % (stats["cite"], stats["sup"], len(mapping)))
    for num in sorted(stats["missing"]):
        log("  [warn] 正文引用了 [%d]，但文献表中没有该条目（保持纯文本）" % num)
    return {"citations": stats["cite"], "superscripts": stats["sup"],
            "entries": len(mapping), "figures": fig_stats, "title": title}
