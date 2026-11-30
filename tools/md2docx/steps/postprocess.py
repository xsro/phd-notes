# -*- coding: utf-8 -*-
"""步骤 3：docx 后处理（交叉引用域、文献样式、表格、页码）。

pandoc 只能把「书签 + 超链接」写进 docx。这里直接改 `word/document.xml`：

1. 文献条目段落改用 `Bibliography` 样式（五号、悬挂缩进），编号文本 `[N]` 保留原样
   ——本文献表编号由作者维护，且分组内并非严格递增（如 [1][2][6][40]），
   因此**不做** Word 自动编号；条目开头的 `[N]` 被书签包住，作为引用域的取值来源。
2. 正文里的引用超链接升级为真正的 Word 交叉引用域
    `REF _ref_3 \\h`：可点击跳转、F9 可更新；上标格式保留，颜色改黑、去下划线。
   区间引用（`[3]–[6]`）无法用单个域表达，保留为超链接文本。
3. 表格：宽度 100%、单元格内容五号、垂直居中、单倍行距、表头加粗（样式里已定义框线）。
4. 只含一张图片的段落居中。
5. 页脚插入「第 X 页」页码域（PAGE）。
"""
import copy
import re
import unicodedata
import zipfile

W = "http://schemas.openxmlformats.org/wordprocessingml/2006/main"
WNS = "{%s}" % W
R = "http://schemas.openxmlformats.org/officeDocument/2006/relationships"
RNS = "{%s}" % R
XML_SPACE = "{http://www.w3.org/XML/1998/namespace}space"

PPR_ORDER = ["pStyle", "keepNext", "keepLines", "pageBreakBefore", "framePr",
             "widowControl", "numPr", "suppressLineNumbers", "pBdr", "shd", "tabs",
             "suppressAutoHyphens", "kinsoku", "wordWrap", "overflowPunct", "topLinePunct",
             "autoSpaceDE", "autoSpaceDN", "bidi", "adjustRightInd", "snapToGrid", "spacing",
             "ind", "contextualSpacing", "mirrorIndents", "suppressOverlap", "jc",
             "textDirection", "textAlignment", "textboxTightWrap", "outlineLvl", "divId",
             "cnfStyle", "rPr", "sectPr", "pPrChange"]

TCPR_ORDER = ["cnfStyle", "tcW", "gridSpan", "hMerge", "vMerge", "tcBorders", "shd",
              "noWrap", "tcMar", "textDirection", "tcFitText", "vAlign", "hideMark"]

TBLPR_ORDER = ["tblStyle", "tblpPr", "tblOverlap", "bidiVisual", "tblStyleRowBandSize",
               "tblStyleColBandSize", "tblW", "jc", "tblCellSpacing", "tblInd", "tblBorders",
               "shd", "tblLayout", "tblCellMar", "tblLook", "tblCaption", "tblDescription"]

RPR_ORDER = ["rStyle", "rFonts", "b", "bCs", "i", "iCs", "caps", "smallCaps", "strike",
             "dstrike", "outline", "shadow", "emboss", "imprint", "noProof", "snapToGrid",
             "vanish", "webHidden", "color", "spacing", "w", "kern", "position", "sz",
             "szCs", "highlight", "u", "effect", "bdr", "shd", "fitText", "vertAlign",
             "rtl", "cs", "em", "lang", "eastAsianLayout", "specVanish", "oMath"]

FTR_CT = ("application/vnd.openxmlformats-officedocument"
          ".wordprocessingml.footer+xml")


# ── 通用 XML 辅助 ─────────────────────────────────────────────────────────

def _insert_ordered(etree, parent, order, el):
    tag = etree.QName(el).localname
    rank = order.index(tag) if tag in order else len(order)
    for i, cur in enumerate(parent):
        cur_tag = etree.QName(cur).localname
        if cur_tag in order and order.index(cur_tag) > rank:
            parent.insert(i, el)
            return el
    parent.append(el)
    return el


def _child(etree, parent, order, tag):
    el = parent.find(WNS + tag)
    if el is None:
        el = _insert_ordered(etree, parent, order, etree.Element(WNS + tag))
    return el


def _ensure_ppr(etree, p):
    ppr = p.find(WNS + "pPr")
    if ppr is None:
        ppr = etree.Element(WNS + "pPr")
        p.insert(0, ppr)
    return ppr


def _ensure_rpr(etree, r):
    rpr = r.find(WNS + "rPr")
    if rpr is None:
        rpr = etree.Element(WNS + "rPr")
        r.insert(0, rpr)
    return rpr


def _set_pstyle(etree, p, style_id):
    ppr = _ensure_ppr(etree, p)
    ps = _child(etree, ppr, PPR_ORDER, "pStyle")
    ps.set(WNS + "val", style_id)


def _is_ref_bookmark(name):
    """文献条目书签：pandoc 会把 span 的 id 加一个前导下划线。"""
    return bool(name) and re.fullmatch(r"_?ref_\d+", name) is not None


# ── 1) 文献条目样式 ───────────────────────────────────────────────────────

def _style_bibliography(etree, root, log):
    n = 0
    for p in root.iter(WNS + "p"):
        bms = [b for b in p.iter(WNS + "bookmarkStart") if _is_ref_bookmark(b.get(WNS + "name"))]
        if not bms:
            continue
        _set_pstyle(etree, p, "Bibliography")
        n += 1
    return n


# ── 2) 引用超链接 → REF 域 ────────────────────────────────────────────────

def _run_rpr(etree, hl):
    r = hl.find(WNS + "r")
    if r is not None:
        rpr = r.find(WNS + "rPr")
        if rpr is not None:
            return copy.deepcopy(rpr)
    rpr = etree.Element(WNS + "rPr")
    return rpr


def _field_run(etree, hl, text):
    """构造域的缓存结果 run：黑色、无下划线，保留上标。"""
    rpr = _run_rpr(etree, hl)
    el = rpr.find(WNS + "rStyle")
    if el is not None:
        rpr.remove(el)
    _child(etree, rpr, RPR_ORDER, "color").set(WNS + "val", "000000")
    _child(etree, rpr, RPR_ORDER, "u").set(WNS + "val", "none")
    r = etree.Element(WNS + "r")
    r.append(rpr)
    t = etree.SubElement(r, WNS + "t")
    t.set(XML_SPACE, "preserve")
    t.text = text
    return r


def _fields(etree, root, ref_fields, log):
    """引用超链接 → （可选）REF 域，并统一改为黑色无下划线。

    默认保留超链接：Word 在更新域（打印/导出 PDF 时默认会更新）后会**丢掉**域结果里的
    上标格式，而本文引用多数以上标形式出现，所以默认不转域；`--ref-fields` 可切换为
    `REF … \\h` 交叉引用域（F9 可更新，但更新后上标会丢）。
    """
    fields = links = 0
    for hl in list(root.iter(WNS + "hyperlink")):
        anchor = hl.get(WNS + "anchor")
        if not anchor:
            continue
        text = "".join(t.text or "" for t in hl.iter(WNS + "t"))
        parent = hl.getparent()

        if ref_fields and (re.fullmatch(r"\[\d+\]", text) or re.fullmatch(r"图\s*\d+", text)):
            fld = etree.Element(WNS + "fldSimple")
            fld.set(WNS + "instr", " REF %s \\h " % anchor)
            fld.append(_field_run(etree, hl, text))
            parent.replace(hl, fld)
            fields += 1
            continue

        for r in hl.findall(WNS + "r"):
            rpr = _ensure_rpr(etree, r)
            rstyle = rpr.find(WNS + "rStyle")
            if rstyle is not None:
                rpr.remove(rstyle)
            _child(etree, rpr, RPR_ORDER, "color").set(WNS + "val", "000000")
            _child(etree, rpr, RPR_ORDER, "u").set(WNS + "val", "none")
        links += 1
    return fields, links


# ── 3) 表格排版 ───────────────────────────────────────────────────────────

def _usable_width(etree, root):
    """版心宽度（twips）= 页面宽 - 左右页边距。"""
    w, left, right = 11906, 1800, 1800
    sect = root.find(WNS + "body/" + WNS + "sectPr")
    if sect is not None:
        pg = sect.find(WNS + "pgSz")
        if pg is not None and pg.get(WNS + "w"):
            w = int(pg.get(WNS + "w"))
        mar = sect.find(WNS + "pgMar")
        if mar is not None:
            left = int(mar.get(WNS + "left") or left)
            right = int(mar.get(WNS + "right") or right)
    return max(2000, w - left - right)


def _line_twips(text):
    """文本中最宽一行的排版宽度（twips）：全角 210、半角 105。"""
    best = 0.0
    for line in text.split("\n"):
        width = 0.0
        for ch in line:
            width += 210.0 if unicodedata.east_asian_width(ch) in ("W", "F") else 105.0
        best = max(best, width)
    return best


def _tc_text(tc):
    return "\n".join("".join(t.text or "" for t in p.iter(WNS + "t"))
                     for p in tc.findall(WNS + "p"))


def _column_widths(tbl, usable):
    """按列内容估算列宽：先保证“最宽一行放得下”，余量按内容平均长度分配。"""
    rows = tbl.findall(WNS + "tr")
    grid = tbl.find(WNS + "tblGrid")
    ncols = len(grid.findall(WNS + "gridCol")) if grid is not None else 0
    if not ncols:
        ncols = max((len(tr.findall(WNS + "tc")) for tr in rows), default=0)
    if ncols < 1:
        return None
    needed = [300.0] * ncols
    avg = [0.0] * ncols
    cnt = [0] * ncols
    for tr in rows:
        for j, tc in enumerate(tr.findall(WNS + "tc")[:ncols]):
            width = _line_twips(_tc_text(tc))
            needed[j] = max(needed[j], width)
            avg[j] += width
            cnt[j] += 1
    for j in range(ncols):
        if cnt[j]:
            avg[j] /= cnt[j]
    mins = [min(needed[j] * 1.1 + 120, 0.3 * usable) for j in range(ncols)]
    weights = [max(avg[j], 0.5 * needed[j], 300.0) for j in range(ncols)]
    total = sum(mins)
    if total >= usable:
        widths = [usable * m / total for m in mins]
    else:
        tw = sum(weights) or 1.0
        widths = [mins[j] + (usable - total) * weights[j] / tw for j in range(ncols)]
    widths = [int(round(x)) for x in widths]
    widths[-1] += usable - sum(widths)  # 凑满版心宽度
    return widths


def _tables(etree, root):
    usable = _usable_width(etree, root)
    n = 0
    for tbl in root.iter(WNS + "tbl"):
        n += 1
        tblpr = tbl.find(WNS + "tblPr")
        if tblpr is None:
            tblpr = etree.Element(WNS + "tblPr")
            tbl.insert(0, tblpr)

        widths = _column_widths(tbl, usable)
        grid = tbl.find(WNS + "tblGrid")
        if widths and grid is not None:
            for j, gc in enumerate(grid.findall(WNS + "gridCol")):
                if j < len(widths):
                    gc.set(WNS + "w", str(widths[j]))
            layout = _child(etree, tblpr, TBLPR_ORDER, "tblLayout")
            layout.set(WNS + "type", "fixed")
            tw = _child(etree, tblpr, TBLPR_ORDER, "tblW")
            tw.set(WNS + "type", "dxa")
            tw.set(WNS + "w", str(sum(widths)))

        for ri, tr in enumerate(tbl.findall(WNS + "tr")):
            trpr = tr.find(WNS + "trPr")
            if trpr is None:
                trpr = etree.Element(WNS + "trPr")
                tr.insert(0, trpr)
            if trpr.find(WNS + "cantSplit") is None:
                trpr.insert(0, etree.Element(WNS + "cantSplit"))
            for j, tc in enumerate(tr.findall(WNS + "tc")):
                tcpr = tc.find(WNS + "tcPr")
                if tcpr is None:
                    tcpr = etree.Element(WNS + "tcPr")
                    tc.insert(0, tcpr)
                if widths and j < len(widths):
                    tcw = _child(etree, tcpr, TCPR_ORDER, "tcW")
                    tcw.set(WNS + "type", "dxa")
                    tcw.set(WNS + "w", str(widths[j]))
                _child(etree, tcpr, TCPR_ORDER, "vAlign").set(WNS + "val", "center")
                for p in tc.findall(WNS + "p"):
                    ppr = _ensure_ppr(etree, p)
                    sp = _child(etree, ppr, PPR_ORDER, "spacing")
                    sp.set(WNS + "before", "0")
                    sp.set(WNS + "after", "0")
                    sp.set(WNS + "line", "260")
                    sp.set(WNS + "lineRule", "auto")
                    if ri == 0:  # 表头居中
                        _child(etree, ppr, PPR_ORDER, "jc").set(WNS + "val", "center")
                    elif p.find(WNS + "pPr") is not None:
                        # 表格正文左对齐（否则两端对齐会把短行拉得很稀）
                        _child(etree, ppr, PPR_ORDER, "jc").set(WNS + "val", "left")
                    for r in p.findall(WNS + "r"):
                        if r.find(WNS + "t") is None:
                            continue
                        rpr = _ensure_rpr(etree, r)
                        for tag in ("sz", "szCs"):
                            _child(etree, rpr, RPR_ORDER, tag).set(WNS + "val", "21")
                        if ri == 0:  # 表头加粗（表样式里已定义，但段落样式会盖掉）
                            _child(etree, rpr, RPR_ORDER, "b")
                            _child(etree, rpr, RPR_ORDER, "bCs")
    return n


# ── 4) 图片段落居中 ───────────────────────────────────────────────────────

def _center_images(etree, root):
    n = 0
    for p in root.iter(WNS + "p"):
        if p.find(".//" + WNS + "drawing") is None and p.find(".//" + WNS + "pict") is None:
            continue
        if any((t.text or "").strip() for t in p.iter(WNS + "t")):
            continue
        ppr = _ensure_ppr(etree, p)
        jc = _child(etree, ppr, PPR_ORDER, "jc")
        jc.set(WNS + "val", "center")
        n += 1
    return n


# ── 5) 页脚页码 ───────────────────────────────────────────────────────────

FOOTER_XML = (
    '<?xml version="1.0" encoding="UTF-8" standalone="yes"?>'
    '<w:ftr xmlns:w="%s" xmlns:r="%s">'
    '<w:p><w:pPr><w:spacing w:before="60" w:after="0"/><w:jc w:val="center"/></w:pPr>'
    '<w:r><w:rPr><w:sz w:val="21"/><w:szCs w:val="21"/></w:rPr>'
    '<w:t xml:space="preserve">第 </w:t></w:r>'
    '<w:fldSimple w:instr=" PAGE  \\* MERGEFORMAT ">'
    '<w:r><w:rPr><w:sz w:val="21"/><w:szCs w:val="21"/></w:rPr><w:t>1</w:t></w:r>'
    '</w:fldSimple>'
    '<w:r><w:rPr><w:sz w:val="21"/><w:szCs w:val="21"/></w:rPr>'
    '<w:t xml:space="preserve"> 页</w:t></w:r>'
    '</w:p></w:ftr>' % (W, R)
)


def _add_footer_parts(entries):
    """写入 footer1.xml、关系项与 Content_Types，返回关系 ID。"""
    rels = entries["word/_rels/document.xml.rels"].decode("utf-8")
    used = set(re.findall(r'Id="([^"]+)"', rels))
    n = 1
    while "rIdFooter%d" % n in used:
        n += 1
    rid = "rIdFooter%d" % n
    rel = '<Relationship Type="%s/footer" Id="%s" Target="footer1.xml"/>' % (R, rid)
    entries["word/_rels/document.xml.rels"] = rels.replace(
        "</Relationships>", rel + "</Relationships>").encode("utf-8")
    entries["word/footer1.xml"] = FOOTER_XML.encode("utf-8")

    ct = entries["[Content_Types].xml"].decode("utf-8")
    if "/word/footer1.xml" not in ct:
        ct = ct.replace("</Types>", '<Override PartName="/word/footer1.xml" '
                                    'ContentType="%s"/></Types>' % FTR_CT)
        entries["[Content_Types].xml"] = ct.encode("utf-8")
    return rid


def _add_footer(etree, root, rid):
    body = root.find(WNS + "body")
    sect = body.find(WNS + "sectPr")
    if sect is None:
        sect = etree.SubElement(body, WNS + "sectPr")
    for old in sect.findall(WNS + "footerReference"):
        sect.remove(old)
    ref = etree.Element(WNS + "footerReference")
    ref.set(WNS + "type", "default")
    ref.set(RNS + "id", rid)
    sect.insert(0, ref)
    return rid


# ── 入口 ──────────────────────────────────────────────────────────────────

def run(src, dst, page_numbers=True, ref_fields=False, log=print):
    from lxml import etree

    with zipfile.ZipFile(src) as z:
        entries = {n: z.read(n) for n in z.namelist()}

    root = etree.fromstring(entries["word/document.xml"])

    bib = _style_bibliography(etree, root, log)
    fields, links = _fields(etree, root, ref_fields, log)
    tables = _tables(etree, root)
    images = _center_images(etree, root)
    footer = _add_footer(etree, root, _add_footer_parts(entries)) if page_numbers else None

    entries["word/document.xml"] = etree.tostring(
        root, xml_declaration=True, encoding="UTF-8", standalone=True)

    with zipfile.ZipFile(dst, "w", zipfile.ZIP_DEFLATED) as z:
        for name, data in entries.items():
            z.writestr(name, data)

    if ref_fields:
        log("  文献条目样式: %d；引用超链接 → REF 交叉引用域: %d" % (bib, fields))
    else:
        log("  文献条目样式: %d；引用超链接（黑色、无下划线、可跳转）: %d" % (bib, links))
    log("  表格: %d；图片段落居中: %d；页脚页码: %s"
        % (tables, images, footer or "未添加"))
    return {"bib": bib, "fields": fields, "links": links,
            "tables": tables, "images": images, "footer": footer}
