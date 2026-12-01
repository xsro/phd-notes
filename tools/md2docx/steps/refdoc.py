# -*- coding: utf-8 -*-
"""步骤 0：生成中文版 reference.docx（pandoc 的样式模板）。

以 pandoc 自带的默认 reference.docx 为底座（`pandoc -o x --print-default-data-file
reference.docx`），只覆盖**样式定义**与**页面设置**，得到适合中文开题/学位论文的版式：

    正文    宋体 + Times New Roman 小四（12pt），1.5 倍行距，首行缩进 2 字符，两端对齐
    标题1   文档标题（Title）：黑体小二居中
    标题2   章标题（Heading2）：黑体四号
    标题3/4 节标题：黑体/楷体小四加粗
    引文    BlockText：楷体五号、左右缩进
    文献    Bibliography：五号、悬挂缩进
    表格    Table：全框线、表头加粗
    页面    A4，上下 2.54cm、左右 3.17cm

产物缓存在 assets/reference.docx，`--refresh-refdoc` 可强制重建。
"""
import os
import subprocess
import zipfile

from lxml import etree

from . import common

W = "http://schemas.openxmlformats.org/wordprocessingml/2006/main"
WNS = "{%s}" % W

# 样式 XML 片段（w:styleId 唯一）
STYLES = [
    # 正文
    '<w:style w:type="paragraph" w:default="1" w:styleId="Normal">'
    '<w:name w:val="Normal"/><w:qFormat/>'
    '<w:pPr><w:widowControl w:val="0"/><w:spacing w:line="360" w:lineRule="auto"/>'
    '<w:jc w:val="both"/></w:pPr>'
    '<w:rPr><w:rFonts w:ascii="Times New Roman" w:eastAsia="宋体" '
    'w:hAnsi="Times New Roman" w:cs="Times New Roman"/><w:kern w:val="2"/>'
    '<w:sz w:val="24"/><w:szCs w:val="24"/></w:rPr></w:style>',
    # 文档标题
    '<w:style w:type="paragraph" w:styleId="Title">'
    '<w:name w:val="Title"/><w:basedOn w:val="Normal"/><w:next w:val="Normal"/><w:qFormat/>'
    '<w:pPr><w:keepNext/><w:spacing w:before="240" w:after="360" w:line="360" w:lineRule="auto"/>'
    '<w:jc w:val="center"/></w:pPr>'
    '<w:rPr><w:rFonts w:ascii="Times New Roman" w:eastAsia="黑体" w:hAnsi="Times New Roman"/>'
    '<w:b/><w:bCs/><w:sz w:val="36"/><w:szCs w:val="36"/></w:rPr></w:style>',
    # 一级/二级标题（章）
    '<w:style w:type="paragraph" w:styleId="Heading1">'
    '<w:name w:val="heading 1"/><w:basedOn w:val="Normal"/><w:next w:val="Normal"/><w:qFormat/>'
    '<w:pPr><w:keepNext/><w:keepLines/><w:spacing w:before="240" w:after="120"/>'
    '<w:outlineLvl w:val="0"/></w:pPr>'
    '<w:rPr><w:rFonts w:ascii="Times New Roman" w:eastAsia="黑体" w:hAnsi="Times New Roman"/>'
    '<w:b/><w:bCs/><w:sz w:val="28"/><w:szCs w:val="28"/></w:rPr></w:style>',
    '<w:style w:type="paragraph" w:styleId="Heading2">'
    '<w:name w:val="heading 2"/><w:basedOn w:val="Normal"/><w:next w:val="Normal"/><w:qFormat/>'
    '<w:pPr><w:keepNext/><w:keepLines/><w:spacing w:before="200" w:after="100"/>'
    '<w:outlineLvl w:val="1"/></w:pPr>'
    '<w:rPr><w:rFonts w:ascii="Times New Roman" w:eastAsia="黑体" w:hAnsi="Times New Roman"/>'
    '<w:b/><w:bCs/><w:sz w:val="24"/><w:szCs w:val="24"/></w:rPr></w:style>',
    # 三级/四级标题（节）
    '<w:style w:type="paragraph" w:styleId="Heading3">'
    '<w:name w:val="heading 3"/><w:basedOn w:val="Normal"/><w:next w:val="Normal"/><w:qFormat/>'
    '<w:pPr><w:keepNext/><w:keepLines/><w:spacing w:before="160" w:after="80"/>'
    '<w:outlineLvl w:val="2"/></w:pPr>'
    '<w:rPr><w:rFonts w:ascii="Times New Roman" w:eastAsia="黑体" w:hAnsi="Times New Roman"/>'
    '<w:b/><w:bCs/><w:sz w:val="24"/><w:szCs w:val="24"/></w:rPr></w:style>',
    '<w:style w:type="paragraph" w:styleId="Heading4">'
    '<w:name w:val="heading 4"/><w:basedOn w:val="Normal"/><w:next w:val="Normal"/><w:qFormat/>'
    '<w:pPr><w:keepNext/><w:keepLines/><w:spacing w:before="120" w:after="60"/>'
    '<w:outlineLvl w:val="3"/></w:pPr>'
    '<w:rPr><w:rFonts w:ascii="Times New Roman" w:eastAsia="楷体" w:hAnsi="Times New Roman"/>'
    '<w:b/><w:bCs/><w:sz w:val="24"/><w:szCs w:val="24"/></w:rPr></w:style>',
    '<w:style w:type="paragraph" w:styleId="Heading5">'
    '<w:name w:val="heading 5"/><w:basedOn w:val="Normal"/><w:next w:val="Normal"/><w:qFormat/>'
    '<w:pPr><w:keepNext/><w:spacing w:before="120" w:after="60"/><w:outlineLvl w:val="4"/></w:pPr>'
    '<w:rPr><w:b/><w:bCs/><w:sz w:val="24"/><w:szCs w:val="24"/></w:rPr></w:style>',
    # 正文段落（pandoc 的 BodyText / FirstParagraph / Compact）
    '<w:style w:type="paragraph" w:styleId="BodyText">'
    '<w:name w:val="Body Text"/><w:basedOn w:val="Normal"/><w:qFormat/>'
    '<w:pPr><w:autoSpaceDE w:val="0"/><w:autoSpaceDN w:val="0"/>'
    '<w:spacing w:line="360" w:lineRule="auto"/>'
    '<w:ind w:firstLineChars="200" w:firstLine="480"/></w:pPr>'
    '<w:rPr><w:rFonts w:cs="宋体"/><w:kern w:val="0"/></w:rPr></w:style>',
    '<w:style w:type="paragraph" w:styleId="FirstParagraph">'
    '<w:name w:val="First Paragraph"/><w:basedOn w:val="BodyText"/><w:qFormat/>'
    '<w:pPr><w:ind w:firstLineChars="200" w:firstLine="480"/></w:pPr></w:style>',
    '<w:style w:type="paragraph" w:styleId="Compact">'
    '<w:name w:val="Compact"/><w:basedOn w:val="BodyText"/><w:qFormat/>'
    '<w:pPr><w:spacing w:before="0" w:after="0" w:line="320" w:lineRule="auto"/>'
    '<w:ind w:firstLineChars="0" w:firstLine="0"/></w:pPr></w:style>',
    # 引文（pandoc blockquote）
    '<w:style w:type="paragraph" w:styleId="BlockText">'
    '<w:name w:val="Block Text"/><w:basedOn w:val="Normal"/><w:qFormat/>'
    '<w:pPr><w:spacing w:before="60" w:after="60" w:line="320" w:lineRule="auto"/>'
    '<w:ind w:left="420" w:right="420"/></w:pPr>'
    '<w:rPr><w:rFonts w:ascii="Times New Roman" w:eastAsia="楷体" w:hAnsi="Times New Roman"/>'
    '<w:sz w:val="21"/><w:szCs w:val="21"/></w:rPr></w:style>',
    # 参考文献条目
    '<w:style w:type="paragraph" w:styleId="Bibliography">'
    '<w:name w:val="Bibliography"/><w:basedOn w:val="Normal"/><w:qFormat/>'
    '<w:pPr><w:autoSpaceDE w:val="0"/><w:autoSpaceDN w:val="0"/>'
    '<w:spacing w:before="0" w:after="40" w:line="320" w:lineRule="auto"/>'
    '<w:ind w:left="482" w:hanging="482"/><w:jc w:val="left"/></w:pPr>'
    '<w:rPr><w:sz w:val="21"/><w:szCs w:val="21"/></w:rPr></w:style>',
    # 图片与图注（居中）
    '<w:style w:type="paragraph" w:styleId="Figure">'
    '<w:name w:val="Figure"/><w:basedOn w:val="Normal"/><w:qFormat/>'
    '<w:pPr><w:spacing w:before="120" w:after="60"/><w:ind w:firstLine="0"/>'
    '<w:jc w:val="center"/></w:pPr></w:style>',
    '<w:style w:type="paragraph" w:styleId="CaptionedFigure">'
    '<w:name w:val="Captioned Figure"/><w:basedOn w:val="Normal"/><w:qFormat/>'
    '<w:pPr><w:ind w:firstLine="0"/><w:jc w:val="center"/></w:pPr></w:style>',
    '<w:style w:type="paragraph" w:styleId="ImageCaption">'
    '<w:name w:val="Image Caption"/><w:basedOn w:val="Normal"/><w:qFormat/>'
    '<w:pPr><w:spacing w:before="60" w:after="120"/><w:ind w:firstLine="0"/>'
    '<w:jc w:val="center"/></w:pPr>'
    '<w:rPr><w:sz w:val="21"/><w:szCs w:val="21"/></w:rPr></w:style>',
]

# A4 + 中文常见页边距
SECTPR = (
    '<w:sectPr><w:pgSz w:w="11906" w:h="16838"/>'
    '<w:pgMar w:top="1440" w:right="1800" w:bottom="1440" w:left="1800" '
    'w:header="851" w:footer="992" w:gutter="0"/>'
    '<w:cols w:space="425"/></w:sectPr>'
)


def _find_style(root, sid):
    return root.find("%sstyle[@%sstyleId='%s']" % (WNS, WNS, sid))


TBPR_ORDER = ["tblStyle", "tblpPr", "tblOverlap", "bidiVisual", "tblStyleRowBandSize",
              "tblStyleColBandSize", "tblW", "jc", "tblCellSpacing", "tblInd", "tblBorders",
              "shd", "tblLayout", "tblCellMar", "tblLook", "tblCaption", "tblDescription"]


def _insert_ordered(parent, child, order):
    """按 OOXML schema 顺序插入子元素（避免 Word 报文件损坏）。"""
    tag = etree.QName(child).localname
    rank = order.index(tag) if tag in order else len(order)
    for i, cur in enumerate(parent):
        cur_tag = etree.QName(cur).localname
        if cur_tag in order and order.index(cur_tag) > rank:
            parent.insert(i, child)
            return child
    parent.append(child)
    return child


def _replace_style(root, xml):
    xml = xml.replace("<w:style ", '<w:style xmlns:w="%s" ' % W, 1)
    new = etree.fromstring(xml.encode("utf-8"))
    sid = new.get(WNS + "styleId")
    old = _find_style(root, sid)
    if old is not None:
        parent = old.getparent()
        idx = parent.index(old)
        parent.remove(old)
        parent.insert(idx, new)
    else:
        root.append(new)
    return new


def _patch_doc_defaults(root):
    dd = root.find(WNS + "docDefaults")
    if dd is None:
        dd = etree.SubElement(root, WNS + "docDefaults")
        root.remove(dd)
        root.insert(0, dd)
    rprd = dd.find(WNS + "rPrDefault")
    if rprd is None:
        rprd = etree.SubElement(dd, WNS + "rPrDefault")
    rpr = rprd.find(WNS + "rPr")
    if rpr is None:
        rpr = etree.SubElement(rprd, WNS + "rPr")
    fonts = rpr.find(WNS + "rFonts")
    if fonts is None:
        fonts = etree.Element(WNS + "rFonts")
        rpr.insert(0, fonts)
    for k, v in (("ascii", "Times New Roman"), ("hAnsi", "Times New Roman"),
                 ("eastAsia", "宋体"), ("cs", "Times New Roman")):
        fonts.set(WNS + k, v)
    for tag, val in (("sz", "24"), ("szCs", "24")):
        el = rpr.find(WNS + tag)
        if el is None:
            el = etree.SubElement(rpr, WNS + tag)
        el.set(WNS + "val", val)


def _patch_table(root):
    """给 pandoc 默认的 Table 样式补全框线，并让表头加粗。"""
    style = _find_style(root, "Table")
    if style is None:
        return
    tblpr = style.find(WNS + "tblPr")
    if tblpr is None:
        tblpr = etree.SubElement(style, WNS + "tblPr")
    old = tblpr.find(WNS + "tblBorders")
    if old is not None:
        tblpr.remove(old)
    borders = etree.fromstring(
        '<w:tblBorders xmlns:w="%s">'
        '<w:top w:val="single" w:sz="4" w:space="0" w:color="auto"/>'
        '<w:left w:val="single" w:sz="4" w:space="0" w:color="auto"/>'
        '<w:bottom w:val="single" w:sz="4" w:space="0" w:color="auto"/>'
        '<w:right w:val="single" w:sz="4" w:space="0" w:color="auto"/>'
        '<w:insideH w:val="single" w:sz="4" w:space="0" w:color="auto"/>'
        '<w:insideV w:val="single" w:sz="4" w:space="0" w:color="auto"/>'
        '</w:tblBorders>' % W)
    _insert_ordered(tblpr, borders, TBPR_ORDER)
    for sp in style.findall(WNS + "tblStylePr"):
        if sp.get(WNS + "type") == "firstRow" and sp.find(WNS + "rPr") is None:
            etree.SubElement(sp, WNS + "rPr")
            etree.SubElement(sp.find(WNS + "rPr"), WNS + "b")


def _patch_sectpr(doc_root):
    body = doc_root.find(WNS + "body")
    if body is None:
        return
    old = body.find(WNS + "sectPr")
    new = etree.fromstring(SECTPR.replace("<w:sectPr>", '<w:sectPr xmlns:w="%s">' % W))
    if old is not None:
        body.replace(old, new)
    else:
        body.append(new)


def build(dst, pandoc, log=print):
    """用 pandoc 自带默认模板生成中文 reference.docx。"""
    os.makedirs(os.path.dirname(os.path.abspath(dst)), exist_ok=True)
    tmp = dst + ".default.tmp"
    subprocess.run([pandoc, "-o", tmp, "--print-default-data-file", "reference.docx"],
                   check=True)
    with zipfile.ZipFile(tmp) as z:
        entries = {n: z.read(n) for n in z.namelist()}
    os.remove(tmp)

    styles = etree.fromstring(entries["word/styles.xml"])
    _patch_doc_defaults(styles)
    for xml in STYLES:
        _replace_style(styles, xml)
    _patch_table(styles)
    entries["word/styles.xml"] = etree.tostring(
        styles, xml_declaration=True, encoding="UTF-8", standalone=True)

    doc = etree.fromstring(entries["word/document.xml"])
    _patch_sectpr(doc)
    entries["word/document.xml"] = etree.tostring(
        doc, xml_declaration=True, encoding="UTF-8", standalone=True)

    # 去掉可能存在的旧页眉/页脚，样式模板只负责版式
    entries = {k: v for k, v in entries.items() if not k.startswith("word/footer")}

    os.makedirs(os.path.dirname(dst), exist_ok=True)
    with zipfile.ZipFile(dst, "w", zipfile.ZIP_DEFLATED) as z:
        for name, data in entries.items():
            z.writestr(name, data)
    log("  reference.docx 已生成: %s" % dst)
    return dst


def ensure(pandoc, refresh=False, log=print):
    """确保 assets/reference.docx 存在（或按需重建），返回路径。"""
    ref = common.REFERENCE_DOCX
    if os.path.exists(ref) and not refresh:
        log("  沿用现有模板: %s" % ref)
        return ref
    return build(ref, pandoc, log=log)
