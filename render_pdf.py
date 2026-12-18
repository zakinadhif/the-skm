#!/usr/bin/env python3
"""Convert Markdown files (including HackMD syntax and LaTeX math) into A4 PDFs."""

from __future__ import annotations

import argparse
import base64
import html
import mimetypes
import os
import re
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import markdown

KATEX_VERSION = "0.16.11"
KATEX_CSS_URL = f"https://cdn.jsdelivr.net/npm/katex@{KATEX_VERSION}/dist/katex.min.css"
KATEX_JS_URL = f"https://cdn.jsdelivr.net/npm/katex@{KATEX_VERSION}/dist/katex.min.js"

FRONTMATTER_RE = re.compile(r"\A---\r?\n(.*?)\r?\n---\r?\n", re.DOTALL)
FENCED_CODE_RE = re.compile(
    r"^([ \t]*(?:```|~~~)[^\r\n]*\r?\n.*?\r?\n[ \t]*(?:```|~~~)[ \t]*)$",
    re.MULTILINE | re.DOTALL,
)
INLINE_CODE_RE = re.compile(r"`[^`\n]+`")
BLOCK_MATH_MULTI_RE = re.compile(
    r"^([ \t]*)\$\$\s*\r?\n(.*?)\r?\n[ \t]*\$\$[ \t]*$",
    re.MULTILINE | re.DOTALL,
)
BLOCK_MATH_SINGLE_RE = re.compile(r"(?<!\\)\$\$(.+?)(?<!\\)\$\$")
INLINE_MATH_RE = re.compile(
    r"(?<!\\)(?<!\$)\$(?!\s)((?:\\\$|[^$\n])*?(?:\\\$|[^$\s\n]))\$(?!\d)"
)
ADMONITION_RE = re.compile(
    r"^:::(info|warning|danger|success|note|tip)[ \t]*([^\r\n]*)\r?\n(.*?)\r?\n:::[ \t]*$",
    re.MULTILINE | re.DOTALL,
)
EMPTY_THEAD_RE = re.compile(
    r"<thead>\s*<tr>(?:\s*<th[^>]*>(?:\s|&nbsp;|<br\s*/?>)*</th>)+\s*</tr>\s*</thead>",
    re.IGNORECASE | re.DOTALL,
)
IMG_SRC_RE = re.compile(r'(<img\b[^>]*?\bsrc=")([^"]+)("[^>]*>)', re.IGNORECASE)
FIGURE_PARA_RE = re.compile(
    r"<p>(\s*<img\b[^>]+>(?:\s*(?:<br\s*/?>|<em>.*?</em>))*\s*)</p>",
    re.IGNORECASE | re.DOTALL,
)
FENCE_LINE_RE = re.compile(r"^[ \t]*(?:```|~~~)")
LIST_ITEM_RE = re.compile(r"^([ \t]*)(?:[-*+]|\d+\.)\s+")
BIB_ITEM_RE = re.compile(r"^\[\d+\]\s+")
H2_HEADING_RE = re.compile(r"^##\s+(.+?)\s*$")
TAHAP1_EXCLUDE_H2_RE = re.compile(r"^(?:BAB\s+[3-9]\b|LAMPIRAN\b)", re.IGNORECASE)
HR_LINE_RE = re.compile(r"^[ \t]*[-*_]{3,}[ \t]*$")

ADMONITION_TITLES = {
    "info": "Informasi",
    "warning": "Peringatan",
    "danger": "Perhatian",
    "success": "Berhasil",
    "note": "Catatan",
    "tip": "Tips",
}

PRINT_CSS = """
@page {
  size: A4;
  margin: 18mm 16mm 20mm 16mm;
  @bottom-center {
    content: counter(page) " / " counter(pages);
    font-family: 'Segoe UI', Arial, sans-serif;
    font-size: 8.5pt;
    color: #64748b;
  }
}

@page :first {
  @bottom-center {
    content: none;
  }
}

* {
  box-sizing: border-box;
}

html, body {
  margin: 0;
  padding: 0;
  background: #ffffff;
  color: #1e293b;
  font-family: 'Segoe UI', 'Calibri', Arial, sans-serif;
  font-size: 10pt;
  line-height: 1.55;
  -webkit-print-color-adjust: exact;
  print-color-adjust: exact;
}

main.document {
  width: 100%;
}

h1, h2, h3, h4, h5, h6 {
  color: #0f172a;
  font-weight: 700;
  line-height: 1.3;
  break-after: avoid;
  page-break-after: avoid;
  margin-top: 1.25em;
  margin-bottom: 0.45em;
}

h1 {
  font-size: 16pt;
  text-align: center;
  margin-top: 0.4em;
  margin-bottom: 0.3em;
  letter-spacing: 0.01em;
}

h1 + h2 {
  text-align: center;
  font-size: 12pt;
  font-weight: 600;
  color: #334155;
  border-bottom: none;
  margin-top: 0.15em;
  margin-bottom: 1.1em;
  padding-bottom: 0;
}

h2 {
  font-size: 13pt;
  border-bottom: 1.5px solid #cbd5e1;
  padding-bottom: 4px;
  margin-top: 1.4em;
}

h3 {
  font-size: 11pt;
  color: #1e3a8a;
}

h4 {
  font-size: 10pt;
  color: #334155;
}

p {
  margin: 0 0 0.7em 0;
  text-align: justify;
  orphans: 3;
  widows: 3;
}

ul, ol {
  margin: 0.35em 0 0.8em 0;
  padding-left: 1.55em;
}

li {
  margin-bottom: 0.3em;
}

li > p {
  margin-bottom: 0.35em;
}

a {
  color: #1d4ed8;
  text-decoration: none;
}

hr {
  border: none;
  border-top: 1px solid #cbd5e1;
  margin: 1.2em 0;
}

code {
  font-family: 'Consolas', 'Courier New', monospace;
  font-size: 8.8pt;
  background: #f1f5f9;
  color: #0f172a;
  padding: 1px 4px;
  border-radius: 3px;
}

pre {
  background: #f8fafc;
  border: 1px solid #e2e8f0;
  border-radius: 5px;
  padding: 9px 12px;
  overflow-x: auto;
  font-size: 8.4pt;
  line-height: 1.45;
  break-inside: avoid;
  margin: 0.7em 0;
}

pre code {
  background: transparent;
  padding: 0;
  font-size: inherit;
}

blockquote {
  margin: 0.7em 0;
  padding: 6px 12px;
  border-left: 3px solid #94a3b8;
  background: #f8fafc;
  color: #475569;
  break-inside: avoid;
}

blockquote p:last-child {
  margin-bottom: 0;
}

table {
  width: 100%;
  border-collapse: collapse;
  font-size: 8.2pt;
  line-height: 1.38;
  margin: 0.85em 0;
}

thead {
  display: table-header-group;
}

tr {
  break-inside: avoid;
  page-break-inside: avoid;
}

th, td {
  border: 1px solid #cbd5e1;
  padding: 4.5px 5.5px;
  vertical-align: top;
  overflow-wrap: break-word;
}

th {
  background: #f1f5f9;
  color: #0f172a;
  font-weight: 600;
  text-align: left;
}

tbody tr:nth-child(even) {
  background: #f8fafc;
}

.math-display {
  margin: 0.75em 0;
  text-align: center;
  break-inside: avoid;
  page-break-inside: avoid;
  overflow-x: visible;
}

.math-inline .katex {
  font-size: 1em;
}

.admonition {
  margin: 0.8em 0;
  padding: 9px 13px;
  border-left: 4px solid #2563eb;
  background: #eff6ff;
  border-radius: 4px;
  font-size: 9.3pt;
  break-inside: avoid;
  page-break-inside: avoid;
}

.admonition-warning {
  border-left-color: #d97706;
  background: #fffbeb;
}

.admonition-danger {
  border-left-color: #dc2626;
  background: #fef2f2;
}

.admonition-success {
  border-left-color: #16a34a;
  background: #f0fdf4;
}

.admonition-note, .admonition-tip {
  border-left-color: #0284c7;
  background: #f0f9ff;
}

.admonition-title {
  font-weight: 700;
  color: #1e3a8a;
  margin-bottom: 4px;
}

.admonition p:last-child,
.admonition ol:last-child,
.admonition ul:last-child {
  margin-bottom: 0;
}

.toc {
  background: #f8fafc;
  border: 1px solid #cbd5e1;
  border-radius: 6px;
  padding: 10px 16px;
  margin: 1em 0 1.2em 0;
  font-size: 9.2pt;
  break-inside: avoid;
}

.toc .toctitle {
  display: block;
  font-weight: 700;
  font-size: 10.5pt;
  color: #0f172a;
  margin-bottom: 6px;
}

.toc ul {
  margin: 0.2em 0;
  padding-left: 1.3em;
  list-style-type: none;
}

.toc > ul {
  padding-left: 0;
}

.toc li {
  margin-bottom: 2px;
}

.toc a {
  color: #1e293b;
}

img {
  display: block;
  margin: 8px auto;
  max-width: 100%;
  max-height: 185mm;
  height: auto;
  object-fit: contain;
}

p.figure-para {
  text-align: center;
  break-inside: avoid;
  page-break-inside: avoid;
  margin: 0.8em 0 0.35em 0;
}

p.figure-para + p {
  text-align: center;
  font-size: 9.2pt;
  color: #334155;
  margin-bottom: 0.9em;
}
"""


def strip_frontmatter(text: str) -> Tuple[str, Dict[str, str]]:
    """Extract simple YAML frontmatter metadata and return remaining Markdown."""
    meta: Dict[str, str] = {}
    match = FRONTMATTER_RE.match(text)
    if not match:
        return text, meta

    for raw_line in match.group(1).splitlines():
        line = raw_line.strip()
        if not line or ":" not in line:
            continue
        key, value = line.split(":", 1)
        meta[key.strip().lower()] = value.strip().strip("'\"")

    return text[match.end():], meta


def extract_math(text: str) -> Tuple[str, List[str], List[str]]:
    """Protect code blocks/spans, extract display and inline LaTeX math, then restore code."""
    code_blocks: List[str] = []
    block_math: List[str] = []
    inline_math: List[str] = []

    def _save_code(match: re.Match[str]) -> str:
        idx = len(code_blocks)
        code_blocks.append(match.group(0))
        return f"XCODEPLACEHOLDER{idx}X"

    protected = FENCED_CODE_RE.sub(_save_code, text)
    protected = INLINE_CODE_RE.sub(_save_code, protected)

    def _save_block_multi(match: re.Match[str]) -> str:
        indent, expr = match.group(1), match.group(2).strip()
        idx = len(block_math)
        block_math.append(expr)
        return f"{indent}XMATHBLOCK{idx}X"

    def _save_block_single(match: re.Match[str]) -> str:
        expr = match.group(1).strip()
        idx = len(block_math)
        block_math.append(expr)
        return f"\nXMATHBLOCK{idx}X\n"

    def _save_inline(match: re.Match[str]) -> str:
        expr = match.group(1).strip()
        idx = len(inline_math)
        inline_math.append(expr)
        return f"XMATHINLINE{idx}X"

    protected = BLOCK_MATH_MULTI_RE.sub(_save_block_multi, protected)
    protected = BLOCK_MATH_SINGLE_RE.sub(_save_block_single, protected)
    protected = INLINE_MATH_RE.sub(_save_inline, protected)

    # Restore code placeholders in reverse index order in case a fence contained inline ticks.
    for idx in range(len(code_blocks) - 1, -1, -1):
        protected = protected.replace(f"XCODEPLACEHOLDER{idx}X", code_blocks[idx])

    return protected, block_math, inline_math


def normalize_markdown_blocks(text: str) -> str:
    """Insert blank lines where HackMD/CommonMark allows tight lists or bibliography items."""
    lines = text.splitlines()
    out: List[str] = []
    in_fence = False

    for line in lines:
        if FENCE_LINE_RE.match(line):
            in_fence = not in_fence
            out.append(line)
            continue

        if not in_fence and out:
            prev = out[-1]
            prev_stripped = prev.strip()
            list_match = LIST_ITEM_RE.match(line)
            prev_list_match = LIST_ITEM_RE.match(prev)

            if list_match and prev_stripped:
                cur_indent = len(list_match.group(1).replace("\t", "  "))
                if prev_list_match:
                    prev_indent = len(prev_list_match.group(1).replace("\t", "  "))
                    if cur_indent > prev_indent:
                        out.append("")
                elif not prev_stripped.startswith((">", "#", ":::", "|")) and not re.fullmatch(
                    r"[-*_]{3,}", prev_stripped
                ):
                    out.append("")
            elif BIB_ITEM_RE.match(line) and prev_stripped and BIB_ITEM_RE.match(prev):
                out.append("")

        out.append(line)

    return "\n".join(out)


def extract_admonitions(text: str, hide_info: bool = False) -> Tuple[str, List[str]]:
    """Convert HackMD :::kind blocks into HTML placeholders before Markdown parsing."""
    admonitions: List[str] = []

    def _replace_admonition(match: re.Match[str]) -> str:
        kind = match.group(1).lower()
        custom_title = match.group(2).strip()
        inner_md = normalize_markdown_blocks(match.group(3).strip())

        if hide_info and kind == "info":
            return ""

        inner_html = markdown.markdown(
            inner_md,
            extensions=["tables", "fenced_code", "sane_lists"],
            tab_length=2,
        )
        title_html = ""
        if custom_title:
            title_html = f'<div class="admonition-title">{html.escape(custom_title)}</div>\n'
        elif kind != "info":
            default_title = ADMONITION_TITLES.get(kind, kind.title())
            title_html = f'<div class="admonition-title">{html.escape(default_title)}</div>\n'

        idx = len(admonitions)
        admonitions.append(f'<div class="admonition admonition-{kind}">\n{title_html}{inner_html}\n</div>')
        return f"\nXADMONITION{idx}X\n"

    processed = ADMONITION_RE.sub(_replace_admonition, text)
    return processed, admonitions


def embed_local_images(html_body: str, base_dir: Path) -> str:
    """Inline local image references as base64 data URIs so headless browser loads them reliably."""

    def _replace_img(match: re.Match[str]) -> str:
        prefix, src, suffix = match.group(1), match.group(2), match.group(3)
        if src.startswith(("http://", "https://", "data:")):
            return match.group(0)

        clean_src = src.split("#", 1)[0].split("?", 1)[0]
        img_path = (base_dir / clean_src).resolve()
        if not img_path.is_file():
            print(f"[warn] Gambar tidak ditemukan: {img_path}", file=sys.stderr)
            return match.group(0)

        mime, _ = mimetypes.guess_type(str(img_path))
        if not mime:
            mime = "application/octet-stream"
        encoded = base64.b64encode(img_path.read_bytes()).decode("ascii")
        return f"{prefix}data:{mime};base64,{encoded}{suffix}"

    return IMG_SRC_RE.sub(_replace_img, html_body)


def restore_placeholders(
    html_body: str,
    admonitions: List[str],
    block_math: List[str],
    inline_math: List[str],
) -> str:
    """Restore admonition blocks and LaTeX math spans/divs after Markdown conversion."""
    for idx, block_html in enumerate(admonitions):
        token = f"XADMONITION{idx}X"
        html_body = re.sub(rf"<p>\s*{token}\s*</p>", lambda _m, h=block_html: h, html_body)
        html_body = html_body.replace(token, block_html)

    for idx, expr in enumerate(block_math):
        token = f"XMATHBLOCK{idx}X"
        div_html = f'<div class="math-display">{html.escape(expr)}</div>'
        html_body = re.sub(rf"<p>\s*{token}\s*</p>", lambda _m, h=div_html: h, html_body)
        html_body = html_body.replace(token, div_html)

    for idx, expr in enumerate(inline_math):
        token = f"XMATHINLINE{idx}X"
        span_html = f'<span class="math-inline">{html.escape(expr)}</span>'
        html_body = html_body.replace(token, span_html)

    return html_body


def filter_tahap1(body: str) -> str:
    """Keep only Tahap 1 sections (up to Bab 2 and Daftar Pustaka), excluding Bab 3+ and Lampiran."""
    lines: List[str] = []
    in_fence = False
    skip = False

    for line in body.splitlines():
        if FENCE_LINE_RE.match(line):
            in_fence = not in_fence
            if not skip:
                lines.append(line)
            continue

        if not in_fence:
            h2_match = H2_HEADING_RE.match(line)
            if h2_match:
                skip = bool(TAHAP1_EXCLUDE_H2_RE.match(h2_match.group(1)))

        if not skip:
            lines.append(line)

    # Collapse consecutive horizontal rules (e.g., if skipped sections left adjacent --- separators).
    collapsed: List[str] = []
    last_nonblank_is_hr = False
    for line in lines:
        stripped = line.strip()
        if not stripped:
            collapsed.append(line)
            continue
        is_hr = bool(HR_LINE_RE.match(line))
        if is_hr and last_nonblank_is_hr:
            continue
        last_nonblank_is_hr = is_hr
        collapsed.append(line)

    while collapsed and (not collapsed[-1].strip() or HR_LINE_RE.match(collapsed[-1])):
        collapsed.pop()

    return "\n".join(collapsed) + "\n"


def build_html_document(
    md_text: str,
    base_dir: Path,
    hide_info: bool = False,
    tahap1: bool = False,
) -> str:
    """Convert raw Markdown text into a full standalone HTML document ready for PDF printing."""
    body, meta = strip_frontmatter(md_text)
    lang = meta.get("lang", "id") or "id"
    title = meta.get("title", "Dokumen Laporan")
    if tahap1 and "tahap 1" not in title.lower():
        title = f"{title} (Tahap 1)"

    if tahap1:
        body = filter_tahap1(body)

    body, block_math, inline_math = extract_math(body)
    body, admonitions = extract_admonitions(body, hide_info=hide_info)
    body = normalize_markdown_blocks(body)

    toc_title = "Daftar Isi" if lang.lower().startswith("id") else "Table of Contents"
    html_body = markdown.markdown(
        body,
        extensions=["tables", "fenced_code", "toc", "sane_lists"],
        extension_configs={
            "toc": {
                "marker": "[TOC]",
                "toc_depth": "2-4",
                "title": toc_title,
            }
        },
        tab_length=2,
    )

    html_body = restore_placeholders(html_body, admonitions, block_math, inline_math)
    html_body = EMPTY_THEAD_RE.sub("", html_body)
    html_body = embed_local_images(html_body, base_dir)
    html_body = FIGURE_PARA_RE.sub(r'<p class="figure-para">\1</p>', html_body)

    return f"""<!DOCTYPE html>
<html lang="{html.escape(lang)}">
<head>
  <meta charset="utf-8">
  <title>{html.escape(title)}</title>
  <link rel="stylesheet" href="{KATEX_CSS_URL}">
  <style>{PRINT_CSS}</style>
</head>
<body>
  <main class="document">
{html_body}
  </main>
  <script src="{KATEX_JS_URL}"></script>
  <script>
    (function () {{
      function renderAllMath() {{
        if (typeof katex === "undefined") {{
          console.error("KaTeX failed to load");
          return;
        }}
        document.querySelectorAll(".math-display").forEach(function (el) {{
          katex.render(el.textContent, el, {{
            displayMode: true,
            throwOnError: false,
            strict: false
          }});
        }});
        document.querySelectorAll(".math-inline").forEach(function (el) {{
          katex.render(el.textContent, el, {{
            displayMode: false,
            throwOnError: false,
            strict: false
          }});
        }});
      }}
      if (document.readyState === "loading") {{
        document.addEventListener("DOMContentLoaded", renderAllMath);
      }} else {{
        renderAllMath();
      }}
    }})();
  </script>
</body>
</html>
"""


def find_browser(explicit_path: Optional[str]) -> Path:
    """Locate Chrome or Microsoft Edge executable for headless PDF generation."""
    if explicit_path:
        path = Path(explicit_path)
        if path.is_file():
            return path
        raise FileNotFoundError(f"Browser tidak ditemukan di: {explicit_path}")

    candidates = [
        r"C:\Program Files\Google\Chrome\Application\chrome.exe",
        r"C:\Program Files (x86)\Google\Chrome\Application\chrome.exe",
        os.path.join(os.environ.get("LOCALAPPDATA", ""), r"Google\Chrome\Application\chrome.exe"),
        r"C:\Program Files (x86)\Microsoft\Edge\Application\msedge.exe",
        r"C:\Program Files\Microsoft\Edge\Application\msedge.exe",
    ]
    for candidate in candidates:
        if candidate and Path(candidate).is_file():
            return Path(candidate)

    for cmd in ("chrome", "google-chrome", "chromium", "msedge"):
        found = shutil.which(cmd)
        if found:
            return Path(found)

    raise RuntimeError(
        "Chrome atau Microsoft Edge tidak ditemukan. "
        "Tentukan path executable melalui opsi --browser."
    )


def print_html_to_pdf(
    browser: Path,
    html_path: Path,
    pdf_path: Path,
    timeout: int,
) -> None:
    """Invoke headless Chromium-based browser to render an HTML file into an A4 PDF."""
    pdf_path.parent.mkdir(parents=True, exist_ok=True)
    if pdf_path.exists():
        pdf_path.unlink()

    cmd = [
        str(browser),
        "--headless=new",
        "--disable-gpu",
        "--no-sandbox",
        "--no-pdf-header-footer",
        "--virtual-time-budget=15000",
        f"--print-to-pdf={pdf_path.resolve()}",
        html_path.resolve().as_uri(),
    ]
    proc = subprocess.run(
        cmd,
        capture_output=True,
        text=True,
        timeout=timeout,
        check=False,
    )
    if proc.returncode != 0:
        raise RuntimeError(
            f"Browser gagal mencetak PDF (exit code {proc.returncode}).\n"
            f"STDERR:\n{proc.stderr}"
        )
    if not pdf_path.is_file() or pdf_path.stat().st_size == 0:
        raise RuntimeError(f"File PDF tidak terbentuk atau kosong: {pdf_path}")


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Render file Markdown (termasuk HackMD & LaTeX) menjadi PDF A4."
    )
    parser.add_argument(
        "input",
        nargs="?",
        default="laporan.md",
        help="Path file Markdown input (default: laporan.md)",
    )
    parser.add_argument(
        "-o",
        "--output",
        help="Path file PDF output (default: sama dengan nama input, ekstensi .pdf)",
    )
    parser.add_argument(
        "--tahap1",
        "--tahap-1",
        dest="tahap1",
        action="store_true",
        help="Render hanya bagian Laporan Tahap 1 (Identitas, Pembagian Peran, Bab 1, Bab 2, dan Daftar Pustaka)",
    )
    parser.add_argument(
        "--hide-info",
        action="store_true",
        help="Sembunyikan blok :::info ... ::: (petunjuk template) dari PDF",
    )
    parser.add_argument(
        "--keep-html",
        action="store_true",
        help="Simpan file HTML perantara di sebelah file PDF output",
    )
    parser.add_argument(
        "--browser",
        help="Path eksplisit ke executable Chrome atau Microsoft Edge",
    )
    parser.add_argument(
        "--timeout",
        type=int,
        default=30,
        help="Batas waktu proses browser dalam detik (default: 30)",
    )
    return parser.parse_args(argv)


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    input_path = Path(args.input).resolve()
    if not input_path.is_file():
        print(f"[error] File input tidak ditemukan: {input_path}", file=sys.stderr)
        return 1

    if args.output:
        output_pdf = Path(args.output).resolve()
    elif args.tahap1:
        output_pdf = input_path.with_name(f"{input_path.stem}_tahap1.pdf")
    else:
        output_pdf = input_path.with_suffix(".pdf")

    browser = find_browser(args.browser)
    md_text = input_path.read_text(encoding="utf-8")
    full_html = build_html_document(
        md_text,
        base_dir=input_path.parent,
        hide_info=args.hide_info,
        tahap1=args.tahap1,
    )

    if args.keep_html:
        html_path = output_pdf.with_suffix(".html")
        html_path.write_text(full_html, encoding="utf-8")
        print_html_to_pdf(browser, html_path, output_pdf, timeout=args.timeout)
        print(f"[ok] HTML disimpan: {html_path}")
    else:
        with tempfile.TemporaryDirectory() as tmpdir:
            html_path = Path(tmpdir) / f"{input_path.stem}.html"
            html_path.write_text(full_html, encoding="utf-8")
            print_html_to_pdf(browser, html_path, output_pdf, timeout=args.timeout)

    size_kb = output_pdf.stat().st_size / 1024.0
    print(f"[ok] PDF berhasil dibuat: {output_pdf} ({size_kb:.1f} KB)")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
