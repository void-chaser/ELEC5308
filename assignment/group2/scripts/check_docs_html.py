"""Check documentation landing links and rendered dataclass fields."""

import ast
import html
import re
import sys
from html.parser import HTMLParser
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
SITE = ROOT / "docs/_build/html"


class Page(HTMLParser):
    def __init__(self, path):
        super().__init__()
        self.ids = set()
        self.main_links = set()
        self.signatures = []
        self.div_depth = 0
        self.main_depth = None
        self.signature_parts = None
        raw = path.read_text(encoding="utf-8-sig")
        self.feed(raw)
        # mkdocstrings 2 renders dataclass fields as div.doc-signature blocks
        # whose <code> child has no doc-signature class.  Capture those blocks
        # too; the same field signatures are still asserted below.
        for block in re.findall(
                r'<div class="doc-signature[^"]*">(.*?)</div>', raw, re.DOTALL):
            text = " ".join(html.unescape(re.sub(r"<[^>]+>", "", block)).split())
            if text:
                self.signatures.append(text)

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)

        if "id" in attrs:
            self.ids.add(attrs["id"])

        if tag == "div":
            self.div_depth += 1
            if attrs.get("role") == "main":
                self.main_depth = self.div_depth

        if tag == "a" and self.main_depth is not None:
            self.main_links.add(attrs.get("href", ""))

        if tag == "code" and "doc-signature" in attrs.get("class", "").split():
            self.signature_parts = []

    def handle_data(self, data):
        if self.signature_parts is not None:
            self.signature_parts.append(data)

    def handle_endtag(self, tag):
        if tag == "code" and self.signature_parts is not None:
            text = " ".join("".join(self.signature_parts).split())
            self.signatures.append(text)
            self.signature_parts = None

        if tag == "div":
            if self.div_depth == self.main_depth:
                self.main_depth = None
            self.div_depth -= 1


failures = []


def check(label, passed):
    print(f"[{'PASS' if passed else 'FAIL'}] {label}")
    if not passed:
        failures.append(label)


home = Page(SITE / "index.html")
home_source = (ROOT / "docs/guide/index.md").read_text(encoding="utf-8-sig")
types_page = Page(SITE / "api/core/types.html")

check(
    "Homepage no longer claims selected core/control coverage",
    "selected core and control APIs" not in home_source,
)

for href in ("getting-started.html", "worked-example.html", "api/core.html"):
    check(f"Homepage body links to {href}", href in home.main_links)

tree = ast.parse(
    (ROOT / "src/group2_autonomy/core/types.py").read_text(encoding="utf-8-sig")
)
expected_fields = []

for node in tree.body:
    if not isinstance(node, ast.ClassDef):
        continue

    is_dataclass = any(
        isinstance(decorator, ast.Call)
        and isinstance(decorator.func, ast.Name)
        and decorator.func.id == "dataclass"
        for decorator in node.decorator_list
    )

    if is_dataclass:
        for member in node.body:
            if isinstance(member, ast.AnnAssign) and isinstance(member.target, ast.Name):
                name = member.target.id
                if not name.startswith("_"):
                    expected_fields.append(
                        f"group2_autonomy.core.types.{node.name}.{name}"
                    )

missing = [name for name in expected_fields if name not in types_page.ids]
check(
    f"Dataclass field anchors: {len(expected_fields) - len(missing)}/{len(expected_fields)}",
    bool(expected_fields) and not missing,
)

for name in missing[:10]:
    print(f"  Missing field: {name}")

for signature in (
    "speed_mps: float",
    "confidence: float = 0.0",
    "hazard_detections: tuple[Detection, ...] | None = None",
):
    check(f"Rendered field signature: {signature}", signature in types_page.signatures)

print(f"\nResult: {len(failures)} failed checks.")
sys.exit(1 if failures else 0)
