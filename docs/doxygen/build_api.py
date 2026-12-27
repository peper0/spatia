"""Build the native Doxygen reference, then verify the generated pages."""

import re
import subprocess
import sys
from pathlib import Path
from xml.etree import ElementTree


def create_layout(doxygen, path):
    # A partial layout can silently remove member lists in Doxygen 1.15.
    # Start with this installation's defaults and keep its version-specific tags.
    subprocess.run([doxygen, "-l", str(path)], check=True)
    layout = ElementTree.parse(path)
    nav = layout.find("navindex")
    for title in ("Guide", "Development"):
        ElementTree.SubElement(nav, "tab", type="user", title=title, url=f"../{title.lower()}/index.html")

    # Show the introduction and examples before potentially long member tables.
    for kind in ("class", "group"):
        section = layout.find(kind)
        details = section.find("detaileddescription")
        section.remove(details)
        section.insert(list(section).index(section.find("memberdecl")), details)
        section.find("briefdescription").set("visible", "no")
    layout.write(path, encoding="utf-8", xml_declaration=True)


def check_related_functions(xml, transforms):
    """Require every class page to link the functions that take or return that transformation."""
    functions = transforms.findall(".//memberdef[@kind='function']")
    names = {function.get("id"): function.findtext("name") for function in functions}
    for inner in transforms.findall("innerclass"):
        name = inner.text.removeprefix("spatia::")
        uses = re.compile(rf"\b{name}\s*<")
        related = {
            function.findtext("name")
            for function in functions
            for part in [function.find("type"), *function.findall("param/type")]
            if part is not None and uses.search("".join(part.itertext()))
        }
        page = ElementTree.parse(xml / f"{inner.get('refid')}.xml").find("compounddef")
        linked = {names.get(link.get("refid")) for link in page.findall("detaileddescription//listitem//ref")}
        if related - linked:
            raise RuntimeError(f"Missing related functions on the {name} page: {sorted(related - linked)}")


def check_pages(xml, site):
    legacy = site / "reference"
    legacy.mkdir(exist_ok=True)
    for item in ElementTree.parse(xml / "index.xml").findall("compound"):
        kind = item.get("kind")
        if kind == "namespace" and item.findtext("name") != "spatia":
            continue
        if kind not in {"group", "class", "struct", "concept", "namespace"}:
            continue
        ref = item.get("refid")
        compound = ElementTree.parse(xml / f"{ref}.xml").find("compounddef")
        page = site / "api" / f"{ref}.html"
        html = page.read_text(encoding="utf-8")
        if kind == "group" and item.findtext("name") in {
            "algebra", "geometry", "transforms", "composition", "testing"
        }:
            target = f"../api/{page.name}"
            names = [item.findtext("name")]
            if names == ["transforms"]:
                names.append("conversions")  # Formerly a separate module.
            for name in names:
                (legacy / f"{name}.html").write_text(
                    f'<!doctype html><meta http-equiv="refresh" content="0; url={target}">'
                    f'<a href="{target}">Open the API reference</a>', encoding="utf-8"
                )
        if kind != "namespace" and not len(compound.find("briefdescription")):
            raise RuntimeError(f"Missing summary for {ref}")
        if ref in {"group__transforms", "group__parameters"}:
            # The page hides the generated class list in favour of hand-written sections.
            listed = {link.get("refid") for link in compound.findall("detaileddescription//table//ref")}
            missing = {inner.get("refid") for inner in compound.findall("innerclass")} - listed
            if missing:
                raise RuntimeError(f"Missing from the tables in {page.name}: {sorted(missing)}")
            if ref == "group__transforms":
                check_related_functions(xml, compound)
        # A named overload group can document the operation once for all its signatures.
        shared = {
            member.get("id")
            for section in compound.findall("sectiondef[@kind='user-defined']")
            if section.findtext("header") and section.find("description/para") is not None
            for member in section.findall("memberdef")
        }
        for member in compound.findall(".//memberdef"):
            if member.get("prot") != "public":
                continue
            anchor = member.get("id").removeprefix(ref + "_1")
            if member.get("id") not in shared and not len(member.find("briefdescription")):
                raise RuntimeError(f"Missing summary for {ref}::{member.findtext('name')}")
            if f'id="{anchor}"' not in html:
                raise RuntimeError(f"Missing Doxygen target {page.name}#{anchor}")


if __name__ == "__main__":
    executable, config = sys.argv[1:]
    build = Path(config).parent
    (build / "html" / "api").mkdir(parents=True, exist_ok=True)
    create_layout(executable, build / "layout.xml")
    subprocess.run([executable, config], check=True)
    check_pages(build / "xml", build / "html")
