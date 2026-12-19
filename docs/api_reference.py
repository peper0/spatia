"""Generate searchable Sphinx summaries pointing at Doxygen's exact overloads."""

from collections import defaultdict
from pathlib import Path
from xml.etree import ElementTree

from sphinx.errors import ExtensionError


def topic(symbol):
    header = Path(symbol.find("location").get("file"))
    if header.stem == "config":
        return "algebra"
    if header.stem in {"compose", "combine", "pipe", "transform", "transform_traits", "transform_graph_fwd"}:
        return "composition"
    if header.stem in {"conversions", "angle_matrix"}:
        return "conversions"
    return header.parts[1]


def entry(symbol, name, url):
    brief = " ".join("".join(symbol.find("briefdescription").itertext()).split())
    if not brief:
        raise ExtensionError(f"Missing Doxygen summary for {name} in {url}")
    args = symbol.findtext("argsstring") or ""
    args = args.replace("< ", "<").replace(" >", ">").replace("=default", " = default")
    signature = f" ``{args}``" if args else ""
    return f"`{name} <../api/{url}>`__{signature}\n    {brief}\n"


def read_api(app):
    xml = Path(app.config.doxygen_xml)
    pages = defaultdict(lambda: defaultdict(list))
    for item in ElementTree.parse(xml / "index.xml").findall("compound"):
        if item.get("kind") not in {"class", "struct", "concept", "namespace"}:
            continue
        name = item.findtext("name")
        if name != "spatia" and not name.startswith("spatia::"):
            continue
        ref = item.get("refid")
        compound = ElementTree.parse(xml / f"{ref}.xml").find("compounddef")
        url = f"{ref}.html"
        html = (Path(app.outdir) / "api" / url).read_text(encoding="utf-8")
        namespace = name == "spatia"
        section = name.removeprefix("spatia::")
        if not namespace:
            pages[topic(compound)][section].append(entry(compound, "Declaration", url))
        for member in compound.findall(".//memberdef"):
            if member.get("prot") != "public":
                continue
            anchor = member.get("id").removeprefix(ref + "_1")
            if f'id="{anchor}"' not in html:
                raise ExtensionError(f"Missing Doxygen target {url}#{anchor}")
            if namespace:
                section = "Functions" if member.get("kind") == "function" else "Aliases and constants"
            pages[topic(member)][section].append(entry(member, member.findtext("name"), f"{url}#{anchor}"))
    return pages


def append_api(app, docname, source):
    if not docname.startswith("reference/"):
        return
    app.env.note_dependency(str(Path(app.config.doxygen_xml) / "index.xml"))
    sections = app.api_pages.get(docname.split("/")[-1])
    if not sections:
        raise ExtensionError(f"No Doxygen entries for {docname}")
    for title, entries in sorted(sections.items(), key=lambda pair: (pair[0] == "Functions", pair[0])):
        if title in {"Functions", "Aliases and constants"}:
            entries.sort()
        source[0] += f"\n{title}\n{'-' * len(title)}\n\n" + "\n".join(entries)


def load_api(app):
    app.api_pages = read_api(app)
    for page in app.api_pages:
        if not (Path(app.srcdir) / "reference" / f"{page}.rst").exists():
            raise ExtensionError(f"Missing reference page for {page}")


def setup(app):
    app.add_config_value("doxygen_xml", "", "env")
    app.connect("builder-inited", load_api)
    app.connect("source-read", append_api)
