project = "spatia"
author = "spatia contributors"
copyright = author
release = "0.1"

extensions = ["myst_parser"]
source_suffix = {".rst": "restructuredtext", ".md": "markdown"}
myst_enable_extensions = ["colon_fence", "deflist"]

primary_domain = "cpp"
highlight_language = "cpp"
nitpicky = False
nitpick_ignore = [
    ("cpp:identifier", "std::size_t"),
    ("cpp:identifier", "std::array"),
]

html_theme = "furo"
html_title = "spatia"
html_static_path = ["_static"]
html_css_files = ["site.css"]
html_theme_options = {
    "light_css_variables": {
        "color-brand-primary": "#086c61",
        "color-brand-content": "#086c61",
        "color-background-secondary": "#f5f9f8",
    },
    "dark_css_variables": {
        "color-brand-primary": "#7fdbcb",
        "color-brand-content": "#7fdbcb",
        "color-background-secondary": "#182323",
    },
    "source_repository": "https://github.com/peper0/spatia/",
    "source_branch": "main",
    "source_directory": "docs/",
}

# index.rst includes the Markdown landing page and adds Sphinx navigation.
exclude_patterns = ["index.md", "_build", "doxygen", "Thumbs.db", ".DS_Store"]
