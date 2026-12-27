# Building and testing

## Run the tests

Use a C++20 compiler, CMake and GoogleTest with GoogleMock installed.

```sh
cmake -S . -B build -DBUILD_TESTS=ON
cmake --build build
ctest --test-dir build --output-on-failure
```

## Preview the documentation

Install Doxygen, Python 3.12 and the tools for rendering equations.
On Ubuntu, install `doxygen texlive-latex-extra ghostscript`.
Graphviz is optional. Activate the virtual environment before configuring CMake
so it finds the correct Sphinx executable.

```sh
python3 -m venv build/docs-venv
. build/docs-venv/bin/activate
python -m pip install -r docs/requirements.txt
cmake -S . -B build/docs-preview -DBUILD_DOCS=ON -DBUILD_TESTS=OFF -DBUILD_EXAMPLES=OFF
cmake --build build/docs-preview --target spatia_docs
python -m http.server --bind 127.0.0.1 --directory build/docs-preview/docs/html
```

Visit `http://127.0.0.1:8000/` while the server is running. Rebuild the
`spatia_docs` target after changing a page or a header.

The [Docs workflow](https://github.com/peper0/spatia/actions/workflows/docs.yml)
builds the site for pull requests and publishes the HTML directory to
[GitHub Pages](https://peper0.github.io/spatia/) on pushes to `main`.
