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

## Document a public symbol

Write a `///` comment above each public declaration in `include/spatia/`,
before the template parameters. Describe the operation in the first sentence.
Use the remaining text for constraints, units and examples. Document each exception and its trigger
with `@throws`, for example `@throws std::invalid_argument If the angle is non-finite.`.
For overloads of one operation, put the shared contract under `@name` and
enclose the signatures in `@{` and `@}`. Document overload-specific behaviour
at the declaration when it differs from the shared contract.

Doxygen builds the [API reference](../reference.rst) directly from the headers.
Use `@addtogroup` and `@{` / `@}` to place declarations in a module defined in
`docs/doxygen/main.dox`. Add examples to `docs/doxygen/examples.cpp` and
include them with `@snippet{trimleft} examples.cpp name`. The documentation target
compiles and runs the examples, then checks summaries and member links.

A new transformation also needs a row in the type tables in `main.dox` and a
"Related functions" list in its class comment. The documentation target fails if
the row is missing or the list omits a function that takes or returns the type.
