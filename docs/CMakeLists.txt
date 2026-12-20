find_package(Doxygen REQUIRED OPTIONAL_COMPONENTS dot)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_program(SPHINX_EXECUTABLE NAMES sphinx-build)

if (NOT SPHINX_EXECUTABLE)
    message(FATAL_ERROR
            "sphinx-build was not found; install docs/requirements.txt")
endif ()

set(SPATIA_DOXYGEN_HAVE_DOT NO)
set(SPATIA_DOXYGEN_DOT_PATH "")
if (TARGET Doxygen::dot)
    set(SPATIA_DOXYGEN_HAVE_DOT YES)
    get_target_property(SPATIA_DOXYGEN_DOT_EXECUTABLE Doxygen::dot IMPORTED_LOCATION)
    get_filename_component(SPATIA_DOXYGEN_DOT_PATH "${SPATIA_DOXYGEN_DOT_EXECUTABLE}" DIRECTORY)
else ()
    message(STATUS "Graphviz dot was not found; Doxygen diagrams are disabled")
endif ()

set(SPATIA_INCLUDE_DIR "${CMAKE_CURRENT_LIST_DIR}/../include")
set(SPATIA_SPHINX_OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/html")
add_executable(spatia_api_examples EXCLUDE_FROM_ALL doxygen/examples.cpp)
target_link_libraries(spatia_api_examples PRIVATE spatia::spatia)

set(SPATIA_DOXYGEN_OUTPUT "${SPATIA_SPHINX_OUTPUT}/api")
set(SPATIA_DOXYFILE "${CMAKE_CURRENT_BINARY_DIR}/Doxyfile")
configure_file(Doxyfile.in "${SPATIA_DOXYFILE}" @ONLY)

add_custom_target(
        spatia_docs
        COMMAND spatia_api_examples
        COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_LIST_DIR}/doxygen/build_api.py"
                "${DOXYGEN_EXECUTABLE}" "${SPATIA_DOXYFILE}"
        COMMAND "${SPHINX_EXECUTABLE}" -b html -W --keep-going
                -d "${CMAKE_CURRENT_BINARY_DIR}/doctrees"
                "${CMAKE_CURRENT_LIST_DIR}" "${SPATIA_SPHINX_OUTPUT}"
        COMMENT "Building spatia documentation with Doxygen and Sphinx"
        VERBATIM
)
