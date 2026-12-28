# Windows: the static OpenXR loader insists on the DLL runtime (/MD) whatever CMAKE_MSVC_RUNTIME_LIBRARY
# says, which does not link with the rest (/MT). Included by its project() call, changes it at the end.
cmake_language(DEFER DIRECTORY ${CMAKE_SOURCE_DIR} CALL
               set_target_properties openxr_loader PROPERTIES MSVC_RUNTIME_LIBRARY MultiThreaded)
